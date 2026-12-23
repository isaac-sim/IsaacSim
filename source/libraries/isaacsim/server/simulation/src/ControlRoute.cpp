// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/interfaces/ISimulation.hpp>
#include <isaacsim/common/interfaces/ISimulationControl.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/Columns.hpp>
#include <isaacsim/protocol/ovsim/Metadata.hpp>
#include <isaacsim/protocol/ovsim/Status.hpp>
#include <isaacsim/protocol/ovsim/ValueCodec.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>
#include <isaacsim/server/simulation/ControlRoute.hpp>

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cstdint>
#include <limits>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace server
{
namespace simulation
{

namespace interfaces = common::interfaces;

namespace
{

namespace array = common::array;
namespace progression = interfaces::details::progression;
namespace protocol = isaacsim::protocol::ovsim;
namespace wire = nvidia::omniverse::simulation::worldstate::v1;

interfaces::Status failure(interfaces::StatusCode code, std::string message)
{
    return interfaces::Status{ code, std::move(message), {} };
}

/**
 * @brief Longest a change-wait read waits on the simulation's change signal at once, so a closing server or a
 * cancelled call ends it, and a command that changed no value is seen.
 */
constexpr std::chrono::milliseconds g_kChangeWaitSlice{ 100 };

/** @brief The answer of a failed call, with its StatusCode in the trailing metadata. */
protocol::CallStatus fail(protocol::IServerCall& call, interfaces::StatusCode code, std::string message)
{
    return protocol::failServerCall(call, failure(code, std::move(message)));
}

std::string_view attributeName(progression::Attribute attribute)
{
    return progression::getAttributeSchema(attribute).name;
}

/** @brief Whether a decoded column holds one value: `true` for the paths of `/__sp`. */
bool keysRoot(const interfaces::Result<interfaces::Values>& keys)
{
    const auto* paths = keys ? std::get_if<interfaces::Values::StringList>(&keys.getValue().getStorage()) : nullptr;
    return paths && *paths == interfaces::Values::StringList{ std::string(progression::g_kRootPrimPath) };
}

} // namespace

ControlRoute::ControlRoute(interfaces::ISimulation* simulation,
                           interfaces::ISimulationControl* control,
                           std::chrono::milliseconds maximumWait)
    : m_simulation(simulation), m_control(control), m_maximumWait(maximumWait)
{
}

protocol::CallStatus ControlRoute::write(protocol::IServerCall& call, const wire::WriteWorldStateRequest& request)
{
    const auto shape = [&]
    {
        return fail(call, interfaces::StatusCode::eInvalidArgument,
                    "A control command is one update of '/__sp' with '__sp:requestedState', "
                    "'__sp:requestedRunUntilNs', or both");
    };
    if (request.write_size() != 1 || !request.write(0).has_update())
    {
        return shape();
    }
    const auto& update = request.write(0).update();
    if (update.keys().attribute().attribute_name() != protocol::g_kPathAttribute ||
        !keysRoot(protocol::decodeValues(update.keys().values())))
    {
        return shape();
    }
    std::optional<progression::RunState> requestedState;
    std::optional<int64_t> requestedRunUntil;
    for (const auto& column : update.values())
    {
        const auto& name = column.attribute().attribute_name();
        auto values = protocol::decodeValues(column.values());
        if (!values)
        {
            return protocol::failServerCall(call, values.getError());
        }
        if (name == attributeName(progression::Attribute::eRequestedState))
        {
            if (requestedState)
            {
                return fail(
                    call, interfaces::StatusCode::eInvalidArgument, "A command gives '" + name + "' more than once");
            }
            const auto* tokens = std::get_if<interfaces::Values::StringList>(&values.getValue().getStorage());
            const auto state =
                tokens && tokens->size() == 1 ? progression::parseRunStateToken(tokens->front()) : std::nullopt;
            // `failed` parses, but the server cannot fail its run on command, so it is refused.
            if (!state || *state == progression::RunState::eFailed)
            {
                return fail(call, interfaces::StatusCode::eInvalidArgument,
                            "'__sp:requestedState' is one of 'running', 'paused' or 'stopped'");
            }
            requestedState = state;
        }
        else if (name == attributeName(progression::Attribute::eRequestedRunUntilNs))
        {
            if (requestedRunUntil)
            {
                return fail(
                    call, interfaces::StatusCode::eInvalidArgument, "A command gives '" + name + "' more than once");
            }
            const auto* stored = std::get_if<array::Array>(&values.getValue().getStorage());
            if (!stored || stored->dtype() != array::Dtype::Int64() || stored->size() != 1)
            {
                return fail(call, interfaces::StatusCode::eInvalidArgument,
                            "'__sp:requestedRunUntilNs' is one int64 time in nanoseconds");
            }
            requestedRunUntil = stored->item<int64_t>();
        }
        else
        {
            return shape();
        }
    }
    if (!requestedState && !requestedRunUntil)
    {
        return shape();
    }

    std::lock_guard<std::mutex> lock(m_commandMutex);
    // A command after the run's end answers the run's end.
    if (auto ended = _runEnd(call))
    {
        return *ended;
    }
    if (requestedState)
    {
        m_requestedState = requestedState;
    }
    auto applied = _enact(requestedState, requestedRunUntil);
    if (!applied)
    {
        if (auto ended = _runEnd(call))
        {
            return *ended;
        }
        return protocol::failServerCall(call, applied.getError());
    }
    // A taken command is a change, even when the values it leads to are those before it, so a client that read the
    // state before its command can tell the host took it, as a reference service's confirmed control write does.
    std::lock_guard<std::mutex> versionLock(m_mutex);
    ++m_version;
    ++m_commands;
    return protocol::CallStatus{};
}

protocol::CallStatus ControlRoute::read(protocol::IServerCall& call,
                                        const wire::ReadWorldStateRequest& request,
                                        wire::ReadWorldStateResponse& response)
{
    if (m_closed)
    {
        return fail(call, interfaces::StatusCode::eUnavailable, "The server is shutting down");
    }
    const auto seenEntry = call.getRequestMetadata(protocol::g_kChangeWaitMetadata);
    if (seenEntry.count == 0)
    {
        return fail(call, interfaces::StatusCode::eInvalidArgument,
                    "A read on the control participant's route is a change-wait read");
    }
    const std::string_view seenText = seenEntry.first;
    int64_t seen = 0;
    if (const auto parsed = std::from_chars(seenText.data(), seenText.data() + seenText.size(), seen);
        parsed.ec != std::errc{} || parsed.ptr != seenText.data() + seenText.size())
    {
        return fail(call, interfaces::StatusCode::eInvalidArgument, "The change-wait version is a decimal number");
    }
    return answer(call, seen, request, response);
}

protocol::CallStatus ControlRoute::answer(protocol::IServerCall& call,
                                          int64_t seen,
                                          const wire::ReadWorldStateRequest& request,
                                          wire::ReadWorldStateResponse& response,
                                          int64_t* answered)
{
    if (m_closed)
    {
        return fail(call, interfaces::StatusCode::eUnavailable, "The server is shutting down");
    }
    if (request.has_iterator() || !request.has_read() || request.read().has_simulation_time_range())
    {
        return fail(call, interfaces::StatusCode::eInvalidArgument,
                    "A change-wait read is a latest read without a time range or continuation");
    }
    // The route answers `/__sp` only, so a filter names it alone, or is absent.
    if (request.read().filter().predicates_size() > 0)
    {
        const auto refuseFilter = [&]
        {
            return fail(call, interfaces::StatusCode::eInvalidArgument,
                        "A change-wait read's filter selects '/__sp' alone, or is absent");
        };
        const auto query = protocol::decodeFilter(request.read().filter());
        if (!query)
        {
            return refuseFilter();
        }
        const auto paths = interfaces::details::QueryAccess::requirePathList(query.getValue());
        if (!paths || paths.getValue() != std::vector<std::string>{ std::string(progression::g_kRootPrimPath) })
        {
            return refuseFilter();
        }
    }

    const auto wait = std::min(std::chrono::milliseconds(std::max<int64_t>(request.max_wait_ms(), 0)), m_maximumWait);
    // The call's deadline cancels it, which ends the wait too.
    const auto end = std::chrono::steady_clock::now() + wait;
    std::optional<interfaces::Result<interfaces::SimulationTiming>> timing;
    auto [values, version] = _observe(timing);
    for (auto now = std::chrono::steady_clock::now();
         seen != std::numeric_limits<int64_t>::max() && version == seen && !m_closed && !call.isCancelled() && now < end;
         now = std::chrono::steady_clock::now())
    {
        const auto slice = std::chrono::duration_cast<interfaces::Duration>(
            std::min<std::chrono::steady_clock::duration>(end - now, g_kChangeWaitSlice));
        if (*timing)
        {
            // Only a wake: the snapshot it returns could predate a command, so _observe() reads its own.
            static_cast<void>(m_control->waitForRunChange(timing->getValue(), slice));
        }
        else
        {
            std::this_thread::sleep_for(slice);
        }
        std::tie(values, version) = _observe(timing);
    }
    if (m_closed)
    {
        return fail(call, interfaces::StatusCode::eUnavailable, "The server is shutting down");
    }
    // After the run's end, a read answers the run's end, as on the participant route.
    if (values.runState == progression::getRunStateToken(progression::RunState::eStopped))
    {
        return protocol::failParticipantCall(call, failure(interfaces::StatusCode::eStopped, "The simulation stopped"));
    }
    if (values.runState == progression::getRunStateToken(progression::RunState::eFailed))
    {
        auto status = failure(interfaces::StatusCode::eInternalError, values.failure);
        status.details[std::string(interfaces::details::g_kRunFailedDetail)] = true;
        return protocol::failParticipantCall(call, status);
    }

    // The selected values of `/__sp`, in selection order; a selection without them answers all three.
    std::vector<std::string> selected;
    for (const auto& name : request.read().select())
    {
        if (name != protocol::g_kPathAttribute)
        {
            selected.push_back(name);
        }
    }
    if (selected.empty())
    {
        selected = { std::string(attributeName(progression::Attribute::eRunState)),
                     std::string(attributeName(progression::Attribute::eRunUntilNs)),
                     std::string(attributeName(progression::Attribute::eFailure)) };
    }
    auto* set = response.add_result_sets();
    set->add_attributes(std::string(protocol::g_kPathAttribute));
    auto encoded = protocol::encodeValues(
        interfaces::Values(interfaces::Values::StringList{ std::string(progression::g_kRootPrimPath) }),
        *set->add_columns());
    for (const auto& name : selected)
    {
        if (!encoded)
        {
            break;
        }
        const auto column = [&]() -> std::optional<interfaces::Values>
        {
            if (name == attributeName(progression::Attribute::eRunState))
            {
                interfaces::Values token(interfaces::Values::StringList{ values.runState });
                token.setTypeName(std::string("token"));
                return token;
            }
            if (name == attributeName(progression::Attribute::eRunUntilNs))
            {
                return interfaces::Values(array::Array(std::vector<int64_t>{ values.runUntilNs }));
            }
            if (name == attributeName(progression::Attribute::eFailure))
            {
                return interfaces::Values(interfaces::Values::StringList{ values.failure });
            }
            return std::nullopt;
        }();
        if (!column)
        {
            response.Clear();
            return fail(call, interfaces::StatusCode::eInvalidArgument,
                        "A change-wait read selects '__sp:runState', '__sp:runUntilNs' or '__sp:failure'");
        }
        set->add_attributes(name);
        encoded = protocol::encodeValues(*column, *set->add_columns());
    }
    if (!encoded)
    {
        response.Clear();
        return protocol::failServerCall(call, encoded.getError());
    }
    call.addTrailer(protocol::g_kChangeVersionMetadata, std::to_string(version));
    if (answered)
    {
        *answered = version;
    }
    return protocol::CallStatus{};
}

void ControlRoute::close()
{
    m_closed = true;
}

uint64_t ControlRoute::getRejectedRunUntilCount() const
{
    return m_rejectedRunUntil.load();
}

interfaces::Result<void> ControlRoute::_enact(std::optional<progression::RunState> state, std::optional<int64_t> runUntil)
{
    const auto play = [this]() -> interfaces::Result<void>
    {
        auto moved = m_control->runUntil(std::nullopt);
        return moved ? interfaces::Result<void>() : interfaces::Unexpected(moved.getError());
    };
    // A run-until time: from a pause, a time at or before the pause time changes nothing and is counted as
    // rejected; otherwise it starts a paused run, or moves the target of the run in progress, including one still
    // pausing, which raises an earlier time to the pause time.
    const auto runTo = [this](int64_t target) -> interfaces::Result<void>
    {
        if (m_simulation->getState() != interfaces::SimulationState::eRunning && target <= m_simulation->getCurrentTime())
        {
            ++m_rejectedRunUntil;
            return {};
        }
        auto moved = m_control->runUntil(target);
        return moved ? interfaces::Result<void>() : interfaces::Unexpected(moved.getError());
    };
    const bool noRunUntil = runUntil == progression::g_kNoRunUntilNs;
    switch (state.value_or(progression::RunState::eFailed))
    {
    case progression::RunState::eRunning:
        // A play writes `running` with no run-until time; with one, the run resumes toward it.
        return runUntil && !noRunUntil ? runTo(*runUntil) : play();
    case progression::RunState::ePaused:
    {
        // The state and the run-until time are enacted in write order: pause, then run to the time.
        auto paused = m_control->pause();
        if (!paused || !runUntil || noRunUntil)
        {
            return paused;
        }
        return runTo(*runUntil);
    }
    case progression::RunState::eStopped:
        // A stopped run takes no run-until time.
        m_simulation->stop();
        return {};
    case progression::RunState::eFailed:
        // No state, as a `failed` command is refused: the run-until time alone.
        break;
    }
    if (!runUntil)
    {
        return {};
    }
    // No run-until time alone resumes only a run whose requested state is `running`.
    if (noRunUntil)
    {
        return m_requestedState == progression::RunState::eRunning ? play() : interfaces::Result<void>();
    }
    return runTo(*runUntil);
}

std::optional<protocol::CallStatus> ControlRoute::_runEnd(protocol::IServerCall& call)
{
    switch (m_simulation->getState())
    {
    case interfaces::SimulationState::eCompleted:
        return protocol::failParticipantCall(call, failure(interfaces::StatusCode::eStopped, "The simulation stopped"));
    case interfaces::SimulationState::eFailed:
    {
        const auto timing = m_control->inspectTiming();
        auto status = timing && timing.getValue().failure ?
                          *timing.getValue().failure :
                          failure(interfaces::StatusCode::eInternalError, "The simulation failed");
        status.details[std::string(interfaces::details::g_kRunFailedDetail)] = true;
        return protocol::failParticipantCall(call, status);
    }
    default:
        return std::nullopt;
    }
}

std::pair<ControlRoute::Values, int64_t> ControlRoute::_observe(
    std::optional<interfaces::Result<interfaces::SimulationTiming>>& snapshot)
{
    // One reader at a time, so a reader cannot publish its snapshot after a later one's, with a later version.
    std::lock_guard<std::mutex> observing(m_observeMutex);
    std::unique_lock<std::mutex> lock(m_mutex);
    Values values;
    for (;;)
    {
        // A closed route answers UNAVAILABLE whatever it reads, so a reader that queued behind another reads nothing.
        if (m_closed)
        {
            return { m_published, m_version };
        }
        // The snapshot is read without the lock, as a joined control reads it from its host over the network. A
        // command taken meanwhile could be published with a snapshot from before it, which would tell its client the
        // command took effect; the snapshot is then read again.
        const auto commands = m_commands;
        lock.unlock();
        // Replaced by emplace(), as MSVC cannot assign a Result of SimulationTiming.
        const auto& timing = snapshot.emplace(m_control->inspectTiming());
        values = Values{};
        const auto state = timing ? timing.getValue().state : m_simulation->getState();
        const auto current = timing ? timing.getValue().currentTime : m_simulation->getCurrentTime();
        switch (state)
        {
        case interfaces::SimulationState::eRunning:
            values.runState = std::string(progression::getRunStateToken(progression::RunState::eRunning));
            values.runUntilNs = timing && timing.getValue().activeTarget ? *timing.getValue().activeTarget :
                                                                           progression::g_kNoRunUntilNs;
            break;
        case interfaces::SimulationState::eCompleted:
            values.runState = std::string(progression::getRunStateToken(progression::RunState::eStopped));
            values.runUntilNs = current;
            break;
        case interfaces::SimulationState::eFailed:
            values.runState = std::string(progression::getRunStateToken(progression::RunState::eFailed));
            values.runUntilNs = current;
            values.failure = timing && timing.getValue().failure ? timing.getValue().failure->message :
                                                                   std::string("The simulation failed");
            break;
        default:
            values.runState = std::string(progression::getRunStateToken(progression::RunState::ePaused));
            values.runUntilNs = current;
            break;
        }
        lock.lock();
        if (commands == m_commands)
        {
            break;
        }
    }
    if (m_version == 0 || !(values == m_published))
    {
        m_published = values;
        ++m_version;
    }
    return { m_published, m_version };
}

} // namespace simulation
} // namespace server
} // namespace isaacsim
