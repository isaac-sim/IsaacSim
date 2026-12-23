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

#include "JoinedSimulation.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/ISimulationControl.hpp>
#include <isaacsim/common/interfaces/ISimulationView.hpp>
#include <isaacsim/common/interfaces/IWaitHandle.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/common/interfaces/details/IParticipantWorker.hpp>
#include <isaacsim/common/interfaces/details/IRunBoundData.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/common/ovstage/TransformJournal.hpp>
#include <isaacsim/common/ovstage/details/NativeOutputAttribution.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/context/remote/RemoteContext.hpp>
#include <isaacsim/context/remote/RemoteExecutionEndpoint.hpp>
#include <isaacsim/context/remote/RemoteSimulationControl.hpp>
#include <isaacsim/context/remote/RemoteSimulationData.hpp>
#include <isaacsim/protocol/ovsim/Metadata.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

#if defined(__GLIBCXX__)
#    include <cxxabi.h> // IWYU pragma: keep
#endif

namespace isaacsim
{
namespace context
{
namespace remote
{

class RemoteExecution;

namespace
{

namespace details = interfaces::details;
namespace protocol = isaacsim::protocol::ovsim;

using details::ActivationOutcome;
using details::ActivationReply;
using details::ExecutionCallContext;
using details::IExecutionEndpoint;

/** @brief World matrix that a stage derives from the local transforms when its write floor advances. */
constexpr std::string_view g_kDerivedWorldMatrix = "omni:fabric:worldMatrix";

interfaces::Unexpected failure(interfaces::StatusCode code, std::string message)
{
    return interfaces::Unexpected(interfaces::Status{ code, std::move(message), {} });
}

/**
 * @brief Run access of a joined participant's local stage.
 * @details It gives each run of the local copy an identity, and makes the stage's simulation the only one, while
 * refusing external attribute writes, which cannot be applied to the authoritative host here.
 */
class CompanionRunAccess final : public isaacsim::usd::ovstage::IRunAccess
{
public:
    interfaces::Result<void> writeInput(const interfaces::Query& /*paths*/,
                                        std::string_view /*attribute*/,
                                        const interfaces::Values& /*values*/,
                                        std::optional<interfaces::Timestamp> /*time*/) override
    {
        return _refuseWrites();
    }

    interfaces::Result<void> writeInputBatch(const std::vector<interfaces::AttributeWrite>& /*writes*/,
                                             std::optional<interfaces::Timestamp> /*time*/) override
    {
        return _refuseWrites();
    }

    /**
     * @brief A lease that excludes nothing: the host's simulation runs elsewhere, so nothing here can hold it off.
     * Contexts serve the copy as without a simulation, so it reports no run.
     */
    interfaces::Result<isaacsim::usd::ovstage::RunLease> acquire() override
    {
        return isaacsim::usd::ovstage::RunLease(nullptr, false);
    }

private:
    static interfaces::Unexpected _refuseWrites()
    {
        return failure(interfaces::StatusCode::ePreconditionFailed,
                       "External attribute writes to a joined participant's local stage are not supported");
    }
};

/** @brief Whether two optional rates are the same frequency. */
bool sameRate(const std::optional<interfaces::RationalRate>& left, const std::optional<interfaces::RationalRate>& right)
{
    if (!left || !right)
    {
        return left.has_value() == right.has_value();
    }
    const auto reduce = [](interfaces::RationalRate rate)
    {
        const auto divisor = std::gcd(rate.numerator, rate.denominator);
        return divisor == 0 ? rate : interfaces::RationalRate{ rate.numerator / divisor, rate.denominator / divisor };
    };
    const auto a = reduce(*left);
    const auto b = reduce(*right);
    return a.numerator == b.numerator && a.denominator == b.denominator;
}

/** @brief What this process attached a participant with, which the host's binding must agree with. */
struct Expected
{
    std::string identity;
    uint32_t position{ 0 };
    bool reactive{ false };
    std::vector<std::string> producers;
    /** @brief Whether the participant can publish at an output rate; false for a native one without support. */
    bool supportsOutputRate{ true };
    /** @brief Output rate this process attached the participant with; no value to accept the host's. */
    std::optional<interfaces::RationalRate> outputRate;
    /** @brief For a view: its rate, latency, and whether it has an initialization activation; unchecked otherwise. */
    bool view{ false };
    /**
     * @brief For a view participant this process drives itself: its activations follow its own next activation times,
     * as a host participant's do, so the binding's rate is not compared.
     */
    bool driven{ false };
    std::optional<interfaces::RationalRate> rate;
    interfaces::Duration latency{ 0 };
    bool initialization{ false };
};

/** @brief Check the host's binding of a participant against how this process attached it. */
interfaces::Result<void> checkBinding(const details::EndpointBinding& binding, const Expected& expected)
{
    const auto mismatch = [&](const std::string& what)
    {
        return failure(
            interfaces::StatusCode::eInvalidArgument,
            "Participant '" + expected.identity + "' is attached with another " + what + " than the host binds it with");
    };
    if (expected.outputRate && !sameRate(binding.outputRate, expected.outputRate))
    {
        return mismatch("output rate");
    }
    if (binding.outputRate && !expected.supportsOutputRate)
    {
        return failure(interfaces::StatusCode::eNotSupported, "This native participant does not support an output rate");
    }
    if (binding.position != expected.position)
    {
        return mismatch("position");
    }
    if (binding.reactive != expected.reactive)
    {
        return mismatch("activation mode");
    }
    auto producers = binding.producers;
    auto attached = expected.producers;
    std::sort(producers.begin(), producers.end());
    std::sort(attached.begin(), attached.end());
    if (producers != attached)
    {
        return mismatch("set of trigger producers");
    }
    if (!expected.view && !binding.initializationOrdinal)
    {
        return failure(interfaces::StatusCode::eInvalidArgument,
                       "Native participant '" + expected.identity +
                           "' publishes its initial state at its initialization activation: attach it on the host "
                           "with an initialization activation");
    }
    if (expected.view)
    {
        if (!expected.reactive && !expected.driven && !sameRate(binding.rate, expected.rate))
        {
            return mismatch("rate");
        }
        if (binding.latencyMin != expected.latency)
        {
            return mismatch("latency");
        }
        if (binding.initializationOrdinal.has_value() != expected.initialization)
        {
            return mismatch("initialization activation");
        }
    }
    return {};
}

/** @brief Whether a call's failure reports the end of the run: a normal stop, or the run's failure. */
bool endsRun(const interfaces::Status& status)
{
    const auto marker = status.details.find(std::string(details::g_kRunFailedDetail));
    return status.code == interfaces::StatusCode::eStopped ||
           (marker != status.details.end() && marker->second == interfaces::DetailValue(true));
}

/** @brief How a participant's part ends after a call failed: normally when the call reports the run's end. */
interfaces::Result<void> partEnded(interfaces::Status status)
{
    if (endsRun(status))
    {
        return {};
    }
    return interfaces::Unexpected(std::move(status));
}

/**
 * @brief The deadline a participant's requested next activation time sends to the host: the wire reserves the largest
 * time for "no deadline", so a participant that requests it fails instead of leaving the schedule unnoticed.
 */
interfaces::Result<interfaces::Timestamp> requestedDeadline(interfaces::Timestamp next)
{
    if (next == details::progression::g_kNoDeadlineNs)
    {
        return failure(interfaces::StatusCode::eInvalidArgument,
                       "A participant's next activation time must be earlier than the largest time, which the host "
                       "reserves for a participant without a deadline");
    }
    return next;
}

/** @brief Attributes read together, of one prim list. */
struct InputGroup
{
    std::vector<std::string> paths;
    std::vector<std::string> attributes;
};

/** @brief What the sync last wrote of one attribute of a group, and the ordinal through which it still holds. */
struct Written
{
    std::vector<std::string> paths;
    interfaces::Values values;
    uint64_t ordinal = 0;
};

/** @brief Whether two arrays hold the same bytes; arrays off the CPU or not contiguous never compare equal. */
bool sameBytes(const common::array::Array& left, const common::array::Array& right)
{
    if (!left.device().isCpu() || !right.device().isCpu() || !left.isContiguous() || !right.isContiguous() ||
        left.dtype() != right.dtype() || left.shape() != right.shape() || left.nbytes() != right.nbytes())
    {
        return false;
    }
    return left.nbytes() == 0 || std::memcmp(left.data(), right.data(), left.nbytes()) == 0;
}

/**
 * @brief Whether two values are the same, comparing numbers by their bytes, so `-0.0` and `0.0` differ and a NaN
 * equals only the same NaN. Multi-array values, which the host never sends, never compare equal.
 */
bool sameValues(const interfaces::Values& left, const interfaces::Values& right)
{
    if (left.getTypeName() != right.getTypeName() || left.getStorage().index() != right.getStorage().index())
    {
        return false;
    }
    return std::visit(
        [&](const auto& held)
        {
            using Type = std::decay_t<decltype(held)>;
            if constexpr (std::is_same_v<Type, interfaces::Values::ArrayList>)
            {
                return false;
            }
            else if constexpr (std::is_same_v<Type, common::array::Array>)
            {
                return sameBytes(held, std::get<Type>(right.getStorage()));
            }
            else
            {
                return held == std::get<Type>(right.getStorage());
            }
        },
        left.getStorage());
}

/**
 * @brief Merge inputs by attribute, each prim once in first-seen order, then group the attributes whose prims are the
 * same set, in whatever order, so each group is one read of the first such attribute's prim list. Attributes without
 * prims are dropped.
 */
std::vector<InputGroup> groupInputs(const std::vector<common::ovstage::NativeInput>& inputs)
{
    struct Merged
    {
        std::vector<std::string> paths;
        std::unordered_set<std::string> seen;
    };
    std::vector<std::string> order;
    std::unordered_map<std::string, Merged> merged;
    for (const auto& input : inputs)
    {
        auto [found, added] = merged.try_emplace(input.attribute);
        if (added)
        {
            order.push_back(input.attribute);
        }
        auto& attribute = found->second;
        for (const auto& path : input.paths)
        {
            if (attribute.seen.insert(path).second)
            {
                attribute.paths.push_back(path);
            }
        }
    }
    std::vector<InputGroup> groups;
    // The sorted prims of each group, in step with `groups`.
    std::vector<std::vector<std::string>> sets;
    for (auto& name : order)
    {
        auto& paths = merged.at(name).paths;
        if (paths.empty())
        {
            continue;
        }
        auto set = paths;
        std::sort(set.begin(), set.end());
        const auto found = std::find(sets.begin(), sets.end(), set);
        const auto index = static_cast<size_t>(found - sets.begin());
        if (found == sets.end())
        {
            sets.push_back(std::move(set));
            groups.push_back({ std::move(paths), {} });
        }
        groups[index].attributes.push_back(std::move(name));
    }
    return groups;
}

/** @brief Call participant code, converting a thrown exception to a failure attributed to the participant. */
template <class Call>
auto guarded(const std::string& identity, Call&& call) -> decltype(call())
{
    const auto attributed = [&](interfaces::Status status)
    {
        status.details.insert_or_assign("participant", identity);
        return interfaces::Unexpected(std::move(status));
    };
    try
    {
        return call();
    }
    catch (const interfaces::StatusError& error)
    {
        return attributed(error.getStatus());
    }
    catch (const std::exception& error)
    {
        return attributed({ interfaces::StatusCode::eInternalError,
                            "Participant '" + identity + "' threw: " + std::string(error.what()),
                            {} });
    }
#if defined(__GLIBCXX__)
    catch (const abi::__forced_unwind&)
    {
        throw;
    }
#endif
    catch (...)
    {
        return attributed({ interfaces::StatusCode::eInternalError, "Participant '" + identity + "' threw", {} });
    }
}

/**
 * @class CheckedEndpoint
 * @brief A participant's remote endpoint, which checks the host's binding when it first opens and tells the execution
 * when the participant takes part and when the run ends.
 */
class CheckedEndpoint final : public IExecutionEndpoint
{
public:
    CheckedEndpoint(std::weak_ptr<RemoteExecution> owner,
                    std::shared_ptr<RemoteExecutionEndpoint> endpoint,
                    Expected expected)
        : m_owner(std::move(owner)), m_endpoint(std::move(endpoint)), m_expected(std::move(expected))
    {
    }

    /**
     * @brief Report the participant's permanent failure to the host, which fails its run, once. Nothing is reported
     * before the participant passed the host's run barrier, as the host has no run to fail yet.
     */
    void reportFailure(const std::string& message)
    {
        if (m_barrierPassed.load() && !m_reported.exchange(true))
        {
            (void)m_endpoint->participantFailed(message);
        }
    }

    /** @brief End this participant's part: report a failure to the host if given, then end parked calls. */
    void leave(const std::optional<std::string>& failure)
    {
        if (failure)
        {
            reportFailure(*failure);
        }
        m_left = true;
        m_endpoint->close();
    }

    interfaces::Result<bool> open(const ExecutionCallContext& context) override;

    interfaces::Result<void> stageWrite(const interfaces::Query& paths,
                                        std::string_view attribute,
                                        const interfaces::Values& values,
                                        std::optional<interfaces::Timestamp> time) override
    {
        return m_endpoint->stageWrite(paths, attribute, values, time);
    }

    interfaces::Result<interfaces::AttributeTable> readAttributes(const interfaces::Query& paths,
                                                                  const std::vector<std::string>& attributes,
                                                                  std::optional<interfaces::Timestamp> time) override
    {
        return m_endpoint->readAttributes(paths, attributes, time);
    }

    interfaces::Result<void> stageStructure(const std::vector<std::string>& paths, const std::string& source) override
    {
        return m_endpoint->stageStructure(paths, source);
    }

    interfaces::Result<void> write(const details::StepWrite& step, const ExecutionCallContext& context) override
    {
        if (m_left.load())
        {
            return _stopped();
        }
        return _observed(m_endpoint->write(step, context));
    }

    interfaces::Result<ActivationReply> waitForActivation(const ExecutionCallContext& context) override;

    interfaces::Result<interfaces::Values> read(const interfaces::Query& paths,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> time) override
    {
        return m_endpoint->read(paths, attribute, time);
    }

    /** @copydoc RemoteExecutionEndpoint::readAttributesPresent */
    interfaces::Result<std::vector<PresentValues>> readAttributesPresent(const std::vector<std::string>& paths,
                                                                         const std::vector<std::string>& attributes)
    {
        return m_endpoint->readAttributesPresent(paths, attributes);
    }

    interfaces::Timestamp getCurrentTime() const override
    {
        return m_endpoint->getCurrentTime();
    }

    std::optional<interfaces::Timestamp> getOutputTime() const override
    {
        return m_endpoint->getOutputTime();
    }

    interfaces::Result<details::EndpointBinding> getBinding() const override
    {
        return m_endpoint->getBinding();
    }

    uint64_t getEpoch() const override
    {
        return m_endpoint->getEpoch();
    }

    interfaces::Result<void> participantFailed(std::string_view message) override
    {
        return m_endpoint->participantFailed(message);
    }

    void close() noexcept override
    {
        m_endpoint->close();
    }

private:
    /** @brief The failure that ended this process's part, marked as the run's failure, or no value. */
    std::optional<interfaces::Status> _failure() const;

    /** @brief The error of a call after this process's part ended: eStopped after a normal end, else the failure. */
    interfaces::Unexpected _stopped() const;

    /** @brief A call's result, after telling the execution of an end of the run it reports. */
    template <class Result>
    Result _observed(Result result);

    std::weak_ptr<RemoteExecution> m_owner;
    std::shared_ptr<RemoteExecutionEndpoint> m_endpoint;
    Expected m_expected;
    std::atomic<bool> m_checked{ false };
    /** @brief Set once the host answered the run barrier, so it has a run that a failure report fails. */
    std::atomic<bool> m_barrierPassed{ false };
    std::atomic<bool> m_reported{ false };
    std::atomic<bool> m_left{ false };
};

/**
 * @brief The endpoint that the view of a view participant this process drives sees: the participant's checked endpoint,
 * which the worker steps itself, with the host's refusals that the participant route would report only after the
 * activation. Data calls need an open activation, so a call from initialize() is refused at the call, and an explicit
 * output time must be the activation's, as the host refuses it at the call.
 */
class DrivenViewEndpoint final : public IExecutionEndpoint
{
public:
    explicit DrivenViewEndpoint(std::shared_ptr<CheckedEndpoint> endpoint) : m_endpoint(std::move(endpoint))
    {
    }

    /** @brief Open or end the participant's data access, around each execute(). */
    void setActive(bool active)
    {
        m_active = active;
    }

    /** @brief Refuse every later data call as closed, once the execution released the participant. */
    void retire()
    {
        m_active = false;
        m_retired = true;
    }

    interfaces::Result<bool> open(const ExecutionCallContext& /*context*/) override
    {
        return _hostDriven();
    }

    interfaces::Result<void> stageWrite(const interfaces::Query& paths,
                                        std::string_view attribute,
                                        const interfaces::Values& values,
                                        std::optional<interfaces::Timestamp> time) override
    {
        if (auto inactive = _inactive())
        {
            return interfaces::Unexpected(std::move(*inactive));
        }
        if (time && *time != m_endpoint->getCurrentTime())
        {
            // As the host refuses it.
            return failure(interfaces::StatusCode::eNotSupported, "Writes are published at the activation time");
        }
        return m_endpoint->stageWrite(paths, attribute, values, time);
    }

    interfaces::Result<void> stageStructure(const std::vector<std::string>& paths, const std::string& source) override
    {
        if (auto inactive = _inactive())
        {
            return interfaces::Unexpected(std::move(*inactive));
        }
        return m_endpoint->stageStructure(paths, source);
    }

    interfaces::Result<void> write(const details::StepWrite& /*step*/, const ExecutionCallContext& /*context*/) override
    {
        return _hostDriven();
    }

    interfaces::Result<ActivationReply> waitForActivation(const ExecutionCallContext& /*context*/) override
    {
        return _hostDriven();
    }

    interfaces::Result<interfaces::Values> read(const interfaces::Query& paths,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> time) override
    {
        if (auto inactive = _inactive())
        {
            return interfaces::Unexpected(std::move(*inactive));
        }
        return m_endpoint->read(paths, attribute, time);
    }

    interfaces::Result<interfaces::AttributeTable> readAttributes(const interfaces::Query& paths,
                                                                  const std::vector<std::string>& attributes,
                                                                  std::optional<interfaces::Timestamp> time) override
    {
        if (auto inactive = _inactive())
        {
            return interfaces::Unexpected(std::move(*inactive));
        }
        return m_endpoint->readAttributes(paths, attributes, time);
    }

    interfaces::Timestamp getCurrentTime() const override
    {
        return m_endpoint->getCurrentTime();
    }

    std::optional<interfaces::Timestamp> getOutputTime() const override
    {
        return m_endpoint->getOutputTime();
    }

    interfaces::Result<details::EndpointBinding> getBinding() const override
    {
        return m_endpoint->getBinding();
    }

    uint64_t getEpoch() const override
    {
        return m_endpoint->getEpoch();
    }

    interfaces::Result<void> participantFailed(std::string_view /*message*/) override
    {
        // The worker reports the participant's failures; a view participant reports one by failing execute().
        return _hostDriven();
    }

    void close() noexcept override
    {
        // The view's destruction closes its endpoint: end the participant's data access, but leave the checked
        // endpoint, which the worker and the execution's teardown own, open.
        m_active = false;
    }

private:
    static interfaces::Unexpected _hostDriven()
    {
        return failure(interfaces::StatusCode::ePreconditionFailed, "The host advances a callback participant's view");
    }

    std::optional<interfaces::Status> _inactive() const
    {
        if (m_active.load())
        {
            return std::nullopt;
        }
        if (m_retired.load())
        {
            return interfaces::Status{ interfaces::StatusCode::eUnavailable,
                                       "The participant was closed; its view no longer reaches the run",
                                       {} };
        }
        return interfaces::Status{ interfaces::StatusCode::ePreconditionFailed,
                                   "A participant of a joined simulation has no data access outside its activations, "
                                   "such as in initialize(): read and write in its first activation",
                                   {} };
    }

    std::shared_ptr<CheckedEndpoint> m_endpoint;
    std::atomic<bool> m_active{ false };
    std::atomic<bool> m_retired{ false };
};

} // namespace

/**
 * @class RemoteExecution
 * @brief The execution of a simulation that another process hosts: participants of this process take part in the
 * host's run over its World State service, and its context's writes reach the host's run through it (JoinedWriter).
 */
class RemoteExecution final : public details::IExecution, public std::enable_shared_from_this<RemoteExecution>
{
public:
    RemoteExecution(RemoteContextConfig config,
                    std::shared_ptr<RemoteSimulationData> data,
                    std::shared_ptr<RemoteSimulationControl> control,
                    StageProvider stage,
                    JoinClosed closed)
        : m_config(std::move(config)),
          m_data(std::move(data)),
          m_control(std::move(control)),
          m_closed(std::move(closed)),
          m_stage(std::move(stage))
    {
    }

    ~RemoteExecution() override
    {
        // The last reference may be released on a native worker, which cannot join itself: it lets its own thread
        // go, and finishes once this returns. A destructor has no one to report a failed close to.
        (void)_teardown(false, true);
    }

    interfaces::Result<void> setViewFactory(ViewFactory factory) override
    {
        // Makes the views of the view participants this execution drives itself.
        std::lock_guard<std::mutex> lock(m_mutex);
        m_viewFactory = std::move(factory);
        return {};
    }

    interfaces::Result<void> create() override
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_state != interfaces::SimulationState::eCreated)
        {
            return failure(interfaces::StatusCode::ePreconditionFailed, "The simulation was already created");
        }
        m_state = interfaces::SimulationState::ePaused;
        m_changed.notify_all();
        return {};
    }

    interfaces::Result<void> attach(std::string identity,
                                    bool reactive,
                                    uint32_t position,
                                    std::vector<std::string> producers,
                                    bool initialization = false,
                                    std::optional<interfaces::RationalRate> outputRate = std::nullopt) override
    {
        if (auto period = details::progression::normalizeOutputRate(outputRate); !period)
        {
            return interfaces::Unexpected(period.getError());
        }
        auto attachment = std::make_shared<Attachment>();
        attachment->expected.outputRate = outputRate;
        attachment->expected.identity = std::move(identity);
        attachment->expected.position = position;
        attachment->expected.reactive = reactive;
        attachment->expected.producers = std::move(producers);
        attachment->expected.view = true;
        attachment->expected.initialization = initialization;
        return _add(std::move(attachment));
    }

    interfaces::Result<void> attach(std::string identity,
                                    std::shared_ptr<interfaces::IParticipant> participant,
                                    uint32_t position,
                                    bool reactive,
                                    std::vector<std::string> producers,
                                    std::optional<interfaces::RationalRate> outputRate = std::nullopt) override
    {
        if (!participant)
        {
            return failure(interfaces::StatusCode::eInvalidArgument, "Native participant is null");
        }
        auto* native = dynamic_cast<common::ovstage::IOrdinalParticipant*>(participant.get());
        if (!native)
        {
            return _attachView(
                std::move(identity), std::move(participant), position, reactive, std::move(producers), outputRate);
        }
        if (m_config.stageFree)
        {
            return failure(interfaces::StatusCode::eNotSupported, "A native participant requires a local stage");
        }
        // Once attached, the stage stays open until teardown releases the participant, even if the context lets it go.
        auto stage = m_stage();
        if (!stage)
        {
            return failure(interfaces::StatusCode::ePreconditionFailed,
                           "A native participant runs on the context's stage: finalize the context before attaching it");
        }
        if (reactive)
        {
            // The host's activation replies do not say whether a producer triggered an activation, which a reactive
            // native participant is told.
            return failure(interfaces::StatusCode::eNotSupported,
                           "A native participant of a remote simulation runs at a fixed rate");
        }
        if (auto period = details::progression::normalizeOutputRate(outputRate); !period)
        {
            return interfaces::Unexpected(period.getError());
        }
        auto attachment = std::make_shared<Attachment>();
        attachment->expected.outputRate = outputRate;
        attachment->expected.identity = std::move(identity);
        attachment->expected.position = position;
        attachment->expected.reactive = reactive;
        attachment->expected.producers = std::move(producers);
        attachment->participant = std::move(participant);
        attachment->native = native;
        attachment->expected.supportsOutputRate = native->supportsOutputRate();
        if (outputRate && !attachment->expected.supportsOutputRate)
        {
            return failure(interfaces::StatusCode::eNotSupported, "Ordinal participant does not support an output rate");
        }
        try
        {
            attachment->population = native->getStagePopulation();
        }
        catch (const std::exception& error)
        {
            return failure(
                interfaces::StatusCode::eInternalError, "Participant '" + attachment->expected.identity +
                                                            "' threw naming its stage population: " + error.what());
        }
        attachment->stage = std::move(*stage);
        return _add(std::move(attachment));
    }

    interfaces::Result<std::shared_ptr<IExecutionEndpoint>> bind(const interfaces::SimulationViewContext& context) override
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_state == interfaces::SimulationState::eCreated || _terminal())
        {
            return failure(interfaces::StatusCode::ePreconditionFailed, "Bind views on a nonterminal simulation");
        }
        const auto found = m_attachments.find(context.identity);
        if (found == m_attachments.end())
        {
            return failure(interfaces::StatusCode::eNotFound, "Unknown participant");
        }
        auto& attachment = *found->second;
        if (attachment.expected.driven)
        {
            return failure(interfaces::StatusCode::eInvalidArgument,
                           "The simulation drives participant '" + context.identity + "'; it has no view to bind");
        }
        if (attachment.participant)
        {
            return failure(interfaces::StatusCode::eInvalidArgument, "A native participant has no application view");
        }
        if (attachment.endpoint)
        {
            return failure(interfaces::StatusCode::eAlreadyExists, "Participant already has a view");
        }
        if (attachment.expected.reactive == context.rate.has_value())
        {
            return failure(
                interfaces::StatusCode::eInvalidArgument, "View rate must match the attachment's activation mode");
        }
        attachment.expected.rate = context.rate;
        attachment.expected.latency = context.latency.value_or(interfaces::Duration(0));
        auto endpoint = _connect(attachment.expected);
        if (!endpoint)
        {
            return interfaces::Unexpected(std::move(endpoint.getError()));
        }
        attachment.endpoint = endpoint.getValue();
        return std::shared_ptr<IExecutionEndpoint>(endpoint.getValue());
    }

    interfaces::Result<std::optional<interfaces::Timestamp>> start(std::optional<interfaces::Duration> duration) override
    {
        if (auto refused = _refusesControl())
        {
            return interfaces::Unexpected(std::move(*refused));
        }
        if (!duration)
        {
            auto played = m_control->play();
            if (!played)
            {
                return interfaces::Unexpected(std::move(played.getError()));
            }
            return std::optional<interfaces::Timestamp>{};
        }
        if (duration->count() <= 0)
        {
            return failure(interfaces::StatusCode::eInvalidArgument,
                           "Step duration must be positive and its target representable");
        }
        // A bounded run goes from where the paused run stands, which its run-until time reports. The state is read,
        // then the command sent, so with several controllers another one may start the run in between: the protocol
        // has no command that starts a run only if it is paused.
        auto run = _readPaused();
        if (!run)
        {
            return interfaces::Unexpected(std::move(run.getError()));
        }
        const auto from = *run.getValue().runUntil;
        if (from > std::numeric_limits<interfaces::Timestamp>::max() - duration->count())
        {
            return failure(interfaces::StatusCode::eInvalidArgument,
                           "Step duration must be positive and its target representable");
        }
        const auto target = from + duration->count();
        _recordBaseline(target, run.getValue());
        auto ran = m_control->runUntil(target);
        if (!ran)
        {
            return interfaces::Unexpected(std::move(ran.getError()));
        }
        return std::optional<interfaces::Timestamp>{ target };
    }

    interfaces::Result<void> startTo(interfaces::Timestamp target) override
    {
        if (auto refused = _refusesControl())
        {
            return interfaces::Unexpected(std::move(*refused));
        }
        auto run = _readPaused();
        if (!run)
        {
            return interfaces::Unexpected(std::move(run.getError()));
        }
        // The control route takes a target at or before the pause time as a command that changes nothing; a local
        // simulation refuses it, and so does this one.
        if (target <= *run.getValue().runUntil)
        {
            return failure(interfaces::StatusCode::eInvalidArgument,
                           "The run target must be later than the current time of a paused simulation");
        }
        _recordBaseline(target, run.getValue());
        return m_control->runUntil(target);
    }

    interfaces::Result<std::unique_ptr<interfaces::IWaitHandle>> stepToAsync(
        interfaces::Timestamp target, std::function<void(interfaces::Result<void>)> completion) override
    {
        if (auto refused = refuseClosedJoin(*m_closed))
        {
            return interfaces::Unexpected(std::move(*refused));
        }
        if (!completion)
        {
            return failure(interfaces::StatusCode::eInvalidArgument, "Completion callback is empty");
        }
        if (auto started = startTo(target); !started)
        {
            return interfaces::Unexpected(std::move(started.getError()));
        }
        auto wait = std::make_shared<ControlWait::State>();
        wait->completion = std::move(completion);
        std::unique_ptr<interfaces::IWaitHandle> handle = std::make_unique<ControlWait>(wait);
        // The waiter keeps this execution alive and lets its thread go, so a completion that releases the
        // simulation does not join its own thread; close() waits for it instead.
        const auto baseline = _baselineFor(target);
        std::unique_lock<std::mutex> lock(m_mutex);
        if (m_leaving)
        {
            // The host took the step, so it completes, with this process's outcome; close() may already have waited
            // for the waiters, so no waiter starts once this process left the run.
            lock.unlock();
            ControlWait::finish(*wait, _ownOutcome());
            return handle;
        }
        std::lock_guard<std::mutex> waitersLock(m_waiters->mutex);
        std::thread waiter(
            [self = shared_from_this(), waiters = m_waiters, target, baseline, wait]() mutable
            {
                ControlWait::finish(*wait, self->_waitForTarget(target, baseline, &wait->stopWaiting));
                // This execution is released before the waiter leaves the set close() waits on, so once a close()
                // outside a completion returns no waiter holds it: its teardown never runs on a waiter the process
                // may outlive.
                wait.reset();
                self.reset();
                std::lock_guard<std::mutex> leaving(waiters->mutex);
                waiters->threads.erase(std::this_thread::get_id());
                waiters->left.notify_all();
            });
        // Registered under the lock the waiter takes to leave, so it cannot leave first.
        m_waiters->threads.insert(waiter.get_id());
        waiter.detach();
        return handle;
    }

    interfaces::Result<std::optional<interfaces::Timestamp>> runUntil(std::optional<interfaces::Timestamp> target) override
    {
        if (auto refused = _refusesControl())
        {
            return interfaces::Unexpected(std::move(*refused));
        }
        if (target)
        {
            // As startTo(): a target at or before the pause time is refused, as a local simulation refuses it.
            auto before = m_control->readRunState();
            if (!before)
            {
                return interfaces::Unexpected(std::move(before.getError()));
            }
            if (before.getValue().state == interfaces::SimulationState::ePaused && before.getValue().runUntil &&
                *target <= *before.getValue().runUntil)
            {
                return failure(interfaces::StatusCode::eInvalidArgument,
                               "The run target must be later than the current time of a paused simulation");
            }
        }
        auto ran = target ? m_control->runUntil(*target) : m_control->play();
        if (!ran)
        {
            return interfaces::Unexpected(std::move(ran.getError()));
        }
        if (!target)
        {
            return std::optional<interfaces::Timestamp>{};
        }
        // The host may have raised the target to the earliest time its run can stop at.
        auto run = m_control->readRunState();
        if (!run)
        {
            return interfaces::Unexpected(std::move(run.getError()));
        }
        if (run.getValue().state == interfaces::SimulationState::eRunning && run.getValue().runUntil)
        {
            return run.getValue().runUntil;
        }
        // Paused, the run-until time is the time reached. Past the target, the host raised the target to it and has
        // already stopped there; otherwise the host enacts the command later, and stops at the target. With several
        // controllers, another one's command may come between this one and the read, which then reports theirs.
        const auto reached = run.getValue().runUntil;
        return std::optional<interfaces::Timestamp>{ reached && *reached > *target ? *reached : *target };
    }

    interfaces::Result<void> pause() override
    {
        if (auto refused = _refusesControl())
        {
            return interfaces::Unexpected(std::move(*refused));
        }
        return m_control->pause();
    }

    interfaces::Result<interfaces::SimulationTiming> waitForRunChange(const interfaces::SimulationTiming& seen,
                                                                      interfaces::Duration timeout) override
    {
        const auto deadline = interfaces::details::saturatedDeadline(timeout);
        for (;;)
        {
            const auto now = std::chrono::steady_clock::now();
            const auto slice = std::min<std::chrono::steady_clock::duration>(
                deadline > now ? deadline - now : std::chrono::steady_clock::duration::zero(), m_config.pollInterval);
            const auto run = _hostRun();
            // A read of the host's time ends with the wait; one that cannot read it observes no change.
            auto timing = run ? _timingOf(*run, deadline, seen.currentTime) : inspectTiming();
            if (interfaces::isRunChange(seen, timing) || now >= deadline)
            {
                return timing;
            }
            if (run && run->state != interfaces::SimulationState::eUnspecified)
            {
                // Without participants of its own, this process follows the host's run: the change is judged from one
                // read of it, and a change-wait read on that read's version answers once the host's run changes.
                const auto asked = std::chrono::steady_clock::now();
                const auto answered =
                    m_control->readRunState(run->version, std::chrono::ceil<std::chrono::milliseconds>(slice));
                // A new version, or an answer after the host waited as long as it may (its own cap can be shorter than
                // the slice), is judged again at once.
                if ((answered && answered.getValue().version != run->version) ||
                    std::chrono::steady_clock::now() - asked >= slice / 10)
                {
                    continue;
                }
                // A host that answered without a change at once, or failed at once, is read again once the slice
                // ends.
            }
            std::unique_lock<std::mutex> lock(m_mutex);
            if (run)
            {
                // The host is read again once the slice ends, or once this process leaves the run or takes part in it.
                m_changed.wait_until(lock, now + slice, [&] { return m_leaving || !m_attachments.empty(); });
                continue;
            }
            // This process's own state changes under its lock, which raises m_changed.
            m_changed.wait_for(
                lock, slice, [&] { return m_state != seen.state || m_failure.has_value() != seen.failure.has_value(); });
        }
    }

    interfaces::Result<void> waitForTarget(interfaces::Timestamp target) override
    {
        return _waitForTarget(target, _baselineFor(target), nullptr);
    }

    interfaces::Result<void> waitForEnd() override
    {
        {
            std::unique_lock<std::mutex> lock(m_mutex);
            if (!m_attachments.empty() || m_leaving || _terminal())
            {
                m_changed.wait(lock, [&] { return _terminal(); });
                if (m_failure)
                {
                    return interfaces::Unexpected(*m_failure);
                }
                return {};
            }
        }
        // Without participants of its own, this process sees the run end through the host's control route, unless it
        // leaves the run first.
        auto run = m_control->readRunState();
        while (run && run.getValue().state != interfaces::SimulationState::eCompleted &&
               run.getValue().state != interfaces::SimulationState::eFailed && !_leaving())
        {
            run = m_control->readRunState(run.getValue().version, m_config.pollInterval);
        }
        if (_leaving())
        {
            return _ownOutcome();
        }
        if (!run)
        {
            return run.getError().code == interfaces::StatusCode::eNotSupported ?
                       failure(interfaces::StatusCode::ePreconditionFailed,
                               "No participant of this process takes part, and the host accepts no control") :
                       interfaces::Result<void>(interfaces::Unexpected(std::move(run.getError())));
        }
        return _outcome(run.getValue());
    }

    interfaces::SimulationTiming inspectTiming() const override
    {
        // One observation has no earlier time to keep, so a time it cannot read is 0, as getCurrentTime() reports.
        if (auto run = _hostRun())
        {
            return _timingOf(*run);
        }
        interfaces::SimulationTiming timing;
        timing.currentTime = getCurrentTime();
        std::lock_guard<std::mutex> lock(m_mutex);
        timing.state = m_state;
        timing.failure = m_failure;
        return timing;
    }

    interfaces::Result<void> suspend(const std::string& /*identity*/) override
    {
        return _suspendNotSupported();
    }

    interfaces::Result<void> resume(const std::string& /*identity*/) override
    {
        return _suspendNotSupported();
    }

    interfaces::Result<bool> isSuspended(const std::string& /*identity*/) const override
    {
        return _suspendNotSupported();
    }

    void stop() override
    {
        // A host that accepts control ends its run normally; one that does not refuses, and this process's leaving
        // fails its run instead of stalling it, as the run waits for this process's participants. A fail() racing
        // this stop may reach the host first or second; either ends the host's run, as a local stop and fail race.
        // Leaving before the command would fail the host's run instead of stopping it.
        if (!_refusesControl())
        {
            (void)m_control->stop();
        }
        _end(std::nullopt, std::string("The participant's process stopped taking part in the run"));
    }

    void fail(interfaces::Status error) override
    {
        auto message = error.message;
        _end(std::move(error), std::move(message));
    }

    interfaces::Result<void> close(bool retryFailed) override
    {
        if (m_closingThread.load() == std::this_thread::get_id())
        {
            return failure(
                interfaces::StatusCode::ePreconditionFailed, "close() cannot be called from a participant's close()");
        }
        if (isOnExecutionThread())
        {
            return failure(
                interfaces::StatusCode::ePreconditionFailed, "A participant worker cannot close its own simulation");
        }
        // A participant released below may hold the last reference to the simulation, so this execution outlives it.
        const auto self = shared_from_this();
        // The asynchronous steps' waiters see this process leave at their current host read, and end; close() waits
        // for them and their completions, before the close lock. A completion that closes the simulation waits for no
        // waiter: another completion may wait for it, by cancelling its handle, and the teardown below does not touch
        // what the waiters use, which each keeps alive. From here on, the data calls of its context are refused,
        // also if the teardown fails.
        _end(std::nullopt, std::string("The participant's process stopped taking part in the run"), true);
        {
            std::unique_lock<std::mutex> lock(m_waiters->mutex);
            if (m_waiters->threads.count(std::this_thread::get_id()) == 0)
            {
                m_waiters->left.wait(lock, [&] { return m_waiters->threads.empty(); });
            }
        }
        // One closer at a time joins the workers and closes the participants.
        std::lock_guard<std::mutex> closing(m_closeMutex);
        const ClosingThread closingThread(m_closingThread);
        return _teardown(retryFailed, false);
    }

    interfaces::SimulationState getState() const override
    {
        if (auto run = _hostRun())
        {
            return run->state;
        }
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_state;
    }

    interfaces::Timestamp getCurrentTime() const override
    {
        return _readHostTime(std::nullopt).value_or(0);
    }

    interfaces::Result<void> writeInputBatch(const std::vector<interfaces::AttributeWrite>& writes)
    {
        if (auto left = _leftRun())
        {
            return interfaces::Unexpected(std::move(*left));
        }
        return m_data->writeBatch(writes);
    }

    bool isOnExecutionThread() const override
    {
        const auto self = std::this_thread::get_id();
        if (m_closingThread.load() == self)
        {
            return true;
        }
        std::lock_guard<std::mutex> lock(m_mutex);
        return std::any_of(m_attachments.begin(), m_attachments.end(),
                           [&](const auto& item) { return item.second->workerId == self; });
    }

    /** @brief The failure that ended this process's part in the run, or no value. */
    std::optional<interfaces::Status> getFailure() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_failure;
    }

    /** @brief A participant passed the host's run barrier with the binding it was attached with. */
    void participantOpened()
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_state == interfaces::SimulationState::ePaused)
        {
            m_state = interfaces::SimulationState::eRunning;
            m_changed.notify_all();
        }
    }

    /** @brief A participant saw the run end: normally with no value, else with its failure. */
    void runEnded(std::optional<interfaces::Status> error)
    {
        _end(std::move(error), std::nullopt);
    }

    /** @brief A participant's call failed; it may report the end of the run. */
    void callFailed(const interfaces::Status& status)
    {
        if (endsRun(status))
        {
            runEnded(status.code == interfaces::StatusCode::eStopped ? std::nullopt :
                                                                       std::optional<interfaces::Status>(status));
        }
    }

private:
    /** @brief Records the thread inside close() for as long as it is there, also when teardown throws. */
    class ClosingThread
    {
    public:
        explicit ClosingThread(std::atomic<std::thread::id>& closing) : m_closing(closing)
        {
            m_closing = std::this_thread::get_id();
        }
        ~ClosingThread()
        {
            m_closing = std::thread::id();
        }
        ClosingThread(const ClosingThread&) = delete;
        ClosingThread& operator=(const ClosingThread&) = delete;

    private:
        std::atomic<std::thread::id>& m_closing;
    };

    /**
     * @brief One participant of this process. Members other than worker and the native flags are guarded, except that
     * participant, native and stage are released by _teardown without the lock, once the worker is done: _teardown
     * first ends the run, and the locked readers return on an ended run before reading them.
     */
    struct Attachment
    {
        Expected expected;
        /** @brief The native participant this process drives, or null for a view. */
        std::shared_ptr<interfaces::IParticipant> participant;
        common::ovstage::IOrdinalParticipant* native = nullptr;
        /** @brief The view participant this process drives over the participant route, or null. */
        interfaces::IViewParticipant* view = nullptr;
        /** @brief The driven view participant's view, held until teardown released the participant. */
        std::shared_ptr<interfaces::ISimulationView> simulationView;
        /** @brief The endpoint that view uses. */
        std::shared_ptr<DrivenViewEndpoint> viewEndpoint;
        /** @brief The failure of the driven view participant's onStopped(), which close() reports. */
        std::optional<interfaces::Status> stoppedFailure;
        /** @brief Registered stage population the native participant needs, asked when it is attached. */
        std::string population;
        /** @brief For a native participant, the stage it runs on, kept open until teardown releases the participant. */
        JoinedStage stage;
        /** @brief The participant's endpoint once bound or, for a native participant, once its worker connected. */
        std::shared_ptr<CheckedEndpoint> endpoint;
        std::thread worker;
        std::thread::id workerId;
        /** @brief Set on the worker once initializeNative() was called, so close() is owed. */
        std::atomic<bool> initializeCalled{ false };
        /** @brief Set once close() of the participant was called; only an explicit retry calls it again. */
        bool closeAttempted = false;
    };

    /** @brief The wait handle of stepToAsync(): cancelling it suppresses the completion. */
    struct ControlWait final : interfaces::IWaitHandle
    {
        /** @brief Shared by the handle and the waiter thread. */
        struct State
        {
            std::mutex mutex;
            std::condition_variable idle;
            /** @brief Ends the waiter's polling at its next poll. */
            std::atomic<bool> stopWaiting{ false };
            bool cancelled = false;
            bool busy = false;
            std::thread::id callbackThread;
            std::function<void(interfaces::Result<void>)> completion;
        };

        explicit ControlWait(std::shared_ptr<State> state) : m_state(std::move(state))
        {
        }

        ~ControlWait() override
        {
            cancel();
        }

        /** @brief Suppress an unstarted completion and wait for one in progress, unless called from it. */
        void cancel() noexcept override
        {
            std::function<void(interfaces::Result<void>)> completion;
            {
                std::unique_lock<std::mutex> lock(m_state->mutex);
                m_state->cancelled = true;
                m_state->stopWaiting = true;
                if (m_state->callbackThread != std::this_thread::get_id())
                {
                    m_state->idle.wait(lock, [&] { return !m_state->busy; });
                }
                completion = std::move(m_state->completion);
            }
            // Captured objects are released outside the lock, as they may cancel other waits on destruction.
            completion = {};
        }

        /** @brief Call the completion with the waiter's outcome, unless the wait was cancelled. */
        static void finish(State& state, interfaces::Result<void> outcome)
        {
            std::function<void(interfaces::Result<void>)> completion;
            {
                std::lock_guard<std::mutex> lock(state.mutex);
                completion = std::move(state.completion);
                if (state.cancelled)
                {
                    return;
                }
                state.busy = true;
                state.callbackThread = std::this_thread::get_id();
            }
            completion(std::move(outcome));
            completion = {};
            std::lock_guard<std::mutex> lock(state.mutex);
            state.busy = false;
            state.idle.notify_all();
        }

    private:
        std::shared_ptr<State> m_state;
    };

    /**
     * @brief The host's confirmed time, 0 before its first step, once the host's run retired, or once this process
     * closed its simulation; no value when the host did not answer, as when the read ran out of time.
     * @param[in] until When the read ends, if earlier than the join deadline; no value for the join deadline.
     */
    std::optional<interfaces::Timestamp> _readHostTime(std::optional<std::chrono::steady_clock::time_point> until) const
    {
        // A closed join reads nothing from the host, as after the host's run retired.
        if (m_closed->load())
        {
            return 0;
        }
        auto left = std::chrono::duration_cast<std::chrono::system_clock::duration>(m_config.deadline);
        if (until)
        {
            left = std::min(
                left, std::chrono::duration_cast<std::chrono::system_clock::duration>(std::max(
                          *until - std::chrono::steady_clock::now(), std::chrono::steady_clock::duration::zero())));
        }
        auto time = m_data->readSimulationTime(std::chrono::system_clock::now() + left);
        if (!time)
        {
            // A retired run has no time any more, which is a change a wait reports; an unanswered read observes none.
            if (interfaces::details::isRunRetired(time.getError()))
            {
                return 0;
            }
            return std::nullopt;
        }
        return std::max<interfaces::Timestamp>(time.getValue(), 0);
    }

    /**
     * @brief The observation of the host's run as one read of its control route reports it.
     * @param[in] until The end of the caller's wait, which also ends a read of the host's time; no value for none.
     * @param[in] unread The time to report when the host's time cannot be read.
     */
    interfaces::SimulationTiming _timingOf(const RemoteRunState& run,
                                           std::optional<std::chrono::steady_clock::time_point> until = std::nullopt,
                                           interfaces::Timestamp unread = 0) const
    {
        interfaces::SimulationTiming timing;
        timing.state = run.state;
        if (run.state == interfaces::SimulationState::eUnspecified)
        {
            // A host that refuses control serves its time on the data route; one that cannot be read reports none.
            if (m_hostRefusesControl.load())
            {
                timing.currentTime = _readHostTime(until).value_or(unread);
            }
            return timing;
        }
        if (run.state == interfaces::SimulationState::eRunning)
        {
            timing.activeTarget = run.runUntil;
            timing.currentTime = getCurrentTime();
        }
        else
        {
            // Paused or ended, the run-until time is the time the run reached, read with its state.
            timing.currentTime = run.runUntil.value_or(getCurrentTime());
        }
        if (run.state == interfaces::SimulationState::eFailed)
        {
            timing.failure = interfaces::Status{ interfaces::StatusCode::eInternalError, run.failure, {} };
        }
        return timing;
    }

    /**
     * @brief The host's run state, for a process without participants of its own, whose own state does not move;
     * no value when this process has participants. A host that accepts no control, or cannot be read, reports
     * eUnspecified, so a caller does not take a run it cannot see for a paused one.
     */
    std::optional<RemoteRunState> _hostRun() const
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (m_state == interfaces::SimulationState::eCreated || !m_attachments.empty() || m_leaving || _terminal())
            {
                return std::nullopt;
            }
        }
        RemoteRunState unknown;
        unknown.state = interfaces::SimulationState::eUnspecified;
        // A host that refuses control refuses it for its whole run, so it is asked once.
        if (m_hostRefusesControl.load())
        {
            return unknown;
        }
        auto run = m_control->readRunState();
        if (run)
        {
            return std::move(run.getValue());
        }
        if (run.getError().code == interfaces::StatusCode::eNotSupported)
        {
            m_hostRefusesControl.store(true);
        }
        return unknown;
    }

    /** @brief The paused run a step left, and the version of that state, so a late host's old state is not taken
     * for the run stopping short. */
    struct StepBaseline
    {
        interfaces::Timestamp target = 0;
        interfaces::Timestamp pausedAt = 0;
        int64_t version = 0;
    };

    /**
     * @brief Wait until the host's run passes a target, or stops running before it: paused, stopped or failed.
     * @details A run made continuous on its way still completes the wait once the host's time reaches the target,
     * which the wait sees by its next poll. A read before the host took the command reports the state the step's
     * baseline read: paused where it stood, at the same version. The host bumps the version once it takes a command,
     * so the wait then waits for the run to start, up to the call deadline. A cancelled wait ends at its next poll with
     * success; one of a process that left the run ends with that process's outcome.
     */
    interfaces::Result<void> _waitForTarget(interfaces::Timestamp target,
                                            std::optional<StepBaseline> baseline,
                                            const std::atomic<bool>* cancelled) const
    {
        const auto started = std::chrono::steady_clock::now();
        auto run = m_control->readRunState();
        bool seenRunning = false;
        for (;;)
        {
            // This process's own outcome comes first once it left the run, whatever the host's run or the read did
            // meanwhile.
            if (_leaving())
            {
                return _ownOutcome();
            }
            if (!run)
            {
                return interfaces::Unexpected(std::move(run.getError()));
            }
            const auto& state = run.getValue();
            if (state.state == interfaces::SimulationState::eCompleted ||
                state.state == interfaces::SimulationState::eFailed)
            {
                return _outcome(state);
            }
            if (auto time = m_data->readSimulationTime(); time && time.getValue() >= target)
            {
                return {};
            }
            if (cancelled && cancelled->load())
            {
                return {};
            }
            if (state.state == interfaces::SimulationState::eRunning)
            {
                seenRunning = true;
            }
            else if (seenRunning || !baseline || state.runUntil != baseline->pausedAt ||
                     state.version != baseline->version)
            {
                // Paused after the host took the command, before the target: the run stopped short, which completes
                // the wait as locally.
                return {};
            }
            else if (std::chrono::steady_clock::now() - started > m_config.deadline)
            {
                return failure(interfaces::StatusCode::eTimeout, "The host did not take the command before the deadline");
            }
            // This process may have left during the reads above: the long poll would keep close() waiting.
            if (_leaving())
            {
                return _ownOutcome();
            }
            run = m_control->readRunState(state.version, m_config.pollInterval);
        }
    }

    /** @brief Record where the paused run stood, and the version of that state, before a step to a target. */
    void _recordBaseline(interfaces::Timestamp target, const RemoteRunState& paused) const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_baseline = StepBaseline{ target, *paused.runUntil, paused.version };
    }

    /** @brief The baseline of the latest step this process started to a target, if it was to that target. */
    std::optional<StepBaseline> _baselineFor(interfaces::Timestamp target) const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_baseline && m_baseline->target == target ? m_baseline : std::nullopt;
    }

    /** @brief This process's own outcome once it left the run: its failure, or success. */
    interfaces::Result<void> _ownOutcome() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_failure)
        {
            return interfaces::Unexpected(*m_failure);
        }
        return {};
    }

    /** @brief Why this process cannot control the run: it left the run, or, as a local simulation, it was not
     * created yet. */
    std::optional<interfaces::Status> _refusesControl() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (auto left = _leftRunLocked())
        {
            return left;
        }
        if (m_state == interfaces::SimulationState::eCreated)
        {
            return interfaces::Status{ interfaces::StatusCode::ePreconditionFailed,
                                       "Simulation must be PAUSED before starting",
                                       {} };
        }
        return std::nullopt;
    }

    /** @brief Why this process can no longer take part in the run: its failure, or that it left the run. */
    std::optional<interfaces::Status> _leftRun() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return _leftRunLocked();
    }

    /** @brief _leftRun() with the lock held. */
    std::optional<interfaces::Status> _leftRunLocked() const
    {
        if (auto refused = refuseClosedJoin(*m_closed))
        {
            return refused;
        }
        if (m_failure)
        {
            return *m_failure;
        }
        if (m_leaving || _terminal())
        {
            return interfaces::Status{ interfaces::StatusCode::ePreconditionFailed,
                                       "This process no longer takes part in the run",
                                       {} };
        }
        return std::nullopt;
    }

    /** @brief The host's run state, which a bounded run needs paused; the failure of a run that ended. */
    interfaces::Result<RemoteRunState> _readPaused() const
    {
        auto run = m_control->readRunState();
        if (!run)
        {
            return run;
        }
        if (run.getValue().state != interfaces::SimulationState::ePaused)
        {
            if (auto ended = _outcome(run.getValue()); !ended)
            {
                return interfaces::Unexpected(std::move(ended.getError()));
            }
            return failure(interfaces::StatusCode::ePreconditionFailed, "Simulation must be PAUSED before starting");
        }
        if (!run.getValue().runUntil)
        {
            return failure(interfaces::StatusCode::eUnavailable, "The host reports no time its paused run stands at");
        }
        return run;
    }

    /** @brief The outcome of a run that stopped running: success, or the failure of a failed run. */
    static interfaces::Result<void> _outcome(const RemoteRunState& run)
    {
        if (run.state == interfaces::SimulationState::eFailed)
        {
            return failure(interfaces::StatusCode::eInternalError, run.failure);
        }
        return {};
    }

    static interfaces::Unexpected _suspendNotSupported()
    {
        return failure(interfaces::StatusCode::eNotSupported,
                       "A simulation joined from another process cannot suspend the host's participants");
    }

    /** @brief Whether this process's part in the run has ended. Caller holds m_mutex. */
    bool _terminal() const
    {
        return m_state == interfaces::SimulationState::eCompleted || m_state == interfaces::SimulationState::eFailed;
    }

    interfaces::Result<void> _add(std::shared_ptr<Attachment> attachment)
    {
        const auto& expected = attachment->expected;
        if (expected.identity.empty() || !expected.position ||
            expected.position > std::numeric_limits<uint32_t>::max() - 2 ||
            (!expected.reactive && !expected.producers.empty()))
        {
            return failure(interfaces::StatusCode::eInvalidArgument,
                           "Invalid identity, pipeline position or reactive producer selection");
        }
        std::unique_lock<std::mutex> lock(m_mutex);
        if (m_state == interfaces::SimulationState::eCreated || _terminal())
        {
            return failure(interfaces::StatusCode::ePreconditionFailed, "Attach after create, before the run ends");
        }
        for (const auto& [identity, existing] : m_attachments)
        {
            if (identity == expected.identity || existing->expected.position == expected.position ||
                (attachment->participant && existing->participant == attachment->participant))
            {
                return failure(
                    interfaces::StatusCode::eAlreadyExists, "Identity, pipeline position or participant is attached");
            }
            if (attachment->native && existing->native)
            {
                return failure(
                    interfaces::StatusCode::eNotSupported, "A joined simulation runs at most one native participant");
            }
        }
        auto* added = attachment.get();
        m_attachments.emplace(expected.identity, std::move(attachment));
        // A process with participants follows its own state, not the host's run.
        m_changed.notify_all();
        if (added->native || added->view)
        {
            // A participant this process drives takes part on its own worker from now on, as the host's run allows.
            added->worker = std::thread([self = shared_from_this(), added] { self->_runWorker(*added); });
            added->workerId = added->worker.get_id();
        }
        return {};
    }

    interfaces::Result<std::shared_ptr<CheckedEndpoint>> _connect(const Expected& expected)
    {
        RemoteExecutionEndpointConfig config;
        config.connection = m_config.connection;
        config.simulationId = m_config.simulationId;
        config.participantId = expected.identity;
        config.accessToken = m_config.accessToken;
        config.deadline = m_config.deadline;
        config.pollInterval = m_config.pollInterval;
        auto connected = RemoteExecutionEndpoint::connect(std::move(config));
        if (!connected)
        {
            return interfaces::Unexpected(std::move(connected.getError()));
        }
        return std::make_shared<CheckedEndpoint>(weak_from_this(), std::move(connected.getValue()), expected);
    }

    /**
     * @brief End this process's part in the run: as the run's end observed by a participant, or locally by stop(),
     * fail() or close(). A local failure is reported to the host. The first end is kept.
     * @param[in] closing Whether close() ends it, which admits the close (JoinClosed) in the same step, so an end that
     * comes after does nothing.
     * @param[in] failed The participant whose own failure ends it, or null: the report goes to the host through its
     * endpoint first, so the host names that participant, then through every other endpoint, naming it, in case its
     * own endpoint cannot deliver. With no failed participant, every endpoint reports it.
     */
    void _end(std::optional<interfaces::Status> error,
              std::optional<std::string> report,
              bool closing = false,
              const Attachment* failed = nullptr)
    {
        std::vector<std::pair<std::shared_ptr<CheckedEndpoint>, std::optional<std::string>>> endpoints;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (closing)
            {
                m_closed->store(true);
            }
            else if (m_closed->load())
            {
                return;
            }
            if (_terminal())
            {
                // The run already ended for this process; there is nothing left to report.
                report.reset();
            }
            else
            {
                m_failure = error;
                m_state = error ? interfaces::SimulationState::eFailed : interfaces::SimulationState::eCompleted;
            }
            m_leaving = true;
            // The failing participant reports first, through its own endpoint. That endpoint may be unable to deliver:
            // never connected, barrier never passed, slot removed, or the report's call failed. So every other
            // endpoint reports too, naming the participant that failed; the host keeps the first report it gets.
            std::optional<std::string> named = report;
            if (failed)
            {
                if (failed->endpoint)
                {
                    endpoints.emplace_back(failed->endpoint, report);
                }
                if (report)
                {
                    named = "Participant '" + failed->expected.identity + "' of this process failed: " + *report;
                }
            }
            for (const auto& attachment : _orderedLocked())
            {
                if (attachment->endpoint && attachment.get() != failed)
                {
                    endpoints.emplace_back(attachment->endpoint, named);
                }
            }
            m_changed.notify_all();
        }
        for (const auto& [endpoint, reported] : endpoints)
        {
            endpoint->leave(reported);
        }
    }

    /**
     * @brief The attachments in pipeline position order, the host's initialization order. Caller holds m_mutex.
     */
    std::vector<std::shared_ptr<Attachment>> _orderedLocked() const
    {
        std::vector<std::shared_ptr<Attachment>> ordered;
        ordered.reserve(m_attachments.size());
        for (const auto& [identity, attachment] : m_attachments)
        {
            ordered.push_back(attachment);
        }
        std::sort(ordered.begin(), ordered.end(),
                  [](const auto& first, const auto& second)
                  { return first->expected.position < second->expected.position; });
        return ordered;
    }

    bool _leaving() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_leaving;
    }

    void _runWorker(Attachment& attachment)
    {
        if (attachment.view)
        {
            _runViewWorker(attachment);
            return;
        }
        _settle(attachment, guarded(attachment.expected.identity, [&] { return _drive(attachment); }));
    }

    /** @brief End this process's part as a participant's work ended: quietly, or with its failure. */
    void _settle(const Attachment& attachment, const interfaces::Result<void>& driven)
    {
        if (!driven && !_leaving())
        {
            // The participant's own failure fails the host's run; the run's end, normal or not, is only recorded.
            const auto& error = driven.getError();
            if (endsRun(error))
            {
                callFailed(error);
            }
            else
            {
                _end(error, error.message, false, &attachment);
            }
        }
    }

    /**
     * @brief Drive a view participant inside its worker context, if it provides one, then tell it that it stopped,
     * as the host's worker does: once on every exit after it initialized.
     */
    void _runViewWorker(Attachment& attachment)
    {
        const auto& identity = attachment.expected.identity;
        bool initialized = false;
        const auto run = [&]
        {
            _settle(attachment, guarded(identity, [&] { return _driveView(attachment, initialized); }));
            if (initialized)
            {
                auto stopped = guarded(identity, [&] { return attachment.view->onStopped(); });
                if (!stopped)
                {
                    // close() reports it after joining the worker.
                    std::lock_guard<std::mutex> lock(m_mutex);
                    attachment.stoppedFailure = stopped.getError();
                }
            }
        };
        auto* worker = dynamic_cast<interfaces::details::IParticipantWorker*>(attachment.participant.get());
        if (!worker)
        {
            run();
            return;
        }
        _settle(attachment, guarded(identity,
                                    [&]() -> interfaces::Result<void>
                                    {
                                        worker->runWorker(run);
                                        return {};
                                    }));
    }

    /**
     * @brief Drive a view participant over the participant route, as the host's worker drives one: its view reads the
     * host's input of each activation, and what it writes goes to the host with the step write that ends it.
     * @param[out] initialized Set once initialize() succeeded, so onStopped() is owed.
     */
    interfaces::Result<void> _driveView(Attachment& attachment, bool& initialized)
    {
        const auto& identity = attachment.expected.identity;
        auto connected = _connect(attachment.expected);
        if (!connected)
        {
            return interfaces::Unexpected(std::move(connected.getError()));
        }
        auto viewEndpoint = std::make_shared<DrivenViewEndpoint>(connected.getValue());
        ViewFactory factory;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            attachment.endpoint = connected.getValue();
            attachment.viewEndpoint = viewEndpoint;
            factory = m_viewFactory;
            if (m_leaving)
            {
                return {};
            }
        }
        std::shared_ptr<interfaces::ISimulationView> view = factory ? factory(viewEndpoint) : nullptr;
        if (!view)
        {
            return failure(interfaces::StatusCode::eInternalError,
                           "The simulation has no view for participant '" + identity + "'");
        }
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            attachment.simulationView = view;
        }
        auto& endpoint = *attachment.endpoint;
        for (;;)
        {
            auto opened = endpoint.open({ std::chrono::steady_clock::now() + m_config.pollInterval });
            if (!opened)
            {
                return _leaving() ? interfaces::Result<void>{} : partEnded(std::move(opened.getError()));
            }
            if (opened.getValue())
            {
                break;
            }
        }
        // After the barrier, so a failure reaches the host's run, which waits for the first step write meanwhile.
        attachment.initializeCalled = true;
        if (auto ready = guarded(identity, [&] { return attachment.view->initialize(view); }); !ready)
        {
            return ready;
        }
        initialized = true;
        // Whether the next step write ends an activation, which onPublished() then acknowledges.
        bool ends = false;
        std::optional<interfaces::Timestamp> last;
        for (;;)
        {
            details::StepWrite step;
            if (!attachment.expected.reactive)
            {
                auto next = guarded(identity, [&] { return attachment.participant->getNextActivationTime(); });
                if (!next)
                {
                    return interfaces::Unexpected(std::move(next.getError()));
                }
                auto deadline = requestedDeadline(next.getValue());
                if (!deadline)
                {
                    return interfaces::Unexpected(std::move(deadline.getError()));
                }
                step.deadline = deadline.getValue();
            }
            if (auto written = endpoint.write(step, {}); !written)
            {
                return _leaving() ? interfaces::Result<void>{} : partEnded(std::move(written.getError()));
            }
            if (ends)
            {
                // The host accepted the activation's output; it may seal it later.
                if (auto acknowledged = guarded(identity, [&] { return attachment.view->onPublished(); }); !acknowledged)
                {
                    return acknowledged;
                }
            }
            auto reply = _awaitActivation(endpoint);
            if (!reply)
            {
                return _leaving() ? interfaces::Result<void>{} : partEnded(std::move(reply.getError()));
            }
            if (reply.getValue().outcome == ActivationOutcome::eStopped)
            {
                return {};
            }
            const auto time = reply.getValue().time;
            const interfaces::ParticipantActivation activation{ time, interfaces::Duration(last ? time - *last : 0),
                                                                reply.getValue().epoch,
                                                                endpoint.getOutputTime().has_value() };
            viewEndpoint->setActive(true);
            auto ran = [&]
            {
                // The participant's own time in its activation, apart from the waits for the host.
                ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.remote");
                ISAACSIM_PROFILE_REGION(
                    s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "JoinedSimulation.viewExecute");
                return guarded(identity, [&] { return attachment.view->execute(activation); });
            }();
            viewEndpoint->setActive(false);
            if (!ran)
            {
                // The staged outputs are never sent: no step write follows.
                return interfaces::Unexpected(std::move(ran.getError()));
            }
            ends = true;
            last = time;
        }
    }

    /**
     * @brief Attach a view participant, which this process drives over the participant route as the host binds it.
     */
    interfaces::Result<void> _attachView(std::string identity,
                                         std::shared_ptr<interfaces::IParticipant> participant,
                                         uint32_t position,
                                         bool reactive,
                                         std::vector<std::string> producers,
                                         std::optional<interfaces::RationalRate> outputRate)
    {
        auto* view = dynamic_cast<interfaces::IViewParticipant*>(participant.get());
        if (!view)
        {
            return failure(interfaces::StatusCode::eNotSupported,
                           "A participant of a remote simulation runs here only if it implements IViewParticipant or "
                           "IOrdinalParticipant");
        }
        if (auto period = details::progression::normalizeOutputRate(outputRate); !period)
        {
            return interfaces::Unexpected(period.getError());
        }
        auto attachment = std::make_shared<Attachment>();
        attachment->expected.identity = std::move(identity);
        attachment->expected.position = position;
        attachment->expected.reactive = reactive;
        attachment->expected.producers = std::move(producers);
        attachment->expected.outputRate = outputRate;
        attachment->expected.view = true;
        attachment->expected.driven = true;
        attachment->participant = std::move(participant);
        attachment->view = view;
        return _add(std::move(attachment));
    }

    /** @brief Wait for the next activation, repeating waits whose budget ended first. */
    interfaces::Result<ActivationReply> _awaitActivation(IExecutionEndpoint& endpoint)
    {
        for (;;)
        {
            auto reply = endpoint.waitForActivation({ std::chrono::steady_clock::now() + m_config.pollInterval });
            if (!reply || reply.getValue().outcome != ActivationOutcome::eNotReady)
            {
                return reply;
            }
        }
    }

    /**
     * @brief Drive a native participant against this process's stage, as the host's run activates it.
     * @details The stage is a copy of the host's. Each activation reads at one ordinal of it, into which the
     * participant's declared inputs and the context's RemoteContextConfig::syncedInputs are first written from the
     * host, and writes at the next; what it wrote there goes to the host with its step write.
     */
    interfaces::Result<void> _drive(Attachment& attachment)
    {
        auto connected = _connect(attachment.expected);
        if (!connected)
        {
            return interfaces::Unexpected(std::move(connected.getError()));
        }
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            attachment.endpoint = connected.getValue();
            if (m_leaving)
            {
                return {};
            }
        }
        auto& endpoint = *attachment.endpoint;
        for (;;)
        {
            auto opened = endpoint.open({ std::chrono::steady_clock::now() + m_config.pollInterval });
            if (!opened)
            {
                return _leaving() ? interfaces::Result<void>{} : partEnded(std::move(opened.getError()));
            }
            if (opened.getValue())
            {
                break;
            }
        }
        // A stage imported before the participant's engine registered its population lacks the data the engine reads.
        if (!attachment.population.empty())
        {
            if (auto populated =
                    isaacsim::usd::ovstage::ensureStagePopulation(attachment.stage.stageId, attachment.population);
                !populated)
            {
                auto status = populated.getError();
                status.details.insert_or_assign("participant", attachment.expected.identity);
                return interfaces::Unexpected(std::move(status));
            }
        }
        auto created = isaacsim::usd::ovstage::WorldState::create(attachment.stage.stageId);
        if (!created)
        {
            return interfaces::Unexpected(std::move(created.getError()));
        }
        auto& state = *created.getValue();
        // Renderers of this stage, such as a rendered sensor participant's, tell from the record which of their reads
        // the run's writes since their last read can make incomplete.
        state.recordStageInputs();
        // The local copy admits only the host's ordinal-addressed inputs. Its run access refuses external attribute
        // writes, and refuses another simulation over the stage, until this run ends. The host publishes the run's
        // data, so the copy serves no published reads but its structure.
        auto registered = isaacsim::usd::ovstage::registerRunAccess(state, std::make_shared<CompanionRunAccess>(),
                                                                    /*activationOwner=*/nullptr,
                                                                    isaacsim::usd::ovstage::RunPublication::eElsewhere);
        if (!registered)
        {
            return interfaces::Unexpected(std::move(registered.getError()));
        }
        const auto registration = std::move(registered.getValue());
        if (auto exclusive = state.beginExclusiveUse(); !exclusive)
        {
            return exclusive;
        }
        auto floor = state.getWriteFloor();
        if (!floor)
        {
            return interfaces::Unexpected(std::move(floor.getError()));
        }
        const common::ovstage::NativeStage stage{ isaacsim::usd::ovstage::getStagePtr(attachment.stage.stageId),
                                                  attachment.stage.stageId };
        const auto& identity = attachment.expected.identity;
        auto& native = *attachment.native;
        // Each seal covers only writes it can attribute: the host's inputs, written through `state`, and the
        // participant's output, whose facts are recorded before the seal that covers it. The first also covers what
        // was written before the run, which beginExclusiveUse() made it count as covering writes of every kind.
        const auto seal = [&](uint64_t ordinal)
        { return state.advanceWriteFloor(ordinal, isaacsim::usd::ovstage::SealedWrites::eWorldStateOnly); };
        // What each of the participant's outputs may have written, as a host in the participant's process tells it.
        common::ovstage::details::NativeOutputAttribution attribution;
        // A joined simulation runs at most one native participant (_add() refuses a second), so the participant is
        // the only native writer of this stage, and the first output that continues its journal makes it the journal
        // producer of this stage's run.
        const auto producesJournal = [] { return true; };
        const auto hasPresenceChangeSince = [&](uint64_t ordinal) { return state.hasPresenceChangeSince(ordinal); };
        // The transform journal names prims by this stage's path ids, which mean nothing to the host, and the host
        // derives world matrices from the local transforms it receives, as this stage did.
        const std::vector<std::string> keptHere{ common::ovstage::g_kTransformJournalAttribute,
                                                 std::string(g_kDerivedWorldMatrix) };
        // The attributes the participant declares it writes, read instead of every changed one once it is initialized.
        std::optional<std::vector<std::string>> outputs;
        // Query of each attribute's last staged write, kept while it names the same paths, so the endpoint reuses what
        // it encoded of them.
        std::map<std::string, interfaces::Query> outputQueries;
        // What the participant wrote at an output ordinal, staged for the step write that ends its activation.
        const auto stageOutput = [&](uint64_t input, uint64_t output) -> interfaces::Result<void>
        {
            auto changes = state.readChanges(input, output, keptHere, outputs);
            if (!changes)
            {
                return interfaces::Unexpected(std::move(changes.getError()));
            }
            for (const auto& change : changes.getValue())
            {
                // A step write carries values only; a removal the host never sees would leave the two stages apart.
                if (!change.removedFrom.empty())
                {
                    return failure(interfaces::StatusCode::eNotSupported,
                                   "Participant '" + identity + "' removed attribute '" + change.attribute +
                                       "', which a participant in another process cannot send to the host");
                }
                if (change.paths.empty())
                {
                    continue;
                }
                auto& query = outputQueries[change.attribute];
                if (const auto* kept = interfaces::details::QueryAccess::pathList(query); !kept || *kept != change.paths)
                {
                    query = interfaces::Query(change.paths);
                }
                if (auto staged = endpoint.stageWrite(query, change.attribute, change.values, std::nullopt); !staged)
                {
                    return staged;
                }
            }
            return {};
        };

        // Initialization, at the host's initialization activation, which the binding check requires: its output is
        // the participant's initial state, published before time zero.
        auto opening = _awaitActivation(endpoint);
        if (!opening)
        {
            return partEnded(std::move(opening.getError()));
        }
        if (opening.getValue().outcome == ActivationOutcome::eStopped)
        {
            return {};
        }
        uint64_t previous = floor.getValue();
        attachment.initializeCalled = true;
        // The join protocol does not carry the host's activation timeout, so the participant gets none (zero) and
        // falls back to its own default.
        auto initialized = guarded(identity,
                                   [&] {
                                       return native.initializeNative({ stage, previous, previous + 1, false });
                                   });
        // Whatever the outcome, the participant may have written its output, which may define anything without range
        // history.
        const auto initialization = attribution.attributeUnknownOutput();
        state.recordForeignWrites(previous + 1, initialization.withoutRangeHistory, initialization.kind);
        if (!initialized)
        {
            return initialized;
        }
        auto declaredOutputs = guarded(identity,
                                       [&]() -> interfaces::Result<std::optional<std::vector<std::string>>>
                                       { return native.getNativeOutputs(); });
        if (!declaredOutputs)
        {
            return interfaces::Unexpected(std::move(declaredOutputs.getError()));
        }
        outputs = std::move(declaredOutputs.getValue());
        for (const auto& name : outputs.value_or(std::vector<std::string>{}))
        {
            // Hidden attributes stay in this process, as an undeclared output's do.
            if (auto checked = common::ovstage::checkNativeAttributeName(name, "an output"); !checked)
            {
                auto status = std::move(checked.getError());
                status.message = "Participant '" + identity + "' declares an invalid output: " + status.message;
                return interfaces::Unexpected(std::move(status));
            }
        }
        if (auto sealed = seal(previous + 1); !sealed)
        {
            return sealed;
        }
        if (auto staged = stageOutput(previous, previous + 1); !staged)
        {
            return staged;
        }
        previous += 1;
        // The participant declares its inputs once, after its initialization.
        auto declared = guarded(identity,
                                [&]() -> interfaces::Result<std::vector<common::ovstage::NativeInput>>
                                { return native.getNativeInputs(); });
        if (!declared)
        {
            return interfaces::Unexpected(std::move(declared.getError()));
        }
        for (const auto& input : declared.getValue())
        {
            // The host reports an invalid name as a missing value, which would skip the input silently.
            if (auto checked = common::ovstage::checkNativeInput(input, false); !checked)
            {
                auto status = std::move(checked.getError());
                status.message = "Participant '" + identity + "' declares an invalid input: " + status.message;
                return interfaces::Unexpected(std::move(status));
            }
        }
        // The participant's inputs and the context's, each prim of an attribute read once, as one write takes each
        // prim once; attributes of one prim list are read together.
        auto inputs = std::move(declared.getValue());
        inputs.insert(inputs.end(), m_config.syncedInputs.begin(), m_config.syncedInputs.end());
        const auto groups = groupInputs(inputs);
        if (!groups.empty())
        {
            // Received reset-local poses can drive the same local journal as in-process physics.
            state.recordTransformJournal();
        }
        // What each group's attributes last wrote, in step with `groups`.
        std::vector<std::vector<std::optional<Written>>> lastWrites;
        lastWrites.reserve(groups.size());
        for (const auto& group : groups)
        {
            lastWrites.emplace_back(group.attributes.size());
        }

        std::optional<interfaces::Timestamp> last;
        for (;;)
        {
            auto next = guarded(identity, [&] { return attachment.participant->getNextActivationTime(); });
            if (!next)
            {
                return interfaces::Unexpected(std::move(next.getError()));
            }
            auto deadline = requestedDeadline(next.getValue());
            if (!deadline)
            {
                return interfaces::Unexpected(std::move(deadline.getError()));
            }
            details::StepWrite step;
            step.deadline = deadline.getValue();
            if (auto written = endpoint.write(step, {}); !written)
            {
                return partEnded(std::move(written.getError()));
            }
            auto reply = _awaitActivation(endpoint);
            if (!reply)
            {
                return partEnded(std::move(reply.getError()));
            }
            if (reply.getValue().outcome == ActivationOutcome::eStopped)
            {
                return {};
            }
            const auto time = reply.getValue().time;
            // The inputs, as the host's run gives them to this activation.
            const uint64_t input = previous + 1;
            {
                ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.remote");
                ISAACSIM_PROFILE_REGION(
                    s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "JoinedSimulation.readInputs");
                for (size_t index = 0; index < groups.size(); ++index)
                {
                    if (auto brought = _bringGroup(endpoint, state, groups[index], lastWrites[index], previous, input);
                        !brought)
                    {
                        return brought;
                    }
                }
            }
            if (auto sealed = seal(input); !sealed)
            {
                return sealed;
            }
            const common::ovstage::NativeActivation activation{ input,
                                                                input,
                                                                input + 1,
                                                                time,
                                                                interfaces::Duration(last ? time - *last : 0),
                                                                reply.getValue().epoch,
                                                                false,
                                                                endpoint.getOutputTime().has_value() };
            auto produced = guarded(identity, [&] { return native.executeNative(activation); });
            if (produced && produced.getValue() && !activation.publishesOutput)
            {
                // Output between scheduled slots would never be sent to the host.
                produced = interfaces::Unexpected(
                    interfaces::Status{ interfaces::StatusCode::eInternalError,
                                        "Participant '" + identity + "' reported output outside its output schedule",
                                        {} });
            }
            // Whatever the outcome, the activation may have written at its output ordinal, so the output is recorded
            // before anything seals it.
            common::ovstage::details::NativeOutputFacts facts;
            if (produced)
            {
                facts = attribution.attributeOutput(
                    activation, native, produced.getValue(), producesJournal, hasPresenceChangeSince);
            }
            else
            {
                // A failed activation may have written anything.
                facts = attribution.attributeUnknownOutput();
            }
            state.recordForeignWrites(input + 1, facts.withoutRangeHistory, facts.kind);
            if (!produced)
            {
                return interfaces::Unexpected(std::move(produced.getError()));
            }
            if (auto sealed = seal(input + 1); !sealed)
            {
                return sealed;
            }
            if (activation.publishesOutput)
            {
                if (auto staged = stageOutput(input, input + 1); !staged)
                {
                    return staged;
                }
            }
            previous = input + 1;
            last = time;
        }
    }

    /**
     * @brief Write the attributes of one prim list, as the open activation reads them from the host, into this
     * process's stage, with one read.
     * @details Each attribute is written for the prims that hold it; prims without it, or missing on the host, are
     * skipped. An attribute is not written again while the host gives the same prims and values that it last wrote
     * and nothing has written them in this stage since: a rewrite would publish a change that is none, which keeps
     * the renderer from updating only transforms.
     * @param[in,out] written What each of the group's attributes last wrote, in step with its attributes.
     * @param[in] floor This stage's write floor, below @p ordinal.
     */
    static interfaces::Result<void> _bringGroup(CheckedEndpoint& endpoint,
                                                isaacsim::usd::ovstage::WorldState& state,
                                                const InputGroup& group,
                                                std::vector<std::optional<Written>>& written,
                                                uint64_t floor,
                                                uint64_t ordinal)
    {
        auto answered = endpoint.readAttributesPresent(group.paths, group.attributes);
        if (!answered)
        {
            auto status = std::move(answered.getError());
            const auto mixed = status.details.find(std::string(g_kMixedTypesDetail));
            if (mixed != status.details.end())
            {
                // The inputs of one attribute are read together, so they cannot be read separately.
                const auto* attribute = std::get_if<std::string>(&mixed->second);
                status.message = "The inputs of attribute '" + (attribute ? *attribute : std::string()) +
                                 "' hold more than one type on the host; the prims of an attribute that a "
                                 "participant's inputs and the context's synced inputs name must hold one type";
            }
            else if (status.code == interfaces::StatusCode::eInvalidArgument && !endsRun(status))
            {
                // The host refused the read, as it does for prims that hold an attribute with different types, or,
                // above the prims it reads one at a time, for absent prims when it cannot list the prims that hold one.
                std::string names;
                for (const auto& attribute : group.attributes)
                {
                    names += (names.empty() ? "'" : ", '") + attribute + "'";
                }
                std::string count;
                std::string limit;
                if (group.paths.size() > protocol::g_kMaximumPrimByPrim)
                {
                    count = " (" + std::to_string(group.paths.size()) + " prims)";
                    limit = "; if some prims lack an attribute, a host skips them above " +
                            std::to_string(protocol::g_kMaximumPrimByPrim) +
                            " prims only when it can list the prims that hold it";
                }
                status.message = "The host could not read the inputs of " + names + count +
                                 " that this process keeps in sync" + limit + ": " + status.message;
            }
            return interfaces::Unexpected(std::move(status));
        }
        std::vector<isaacsim::usd::ovstage::AttributeWrite> writes;
        writes.reserve(group.attributes.size());
        // The attribute index of each write.
        std::vector<size_t> sources;
        sources.reserve(group.attributes.size());
        for (size_t index = 0; index < group.attributes.size(); ++index)
        {
            auto& answer = answered.getValue()[index];
            if (answer.paths.empty())
            {
                continue;
            }
            auto& kept = written[index];
            if (kept && sameValues(kept->values, answer.values) && kept->paths == answer.paths &&
                _unchangedSince(state, *kept, group.attributes[index], floor))
            {
                // Through the floor, so the next check reads only the ordinals published after it.
                kept->ordinal = floor;
                continue;
            }
            writes.push_back({ std::move(answer.paths), group.attributes[index], std::move(answer.values) });
            sources.push_back(index);
        }
        if (writes.empty())
        {
            return {};
        }
        if (auto stored = state.writeAttributes(writes, ordinal); !stored)
        {
            return stored;
        }
        for (size_t entry = 0; entry < writes.size(); ++entry)
        {
            // Copies of numeric values share their buffer rather than copying it.
            written[sources[entry]] = Written{ std::move(writes[entry].paths), writes[entry].values, ordinal };
        }
        return {};
    }

    /**
     * @brief Whether no row of @p attribute on the prims that @p kept names was published or removed in this stage
     * after the ordinal it last held through, up to @p floor.
     * @details A read of those prims rather than a change read of every prim, which cannot see a removed prim: the read
     * lists a prim or attribute removed since in AttributeRows::removedFrom. A failed read, such as one of a range no
     * longer retained, counts as a change.
     */
    static bool _unchangedSince(const isaacsim::usd::ovstage::WorldState& state,
                                const Written& kept,
                                const std::string& attribute,
                                uint64_t floor)
    {
        if (kept.ordinal >= floor)
        {
            // Nothing published since; a change read of an empty range would fail.
            return true;
        }
        const auto changed = state.readAttributes(kept.paths, { attribute }, floor, kept.ordinal);
        return changed && changed.getValue().size() == 1 && changed.getValue().front().paths.empty() &&
               changed.getValue().front().removedFrom.empty();
    }

    /**
     * @brief End this process's part, and finish every participant's work: join the native workers, and close the
     * participants whose initialization ran, a failed close once unless retryFailed is set, and release the stage of
     * each closed participant and of each that never initialized.
     * @param[in] retryFailed Close a participant again whose earlier close failed.
     * @param[in] destroying True from the destructor, which may run on a native worker: that worker's thread is let go
     * instead of joined, and finishes once the destructor returns.
     */
    interfaces::Result<void> _teardown(bool retryFailed, bool destroying)
    {
        _end(std::nullopt, std::string("The participant's process stopped taking part in the run"));
        std::vector<std::shared_ptr<Attachment>> attachments;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            attachments = _orderedLocked();
        }
        // As the host does: every worker is joined before any participant closes, then each that initialized is
        // closed in reverse initialization (pipeline position) order, and only then are the views of view participants
        // released.
        for (auto& attachment : attachments)
        {
            if (attachment->worker.joinable())
            {
                if (destroying && attachment->worker.get_id() == std::this_thread::get_id())
                {
                    attachment->worker.detach();
                }
                else
                {
                    attachment->worker.join();
                    // The system may give a joined thread's id to another thread.
                    std::lock_guard<std::mutex> lock(m_mutex);
                    attachment->workerId = std::thread::id();
                }
            }
        }
        std::optional<interfaces::Status> closeFailure;
        for (auto it = attachments.rbegin(); it != attachments.rend(); ++it)
        {
            auto& attachment = *it;
            if (!attachment->participant || !attachment->initializeCalled)
            {
                // Application views and closed participants hold nothing; one that never initialized is owed no
                // close(), and its finished worker no longer uses it or its stage, so it is released as a closed one
                // is.
                _release(*attachment);
                continue;
            }
            if (attachment->closeAttempted && !retryFailed)
            {
                continue;
            }
            attachment->closeAttempted = true;
            auto closed = guarded(attachment->expected.identity,
                                  [&]() -> interfaces::Result<void> { return attachment->participant->close(); });
            if (closed)
            {
                // A closed participant is released, so one that references this simulation forms no cycle.
                _release(*attachment);
            }
            else if (!closeFailure)
            {
                closeFailure = closed.getError();
            }
        }
        // As the host does, in initialization (pipeline position) order: a failed onStopped() of a view participant is
        // reported once, the first as the status if no close failed, every other in its details.
        for (auto& attachment : attachments)
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (attachment->stoppedFailure)
            {
                if (!closeFailure)
                {
                    closeFailure = *attachment->stoppedFailure;
                }
                else
                {
                    closeFailure->details.insert_or_assign(
                        "on_stopped:" + attachment->expected.identity, attachment->stoppedFailure->message);
                }
            }
            attachment->stoppedFailure.reset();
        }
        if (closeFailure)
        {
            return interfaces::Unexpected(*closeFailure);
        }
        return {};
    }

    /**
     * @brief Release a participant once its worker is done and it closed or is owed no close(): nothing runs on its
     * stage any more, and a view participant's view no longer reaches the run.
     */
    static void _release(Attachment& attachment)
    {
        attachment.participant.reset();
        attachment.native = nullptr;
        attachment.view = nullptr;
        attachment.stage = {};
        if (attachment.viewEndpoint)
        {
            attachment.viewEndpoint->retire();
        }
        attachment.simulationView.reset();
    }

    RemoteContextConfig m_config;
    std::shared_ptr<RemoteSimulationData> m_data;
    /** @brief Sends run commands to the host's control participant route, and reads its run state. */
    std::shared_ptr<RemoteSimulationControl> m_control;
    /** @brief Set once close() is admitted (JoinClosed). */
    JoinClosed m_closed;
    /** @brief The baseline of the latest step this process started; guarded. */
    mutable std::optional<StepBaseline> m_baseline;
    /** @brief Set once the host refused a control read, which it does for its whole run. */
    mutable std::atomic<bool> m_hostRefusesControl{ false };
    StageProvider m_stage;
    /** @brief Makes the views of the view participants this process drives; guarded. */
    ViewFactory m_viewFactory;
    mutable std::mutex m_mutex;
    std::condition_variable m_changed;
    interfaces::SimulationState m_state = interfaces::SimulationState::eCreated;
    std::optional<interfaces::Status> m_failure;
    /** @brief Set once this process's part in the run ended; its participants' calls then end as stopped, or with the
     * failure that ended it. */
    bool m_leaving = false;
    std::map<std::string, std::shared_ptr<Attachment>> m_attachments;
    /** @brief The threads waiting for asynchronous steps, which close() waits for, guarded by their own mutex. Each
     * waiter shares it, so it leaves the set after it released this execution. */
    struct Waiters
    {
        std::mutex mutex;
        std::condition_variable left;
        std::set<std::thread::id> threads;
    };
    const std::shared_ptr<Waiters> m_waiters = std::make_shared<Waiters>();
    /** @brief Held by close() while it joins the workers and closes the participants. */
    std::mutex m_closeMutex;
    /** @brief The thread inside close(), so a participant's close() that closes the simulation is refused. */
    std::atomic<std::thread::id> m_closingThread{};
};

// CheckedEndpoint members that tell the execution, which is complete from here on.

std::optional<interfaces::Status> CheckedEndpoint::_failure() const
{
    const auto owner = m_owner.lock();
    auto status = owner ? owner->getFailure() : std::nullopt;
    if (status)
    {
        status->details[std::string(details::g_kRunFailedDetail)] = true;
    }
    return status;
}

interfaces::Unexpected CheckedEndpoint::_stopped() const
{
    if (auto status = _failure())
    {
        return interfaces::Unexpected(std::move(*status));
    }
    return failure(interfaces::StatusCode::eStopped, "This process no longer takes part in the run");
}

template <class Result>
Result CheckedEndpoint::_observed(Result result)
{
    if (!result)
    {
        if (m_left.load())
        {
            return _stopped();
        }
        if (auto owner = m_owner.lock())
        {
            owner->callFailed(result.getError());
        }
    }
    return result;
}

interfaces::Result<bool> CheckedEndpoint::open(const ExecutionCallContext& context)
{
    if (m_left.load())
    {
        return _stopped();
    }
    auto opened = _observed(m_endpoint->open(context));
    if (!opened || !opened.getValue() || m_checked.load())
    {
        return opened;
    }
    auto binding = m_endpoint->getBinding();
    if (!binding)
    {
        return interfaces::Unexpected(std::move(binding.getError()));
    }
    m_barrierPassed = true;
    if (auto checked = checkBinding(binding.getValue(), m_expected); !checked)
    {
        // The participant cannot take part as attached: the host's run, which waits for it, fails, and so does
        // this process's part.
        reportFailure(checked.getError().message);
        if (auto owner = m_owner.lock())
        {
            owner->runEnded(checked.getError());
        }
        return interfaces::Unexpected(std::move(checked.getError()));
    }
    m_checked = true;
    if (auto owner = m_owner.lock())
    {
        owner->participantOpened();
    }
    return true;
}

interfaces::Result<ActivationReply> CheckedEndpoint::waitForActivation(const ExecutionCallContext& context)
{
    if (m_left.load())
    {
        if (auto status = _failure())
        {
            return interfaces::Unexpected(std::move(*status));
        }
        return ActivationReply{ ActivationOutcome::eStopped, m_endpoint->getCurrentTime(), 0 };
    }
    auto reply = _observed(m_endpoint->waitForActivation(context));
    if (reply && reply.getValue().outcome == ActivationOutcome::eStopped)
    {
        if (auto owner = m_owner.lock())
        {
            owner->runEnded(std::nullopt);
        }
    }
    return reply;
}

interfaces::Result<void> checkJoinConfig(const RemoteContextConfig& config)
{
    if (config.stageFree && !config.syncedInputs.empty())
    {
        return failure(interfaces::StatusCode::eInvalidArgument, "Synced inputs require a local stage");
    }
    if (config.pollInterval.count() <= 0)
    {
        return failure(interfaces::StatusCode::eInvalidArgument, "The poll interval must be positive");
    }
    for (const auto& input : config.syncedInputs)
    {
        if (auto checked = common::ovstage::checkNativeInput(input, true); !checked)
        {
            auto status = std::move(checked.getError());
            status.message = "Synced input rejected: " + status.message;
            return interfaces::Unexpected(std::move(status));
        }
    }
    return {};
}

std::optional<interfaces::Status> refuseClosedJoin(const std::atomic<bool>& closed)
{
    if (!closed.load())
    {
        return std::nullopt;
    }
    return interfaces::details::makeRunRetired("This process closed its joined simulation");
}

interfaces::Result<JoinedRun> joinSimulation(const RemoteContextConfig& config,
                                             std::shared_ptr<RemoteSimulationData> host,
                                             StageProvider stage,
                                             JoinClosed closed)
{
    // The callers check first, before they create anything; this protects a caller that does not.
    if (auto checked = checkJoinConfig(config); !checked)
    {
        return interfaces::Unexpected(std::move(checked.getError()));
    }
    auto control =
        RemoteSimulationControl::connect({ config.connection, config.simulationId, config.accessToken, config.deadline });
    if (!control)
    {
        return interfaces::Unexpected(std::move(control.getError()));
    }
    auto execution = std::make_shared<RemoteExecution>(
        config, std::move(host), std::move(control.getValue()), std::move(stage), std::move(closed));
    // The writer does not keep the run's execution alive: the context releases the simulation first.
    const std::weak_ptr<RemoteExecution> joined = execution;
    JoinedWriter write = [joined](const std::vector<interfaces::AttributeWrite>& writes) -> interfaces::Result<void>
    {
        const auto run = joined.lock();
        if (!run)
        {
            return interfaces::Unexpected(
                interfaces::details::makeRunRetired("This process closed its joined simulation"));
        }
        return run->writeInputBatch(writes);
    };
    try
    {
        return JoinedRun{ std::make_shared<isaacsim::simulation::Simulation>(std::move(execution)), std::move(write) };
    }
    catch (const interfaces::StatusError& error)
    {
        return interfaces::Unexpected(error.getStatus());
    }
}

} // namespace remote
} // namespace context
} // namespace isaacsim
