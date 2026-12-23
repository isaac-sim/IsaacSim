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

#include "Common.hpp"
#include "SensorOutputPublisher.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/interfaces/Cadence.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/common/ovstage/StageInputWatermarks.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/sensors/participant/SensorParticipant.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>
#include <ovsensors/ovsensors.h>
#include <ovsensors/ovsensors_types.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace participant
{
namespace
{

const isaacsim::common::logging::Logger g_kLogger("isaacsim.sensors.participant");

/** The RenderProduct attributes (IsaacSensorPublicationAPI) that route its sensor: whether it is enabled, the host
 * whose participant serves it, and the token of the provider that serves it. */
constexpr char g_kEnabledAttribute[] = "isaac:sensor:enabled";
constexpr char g_kHostAttribute[] = "isaac:sensor:host";
constexpr char g_kProviderAttribute[] = "isaac:sensor:provider";

/** The routing attributes of one RenderProduct, as IsaacSensorPublicationAPI defaults them when unauthored. */
struct RoutingAttributes
{
    bool enabled = true;
    uint64_t host = 0;
    std::string token;
    uint64_t writtenAt = 0; ///< The publication ordinal of the latest write of any of them.
};

/**
 * @brief Read the routing attributes of RenderProducts in one read.
 *
 * @param[in] state World state to read through.
 * @param[in] products RenderProduct prim paths, each once.
 * @param[in] ordinal Sealed ordinal to read at.
 *
 * @return The attributes of each product, or an error naming the attribute that does not hold one value of its kind
 *         on every product, such as a token array or a negative host. Read one product on its own to learn whether it
 *         is the one.
 */
interfaces::Result<std::map<std::string, RoutingAttributes>> readRoutingAttributes(
    const usd::ovstage::WorldState& state, const std::vector<std::string>& products, uint64_t ordinal)
{
    std::map<std::string, RoutingAttributes> routing;
    for (const std::string& product : products)
    {
        routing.emplace(product, RoutingAttributes{});
    }
    if (products.empty())
    {
        return routing;
    }
    auto rows = state.readAttributes(products, { g_kEnabledAttribute, g_kHostAttribute, g_kProviderAttribute }, ordinal);
    if (!rows)
    {
        return interfaces::Unexpected(rows.getError());
    }
    const auto wrong = [](const char* attribute, const char* kind)
    { return failure(std::string(attribute) + " does not hold " + kind, interfaces::StatusCode::eInvalidArgument); };
    // A numeric attribute holds one value per row.
    const auto numbers = [](const usd::ovstage::AttributeRows& row) -> const common::array::Array*
    {
        const auto* values = std::get_if<common::array::Array>(&row.values.getStorage());
        return values && values->shape() == common::array::Shape{ static_cast<int64_t>(row.paths.size()) } ? values :
                                                                                                             nullptr;
    };
    const usd::ovstage::AttributeRows& enabled = rows.getValue()[0];
    const auto* flags = numbers(enabled);
    if (!enabled.paths.empty() && (!flags || flags->dtype() != common::array::Dtype::Bool()))
    {
        return wrong(g_kEnabledAttribute, "one boolean");
    }
    const auto enabledValues = enabled.paths.empty() ? std::vector<bool>{} : flags->get<std::vector<bool>>();
    for (size_t row = 0; row < enabled.paths.size(); ++row)
    {
        routing.at(enabled.paths[row]).enabled = enabledValues[row];
    }
    const usd::ovstage::AttributeRows& host = rows.getValue()[1];
    const auto* hosts = numbers(host);
    if (!host.paths.empty() && (!hosts || !hosts->dtype().isIntegral()))
    {
        return wrong(g_kHostAttribute, "one nonnegative integer");
    }
    const auto hostValues = host.paths.empty() ? std::vector<int64_t>{} : hosts->get<std::vector<int64_t>>();
    for (size_t row = 0; row < host.paths.size(); ++row)
    {
        const int64_t value = hostValues[row];
        if (value < 0)
        {
            return wrong(g_kHostAttribute, "one nonnegative integer");
        }
        routing.at(host.paths[row]).host = static_cast<uint64_t>(value);
    }
    const usd::ovstage::AttributeRows& token = rows.getValue()[2];
    const auto* tokens = std::get_if<interfaces::Values::StringList>(&token.values.getStorage());
    if (!token.paths.empty() && (!tokens || tokens->size() != token.paths.size()))
    {
        return wrong(g_kProviderAttribute, "one token");
    }
    for (size_t row = 0; row < token.paths.size(); ++row)
    {
        routing.at(token.paths[row]).token = (*tokens)[row];
    }
    // The stage keeps the latest write of each value, so its ordinal says whether a product was written since a given
    // ordinal, also when the write left the value as it was.
    for (const usd::ovstage::AttributeRows& row : rows.getValue())
    {
        for (size_t index = 0; index < row.paths.size(); ++index)
        {
            uint64_t& writtenAt = routing.at(row.paths[index]).writtenAt;
            writtenAt = std::max(writtenAt, row.publicationOrdinals.at(index));
        }
    }
    return routing;
}

/**
 * @brief List the RenderProduct prims of the stage.
 *
 * @param[in] state World state to read through.
 * @param[in] ordinal Sealed ordinal to read at.
 *
 * @return The prim paths, sorted, or an error if the stage cannot be read.
 */
interfaces::Result<std::vector<std::string>> listRenderProducts(const usd::ovstage::WorldState& state, uint64_t ordinal)
{
    interfaces::Query products;
    products.in("usd-prim-type", { "RenderProduct" });
    auto listed = state.read(products, "usd-path", ordinal);
    if (!listed)
    {
        if (interfaces::details::isAbsent(listed.getError()))
        {
            return std::vector<std::string>{};
        }
        return prefixed("list the RenderProducts: ", listed.getError());
    }
    const auto* paths = std::get_if<interfaces::Values::StringList>(&listed.getValue().getStorage());
    if (!paths)
    {
        return failure("list the RenderProducts: the paths are not text");
    }
    std::vector<std::string> sorted = *paths;
    std::sort(sorted.begin(), sorted.end());
    return sorted;
}

/**
 * @brief Whether a change of the attribute @p name of a served product's prim changes the sensor's configuration, which
 * ovsensors requires to be fixed while the sensor lives.
 * @details Motion, the routing attributes, the frames that participants publish, and the renderer's settings
 * (`omni:rtx:*`, which OVRTX's schemas apply to every RenderProduct and camera) are not configuration.
 */
bool isConfiguration(const std::string& name)
{
    return !common::ovstage::isNonSceneStoredName(name) && name != "omni:xform" && name != "omni:resetXformStack" &&
           name != "omni:fabric:worldMatrix" && name.rfind("xformOp", 0) != 0 && name != g_kEnabledAttribute &&
           name != g_kHostAttribute && name != g_kProviderAttribute && name.rfind("omni:rtx:", 0) != 0;
}

/**
 * @brief Read the RenderVars that a RenderProduct's `orderedVars` selects, with their `sourceName`s.
 *
 * @param[in] state World state to read through.
 * @param[in] product RenderProduct prim path.
 * @param[in] ordinal Sealed ordinal to read at.
 *
 * @return The RenderVars in `orderedVars` order, empty when the product selects none, or an error if they cannot be
 *         read.
 */
interfaces::Result<std::vector<OutputVariable>> readRenderVars(const usd::ovstage::WorldState& state,
                                                               const std::string& product,
                                                               uint64_t ordinal)
{
    auto ordered = state.read(interfaces::Query(std::vector<std::string>{ product }), "orderedVars", ordinal);
    if (!ordered && !interfaces::details::isAbsent(ordered.getError()))
    {
        return prefixed("read orderedVars: ", ordered.getError());
    }
    const auto* targets =
        ordered ? std::get_if<interfaces::Values::NestedStringList>(&ordered.getValue().getStorage()) : nullptr;
    std::vector<OutputVariable> variables;
    if (!targets || targets->size() != 1 || targets->front().empty())
    {
        return variables;
    }
    auto sources = state.read(interfaces::Query(targets->front()), "sourceName", ordinal);
    if (!sources)
    {
        return prefixed("read the sourceName of its RenderVars: ", sources.getError());
    }
    const auto* names = std::get_if<interfaces::Values::StringList>(&sources.getValue().getStorage());
    if (!names || names->size() != targets->front().size())
    {
        return failure("the sourceName of a RenderVar is not one string", interfaces::StatusCode::eInvalidArgument);
    }
    for (size_t index = 0; index < names->size(); ++index)
    {
        variables.push_back({ (*names)[index], targets->front()[index] });
    }
    return variables;
}

} // namespace

SensorParticipant::SensorParticipant(std::string name,
                                     std::optional<common::interfaces::Cadence> cadence,
                                     Providers&& providers,
                                     Options options)
    : m_name(std::move(name)),
      m_cadence(std::move(cadence)),
      m_publisher(std::make_unique<SensorOutputPublisher>()),
      m_options(options),
      m_logged(std::make_unique<LogOnce>())
{
    // The swap does not throw, so the providers either stay with the caller or belong to a complete participant whose
    // destructor destroys them.
    m_providers.swap(providers);
}

SensorParticipant::~SensorParticipant()
{
    m_publisher->releaseSensors();
    // A step that is still running blocks cleanup, and a destructor cannot be retried by its caller. Retry within the
    // destructor window (each attempt waits up to the close wait), then say what was leaked.
    const auto deadline = deadlineAfter(m_options.destructorWindow);
    auto cleaned = _cleanup();
    while (!cleaned && (!m_operations.empty() || !m_kept.empty() || m_phase == Phase::eResetPending || m_served.empty()) &&
           m_instance && !m_instanceFailed && std::chrono::steady_clock::now() < deadline)
    {
        // A refusal that returns at once, such as a pending reset that ovsensors answers BUSY, must not spin.
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        cleaned = _cleanup();
    }
    if (!cleaned)
    {
        ISAACSIM_LOG_ERROR(g_kLogger, "[{}] could not release its sensors, and they are leaked: {}", m_name,
                           cleaned.getError().message);
        // The leaked ovsensors instance still runs the providers and reads the stage, so neither the providers nor the
        // world state that holds the stage open is released.
        for (auto& [token, provider] : m_providers)
        {
            (void)provider.release();
        }
        (void)m_state.release();
    }
}

interfaces::Result<interfaces::Timestamp> SensorParticipant::getNextActivationTime() const
{
    if (!m_cadence)
    {
        return failure(m_name +
                           ": the participant has no rate, so it can only be attached reactively; give it a rate to "
                           "attach it at a fixed rate",
                       interfaces::StatusCode::ePreconditionFailed);
    }
    return m_cadence->getNextTime();
}

interfaces::Result<void> SensorParticipant::initializeNative(const ovstage::NativeInitialization& initialization)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.sensors.participant");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "SensorParticipant.initializeNative");

    // A failed initialize cleans up, so only a successful one needs close before another.
    if (m_instance)
    {
        return failure(m_name + ": already initialized", interfaces::StatusCode::ePreconditionFailed);
    }
    // The participant reads the stage at the input ordinal and writes at the output ordinal, which must come after it.
    if (initialization.outputOrdinal <= initialization.inputOrdinal)
    {
        return failure(m_name + ": the output ordinal " + std::to_string(initialization.outputOrdinal) +
                           " is not after the input ordinal " + std::to_string(initialization.inputOrdinal),
                       interfaces::StatusCode::eInvalidArgument);
    }
    // The participant drops a slow step before the host fails the run for an activation that took too long. A joined
    // process does not know its host's timeout (zero).
    const interfaces::Duration host = initialization.activationTimeout;
    const interfaces::Duration threeQuarters = host - host / 4;
    for (const auto& deadline : { m_options.deadline, m_options.firstStepDeadline })
    {
        if (deadline && host > interfaces::Duration::zero() && *deadline >= host)
        {
            return failure(m_name + ": a deadline of " + std::to_string(deadline->count()) +
                               " ns is not below the host's activation timeout of " + std::to_string(host.count()) + " ns",
                           interfaces::StatusCode::eInvalidArgument);
        }
    }
    const bool known = host > interfaces::Duration::zero();
    m_deadline = m_options.deadline.value_or(
        known ? std::min<interfaces::Duration>(threeQuarters, std::chrono::seconds(10)) : std::chrono::seconds(10));
    m_firstStepDeadline = m_options.firstStepDeadline.value_or(known ? std::max(threeQuarters, m_deadline) : m_deadline);
    m_stage = static_cast<ovstage_instance_t*>(initialization.stage.stage);
    m_stageId = initialization.stage.stageId;
    m_reactive = initialization.reactive;
    if (auto setUp = _setUp(initialization.inputOrdinal); !setUp)
    {
        m_publisher->releaseSensors();
        (void)_cleanup(); // the set-up failure is the one to report
        return prefixed(m_name + ": ", setUp.getError());
    }
    // Frames go through the participant's WorldState; only a provider can write the stage otherwise.
    m_providersWriteStage = std::any_of(
        m_providers.begin(), m_providers.end(), [](const auto& entry) { return entry.second.get()->writesStage; });
    // A sensor that observes the physics bodies, such as a camera, sees them where the host's physics put them when
    // this participant runs in another process.
    m_inputs.clear();
    if (std::any_of(m_providers.begin(), m_providers.end(),
                    [](const auto& entry) { return entry.second.get()->observesPhysicsBodies; }))
    {
        auto bodies = usd::ovstage::readEnabledPhysicsBodyPaths(*m_state, initialization.inputOrdinal);
        if (!bodies)
        {
            m_publisher->releaseSensors();
            (void)_cleanup();
            return prefixed(m_name + ": list the physics bodies: ", bodies.getError());
        }
        if (!bodies.getValue().empty())
        {
            for (const char* attribute : { "omni:xform", "omni:resetXformStack" })
            {
                m_inputs.push_back({ bodies.getValue(), attribute });
            }
        }
    }
    return {};
}

std::vector<ovstage::NativeInput> SensorParticipant::getNativeInputs() const
{
    // Initialization resolves the bodies; the host queries the inputs after it, on the same worker.
    return m_inputs;
}

ovstage::NativeOutputWrites SensorParticipant::lastOutputWrites() const noexcept
{
    // Initialization resolves the providers; the host asks after activations, on the same worker.
    // A provider that writes the stage may write anything, so its writes count as structure.
    return m_providersWriteStage ? ovstage::NativeOutputWrites::eStructure : ovstage::NativeOutputWrites::eWorldStateOnly;
}

interfaces::Result<bool> SensorParticipant::executeNative(const ovstage::NativeActivation& activation)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.sensors.participant");
    ISAACSIM_PROFILE_REGION(
        s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "SensorParticipant.executeNative");

    // A resumed participant skips the time it was suspended, so a stateful sensor must not differentiate across the
    // gap.
    if (m_epoch && *m_epoch != activation.epoch)
    {
        _needReset();
    }
    m_epoch = activation.epoch;
    // The time-zero activation has no interval to simulate, and ovsensors steps need a positive delta. It does fix
    // the time origin: frames carry the sensors' clock, which must match simulation time.
    interfaces::Result<bool> result = false;
    if (activation.elapsed.count() <= 0 && activation.time != 0)
    {
        // Rejoin the providers at this time within the activation's deadline, as any other reset. One that cannot run
        // or finish now stays required, and the next step waits for it.
        _needReset();
        auto reset = _reset(activation, deadlineAfter(m_deadline), true);
        result = reset ? interfaces::Result<bool>(false) : interfaces::Unexpected(reset.getError());
    }
    else if (activation.elapsed.count() > 0)
    {
        m_resetCounted = false;
        result = _step(activation);
        // Whether each of the last Options::resetWindow activations needed a reset other than a clock alignment.
        m_resets.push_back(m_resetCounted);
        if (m_resets.size() > m_options.resetWindow)
        {
            m_resets.pop_front();
        }
        const auto resets = static_cast<size_t>(std::count(m_resets.begin(), m_resets.end(), true));
        if (result && resets > m_options.maxResets)
        {
            result = failure(std::to_string(resets) + " of the last " + std::to_string(m_resets.size()) +
                             " activations needed a reset of the providers");
        }
    }
    // A reactive attachment follows its trigger producers, not the cadence, which the host does not query.
    if (result && m_cadence && !m_reactive)
    {
        if (auto accepted = m_cadence->accept(activation.time); !accepted)
        {
            result = interfaces::Unexpected(accepted.getError());
        }
    }
    if (!result)
    {
        return prefixed(m_name + ": ", result.getError());
    }
    return result;
}

/**
 * @brief Run the stages of an activation: release what finished, follow the products, reset the providers if they
 * need it, step, fetch and map, and write every frame at once.
 *
 * @param[in] activation Activation to step for.
 *
 * @return `true` if the function wrote to the stage, `false` if it wrote nothing. Returns an error if the activation
 *         fails, which stops the simulation.
 */
interfaces::Result<bool> SensorParticipant::_step(const ovstage::NativeActivation& activation)
{
    const auto start = std::chrono::steady_clock::now();
    // Stage 0: release the steps and mappings that finished, without waiting.
    if (auto advanced = _advance(OVSENSORS_TIMEOUT_POLL); !advanced)
    {
        return interfaces::Unexpected(advanced.getError());
    }
    // With no sensor, nothing steps a pending reset to its end: finish it here, so the products can be followed again.
    if (m_served.empty() && m_phase == Phase::eResetPending)
    {
        if (auto reset = _reset(activation, deadlineAfter(m_deadline), false); !reset)
        {
            return interfaces::Unexpected(reset.getError());
        }
    }
    // Stage 1: follow the products, unless a step or a reset still refers to the sensors; ovsensors destroys a sensor
    // only when none does.
    const auto sensors = std::make_pair(m_nextKey, m_served.size());
    if (m_operations.empty() && m_phase != Phase::eResetPending)
    {
        if (auto discovered = _discover(activation.inputOrdinal); !discovered)
        {
            return interfaces::Unexpected(discovered.getError());
        }
    }
    if (m_served.empty())
    {
        // Nothing to step or publish, so the providers' clock stands still: a sensor created later must not sample from
        // that time. A reset rejoins them at the start of the activation that steps it. Nothing waits meanwhile.
        _needReset();
        m_waitingSince.reset();
        m_carried = {};
        // A product whose create asked for a reset is created after one: with no sensor to step, reset to the end of
        // this activation.
        auto reset = m_retry ? _reset(activation, deadlineAfter(m_deadline), true) : interfaces::Result<bool>(false);
        return reset ? interfaces::Result<bool>(false) : interfaces::Unexpected(reset.getError());
    }
    // One deadline, from the start of the activation, for its reset, step, fetch and maps, so together they leave the
    // activation within the host's limit. An activation that steps a sensor for the first time has the first-step
    // deadline, which also covers the creation of its sensors.
    const bool first =
        std::any_of(m_served.begin(), m_served.end(), [](const Served& served) { return !served.stepped; });
    const interfaces::Duration budget = first ? m_firstStepDeadline : m_deadline;
    const auto deadline = deadlineAfter(budget) - (std::chrono::steady_clock::now() - start);
    // Never step on top of a stale step: fetching the new step would first resolve the stale one against this
    // activation's stage data, and stateful sensors would differentiate across it. Wait, then reset.
    // The wait counts only against the wait limit; releasing the step counts its reset.
    if (std::any_of(m_operations.begin(), m_operations.end(), [](const Operation& operation) { return operation.stale; }))
    {
        _needReset();
        return _stepFailed(activation, "waiting for a timed-out step to finish", false);
    }
    // Stages 2 and 3: reset if the providers need it, then step. A step answered RESET_REQUIRED gets one more reset and
    // step in this activation.
    bool resetRan = false;
    std::vector<ovsensors_sensor_t*> stepped;
    for (const Served& served : m_served)
    {
        stepped.push_back(served.sensor);
    }
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.sensors.participant");
    ovsensors_enqueue_result_t enqueued{ OVSENSORS_API_RESET_REQUIRED, OVSENSORS_INVALID_OP_ID };
    for (int attempt = 0; attempt < 2 && enqueued.status == OVSENSORS_API_RESET_REQUIRED; ++attempt)
    {
        resetRan = resetRan || m_phase != Phase::eReady;
        auto reset = _reset(activation, deadline, m_resetAlone);
        if (!reset)
        {
            return interfaces::Unexpected(reset.getError());
        }
        if (m_phase != Phase::eReady)
        {
            return _stepFailed(activation,
                               m_phase == Phase::eResetPending ? "waiting for the providers to reset" :
                                                                 "the providers could not reset yet",
                               false);
        }
        if (reset.getValue())
        {
            // The providers stand at the end of this activation, and the next one has the whole deadline to step.
            return _stepFailed(
                activation, "the providers reset to the end of this activation; the next one steps", false);
        }
        // Too little of the deadline is left after sensors were added or removed: the next activation steps over both
        // intervals, so the sensors keep their history. Their frames stay as the stage has them.
        const auto left = deadline - std::chrono::steady_clock::now();
        if (attempt == 0 && sensors != std::make_pair(m_nextKey, m_served.size()) &&
            left < std::max<interfaces::Duration>(m_stepTime.value_or(budget / 2), budget / 2))
        {
            m_carried += activation.elapsed;
            return false;
        }
        // A reset drops the interval of a skipped step: the providers stand at this activation's start.
        const double elapsed = std::chrono::duration<double>(activation.elapsed + m_carried).count();
        {
            // The providers compute their samples when the step is enqueued.
            ISAACSIM_PROFILE_REGION(
                s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "SensorParticipant._step.enqueue");
            enqueued = ovsensors_step(m_instance, stepped.data(), stepped.size(), elapsed, activation.inputOrdinal);
        }
        const Outcome outcome = policy(Call::eStep, enqueued.status);
        if (outcome == Outcome::eFatal)
        {
            return ovsensorsError(std::string("step (") + statusName(enqueued.status) + ")");
        }
        if (outcome == Outcome::eNeedsReset)
        {
            // A provider's time may be inconsistent: rejoin every provider at this step's start.
            _needReset(true);
        }
    }
    if (enqueued.status != OVSENSORS_API_SUCCESS)
    {
        // RESET_REQUIRED right after a reset: the step does not advance the sensors' clock. Rejoin at the next
        // activation's start.
        return _stepFailed(activation, "the step needs a reset of the providers again after one");
    }
    const auto stepStart = std::chrono::steady_clock::now();
    m_carried = {};
    m_waitingSince.reset();
    for (Served& served : m_served)
    {
        served.stepped = true;
    }
    // Stage 4: fetch within the deadline, and map the outputs; stage 5, in _publishAll(): write every frame at once.
    m_operations.push_back({ enqueued.op_index });
    ovsensors_step_result_set_t results{};
    const ovsensors_api_status_t fetched = [&]()
    {
        ISAACSIM_PROFILE_REGION(
            s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "SensorParticipant._step.fetch");
        return ovsensors_fetch_result_set(m_instance, enqueued.op_index, remainingUntil(deadline), &results).status;
    }();
    const Outcome fetchOutcome = policy(Call::eFetch, fetched);
    if (fetchOutcome == Outcome::eFatal)
    {
        return ovsensorsError(std::string("fetch results (") + statusName(fetched) + ")");
    }
    if (fetchOutcome == Outcome::eWait)
    {
        m_operations.back().stale = true; // released by a later activation, once it resolves
        // After a reset in the same activation, a reset and a step would time out together again: the next reset runs
        // in an activation of its own.
        m_resetAlone = m_resetAlone || resetRan;
        return _stepFailed(activation, std::string("fetching results timed out") + (resetRan ? " after a reset" : ""));
    }
    // Copied now: the detail is borrowed from the operation, which its release retires. A provider needing a reset at
    // fetch shows up as OP_FAILED, and ovsensors then refuses the next step with RESET_REQUIRED.
    const std::string detail = fetchOutcome == Outcome::eCount ?
                                   toString(ovsensors_get_last_op_error(m_instance, enqueued.op_index)) :
                                   std::string();
    // An activation between the participant's scheduled outputs steps, but writes nothing.
    interfaces::Result<bool> published = fetchOutcome == Outcome::eCount || !activation.publishesOutput ?
                                             interfaces::Result<bool>(false) :
                                             _publishAll(results, activation, deadline);
    m_operations.back().resolved = true;
    if (auto released = _advance(OVSENSORS_TIMEOUT_POLL); !released && published)
    {
        published = interfaces::Unexpected(released.getError());
    }
    if (!published || fetchOutcome == Outcome::eCount)
    {
        return published ? _stepFailed(activation, "fetch results: " + detail) : published;
    }
    m_stepTime = std::chrono::duration_cast<interfaces::Duration>(std::chrono::steady_clock::now() - stepStart);
    m_failedSteps = 0;
    m_stepFailureReported = false;
    return published.getValue();
}

/**
 * @brief Require a reset of the providers before the next step, unless one is pending, which comes first.
 * @param[in] counted Whether the reset counts against Options::maxResets: any reset but a clock alignment.
 */
void SensorParticipant::_needReset(bool counted)
{
    m_resetCounted = m_resetCounted || counted;
    if (m_phase == Phase::eReady)
    {
        m_phase = Phase::eNeedsReset;
    }
}

/**
 * @brief Invalidate the current frame of every sensor after a step failed as a whole.
 *
 * @details
 * The function logs the failure once until a step succeeds. An activation that only waits, for a timed-out step or a
 * reset, does not count against Options::maxFailedSteps, but it fails when the wait is longer than
 * Options::waitLimit.
 *
 * @param[in] activation Activation of the failed step.
 * @param[in] message Reason of the failure, which the function logs.
 * @param[in] counted Whether the failure counts against Options::maxFailedSteps. False for an activation that waits.
 *
 * @return `true` if the function invalidated the frames of at least one sensor, `false` when there is none or the
 *         activation does not publish. Returns an error if the failure limits are exceeded or a frame cannot be
 *         prepared or written.
 */
interfaces::Result<bool> SensorParticipant::_stepFailed(const ovstage::NativeActivation& activation,
                                                        const std::string& message,
                                                        bool counted)
{
    if (counted)
    {
        if (++m_failedSteps > m_options.maxFailedSteps)
        {
            return failure(std::to_string(m_failedSteps) + " consecutive steps failed; the last: " + message);
        }
    }
    else
    {
        const auto now = std::chrono::steady_clock::now();
        if (!m_waitingSince)
        {
            m_waitingSince = now;
        }
        if (now - *m_waitingSince > m_options.waitLimit)
        {
            return failure(
                "waited longer than " +
                std::to_string(std::chrono::duration_cast<std::chrono::milliseconds>(m_options.waitLimit).count()) +
                " ms: " + message);
        }
    }
    if (!m_stepFailureReported)
    {
        m_stepFailureReported = true;
        ISAACSIM_LOG_WARNING(g_kLogger, "[{}] step failed: {}; publishing every sensor as invalid", m_name, message);
    }
    if (!activation.publishesOutput)
    {
        return false;
    }
    m_publisher->checkpoint(); // a failed activation leaves the publication state as the stage has it
    std::vector<AttributeWrite> writes;
    for (const Served& served : m_served)
    {
        if (auto done = m_publisher->prepare(served.key, nullptr, m_instance, writes, {}); !done)
        {
            m_publisher->rollback();
            return prefixed("sensor " + served.product + ": ", done.getError());
        }
    }
    if (auto written = writeMergedAttributes(*m_state, writes, activation.outputOrdinal, m_options.maxMergedRowBytes);
        !written)
    {
        m_publisher->rollback();
        return interfaces::Unexpected(written.getError());
    }
    return !m_served.empty();
}

/**
 * @brief Reset every provider, if they need it and no step or mapping is outstanding.
 *
 * @details
 * The providers reset to the start of the activation, so it can then step over its interval, or with @p toEnd to its
 * end, so the activation steps nothing and the next one steps from there. A reset that does not finish by
 * @p deadline stays pending in ovsensors, which finishes it only for the same time; a later activation retries it,
 * then resets to its own time if that differs. ovsensors starts a reset only once it accepts the attempt, so an
 * attempt it refuses (BUSY) leaves nothing pending.
 *
 * @param[in] activation Activation whose start, or end, is the reset time.
 * @param[in] deadline The activation's deadline.
 * @param[in] toEnd Whether to reset to the end of the activation rather than its start.
 *
 * @return Whether the providers now stand at the end of the activation, which then must not step. Without an error,
 *         a phase other than Phase::eReady means the reset did not run or did not finish in time. Returns an error if
 *         the reset fails.
 */
interfaces::Result<bool> SensorParticipant::_reset(const ovstage::NativeActivation& activation,
                                                   std::chrono::steady_clock::time_point deadline,
                                                   bool toEnd)
{
    if (m_phase == Phase::eReady || !m_operations.empty() || !m_kept.empty())
    {
        return false;
    }
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.sensors.participant");
    ISAACSIM_PROFILE_REGION(
        s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "SensorParticipant._resetIfRequired");

    const double start = static_cast<double>(activation.time - activation.elapsed.count()) * 1e-9;
    const double end = static_cast<double>(activation.time) * 1e-9;
    const double wanted = toEnd ? end : start;
    // Finish a pending reset first, at its own time.
    const double target = m_phase == Phase::eResetPending ? m_resetTime : wanted;
    const ovsensors_api_status_t status = ovsensors_reset(m_instance, target, remainingUntil(deadline)).status;
    const Outcome outcome = policy(Call::eReset, status);
    if (outcome == Outcome::eWait)
    {
        // The activation publishes its sensors as invalid and a later one retries; the wait fails after
        // Options::waitLimit. A reset refused with BUSY, behind cleanup that a failed map left, starts nothing.
        if (status == OVSENSORS_API_TIMEOUT)
        {
            m_phase = Phase::eResetPending;
            m_resetTime = target;
        }
        return false;
    }
    // Only success and a terminal provider failure (OP_FAILED) end a pending reset, so a fatal status leaves it pending
    // for close() to finish; after OP_FAILED, another reset is needed, which counts.
    if (outcome == Outcome::eFatal)
    {
        return ovsensorsError(std::string("reset the providers (") + statusName(status) + ")");
    }
    m_phase = Phase::eNeedsReset;
    if (outcome == Outcome::eNeedsReset)
    {
        _needReset(true);
        ISAACSIM_LOG_WARNING(
            g_kLogger, "[{}] a reset of the providers failed: {}", m_name, toString(ovsensors_get_last_error()));
        return false;
    }
    // A pending reset that finished elsewhere, even at this activation's start when it must reset to its end, is
    // followed by a reset to where the activation needs the providers.
    if (target != wanted)
    {
        return _reset(activation, deadline, toEnd);
    }
    m_phase = Phase::eReady;
    m_resetAlone = false; // a reset completed; a later one steps in its own activation again, unless it times out
    m_carried = {};
    m_publisher->markReset(); // the current frames become stale
    ISAACSIM_LOG_INFO(g_kLogger, "[{}] reset every sensor to {:.9f} s; stateful sensors restart", m_name, target);
    return toEnd && end != start;
}

/**
 * @brief Resolve and release the steps not released yet, oldest first, then repeat the kept cleanup calls.
 *
 * @details The steps stop at the first one still running, or whose release waits for an earlier one or must be
 * repeated. A stale step, once released, requires a reset of the providers.
 *
 * @param[in] timeout Time limit in nanoseconds to wait for each step to resolve.
 *
 * @return Success, also when something is not released yet. Returns an error if a cleanup call fails for good.
 */
interfaces::Result<void> SensorParticipant::_advance(ovsensors_timeout_ns_t timeout)
{
    while (!m_operations.empty())
    {
        Operation& operation = m_operations.front();
        ovsensors_step_result_set_t results{};
        const ovsensors_api_status_t fetched =
            operation.resolved ? OVSENSORS_API_SUCCESS :
                                 ovsensors_fetch_result_set(m_instance, operation.id, timeout, &results).status;
        if (policy(Call::eFetch, fetched) == Outcome::eWait)
        {
            break; // still running; later steps wait behind it
        }
        operation.resolved = true;
        // As in the activation's own fetch; the step is released by the next advance.
        if (policy(Call::eFetch, fetched) == Outcome::eFatal)
        {
            return ovsensorsError(std::string("fetch a step (") + statusName(fetched) + ")");
        }
        const ovsensors_api_status_t released = ovsensors_release_result_set(m_instance, operation.id).status;
        const Outcome outcome = policy(Call::eRelease, released);
        if (outcome == Outcome::eRetry)
        {
            if (auto counted = _cleanupFailed(operation.failures, released, "release a step"); !counted)
            {
                return counted;
            }
        }
        if (outcome == Outcome::eWait || outcome == Outcome::eRetry)
        {
            break;
        }
        if (outcome != Outcome::eDone)
        {
            return ovsensorsError("release a step");
        }
        if (released == OVSENSORS_API_INVALID_HANDLE && m_logged->first("", "release INVALID_HANDLE"))
        {
            ISAACSIM_LOG_WARNING(
                g_kLogger, "[{}] ovsensors no longer knew a step to release; it counts as released", m_name);
        }
        // A stale step was resolved from newer stage data than its own, so stateful sensors' history is suspect.
        if (operation.stale)
        {
            _needReset(true);
        }
        m_operations.pop_front();
    }
    return _retryKept();
}

/**
 * @brief Unmap again the outputs, and destroy again the sensors, whose cleanup a provider failed.
 *
 * @return Success, also when one is kept again. Returns an error if one fails for good.
 */
interfaces::Result<void> SensorParticipant::_retryKept()
{
    for (auto kept = m_kept.begin(); kept != m_kept.end();)
    {
        const std::string call = kept->sensor ? "destroy sensor " + kept->product : "unmap an output";
        const ovsensors_api_status_t status = kept->sensor ?
                                                  ovsensors_destroy_sensor(kept->sensor).status :
                                                  ovsensors_unmap_output(m_instance, kept->map, { 0, 0 }).status;
        const Outcome outcome = policy(kept->sensor ? Call::eDestroySensor : Call::eUnmap, status);
        if (outcome == Outcome::eDone)
        {
            kept = m_kept.erase(kept);
            continue;
        }
        if (outcome == Outcome::eFatal)
        {
            return ovsensorsError(call);
        }
        if (outcome == Outcome::eRetry)
        {
            if (auto counted = _cleanupFailed(kept->failures, status, call.c_str()); !counted)
            {
                return counted;
            }
        }
        ++kept;
    }
    return {};
}

/**
 * @brief Destroy a sensor, or keep it to destroy again when a provider's cleanup fails, as ovsensors requires.
 *
 * @details A kept sensor still holds its product's claim, so the product is served again only once it is destroyed.
 *
 * @return Success, also when the sensor is kept. Returns an error if ovsensors cannot destroy it, or past the cleanup
 *         limit.
 */
interfaces::Result<void> SensorParticipant::_destroy(ovsensors_sensor_t* sensor, const std::string& product)
{
    const ovsensors_api_status_t status = ovsensors_destroy_sensor(sensor).status;
    const Outcome outcome = policy(Call::eDestroySensor, status);
    if (outcome == Outcome::eFatal)
    {
        return ovsensorsError("destroy sensor " + product);
    }
    if (outcome != Outcome::eDone)
    {
        m_kept.push_back({ 0, sensor, product });
    }
    // The first failure counts, as a release's does.
    return outcome == Outcome::eRetry ?
               _cleanupFailed(m_kept.back().failures, status, ("destroy sensor " + product).c_str()) :
               interfaces::Result<void>();
}

/**
 * @brief Count a cleanup call that a provider failed in @p failures, which fails past Options::maxCleanupRetries in a
 * row. RESET_REQUIRED also resets the providers before the next step.
 */
interfaces::Result<void> SensorParticipant::_cleanupFailed(uint32_t& failures,
                                                           ovsensors_api_status_t status,
                                                           const char* call)
{
    if (status == OVSENSORS_API_RESET_REQUIRED)
    {
        _needReset(true);
    }
    if (++failures > m_options.maxCleanupRetries)
    {
        return ovsensorsError(std::string(call) + " failed " + std::to_string(failures) + " times in a row (" +
                              statusName(status) + ")");
    }
    return {};
}

interfaces::Result<void> SensorParticipant::close()
{
    m_publisher->releaseSensors(); // the publishers borrow the stage, which outlives close
    if (auto cleaned = _cleanup(); !cleaned)
    {
        // The caller may retry close(); nothing is released until it succeeds, so say why it did not.
        ISAACSIM_LOG_WARNING(
            g_kLogger, "[{}] close did not release the sensors yet: {}", m_name, cleaned.getError().message);
        return prefixed(m_name + ": ", cleaned.getError());
    }
    return {};
}

interfaces::Result<void> SensorParticipant::_setUp(uint64_t inputOrdinal)
{
    if (m_providers.empty())
    {
        return failure("the providers were used by an earlier initialization; create a new participant",
                       interfaces::StatusCode::ePreconditionFailed);
    }
    auto state = usd::ovstage::WorldState::create(m_stageId);
    if (!state)
    {
        return interfaces::Unexpected(state.getError());
    }
    m_state = std::move(state.getValue());
    // The ovsensors instance uses the native stage until close(); keep its owner from closing it meanwhile. Holding it
    // also lets the world state keep the selections of repeated batch writes.
    if (auto held = m_state->holdStageOpen(); !held)
    {
        return interfaces::Unexpected(held.getError());
    }
    std::vector<ovsensors_provider_t> bundles;
    for (const auto& [token, provider] : m_providers)
    {
        bundles.push_back(provider.get()->bundle);
    }
    // The bundle array is borrowed only for this call; the contexts until the instance is destroyed.
    if (ovsensors_create_instance(bundles.data(), bundles.size(), &m_instance).status != OVSENSORS_API_SUCCESS)
    {
        return ovsensorsError("create instance");
    }
    if (ovsensors_attach_ovstage(m_instance, m_stage).status != OVSENSORS_API_SUCCESS)
    {
        return ovsensorsError("attach to the stage");
    }
    // The products of this host, as the stage holds them now; later activations follow its changes.
    if (auto discovered = _discover(inputOrdinal); !discovered)
    {
        return discovered;
    }
    return {};
}

/**
 * @brief Serve the RenderProducts of this host that are enabled, as the stage holds them at @p inputOrdinal.
 *
 * @details
 * The function lists the products again only after a change of presence or a write of a prim type since the last
 * discovery, and reads their routing attributes only when the list or one of them changed. It destroys the sensor of a
 * product that is gone, disabled, of another host, or routed by another token, and creates a sensor for each wanted
 * product that is neither served nor refused. A refused product is tried again when one of its routing attributes is
 * written, also back to the value it held, or when a sensor is destroyed, which can free a RenderVar it selects. Call
 * it only when no step and no reset of the providers is pending, as ovsensors requires to destroy a sensor.
 *
 * @param[in] inputOrdinal Sealed ordinal to read the stage at.
 *
 * @return Success, or an error if the products cannot be listed, a sensor cannot be created for a reason that is not
 *         the product's, or a sensor cannot be destroyed or its RenderVars resumed.
 */
interfaces::Result<void> SensorParticipant::_discover(uint64_t inputOrdinal)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.sensors.participant");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "SensorParticipant._discover");
    if (m_discoveredAt && *m_discoveredAt >= inputOrdinal)
    {
        return {};
    }
    for (const std::string& prim : std::exchange(m_unlisted, {}))
    {
        _watch(prim, inputOrdinal);
    }
    // The products are listed again only after a change of presence, which a change read cannot see, or a write of a
    // prim type; every product's routing is read only when the list, a routing attribute or a prim type changed.
    std::set<std::string> removed; // products whose routing attributes were removed since the last discovery
    std::set<std::string> edited; // served products whose configuration changed since the last discovery
    bool routed = m_discoveredAt && !m_retry;
    bool relist = !routed; // the first discovery and a retry list the products
    if (m_discoveredAt)
    {
        // One read of the stage's changes since the last discovery. Edits are noticed only while OVStage keeps that
        // history: a read it can no longer serve reads every product's routing again, and recreates no sensor.
        std::vector<std::string> names{ g_kEnabledAttribute, g_kHostAttribute, g_kProviderAttribute, "usd-prim-type" };
        names.insert(names.end(), m_configuration.begin(), m_configuration.end());
        auto changes = m_state->readChanges(*m_discoveredAt, inputOrdinal, {}, names);
        routed = routed && changes;
        for (size_t index = 0; changes && index < changes.getValue().size(); ++index)
        {
            const usd::ovstage::AttributeRows& rows = changes.getValue()[index];
            relist = relist || rows.attribute == names[3];
            if (std::find(names.begin(), names.begin() + 4, rows.attribute) != names.begin() + 4)
            {
                routed = routed && rows.paths.empty() && rows.removedFrom.empty();
                removed.insert(rows.removedFrom.begin(), rows.removedFrom.end());
                continue;
            }
            for (const Served& served : m_served)
            {
                const auto changed = [&](const std::string& prim)
                { return std::find(served.prims.begin(), served.prims.end(), prim) != served.prims.end(); };
                if (std::any_of(rows.paths.begin(), rows.paths.end(), changed) ||
                    std::any_of(rows.removedFrom.begin(), rows.removedFrom.end(), changed))
                {
                    edited.insert(served.product);
                }
            }
        }
    }
    if (relist || m_state->hasPresenceChangeSince(*m_discoveredAt + 1))
    {
        auto listed = listRenderProducts(*m_state, inputOrdinal);
        if (!listed)
        {
            return interfaces::Unexpected(listed.getError());
        }
        routed = routed && listed.getValue() == m_products;
        m_products = std::move(listed.getValue());
    }
    if (routed && edited.empty())
    {
        m_discoveredAt = inputOrdinal;
        return {};
    }
    m_retry = false; // set again by a product that cannot be created yet
    // One read for every product, or, when that read cannot represent them, one per product, which says which product
    // is wrong. A product whose routing attributes cannot be read stays as it is, served or not.
    const auto batch = readRoutingAttributes(*m_state, m_products, inputOrdinal);
    const auto attributesOf = [&](const std::string& product) -> interfaces::Result<RoutingAttributes>
    {
        if (batch)
        {
            return batch.getValue().at(product);
        }
        auto read = readRoutingAttributes(*m_state, { product }, inputOrdinal);
        if (!read)
        {
            return interfaces::Unexpected(read.getError());
        }
        return read.getValue().at(product);
    };
    std::map<std::string, RoutingAttributes> wanted;
    for (const std::string& product : m_products)
    {
        auto read = attributesOf(product);
        if (!read)
        {
            if (m_logged->first(product, "unreadable routing attributes: " + read.getError().message))
            {
                ISAACSIM_LOG_WARNING(g_kLogger, "[{}] sensor {}: its routing attributes cannot be read: {}", m_name,
                                     product, read.getError().message);
            }
            const auto served = std::find_if(
                m_served.begin(), m_served.end(), [&](const Served& sensor) { return sensor.product == product; });
            if (served != m_served.end())
            {
                wanted[product].token = served->token;
            }
            continue;
        }
        if (read.getValue().enabled && read.getValue().host == m_options.host)
        {
            wanted.emplace(product, std::move(read.getValue()));
        }
    }
    // The newest sensors first, so the indices of the ones still to check stay valid.
    for (size_t index = m_served.size(); index-- > 0;)
    {
        const auto found = wanted.find(m_served[index].product);
        if (found == wanted.end() || found->second.token != m_served[index].token ||
            edited.count(m_served[index].product) != 0)
        {
            if (auto destroyed = _removeSensor(index); !destroyed)
            {
                return destroyed;
            }
        }
    }
    // Forget refused products that are no longer wanted as they were tried, and ones whose routing attributes were
    // written since the last discovery, also back to the values they held, so they are tried again.
    for (auto refused = m_refused.begin(); refused != m_refused.end();)
    {
        const auto found = wanted.find(refused->first);
        const bool keep = found != wanted.end() && found->second.token == refused->second &&
                          found->second.writtenAt <= *m_discoveredAt && removed.count(refused->first) == 0;
        refused = keep ? std::next(refused) : m_refused.erase(refused);
    }
    // What was logged about a product that is gone.
    m_logged->keep(m_products);
    for (const auto& [product, attributes] : wanted)
    {
        const bool served = std::any_of(
            m_served.begin(), m_served.end(), [&](const Served& sensor) { return sensor.product == product; });
        // A product whose earlier sensor is not destroyed yet is created once it is.
        const bool destroying =
            std::any_of(m_kept.begin(), m_kept.end(), [&](const Kept& kept) { return kept.product == product; });
        m_retry = m_retry || destroying;
        if (!served && !destroying && m_refused.count(product) == 0)
        {
            if (auto added = _addSensor(product, attributes.token, inputOrdinal); !added)
            {
                return added;
            }
        }
    }
    m_discoveredAt = inputOrdinal;
    return {};
}

/**
 * @brief Create the sensor of a RenderProduct and register its RenderVars, or log why the product is not served.
 *
 * @param[in] product RenderProduct prim path.
 * @param[in] token The product's provider token.
 * @param[in] inputOrdinal Sealed ordinal to read its RenderVars and resume their frame identities at.
 *
 * @return Success, also when the product is not served, or an error if a refused sensor cannot be destroyed or the
 *         product cannot be created for a reason that is not its own.
 */
interfaces::Result<void> SensorParticipant::_addSensor(const std::string& product,
                                                       const std::string& token,
                                                       uint64_t inputOrdinal)
{
    // A refusal is a decision about the product, logged once for each reason: the product waits for a re-arm.
    const auto refuse = [&](const char* reason, const std::string& detail)
    {
        m_refused[product] = token;
        if (m_logged->first(product, reason))
        {
            ISAACSIM_LOG_WARNING(g_kLogger,
                                 "[{}] sensor {} is not served ({}): {}; it is tried again when one of its routing "
                                 "attributes is written or a sensor of this participant is destroyed",
                                 m_name, product, reason, detail);
        }
    };
    // A transient failure is not a decision about the product: it is tried again at the next activation.
    const auto retry = [&](const char* reason, const std::string& detail)
    {
        m_retry = true;
        if (m_logged->first(product, std::string(reason) + ": " + detail))
        {
            ISAACSIM_LOG_WARNING(g_kLogger,
                                 "[{}] sensor {} is not served yet ({}): {}; it is tried again at each activation",
                                 m_name, product, reason, detail);
        }
    };
    // The token selects the provider explicitly: a participant routes no product by schema.
    const auto chosen = m_providers.find(token);
    if (chosen == m_providers.end())
    {
        std::string available;
        for (const auto& [known, provider] : m_providers)
        {
            available += (available.empty() ? "" : ", ") + known;
        }
        refuse(token.empty() ? "missing provider token" : "unknown provider",
               std::string(g_kProviderAttribute) + (token.empty() ? " is not authored" : " names " + token) +
                   "; the providers of this participant are " + available);
        return {};
    }
    const ovx_string_t path{ product.data(), product.size() };
    const ovsensors_sensor_spec_t spec{ path, path, &chosen->second.get()->bundle };
    ovsensors_sensor_t* sensor = nullptr;
    const ovsensors_api_status_t created = ovsensors_create_sensor(m_instance, &spec, &sensor).status;
    switch (policy(Call::eCreateSensor, created))
    {
    case Outcome::eDone:
        break;
    case Outcome::eRefuse:
        refuse("refused by its provider", toString(ovsensors_get_last_error()));
        return {};
    case Outcome::eNeedsReset:
        _needReset(true);
        [[fallthrough]];
    case Outcome::eTransient:
        retry("transient create failure", std::string(statusName(created)) + ": " + toString(ovsensors_get_last_error()));
        return {};
    default:
        return ovsensorsError("create sensor " + product); // a failure of ovsensors or the process, not of the product
    }
    // A sensor whose RenderVars cannot be published is destroyed again.
    const auto discard = [&](const char* reason, const std::string& detail) -> interfaces::Result<void>
    {
        refuse(reason, detail);
        return _destroy(sensor, product);
    };
    const ovsensors_descriptor_t* descriptor = nullptr;
    if (ovsensors_get_descriptor(sensor, &descriptor).status != OVSENSORS_API_SUCCESS)
    {
        return discard(
            "refused by its provider", "ovsensors cannot describe it: " + toString(ovsensors_get_last_error()));
    }
    auto variables = readRenderVars(*m_state, product, inputOrdinal);
    if (!variables)
    {
        return discard("unreadable RenderVars", variables.getError().message);
    }
    // The stage keeps one value per attribute, so two products that publish to one RenderVar would replace each other's
    // frames: each RenderVar takes the output of one product.
    std::set<std::string> selected;
    for (const OutputVariable& variable : variables.getValue())
    {
        const auto owner = std::find_if(m_served.begin(), m_served.end(),
                                        [&](const Served& served) {
                                            return std::find(served.variables.begin(), served.variables.end(),
                                                             variable.path) != served.variables.end();
                                        });
        if (owner != m_served.end() || !selected.insert(variable.path).second)
        {
            return discard(
                "RenderVar taken", "the RenderVar " + variable.path + " is already selected by " +
                                       (owner == m_served.end() ? "this product" : "the product " + owner->product) +
                                       "; a RenderVar publishes the output of one product");
        }
    }
    const size_t key = m_nextKey++;
    if (auto added = m_publisher->addSensor(key, *descriptor, variables.getValue()); !added)
    {
        return discard("unpublishable", added.getError().message);
    }
    // Frame identities continue from an earlier participant or sensor that published the same RenderVars, whose frames
    // become SensorFrameState::eStale.
    if (auto resumed = m_publisher->resume(key, *m_state, inputOrdinal); !resumed)
    {
        // A read of its RenderVars that fails now, such as one another writer overtook, may succeed later.
        m_publisher->removeSensor(key);
        if (auto destroyed = _destroy(sensor, product); !destroyed)
        {
            return destroyed;
        }
        if (++m_resumeFailures[product] > m_options.maxResumeRetries)
        {
            return failure("sensor " + product + ": its RenderVars could not be resumed " +
                           std::to_string(m_resumeFailures[product]) + " times in a row: " + resumed.getError().message);
        }
        retry("resume failed", "its RenderVars cannot be resumed: " + resumed.getError().message);
        return {};
    }
    m_resumeFailures.erase(product);
    m_logged->forget(product);
    Served served;
    served.product = product;
    served.token = token;
    served.sensor = sensor;
    served.descriptor = descriptor;
    served.key = key;
    served.prims.push_back(product);
    for (const OutputVariable& variable : variables.getValue())
    {
        served.variables.push_back(variable.path);
        served.prims.push_back(variable.path);
    }
    for (size_t index = 0; index < descriptor->source_count; ++index)
    {
        served.prims.push_back(toString(descriptor->sources[index]));
    }
    // The attributes of its prims, listed once, whose changes the next discoveries read.
    for (const std::string& prim : served.prims)
    {
        _watch(prim, inputOrdinal);
    }
    m_served.push_back(std::move(served));
    ISAACSIM_LOG_INFO(g_kLogger, "[{}] serves sensor {}", m_name, product);
    return {};
}

/**
 * @brief Watch the configuration names of a served product's prim: as of @p ordinal, or, when another writer changed
 * one of its attributes after it, as the stage holds them now, a superset. A prim that cannot be listed is listed again
 * at the next discovery.
 */
void SensorParticipant::_watch(const std::string& prim, uint64_t ordinal)
{
    auto names = m_state->listAttributes(prim, "", ordinal);
    const auto floor = names ? interfaces::Result<uint64_t>(ordinal) : m_state->getWriteFloor();
    if (!names && floor)
    {
        names = m_state->listAttributes(prim, "", floor.getValue());
    }
    if (!names)
    {
        m_unlisted.insert(prim);
        if (m_logged->first("", "unlisted " + prim))
        {
            ISAACSIM_LOG_WARNING(g_kLogger,
                                 "[{}] the attributes of {} cannot be listed yet, so writes to them are not "
                                 "watched: {}; listed again at the next activation",
                                 m_name, prim, names.getError().message);
        }
        return;
    }
    for (const std::string& name : names.getValue())
    {
        if (isConfiguration(name))
        {
            m_configuration.insert(name);
        }
    }
}

/**
 * @brief Destroy the sensor at @p index and stop publishing its RenderVars, which keep the last frame they hold.
 *
 * @details Every refused product is tried again, since the sensor may have held a RenderVar a refused product selects.
 *
 * @param[in] index Index of the sensor.
 *
 * @return Success, or an error if ovsensors cannot destroy the sensor.
 */
interfaces::Result<void> SensorParticipant::_removeSensor(size_t index)
{
    // Out of the served sensors before its destroy, so a sensor whose destroy fails is only ever kept.
    const Served served = std::move(m_served[index]);
    m_served.erase(m_served.begin() + static_cast<std::ptrdiff_t>(index));
    m_publisher->removeSensor(served.key);
    m_refused.clear();
    m_logged->forget(served.product);
    ISAACSIM_LOG_INFO(g_kLogger, "[{}] no longer serves sensor {}", m_name, served.product);
    return _destroy(served.sensor, served.product);
}

/**
 * @brief Publish the newest frame of each sensor as one unit.
 *
 * @details
 * A sensor that failed invalidates its frames. A sensor with no new frame (a hold) writes nothing.
 *
 * @param[in] results Result set of the step. It must hold exactly one group for each sensor.
 * @param[in] activation Activation of the step.
 * @param[in] mapDeadline The activation's deadline, which the maps of the outputs share with its fetch.
 *
 * @return `true` if the function wrote to the stage, `false` if every sensor held. Returns an error if the result set
 *         does not match the sensors, or a frame cannot be prepared or written.
 */
interfaces::Result<bool> SensorParticipant::_publishAll(const ovsensors_step_result_set_t& results,
                                                        const ovstage::NativeActivation& activation,
                                                        std::chrono::steady_clock::time_point mapDeadline)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.sensors.participant");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "SensorParticipant._publishAll");

    // ovsensors returns group k for sensor k of the step.
    bool matched = results.group_count == m_served.size();
    for (size_t index = 0; matched && index < m_served.size(); ++index)
    {
        matched = results.groups[index].descriptor == m_served[index].descriptor;
    }
    if (!matched)
    {
        return failure("ovsensors returned result groups that do not match the stepped sensors");
    }
    m_publisher->checkpoint(); // a failed activation leaves the publication state as the stage has it
    std::vector<AttributeWrite> writes;
    for (size_t index = 0; index < m_served.size(); ++index)
    {
        Served& served = m_served[index];
        const auto sensor = [&served]() { return "sensor " + served.product + ": "; };
        const ovsensors_sensor_result_t& group = results.groups[index];
        const ovsensors_frame_t* frame = nullptr;
        // A failed sensor is logged once, until it recovers.
        if (group.status != OVSENSORS_API_SUCCESS && !std::exchange(served.failed, true))
        {
            ISAACSIM_LOG_WARNING(
                g_kLogger, "[{}] {}{}; publishing it as invalid", m_name, sensor(), toString(group.error_message));
        }
        else if (group.status == OVSENSORS_API_SUCCESS)
        {
            served.failed = false;
            if (group.frame_count == 0)
            {
                // A hold: no sample is due at this step. A stale frame (SensorFrameState::eStale) is invalidated.
                if (auto done = m_publisher->hold(served.key, writes); !done)
                {
                    m_publisher->rollback();
                    return prefixed(sensor(), done.getError());
                }
                continue;
            }
            // The world state keeps only the latest value, so publish only the newest frame. ovsensors sorts the frames
            // of a group by their (end, start) times, so the last one has the latest capture end time.
            frame = &group.frames[group.frame_count - 1];
        }
        std::vector<std::string> unreadable;
        bool resetRequired = false;
        std::vector<KeptMapping> kept;
        auto done =
            m_publisher->prepare(served.key, frame, m_instance, writes, mapDeadline, &unreadable, &resetRequired, &kept);
        // The first failed unmap counts, as a release's and a destroy's do.
        for (const auto& [map, status] : kept)
        {
            m_kept.emplace_back().map = map;
            if (auto counted = _cleanupFailed(m_kept.back().failures, status, "unmap an output"); !counted && done)
            {
                done = interfaces::Unexpected(counted.getError());
            }
        }
        if (!done)
        {
            m_publisher->rollback();
            return prefixed(sensor(), done.getError());
        }
        // A map answered RESET_REQUIRED: rejoin the providers at the next activation's start, as after a failed step.
        if (resetRequired)
        {
            _needReset(true);
        }
        // An output without data this frame invalidates only its RenderVars, and never fails the activation: a
        // renderer can list an output it has nothing for, such as a deferred lidar between scans, or none for a
        // RenderVar it does not produce. A sensor logs each distinct reason once.
        std::string reasons;
        for (const std::string& reason : unreadable)
        {
            reasons += m_logged->first(served.product, reason) ? (reasons.empty() ? "" : "; ") + reason : "";
        }
        if (!reasons.empty())
        {
            ISAACSIM_LOG_WARNING(
                g_kLogger, "[{}] {}publishing invalid frames for outputs without data: {}", m_name, sensor(), reasons);
        }
    }
    if (writes.empty())
    {
        return false;
    }
    const auto write = [&]()
    {
        ISAACSIM_PROFILE_REGION(
            s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "SensorParticipant._publishAll.write");
        return writeMergedAttributes(*m_state, writes, activation.outputOrdinal, m_options.maxMergedRowBytes);
    };
    if (auto written = write(); !written)
    {
        m_publisher->rollback();
        return interfaces::Unexpected(written.getError());
    }
    return true;
}

/**
 * @brief Release the ovsensors objects and the providers in the reverse order of their creation.
 *
 * @details The function can be called again after it fails.
 *
 * @return Success, or an error if a step or a reset of the providers is still running, a pending reset fails with a
 *         status that leaves it pending, or ovsensors cannot destroy an object.
 */
interfaces::Result<void> SensorParticipant::_cleanup()
{
    // Sensors can be destroyed only once no step refers to them; give stragglers the close wait to finish.
    const auto wait = static_cast<ovsensors_timeout_ns_t>(m_options.closeWait.count());
    if (auto advanced = _advance(wait); !advanced)
    {
        return advanced;
    }
    if (!m_operations.empty() || !m_kept.empty())
    {
        return failure(std::to_string(m_operations.size()) + " steps and " + std::to_string(m_kept.size()) +
                       " output mappings or sensors are not released yet; retry close");
    }
    if (m_phase == Phase::eResetPending)
    {
        // Sensors cannot be destroyed while a reset is pending, and ovsensors finishes it only for the same time.
        // Success, or a terminal failure, ends it; teardown stays available after a failed reset.
        const ovsensors_api_status_t reset = ovsensors_reset(m_instance, m_resetTime, wait).status;
        const Outcome outcome = policy(Call::eReset, reset);
        if (outcome == Outcome::eWait || outcome == Outcome::eFatal)
        {
            return ovsensorsError(std::string("finish the pending reset of the providers (") + statusName(reset) +
                                  "); retry close");
        }
        if (outcome == Outcome::eNeedsReset)
        {
            ISAACSIM_LOG_WARNING(g_kLogger, "[{}] a pending reset failed while closing: {}", m_name,
                                 toString(ovsensors_get_last_error()));
        }
    }
    m_phase = Phase::eReady;
    m_resetAlone = false;
    m_carried = {};
    m_stepTime.reset();
    m_failedSteps = 0;
    m_stepFailureReported = false;
    m_waitingSince.reset();
    m_refused.clear();
    m_products.clear();
    m_configuration = { "usd-schemas" };
    m_unlisted.clear();
    m_discoveredAt.reset();
    m_retry = false;
    m_resets.clear();
    m_resumeFailures.clear();
    while (!m_served.empty())
    {
        const Served served = std::move(m_served.back());
        m_served.pop_back();
        if (auto destroyed = _destroy(served.sensor, served.product); !destroyed)
        {
            return destroyed;
        }
    }
    if (!m_kept.empty())
    {
        return failure(std::to_string(m_kept.size()) + " sensors are not destroyed yet; retry close");
    }
    if (m_instance)
    {
        // Destroying the instance also detaches it from the stage. A provider's failed cleanup leaves it
        // destroy-retry-only: a retry of close destroys it again.
        if (const auto status = ovsensors_destroy_instance(m_instance).status;
            policy(Call::eDestroyInstance, status) != Outcome::eDone)
        {
            m_instanceFailed = policy(Call::eDestroyInstance, status) == Outcome::eFatal;
            return ovsensorsError(std::string("destroy instance (") + statusName(status) + ")" +
                                  (m_instanceFailed ? "" : "; retry close"));
        }
        m_instance = nullptr;
    }
    destroyLastFirst(m_providers);
    m_stage = nullptr;
    m_stageId = -1;
    m_state.reset();
    return {};
}

} // namespace participant
} // namespace sensors
} // namespace isaacsim
