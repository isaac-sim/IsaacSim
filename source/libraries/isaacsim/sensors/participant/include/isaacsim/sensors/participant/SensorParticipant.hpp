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

/**
 * @file
 * @brief Native simulation participant that runs sensors of any kind through one ovsensors instance.
 */

#pragma once

#include <isaacsim/common/interfaces/Cadence.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/sensors/interfaces/SensorProvider.hpp>
#include <isaacsim/sensors/participant/Export.h>
#include <isaacsim/usd/ovstage/MergedWrites.hpp>
#include <ovsensors/ovsensors.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{
class WorldState;
} // namespace ovstage
} // namespace usd

namespace sensors
{
namespace participant
{

class LogOnce;
class SensorOutputPublisher;

/**
 * @brief Limits of a SensorParticipant, how it batches its writes, and the host it serves.
 *
 * @details The isaacsim.sensors.participant guide's failures page describes what each limit does.
 */
struct SensorParticipantOptions
{
    /**
     * @brief Time limit of an activation, from its start, for its reset, step, fetch and maps; a step that misses it is
     * dropped, and its sensors publish invalid frames.
     *
     * No value for the smaller of 10 s and three quarters of the host's activation timeout, or 10 s when the host gives
     * none.
     * initializeNative() refuses a value that is not below the host's activation timeout.
     */
    std::optional<common::interfaces::Duration> deadline{};

    /**
     * @brief Time limit of an activation that steps a sensor for the first time, from its start, which also covers the
     * creation of sensors in that activation.
     *
     * No value for three quarters of the host's activation timeout, or #deadline when that is longer or the host
     * gives none (a joined process). initializeNative() refuses a value that is not below the host's activation
     * timeout.
     */
    std::optional<common::interfaces::Duration> firstStepDeadline{};

    /**
     * @brief Longest wait for a timed-out step, or a reset of the providers, to finish; a longer wait fails the
     * activation. Activations that wait publish invalid frames and are not counted as failed steps.
     */
    common::interfaces::Duration waitLimit = std::chrono::seconds(30);

    /** @brief Number of consecutive failed steps that the participant accepts; one more fails the activation. */
    uint32_t maxFailedSteps = 10;

    /**
     * @brief Number of times in a row that a provider's cleanup may fail a release, an unmap or a destroy of one
     * handle, which is then repeated; one more fails the activation, or close().
     */
    uint32_t maxCleanupRetries = 10;

    /**
     * @brief Number of the last #resetWindow activations that may need a reset of the providers other than a clock
     * alignment (after a resume, at a time-zero activation, or with no sensor); one more fails the activation.
     */
    uint32_t maxResets = 10;

    /** @brief Number of activations, with elapsed time, over which #maxResets counts resets. */
    uint32_t resetWindow = 100;

    /** @brief Number of times in a row that a product's RenderVars may fail to be resumed; one more fails the run. */
    uint32_t maxResumeRetries = 10;

    /** @brief Longest wait of close() for a step, or a reset, still running before it asks to be called again. */
    common::interfaces::Duration closeWait = std::chrono::seconds(1);

    /** @brief How long the destructor retries close() before it leaks what it could not release. */
    common::interfaces::Duration destructorWindow = std::chrono::seconds(30);

    /**
     * @brief Largest row, in bytes, that an activation merges with the rows of other RenderVars into one write.
     *
     * Rows of one attribute that share a layout are copied into one buffer and stored by one write; a larger row keeps
     * its own write in the same batch. 0 merges nothing, not even empty rows. The participant reads it once, when it
     * is constructed.
     */
    size_t maxMergedRowBytes = isaacsim::usd::ovstage::g_kDefaultMaxMergedRowBytes;

    /**
     * @brief The host whose sensors the participant serves: the RenderProducts whose `isaac:sensor:host`
     * (IsaacSensorPublicationAPI, default 0) equals it.
     */
    uint32_t host = 0;
};

/**
 * @brief Participant that runs sensors of any kind through one ovsensors instance.
 *
 * @details
 * The participant takes the providers to run, each under a token, and serves each RenderProduct of the stage that is
 * enabled, names Options::host, and whose `isaac:sensor:provider` token names one of its providers
 * (IsaacSensorPublicationAPI). It follows the products as they appear, change and disappear, logs why it does not serve
 * one of its host, and publishes the newest frame of each served product to the RenderVars that the product's
 * `orderedVars` selects, through its own world state, at the activation's output ordinal. It activates at the rate of
 * its Cadence, or, attached reactively, when its trigger producers publish. The isaacsim.sensors.participant guide
 * describes routing, timing and failures.
 */
class ISAACSIM_SENSORS_PARTICIPANT_API SensorParticipant final : public common::interfaces::IParticipant,
                                                                 public common::ovstage::IOrdinalParticipant
{
public:
    /** @brief A provider that the participant runs: an ovsensors provider and the function that destroys it. */
    using Provider = isaacsim::sensors::interfaces::SensorProvider;
    /** @brief Owner of one Provider, which destroys it unless it is released. */
    using ProviderHandle = isaacsim::sensors::interfaces::SensorProviderHandle;

    /**
     * @brief Providers keyed by token, each owned by its handle.
     *
     * @details
     * A token is what the `isaac:sensor:provider` attribute of a RenderProduct names to route its sensor to that
     * provider. ovsensors receives the bundles in token order, and the participant destroys them in the reverse order,
     * after its ovsensors instance.
     */
    using Providers = std::map<std::string, ProviderHandle>;

    /** @brief The participant's limits, write batching and host (SensorParticipantOptions). */
    using Options = SensorParticipantOptions;

    /**
     * @brief Create a participant that runs ready providers, keyed by token, for the RenderProducts of a host.
     *
     * @details
     * The participant serves the RenderProducts of Options::host (see the class description), and publishes the
     * outputs of each sensor to the RenderVars that the product's `orderedVars` select, which it reads from the stage
     * at the input ordinal of the activation that creates the sensor.
     *
     * The participant owns @p providers from this call on, also when the call fails: it then destroys them in the
     * reverse order of their tokens. A created participant hands them to ovsensors at its first initializeNative() and
     * destroys them when it closes, when that initialization fails, or in its destructor if it is never initialized.
     * They serve one initialization: a later initializeNative() fails with StatusCode::ePreconditionFailed, so create
     * a new participant, with new providers, to run again.
     *
     * @param[in] context Simulation data context of the stage, which a provider made without one reads through
     * (Provider::bind). Must not be null.
     * @param[in] rate Activation rate of a fixed-rate attachment, or nullopt for a participant that is only attached
     * reactively, which ignores the rate. Attached at a fixed rate without a rate, getNextActivationTime() fails with
     * StatusCode::ePreconditionFailed, which fails the run.
     * @param[in] name Name that the participant adds to its messages. Must not be empty.
     * @param[in] providers The providers to run, keyed by token. A provider under more than one token is refused, and
     * destroyed once, by the first destroy function in token order.
     * @param[in] options Limits for failed steps, how writes are batched, and the host to serve.
     * @return The participant, or StatusCode::eInvalidArgument for a null context, an empty name, a given rate the
     * cadence cannot represent, one provider under more than one token, no providers, an empty token, an empty handle,
     * a provider with no dispatch table, a deadline that is not positive, or another time limit that is negative; or
     * the error of a provider's Provider::bind.
     */
    static common::interfaces::Result<std::shared_ptr<SensorParticipant>> create(
        std::shared_ptr<common::interfaces::IContext> context,
        std::optional<common::interfaces::RationalRate> rate,
        std::string name,
        Providers providers,
        Options options = {});

    SensorParticipant(const SensorParticipant&) = delete;
    SensorParticipant& operator=(const SensorParticipant&) = delete;
    /**
     * @brief Release the sensors, the ovsensors instance and the providers.
     *
     * @details
     * If something is still outstanding, such as a running step or a sensor whose destroy failed, the destructor
     * retries for at most Options::destructorWindow. If it cannot release the objects, it logs an error and leaks them,
     * the providers and the world state that holds the stage open included.
     */
    ~SensorParticipant() override;

    /**
     * @brief Get the time of the next activation.
     *
     * @return Next activation time in nanoseconds, from the Cadence of the participant, or
     * StatusCode::ePreconditionFailed for a participant created without a rate, which only a reactive attachment
     * runs.
     */
    common::interfaces::Result<common::interfaces::Timestamp> getNextActivationTime() const override;

    /**
     * @brief Create the ovsensors instance, attach it to the stage and create a sensor for each RenderProduct it
     * serves.
     *
     * @details
     * The participant discovers the RenderProducts at the sealed initialization input ordinal (see the class
     * description). A stage with no product to serve is valid: the participant serves products as they appear.
     *
     * @param[in] initialization Stage and world information from the runtime.
     *
     * @return Success, or an error if the participant is already initialized (`StatusCode::ePreconditionFailed`), if
     *         a deadline is not below the host's activation timeout (`StatusCode::eInvalidArgument`), if the providers
     *         were used by an earlier initialization (`StatusCode::ePreconditionFailed`), if the products or their
     *         routing attributes cannot be read, or if a provider or the instance cannot be created. After an error,
     *         the participant has released everything that it created.
     */
    common::interfaces::Result<void> initializeNative(const common::ovstage::NativeInitialization& initialization) override;

    /**
     * @brief Report the attributes that the sensors read from other participants: where the physics bodies are, when a
     * provider's sensors observe them (Provider::observesPhysicsBodies).
     *
     * @details A host in another process brings them into its copy of the stage before each activation, so a camera
     * renders the bodies where the host's physics put them. Initialization lists the enabled physics bodies of the
     * stage (usd::ovstage::readEnabledPhysicsBodyPaths()), as the renderer participant does; a participant whose
     * providers observe no bodies reads nothing from others.
     *
     * @return One input for each transform attribute of the bodies (`omni:xform`, `omni:resetXformStack`), or none.
     */
    std::vector<common::ovstage::NativeInput> getNativeInputs() const override;

    /**
     * @brief Report what the latest output wrote to the stage: only through the participant's WorldState when every
     * provider leaves the stage to it (Provider::writesStage false), else anything, as structure.
     *
     * @details The participant publishes frames through its WorldState, and its providers decide whether anything else
     * writes the stage. A provider that writes the stage says nothing about what it writes, so it counts as changing
     * structure. Initialization resolves the report; before it, every provider counts as writing the stage, so the
     * report is structure.
     *
     * @return common::ovstage::NativeOutputWrites::eWorldStateOnly when no provider writes the stage, else
     *         common::ovstage::NativeOutputWrites::eStructure.
     */
    common::ovstage::NativeOutputWrites lastOutputWrites() const noexcept override;

    /**
     * @brief Report that the participant can be activated by its trigger producers.
     *
     * @return `true`. When attached reactively, the host does not query getNextActivationTime().
     */
    bool supportsReactiveActivation() const noexcept override
    {
        return true;
    }

    /**
     * @brief Discover the RenderProducts to serve, then step all sensors and publish their newest frames.
     *
     * @details
     * The participant discovers the products first, unless a step or a reset of the providers is still pending, which
     * keeps the sensors as they are until it finishes. An activation with no elapsed time steps no sensor. It resets
     * the sensors to the activation time when that time is not zero. After an epoch change, the participant resets the
     * sensors so that they do not differentiate over the time gap. The participant guide describes how failed steps
     * are handled.
     *
     * @param[in] activation Timing and ordinals of the activation.
     *
     * @return `true` if the participant wrote to the stage, `false` if it wrote nothing, such as at an activation with
     *         no elapsed time or no sensor, one that does not publish its output, or one at which every sensor holds.
     *         Returns an error if the activation fails: a limit is exceeded, the participant's Cadence refuses the
     *         activation's time, a frame cannot be prepared, or the stage write fails.
     */
    common::interfaces::Result<bool> executeNative(const common::ovstage::NativeActivation& activation) override;

    /**
     * @brief Release the sensors, the ovsensors instance and the providers.
     *
     * @details
     * The function waits at most Options::closeWait for steps that are still running, and as long for a pending reset
     * of the providers to finish. If it fails, the caller can call it again.
     *
     * @return Success, or an error if a step or a reset of the providers is still running, a pending reset fails with
     *         a status that leaves it pending, or ovsensors cannot release an object.
     */
    common::interfaces::Result<void> close() override;

private:
    /**
     * @brief Construct a participant that owns ready providers. create() calls it.
     *
     * @details
     * The constructor takes @p providers from the caller only after everything that can throw has run, so a
     * constructor that throws leaves them with the caller.
     *
     * @param[in] name Name that the participant adds to its error messages and log messages.
     * @param[in] cadence Activation schedule of the participant, or nullopt for one that is only attached reactively.
     * @param[in,out] providers The providers to run, keyed by token. Empty afterwards.
     * @param[in] options Limits for failed steps, how writes are batched, and the host to serve.
     */
    SensorParticipant(std::string name,
                      std::optional<common::interfaces::Cadence> cadence,
                      Providers&& providers,
                      Options options);

    /** A RenderProduct that the participant serves, and its sensor. */
    struct Served
    {
        std::string product;
        std::string token; ///< Its `isaac:sensor:provider` token.
        ovsensors_sensor_t* sensor = nullptr;
        const ovsensors_descriptor_t* descriptor = nullptr; ///< What its result group carries.
        size_t key = 0; ///< Its key in the publisher.
        std::vector<std::string> variables; ///< The RenderVars it publishes to.
        std::vector<std::string> prims; ///< The prims of its configuration: the product, its RenderVars and members.
        bool failed = false; ///< Whether its current failure was logged.
        bool stepped = false; ///< Whether a step was accepted for it: its first step has Options::firstStepDeadline.
    };

    common::interfaces::Result<void> _setUp(uint64_t inputOrdinal);
    common::interfaces::Result<void> _discover(uint64_t inputOrdinal);
    common::interfaces::Result<void> _addSensor(const std::string& product,
                                                const std::string& token,
                                                uint64_t inputOrdinal);
    common::interfaces::Result<void> _removeSensor(size_t index);
    void _watch(const std::string& prim, uint64_t ordinal);
    common::interfaces::Result<bool> _step(const common::ovstage::NativeActivation& activation);
    common::interfaces::Result<bool> _publishAll(const ovsensors_step_result_set_t& results,
                                                 const common::ovstage::NativeActivation& activation,
                                                 std::chrono::steady_clock::time_point mapDeadline);
    common::interfaces::Result<bool> _stepFailed(const common::ovstage::NativeActivation& activation,
                                                 const std::string& message,
                                                 bool counted = true);
    common::interfaces::Result<bool> _reset(const common::ovstage::NativeActivation& activation,
                                            std::chrono::steady_clock::time_point deadline,
                                            bool toEnd);
    common::interfaces::Result<void> _advance(ovsensors_timeout_ns_t timeout);
    void _needReset(bool counted = false);
    common::interfaces::Result<void> _retryKept();
    common::interfaces::Result<void> _destroy(ovsensors_sensor_t* sensor, const std::string& product);
    common::interfaces::Result<void> _cleanupFailed(uint32_t& failures, ovsensors_api_status_t status, const char* call);
    common::interfaces::Result<void> _cleanup();

    std::string m_name;
    // The fixed-rate schedule; none for a participant that is only attached reactively.
    std::optional<common::interfaces::Cadence> m_cadence;
    bool m_reactive = false; // whether the host attached it reactively, so it ignores the cadence
    std::unique_ptr<SensorOutputPublisher> m_publisher;
    Options m_options;
    common::interfaces::Duration m_deadline{}; // as resolved at initialization
    common::interfaces::Duration m_firstStepDeadline{}; // as resolved at initialization
    std::vector<common::ovstage::NativeInput> m_inputs; // what getNativeInputs() reports, resolved at initialization
    bool m_providersWriteStage = true; // whether a provider may write the stage natively, resolved at initialization
    ovstage_instance_t* m_stage = nullptr;
    int64_t m_stageId = -1;
    std::unique_ptr<usd::ovstage::WorldState> m_state; // this participant's writer over the stage, for its outputs
    Providers m_providers; // until the first initialization ends, and then until they are destroyed
    ovsensors_instance_t* m_instance = nullptr;
    bool m_instanceFailed = false; // its destroy failed for good, so the destructor stops retrying
    std::vector<Served> m_served; // in step order
    std::map<std::string, std::string> m_refused; // product -> the token it was refused with, until it is re-armed
    std::unique_ptr<LogOnce> m_logged; // the reasons logged for each product
    size_t m_nextKey = 0;
    std::vector<std::string> m_products; // the RenderProducts of the stage, as last listed
    std::set<std::string> m_configuration{ "usd-schemas" }; // the attributes of the served products' prims
    std::set<std::string> m_unlisted; // served products' prims whose attributes could not be listed yet
    std::optional<uint64_t> m_discoveredAt; // the input ordinal of the last discovery
    bool m_retry = false; // a product could not be created yet: the next discovery reads every product
    /** A step not released yet. */
    struct Operation
    {
        ovsensors_op_id_t id;
        bool stale = false; ///< Its fetch timed out, so it resolves against newer stage data.
        bool resolved = false; ///< Its fetch finished: only its release is left.
        uint32_t failures = 0; ///< Releases in a row that a provider's cleanup failed.
    };
    std::deque<Operation> m_operations; // oldest first
    /** An output mapping, or a sensor, whose unmap or destroy a provider's cleanup failed, repeated until it succeeds.
     */
    struct Kept
    {
        ovsensors_map_handle_t map = 0;
        ovsensors_sensor_t* sensor = nullptr; ///< Of a sensor, which holds its product's claim until destroyed.
        std::string product; ///< Of a sensor.
        uint32_t failures = 0; ///< Failures in a row, the first included.
    };
    std::vector<Kept> m_kept;
    /** Whether the providers can step, need a reset first, or wait for ovsensors to finish one. */
    enum class Phase
    {
        eReady,
        eNeedsReset,
        eResetPending, ///< At m_resetTime, which a retry must keep.
    };
    Phase m_phase = Phase::eReady;
    double m_resetTime = 0.0;
    bool m_resetAlone = false; // a step timed out after a reset in its activation: reset in an activation of its own
    common::interfaces::Duration m_carried{}; // elapsed time of activations that skipped their step, for the next one
    std::optional<common::interfaces::Duration> m_stepTime; // the last published step's fetch and maps, after its step
    std::deque<bool> m_resets; // whether each of the last activations needed a counted reset, oldest first
    bool m_resetCounted = false; // whether the current activation needed one
    std::map<std::string, uint32_t> m_resumeFailures; // product -> times in a row its RenderVars could not be resumed
    std::optional<uint64_t> m_epoch; // the last activation's, to notice a resume
    uint32_t m_failedSteps = 0; // consecutive
    bool m_stepFailureReported = false;
    std::optional<std::chrono::steady_clock::time_point> m_waitingSince; // of the current wait: a step or a reset
};

} // namespace participant
} // namespace sensors
} // namespace isaacsim
