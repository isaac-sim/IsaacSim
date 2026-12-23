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
 * @brief Python bindings of the sensor participant, which runs ready providers keyed by token.
 */

#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/nanobind/Checked.hpp>
#include <isaacsim/sensors/interfaces/SensorProvider.hpp>
#include <isaacsim/sensors/participant/SensorParticipant.hpp>
#include <isaacsim/usd/ovstage/MergedWrites.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/map.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>

namespace nb = nanobind;

NB_MODULE(_bindings, module)
{
    namespace interfaces = isaacsim::common::interfaces;
    namespace participant = isaacsim::sensors::participant;
    using isaacsim::common::interfaces::bindings::checked;
    using isaacsim::sensors::interfaces::SensorProviderHandle;
    using Providers = participant::SensorParticipant::Providers;
    // Register IParticipant, the type the factory returns, and StatusError, which a raised failure carries, and
    // SensorProvider, the type of the providers it takes.
    nb::module_::import_("isaacsim.common.interfaces");
    nb::module_::import_("isaacsim.sensors.interfaces");
    module.doc() = R"doc(Run sensors of any sensor library with ovsensors as a native simulation participant.)doc";
    const participant::SensorParticipant::Options defaults;
    const auto seconds = [](interfaces::Duration limit) { return std::chrono::duration<double>(limit).count(); };
    module.def(
        "make_participant",
        [](std::shared_ptr<interfaces::IContext> context, std::optional<interfaces::RationalRate> rate, std::string name,
           const std::map<std::string, std::shared_ptr<SensorProviderHandle>>& providers, uint32_t host,
           size_t maxMergedRowBytes, std::optional<double> deadline, std::optional<double> firstStepDeadline,
           double waitLimit, uint32_t maxFailedSteps, uint32_t maxResets, uint32_t resetWindow,
           uint32_t maxCleanupRetries, uint32_t maxResumeRetries, double closeWait, double destructorWindow)
        {
            // A Mapping can create its values on lookup. Keep the Python handles alive through validation and transfer.
            const std::string prefix = (name.empty() ? std::string("sensor participant") : name) + ": ";
            // Limits are refused before any provider is taken.
            const auto duration = [&](const char* keyword, double seconds, bool positive)
            {
                // Below 2^63 ns, about 292 years; a deadline must be at least one nanosecond.
                const auto limit =
                    !(seconds >= 0.0 && seconds < 9.2e9) ?
                        interfaces::Duration(-1) :
                        std::chrono::duration_cast<interfaces::Duration>(std::chrono::duration<double>(seconds));
                if (limit.count() < (positive ? 1 : 0))
                {
                    throw interfaces::StatusError(interfaces::Status{
                        interfaces::StatusCode::eInvalidArgument,
                        prefix + keyword + (positive ? " must be positive" : " must not be negative") + " seconds" });
                }
                return limit;
            };
            participant::SensorParticipant::Options options;
            options.maxMergedRowBytes = maxMergedRowBytes;
            options.host = host;
            if (deadline)
            {
                options.deadline = duration("deadline", *deadline, true);
            }
            if (firstStepDeadline)
            {
                options.firstStepDeadline = duration("first_step_deadline", *firstStepDeadline, true);
            }
            options.waitLimit = duration("wait_limit", waitLimit, false);
            options.maxFailedSteps = maxFailedSteps;
            options.maxResets = maxResets;
            options.resetWindow = resetWindow;
            options.maxCleanupRetries = maxCleanupRetries;
            options.maxResumeRetries = maxResumeRetries;
            options.closeWait = duration("close_wait", closeWait, false);
            options.destructorWindow = duration("destructor_window", destructorWindow, false);
            auto taken = [&]() -> interfaces::Result<Providers>
            {
                std::set<const SensorProviderHandle*> seen;
                Providers taken;
                for (const auto& [token, handle] : providers)
                {
                    if (!handle)
                    {
                        return interfaces::Unexpected(interfaces::Status{
                            interfaces::StatusCode::eInvalidArgument, prefix + "the provider " + token + " is None" });
                    }
                    if (!handle->holds())
                    {
                        return interfaces::Unexpected(interfaces::Status{
                            interfaces::StatusCode::eInvalidArgument,
                            prefix + "the provider " + token + " is not available; a provider serves one participant" });
                    }
                    if (!seen.insert(handle.get()).second)
                    {
                        return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                                                          prefix + "the provider " + token +
                                                                              " is passed under another token too" });
                    }
                    taken.try_emplace(token);
                }
                // With all destination slots allocated, transferring the handles cannot fail partway.
                for (const auto& [token, handle] : providers)
                {
                    taken.at(token) = std::move(*handle);
                }
                return taken;
            }();
            // The participant is bound as the IParticipant that the simulation attaches. It owns the providers from
            // here, also when create() refuses.
            return std::shared_ptr<interfaces::IParticipant>(checked(participant::SensorParticipant::create(
                std::move(context), rate, std::move(name), checked(std::move(taken)), options)));
        },
        nb::arg("context").none(), nb::arg("rate").none(), nb::arg("name"), nb::arg("providers"), nb::kw_only(),
        nb::arg("host") = 0, nb::arg("max_merged_row_bytes") = isaacsim::usd::ovstage::g_kDefaultMaxMergedRowBytes,
        nb::arg("deadline").none() = nb::none(), nb::arg("first_step_deadline").none() = nb::none(),
        nb::arg("wait_limit") = seconds(defaults.waitLimit), nb::arg("max_failed_steps") = defaults.maxFailedSteps,
        nb::arg("max_resets") = defaults.maxResets, nb::arg("reset_window") = defaults.resetWindow,
        nb::arg("max_cleanup_retries") = defaults.maxCleanupRetries,
        nb::arg("max_resume_retries") = defaults.maxResumeRetries, nb::arg("close_wait") = seconds(defaults.closeWait),
        nb::arg("destructor_window") = seconds(defaults.destructorWindow),
        R"doc(Create a participant that runs ready providers, keyed by token, with ovsensors.

The participant serves each RenderProduct of the stage whose ``isaac:sensor:enabled`` is true, whose
``isaac:sensor:host`` equals ``host``, and whose ``isaac:sensor:provider`` token is a key of ``providers``, following
the products as they appear, change and disappear. It logs why it does not serve a product of its host. Each activation
publishes the newest frame of each sensor to the RenderVars that its product selects, as the output attributes of
``isaacsim.sensors.outputs``; read them with ``read_output_frames``. See the participant guide for routing, timing and
failures.

The call takes every provider in ``providers``, also when it then raises because the configuration is refused, and the
participant destroys them when it closes. A provider serves one initialization of one participant: to run again,
create a new participant with new providers. If a provider is not available, the call raises and takes none.

Args:
    context: Simulation data context that holds the products, for example a local context.
    rate: Activation rate of a fixed-rate attachment, or None for a participant that is only attached reactively,
        which ignores the rate. Attached at a fixed rate without a rate, the participant fails the run.
    name: Name that the participant adds to its messages. It must not be empty.
    providers: The providers to run, keyed by the token that a RenderProduct's ``isaac:sensor:provider`` names, for
        example ``{PROVIDER_TOKEN: make_physics_provider()}`` with the ``PROVIDER_TOKEN`` of
        ``isaacsim.sensors.physics.sensor``, or a renderer's ``RENDERER_ID`` for its render provider. It must not be
        empty, and no token may be empty.
    host: The host whose RenderProducts the participant serves: those whose ``isaac:sensor:host`` equals it.
    max_merged_row_bytes: Largest row, in bytes, that an activation merges with the rows of other RenderVars into one
        write; larger rows keep their own write. 0 merges nothing. Set once here; it does not change afterwards.
    deadline: Seconds from the start of an activation for its reset, step, fetch and maps; a later step is dropped and
        its sensors publish invalid frames. ``None`` is the smaller of 10 s and three quarters of the simulation's
        activation timeout.
    first_step_deadline: The deadline, in seconds, of an activation that steps a sensor for the first time, which also
        covers creating sensors in it. ``None`` is three quarters of the simulation's activation timeout, or
        ``deadline`` when that is longer or in a joined process. Both deadlines must be below the activation timeout.
    wait_limit: Longest wait, in seconds, for a timed-out step or a reset to finish before the run fails.
    max_failed_steps: Number of consecutive failed steps accepted; one more fails the run.
    max_resets: Number of the last ``reset_window`` activations that may need a reset of the providers other than a
        clock alignment; one more fails the run.
    reset_window: Number of activations over which ``max_resets`` counts.
    max_cleanup_retries: Number of times in a row a provider's cleanup may fail to release, unmap or destroy one
        handle, which is then tried again; one more fails the run.
    max_resume_retries: Number of times in a row a product's RenderVars may fail to be resumed; one more fails the run.
    close_wait: Longest wait, in seconds, of ``close()`` for a running step or reset before it must be called again.
    destructor_window: Seconds that the participant's destructor retries ``close()`` before it leaks what is left.

Returns:
    Participant to attach to the simulation as an engine participant.

Raises:
    StatusError: If a provider is not available or is passed under two tokens, or a time limit is negative, not finite
        or too large, or a deadline is zero, in which case no provider is taken; or if ``context`` is None, ``name`` or
        ``providers`` is empty, a given ``rate`` is not valid, a token is empty, or a provider cannot bind to
        ``context``, which raises that provider's error.

Example:

.. code-block:: python

    >>> from isaacsim.sensors.participant import make_participant
    >>> from isaacsim.sensors.physics.sensor import PROVIDER_TOKEN, make_physics_provider

    >>> imus = make_participant(
    ...     context=context,
    ...     rate=None,  # attached reactively
    ...     name="imu",
    ...     providers={PROVIDER_TOKEN: make_physics_provider()},
    ... )
    >>> simulation.attach_participant("physics", physics, position=1)
    >>> simulation.attach_participant("imu", imus, position=2, reactive=True, trigger_producers=["physics"])
)doc");
}
