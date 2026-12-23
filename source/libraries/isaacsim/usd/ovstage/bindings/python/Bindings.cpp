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

#include "isaacsim/usd/ovstage/RunAccess.hpp"
#include "isaacsim/usd/ovstage/Usd.hpp"
#include "isaacsim/usd/ovstage/UsdAnimation.hpp"
#include "isaacsim/usd/ovstage/nanobind/BlockingWaitHook.hpp"

#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/nanobind/Checked.hpp>
#include <isaacsim/common/interfaces/nanobind/ValuesConversion.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace nb = nanobind;
using namespace nb::literals;

namespace
{

/** @brief Python object that the registry may release on any thread, including after interpreter shutdown. */
// physics/registration has an equivalent holder for callables in its own bindings, which this library cannot depend on.
struct GilSafeObject
{
    nb::object object;

    GilSafeObject() = default;
    GilSafeObject(const GilSafeObject&) = delete;
    GilSafeObject& operator=(const GilSafeObject&) = delete;

    ~GilSafeObject()
    {
        if (!Py_IsInitialized())
        {
            // A registration outliving the interpreter, as one still registered at exit does, is leaked deliberately:
            // the GIL of a finalized interpreter cannot be taken. The registry releases owners only on the thread that
            // unregisters or replaces them, so none is released here while the interpreter is finalizing.
            static_cast<void>(object.release());
            return;
        }
        nb::gil_scoped_acquire globalInterpreterLockAcquire;
        object.reset();
    }
};

} // namespace

NB_MODULE(_bindings, module)
{
    // A thread may wait for a simulation over a stage of this library.
    isaacsim::usd::ovstage::bindings::installBlockingWaitHook();
    namespace ovstage = isaacsim::usd::ovstage;

    module.doc() =
        "Register OVStage population descriptions, apply them to stages populated from USD, and play their "
        "USD animation.";

    module.def(
        "_register_population",
        [](const std::string& name, uintptr_t descriptions, size_t count, nb::object owner)
        {
            auto held = std::make_shared<GilSafeObject>();
            held->object = std::move(owner);
            // Validation populates a scratch stage, and a replaced owner waits for its leases; neither needs the GIL.
            nb::gil_scoped_release release;
            ovstage::registerPopulation(
                name, reinterpret_cast<const ovstage_population_desc_t*>(descriptions), count, std::move(held));
        },
        "name"_a, "descriptions"_a, "count"_a, "owner"_a,
        R"doc(Register a native array of population descriptions; use ``register_population`` instead.

Args:
    name: Registration name, matched case-insensitively.
    descriptions: Address of an array of ``ovstage_population_desc_t``.
    count: Number of descriptions in the array.
    owner: Object that keeps the array and everything it points at alive while the registration lasts.

Raises:
    ValueError: If the name is empty, the address is zero, the count is zero, or OVStage rejects the descriptions.
)doc");
    module.def("register_bundled_schemas", &ovstage::registerBundledSchemas, nb::call_guard<nb::gil_scoped_release>(),
               R"doc(Register the USD schemas that isaacsim.usd.ovstage bundles with OVStage, once per process.

Use ``register_bundled_schemas`` of the package instead.
)doc");
    module.def("unregister_population", &ovstage::unregisterPopulation, "name"_a,
               nb::call_guard<nb::gil_scoped_release>(),
               R"doc(Remove the population descriptions registered under a name.

Stages they were applied to keep the data they populated.

Args:
    name: Registration name, matched case-insensitively.

Returns:
    True if a registration was removed; False if none had the name.
)doc");
    module.def("apply_population", &ovstage::applyPopulation, "stage_id"_a, "name"_a, "allow_repopulation"_a = true,
               nb::call_guard<nb::gil_scoped_release>(),
               R"doc(Populate the descriptions registered under a name into a stage opened or imported from USD.

Does nothing if those descriptions are already applied to the stage, as they are when they were registered before the
stage was opened, or if the stage was created empty. Otherwise, with ``allow_repopulation``, rewrites from USD every
attribute the descriptions select, and only those, at the stage's next write ordinal, which it seals. Values written
directly into the stage since it was opened are reset for those attributes; applied schema sets edited natively are
restored, and prims and attributes removed natively are removed again, best effort also when population fails; if
that fails, the next call with ``allow_repopulation`` makes them again, also for descriptions already applied. The
stage must not be authored natively while this runs. Afterwards, OVStage USD time and change updates of the stage
follow only this population's descriptions.

Args:
    stage_id: Stage identifier.
    name: Registration name, matched case-insensitively.
    allow_repopulation: False when the stage must already hold the descriptions, as for an engine that reads the
        stage as imported; such a call never writes to the stage.

Returns:
    True if the stage was populated; False if it already held the descriptions or was created empty.

Raises:
    ValueError: If the stage is not open, or nothing is registered under the name for a stage populated from USD.
    RuntimeError: If a running simulation has exclusive use of the stage, population fails, making native edits
        again fails, an applied schema set edited natively (or whether its prim exists) cannot be read, in which
        case nothing is written and a later call retries, or population is needed and ``allow_repopulation`` is
        False.
)doc");
    // The participant base, rate, and status error types are registered by the common bindings.
    nb::module_::import_("isaacsim.common.exceptions");
    nb::module_::import_("isaacsim.common.interfaces");
    namespace interfaces = isaacsim::common::interfaces;
    module.def(
        "_read_published",
        // The Query is a copy: Python may change the original while the GIL is released.
        [](int64_t stageId, interfaces::Query paths, const std::string& attribute, std::optional<int64_t> time,
           bool withTimestamps)
        {
            std::optional<interfaces::Result<interfaces::Values>> result;
            std::vector<interfaces::Timestamp> timestamps;
            {
                nb::gil_scoped_release release;
                // A lease keeps the run registered for the read: inside an activation, which already excludes
                // publication, the activation's; otherwise the run's, which also excludes publication.
                const auto found = ovstage::lookupRunAccess(stageId);
                if (!found.access)
                {
                    result.emplace(interfaces::Unexpected(
                        interfaces::Status{ interfaces::StatusCode::ePreconditionFailed,
                                            "No simulation is registered for stage " + std::to_string(stageId),
                                            {} }));
                }
                else
                {
                    auto lease = found.activation ? found.access->enterActivation() : found.access->acquire();
                    if (!lease)
                    {
                        result.emplace(interfaces::Unexpected(lease.getError()));
                    }
                    else
                    {
                        result.emplace(ovstage::readPublished(
                            stageId, paths, attribute, time, withTimestamps ? &timestamps : nullptr));
                    }
                }
            }
            auto values = interfaces::bindings::checked(std::move(*result));
            return nb::make_tuple(interfaces::bindings::valuesToPython(values), timestamps);
        },
        "stage_id"_a, "paths"_a, "attribute"_a, "time"_a = nb::none(), "timestamps"_a = true,
        R"doc(Read one attribute of the data the stage's simulation published to World State, with publication times.

Internal: for viewers that serve published state, such as the Sim Viewer host. Values are read as World State stores
them, without schema fallbacks, at the latest published state or at the end of ``time``'s cycle. A read inside an
activation of the simulation holds that activation's lease; once the simulation has begun to close, it fails with
PRECONDITION_FAILED instead of taking the run's lease.

Args:
    stage_id: Stage identifier.
    paths: A reusable Query, one prim path, or a list of prim paths.
    attribute: Attribute name.
    time: Simulation time in nanoseconds to read the state after, or None for the latest published state.
    timestamps: Whether to report publication times; without them the read skips their lookup.

Returns:
    The values, converted as ``read()`` of a context converts them, and one publication time in nanoseconds per path,
    or an empty list without ``timestamps``. A value older than the retained history reports an upper bound of its
    time, and the unversioned ``usd-children`` reports the requested state's time.

Raises:
    StatusError: The value is absent (INVALID_ARGUMENT), ``time`` is not published or no longer retained
        (OUT_OF_RANGE), no simulation publishes into the stage (PRECONDITION_FAILED), or the read fails.
)doc");

    nb::class_<ovstage::UsdAnimationConfig>(
        module, "UsdAnimationConfig", "Sampling rate and start time of a UsdAnimation participant.")
        .def(nb::init<>(), "Create the configuration at 60 Hz that starts at the stage's authored start.")
        .def_rw("rate", &ovstage::UsdAnimationConfig::rate,
                "Exact sampling frequency as a RationalRate, normally the physics rate.")
        .def_rw("start_time_seconds", &ovstage::UsdAnimationConfig::startTimeSeconds, nb::arg("seconds").none(),
                R"doc(Animation time, in seconds, that simulation time zero samples.

None, the default, reads the stage's authored ``startTimeCode`` and ``timeCodesPerSecond`` when the participant is
initialized and starts at their quotient; a stage without them, or with a ``timeCodesPerSecond`` that is not
positive, starts at zero. OpenUSD falls back to ``framesPerSecond`` when ``timeCodesPerSecond`` is not authored, but
the imported metadata holds its own fallback of 24, so set the start explicitly for such a stage.)doc");

    nb::class_<ovstage::UsdAnimation, interfaces::IParticipant>(
        module, "UsdAnimation",
        R"doc(Simulation participant that plays the time-sampled USD animation of a stage imported from USD.

Attach it to a simulation over an OVStage stage with ``attach_participant``, before physics and rendering.
Initialization samples the start time; each activation samples the start time plus its own simulation time, so
animation stays aligned with physics at the same rate, including at time zero. Every time-sampled attribute in the
stage's USD population scope is updated, such as transforms, mesh points, visibility and light properties. Suspend
it together with physics to pause the animation.)doc");

    module.def(
        "make_usd_animation",
        [](const ovstage::UsdAnimationConfig& config)
        {
            auto created = ovstage::makeUsdAnimation(config);
            if (!created)
            {
                throw interfaces::StatusError(std::move(created.getError()));
            }
            return std::move(created.getValue());
        },
        "config"_a = ovstage::UsdAnimationConfig{},
        R"doc(Create a UsdAnimation participant to attach before physics and rendering.

Args:
    config: Sampling rate and optional start time, copied when the participant is created.

Returns:
    A fresh participant to attach to one simulation.

Raises:
    StatusError: If the rate is not positive or cannot be represented, or the start time is not finite
        (INVALID_ARGUMENT).

Example:

.. code-block:: python

    >>> from isaacsim.common.interfaces import RationalRate, SimulationState
    >>> from isaacsim.context.usd import Backend, make_usd_context
    >>> from isaacsim.simulation import make_simulation
    >>> from isaacsim.usd.ovstage import UsdAnimationConfig, make_usd_animation

    >>> stage = make_usd_context(Backend.OVSTAGE)
    >>> stage.create()
    >>> config = UsdAnimationConfig()
    >>> config.rate = RationalRate(60)
    >>> with make_simulation(stage.stage_id) as simulation:
    ...     simulation.create()
    ...     simulation.attach_participant("usd_animation", make_usd_animation(config), position=1)
    ...     print(simulation.state == SimulationState.PAUSED)
    True
    >>> stage.close())doc");

    module.def("get_applied_populations", &ovstage::getAppliedPopulations, "stage_id"_a,
               R"doc(Return the registered populations applied to a stage.

Args:
    stage_id: Stage identifier.

Returns:
    The registration names in lowercase, in the order they were applied; empty if none is applied or the stage is
    not open.
)doc");
}
