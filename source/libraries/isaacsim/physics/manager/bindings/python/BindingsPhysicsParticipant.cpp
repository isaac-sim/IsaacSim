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

#include "BindingsPhysics.hpp"

#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/nanobind/Checked.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/physics/manager/PhysicsParticipant.hpp>
#include <isaacsim/physics/registration/EngineExecution.hpp>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <stdexcept>
#include <string>

namespace nb = nanobind;

namespace isaacsim
{
namespace physics
{
namespace manager
{
namespace details
{

void bindPhysicsParticipant(nb::module_& module)
{
    namespace interfaces = common::interfaces;
    using interfaces::bindings::checked;
    // The participant base and rate types are registered by the common interface bindings.
    nb::module_::import_("isaacsim.common.interfaces");

    nb::class_<PhysicsConfig>(
        module, "PhysicsConfig",
        "Engine, rate, hierarchy evaluation, transform publication, and backend settings of a PhysicsParticipant.")
        .def(nb::init<>(), "Create the physx configuration at 60 Hz with automatic hierarchy evaluation.")
        .def_rw("engine", &PhysicsConfig::engine,
                "Name of the loaded physics engine, compared case-insensitively; passed to engine_config when set.")
        .def_rw("rate", &PhysicsConfig::rate, "Exact physics frequency as a RationalRate.")
        .def_rw("engine_config", &PhysicsConfig::engineConfig, nb::arg("config").none(),
                "Backend settings, such as NewtonConfig, or None to select an already loaded engine.")
        .def_prop_rw(
            "hierarchy_computation_model",
            [](const PhysicsConfig& config) -> std::string
            {
                switch (config.hierarchyComputationModel)
                {
                case registration::HierarchyComputationModel::eCpu:
                    return "cpu";
                case registration::HierarchyComputationModel::eGpu:
                    return "gpu";
                default:
                    return "auto";
                }
            },
            [](PhysicsConfig& config, const std::string& model)
            {
                if (model == "auto")
                {
                    config.hierarchyComputationModel = registration::HierarchyComputationModel::eAuto;
                }
                else if (model == "cpu")
                {
                    config.hierarchyComputationModel = registration::HierarchyComputationModel::eCpu;
                }
                else if (model == "gpu")
                {
                    config.hierarchyComputationModel = registration::HierarchyComputationModel::eGpu;
                }
                else
                {
                    throw std::invalid_argument("Hierarchy computation model must be 'auto', 'cpu', or 'gpu'.");
                }
            },
            R"doc(Select "auto", "cpu", or "gpu" for body and descendant world-transform evaluation.

The initial value is "auto", which preserves the engine's automatic selection and fallback. Explicit CPU or GPU
incremental evaluation must succeed; unsupported selections fail participant initialization. This choice is copied
by make_physics and is independent of the physics device. Invalid strings raise ValueError without changing it.)doc")
        .def_rw("publish_transforms", &PhysicsConfig::publishTransforms,
                R"doc(Whether the engine writes body transforms to the stage; True by default.

When False, the engine writes no transform, including its initial state, so the stage keeps its authored poses and
hierarchy_computation_model is not evaluated. Entity views still read body state from the engine. When physics runs
in the simulation's process (an in-process host), each step with a scheduled output still triggers reactive
participants. Without an output rate, every step has one. A host that physics joins from another process triggers
them only on transferred output, so they stop. A context over the stage in this process, such as a LocalContext,
then reads ``rigid-body:transforms`` outside a participant during a run from the engine, as it reads velocities, and
refuses them at an explicit time with NOT_SUPPORTED. Pose writes without a time are commands physics applies before
its next step, as with publication on. This choice is copied by make_physics; an engine that cannot disable publication
fails participant initialization with
NOT_SUPPORTED.)doc");

    nb::class_<PhysicsParticipant, interfaces::IParticipant>(
        module, "PhysicsParticipant",
        R"doc(Simulation participant that steps one loaded physics engine.

Attach it to a simulation over an OVStage stage with ``attach_participant``. Each step solves for the elapsed
time and publishes the engine's body world transforms unless ``PhysicsConfig.publish_transforms`` is False. Other
participants apply forces and read body state through the engine's entity views, for example ``RigidBody`` over
``PhysicsContext``, during their own activations. A ``LocalContext`` over the stage also writes to the engine outside an
activation during a run, under the run's lease, which keeps physics from stepping meanwhile.)doc")
        .def("get_rate", &PhysicsParticipant::getRate, "Return the physics frequency, reduced to lowest terms.")
        .def("last_output_wrote_without_range_history", &PhysicsParticipant::lastOutputWroteWithoutRangeHistory,
             "Return whether the engine reported that its latest output wrote values OVStage may keep no range "
             "history for.")
        .def(
            "last_output_writes",
            [](const PhysicsParticipant& participant)
            { return std::string(common::ovstage::getNativeOutputWritesName(participant.getCollectedOutputWrites())); },
            R"doc(Return the engine's report of what an output wrote to the stage, as the simulation last collected it.

The simulation collects the report after each activation that may publish output and does not fail, so between
activations, and after the simulation stops or the participant closes, this describes the latest such activation.
Reading it never calls the engine. Before the first collection it is "none".

Returns:
    "existing_values" for values of attributes the prims already held, "structure" for an output that may add or
    remove prims, give a prim an attribute's first value, or change a prim's type, applied schemas or parent, "none"
    for an output that wrote nothing, "world_state_only" for an output written only through the stage's WorldState,
    or "continued_transform_journal" for an output that wrote only the transform journal, the transforms of the prims
    it lists and the world matrices derived from them, and listed the same prims as the output before it.)doc");

    module.def(
        "make_physics", [](const PhysicsConfig& config) { return checked(makePhysics(config)); },
        nb::arg("config") = PhysicsConfig{},
        R"doc(Create a PhysicsParticipant for a loaded or configured engine.

Args:
    config: Engine, rate, hierarchy selection, transform publication, and optional backend settings, copied when
        the participant is created. A configured backend is owned by the participant and released on close(),
        including if the participant was never attached. With no engine_config, the caller keeps ownership of the
        selected engine's registration.

Returns:
    The participant, ready to attach to a simulation before its first start.

Raises:
    StatusError: If the engine name is empty, the rate is not positive or cannot be represented, or several loaded
        engines share the name (INVALID_ARGUMENT); no loaded engine has the name (NOT_FOUND); the engine cannot run
        as a participant (NOT_SUPPORTED); the engine's execution factory, or engine_config when set, reports a
        failure (that failure's status); or the factory raises or returns no execution (INTERNAL_ERROR).)doc");
}

} // namespace details
} // namespace manager
} // namespace physics
} // namespace isaacsim
