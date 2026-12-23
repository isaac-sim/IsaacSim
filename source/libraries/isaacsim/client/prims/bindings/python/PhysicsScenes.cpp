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

#include "isaacsim/client/prims/Prim.hpp"
#include "isaacsim/client/prims/physics_scenes/NewtonMjcScene.hpp"
#include "isaacsim/client/prims/physics_scenes/PhysicsScene.hpp"
#include "isaacsim/client/prims/physics_scenes/PhysxScene.hpp"
#include "isaacsim/common/array/nanobind/ArrayCaster.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/nanobind/ValuesConversion.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/unordered_map.h>
#include <nanobind/stl/variant.h>
#include <nanobind/stl/vector.h>

#include <memory>
#include <optional>

namespace nb = nanobind;
using namespace isaacsim::client::prims;

// Keep registrations separate so optimizing module initialization stays inexpensive.
namespace
{

using OptionalArray = std::optional<array::Array>;

void bindPhysicsScene(nb::module_& m)
{
    // physics_scenes/PhysicsScene.h
    nb::class_<physics_scenes::PhysicsScene, Prim>(m, "PhysicsScene",
                                                   R"doc(Wrap one or more existing USD PhysicsScene prims.

The step frequency, delta time, gravity-enable and solver-iteration accessors read and write ``newton:*`` attributes
declared by ``NewtonSceneAPI``, which ``define`` applies. On a wrapped scene without that schema, these accessors
(getters and setters) raise StatusError.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim, or a resolved prim is not a USD PhysicsScene.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &physics_scenes::PhysicsScene::define, nb::arg("context"), nb::arg("paths"),
                    R"doc(Define and wrap new USD PhysicsScene prims with ``NewtonSceneAPI`` applied.

Args:
    context: Simulation context.
    paths: A prim path or list of paths. The prims must not exist.

Returns:
    A wrapper over the defined prims.

Raises:
    RuntimeError: If a path corresponds to an existing prim or is invalid.
)doc")
        .def_static("are_of_type", &physics_scenes::PhysicsScene::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the resolved paths identify USD PhysicsScene prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If the paths do not resolve to existing prims.
)doc")
        .def_static("get_physics_scene_paths", &physics_scenes::PhysicsScene::getPhysicsScenePaths, nb::arg("context"),
                    R"doc(Get the paths of every USD PhysicsScene prim in the context, at any depth.

Args:
    context: Simulation context.

Returns:
    Ordered list of PhysicsScene prim paths, empty if there is none.
)doc")
        .def("set_gravities", &physics_scenes::PhysicsScene::setGravities, nb::arg("gravities"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the gravity vectors of the selected physics scenes.

Args:
    gravities: Gravity vectors in stage units per second squared, shaped ``(N, 3)``, or a single value that applies to
        every selected prim. A zero vector is stored as a zero magnitude along the stage down direction.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_gravities", &physics_scenes::PhysicsScene::getGravities, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get the gravity vectors of the selected physics scenes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Gravity vectors in stage units per second squared, shaped ``(N, 3)`` (float32). A zero direction resolves to the
    stage down direction, and a negative magnitude (the USD default) resolves to 9.81 m/s² expressed in stage units.
)doc")
        .def("set_delta_times", &physics_scenes::PhysicsScene::setDeltaTimes, nb::arg("delta_times"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the simulation delta times of the selected physics scenes.

Writes the step frequency ``1 / dt`` to ``newton:timeStepsPerSecond``.

The delta time is stored as a rounded integer step frequency, so the value read back can differ slightly.

Args:
    delta_times: Delta times in seconds shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If a delta time is outside the range (0, 1], or is so small that its step frequency does not fit in a
        32-bit integer.
)doc")
        .def("get_delta_times", &physics_scenes::PhysicsScene::getDeltaTimes, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get the simulation delta times of the selected physics scenes.

The delta time is derived from ``newton:timeStepsPerSecond``.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Delta times in seconds shaped ``(N, 1)`` (float64).
)doc")
        .def("set_time_steps_per_second", &physics_scenes::PhysicsScene::setTimeStepsPerSecond,
             nb::arg("time_steps_per_second"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the simulation step frequencies (``newton:timeStepsPerSecond``) of the selected physics scenes.

Args:
    time_steps_per_second: Step frequencies in hertz shaped ``(N, 1)``, or a single value that applies to every
        selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If a step frequency is not an integer in the range [1, 2147483647].
)doc")
        .def("get_time_steps_per_second", &physics_scenes::PhysicsScene::getTimeStepsPerSecond, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get the simulation step frequencies (``newton:timeStepsPerSecond``) of the selected physics scenes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Step frequencies in hertz shaped ``(N, 1)`` (int32).
)doc")
        .def("set_enabled_gravities", &physics_scenes::PhysicsScene::setEnabledGravities, nb::arg("enabled"),
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Enable or disable gravity (``newton:gravityEnabled``) for the selected physics scenes.

The gravity magnitude and direction are left unchanged.

Args:
    enabled: Boolean flags shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_enabled_gravities", &physics_scenes::PhysicsScene::getEnabledGravities, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get the gravity-enable states (``newton:gravityEnabled``) of the selected physics scenes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Boolean flags shaped ``(N, 1)``.
)doc")
        .def("set_max_solver_iterations", &physics_scenes::PhysicsScene::setMaxSolverIterations, nb::arg("iterations"),
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the maximum solver iterations (``newton:maxSolverIterations``) of the selected physics scenes.

Args:
    iterations: Iteration counts shaped ``(N, 1)``, where ``-1`` lets the solver choose, or a single value that applies
        to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_max_solver_iterations", &physics_scenes::PhysicsScene::getMaxSolverIterations, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get the maximum solver iterations (``newton:maxSolverIterations``) of the selected physics scenes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Iteration counts shaped ``(N, 1)``, where ``-1`` means the solver default.
)doc");
}

void bindPhysxGpuConfiguration(nb::module_& m)
{
    // physics_scenes/PhysxScene.h
    nb::class_<physics_scenes::PhysxGpuConfiguration>(m, "PhysxGpuConfiguration",
                                                      R"doc(Store optional batched GPU buffer sizes for PhysX scenes.

Each provided field is written by ``PhysxScene.set_gpu_configuration``; omitted fields remain unchanged.

Args:
    gpu_collision_stack_size: Optional collision-stack sizes in bytes.
    gpu_found_lost_aggregate_pairs_capacity: Optional found/lost aggregate-pair capacities.
    gpu_found_lost_pairs_capacity: Optional found/lost pair capacities.
    gpu_heap_capacity: Optional heap sizes in bytes.
    gpu_maximum_deformable_surface_contacts: Optional deformable-surface contact limits.
    gpu_maximum_deformable_volume_contacts: Optional deformable-volume contact limits.
    gpu_maximum_partition_count: Optional solver-partition limits.
    gpu_maximum_particle_contacts: Optional particle-contact limits.
    gpu_maximum_rigid_contact_count: Optional rigid-body contact limits.
    gpu_maximum_rigid_patch_count: Optional rigid-body contact-patch limits.
    gpu_temporary_buffer_capacity: Optional temporary-buffer sizes in bytes.
    gpu_total_aggregate_pairs_capacity: Optional total aggregate-pair capacities.
)doc")
        .def(nb::init<OptionalArray, OptionalArray, OptionalArray, OptionalArray, OptionalArray, OptionalArray,
                      OptionalArray, OptionalArray, OptionalArray, OptionalArray, OptionalArray, OptionalArray>(),
             nb::kw_only(), nb::arg("gpu_collision_stack_size") = nb::none(),
             nb::arg("gpu_found_lost_aggregate_pairs_capacity") = nb::none(),
             nb::arg("gpu_found_lost_pairs_capacity") = nb::none(), nb::arg("gpu_heap_capacity") = nb::none(),
             nb::arg("gpu_maximum_deformable_surface_contacts") = nb::none(),
             nb::arg("gpu_maximum_deformable_volume_contacts") = nb::none(),
             nb::arg("gpu_maximum_partition_count") = nb::none(), nb::arg("gpu_maximum_particle_contacts") = nb::none(),
             nb::arg("gpu_maximum_rigid_contact_count") = nb::none(),
             nb::arg("gpu_maximum_rigid_patch_count") = nb::none(), nb::arg("gpu_temporary_buffer_capacity") = nb::none(),
             nb::arg("gpu_total_aggregate_pairs_capacity") = nb::none())
        .def_rw("gpu_collision_stack_size", &physics_scenes::PhysxGpuConfiguration::gpuCollisionStackSize,
                "The GPU collision-stack size in bytes (shape ``(N, 1)``), or ``None`` if not set.")
        .def_rw("gpu_found_lost_aggregate_pairs_capacity",
                &physics_scenes::PhysxGpuConfiguration::gpuFoundLostAggregatePairsCapacity,
                "The GPU found/lost aggregate-pair capacity (shape ``(N, 1)``), or ``None`` if not set.")
        .def_rw("gpu_found_lost_pairs_capacity", &physics_scenes::PhysxGpuConfiguration::gpuFoundLostPairsCapacity,
                "The GPU found/lost pair capacity (shape ``(N, 1)``), or ``None`` if not set.")
        .def_rw("gpu_heap_capacity", &physics_scenes::PhysxGpuConfiguration::gpuHeapCapacity,
                "The GPU heap size in bytes (shape ``(N, 1)``), or ``None`` if not set.")
        .def_rw("gpu_maximum_deformable_surface_contacts",
                &physics_scenes::PhysxGpuConfiguration::gpuMaximumDeformableSurfaceContacts,
                "The maximum number of GPU deformable-surface contacts (shape ``(N, 1)``), or ``None`` if not set.")
        .def_rw("gpu_maximum_deformable_volume_contacts",
                &physics_scenes::PhysxGpuConfiguration::gpuMaximumDeformableVolumeContacts,
                "The maximum number of GPU deformable-volume contacts (shape ``(N, 1)``), or ``None`` if not set.")
        .def_rw("gpu_maximum_partition_count", &physics_scenes::PhysxGpuConfiguration::gpuMaximumPartitionCount,
                "The maximum number of GPU solver partitions (shape ``(N, 1)``), or ``None`` if not set.")
        .def_rw("gpu_maximum_particle_contacts", &physics_scenes::PhysxGpuConfiguration::gpuMaximumParticleContacts,
                "The maximum number of GPU particle contacts (shape ``(N, 1)``), or ``None`` if not set.")
        .def_rw("gpu_maximum_rigid_contact_count", &physics_scenes::PhysxGpuConfiguration::gpuMaximumRigidContactCount,
                "The maximum number of GPU rigid-body contacts (shape ``(N, 1)``), or ``None`` if not set.")
        .def_rw("gpu_maximum_rigid_patch_count", &physics_scenes::PhysxGpuConfiguration::gpuMaximumRigidPatchCount,
                "The maximum number of GPU rigid-body contact patches (shape ``(N, 1)``), or ``None`` if not set.")
        .def_rw("gpu_temporary_buffer_capacity", &physics_scenes::PhysxGpuConfiguration::gpuTemporaryBufferCapacity,
                "The GPU temporary-buffer size in bytes (shape ``(N, 1)``), or ``None`` if not set.")
        .def_rw("gpu_total_aggregate_pairs_capacity",
                &physics_scenes::PhysxGpuConfiguration::gpuTotalAggregatePairsCapacity,
                "The total GPU aggregate-pair capacity (shape ``(N, 1)``), or ``None`` if not set.");
}

void bindPhysxScene(nb::module_& m)
{
    nb::class_<physics_scenes::PhysxScene, physics_scenes::PhysicsScene>(
        m, "PhysxScene", R"doc(Wrap one or more existing USD PhysicsScene prims configured for PhysX.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim, or a resolved prim is not a USD PhysicsScene.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &physics_scenes::PhysxScene::define, nb::arg("context"), nb::arg("paths"),
                    R"doc(Define and wrap new USD PhysicsScene prims with the Newton and PhysX scene schemas.

Applies ``NewtonSceneAPI`` and ``PhysxSceneAPI`` to the new prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths. The prims must not exist.

Returns:
    A wrapper over the defined prims.

Raises:
    RuntimeError: If a path corresponds to an existing prim or is invalid.
)doc")
        .def("set_delta_times", &physics_scenes::PhysxScene::setDeltaTimes, nb::arg("delta_times"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the simulation delta times of the selected scenes.

Writes the step frequency ``1 / dt`` to both ``physxScene:timeStepsPerSecond`` and ``newton:timeStepsPerSecond``.

The delta time is stored as a rounded integer step frequency, so the value read back can differ slightly.

Args:
    delta_times: Delta times in seconds shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If a delta time is outside the range (0, 1], or is so small that its step frequency does not fit in a
        32-bit integer.
)doc")
        .def("get_delta_times", &physics_scenes::PhysxScene::getDeltaTimes, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get the simulation delta times of the selected scenes.

The delta time is derived from ``physxScene:timeStepsPerSecond``, or from ``newton:timeStepsPerSecond`` if a selected
scene lacks ``PhysxSceneAPI``.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Delta times in seconds shaped ``(N, 1)`` (float64).
)doc")
        .def("set_time_steps_per_second", &physics_scenes::PhysxScene::setTimeStepsPerSecond,
             nb::arg("time_steps_per_second"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the PhysX step frequencies of the selected scenes.

Writes both ``physxScene:timeStepsPerSecond`` and ``newton:timeStepsPerSecond``.

Args:
    time_steps_per_second: Step frequencies in hertz shaped ``(N, 1)``, or a single value that applies to every
        selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If a step frequency is not an integer in the range [1, 2147483647].
)doc")
        .def("get_time_steps_per_second", &physics_scenes::PhysxScene::getTimeStepsPerSecond, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get the PhysX step frequencies of the selected scenes.

Reads ``physxScene:timeStepsPerSecond``, or ``newton:timeStepsPerSecond`` if a selected scene lacks ``PhysxSceneAPI``.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Step frequencies in hertz shaped ``(N, 1)`` (int32).
)doc")
        .def("set_solver_types", &physics_scenes::PhysxScene::setSolverTypes, nb::arg("solver_types"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the PhysX solver types of the selected scenes.

Args:
    solver_types: Solver type tokens (``"TGS"`` or ``"PGS"``), one per selected prim, or a single token that applies to
        every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If a token is not ``"TGS"`` or ``"PGS"``.
)doc")
        .def("get_solver_types", &physics_scenes::PhysxScene::getSolverTypes, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get the PhysX solver types of the selected scenes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Solver type tokens, one per selected prim.
)doc")
        .def("set_broadphase_types", &physics_scenes::PhysxScene::setBroadphaseTypes, nb::arg("broadphase_types"),
             nb::kw_only(), nb::arg("indices") = nb::none(), R"doc(Set the broadphase types of the selected scenes.

Args:
    broadphase_types: Broadphase type tokens (``"MBP"``, ``"GPU"`` or ``"SAP"``), one per selected prim, or a single
        token that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If a token is not ``"MBP"``, ``"GPU"`` or ``"SAP"``.
)doc")
        .def("get_broadphase_types", &physics_scenes::PhysxScene::getBroadphaseTypes, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get the broadphase types of the selected scenes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Broadphase type tokens, one per selected prim.
)doc")
        .def("set_enabled_gpu_dynamics", &physics_scenes::PhysxScene::setEnabledGpuDynamics, nb::arg("enabled"),
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Enable or disable GPU dynamics for the selected scenes.

GPU dynamics does not support continuous collision detection (CCD), so enabling GPU dynamics on a scene disables CCD
on that scene.

Args:
    enabled: Boolean flags shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_enabled_gpu_dynamics", &physics_scenes::PhysxScene::getEnabledGpuDynamics, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get the GPU-dynamics states of the selected scenes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Boolean flags shaped ``(N, 1)``.
)doc")
        .def("set_enabled_ccds", &physics_scenes::PhysxScene::setEnabledCcds, nb::arg("enabled"), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Enable or disable continuous collision detection (CCD) for the selected scenes.

CCD is not supported by GPU dynamics, so enabling CCD on a scene disables GPU dynamics on that scene.

Args:
    enabled: Boolean flags shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_enabled_ccds", &physics_scenes::PhysxScene::getEnabledCcds, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get the continuous collision detection (CCD) states of the selected scenes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Boolean flags shaped ``(N, 1)``.
)doc")
        .def("set_enabled_stabilizations", &physics_scenes::PhysxScene::setEnabledStabilizations, nb::arg("enabled"),
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Enable or disable solver stabilization for the selected scenes.

Args:
    enabled: Boolean flags shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_enabled_stabilizations", &physics_scenes::PhysxScene::getEnabledStabilizations, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get the solver-stabilization states of the selected scenes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Boolean flags shaped ``(N, 1)``.
)doc")
        .def("set_gpu_configuration", &physics_scenes::PhysxScene::setGpuConfiguration, nb::arg("configuration"),
             nb::kw_only(), nb::arg("indices") = nb::none(), R"doc(Set the GPU buffer sizes of the selected scenes.

Args:
    configuration: GPU configuration. Only the fields that are not ``None`` are written; each is shaped ``(N, 1)`` or
        holds a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_gpu_configuration", &physics_scenes::PhysxScene::getGpuConfiguration, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get the GPU buffer sizes of the selected scenes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    GPU configuration with every field populated, each shaped ``(N, 1)``.
)doc");
}

void bindNewtonMjcScene(nb::module_& m)
{
    // physics_scenes/NewtonMjcScene.h
    nb::class_<physics_scenes::NewtonMjcScene, physics_scenes::PhysicsScene>(
        m, "NewtonMjcScene", R"doc(Wrap one or more existing USD PhysicsScene prims configured for Newton MuJoCo.

The MuJoCo scene schema (``MjcSceneAPI``) spells the delta time and the maximum solver iterations its own way
(``mjc:option:timestep``, ``mjc:option:iterations``). Their accessors write both spellings, so the ``newton:*``
attributes stay in sync, and read the MuJoCo one.

The MuJoCo USD schemas must be registered in the process before it first uses the USD schema registry, for example by
importing ``mujoco_usd_converter`` before creating a stage.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim, or a resolved prim is not a USD PhysicsScene.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &physics_scenes::NewtonMjcScene::define, nb::arg("context"), nb::arg("paths"),
                    R"doc(Define and wrap new USD PhysicsScene prims with the Newton and MuJoCo scene schemas.

Applies ``NewtonSceneAPI`` and ``MjcSceneAPI`` to the new prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths. The prims must not exist.

Returns:
    A wrapper over the defined prims.

Raises:
    RuntimeError: If a path corresponds to an existing prim or is invalid.
    StatusError: If the MuJoCo USD schemas are not registered. The PhysicsScene prims are already defined, with
        ``NewtonSceneAPI`` applied, when this is raised.
)doc")
        .def("set_delta_times", &physics_scenes::NewtonMjcScene::setDeltaTimes, nb::arg("delta_times"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the MuJoCo delta times of the selected scenes.

Writes ``mjc:option:timestep`` and the step frequency ``1 / dt`` to ``newton:timeStepsPerSecond``.

Args:
    delta_times: Delta times in seconds shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If a delta time is outside the range (0, 1], or is so small that its step frequency does not fit in a
        32-bit integer.
)doc")
        .def("get_delta_times", &physics_scenes::NewtonMjcScene::getDeltaTimes, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get the MuJoCo delta times of the selected scenes.

Reads ``mjc:option:timestep``, or derives the delta time from ``newton:timeStepsPerSecond`` if a selected scene lacks
``MjcSceneAPI``.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Delta times in seconds shaped ``(N, 1)`` (float64).
)doc")
        .def("set_time_steps_per_second", &physics_scenes::NewtonMjcScene::setTimeStepsPerSecond,
             nb::arg("time_steps_per_second"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the MuJoCo step frequencies of the selected scenes.

Writes ``mjc:option:timestep`` as ``1 / frequency`` and ``newton:timeStepsPerSecond``.

Args:
    time_steps_per_second: Step frequencies in hertz shaped ``(N, 1)``, or a single value that applies to every
        selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If a step frequency is not an integer in the range [1, 2147483647].
)doc")
        .def("get_time_steps_per_second", &physics_scenes::NewtonMjcScene::getTimeStepsPerSecond, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get the MuJoCo step frequencies of the selected scenes.

The frequency is derived from ``mjc:option:timestep``, rounded to the nearest integer, or read from
``newton:timeStepsPerSecond`` if a selected scene lacks ``MjcSceneAPI``.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Step frequencies in hertz shaped ``(N, 1)`` (int32).
)doc")
        .def("set_max_solver_iterations", &physics_scenes::NewtonMjcScene::setMaxSolverIterations,
             nb::arg("iterations"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the maximum constraint solver iterations of the selected scenes.

Writes both ``mjc:option:iterations`` and ``newton:maxSolverIterations``.

Args:
    iterations: Iteration counts shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If an iteration count is negative (MuJoCo has no solver-default value such as ``-1``) or not an
        integer.
)doc")
        .def("get_max_solver_iterations", &physics_scenes::NewtonMjcScene::getMaxSolverIterations, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get the maximum constraint solver iterations of the selected scenes.

Reads ``mjc:option:iterations``, or ``newton:maxSolverIterations`` if a selected scene lacks ``MjcSceneAPI``.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Iteration counts shaped ``(N, 1)``.
)doc")
        .def("set_integrators", &physics_scenes::NewtonMjcScene::setIntegrators, nb::arg("integrators"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the numerical integrators of the selected scenes.

Args:
    integrators: Integrator tokens (``"euler"``, ``"rk4"``, ``"implicit"`` or ``"implicitfast"``), one per selected
        prim, or a single token that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If a token is not ``"euler"``, ``"rk4"``, ``"implicit"`` or ``"implicitfast"``.
)doc")
        .def("get_integrators", &physics_scenes::NewtonMjcScene::getIntegrators, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get the numerical integrators of the selected scenes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Integrator tokens, one per selected prim.
)doc")
        .def("set_solvers", &physics_scenes::NewtonMjcScene::setSolvers, nb::arg("solvers"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the constraint solvers of the selected scenes.

Args:
    solvers: Solver tokens (``"pgs"``, ``"cg"`` or ``"newton"``), one per selected prim, or a single token that applies
        to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If a token is not ``"pgs"``, ``"cg"`` or ``"newton"``.
)doc")
        .def("get_solvers", &physics_scenes::NewtonMjcScene::getSolvers, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the constraint solvers of the selected scenes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Solver tokens, one per selected prim.
)doc")
        .def("set_cones", &physics_scenes::NewtonMjcScene::setCones, nb::arg("cones"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the friction cone types of the selected scenes.

Args:
    cones: Friction cone tokens (``"pyramidal"`` or ``"elliptic"``), one per selected prim, or a single token that
        applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If a token is not ``"pyramidal"`` or ``"elliptic"``.
)doc")
        .def("get_cones", &physics_scenes::NewtonMjcScene::getCones, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the friction cone types of the selected scenes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Friction cone tokens, one per selected prim.
)doc")
        .def("set_jacobians", &physics_scenes::NewtonMjcScene::setJacobians, nb::arg("jacobians"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the constraint Jacobian types of the selected scenes.

Args:
    jacobians: Jacobian type tokens (``"auto"``, ``"dense"`` or ``"sparse"``), one per selected prim, or a single token
        that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If a token is not ``"auto"``, ``"dense"`` or ``"sparse"``.
)doc")
        .def("get_jacobians", &physics_scenes::NewtonMjcScene::getJacobians, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get the constraint Jacobian types of the selected scenes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Jacobian type tokens, one per selected prim.
)doc")
        .def("set_tolerances", &physics_scenes::NewtonMjcScene::setTolerances, nb::arg("tolerances"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the early-termination solver tolerances of the selected scenes.

Args:
    tolerances: Tolerances shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_tolerances", &physics_scenes::NewtonMjcScene::getTolerances, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get the early-termination solver tolerances of the selected scenes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Tolerances shaped ``(N, 1)``.
)doc")
        .def("set_impedance_ratios", &physics_scenes::NewtonMjcScene::setImpedanceRatios, nb::arg("impedance_ratios"),
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the frictional-to-normal constraint impedance ratios of the selected scenes.

Args:
    impedance_ratios: Impedance ratios shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_impedance_ratios", &physics_scenes::NewtonMjcScene::getImpedanceRatios, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get the frictional-to-normal constraint impedance ratios of the selected scenes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Impedance ratios shaped ``(N, 1)``.
)doc")
        .def("set_winds", &physics_scenes::NewtonMjcScene::setWinds, nb::arg("winds"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the wind (medium velocity) vectors of the selected scenes.

Args:
    winds: Medium velocity vectors shaped ``(N, 3)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_winds", &physics_scenes::NewtonMjcScene::getWinds, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the wind (medium velocity) vectors of the selected scenes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Medium velocity vectors shaped ``(N, 3)``.
)doc")
        .def("set_medium_densities", &physics_scenes::NewtonMjcScene::setMediumDensities, nb::arg("medium_densities"),
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the densities of the medium (such as air) around the bodies of the selected scenes.

Args:
    medium_densities: Medium densities shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_medium_densities", &physics_scenes::NewtonMjcScene::getMediumDensities, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get the densities of the medium around the bodies of the selected scenes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Medium densities shaped ``(N, 1)``.
)doc")
        .def("set_medium_viscosities", &physics_scenes::NewtonMjcScene::setMediumViscosities,
             nb::arg("medium_viscosities"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the viscosities of the medium (such as air) around the bodies of the selected scenes.

Args:
    medium_viscosities: Medium viscosities shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_medium_viscosities", &physics_scenes::NewtonMjcScene::getMediumViscosities, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get the viscosities of the medium around the bodies of the selected scenes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Medium viscosities shaped ``(N, 1)``.
)doc");
}

} // namespace

void bindPhysicsScenes(nb::module_& m)
{
    bindPhysicsScene(m);
    bindPhysxGpuConfiguration(m);
    bindPhysxScene(m);
    bindNewtonMjcScene(m);
}
