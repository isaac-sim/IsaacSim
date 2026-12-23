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

#include "BindingUtils.hpp"
#include "isaacsim/client/prims/Xform.hpp"
#include "isaacsim/client/prims/physics/Articulation.hpp"
#include "isaacsim/client/prims/physics/ColliderBody.hpp"
#include "isaacsim/client/prims/physics/DeformableBody.hpp"
#include "isaacsim/client/prims/physics/RigidBody.hpp"
#include "isaacsim/client/prims/physics/RigidContact.hpp"
#include "isaacsim/client/prims/physics/SurfaceDeformableBody.hpp"
#include "isaacsim/client/prims/physics/VolumeDeformableBody.hpp"
#include "isaacsim/common/array/nanobind/ArrayCaster.hpp"

#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/unordered_map.h>
#include <nanobind/stl/variant.h>
#include <nanobind/stl/vector.h>

#include <memory>
#include <string>

namespace nb = nanobind;
using namespace isaacsim::client::prims;
using namespace isaacsim::client::prims::physics;

namespace
{

// What to use instead of the 'define' method that the physics wrappers do not support.
constexpr const char* g_kApplyInstead = "the 'apply' method on existing prims";

void bindArticulation(nb::module_& m)
{
    // Articulation.hpp
    nb::class_<Articulation, Xform> articulation(m, "Articulation",
                                                 R"doc(Wrap one or more USD articulations.

Resolve the articulation roots through the context. The context supplies topology, drive properties and available
simulation state in its degree-of-freedom, joint and link order. Omitted index arrays select every element.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim or the context returns a different number of
        articulation roots than wrapped prims.
    StatusError: If the context cannot supply the articulation roots.
)doc");
    bindings::bindAbstractDefine(articulation, g_kApplyInstead);
    articulation
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("apply", &Articulation::apply, nb::arg("context"), nb::arg("paths"),
                    R"doc(Apply the articulation physics setup to existing prims and wrap them.

No schema is applied yet, so this is equivalent to the constructor.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Returns:
    A wrapper over the articulations.

Raises:
    RuntimeError: If a path does not resolve to an existing prim or the context returns a different number of
        articulation roots than wrapped prims.
    StatusError: If the context cannot supply the articulation roots.
)doc")
        .def_static("are_of_type", &Articulation::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether paths resolve to transformable articulation roots or their wrappers.

A prim matches when it or one of its direct children has ``PhysicsArticulationRootAPI`` applied. A root deeper below
the prim yields ``False``, even though the constructor, which searches all descendants, accepts the path.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, allocated on the CPU.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
)doc")
        .def_prop_ro(
            "root_paths", &Articulation::rootPaths, "Get the articulation-root path for each wrapped articulation.")
        .def_prop_ro(
            "num_dofs", &Articulation::numDofs, "Get the degree-of-freedom count shared by the wrapped articulations.")
        .def_prop_ro("dof_names", &Articulation::dofNames, "Get the ordered degree-of-freedom names.")
        .def_prop_ro("dof_paths", &Articulation::dofPaths,
                     R"doc(Get the degree-of-freedom paths for each wrapped articulation.

Raises:
    StatusError: If the context does not provide this articulation field.
)doc")
        .def_prop_ro("dof_types", &Articulation::dofTypes,
                     R"doc(Get the ordered degree-of-freedom type names.

Raises:
    StatusError: If the context does not provide this articulation field.
)doc")
        .def_prop_ro("num_joints", &Articulation::numJoints, "Get the joint count shared by the wrapped articulations.")
        .def_prop_ro("joint_names", &Articulation::jointNames, "Get the ordered joint names.")
        .def_prop_ro("joint_paths", &Articulation::jointPaths,
                     R"doc(Get the joint paths for each wrapped articulation.

Raises:
    StatusError: If the context does not provide this articulation field.
)doc")
        .def_prop_ro("joint_types", &Articulation::jointTypes,
                     R"doc(Get the ordered joint type names.

Raises:
    StatusError: If the context does not provide this articulation field.
)doc")
        .def_prop_ro("num_links", &Articulation::numLinks, "Get the link count shared by the wrapped articulations.")
        .def_prop_ro("link_names", &Articulation::linkNames, "Get the ordered link names.")
        .def_prop_ro("link_paths", &Articulation::linkPaths,
                     R"doc(Get the link paths for each wrapped articulation.

Raises:
    StatusError: If the context does not provide this articulation field.
)doc")
        .def_prop_ro("num_shapes", &Articulation::numShapes,
                     R"doc(Get the collision shape count per articulation.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def_prop_ro("num_fixed_tendons", &Articulation::numFixedTendons,
                     R"doc(Get the fixed tendon count per articulation.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def_prop_ro("jacobian_matrix_shape", &Articulation::jacobianMatrixShape,
                     R"doc(Get the shape of one articulation's Jacobian matrix.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def_prop_ro("mass_matrix_shape", &Articulation::massMatrixShape,
                     R"doc(Get the shape of one articulation's mass matrix.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("get_dof_indices", &Articulation::getDofIndices, nb::arg("names"),
             R"doc(Get degree-of-freedom indices by name.

Args:
    names: Degree-of-freedom name or names to look up.

Returns:
    Indices in input order.

Raises:
    ValueError: If a name does not identify a degree of freedom.
)doc")
        .def("get_joint_indices", &Articulation::getJointIndices, nb::arg("names"),
             R"doc(Get joint indices by name.

Args:
    names: Joint name or names to look up.

Returns:
    Indices in input order.

Raises:
    ValueError: If a name does not identify a joint.
)doc")
        .def("get_link_indices", &Articulation::getLinkIndices, nb::arg("names"),
             R"doc(Get link indices by name.

Args:
    names: Link name or names to look up.

Returns:
    Indices in input order.

Raises:
    ValueError: If a name does not identify a link.
)doc")
        .def("get_dof_limits", &Articulation::getDofLimits, nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("dof_indices") = nb::none(),
             R"doc(Get lower and upper position limits for selected degrees of freedom.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to query, or ``None`` for all.

Returns:
    Lower and upper limits shaped ``(N, D)``. Angular values are in radians and prismatic values are in stage units.
)doc")
        .def("set_dof_limits", &Articulation::setDofLimits, nb::arg("lower_limits") = nb::none(),
             nb::arg("upper_limits") = nb::none(), nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("dof_indices") = nb::none(),
             R"doc(Set lower and/or upper position limits for selected degrees of freedom.

Provide at least one limit array. Angular values use radians and prismatic values use stage length units.
While PhysX simulates the articulation, it cannot bound a free axis, nor take non-finite or crossed limits on a limited
axis or a spherical joint's limits beyond pi: such a write raises ``StatusError`` (``INVALID_ARGUMENT``) and writes
nothing. During a run, outside a participant, the write is a command that physics applies before its next step: the
call returns, and the refusal is counted as failed in ``isaacsim.context.local.run_command_statistics()``; the run logs
the first such failure of each attribute and status code.

Args:
    lower_limits: Lower limits shaped ``(N, D)``, or ``None`` to preserve them.
    upper_limits: Upper limits shaped ``(N, D)``, or ``None`` to preserve them.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to modify, or ``None`` for all.

Raises:
    ValueError: If both ``lower_limits`` and ``upper_limits`` are ``None``.
)doc")
        .def("get_dof_friction_properties", &Articulation::getDofFrictionProperties, nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("dof_indices") = nb::none(),
             R"doc(Get friction properties for selected degrees of freedom.

On a USD stage, unconfigured axis friction values read as zero.
This getter does not edit the stage.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to query, or ``None`` for all.

Returns:
    Static friction efforts, dynamic friction efforts, and viscous friction coefficients, each shaped ``(N, D)``.
)doc")
        .def("set_dof_friction_properties", &Articulation::setDofFrictionProperties,
             nb::arg("static_frictions") = nb::none(), nb::arg("dynamic_frictions") = nb::none(),
             nb::arg("viscous_frictions") = nb::none(), nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("dof_indices") = nb::none(),
             R"doc(Set friction properties for selected degrees of freedom.

Provide at least one property. Static friction efforts must be at least the corresponding dynamic friction efforts.
On a USD stage, this applies ``PhysxJointAxisAPI`` to the selected joints that lack it, for
their drive axis, and authors only the friction attributes that are given.

Args:
    static_frictions: Static friction efforts shaped ``(N, D)``, or ``None`` to preserve them.
    dynamic_frictions: Dynamic friction efforts shaped ``(N, D)``, or ``None`` to preserve them.
    viscous_frictions: Viscous friction coefficients shaped ``(N, D)``, or ``None`` to preserve them.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to modify, or ``None`` for all.

Raises:
    ValueError: If all friction properties are ``None``.
)doc")
        .def("get_dof_drive_model_properties", &Articulation::getDofDriveModelProperties, nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("dof_indices") = nb::none(),
             R"doc(Get actuator drive-model properties for selected degrees of freedom.

On a USD stage, degrees of freedom whose joint lacks ``PhysxDrivePerformanceEnvelopeAPI``
for their drive axis read as zero. The schema is not applied, so the read does not modify the stage.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to query, or ``None`` for all.

Returns:
    Speed-effort gradients, maximum actuator velocities, and velocity-dependent resistances, each shaped ``(N, D)``.
)doc")
        .def("set_dof_drive_model_properties", &Articulation::setDofDriveModelProperties,
             nb::arg("speed_effort_gradients") = nb::none(), nb::arg("maximum_actuator_velocities") = nb::none(),
             nb::arg("velocity_dependent_resistances") = nb::none(), nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("dof_indices") = nb::none(),
             R"doc(Set actuator drive-model properties for selected degrees of freedom.

Provide at least one property; omitted properties remain unchanged.

Args:
    speed_effort_gradients: Speed-effort gradients shaped ``(N, D)``, or ``None`` to preserve them.
    maximum_actuator_velocities: Maximum actuator velocities shaped ``(N, D)``, or ``None`` to preserve them.
    velocity_dependent_resistances: Velocity-dependent resistances shaped ``(N, D)``, or ``None`` to preserve them.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to modify, or ``None`` for all.

Raises:
    ValueError: If all drive-model properties are ``None``.
)doc")
        .def("get_dof_armatures", &Articulation::getDofArmatures, nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("dof_indices") = nb::none(),
             R"doc(Get additional inertia terms for selected degrees of freedom.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to query, or ``None`` for all.

Returns:
    Armature values shaped ``(N, D)``.
)doc")
        .def("set_dof_armatures", &Articulation::setDofArmatures, nb::arg("armatures"), nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("dof_indices") = nb::none(),
             R"doc(Set additional inertia terms for selected degrees of freedom.

Args:
    armatures: Armature values shaped ``(N, D)``.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to modify, or ``None`` for all.
)doc")
        .def("get_dof_drive_types", &Articulation::getDofDriveTypes, nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("dof_indices") = nb::none(),
             R"doc(Get drive types for selected degrees of freedom.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to query, or ``None`` for all.

Returns:
    Drive type names for each selected articulation and degree of freedom.
)doc")
        .def("set_dof_drive_types", &Articulation::setDofDriveTypes, nb::arg("types"), nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("dof_indices") = nb::none(),
             R"doc(Set drive types for selected degrees of freedom.

Args:
    types: One drive type for all selected degrees of freedom, or values for each articulation and degree of freedom.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to modify, or ``None`` for all.

Raises:
    ValueError: If the nested values cannot broadcast to the selected articulations and degrees of freedom.
    StatusError: If the context does not provide this articulation field, or exposes it as read-only, as it does once
        a physics engine serves the articulation. Set drive types before the simulation starts.
)doc")
        .def("get_dof_max_velocities", &Articulation::getDofMaxVelocities, nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("dof_indices") = nb::none(),
             R"doc(Get maximum velocities for selected degrees of freedom.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to query, or ``None`` for all.

Returns:
    Maximum velocities shaped ``(N, D)``. Angular values are in rad/s and prismatic values are in stage length units
    per second.
)doc")
        .def("set_dof_max_velocities", &Articulation::setDofMaxVelocities, nb::arg("max_velocities"), nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("dof_indices") = nb::none(),
             R"doc(Set maximum velocities for selected degrees of freedom.

Args:
    max_velocities: Maximum velocities shaped ``(N, D)``; use rad/s for angular values and stage length units per
        second for prismatic values.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to modify, or ``None`` for all.
)doc")
        .def("get_dof_max_efforts", &Articulation::getDofMaxEfforts, nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("dof_indices") = nb::none(),
             R"doc(Get maximum efforts for selected degrees of freedom.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to query, or ``None`` for all.

Returns:
    Maximum efforts shaped ``(N, D)``. Angular values are in N m and prismatic values are in N.
)doc")
        .def("set_dof_max_efforts", &Articulation::setDofMaxEfforts, nb::arg("max_efforts"), nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("dof_indices") = nb::none(),
             R"doc(Set maximum efforts for selected degrees of freedom.

Args:
    max_efforts: Maximum efforts shaped ``(N, D)``; use N m for angular values and N for prismatic values.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to modify, or ``None`` for all.
)doc")
        .def("get_dof_gains", &Articulation::getDofGains, nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("dof_indices") = nb::none(),
             R"doc(Get drive gains for selected degrees of freedom.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to query, or ``None`` for all.

Returns:
    Stiffness and damping values, each shaped ``(N, D)``.
)doc")
        .def("set_dof_gains", &Articulation::setDofGains, nb::arg("stiffnesses") = nb::none(),
             nb::arg("dampings") = nb::none(), nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("dof_indices") = nb::none(), nb::arg("update_default_gains") = true,
             R"doc(Set drive gains for selected degrees of freedom.

Provide stiffness, damping, or both.

When ``update_default_gains`` is ``True`` (the default), each column the context accepts records the commanded values
of the elements it writes as control-mode defaults, even if the other column is then refused. Nothing is read back
after the write, so a write that physics applies at its next step is recorded at once, and a value the engine clamps
or converts is recorded as commanded. Elements this call does not write keep their earlier record. If no gains are
cached yet, the gains of every wrapped articulation and degree of freedom are read first, before the write.

Args:
    stiffnesses: Stiffness values shaped ``(N, D)``, or ``None`` to preserve them.
    dampings: Damping values shaped ``(N, D)``, or ``None`` to preserve them.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to modify, or ``None`` for all.
    update_default_gains: Whether to update the gains cached as control-mode defaults.

Raises:
    ValueError: If both ``stiffnesses`` and ``dampings`` are ``None``.
)doc")
        .def("switch_dof_control_mode", &Articulation::switchDofControlMode, nb::arg("mode"), nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("dof_indices") = nb::none(),
             R"doc(Switch the drive control mode for selected degrees of freedom.

Position control restores the cached stiffness and damping, velocity control uses zero stiffness and cached damping,
and effort control uses zero stiffness and damping.

The cached gains accumulate across ``set_dof_gains`` calls that update them, each for the elements it wrote. The first
call, when no gains are cached yet, reads the gains of every wrapped articulation and degree of freedom.

Args:
    mode: Control mode to activate.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to modify, or ``None`` for all.

Raises:
    ValueError: If ``mode`` is not ``"position"``, ``"velocity"``, or ``"effort"``.
)doc")
        .def("get_dof_position_targets", &Articulation::getDofPositionTargets, nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("dof_indices") = nb::none(),
             R"doc(Get position targets for selected degrees of freedom.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to query, or ``None`` for all.

Returns:
    Position targets shaped ``(N, D)``. Angular values are in radians and prismatic values are in stage units.
)doc")
        .def("set_dof_position_targets", &Articulation::setDofPositionTargets, nb::arg("positions"), nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("dof_indices") = nb::none(),
             R"doc(Set desired position targets for selected degrees of freedom.

The simulation approaches the targets according to the configured drive gains.

Args:
    positions: Position targets shaped ``(N, D)``; use radians for angular values and stage units for prismatic values.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to modify, or ``None`` for all.
)doc")
        .def("get_dof_velocity_targets", &Articulation::getDofVelocityTargets, nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("dof_indices") = nb::none(),
             R"doc(Get velocity targets for selected degrees of freedom.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to query, or ``None`` for all.

Returns:
    Velocity targets shaped ``(N, D)``. Angular values are in rad/s and prismatic values are in stage length units
    per second.
)doc")
        .def("set_dof_velocity_targets", &Articulation::setDofVelocityTargets, nb::arg("velocities"), nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("dof_indices") = nb::none(),
             R"doc(Set desired velocity targets for selected degrees of freedom.

The simulation approaches the targets according to the configured damping values.

Args:
    velocities: Velocity targets shaped ``(N, D)``; use rad/s for angular values and stage length units per second
        for prismatic values.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to modify, or ``None`` for all.
)doc")
        .def("get_link_masses", &Articulation::getLinkMasses, nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("link_indices") = nb::none(), nb::arg("inverse") = false,
             R"doc(Get masses or inverse masses for selected links.

Reading link masses leaves the USD stage unchanged.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    link_indices: Link indices to query, or ``None`` for all.
    inverse: Whether to return reciprocal masses.

Returns:
    Masses in kg or reciprocal masses in 1/kg, shaped ``(N, L)``.
)doc")
        .def("set_link_masses", &Articulation::setLinkMasses, nb::arg("masses"), nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("link_indices") = nb::none(),
             R"doc(Set masses for selected links.

Args:
    masses: Masses in kg shaped ``(N, L)``.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.
    link_indices: Link indices to modify, or ``None`` for all.
)doc")
        .def("get_link_enabled_gravities", &Articulation::getLinkEnabledGravities, nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("link_indices") = nb::none(),
             R"doc(Get gravity-enabled flags for selected links.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    link_indices: Link indices to query, or ``None`` for all.

Returns:
    Gravity-enabled flags shaped ``(N, L)``.
)doc")
        .def("set_link_enabled_gravities", &Articulation::setLinkEnabledGravities, nb::arg("enabled"), nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("link_indices") = nb::none(),
             R"doc(Enable or disable gravity for selected links.

Args:
    enabled: Gravity-enabled flags shaped ``(N, L)``.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.
    link_indices: Link indices to modify, or ``None`` for all.
)doc")
        .def("get_dof_positions", &Articulation::getDofPositions, nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("dof_indices") = nb::none(),
             R"doc(Get positions for selected degrees of freedom.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to query, or ``None`` for all.

Returns:
    Positions shaped ``(N, D)``, in radians for angular values and stage length units for prismatic values.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("set_dof_positions", &Articulation::setDofPositions, nb::arg("positions"), nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("dof_indices") = nb::none(),
             R"doc(Teleport selected degrees of freedom to positions.

Args:
    positions: Positions shaped ``(N, D)``, in radians for angular values and stage length units for prismatic values.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to modify, or ``None`` for all.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("get_dof_velocities", &Articulation::getDofVelocities, nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("dof_indices") = nb::none(),
             R"doc(Get velocities for selected degrees of freedom.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to query, or ``None`` for all.

Returns:
    Velocities shaped ``(N, D)``.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("set_dof_velocities", &Articulation::setDofVelocities, nb::arg("velocities"), nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("dof_indices") = nb::none(),
             R"doc(Set velocities for selected degrees of freedom.

Args:
    velocities: Velocities shaped ``(N, D)``.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to modify, or ``None`` for all.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("get_dof_efforts", &Articulation::getDofEfforts, nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("dof_indices") = nb::none(),
             R"doc(Get actuation efforts for selected degrees of freedom.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to query, or ``None`` for all.

Returns:
    Efforts shaped ``(N, D)``, in N·m for angular values and N for prismatic values.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("set_dof_efforts", &Articulation::setDofEfforts, nb::arg("efforts"), nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("dof_indices") = nb::none(),
             R"doc(Set actuation efforts for selected degrees of freedom.

Args:
    efforts: Efforts shaped ``(N, D)``, in N·m for angular values and N for prismatic values.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to modify, or ``None`` for all.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("get_dof_projected_joint_forces", &Articulation::getDofProjectedJointForces, nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("dof_indices") = nb::none(),
             R"doc(Get incoming joint forces projected onto the motion direction.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    dof_indices: Degree-of-freedom indices to query, or ``None`` for all.

Returns:
    Projected joint forces shaped ``(N, D)``.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("get_world_poses", &Articulation::getWorldPoses, nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("rotation_format") = "xyzw",
             R"doc(Get world positions and orientations for selected articulations.

The context supplies the world poses for the selected articulations.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    rotation_format: Quaternion component order, ``"xyzw"`` or ``"wxyz"``.

Returns:
    Positions shaped ``(N, 3)`` and orientations shaped ``(N, 4)``.

Raises:
    ValueError: If ``rotation_format`` is not ``"xyzw"`` or ``"wxyz"``.
)doc")
        .def("set_world_poses", &Articulation::setWorldPoses, nb::arg("positions") = nb::none(),
             nb::arg("orientations") = nb::none(), nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("rotation_format") = "xyzw",
             R"doc(Teleport selected articulations to world positions and/or orientations.

The context updates the supplied components of the world poses for the selected articulations.

Args:
    positions: Positions shaped ``(N, 3)``, or ``None`` to keep them.
    orientations: Quaternions shaped ``(N, 4)``, or ``None`` to keep them.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.
    rotation_format: Quaternion component order, ``"xyzw"`` or ``"wxyz"``.

Raises:
    ValueError: If both ``positions`` and ``orientations`` are ``None``, or if ``rotation_format`` is not
        ``"xyzw"`` or ``"wxyz"``.
)doc")
        .def("get_velocities", &Articulation::getVelocities, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get root-link linear and angular velocities.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.

Returns:
    Linear velocities and angular velocities in rad/s, both shaped ``(N, 3)``.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("set_velocities", &Articulation::setVelocities, nb::arg("linear_velocities") = nb::none(),
             nb::arg("angular_velocities") = nb::none(), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set root-link linear and/or angular velocities.

Args:
    linear_velocities: Linear velocities shaped ``(N, 3)``, or ``None`` to keep them.
    angular_velocities: Angular velocities in rad/s shaped ``(N, 3)``, or ``None`` to keep them.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.

Raises:
    ValueError: If both velocity arrays are ``None``.
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("get_link_world_poses", &Articulation::getLinkWorldPoses, nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("link_indices") = nb::none(), nb::arg("rotation_format") = "xyzw",
             R"doc(Get world positions and orientations for selected links.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    link_indices: Link indices to query, or ``None`` for all.
    rotation_format: Quaternion component order, ``"xyzw"`` or ``"wxyz"``.

Returns:
    Positions shaped ``(N, L, 3)`` and orientations shaped ``(N, L, 4)``.

Raises:
    ValueError: If ``rotation_format`` is not ``"xyzw"`` or ``"wxyz"``.
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("get_link_incoming_joint_forces", &Articulation::getLinkIncomingJointForces, nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("link_indices") = nb::none(),
             R"doc(Get the forces and torques transmitted through each link's incoming joint.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    link_indices: Link indices to query, or ``None`` for all.

Returns:
    Forces and torques, both shaped ``(N, L, 3)``.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("get_link_coms", &Articulation::getLinkComs, nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("link_indices") = nb::none(),
             R"doc(Get link centers of mass in their local frames.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    link_indices: Link indices to query, or ``None`` for all.

Returns:
    Positions shaped ``(N, L, 3)`` and ``xyzw`` orientations shaped ``(N, L, 4)``.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("set_link_coms", &Articulation::setLinkComs, nb::arg("positions") = nb::none(),
             nb::arg("orientations") = nb::none(), nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("link_indices") = nb::none(),
             R"doc(Set link centers of mass in their local frames.

Args:
    positions: Positions shaped ``(N, L, 3)``, or ``None`` to keep them.
    orientations: ``xyzw`` orientations shaped ``(N, L, 4)``, or ``None`` to keep them.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.
    link_indices: Link indices to modify, or ``None`` for all.

Raises:
    ValueError: If both ``positions`` and ``orientations`` are ``None``.
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("get_link_inertias", &Articulation::getLinkInertias, nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("link_indices") = nb::none(), nb::arg("inverse") = false,
             R"doc(Get link inertia tensors in their center-of-mass frames.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    link_indices: Link indices to query, or ``None`` for all.
    inverse: Whether to return inverse inertia tensors.

Returns:
    Flattened row-major 3x3 tensors shaped ``(N, L, 9)``.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("set_link_inertias", &Articulation::setLinkInertias, nb::arg("inertias"), nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("link_indices") = nb::none(),
             R"doc(Set link inertia tensors in their center-of-mass frames.

Args:
    inertias: Flattened row-major 3x3 tensors shaped ``(N, L, 9)``.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.
    link_indices: Link indices to modify, or ``None`` for all.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("get_jacobian_matrices", &Articulation::getJacobianMatrices, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get Jacobian matrices for selected articulations.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.

Returns:
    Matrices shaped ``(N,) + jacobian_matrix_shape``.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("get_mass_matrices", &Articulation::getMassMatrices, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get generalized mass matrices for selected articulations.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.

Returns:
    Matrices shaped ``(N,) + mass_matrix_shape``.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("get_dof_coriolis_and_centrifugal_compensation_forces",
             &Articulation::getDofCoriolisAndCentrifugalCompensationForces, nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("dof_indices") = nb::none(),
             R"doc(Get the forces that counteract Coriolis and centrifugal forces.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    dof_indices: Generalized-coordinate indices to query, or ``None`` for all.

Returns:
    Forces shaped ``(N, D)`` for a fixed base, or ``(N, D + 6)`` for a floating base.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("get_dof_gravity_compensation_forces", &Articulation::getDofGravityCompensationForces, nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("dof_indices") = nb::none(),
             R"doc(Get the forces that counteract gravity.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    dof_indices: Generalized-coordinate indices to query, or ``None`` for all.

Returns:
    Forces shaped ``(N, D)`` for a fixed base, or ``(N, D + 6)`` for a floating base.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("get_fixed_tendon_stiffnesses", &Articulation::getFixedTendonStiffnesses, nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("tendon_indices") = nb::none(),
             R"doc(Get stiffnesses for selected fixed tendons.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    tendon_indices: Fixed tendon indices to query, or ``None`` for all.

Returns:
    Stiffnesses shaped ``(N, T)``.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("get_fixed_tendon_dampings", &Articulation::getFixedTendonDampings, nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("tendon_indices") = nb::none(),
             R"doc(Get dampings for selected fixed tendons.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    tendon_indices: Fixed tendon indices to query, or ``None`` for all.

Returns:
    Dampings shaped ``(N, T)``.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("get_fixed_tendon_limit_stiffnesses", &Articulation::getFixedTendonLimitStiffnesses, nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("tendon_indices") = nb::none(),
             R"doc(Get limit stiffnesses for selected fixed tendons.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    tendon_indices: Fixed tendon indices to query, or ``None`` for all.

Returns:
    Limit stiffnesses shaped ``(N, T)``.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("get_fixed_tendon_limits", &Articulation::getFixedTendonLimits, nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("tendon_indices") = nb::none(),
             R"doc(Get length limits for selected fixed tendons.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    tendon_indices: Fixed tendon indices to query, or ``None`` for all.

Returns:
    Lower and upper limits, both shaped ``(N, T)``.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("get_fixed_tendon_rest_lengths", &Articulation::getFixedTendonRestLengths, nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("tendon_indices") = nb::none(),
             R"doc(Get rest lengths for selected fixed tendons.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    tendon_indices: Fixed tendon indices to query, or ``None`` for all.

Returns:
    Rest lengths shaped ``(N, T)``.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("get_fixed_tendon_offsets", &Articulation::getFixedTendonOffsets, nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("tendon_indices") = nb::none(),
             R"doc(Get length offsets for selected fixed tendons.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.
    tendon_indices: Fixed tendon indices to query, or ``None`` for all.

Returns:
    Offsets shaped ``(N, T)``.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("set_fixed_tendon_properties", &Articulation::setFixedTendonProperties, nb::kw_only(),
             nb::arg("stiffnesses") = nb::none(), nb::arg("dampings") = nb::none(),
             nb::arg("limit_stiffnesses") = nb::none(), nb::arg("lower_limits") = nb::none(),
             nb::arg("upper_limits") = nb::none(), nb::arg("rest_lengths") = nb::none(),
             nb::arg("offsets") = nb::none(), nb::arg("indices") = nb::none(), nb::arg("tendon_indices") = nb::none(),
             R"doc(Set properties for selected fixed tendons.

At least one property must be given; the others are kept.

Args:
    stiffnesses: Stiffnesses shaped ``(N, T)``.
    dampings: Dampings shaped ``(N, T)``.
    limit_stiffnesses: Limit stiffnesses shaped ``(N, T)``.
    lower_limits: Lower length limits shaped ``(N, T)``.
    upper_limits: Upper length limits shaped ``(N, T)``.
    rest_lengths: Rest lengths shaped ``(N, T)``.
    offsets: Length offsets shaped ``(N, T)``.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.
    tendon_indices: Fixed tendon indices to modify, or ``None`` for all.

Raises:
    ValueError: If every property is ``None``.
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("get_solver_iteration_counts", &Articulation::getSolverIterationCounts, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get PhysX solver iteration counts for selected articulations.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.

Returns:
    Position and velocity iteration counts, each shaped ``(N, 1)``.
)doc")
        .def("set_solver_iteration_counts", &Articulation::setSolverIterationCounts,
             nb::arg("position_counts") = nb::none(), nb::arg("velocity_counts") = nb::none(), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Set PhysX solver iteration counts for selected articulations.

Provide at least one count array. Higher counts can improve accuracy at a performance cost.

Args:
    position_counts: Position iteration counts shaped ``(N, 1)``, or ``None`` to preserve them.
    velocity_counts: Velocity iteration counts shaped ``(N, 1)``, or ``None`` to preserve them.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.

Raises:
    ValueError: If both count arrays are ``None``.
)doc")
        .def("get_stabilization_thresholds", &Articulation::getStabilizationThresholds, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get stabilization thresholds for selected articulations.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.

Returns:
    Energy thresholds below which PhysX applies position-based stabilization, shaped ``(N, 1)``.
)doc")
        .def("set_stabilization_thresholds", &Articulation::setStabilizationThresholds, nb::arg("thresholds"),
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set stabilization thresholds for selected articulations.

Args:
    thresholds: Energy thresholds below which PhysX applies position-based stabilization, shaped ``(N, 1)``.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.
)doc")
        .def("get_enabled_self_collisions", &Articulation::getEnabledSelfCollisions, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get self-collision-enabled flags for selected articulations.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.

Returns:
    Self-collision-enabled flags shaped ``(N, 1)``.
)doc")
        .def("set_enabled_self_collisions", &Articulation::setEnabledSelfCollisions, nb::arg("enabled"), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Enable or disable self-collision for selected articulations.

Args:
    enabled: Self-collision-enabled flags shaped ``(N, 1)``.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.
)doc")
        .def("get_sleep_thresholds", &Articulation::getSleepThresholds, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get sleep thresholds for selected articulations.

Args:
    indices: Wrapped-articulation indices to query, or ``None`` for all.

Returns:
    Kinetic-energy-per-mass thresholds below which the solver puts articulations to sleep, shaped ``(N, 1)``.
)doc")
        .def("set_sleep_thresholds", &Articulation::setSleepThresholds, nb::arg("thresholds"), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Set sleep thresholds for selected articulations.

Args:
    thresholds: Kinetic-energy-per-mass thresholds below which the solver puts articulations to sleep, shaped
        ``(N, 1)``.
    indices: Wrapped-articulation indices to modify, or ``None`` for all.
)doc");
}

void bindColliderBody(nb::module_& m)
{
    // ColliderBody.hpp
    nb::class_<ColliderBody, Xform> colliderBody(m, "ColliderBody",
                                                 R"doc(Wrap one or more USD collider bodies.

Resolve paths against the context and provide batched collision-property access, without modifying the
wrapped prims on construction. Use :meth:`apply` to apply the collision APIs. Omitted selection arrays address every
wrapped prim.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
)doc");
    bindings::bindAbstractDefine(colliderBody, g_kApplyInstead);
    colliderBody
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("apply", &ColliderBody::apply, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("approximations") = nb::none(),
                    R"doc(Apply the collision APIs to existing prims, optionally initialize them, and wrap them.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.
    approximations: Collision approximation name or per-prim names, or ``None`` to preserve authored values.

Returns:
    A wrapper over the collider bodies.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
    StatusError: If the context cannot apply the collision APIs or write the approximations, including when
        ``approximations`` is a list (an empty one included) whose length is neither one nor the number of prims. The
        collision APIs are already applied when the approximations write fails.
)doc")
        .def_static("are_of_type", &ColliderBody::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether paths resolve to transformable prims with the collision API.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, allocated on the CPU.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
)doc")
        .def("apply_collision_apis", &ColliderBody::applyCollisionApis, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Apply the collision schemas to selected prims.

The applied schemas are ``PhysicsCollisionAPI``, ``PhysicsMeshCollisionAPI`` and ``PhysxCollisionAPI``.

Args:
    indices: Wrapped-prim indices to modify, or ``None`` for all.
)doc")
        .def("remove_collision_apis", &ColliderBody::removeCollisionApis, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Remove the collision, collision-approximation and cooked-data schemas from selected prims.

The removed schemas are ``PhysicsCollisionAPI``, ``PhysicsMeshCollisionAPI``, ``PhysxCollisionAPI``,
``PhysxConvexHullCollisionAPI``, ``PhysxConvexDecompositionCollisionAPI``,
``PhysxTriangleMeshSimplificationCollisionAPI``, ``PhysxTriangleMeshCollisionAPI``, ``PhysxSphereFillCollisionAPI``,
``PhysxSDFMeshCollisionAPI``, and the ``convexHull``, ``convexDecomposition`` and ``triangleMesh`` instances of
``PhysxCookedDataAPI``.

Args:
    indices: Wrapped-prim indices to modify, or ``None`` for all.
)doc")
        .def("set_offsets", &ColliderBody::setOffsets, nb::arg("contact_offsets") = nb::none(),
             nb::arg("rest_offsets") = nb::none(), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set contact and/or rest offsets for selected collider bodies.

Provide at least one offset array. Apply ``PhysxCollisionAPI`` to the selected prims that lack it. Pass contact
offsets that are positive and greater than the corresponding rest offsets; the values are not checked.

Args:
    contact_offsets: Contact offsets in stage units shaped ``(N, 1)``, or ``None`` to preserve them.
    rest_offsets: Rest offsets in stage units shaped ``(N, 1)``, or ``None`` to preserve them.
    indices: Wrapped-prim indices to modify, or ``None`` for all.

Raises:
    ValueError: If both offset arrays are ``None``.
)doc")
        .def("get_offsets", &ColliderBody::getOffsets, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get contact and rest offsets for selected collider bodies.

This applies ``PhysxCollisionAPI`` to the selected prims that lack it.

Args:
    indices: Wrapped-prim indices to query, or ``None`` for all.

Returns:
    Contact and rest offsets in stage units, each shaped ``(N, 1)``.
)doc")
        .def("set_torsional_patch_radii", &ColliderBody::setTorsionalPatchRadii, nb::arg("radii"), nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("minimum") = false,
             R"doc(Set torsional friction patch radii for selected collider bodies.

Args:
    radii: Patch radii in stage units shaped ``(N, 1)``.
    indices: Wrapped-prim indices to modify, or ``None`` for all.
    minimum: Whether to set minimum rather than standard patch radii.
)doc")
        .def("get_torsional_patch_radii", &ColliderBody::getTorsionalPatchRadii, nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("minimum") = false,
             R"doc(Get torsional friction patch radii for selected collider bodies.

This applies ``PhysxCollisionAPI`` to the selected prims that lack it.

Args:
    indices: Wrapped-prim indices to query, or ``None`` for all.
    minimum: Whether to get minimum rather than standard patch radii.

Returns:
    Patch radii in stage units shaped ``(N, 1)``.
)doc")
        .def("set_collision_approximations", &ColliderBody::setCollisionApproximations, nb::arg("approximations"),
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set collision geometry approximations for selected prims.

Args:
    approximations: One approximation name for all selected prims, or one name per prim.
    indices: Wrapped-prim indices to modify, or ``None`` for all.

Raises:
    StatusError: If ``approximations`` is a list (an empty one included) whose length is neither one nor the number
        of selected prims. ``PhysicsMeshCollisionAPI`` is already applied to the selected prims when this is raised.
)doc")
        .def("get_collision_approximations", &ColliderBody::getCollisionApproximations, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get collision geometry approximations for selected prims.

This applies ``PhysicsMeshCollisionAPI`` to the selected prims that lack it.

Args:
    indices: Wrapped-prim indices to query, or ``None`` for all.

Returns:
    Approximation names in selected-prim order.
)doc")
        .def("set_enabled_collisions", &ColliderBody::setEnabledCollisions, nb::arg("enabled"), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Enable or disable collision for selected prims.

A ``True`` flag applies ``PhysicsCollisionAPI``, ``PhysicsMeshCollisionAPI`` and ``PhysxCollisionAPI``, so it
turns a prim without them into a collider. A ``False`` flag skips prims without ``PhysicsCollisionAPI``.

Args:
    enabled: Collision-enabled flags shaped ``(N, 1)``.
    indices: Wrapped-prim indices to modify, or ``None`` for all.
)doc")
        .def("get_enabled_collisions", &ColliderBody::getEnabledCollisions, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get collision-enabled flags for selected prims.

Prims without ``PhysicsCollisionAPI`` report ``False``.

Args:
    indices: Wrapped-prim indices to query, or ``None`` for all.

Returns:
    Collision-enabled flags shaped ``(N, 1)``.
)doc");
}

void bindDeformableBody(nb::module_& m)
{
    // DeformableBody.hpp
    nb::class_<DeformableBody, Xform> deformableBody(m, "DeformableBody",
                                                     R"doc(Common base of the surface and volume deformable body wrappers.

Construct a :class:`SurfaceDeformableBody` or a :class:`VolumeDeformableBody`; this class cannot be instantiated.

A wrapped prim is either the simulation mesh itself (a ``Mesh`` for a surface body, a ``TetMesh`` for a volume body),
or the root of an auto-deformable hierarchy (an ``Imageable`` that is not a ``Gprim``) whose simulation and collision
meshes the physics engine generates from a cooking source mesh.

The context supplies each field. For example, a physics context can supply simulated node positions, velocities and
element indices. Mesh paths and node counts use the mesh hierarchy supplied by the context. An unavailable field
raises ``StatusError``.
)doc");
    bindings::bindAbstractDefine(deformableBody, g_kApplyInstead);
    deformableBody
        .def("get_simulation_mesh_paths", &DeformableBody::getSimulationMeshPaths, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get the simulation mesh paths of selected prims.

The simulation mesh is the wrapped prim itself, or the descendant of an auto-deformable hierarchy that has the
deformable simulation API applied.

Args:
    indices: Wrapped-prim indices to query, or ``None`` for all.

Returns:
    One simulation mesh path per selected prim.

Raises:
    RuntimeError: If the simulation mesh of an auto-deformable hierarchy is not found.
)doc")
        .def("get_collision_mesh_paths", &DeformableBody::getCollisionMeshPaths, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get the collision mesh paths of selected prims.

The collision mesh is the simulation mesh, except for an auto-deformable volume hierarchy, whose collision mesh is the
descendant ``TetMesh`` that has the collision API applied.

Args:
    indices: Wrapped-prim indices to query, or ``None`` for all.

Returns:
    One collision mesh path per selected prim.

Raises:
    RuntimeError: If a mesh of an auto-deformable hierarchy is not found.
)doc")
        .def_prop_ro("num_nodes_per_element", &DeformableBody::numNodesPerElement,
                     R"doc(Get the node count per element.

Elements are triangles (3 nodes) for surface bodies and tetrahedra (4 nodes) for volume bodies.
)doc")
        .def_prop_ro("num_nodes_per_body", &DeformableBody::numNodesPerBody,
                     R"doc(Get the maximum (simulation mesh, collision mesh) node counts over the wrapped prims.

The rest mesh shares the topology of the simulation mesh.

Raises:
    RuntimeError: If a mesh is not found, or the meshes of an auto-deformable hierarchy are not cooked yet.
)doc")
        .def_prop_ro("num_elements_per_body", &DeformableBody::numElementsPerBody,
                     R"doc(Get the maximum (simulation mesh, collision mesh) element counts over the wrapped prims.

Elements are triangles for surface and tetrahedra for volume bodies. The rest mesh shares the topology of the
simulation mesh.

Raises:
    RuntimeError: If a mesh is not found, or the meshes of an auto-deformable hierarchy are not cooked yet.
)doc")
        .def("get_element_indices", &DeformableBody::getElementIndices, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the element indices of the simulation mesh, which the rest mesh shares.

Args:
    indices: Wrapped-prim indices to query, or ``None`` for all.

Returns:
    Node indices of each element shaped ``(N, num_elements_per_body, num_nodes_per_element)``.
)doc")
        .def("get_nodal_positions", &DeformableBody::getNodalPositions, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the nodal positions of the simulation mesh.

Args:
    indices: Wrapped-prim indices to query, or ``None`` for all.

Returns:
    World-frame positions shaped ``(N, num_nodes_per_body, 3)``.
)doc")
        .def("set_nodal_positions", &DeformableBody::setNodalPositions, nb::arg("positions"), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Set the nodal positions of the simulation mesh.

Args:
    positions: World-frame positions shaped ``(N, num_nodes_per_body, 3)``. A smaller shape is broadcast.
    indices: Wrapped-prim indices to modify, or ``None`` for all.
)doc")
        .def("get_rest_nodal_positions", &DeformableBody::getRestNodalPositions, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get the nodal positions of the rest mesh.

Args:
    indices: Wrapped-prim indices to query, or ``None`` for all.

Returns:
    Rest positions shaped ``(N, num_nodes_per_body, 3)``.
)doc")
        .def("get_nodal_velocities", &DeformableBody::getNodalVelocities, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the nodal velocities of the simulation mesh.

Args:
    indices: Wrapped-prim indices to query, or ``None`` for all.

Returns:
    World-frame velocities shaped ``(N, num_nodes_per_body, 3)``.
)doc")
        .def("set_nodal_velocities", &DeformableBody::setNodalVelocities, nb::arg("velocities"), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Set the nodal velocities of the simulation mesh.

Args:
    velocities: World-frame velocities shaped ``(N, num_nodes_per_body, 3)``. A smaller shape is broadcast.
    indices: Wrapped-prim indices to modify, or ``None`` for all.
)doc");
}

void bindSurfaceDeformableBody(nb::module_& m)
{
    // SurfaceDeformableBody.hpp
    nb::class_<SurfaceDeformableBody, DeformableBody> surfaceDeformableBody(
        m, "SurfaceDeformableBody", R"doc(Wrap one or more USD surface deformable bodies (cloth, shells).

Resolve paths against the context without modifying the wrapped prims. Use :meth:`apply` to set up the deformable body
schemas. A surface deformable body is simulated by a triangle ``Mesh``: the wrapped prim itself, or the simulation mesh
of an auto-deformable hierarchy rooted at it.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
)doc");
    // Bound on each concrete class, so the message names the class that 'define' was called on.
    bindings::bindAbstractDefine(surfaceDeformableBody, g_kApplyInstead);
    surfaceDeformableBody
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("apply", &SurfaceDeformableBody::apply, nb::arg("context"), nb::arg("paths"),
                    R"doc(Set up existing prims as surface deformable bodies and wrap them.

A triangle ``Mesh`` is set up as its own simulation mesh. An ``Imageable`` that is not a ``Gprim``, such as an
``Xform``, becomes the root of an auto-deformable hierarchy whose simulation mesh the physics engine generates from its
first descendant ``Mesh``. Prims that already are surface deformable bodies are left unchanged. All prims are validated
before any is modified.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Returns:
    A wrapper over the surface deformable bodies.

Raises:
    ValueError: If a prim cannot be a surface deformable body, such as a ``Mesh`` with non-triangular faces, a
        ``TetMesh``, a prim nested in or containing another rigid or deformable body, or a prim wrapped more than once.
    RuntimeError: If a path does not resolve to an existing prim, a hierarchy has no descendant ``Mesh``, or a prim has
        the deformable body API but not this layout.
)doc")
        .def_static("are_of_type", &SurfaceDeformableBody::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether paths resolve to surface deformable bodies.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, allocated on the CPU.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
)doc");
}

void bindVolumeDeformableBody(nb::module_& m)
{
    // VolumeDeformableBody.hpp
    nb::class_<VolumeDeformableBody, DeformableBody> volumeDeformableBody(
        m, "VolumeDeformableBody", R"doc(Wrap one or more USD volume deformable bodies (soft solids).

Resolve paths against the context without modifying the wrapped prims. Use :meth:`apply` to set up the deformable body
schemas. A volume deformable body is simulated by a ``TetMesh``: the wrapped prim itself, or the simulation mesh of an
auto-deformable hierarchy rooted at it.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
)doc");
    bindings::bindAbstractDefine(volumeDeformableBody, g_kApplyInstead);
    volumeDeformableBody
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("apply", &VolumeDeformableBody::apply, nb::arg("context"), nb::arg("paths"),
                    R"doc(Set up existing prims as volume deformable bodies and wrap them.

A ``TetMesh`` is set up as its own simulation and collision mesh, and its surface faces are computed. An ``Imageable``
that is not a ``Gprim``, such as an ``Xform``, becomes the root of an auto-deformable hierarchy whose hexahedral
simulation mesh and collision mesh the physics engine generates from its first descendant ``Mesh``. Prims that already
are volume deformable bodies are left unchanged. All prims are validated before any is modified.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Returns:
    A wrapper over the volume deformable bodies.

Raises:
    ValueError: If a prim cannot be a volume deformable body, such as a ``Mesh``, a prim nested in or containing
        another rigid or deformable body, or a prim wrapped more than once.
    RuntimeError: If a path does not resolve to an existing prim, a hierarchy has no descendant ``Mesh``, or a prim has
        the deformable body API but not this layout.
)doc")
        .def_static("are_of_type", &VolumeDeformableBody::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether paths resolve to volume deformable bodies.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, allocated on the CPU.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
)doc")
        .def("get_collision_element_indices", &VolumeDeformableBody::getCollisionElementIndices, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get the element indices of the collision mesh.

Args:
    indices: Wrapped-prim indices to query, or ``None`` for all.

Returns:
    Node indices of each collision tetrahedron shaped ``(N, num_collision_elements_per_body, 4)``.
)doc")
        .def("get_nodal_kinematic_position_targets", &VolumeDeformableBody::getNodalKinematicPositionTargets,
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the nodal kinematic position targets of the simulation mesh.

A kinematic node follows its target position; a dynamic node is moved by the solver.

Args:
    indices: Wrapped-prim indices to query, or ``None`` for all.

Returns:
    Target positions shaped ``(N, num_nodes_per_body, 3)`` and kinematic flags (``True`` for kinematic, ``False`` for
    dynamic nodes) shaped ``(N, num_nodes_per_body, 1)``.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("set_nodal_kinematic_position_targets", &VolumeDeformableBody::setNodalKinematicPositionTargets,
             nb::arg("positions") = nb::none(), nb::arg("enabled") = nb::none(), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Set the nodal kinematic position targets of the simulation mesh.

Provide at least one of positions or enabled; the other keeps its current values.

Args:
    positions: Target positions shaped ``(N, num_nodes_per_body, 3)``, or ``None``. A smaller shape is broadcast.
    enabled: Kinematic flags (``True`` for kinematic, ``False`` for dynamic nodes) shaped
        ``(N, num_nodes_per_body, 1)``, or ``None``. A smaller shape is broadcast.
    indices: Wrapped-prim indices to modify, or ``None`` for all.

Raises:
    ValueError: If both positions and enabled are ``None``.
    StatusError: If the context cannot supply the requested field.
)doc");
}

void bindRigidBody(nb::module_& m)
{
    // RigidBody.hpp
    nb::class_<RigidBody, Xform> rigidBody(m, "RigidBody",
                                           R"doc(Wrap one or more USD rigid bodies.

Resolve paths against the context and provide batched rigid-body-property access, without modifying the
wrapped prims on construction. Use :meth:`apply` to apply the rigid-body and mass APIs. Omitted selection arrays
address every wrapped prim.

The context supplies each requested field. Live contexts can provide simulated poses, velocities, forces and
accelerations. A USD context provides the authored rigid-body properties.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
)doc");
    bindings::bindAbstractDefine(rigidBody, g_kApplyInstead);
    rigidBody
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("apply", &RigidBody::apply, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("masses") = nb::none(), nb::arg("densities") = nb::none(),
                    R"doc(Apply the rigid-body and mass APIs to existing prims and wrap them.

Apply ``PhysicsMassAPI``, ``PhysicsRigidBodyAPI`` and ``PhysxRigidBodyAPI``, then write ``masses`` and ``densities``
when they are given.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.
    masses: Initial masses in kg shaped ``(N, 1)``, or ``None`` to preserve authored values.
    densities: Initial densities in kg/m^3 shaped ``(N, 1)``, or ``None`` to preserve authored values.

Returns:
    A wrapper over the rigid bodies.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
    StatusError: If the context cannot apply the schemas or write the masses or densities.
)doc")
        .def_static("are_of_type", &RigidBody::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether paths resolve to transformable prims with the rigid-body API.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, allocated on the CPU.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
)doc")
        .def("apply_physics_apis", &RigidBody::applyPhysicsApis, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Apply the ``PhysicsMassAPI``, ``PhysicsRigidBodyAPI`` and ``PhysxRigidBodyAPI`` schemas to prims.

Args:
    indices: Wrapped-prim indices to modify, or ``None`` for all.
)doc")
        .def("remove_physics_apis", &RigidBody::removePhysicsApis, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Remove the ``PhysicsRigidBodyAPI`` and ``PhysxRigidBodyAPI`` schemas from selected prims.

``PhysicsMassAPI`` stays applied, so mass and density opinions are kept.

Args:
    indices: Wrapped-prim indices to modify, or ``None`` for all.
)doc")
        .def_prop_ro("num_shapes", &RigidBody::numShapes,
                     R"doc(Get the collision shape count per rigid body.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("get_world_poses", &RigidBody::getWorldPoses, nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("rotation_format") = "xyzw",
             R"doc(Get world positions and orientations for selected rigid bodies.

The context supplies the world poses for the selected bodies.

Args:
    indices: Wrapped-prim indices to query, or ``None`` for all.
    rotation_format: Quaternion component order, ``"xyzw"`` or ``"wxyz"``.

Returns:
    Positions shaped ``(N, 3)`` and orientations shaped ``(N, 4)``.

Raises:
    ValueError: If ``rotation_format`` is not ``"xyzw"`` or ``"wxyz"``.
)doc")
        .def("set_world_poses", &RigidBody::setWorldPoses, nb::arg("positions") = nb::none(),
             nb::arg("orientations") = nb::none(), nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("rotation_format") = "xyzw",
             R"doc(Teleport selected rigid bodies to world positions and/or orientations.

The context updates the supplied components of the world poses for the selected bodies.

Args:
    positions: Positions shaped ``(N, 3)``, or ``None`` to keep them.
    orientations: Quaternions shaped ``(N, 4)``, or ``None`` to keep them.
    indices: Wrapped-prim indices to modify, or ``None`` for all.
    rotation_format: Quaternion component order, ``"xyzw"`` or ``"wxyz"``.

Raises:
    ValueError: If both ``positions`` and ``orientations`` are ``None``, or if ``rotation_format`` is not
        ``"xyzw"`` or ``"wxyz"``.
)doc")
        .def("apply_forces", &RigidBody::applyForces, nb::arg("forces"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Apply world-frame forces at the centers of mass for the next step.

Forces written before one step add up, except on PhysX Direct GPU scenes, where the last write for each prim wins.
During a run, through a local or remote context, a later write for the same prims, in the same order, with values of
the same dtype, replaces the pending one, unless a write that enables or disables a body's simulation was filed in
between.

Args:
    forces: Forces shaped ``(N, 3)``.
    indices: Wrapped-prim indices to modify, or ``None`` for all.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("apply_forces_and_torques_at_positions", &RigidBody::applyForcesAndTorquesAtPositions,
             nb::arg("forces") = nb::none(), nb::arg("torques") = nb::none(), nb::arg("positions") = nb::none(),
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Apply world-frame forces and torques at world positions for the next step.

Provide at least one of forces or torques; undefined components are zero. Forces written before one step add up,
except on PhysX Direct GPU scenes, where the last write for each prim wins. During a run, through a local or remote
context, a later write for the same prims, in the same order, with values of the same dtype, replaces the pending one,
unless a write that enables or disables a body's simulation was filed in between.

Args:
    forces: Forces shaped ``(N, 3)``, or ``None``.
    torques: Torques shaped ``(N, 3)``, or ``None``.
    positions: Application positions shaped ``(N, 3)``, or ``None`` for the origin.
    indices: Wrapped-prim indices to modify, or ``None`` for all.

Raises:
    ValueError: If both ``forces`` and ``torques`` are ``None``.
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("get_inertias", &RigidBody::getInertias, nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("inverse") = false,
             R"doc(Get inertia tensors in the center-of-mass frames.

Args:
    indices: Wrapped-prim indices to query, or ``None`` for all.
    inverse: Whether to return inverse inertia tensors.

Returns:
    Flattened row-major 3x3 tensors shaped ``(N, 9)``.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("set_inertias", &RigidBody::setInertias, nb::arg("inertias"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set inertia tensors in the center-of-mass frames.

Args:
    inertias: Flattened row-major 3x3 tensors shaped ``(N, 9)``.
    indices: Wrapped-prim indices to modify, or ``None`` for all.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("get_coms", &RigidBody::getComs, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get centers of mass in the local frames.

Args:
    indices: Wrapped-prim indices to query, or ``None`` for all.

Returns:
    Positions shaped ``(N, 3)`` and ``xyzw`` orientations shaped ``(N, 4)``.

Raises:
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("set_coms", &RigidBody::setComs, nb::arg("positions") = nb::none(), nb::arg("orientations") = nb::none(),
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set centers of mass in the local frames.

Args:
    positions: Positions shaped ``(N, 3)``, or ``None`` to keep them.
    orientations: ``xyzw`` orientations shaped ``(N, 4)``, or ``None`` to keep them.
    indices: Wrapped-prim indices to modify, or ``None`` for all.

Raises:
    ValueError: If both ``positions`` and ``orientations`` are ``None``.
    StatusError: If the context cannot supply the requested field.
)doc")
        .def("set_velocities", &RigidBody::setVelocities, nb::arg("linear_velocities") = nb::none(),
             nb::arg("angular_velocities") = nb::none(), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set linear and/or angular velocities for selected rigid bodies.

Provide at least one velocity array.

Args:
    linear_velocities: Linear velocities in stage length units per second shaped ``(N, 3)``, or ``None`` to
        preserve them.
    angular_velocities: Angular velocities in rad/s shaped ``(N, 3)``, or ``None`` to preserve them.
    indices: Wrapped-prim indices to modify, or ``None`` for all.

Raises:
    ValueError: If both velocity arrays are ``None``.
)doc")
        .def("get_velocities", &RigidBody::getVelocities, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get linear and angular velocities for selected rigid bodies.

Args:
    indices: Wrapped-prim indices to query, or ``None`` for all.

Returns:
    Linear velocities in stage length units per second and angular velocities in rad/s, each shaped ``(N, 3)``.
)doc")
        .def("get_accelerations", &RigidBody::getAccelerations, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get linear and angular accelerations for selected rigid bodies.

The accelerations are the engine's, in the world frame, and include gravity: a body in free fall reports gravity.
ovphysx reports them; Newton does only with the MuJoCo-Warp solver.

Args:
    indices: Wrapped-prim indices to query, or ``None`` for all.

Returns:
    Linear accelerations in m/s^2 and angular accelerations in rad/s^2, each shaped ``(N, 3)``.

Raises:
    StatusError: If the context cannot supply accelerations.

Example:

.. code-block:: python

    linear, angular = rigid_body.get_accelerations(indices=[0])
)doc")
        .def("get_masses", &RigidBody::getMasses, nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("inverse") = false,
             R"doc(Get masses or inverse masses for selected rigid bodies.

A USD stage reports 0 (1e8 as an inverse) for a prim without an authored mass and leaves its schemas unchanged.

Args:
    indices: Wrapped-prim indices to query, or ``None`` for all.
    inverse: Whether to return reciprocal masses.

Returns:
    Masses in kg or reciprocal masses in 1/kg, shaped ``(N, 1)``.
)doc")
        .def("set_masses", &RigidBody::setMasses, nb::arg("masses"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set masses for selected rigid bodies.

On a USD stage, this applies ``PhysicsMassAPI`` to the selected prims that lack it.

Args:
    masses: Masses in kg shaped ``(N, 1)``.
    indices: Wrapped-prim indices to modify, or ``None`` for all.
)doc")
        .def("get_densities", &RigidBody::getDensities, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get densities for selected rigid bodies.

A USD stage reports 0 for a prim without an authored density and leaves its schemas unchanged.

Args:
    indices: Wrapped-prim indices to query, or ``None`` for all.

Returns:
    Densities in kg/m^3 shaped ``(N, 1)``.
)doc")
        .def("set_densities", &RigidBody::setDensities, nb::arg("densities"), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Set densities for selected rigid bodies.

On a standalone USD stage, this applies ``PhysicsMassAPI`` to selected prims that lack it. No physics engine serves
densities: an engine reads the stage's density when it creates the body. Before the simulation starts, while it is
paused, or from inside a participant, this writes the stage and leaves the simulated mass unchanged. While it runs, a
local context refuses the call from outside a participant. Use :py:meth:`set_masses` to change the simulated mass.

Raises:
    StatusError: If the context refuses the write, such as a local context outside a participant while the simulation
        runs.

Args:
    densities: Densities in kg/m^3 shaped ``(N, 1)``.
    indices: Wrapped-prim indices to modify, or ``None`` for all.
)doc")
        .def("get_sleep_thresholds", &RigidBody::getSleepThresholds, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get sleep thresholds for selected rigid bodies.

Args:
    indices: Wrapped-prim indices to query, or ``None`` for all.

Returns:
    Kinetic-energy-per-mass thresholds below which the solver puts bodies to sleep, shaped ``(N, 1)``.
)doc")
        .def("set_sleep_thresholds", &RigidBody::setSleepThresholds, nb::arg("thresholds"), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Set sleep thresholds for selected rigid bodies.

Args:
    thresholds: Kinetic-energy-per-mass thresholds below which the solver puts bodies to sleep, shaped ``(N, 1)``.
    indices: Wrapped-prim indices to modify, or ``None`` for all.
)doc")
        .def("set_enabled_rigid_bodies", &RigidBody::setEnabledRigidBodies, nb::arg("enabled"), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Enable or freeze selected rigid bodies.

Disabled bodies remain in collision detection but are not moved by the physics solver.

Args:
    enabled: Rigid-body-dynamics-enabled flags shaped ``(N, 1)``.
    indices: Wrapped-prim indices to modify, or ``None`` for all.
)doc")
        .def("get_enabled_rigid_bodies", &RigidBody::getEnabledRigidBodies, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get rigid-body-dynamics-enabled flags for selected prims.

Args:
    indices: Wrapped-prim indices to query, or ``None`` for all.

Returns:
    Rigid-body-dynamics-enabled flags shaped ``(N, 1)``.
)doc")
        .def("set_enabled_gravities", &RigidBody::setEnabledGravities, nb::arg("enabled"), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Enable or disable gravity for selected rigid bodies.

Args:
    enabled: Gravity-enabled flags shaped ``(N, 1)``.
    indices: Wrapped-prim indices to modify, or ``None`` for all.
)doc")
        .def("get_enabled_gravities", &RigidBody::getEnabledGravities, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get gravity-enabled flags for selected rigid bodies.

Args:
    indices: Wrapped-prim indices to query, or ``None`` for all.

Returns:
    Gravity-enabled flags shaped ``(N, 1)``.
)doc");

    // RigidContact.hpp
    nb::class_<RawContactData>(m, "RawContactData",
                               R"doc(Contact records of the bodies of a ``RigidContact``.

The record arrays hold one row per contact record and are shared by all bodies. The records of body ``i`` are the rows
``[start_indices[i], start_indices[i] + counts[i])``. The engine keeps at most ``capacity`` records, its default
capacity: records past it are dropped, and ``counts`` and ``start_indices`` describe only the records that were kept,
so a range never leaves the arrays. A read that fills the arrays may therefore have dropped contacts.

Every engine reports the records in one convention: a force is not negative, a normal is along the force that the other
body exerts on this one (so ``force * normal`` is the normal force on the body, which summed over a body's records is
its net contact force when there is no friction), and a separation
is negative for a penetration. Forces are not scaled by the physics step. ``counts`` and ``start_indices`` are ``int32``
and ``other_actor_ids`` is ``int64`` on PhysX, and ``uint32`` and ``uint64`` on Newton. An other-actor identifier is
engine-defined: it is not stable across engines, and there is no lookup from it to a path.

Attributes:
    forces: Contact forces, shape ``(C, 1)``.
    points: Contact points in world coordinates, shape ``(C, 3)``.
    normals: Contact normals in world coordinates, shape ``(C, 3)``.
    separations: Signed separations of the contacts, shape ``(C, 1)``.
    counts: Number of records of each body, shape ``(N,)``.
    start_indices: First record of each body, shape ``(N,)``.
    other_actor_ids: Identifier of the actor each record touches, shape ``(C,)``.
    capacity: Number of record rows the engine retains, ``C``.
)doc")
        .def_rw("forces", &RawContactData::forces)
        .def_rw("points", &RawContactData::points)
        .def_rw("normals", &RawContactData::normals)
        .def_rw("separations", &RawContactData::separations)
        .def_rw("counts", &RawContactData::counts)
        .def_rw("start_indices", &RawContactData::startIndices)
        .def_rw("other_actor_ids", &RawContactData::otherActorIds)
        .def_rw("capacity", &RawContactData::capacity)
        .def("is_saturated", &RawContactData::isSaturated,
             R"doc(Return whether the records fill the capacity, so contacts may have been dropped.

It is a hint, not an exact count. It reads ``counts`` on the host, which waits for the device when the data is on one,
so call it when the answer is needed and not on every read.

Returns:
    ``True`` if the counts add up to at least the capacity.
)doc");

    nb::class_<RigidContact, Xform>(m, "RigidContact",
                                    R"doc(Wrap one or more rigid bodies to read their net contact forces.

Resolve paths against the context. The context supplies contact forces and contact records. Use :meth:`apply` to
add the schema PhysX needs to report contacts. The engine creates the contact view with its default configuration, so the
number of contact records it retains is the engine's default.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.

Example:

    .. code-block:: python

        from isaacsim.client.prims.physics import RigidContact

        contact = RigidContact.apply(context, "/World/Robot/.*")
        forces = contact.get_net_contact_forces()
        print(forces.shape)  # (N, 3), one row per body the paths matched
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static(
            "define",
            [](nb::args, nb::kwargs)
            { throw nb::type_error("RigidContact cannot define prims: use 'apply' on existing prims."); },
            "Not supported: use 'apply' on existing prims.")
        .def_static("apply", &RigidContact::apply, nb::arg("context"), nb::arg("paths"),
                    R"doc(Apply the contact report schema to existing prims and wrap them.

PhysX reports contacts only for bodies with ``PhysxContactReportAPI``; Newton ignores it.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Returns:
    Wrapper over the prims.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
    StatusError: If the context cannot apply the contact report schema.
)doc")
        .def_static("are_of_type", &RigidContact::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the prims at the given paths carry the contact report schema.

A ``False`` flag means the prim does not report contacts on PhysX yet, not that it cannot be wrapped: :meth:`apply`
applies the schema. Newton reports the contacts of any rigid body.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
)doc")
        .def("get_net_contact_forces", &RigidContact::getNetContactForces, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the net contact force on each body.

Args:
    indices: Wrapped-prim indices to query, or ``None`` for all.

Returns:
    World-frame net contact forces, shape ``(N, 3)``, in new arrays that later reads do not change.

Raises:
    RuntimeError: If the context reports missing contact data.
    StatusError: If the context otherwise fails to read contact data.

Example:

    .. code-block:: python

        forces = contact.get_net_contact_forces()
        print(forces.numpy())  # one row of (fx, fy, fz) per body
)doc")
        .def("get_raw_contact_data", &RigidContact::getRawContactData,
             R"doc(Get the contact records of all bodies, at the engine's default capacity.

A remote context, such as ``isaacsim.context.remote.RemoteContext``, does not serve them, as the protocol cannot carry
them. During a run the read raises ``StatusError`` with ``NOT_SUPPORTED`` where the host reads them from its engine,
and with ``PRECONDITION_FAILED`` and the ``simulation_running`` detail where physics runs in another process than the
host's; otherwise it raises ``RuntimeError`` as for contacts the context does not report. Read them through a local
context in the process that runs physics.

Returns:
    A :class:`RawContactData` in new arrays that later reads do not change.

Raises:
    RuntimeError: If the context reports missing contact data or returns malformed contact arrays.
    StatusError: If the context otherwise fails to read contact data.

Example:

    .. code-block:: python

        data = contact.get_raw_contact_data()
        first = data.start_indices.numpy()[0]
        count = data.counts.numpy()[0]
        print(data.points.numpy()[first : first + count])  # contact points of the first body
)doc");
}

} // namespace

void bindPhysics(nb::module_& m)
{
    bindArticulation(m);
    bindColliderBody(m);
    bindDeformableBody(m);
    bindSurfaceDeformableBody(m);
    bindVolumeDeformableBody(m);
    bindRigidBody(m);
}
