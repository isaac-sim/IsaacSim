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

#include "isaacsim/client/prims/Xform.hpp"
#include "isaacsim/client/prims/composites/GroundPlane.hpp"
#include "isaacsim/common/array/nanobind/ArrayCaster.hpp"

#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/variant.h>
#include <nanobind/stl/vector.h>

#include <memory>

namespace nb = nanobind;
using namespace isaacsim::client::prims;

// Keep registrations separate so optimizing module initialization stays inexpensive.
namespace
{

void bindGroundPlane(nb::module_& m)
{
    nb::class_<composites::GroundPlane, Xform>(m, "GroundPlane",
                                               R"doc(Wrap one or more existing composite USD ground planes.

Each ground plane contains a collision plane and a renderable mesh, matched by USD type rather than by name. The
collision methods act on the collision planes, as ``physics.ColliderBody`` does.

Args:
    context: Simulation context.
    paths: Existing USD ground-plane path or paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing transformable prim, or an existing prim lacks the
        required composite structure.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &composites::GroundPlane::define, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("sizes") = nb::none(), nb::arg("axes") = nb::none(), nb::arg("colors") = nb::none(),
                    R"doc(Define one or more new composite USD ground planes and wrap them.

Args:
    context: Simulation context.
    paths: USD ground-plane path or paths. The prims must not exist.
    sizes: Full extents in stage units shaped ``(N, 1)``, or ``None`` to use ``100.0``.
    axes: Case-insensitive ``"X"``, ``"Y"``, or ``"Z"`` normal axis values, or ``None`` to use the stage up-axis.
    colors: Normalized RGB values or color names, or ``None`` to use gray.

Returns:
    A wrapper over the defined ground planes.

Raises:
    RuntimeError: If a path corresponds to an existing prim or is invalid.
    StatusError: If the context does not support resetting the transform operation order. The prims are already defined
        when this is raised.
    ValueError: If an axis is invalid, in which case no prim is defined, or a color is not recognized, in which case
        the prims are already defined.
)doc")
        .def_static("are_of_type", &composites::GroundPlane::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether paths resolve to composite ground planes.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, allocated on the CPU.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
)doc")
        .def_prop_ro("planes", &composites::GroundPlane::planes, nb::rv_policy::reference_internal,
                     nb::sig("def planes(self) -> isaacsim.client.prims.shapes.Plane"),
                     "Get the collision-plane wrapper, whose lifetime is tied to this ground-plane wrapper.")
        .def_prop_ro("meshes", &composites::GroundPlane::meshes, nb::rv_policy::reference_internal,
                     nb::sig("def meshes(self) -> isaacsim.client.prims.meshes.Mesh"),
                     "Get the render-mesh wrapper, whose lifetime is tied to this ground-plane wrapper.")
        .def("set_offsets", &composites::GroundPlane::setOffsets, nb::arg("contact_offsets") = nb::none(),
             nb::arg("rest_offsets") = nb::none(), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set contact and/or rest offsets for selected ground planes.

Provide at least one offset array. Applies ``PhysxCollisionAPI`` to the collision planes. The offsets are not
validated: contact offsets should be positive and greater than the corresponding rest offsets.

Args:
    contact_offsets: Contact offsets in stage units shaped ``(N, 1)``, or ``None`` to preserve them.
    rest_offsets: Rest offsets in stage units shaped ``(N, 1)``, or ``None`` to preserve them.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If both offset arrays are ``None``.
)doc")
        .def("get_offsets", &composites::GroundPlane::getOffsets, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get contact and rest offsets for selected ground planes.

Applies ``PhysxCollisionAPI`` to the collision planes that lack it before reading, so this getter can author the
schema on the stage.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Contact and rest offsets in stage units, each shaped ``(N, 1)``.
)doc")
        .def("set_torsional_patch_radii", &composites::GroundPlane::setTorsionalPatchRadii, nb::arg("radii"),
             nb::kw_only(), nb::arg("indices") = nb::none(), nb::arg("minimum") = false,
             R"doc(Set torsional friction patch radii for selected ground planes.

Applies ``PhysxCollisionAPI`` to the collision planes.

Args:
    radii: Patch radii in stage units shaped ``(N, 1)``.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
    minimum: Whether to set minimum rather than standard patch radii.
)doc")
        .def("get_torsional_patch_radii", &composites::GroundPlane::getTorsionalPatchRadii, nb::kw_only(),
             nb::arg("indices") = nb::none(), nb::arg("minimum") = false,
             R"doc(Get torsional friction patch radii for selected ground planes.

Applies ``PhysxCollisionAPI`` to the collision planes that lack it before reading, so this getter can author the
schema on the stage.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
    minimum: Whether to get minimum rather than standard patch radii.

Returns:
    Patch radii in stage units shaped ``(N, 1)``.
)doc")
        .def("set_enabled_collisions", &composites::GroundPlane::setEnabledCollisions, nb::arg("enabled"),
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Enable or disable collision for selected ground planes.

Enabling applies ``PhysicsCollisionAPI``, ``PhysicsMeshCollisionAPI`` and ``PhysxCollisionAPI`` to the collision plane
before setting ``physics:collisionEnabled``. Disabling skips collision planes without ``PhysicsCollisionAPI``.

Args:
    enabled: Collision-enabled flags shaped ``(N, 1)``, or a single flag that applies to every selected ground plane.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_enabled_collisions", &composites::GroundPlane::getEnabledCollisions, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get collision-enabled flags for selected ground planes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Collision-enabled flags shaped ``(N, 1)``. A collision plane without ``PhysicsCollisionAPI`` reads ``False``.
)doc");
}

} // namespace

void bindComposites(nb::module_& m)
{
    bindGroundPlane(m);
}
