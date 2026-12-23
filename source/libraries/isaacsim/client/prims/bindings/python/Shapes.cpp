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
#include "isaacsim/client/prims/shapes/Capsule.hpp"
#include "isaacsim/client/prims/shapes/Cone.hpp"
#include "isaacsim/client/prims/shapes/Cube.hpp"
#include "isaacsim/client/prims/shapes/Cylinder.hpp"
#include "isaacsim/client/prims/shapes/Plane.hpp"
#include "isaacsim/client/prims/shapes/Shape.hpp"
#include "isaacsim/client/prims/shapes/Sphere.hpp"
#include "isaacsim/common/array/nanobind/ArrayCaster.hpp"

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
#include <string>

namespace nb = nanobind;
using namespace isaacsim::client::prims;

// Keep registrations separate so optimizing module initialization stays inexpensive.
namespace
{

void bindShape(nb::module_& m)
{
    nb::class_<shapes::Shape, Xform> shape(m, "Shape", R"doc(Base wrapper for batched geometric-shape prims.

This class cannot be constructed or define prims; use a concrete shape class such as ``Cube``.

Geometry setters derive the extent from the requested values and use the other dimensions as read: during a run, a
dimension written earlier in the same step is not seen yet. They submit the edit and its derived value together; where
the context cannot take them together, they write the edit, then the derived value. During a run, a second dependent
setter on one prim before a step is refused whole with ``WRITE_CONFLICT``. Exception: called from inside the caller's
own participant activation, or through a ``UsdContext`` attached to a running stage, its edit can be stored while its
bounds are refused. The ``WRITE_CONFLICT`` refusal holds only when both setters land in the same step: while another
thread steps the simulation, a step can complete between them, and the second setter's bounds then use the other
dimensions from before the first setter. Pause, or write the dimensions with the extent through a view. During a run,
host code takes one value per selected prim; a single value for several prims is refused. A remote client sends the edit
and its bounds as one request, within the host's request-size limit; split larger selections. The bounds follow the
requested values; a stronger layer opinion on, or a non-schema stored type of, the edited attribute is not supported.
)doc");
    bindings::bindAbstractDefine(shape, "the 'define' method of a concrete shape class");
    shape
        .def_static("are_of_type", &shapes::Shape::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the resolved paths identify geometric-shape (``Gprim``) prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If the paths do not resolve to existing prims.
)doc")
        .def("set_display_colors", &shapes::Shape::setDisplayColors, nb::arg("colors"), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Set the display colors of the selected shapes.

One constant color is authored per prim, and the primvar interpolation is set to ``constant`` where the context supports
property metadata. An empty selection writes nothing.

Args:
    colors: Normalized RGB triples shaped ``(N, 3)``, a single color token, or a list of tokens. Tokens are hex codes,
        X11/CSS4 color names, or any other format supported by Matplotlib. A single color applies to every selected
        prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If a color token is not recognized, or the colors cannot be broadcast to the selected prims.
)doc")
        .def("update_extents", &shapes::Shape::updateExtents, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Recompute the authored extents of the selected shapes from their current geometry.

Use this method after authoring geometry outside the shape-specific setters.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc");
}

void bindCube(nb::module_& m)
{
    nb::class_<shapes::Cube, shapes::Shape>(m, "Cube", R"doc(Wrap one or more existing USD Cube prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim, or a resolved prim is not a USD Cube.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &shapes::Cube::define, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("sizes") = nb::none(), nb::arg("colors") = nb::none(),
                    R"doc(Define one or more new USD Cube prims and wrap them.

The optional values are authored after the prims are defined, so the prims remain if one of them is invalid.

Args:
    context: Simulation context.
    paths: A prim path or list of paths. The prims must not exist.
    sizes: Edge lengths in stage units shaped ``(N, 1)``. If not defined, the USD default is kept.
    colors: Display colors, as accepted by ``set_display_colors``. If not defined, no display color is authored.

Returns:
    A wrapper over the defined prims.

Raises:
    RuntimeError: If a path corresponds to an existing prim or is invalid.
    StatusError: If the context does not support resetting the transform operation order. The prims are already defined
        when this is raised.
    ValueError: If a color token is not recognized. The prims are already defined when this is raised.
)doc")
        .def_static("are_of_type", &shapes::Cube::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the resolved paths identify USD Cube prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If the paths do not resolve to existing prims.
)doc")
        .def("set_sizes", &shapes::Cube::setSizes, nb::arg("sizes"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the edge lengths of the selected cubes and update their extents.

Args:
    sizes: Edge lengths in stage units shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If ``sizes`` holds neither one value nor one per selected prim.
    StatusError: If the context refuses the edit (see the class notes).
)doc")
        .def("get_sizes", &shapes::Cube::getSizes, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the edge lengths of the selected cubes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Edge lengths in stage units shaped ``(N, 1)``.
)doc");
}

void bindSphere(nb::module_& m)
{
    nb::class_<shapes::Sphere, shapes::Shape>(m, "Sphere", R"doc(Wrap one or more existing USD Sphere prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim, or a resolved prim is not a USD Sphere.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &shapes::Sphere::define, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("radii") = nb::none(), nb::arg("colors") = nb::none(),
                    R"doc(Define one or more new USD Sphere prims and wrap them.

The optional values are authored after the prims are defined, so the prims remain if one of them is invalid.

Args:
    context: Simulation context.
    paths: A prim path or list of paths. The prims must not exist.
    radii: Radii in stage units shaped ``(N, 1)``. If not defined, the USD default is kept.
    colors: Display colors, as accepted by ``set_display_colors``. If not defined, no display color is authored.

Returns:
    A wrapper over the defined prims.

Raises:
    RuntimeError: If a path corresponds to an existing prim or is invalid.
    StatusError: If the context does not support resetting the transform operation order. The prims are already defined
        when this is raised.
    ValueError: If a color token is not recognized. The prims are already defined when this is raised.
)doc")
        .def_static("are_of_type", &shapes::Sphere::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the resolved paths identify USD Sphere prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If the paths do not resolve to existing prims.
)doc")
        .def("set_radii", &shapes::Sphere::setRadii, nb::arg("radii"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the radii of the selected spheres and update their extents.

Args:
    radii: Radii in stage units shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If ``radii`` holds neither one value nor one per selected prim.
    StatusError: If the context refuses the edit (see the class notes).
)doc")
        .def("get_radii", &shapes::Sphere::getRadii, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the radii of the selected spheres.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Radii in stage units shaped ``(N, 1)``.
)doc");
}

void bindCylinder(nb::module_& m)
{
    nb::class_<shapes::Cylinder, shapes::Shape>(m, "Cylinder", R"doc(Wrap one or more existing USD Cylinder prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim, or a resolved prim is not a USD Cylinder.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &shapes::Cylinder::define, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("radii") = nb::none(), nb::arg("heights") = nb::none(), nb::arg("axes") = nb::none(),
                    nb::arg("colors") = nb::none(),
                    R"doc(Define one or more new USD Cylinder prims and wrap them.

The optional values are authored after the prims are defined, so the prims remain if one of them is invalid.

Args:
    context: Simulation context.
    paths: A prim path or list of paths. The prims must not exist.
    radii: Radii in stage units shaped ``(N, 1)``. If not defined, the USD default is kept.
    heights: Heights in stage units shaped ``(N, 1)``. If not defined, the USD default is kept.
    axes: Alignment axis tokens (``"X"``, ``"Y"`` or ``"Z"``), one per prim or a single token for all. If not defined,
        the USD default is kept.
    colors: Display colors, as accepted by ``set_display_colors``. If not defined, no display color is authored.

Returns:
    A wrapper over the defined prims.

Raises:
    RuntimeError: If a path corresponds to an existing prim or is invalid.
    StatusError: If the context does not support resetting the transform operation order. The prims are already defined
        when this is raised.
    ValueError: If an axis is not ``"X"``, ``"Y"`` or ``"Z"`` (case-insensitive), or a color token is not recognized.
        The prims are already defined when this is raised.
)doc")
        .def_static("are_of_type", &shapes::Cylinder::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the resolved paths identify USD Cylinder prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If the paths do not resolve to existing prims.
)doc")
        .def("set_radii", &shapes::Cylinder::setRadii, nb::arg("radii"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the radii of the selected cylinders and update their extents.

Args:
    radii: Radii in stage units shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If ``radii`` holds neither one value nor one per selected prim.
    StatusError: If the context refuses the edit (see the class notes).
)doc")
        .def("get_radii", &shapes::Cylinder::getRadii, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the radii of the selected cylinders.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Radii in stage units shaped ``(N, 1)``.
)doc")
        .def("set_heights", &shapes::Cylinder::setHeights, nb::arg("heights"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the heights of the selected cylinders and update their extents.

Args:
    heights: Heights in stage units shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If ``heights`` holds neither one value nor one per selected prim.
    StatusError: If the context refuses the edit (see the class notes).
)doc")
        .def("get_heights", &shapes::Cylinder::getHeights, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the heights of the selected cylinders.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Heights in stage units shaped ``(N, 1)``.
)doc")
        .def("set_axes", &shapes::Cylinder::setAxes, nb::arg("axes"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the alignment axes of the selected cylinders and update their extents.

Args:
    axes: Axis tokens ``"X"``, ``"Y"`` or ``"Z"`` (case-insensitive), one per selected prim, or a single token that
        applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If an axis token is not ``"X"``, ``"Y"`` or ``"Z"``, or ``axes`` holds neither one value nor one
        per selected prim.
    StatusError: If the context refuses the edit (see the class notes).
)doc")
        .def("get_axes", &shapes::Cylinder::getAxes, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the alignment axes of the selected cylinders.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Axis tokens, one per selected prim.
)doc");
}

void bindCapsule(nb::module_& m)
{
    nb::class_<shapes::Capsule, shapes::Shape>(m, "Capsule", R"doc(Wrap one or more existing USD Capsule prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim, or a resolved prim is not a USD Capsule.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &shapes::Capsule::define, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("radii") = nb::none(), nb::arg("heights") = nb::none(), nb::arg("axes") = nb::none(),
                    nb::arg("colors") = nb::none(),
                    R"doc(Define one or more new USD Capsule prims and wrap them.

The optional values are authored after the prims are defined, so the prims remain if one of them is invalid.

Args:
    context: Simulation context.
    paths: A prim path or list of paths. The prims must not exist.
    radii: Hemisphere radii in stage units shaped ``(N, 1)``. If not defined, the USD default is kept.
    heights: Heights of the cylindrical sections in stage units shaped ``(N, 1)``. If not defined, the USD default is
        kept.
    axes: Alignment axis tokens (``"X"``, ``"Y"`` or ``"Z"``), one per prim or a single token for all. If not defined,
        the USD default is kept.
    colors: Display colors, as accepted by ``set_display_colors``. If not defined, no display color is authored.

Returns:
    A wrapper over the defined prims.

Raises:
    RuntimeError: If a path corresponds to an existing prim or is invalid.
    StatusError: If the context does not support resetting the transform operation order. The prims are already defined
        when this is raised.
    ValueError: If an axis is not ``"X"``, ``"Y"`` or ``"Z"`` (case-insensitive), or a color token is not recognized.
        The prims are already defined when this is raised.
)doc")
        .def_static("are_of_type", &shapes::Capsule::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the resolved paths identify USD Capsule prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If the paths do not resolve to existing prims.
)doc")
        .def("set_radii", &shapes::Capsule::setRadii, nb::arg("radii"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the hemisphere radii of the selected capsules and update their extents.

Args:
    radii: Hemisphere radii in stage units shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If ``radii`` holds neither one value nor one per selected prim.
    StatusError: If the context refuses the edit (see the class notes).
)doc")
        .def("get_radii", &shapes::Capsule::getRadii, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the hemisphere radii of the selected capsules.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Hemisphere radii in stage units shaped ``(N, 1)``.
)doc")
        .def("set_heights", &shapes::Capsule::setHeights, nb::arg("heights"), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Set the heights of the cylindrical sections of the selected capsules and update their extents.

Args:
    heights: Heights of the cylindrical sections in stage units shaped ``(N, 1)``, or a single value that applies to
        every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If ``heights`` holds neither one value nor one per selected prim.
    StatusError: If the context refuses the edit (see the class notes).
)doc")
        .def("get_heights", &shapes::Capsule::getHeights, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the heights of the cylindrical sections of the selected capsules.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Heights of the cylindrical sections in stage units shaped ``(N, 1)``.
)doc")
        .def("set_axes", &shapes::Capsule::setAxes, nb::arg("axes"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the alignment axes of the selected capsules and update their extents.

Args:
    axes: Axis tokens ``"X"``, ``"Y"`` or ``"Z"`` (case-insensitive), one per selected prim, or a single token that
        applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If an axis token is not ``"X"``, ``"Y"`` or ``"Z"``, or ``axes`` holds neither one value nor one
        per selected prim.
    StatusError: If the context refuses the edit (see the class notes).
)doc")
        .def("get_axes", &shapes::Capsule::getAxes, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the alignment axes of the selected capsules.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Axis tokens, one per selected prim.
)doc");
}

void bindCone(nb::module_& m)
{
    nb::class_<shapes::Cone, shapes::Shape>(m, "Cone", R"doc(Wrap one or more existing USD Cone prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim, or a resolved prim is not a USD Cone.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &shapes::Cone::define, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("radii") = nb::none(), nb::arg("heights") = nb::none(), nb::arg("axes") = nb::none(),
                    nb::arg("colors") = nb::none(),
                    R"doc(Define one or more new USD Cone prims and wrap them.

The optional values are authored after the prims are defined, so the prims remain if one of them is invalid.

Args:
    context: Simulation context.
    paths: A prim path or list of paths. The prims must not exist.
    radii: Base radii in stage units shaped ``(N, 1)``. If not defined, the USD default is kept.
    heights: Heights in stage units shaped ``(N, 1)``. If not defined, the USD default is kept.
    axes: Alignment axis tokens (``"X"``, ``"Y"`` or ``"Z"``), one per prim or a single token for all. If not defined,
        the USD default is kept.
    colors: Display colors, as accepted by ``set_display_colors``. If not defined, no display color is authored.

Returns:
    A wrapper over the defined prims.

Raises:
    RuntimeError: If a path corresponds to an existing prim or is invalid.
    StatusError: If the context does not support resetting the transform operation order. The prims are already defined
        when this is raised.
    ValueError: If an axis is not ``"X"``, ``"Y"`` or ``"Z"`` (case-insensitive), or a color token is not recognized.
        The prims are already defined when this is raised.
)doc")
        .def_static("are_of_type", &shapes::Cone::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the resolved paths identify USD Cone prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If the paths do not resolve to existing prims.
)doc")
        .def("set_radii", &shapes::Cone::setRadii, nb::arg("radii"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the base radii of the selected cones and update their extents.

Args:
    radii: Base radii in stage units shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If ``radii`` holds neither one value nor one per selected prim.
    StatusError: If the context refuses the edit (see the class notes).
)doc")
        .def("get_radii", &shapes::Cone::getRadii, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the base radii of the selected cones.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Base radii in stage units shaped ``(N, 1)``.
)doc")
        .def("set_heights", &shapes::Cone::setHeights, nb::arg("heights"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the heights of the selected cones and update their extents.

Args:
    heights: Heights in stage units shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If ``heights`` holds neither one value nor one per selected prim.
    StatusError: If the context refuses the edit (see the class notes).
)doc")
        .def("get_heights", &shapes::Cone::getHeights, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the heights of the selected cones.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Heights in stage units shaped ``(N, 1)``.
)doc")
        .def("set_axes", &shapes::Cone::setAxes, nb::arg("axes"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the alignment axes of the selected cones and update their extents.

Args:
    axes: Axis tokens ``"X"``, ``"Y"`` or ``"Z"`` (case-insensitive), one per selected prim, or a single token that
        applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If an axis token is not ``"X"``, ``"Y"`` or ``"Z"``, or ``axes`` holds neither one value nor one
        per selected prim.
    StatusError: If the context refuses the edit (see the class notes).
)doc")
        .def("get_axes", &shapes::Cone::getAxes, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the alignment axes of the selected cones.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Axis tokens, one per selected prim.
)doc");
}

void bindPlane(nb::module_& m)
{
    nb::class_<shapes::Plane, shapes::Shape>(m, "Plane", R"doc(Wrap one or more existing USD Plane prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim, or a resolved prim is not a USD Plane.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &shapes::Plane::define, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("widths") = nb::none(), nb::arg("lengths") = nb::none(), nb::arg("axes") = nb::none(),
                    nb::arg("colors") = nb::none(),
                    R"doc(Define one or more new USD Plane prims and wrap them.

The optional values are authored after the prims are defined, so the prims remain if one of them is invalid.

Args:
    context: Simulation context.
    paths: A prim path or list of paths. The prims must not exist.
    widths: Widths in stage units shaped ``(N, 1)``. If not defined, the USD default is kept.
    lengths: Lengths in stage units shaped ``(N, 1)``. If not defined, the USD default is kept.
    axes: Normal axis tokens (``"X"``, ``"Y"`` or ``"Z"``), one per prim or a single token for all. If not defined, the
        USD default is kept.
    colors: Display colors, as accepted by ``set_display_colors``. If not defined, no display color is authored.

Returns:
    A wrapper over the defined prims.

Raises:
    RuntimeError: If a path corresponds to an existing prim or is invalid.
    StatusError: If the context does not support resetting the transform operation order. The prims are already defined
        when this is raised.
    ValueError: If an axis is not ``"X"``, ``"Y"`` or ``"Z"`` (case-insensitive), or a color token is not recognized.
        The prims are already defined when this is raised.
)doc")
        .def_static("are_of_type", &shapes::Plane::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the resolved paths identify USD Plane prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If the paths do not resolve to existing prims.
)doc")
        .def("set_widths", &shapes::Plane::setWidths, nb::arg("widths"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the widths of the selected planes and update their extents.

Args:
    widths: Widths in stage units shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If ``widths`` holds neither one value nor one per selected prim.
    StatusError: If the context refuses the edit (see the class notes).
)doc")
        .def("get_widths", &shapes::Plane::getWidths, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the widths of the selected planes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Widths in stage units shaped ``(N, 1)``.
)doc")
        .def("set_lengths", &shapes::Plane::setLengths, nb::arg("lengths"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the lengths of the selected planes and update their extents.

Args:
    lengths: Lengths in stage units shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If ``lengths`` holds neither one value nor one per selected prim.
    StatusError: If the context refuses the edit (see the class notes).
)doc")
        .def("get_lengths", &shapes::Plane::getLengths, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the lengths of the selected planes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Lengths in stage units shaped ``(N, 1)``.
)doc")
        .def("set_axes", &shapes::Plane::setAxes, nb::arg("axes"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the normal axes of the selected planes and update their extents.

Args:
    axes: Axis tokens ``"X"``, ``"Y"`` or ``"Z"`` (case-insensitive), one per selected prim, or a single token that
        applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If an axis token is not ``"X"``, ``"Y"`` or ``"Z"``, or ``axes`` holds neither one value nor one
        per selected prim.
    StatusError: If the context refuses the edit (see the class notes).
)doc")
        .def("get_axes", &shapes::Plane::getAxes, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the normal axes of the selected planes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Axis tokens, one per selected prim.
)doc");
}

} // namespace

void bindShapes(nb::module_& m)
{
    bindShape(m);
    bindCube(m);
    bindSphere(m);
    bindCylinder(m);
    bindCapsule(m);
    bindCone(m);
    bindPlane(m);
}
