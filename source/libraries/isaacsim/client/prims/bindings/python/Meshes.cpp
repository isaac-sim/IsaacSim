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
#include "isaacsim/client/prims/meshes/Mesh.hpp"
#include "isaacsim/client/prims/meshes/PointBased.hpp"
#include "isaacsim/client/prims/meshes/Points.hpp"
#include "isaacsim/client/prims/meshes/TetMesh.hpp"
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

void bindPointBased(nb::module_& m)
{
    nb::class_<meshes::PointBased, Xform> pointBased(
        m, "PointBased", R"doc(Base wrapper for batched point-based geometry prims.

Point-based attributes are ragged: each prim holds its own number of points, so accessors take and return one array per
selected prim. This class cannot be constructed or define prims; use a concrete class such as ``Mesh``, ``Points`` or
``TetMesh``.

Geometry setters derive the extent (the surface faces for a ``TetMesh``'s tetrahedra) from the requested values and use
the other dimensions as read: during a run, a dimension written earlier in the same step is not seen yet. They submit
the edit and its derived value together; where the context cannot take them together, they write the edit, then the
derived value. During a run, a second dependent setter on one prim before a step is refused whole with
``WRITE_CONFLICT``. Exception: called from inside the caller's own participant activation, or through a ``UsdContext``
attached to a running stage, its edit can be stored while its bounds are refused. The ``WRITE_CONFLICT`` refusal holds
only when both setters land in the same step: while another thread steps the simulation, a step can complete between
them, and the second setter's bounds then use the other dimensions from before the first setter. Pause, or write the
dimensions with the extent through a view. During a run, host code takes one value per selected prim; a single value for
several prims is refused. A remote client sends the edit and its bounds as one request, within the host's request-size
limit; split larger selections. The bounds follow the requested values; a stronger layer opinion on, or a non-schema
stored type of, the edited attribute is not supported.
)doc");
    bindings::bindAbstractDefine(pointBased, "the 'define' method of a concrete point-based class");
    pointBased
        .def_static("are_of_type", &meshes::PointBased::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the resolved paths identify point-based geometry (``PointBased``) prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If the paths do not resolve to existing prims.
)doc")
        .def_prop_ro("num_points", &meshes::PointBased::numPoints,
                     "The number of points of each wrapped prim (the size of its ``points`` array).")
        .def("set_points", &meshes::PointBased::setPoints, nb::arg("points"), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Set the points of the selected prims and update their extents.

Args:
    points: Point positions in local space, each shaped ``(number of points, 3)``: one array per selected prim, or a
        list of one array that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If ``points`` holds neither one array nor one per selected prim.
    StatusError: If the context refuses the edit (see the class notes).
)doc")
        .def("get_points", &meshes::PointBased::getPoints, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the points of the selected prims.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    One array of local-space point positions shaped ``(number of points, 3)`` per selected prim.
)doc")
        .def("set_normals", &meshes::PointBased::setNormals, nb::arg("normals"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the normals of the selected prims.

Do not author normals on a subdivided ``Mesh``, since the subdivision scheme defines its own normals.

Args:
    normals: Normal vectors, each shaped ``(number of normals, 3)``: one array per selected prim, or a list of one array
        that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If ``normals`` holds neither one array nor one per selected prim.
)doc")
        .def("get_normals", &meshes::PointBased::getNormals, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the normals of the selected prims.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    One array of normal vectors shaped ``(number of normals, 3)`` per selected prim.
)doc")
        .def("set_display_colors", &meshes::PointBased::setDisplayColors, nb::arg("colors"), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Set the display colors of the selected prims.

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
        .def("update_extents", &meshes::PointBased::updateExtents, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Recompute the authored extents of the selected prims from their current geometry.

Use this method after authoring geometry outside the point-based setters. ``Points`` pads each point by half of its width.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc");
}

void bindMesh(nb::module_& m)
{
    nb::class_<meshes::Mesh, meshes::PointBased>(m, "Mesh", R"doc(Wrap one or more existing USD Mesh prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim, or a resolved prim is not a USD Mesh.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &meshes::Mesh::define, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("primitives") = nb::none(), nb::arg("colors") = nb::none(),
                    R"doc(Define one or more new USD Mesh prims and wrap them.

Args:
    context: Simulation context.
    paths: A prim path or list of paths. The prims must not exist.
    primitives: Names of the primitives to generate: ``"Cone"``, ``"Cube"``, ``"Cylinder"``, ``"Disk"``, ``"Plane"``,
        ``"Sphere"`` or ``"Torus"``, one per path or a single name for all. The generated primitives are Z-up, with a
        half extent of 50 cm expressed in stage units. If not defined, empty meshes are created.
    colors: Display colors, as accepted by ``set_display_colors``. If not defined, no display color is authored.

Returns:
    A wrapper over the defined prims.

Raises:
    RuntimeError: If a path corresponds to an existing prim or is invalid.
    StatusError: If the context does not support resetting the transform operation order. The prims are already defined
        when this is raised.
    ValueError: If a primitive name is not supported or the number of primitive names is neither one nor the number of
        paths, in which case no prim is defined, or if a color token is not recognized, in which case the prims are
        already defined.
)doc")
        .def_static("are_of_type", &meshes::Mesh::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the resolved paths identify USD Mesh prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If the paths do not resolve to existing prims.
)doc")
        .def_prop_ro("num_faces", &meshes::Mesh::numFaces,
                     "The number of faces of each wrapped mesh (the size of its ``faceVertexCounts`` array).")
        .def("set_face_specifications", &meshes::Mesh::setFaceSpecifications, nb::arg("vertex_indices") = nb::none(),
             nb::arg("vertex_counts") = nb::none(), nb::arg("varying_linear_interpolations") = nb::none(),
             nb::arg("hole_indices") = nb::none(), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the face topology, face-varying interpolation, and hole data of the selected meshes.

Args:
    vertex_indices: Point index of each face vertex, one array per selected prim, or a list of one array that applies to
        every selected prim, or ``None`` to leave them unchanged.
    vertex_counts: Number of vertices of each face, one array per selected prim, or a list of one array that applies to
        every selected prim, or ``None`` to leave them unchanged.
    varying_linear_interpolations: Face-varying interpolation tokens, one per selected prim or a single token for all,
        or ``None`` to leave them unchanged.
    hole_indices: Indices of the faces to treat as holes, one array per selected prim, or a list of one array that
        applies to every selected prim, or ``None`` to leave them unchanged.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If every face argument is ``None``, or a list holds neither one array nor one per selected prim. Nothing
        is authored.
)doc")
        .def("get_face_specifications", &meshes::Mesh::getFaceSpecifications, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get the face topology, face-varying interpolation, and hole data of the selected meshes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Tuple of (vertex indices, vertex counts, face-varying interpolation tokens, hole indices), each with one entry per
    selected prim.
)doc")
        .def("set_crease_specifications", &meshes::Mesh::setCreaseSpecifications, nb::arg("crease_indices"),
             nb::arg("crease_lengths"), nb::arg("crease_sharpnesses"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the crease specifications of the selected meshes.

Args:
    crease_indices: Point indices of the creases, laid out crease after crease, one array per selected prim, or a list
        of one array that applies to every selected prim.
    crease_lengths: Number of points of each crease (at least two), one array per selected prim, or a list of one array
        that applies to every selected prim.
    crease_sharpnesses: One sharpness per crease or one per crease edge, one array per selected prim, or a list of one
        array that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If a list holds neither one array nor one per selected prim, the sum of ``crease_lengths`` does not
        equal the number of ``crease_indices``, or the number of sharpnesses matches neither the number of creases nor
        the number of crease edges. Nothing is authored.
)doc")
        .def("get_crease_specifications", &meshes::Mesh::getCreaseSpecifications, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get the crease specifications of the selected meshes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Tuple of (crease indices, crease lengths, crease sharpnesses), each with one array per selected prim.
)doc")
        .def("set_corner_specifications", &meshes::Mesh::setCornerSpecifications, nb::arg("corner_indices"),
             nb::arg("corner_sharpnesses"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the corner specifications of the selected meshes.

Args:
    corner_indices: Indices of the sharpened points, one array per selected prim, or a list of one array that applies to
        every selected prim.
    corner_sharpnesses: Sharpness of each point in ``corner_indices``, one array per selected prim, or a list of one
        array that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If a list holds neither one array nor one per selected prim, or paired corner index and sharpness arrays
        differ in size. Nothing is authored.
)doc")
        .def("get_corner_specifications", &meshes::Mesh::getCornerSpecifications, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get the corner specifications of the selected meshes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Tuple of (corner indices, corner sharpnesses), each with one array per selected prim.
)doc")
        .def("set_subdivision_specifications", &meshes::Mesh::setSubdivisionSpecifications,
             nb::arg("subdivision_schemes") = nb::none(), nb::arg("interpolate_boundaries") = nb::none(),
             nb::arg("triangle_subdivision_rules") = nb::none(), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the subdivision specifications of the selected meshes.

Args:
    subdivision_schemes: Subdivision scheme tokens, one per selected prim or a single token for all, or ``None`` to
        leave them unchanged.
    interpolate_boundaries: Boundary interpolation tokens, one per selected prim or a single token for all, or ``None``
        to leave them unchanged.
    triangle_subdivision_rules: Catmull-Clark triangle subdivision rule tokens, one per selected prim or a single token
        for all, or ``None`` to leave them unchanged.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If ``subdivision_schemes``, ``interpolate_boundaries`` and ``triangle_subdivision_rules`` are all
        ``None``.
)doc")
        .def("get_subdivision_specifications", &meshes::Mesh::getSubdivisionSpecifications, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get the subdivision specifications of the selected meshes.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Tuple of (subdivision schemes, boundary interpolation rules, triangle subdivision rules), each with one token per
    selected prim.
)doc");
}

void bindPoints(nb::module_& m)
{
    nb::class_<meshes::Points, meshes::PointBased>(m, "Points", R"doc(Wrap one or more existing USD Points prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim, or a resolved prim is not a USD Points.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &meshes::Points::define, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("colors") = nb::none(),
                    R"doc(Define one or more new, empty USD Points prims and wrap them.

Args:
    context: Simulation context.
    paths: A prim path or list of paths. The prims must not exist.
    colors: Display colors, as accepted by ``set_display_colors``. If not defined, no display color is authored.

Returns:
    A wrapper over the defined prims.

Raises:
    RuntimeError: If a path corresponds to an existing prim or is invalid.
    StatusError: If the context does not support resetting the transform operation order. The prims are already defined
        when this is raised.
    ValueError: If a color token is not recognized, in which case the prims are already defined.
)doc")
        .def_static("are_of_type", &meshes::Points::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the resolved paths identify USD Points prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If the paths do not resolve to existing prims.
)doc")
        .def("set_widths", &meshes::Points::setWidths, nb::arg("widths"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the point widths (diameters in stage units) of the selected prims and update their extents.

USD reads one width per point under the default ``vertex`` interpolation. A single width applies to every point of a
prim only once the ``widths`` interpolation metadata is set to ``constant``.

Args:
    widths: Widths, each shaped ``(number of points,)``: one array per selected prim, or a list of one array that applies
        to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If ``widths`` holds neither one array nor one per selected prim.
    StatusError: If the context refuses the edit (see the class notes).
)doc")
        .def("get_widths", &meshes::Points::getWidths, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the point widths (diameters in stage units) of the selected prims.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    One array of widths shaped ``(number of widths,)`` per selected prim.
)doc")
        .def("set_ids", &meshes::Points::setIds, nb::arg("ids"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the point ids (stable identity of each point across time samples) of the selected prims.

Args:
    ids: Ids, each shaped ``(number of points,)``: one array per selected prim, or a list of one array that applies to
        every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If ``ids`` holds neither one array nor one per selected prim.
)doc")
        .def("get_ids", &meshes::Points::getIds, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the point ids (stable identity of each point across time samples) of the selected prims.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    One array of ids shaped ``(number of ids,)`` per selected prim.
)doc");
}

void bindTetMesh(nb::module_& m)
{
    nb::class_<meshes::TetMesh, meshes::PointBased>(m, "TetMesh", R"doc(Wrap one or more existing USD TetMesh prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim, or a resolved prim is not a USD TetMesh.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &meshes::TetMesh::define, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("colors") = nb::none(),
                    R"doc(Define one or more new, empty USD TetMesh prims and wrap them.

Args:
    context: Simulation context.
    paths: A prim path or list of paths. The prims must not exist.
    colors: Display colors, as accepted by ``set_display_colors``. If not defined, no display color is authored.

Returns:
    A wrapper over the defined prims.

Raises:
    RuntimeError: If a path corresponds to an existing prim or is invalid.
    StatusError: If the context does not support resetting the transform operation order. The prims are already defined
        when this is raised.
    ValueError: If a color token is not recognized, in which case the prims are already defined.
)doc")
        .def_static("are_of_type", &meshes::TetMesh::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the resolved paths identify USD TetMesh prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If the paths do not resolve to existing prims.
)doc")
        .def_prop_ro("num_tetrahedra", &meshes::TetMesh::numTetrahedra,
                     "The number of tetrahedra of each wrapped prim (the size of its ``tetVertexIndices`` array).")
        .def("set_tet_vertex_indices", &meshes::TetMesh::setTetVertexIndices, nb::arg("tet_vertex_indices"),
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the tetrahedra of the selected prims and update their surface faces.

Each tetrahedron lists four point indices. With the default ``rightHanded`` orientation, its counter-clockwise faces are
``[1, 2, 3]``, ``[0, 3, 2]``, ``[0, 1, 3]`` and ``[0, 2, 1]``, whose normals point outward. Setting the prim orientation
to match the vertex order is the caller's responsibility.

Args:
    tet_vertex_indices: Tetrahedra, each shaped ``(number of tetrahedra, 4)``: one array per selected prim, or a list of
        one array that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If ``tet_vertex_indices`` holds neither one array nor one per selected prim.
    StatusError: If the context refuses the edit (see the class notes).
)doc")
        .def("get_tet_vertex_indices", &meshes::TetMesh::getTetVertexIndices, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get the tetrahedra of the selected prims.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    One array of tetrahedron point indices shaped ``(number of tetrahedra, 4)`` per selected prim.
)doc")
        .def("get_surface_face_vertex_indices", &meshes::TetMesh::getSurfaceFaceVertexIndices, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get the triangle surface faces of the selected prims.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    One array of triangle point indices shaped ``(number of surface faces, 3)`` per selected prim.
)doc")
        .def("update_surface_faces", &meshes::TetMesh::updateSurfaceFaces, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Recompute the triangle surface faces of the selected prims from their current tetrahedra.

The surface faces are the tetrahedron faces that belong to a single tetrahedron. They keep the winding their
tetrahedron gives them, whatever the prim orientation: a valid ``leftHanded`` tetrahedron mirrors a ``rightHanded`` one,
and the orientation flips the face normals so that they still point outward. Faces are sorted lexicographically, so the
result matches ``UsdGeom.TetMesh.ComputeSurfaceFaces``. Use this method after authoring tetrahedra outside
``set_tet_vertex_indices``.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc");
}

} // namespace

void bindMeshes(nb::module_& m)
{
    bindPointBased(m);
    bindMesh(m);
    bindPoints(m);
    bindTetMesh(m);
}
