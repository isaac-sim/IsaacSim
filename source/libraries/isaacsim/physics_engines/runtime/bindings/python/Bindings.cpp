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

#include <isaacsim/common/array/nanobind/ArrayCaster.hpp>
#include <isaacsim/physics_engines/runtime/PathResolution.hpp>
#include <isaacsim/physics_engines/runtime/SchemaQuery.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/variant.h>
#include <nanobind/stl/vector.h>

#include <cstdint>
#include <string>
#include <variant>
#include <vector>

namespace nb = nanobind;

NB_MODULE(_bindings, module)
{
    module.doc() = "Resolve prim paths and check applied API schemas on OVStage stages.";

    module.def(
        "resolve_paths",
        [](uintptr_t stage, const std::variant<std::string, std::vector<std::string>>& paths, bool raiseOnMixedPaths)
        {
            // The GIL stays held, so no other Python thread can destroy the borrowed stage during the call.
            return isaacsim::physics_engines::runtime::resolvePaths(
                reinterpret_cast<void*>(stage), paths, raiseOnMixedPaths);
        },
        nb::arg("stage"), nb::arg("paths"), nb::kw_only(), nb::arg("raise_on_mixed_paths") = true,
        R"doc(Resolve prim paths and path patterns to the prims they select.

``"/"`` selects the pseudo-root. A valid prim path (absolute, made of names of letters, digits and underscores that
do not start with a digit) selects the prim at that path, if it exists. Any other input is a pattern: each ``/``
segment is an ECMAScript regular expression that must match a whole prim name at that depth, and the matches of one
pattern are sorted by path. Inputs that are all ``"/"`` or valid prim paths are looked up alone; any pattern reads
every prim path of the stage.

Args:
    stage: Address of the native ``ovstage_instance_t`` to search, such as
        ``ctypes.cast(ovstage_stage._inst, ctypes.c_void_p).value`` for an ``ovstage.Stage``. The stage must stay
        alive and must not be destroyed by native code on another thread during the call.
    paths: A prim path or path pattern, or a list of them.
    raise_on_mixed_paths: Whether to raise unless every input selects existing prims or every input is a valid path
        to a non-existing prim.

Returns:
    A tuple of (existing paths, non-existing paths). The existing paths list the matches of each input, in input
    order, so a prim that several inputs select is listed once per input. The non-existing paths list the valid prim
    paths that name no prim. Inputs that match no prim and are not valid prim paths appear in neither list.

Raises:
    ValueError: If ``stage`` is 0 or a segment is not a valid regular expression.
    RuntimeError: If ``raise_on_mixed_paths`` is true and the inputs neither all select existing prims nor all are
        non-existing paths, or if the stage cannot be queried.)doc");

    module.def(
        "have_applied_schemas",
        [](uintptr_t stage, const std::vector<std::string>& paths, const std::vector<std::string>& schemas)
        {
            // The GIL stays held, so no other Python thread can destroy the borrowed stage during the call.
            return isaacsim::physics_engines::runtime::haveAppliedSchemas(reinterpret_cast<void*>(stage), paths, schemas);
        },
        nb::arg("stage"), nb::arg("paths"), nb::arg("schemas"),
        R"doc(Report, for each listed prim, whether it has all the given API schemas applied.

Each entry of ``paths`` gets its own result. A path that names no prim is reported as false. With no schemas, a
prim is reported as true when it exists. Paths are matched exactly, so they must be canonical prim paths, such as the
existing paths that :func:`resolve_paths` returns. With at least one schema and only valid prim paths, the applied
schemas of the listed prims alone are read, so the cost follows the number of paths rather than the stage's size.

Args:
    stage: Address of the native ``ovstage_instance_t`` to query, as for :func:`resolve_paths`. The stage must stay
        alive and must not be destroyed by native code on another thread during the call.
    paths: Canonical prim paths of the prims to check.
    schemas: Applied API schema names that each prim must have, such as ``["PhysicsRigidBodyAPI"]``.

Returns:
    A CPU ``warp.array`` of dtype ``bool`` with one entry per prim path, true where the prim has every schema applied.

Raises:
    ValueError: If ``stage`` is 0 or a schema name is empty.
    RuntimeError: If the stage cannot be queried.)doc");

    module.def(
        "count_applied_schemas_in_prim_range",
        [](uintptr_t stage, const std::vector<std::string>& paths, const std::vector<std::string>& schemas)
        {
            // The GIL stays held, so no other Python thread can destroy the borrowed stage during the call.
            return isaacsim::physics_engines::runtime::countAppliedSchemasInPrimRange(
                reinterpret_cast<void*>(stage), paths, schemas);
        },
        nb::arg("stage"), nb::arg("paths"), nb::arg("schemas"),
        R"doc(Count, for each listed prim, the prims in its prim range that have all the given API schemas applied.

A prim range, as with ``Usd.PrimRange``, is the prim itself and all its descendants, so ``"/"`` counts every matching
prim on the stage. Each entry of ``paths`` gets its own count. A path that names no prim is counted as 0. With no
schemas, every prim of the range is counted. Paths are matched exactly, so they must be canonical prim paths, such as
the existing paths that :func:`resolve_paths` returns.

Args:
    stage: Address of the native ``ovstage_instance_t`` to query, as for :func:`resolve_paths`. The stage must stay
        alive and must not be destroyed by native code on another thread during the call.
    paths: Canonical prim paths of the prims whose ranges are counted.
    schemas: Applied API schema names that each counted prim must have, such as ``["PhysicsArticulationRootAPI"]``.

Returns:
    A CPU ``warp.array`` of dtype ``int64`` with one entry per prim path, the number of matching prims in its range.

Raises:
    ValueError: If ``stage`` is 0 or a schema name is empty.
    RuntimeError: If the stage cannot be queried.)doc");
}
