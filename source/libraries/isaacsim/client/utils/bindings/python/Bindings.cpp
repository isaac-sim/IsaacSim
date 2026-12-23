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

#include "isaacsim/client/utils/Prim.hpp"
#include "isaacsim/client/utils/Semantics.hpp"

#include <nanobind/nanobind.h>
#include <nanobind/stl/function.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/unordered_map.h>
#include <nanobind/stl/variant.h>
#include <nanobind/stl/vector.h>

namespace nb = nanobind;
using namespace isaacsim::client::utils;

NB_MODULE(_bindings, m)
{
    m.doc() = R"doc(Provide prim traversal and semantic-label utilities over a simulation data context.

Calls execute synchronously and retain the Python GIL. Failed context operations raise ``StatusError``.
)doc";
    // isaacsim.common.interfaces registers the context base type; isaacsim.common.exceptions the StatusError
    // translator.
    nb::module_::import_("isaacsim.common.interfaces");
    nb::module_::import_("isaacsim.common.exceptions");

    // Prim.hpp
    m.def("find_matching_prim_paths", &findMatchingPrimPaths, nb::arg("context"), nb::arg("path"), nb::kw_only(),
          nb::arg("traverse") = false,
          R"doc(Find prim paths in the context that match a path expression.

For a literal path, ``traverse`` includes descendants. For a pattern, ``traverse`` chooses between matching each
path segment level by level and matching the expression against every prim path. The traversing match is anchored
at the start of the path only, so it is a prefix match: ``"/World/Cub."`` also returns ``"/World/Cube_01"`` and every
descendant of ``"/World/Cube"``.

Args:
    context: Simulation context.
    path: Literal USD prim path or regular-expression pattern.
    traverse: Whether to traverse descendants for a literal path or match a pattern against the full stage.

Returns:
    Matching prim paths in stage traversal order. A literal path that does not exist without ``traverse``, or a
    pattern that is not a valid regular expression, returns an empty list. A literal path that does not exist with
    ``traverse`` falls through to the prefix match, so ``"/World/Cube"`` returns ``"/World/Cube_01"`` and its
    descendants when ``"/World/Cube"`` itself is absent.

Raises:
    StatusError: If a context read fails for a reason other than a missing prim.
)doc");
    m.def("get_all_matching_child_prims", &getAllMatchingChildPrims, nb::arg("context"), nb::arg("path"), nb::kw_only(),
          nb::arg("predicate"), nb::arg("include_self") = false, nb::arg("max_depth") = nb::none(),
          R"doc(Get all matching prims in a subtree using breadth-first traversal.

The predicate is called synchronously with each visited prim path. Depth is measured from ``path`` even when the
root is excluded.

Args:
    context: Simulation context.
    path: USD path of the subtree root in the context.
    predicate: Callable that returns whether to include a visited prim path.
    include_self: Whether to test the subtree root.
    max_depth: Maximum depth to visit relative to the root, or ``None`` for unlimited traversal.

Returns:
    Matching prim paths in breadth-first order.

Raises:
    StatusError: If the context fails, for example because ``path`` does not exist and its children are read (always
        when ``include_self`` is false). With ``include_self`` true, a nonexistent ``path`` is passed to ``predicate``
        unchecked, and no error is raised when no children are read (``max_depth`` is 0).
)doc");
    m.def("get_first_matching_child_prim", &getFirstMatchingChildPrim, nb::arg("context"), nb::arg("path"),
          nb::kw_only(), nb::arg("predicate"), nb::arg("include_self") = false, nb::arg("max_depth") = nb::none(),
          R"doc(Get the first matching prim in a subtree using breadth-first traversal.

The predicate is called synchronously with each visited prim path. Depth is measured from ``path`` even when the
root is excluded.

Args:
    context: Simulation context.
    path: USD path of the subtree root in the context.
    predicate: Callable that returns whether to select a visited prim path.
    include_self: Whether to test the subtree root first.
    max_depth: Maximum depth to visit relative to the root, or ``None`` for unlimited traversal.

Returns:
    First matching prim path, or ``None`` if no prim matches.

Raises:
    StatusError: If the context fails, for example because ``path`` does not exist and its children are read (always
        when ``include_self`` is false). With ``include_self`` true, a nonexistent ``path`` is passed to ``predicate``
        unchecked, and no error is raised when no children are read (``max_depth`` is 0, or ``predicate`` accepts
        ``path``).
)doc");
    m.def("get_first_matching_parent_prim", &getFirstMatchingParentPrim, nb::arg("context"), nb::arg("path"),
          nb::kw_only(), nb::arg("predicate"), nb::arg("include_self") = false,
          R"doc(Get the first matching ancestor of a prim.

Walk toward the stage pseudoroot and call the predicate synchronously for each visited path. The pseudoroot is not
tested or returned.

Args:
    context: Simulation context.
    path: USD prim path whose ancestors to search in the context.
    predicate: Callable that returns whether to select a visited prim path.
    include_self: Whether to test ``path`` before its ancestors.

Returns:
    First matching prim path, or ``None`` if no ancestor matches.

Raises:
    StatusError: If the context fails, for example because a prim does not exist.
)doc");
    // Semantics.hpp
    m.def("add_labels", &addLabels, nb::arg("context"), nb::arg("path"), nb::kw_only(), nb::arg("labels"),
          nb::arg("taxonomy") = "class",
          R"doc(Add unique semantic labels to a prim under a taxonomy.

Apply the semantic-label schema when needed and preserve existing labels. Descendants are not modified.

Args:
    context: Simulation context.
    path: USD path of the target prim in the context.
    labels: Label or labels to add.
    taxonomy: Taxonomy under which to store the labels.

Raises:
    StatusError: If the context does not implement IPrim (NOT_SUPPORTED), or if the context fails, for example
        because a prim does not exist.
)doc");
    m.def("get_labels", &getLabels, nb::arg("context"), nb::arg("path"), nb::kw_only(),
          nb::arg("include_descendants") = false,
          R"doc(Get semantic labels grouped by taxonomy.

When descendants are included, concatenate their labels in traversal order; labels repeated across prims remain in
the result.

Args:
    context: Simulation context.
    path: USD path of the target prim in the context.
    include_descendants: Whether to aggregate labels from the complete subtree.

Returns:
    Taxonomy names mapped to their ordered label lists.

Raises:
    StatusError: If the context fails, for example because a prim does not exist, or if a labels attribute does not
        hold string lists (INVALID_ARGUMENT).
)doc");
    m.def("remove_labels", &removeLabels, nb::arg("context"), nb::arg("path"), nb::kw_only(), nb::arg("labels"),
          nb::arg("taxonomy") = nb::none(), nb::arg("include_descendants") = false,
          R"doc(Remove selected semantic labels from a prim or subtree.

Keep semantic taxonomy schemas applied even when their label lists become empty. Only the labels of prims that lose
a label are written.

Args:
    context: Simulation context.
    path: USD path of the target prim in the context.
    labels: Label or labels to remove.
    taxonomy: Taxonomy to modify, or ``None`` to modify every taxonomy.
    include_descendants: Whether to apply the removal to the complete subtree.

Raises:
    StatusError: If the context fails, for example because a prim does not exist.
)doc");
    m.def("remove_all_labels", &removeAllLabels, nb::arg("context"), nb::arg("path"), nb::kw_only(),
          nb::arg("remove_taxonomies") = false, nb::arg("include_descendants") = false,
          R"doc(Remove all semantic labels from a prim or subtree.

Args:
    context: Simulation context.
    path: USD path of the target prim in the context.
    remove_taxonomies: Whether to remove semantic taxonomy schemas as well as their labels.
    include_descendants: Whether to apply the removal to the complete subtree.

Raises:
    StatusError: If ``remove_taxonomies`` is True, a visited prim has labels, and the context does not
        implement IPrim (NOT_SUPPORTED), or if the context fails, for example because a prim does not exist.
)doc");
}
