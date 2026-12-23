# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Conservative cleanup of empty override scaffolding in routed layers."""

from __future__ import annotations

from pxr import Sdf


def remove_empty_overrides(layer: Sdf.Layer) -> int:
    """Remove opinion-free override chains while preserving the default prim.

    Definitions, property declarations, variants and all authored metadata remain
    intact, as do the ancestors needed to carry them. Only namespace scaffolding
    with no authored fields except ``specifier = over`` is removed. This does not
    inspect or modify referenced or sublayer content.

    Args:
        layer: The local layer to clean before saving routed output.

    Returns:
        Number of empty prim specs removed.
    """
    removed = 0
    default_path = Sdf.Path.absoluteRootPath.AppendChild(layer.defaultPrim) if layer.defaultPrim else None

    def prune(prim: Sdf.PrimSpec) -> None:
        nonlocal removed
        for child in list(prim.nameChildren.values()):
            prune(child)
        for variant_set in prim.variantSets.values():
            for variant in variant_set.variants.values():
                for child in list(variant.primSpec.nameChildren.values()):
                    prune(child)
        if (
            prim.path != default_path
            and prim.specifier == Sdf.SpecifierOver
            and set(prim.ListInfoKeys()) == {"specifier"}
            and not prim.properties
            and not prim.nameChildren
            and not prim.variantSets
        ):
            if prim.nameParent is None:
                del layer.rootPrims[prim.name]
            else:
                del prim.nameParent.nameChildren[prim.name]
            removed += 1

    with Sdf.ChangeBlock():
        for prim in list(layer.rootPrims):
            prune(prim)
    return removed
