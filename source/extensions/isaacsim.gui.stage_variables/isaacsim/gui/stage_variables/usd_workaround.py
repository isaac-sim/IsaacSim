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

"""Temporary guard for USD's expression-variable override-source invalidation bug.

Remove this module and unwrap its two command call sites when the composition
regression tests pass without it. Keep those behavior tests after removal.
"""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import contextmanager

from pxr import Usd


@contextmanager
def guard_expression_variable_edit(stage: Usd.Stage, name: str, *, has_override: bool) -> Iterator[None]:
    """Rebuild dependent referenced stacks when adding or removing a root override.

    Args:
        stage: Stage being edited.
        name: Changed expression variable.
        has_override: Whether the root will author this variable after the edit.

    Yields:
        Control to the root-layer metadata edit.
    """
    root = stage.GetRootLayer()
    if (name in root.expressionVariables) == has_override:
        yield
        return

    # Retain every used layer across muting, including unsaved and anonymous contents.
    layers = stage.GetUsedLayers()
    cache = stage._GetPcpCache()
    stacks = {stack for layer in layers for stack in cache.FindAllLayerStacksUsingLayer(layer)}
    identifiers = sorted(
        {
            stack.identifier.rootLayer.identifier
            for stack in stacks
            if name in stack.expressionVariableDependencies
            and stack.identifier.rootLayer != root
            and not stage.IsLayerMuted(stack.identifier.rootLayer.identifier)
        }
    )
    if not identifiers:
        yield
        return

    # A post-write retry is too late: mixed/undefined defaults can crash inside the write itself.
    # Recompose only dependent references; do not reload layers or change asset opinions.
    try:
        stage.MuteAndUnmuteLayers(identifiers, [])
        yield
    finally:
        stage.MuteAndUnmuteLayers([], identifiers)
