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

"""Read expression variables and author undoable root-layer opinions."""

from __future__ import annotations

from dataclasses import dataclass

import omni.kit.commands
from isaacsim.gui.stage_variables.graph_lifecycle import get_edit_block_reason, guard_graph_edit
from pxr import Sdf, Usd

from .discovery import find_variables
from .registry import Variable
from .usd_workaround import guard_expression_variable_edit


@dataclass(frozen=True)
class VariableState:
    """Describe a variable's displayed value and editing availability."""

    variable: Variable
    value: bool | None
    reason: str = ""


def read_variables(
    stage: Usd.Stage | None,
    variables: list[Variable],
    *,
    expression_cache: dict[Sdf.Layer, set[str]] | None = None,
) -> tuple[VariableState, ...]:
    """Read registered variables used in expressions without modifying any layer.

    Args:
        stage: Stage displayed by the viewport.
        variables: Explicitly exposed variables.
        expression_cache: Optional discovery cache; invalidate changed layers before reading.

    Returns:
        Visible states, with mixed defaults represented by a missing value.
    """
    if stage is None or not variables:
        return ()
    root = stage.GetRootLayer()
    root_values = root.expressionVariables
    session_values = stage.GetSessionLayer().expressionVariables
    used_values = {variable.name: [] for variable in variables}
    if expression_cache is None:
        expression_cache = {}
    layers = set(stage.GetUsedLayers())
    for layer in expression_cache.keys() - layers:
        del expression_cache[layer]
    cache = stage._GetPcpCache()
    for layer in layers:
        if layer not in expression_cache:
            expression_cache[layer] = find_variables(layer)
        names = expression_cache[layer] & used_values.keys()
        if not names:
            continue
        # Each layer stack supplies its composed values; ordinary sublayer declarations are not defaults.
        for stack in cache.FindAllLayerStacksUsingLayer(layer):
            values = stack.expressionVariables.GetVariables()
            for name in names:
                used_values[name].append(values.get(name, False))
    states = []
    for variable in variables:
        name = variable.name
        values = used_values[name]
        if not values:
            continue
        if name in session_values:
            values = [session_values[name]]
        elif name in root_values:
            values = [root_values[name]]
        reason = ""
        if any(type(value) is not bool for value in values):
            reason = "Only boolean stage variables can be toggled."
            value = None
        else:
            value = values[0] if all(value == values[0] for value in values) else None
        if name in session_values:
            reason = "A session-layer opinion overrides this variable. Remove it to edit the root-layer value."
        elif not root.permissionToEdit:
            reason = "The root layer is read-only."
        elif not reason:
            reason = get_edit_block_reason(stage)
        states.append(VariableState(variable, value, reason))
    return tuple(states)


class SetStageVariableCommand(omni.kit.commands.Command):
    """Author one boolean root-layer opinion while preserving unrelated variables.

    Args:
        stage: Stage whose root layer receives the opinion.
        variable_name: Expression variable identifier.
        value: Boolean opinion to author.
    """

    def __init__(self, stage: Usd.Stage, variable_name: str, value: bool) -> None:
        if type(value) is not bool:
            raise TypeError("Stage variable toggles require a boolean value.")
        self._layer = stage.GetRootLayer()
        self._stage = stage
        self._name = variable_name
        self._value = value
        values = self._layer.expressionVariables
        self._had_variable = variable_name in values
        self._previous = values.get(variable_name)
        self._had_field = self._layer.HasExpressionVariables()

    def do(self) -> None:
        """Write the opinion directly to the root layer."""
        if not self._layer.permissionToEdit:
            raise RuntimeError("The root layer is read-only.")
        values = dict(self._layer.expressionVariables)
        values[self._name] = self._value
        with guard_graph_edit(self._stage, values):
            with guard_expression_variable_edit(self._stage, self._name, has_override=True):
                self._layer.expressionVariables = values

    def undo(self) -> None:
        """Restore the previous opinion without overwriting other variables."""
        if not self._layer.permissionToEdit:
            raise RuntimeError("The root layer is read-only.")
        values = dict(self._layer.expressionVariables)
        if self._had_variable:
            values[self._name] = self._previous
        else:
            values.pop(self._name, None)
        proposed = values if values or self._had_field else None
        with guard_graph_edit(self._stage, proposed):
            with guard_expression_variable_edit(self._stage, self._name, has_override=self._had_variable):
                if proposed is not None:
                    self._layer.expressionVariables = proposed
                else:
                    self._layer.ClearExpressionVariables()
