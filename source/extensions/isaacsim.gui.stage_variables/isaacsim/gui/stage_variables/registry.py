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

"""Select exposed expression variables independently of their value editors."""

from __future__ import annotations

from dataclasses import dataclass

__all__ = ["register_variable", "unregister_variable"]


@dataclass(frozen=True)
class Variable:
    """Describe presentation metadata for an exposed stage variable."""

    name: str
    label: str
    tooltip: str


class Registry:
    """Store explicitly exposed variables and a revision for UI refresh."""

    def __init__(self) -> None:
        self.variables: dict[str, Variable] = {}
        self.revision = 0

    def register(self, name: str, label: str, tooltip: str) -> None:
        if not isinstance(name, str) or not name or not name.isidentifier():
            raise ValueError("Variable names must be nonempty identifiers.")
        if not isinstance(label, str) or not isinstance(tooltip, str):
            raise TypeError("Variable labels and tooltips must be strings.")
        self.variables[name] = Variable(name, label or name, tooltip)
        self.revision += 1

    def unregister(self, name: str) -> None:
        if self.variables.pop(name, None) is not None:
            self.revision += 1


_registry = Registry()
_registry.register("ROS", "ROS", "Include the stage's ROS configuration.")


def register_variable(name: str, *, label: str = "", tooltip: str = "") -> None:
    """Register a variable for display when expressions in the open stage use it.

    Re-registering updates presentation without changing the stage. Call on Kit's main thread.

    Args:
        name: USD expression variable identifier.
        label: Display label; an empty label uses the variable name.
        tooltip: Explanation shown when hovering over the variable's control.
    """
    _registry.register(name, label, tooltip)


def unregister_variable(name: str) -> None:
    """Remove a variable from the UI without changing the stage.

    Args:
        name: Registered variable identifier; missing names are ignored.
    """
    _registry.unregister(name)
