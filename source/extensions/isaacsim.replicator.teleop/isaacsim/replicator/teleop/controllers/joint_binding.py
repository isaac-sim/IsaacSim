# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Unambiguous USD-joint to articulation-column binding."""

from __future__ import annotations

from collections import Counter


def bind_joint_paths(robot: object, joint_paths: list[str]) -> list[int]:
    """Prefer coherent exact paths, falling back only to unique runtime DOF names.

    Assembled assets can expose incomplete USD metadata before physics starts.
    A path table is used only when its length and names agree with DOF order.
    An ambiguous leaf name is never used to choose between two arms.
    """
    import isaacsim.core.experimental.utils.app as app_utils

    if app_utils.is_playing() and callable(getattr(robot, "get_dof_positions", None)):
        try:
            # The first tensor read refreshes SDK paths/names from the physics
            # articulation; pre-play USD metadata may omit assembled/duplicate DOFs.
            robot.get_dof_positions()
        except (AssertionError, RuntimeError) as exc:
            raise ValueError("Live articulation tensor metadata is unavailable") from exc
    native_paths = (
        callable(getattr(robot, "is_physics_tensor_entity_valid", None)) and robot.is_physics_tensor_entity_valid()
    )
    try:
        names = list(robot.dof_names)
    except (AttributeError, TypeError, RuntimeError, AssertionError) as exc:
        raise ValueError("Articulation DOF metadata is unavailable; verify native binding during simulation") from exc
    try:
        rows = robot.dof_paths
        paths = [str(path) for path in rows[0]]
    except (AttributeError, IndexError, TypeError, RuntimeError, AssertionError):
        paths = []
    coherent = (
        len(paths) == len(names)
        and len(set(paths)) == len(paths)
        and all(path.startswith("/") for path in paths)
        and (native_paths or all(path.rsplit("/", 1)[-1] == name for path, name in zip(paths, names)))
    )
    counts = Counter(names)
    result = []
    for path in joint_paths:
        if coherent:
            if path not in paths:
                raise ValueError(f"Joint '{path}' is not in the selected articulation's DOF paths")
            result.append(paths.index(path))
            continue
        name = path.rsplit("/", 1)[-1]
        aliases = [value for value in names if value.startswith(name + "_") and value[len(name) + 1 :].isdigit()]
        if counts[name] != 1 or aliases:
            reason = "Ambiguous" if counts[name] > 1 or aliases else "Missing"
            raise ValueError(
                f"Cannot bind joint '{path}': {reason} DOF metadata ({counts[name]} matching names) and no coherent exact path"
            )
        result.append(names.index(name))
    if len(set(result)) != len(result):
        raise ValueError(f"Different USD joints resolved to the same articulation DOF: names={names}, paths={paths}")
    return result
