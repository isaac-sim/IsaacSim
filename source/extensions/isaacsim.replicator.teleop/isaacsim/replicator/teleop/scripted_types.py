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

"""Dictionary contracts for scripted teleop contexts and arm move reports.

These annotations describe the existing mapping API; they do not wrap contexts
or change report serialization. Asset-specific specifications and measured
workspace diagnostics remain extensible mappings.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from typing import TYPE_CHECKING, Any, Literal, NotRequired, TypedDict

if TYPE_CHECKING:
    import numpy as np
    from isaacsim.core.experimental.prims import Articulation, RigidPrim

    from .controllers import FloatingRigidBodyController, GraspController, IKValidationResult, RobotIKController
    from .markers_manager import MarkersManager
    from .teleop_manager import TeleopManager
    from .visual_cues_manager import VisualCuesManager

# Order matters: `ARM_MOVE_STATUSES` derives from it and ranks aggregate verdicts.
ArmMoveStatus = Literal["tracked", "unreachable", "singular", "limited", "untracked"]


class ArmContext(TypedDict):
    """Configured arm handles and measurements returned by scripted setup."""

    assignments: dict[str, str]
    paths: dict[str, dict[str, str]]
    active_sides: tuple[str, ...]
    controller: RobotIKController
    specs: dict[str, Mapping[str, Any]]
    validation: dict[str, IKValidationResult]
    robots: dict[str, Articulation]
    ee_links: dict[str, RigidPrim]
    ee_link_indices: dict[str, int]
    ee_rotation_offsets: dict[str, Sequence[float]]
    settle_steps: dict[str, int | None]
    home_joint_positions: dict[str, dict[str, float]]
    workspace: dict[str, dict[str, Any]]
    workspace_issues: dict[str, str]
    tool_to_tcp: dict[str, np.ndarray]
    grasp: NotRequired[GraspController]
    grasp_sides: NotRequired[tuple[str, ...]]
    grasp_dof_names: NotRequired[dict[str, list[str]]]
    grasp_dof_indices: NotRequired[dict[str, list[int]]]


class FloatingGripperContext(TypedDict):
    """Managers and body handles returned by floating-gripper setup."""

    assignments: dict[str, str | Mapping[str, Any]]
    paths: dict[str, dict[str, str]]
    active_sides: tuple[str, ...]
    markers: MarkersManager
    floating: FloatingRigidBodyController
    grasp: GraspController
    manager: TeleopManager
    visual_cues: VisualCuesManager | None
    handles: dict[str, RigidPrim]
    grasp_sides: tuple[str, ...]


class ArmSideMoveReport(TypedDict):
    """One arm's tracking verdict and its measurements."""

    status: ArmMoveStatus
    position_error: float
    orientation_error: float
    commanded_distance: float
    solver: str
    arm_dof_names: list[str]
    arm_dof_indices: list[int]
    diagnostics: dict[str, Any]


class ArmMoveReport(TypedDict):
    """Aggregate tracking verdict returned by an arm move."""

    status: ArmMoveStatus
    reached: bool
    position_error: float
    orientation_error: float
    commanded_distance: float
    position_tolerance: float
    orientation_tolerance: float
    sample_count: int
    completed_samples: int
    steps: int
    settle_steps: int
    arms: dict[str, ArmSideMoveReport]
