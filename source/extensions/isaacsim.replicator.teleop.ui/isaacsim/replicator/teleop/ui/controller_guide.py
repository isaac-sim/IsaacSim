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

"""Shared controller explanations for setup and the Teleop controls."""

from __future__ import annotations

from dataclasses import dataclass

import omni.ui as ui

from .ui_helpers import CLR_DIM


@dataclass(frozen=True)
class ControllerGuide:
    """A short purpose and an optional explanation of motion and setup prerequisites."""

    summary: str
    details: str


CONTROLLER_GUIDES = {
    "attachment": ControllerGuide(
        "Checks the fixed-joint connection between an arm and a gripper asset.",
        "Select the arm and the Xform containing all gripper links. The arm may have a fixed base; "
        "the gripper must not retain an extra world mount. This checks the attachment without configuring IK or Grasp.",
    ),
    "floating": ControllerGuide(
        "Moves a dynamic rigid body and assets attached to it.",
        "Floating commands linear and angular velocity. A fixed-jointed asset follows the body. "
        "Prepare collision shapes, mass, and joint attachments in the asset.",
    ),
    "ik": ControllerGuide(
        "Positions a tool through the arm's joints.",
        "Needs rigid-body links and a movable joint chain to the chosen tool body. Author missing articulation "
        "topology and joint drives in the asset.\n\n"
        "The root and tool body must belong to the same connected arm. Most solvers need a fixed base; validate binding and "
        "motion during playback.",
    ),
    "grasp": ControllerGuide(
        "Controls driven finger joints.",
        "Needs enabled, driven revolute or prismatic joints and a matching grasp map. Author joint drives and "
        "limits in the asset; mimic joints follow their driver.\n\n"
        "This controls finger closure. Review collision shapes and contact settings before testing a grasp.",
    ),
    "base": ControllerGuide(
        "Moves a robot base or tracking origin.",
        "Teleport moves the selected prim and its transform hierarchy. Velocity needs an enabled dynamic body "
        "or free articulation root; physically connected bodies follow. Auto chooses the supported mode.\n\n"
        "Author collision shapes for ground contact. Locomotion does not actuate wheel joints.",
    ),
    "articulation": ControllerGuide(
        "Checks the links and joints of an articulation.",
        "Reads links, joints, ownership, and world-anchor relationships. Author missing or disconnected "
        "topology in the asset. This inspection does not create an articulation or command motion.",
    ),
}


def build_controller_guide(kind: str) -> tuple[ui.Label, ui.Label]:
    """Show what to select first and keep authoring guidance expandable.

    Args:
        kind: Controller kind described by the setup checks.

    Returns:
        Summary and detail labels, which the setup selector can update together.
    """
    guide = CONTROLLER_GUIDES[kind]
    summary = ui.Label(guide.summary, height=0, word_wrap=True, style={"color": 0xFFCCCCCC})
    with ui.CollapsableFrame("Selection and authoring tips", collapsed=True, height=0):
        details = ui.Label(guide.details, height=0, word_wrap=True, style={"color": CLR_DIM})
    return summary, details
