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

"""Diagram: Pick-and-place feedback loop, once per physics step."""

from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram

OUTPUT = "docs/isaacsim_libraries/images/isim_7.0_base_tut_external_pick_place_state_machine_data_flow.svg"


def build() -> Diagram:
    """Build the diagram.

    Returns:
        The diagram.
    """
    d = Diagram(
        "Pick-and-place feedback loop, once per physics step",
        key="The loop is a PythonParticipant generator; each yield lets the scheduled participants advance.",
        sid="pp",
    )
    d.group("main", 24, 72, 712, 128, "main.py")
    obs = d.box("observe", 40, 104, 200, name="Observe", lines=["joint and hand poses,", "cube poses and speeds"])
    cmd = d.box("command", 520, 104, 200, name="Command", code="RMPflow", lines=["position and", "velocity targets"])
    d.group("fsm", 264, 232, 232, 120, "state_machine.py")
    fsm = d.box(
        "choose",
        280,
        264,
        200,
        name="Choose phase",
        code="PickPlaceStateMachine",
        lines=["guards pick the next phase"],
        kind="hi",
    )
    sim = d.box("simulate", 520, 264, 200, name="Simulate", lines=["physics and rendering", "advance one step"])

    d.edge(
        "guard",
        [(obs["cx"], obs["bot"]), (obs["cx"], fsm["cy"]), (fsm["l"], fsm["cy"])],
        label="GuardInput",
        at=(obs["cx"] + 8, fsm["cy"] - 8),
    )
    d.edge(
        "target",
        [(456, fsm["top"]), (456, cmd["cy"]), (cmd["l"], cmd["cy"])],
        label="phase target, gripper",
        at=(464, 220),
    )
    d.edge("apply", [(cmd["cx"], cmd["bot"]), (cmd["cx"], sim["top"])], label="DOF targets", at=(cmd["cx"] + 8, 240))
    d.edge(
        "next",
        [(sim["cx"], sim["bot"]), (sim["cx"], 392), (64, 392), (64, obs["bot"])],
        label="yield, then the next observation",
        at=(300, 384),
        anchor="middle",
    )
    return d
