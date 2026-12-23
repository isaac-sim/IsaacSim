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

"""Illustrate the five actions in a pick-and-place transfer."""

from typing import Any

from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram

OUTPUT = "docs/isaacsim_libraries/images/isim_7.0_base_tut_external_pick_place_state_machine_phases.svg"


class _Transfer(Diagram):
    """Draw the gripper and cubes below each panel's phase names."""

    @staticmethod
    def _box_lines(it: dict[str, Any]) -> list[tuple[str, str, float, str]]:
        rows = [(it["id"], "t", 37, it["name"])]
        rows.extend((phase, "c", 55 + 14 * row, phase) for row, phase in enumerate(it["lines"]))
        return rows

    def _svg_body(self, sid: str | None = None) -> str:
        marker = f"url(#{sid or self.sid}-reply)"
        return super()._svg_body(sid) + f"""
<g transform="scale(0.666667)">
  <path class="rule" style="stroke-width:2" d="M43 270H187 M263 270H407 M483 270H627 M703 270H847 M923 270H1077"/>
  <g fill="#ee7623" stroke="#ae4d0d" stroke-width="2">
    <rect x="580" y="230" width="40" height="40" rx="2"/>
    <rect x="755" y="230" width="40" height="40" rx="2"/>
    <rect x="980" y="230" width="40" height="40" rx="2"/>
  </g>
  <g fill="#0da6f2" stroke="var(--sd-accent)" stroke-width="2">
    <rect x="95" y="230" width="40" height="40" rx="2"/>
    <rect x="315" y="230" width="40" height="40" rx="2"/>
    <rect x="515" y="179" width="40" height="40" rx="2"/>
    <rect x="755" y="190" width="40" height="40" rx="2"/>
    <rect x="980" y="190" width="40" height="40" rx="2"/>
  </g>
  <g fill="none" stroke="var(--sd-ink)" stroke-width="7" stroke-linecap="round" stroke-linejoin="round">
    <path d="M 80 151 H 150 M 88 154 V 202 M 142 154 V 202"/>
    <path d="M 300 174 H 370 M 311 178 V 248 M 359 178 V 248"/>
    <path d="M 500 145 H 570 M 505 149 V 208 M 565 149 V 208"/>
    <path d="M 740 137 H 810 M 745 141 V 177 M 805 141 V 177"/>
    <path stroke="var(--sd-ok)" d="M 1038 181 L 1052 195 L 1077 162"/>
  </g>
  <g marker-end="{marker}">
    <path class="e reply" style="stroke-width:2" d="M 170 157 V 218"/>
    <path class="e reply" style="stroke-width:2" d="M 570 190 C 586 175 600 190 600 228"/>
    <path class="e reply" style="stroke-width:2" d="M 828 191 V 142"/>
  </g>
</g>"""


def build() -> Diagram:
    """Show the gripper motion and state-machine phases for each action.

    Returns:
        Five illustrated panels in execution order.
    """
    diagram = _Transfer(
        "",
        width=747,
        desc="The robot grasps the blue cube, places it on the orange cube, retreats and waits for the stack to settle.",
        sid="pick-place-phases",
    )
    actions = (
        ("Approach", "approach_pick", "descend_pick"),
        ("Grasp", "grasp"),
        ("Carry", "lift", "approach_place", "descend_place"),
        ("Release", "release", "retreat"),
        ("Settle", "settle", "done"),
    )
    for index, (action, *phases) in enumerate(actions):
        x = (15 + index * 220) * 2 / 3
        width = 140 if action == "Settle" else 200 * 2 / 3
        diagram.box(action, x, 13, width, 190, name=action, lines=phases)
        if index:
            diagram.edge("to-" + action, [(x - 40 / 3, 123), (x, 123)])
    return diagram
