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

"""Diagram: Scheduled participants and the controller feedback loop."""

from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram

OUTPUT = "docs/isaacsim_libraries/images/isim_7.0_base_concepts_architecture_runtime.svg"


def build() -> Diagram:
    """Build the diagram.

    Returns:
        The diagram.
    """
    d = Diagram(
        "Scheduled simulation",
        key="Simulation schedules participants. Add SimulationServer to let other processes connect.",
        sid="archrun",
    )
    d.box("sim", 238, 64, 284, name="Simulation", kind="hi")
    d.edge("schedule", [(380, 104), (380, 152)], label="schedules", at=(388, 128))
    d.group("participants", 24, 152, 712, 104, "Participants")
    d.box("physics", 40, 184, 158, name="Physics", lines=["PhysX or Newton"])
    d.box("renderer", 214, 184, 158, name="Renderer", lines=["RTX, OpenGL, Vulkan"])
    d.box("sensor", 388, 184, 158, name="Sensors", lines=["physics or rendered"])
    d.box("controller", 562, 184, 158, name="Controller", lines=["your control code"])
    d.box("state", 104, 304, 552, name="World State", lines=["published participant outputs"])
    d.edge("pose", [(144, 240), (144, 304)], label="writes a pose", at=(152, 284))
    d.edge("read", [(616, 304), (616, 240)], label="reads the pose", at=(608, 284), anchor="end")
    d.edge(
        "command",
        [(680, 240), (680, 400), (80, 400), (80, 240)],
        kind="new",
        label="queues a command that physics applies before its next step",
        at=(380, 388),
        anchor="middle",
    )
    return d
