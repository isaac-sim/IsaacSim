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

"""Diagram: Direct calls from an application loop."""

from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram

OUTPUT = "docs/isaacsim_libraries/images/isim_7.0_base_concepts_architecture_direct.svg"


def build() -> Diagram:
    """Build the diagram.

    Returns:
        The diagram.
    """
    d = Diagram(
        "Direct simulation",
        key="Your application chooses which calls to make, in what order, and how often.",
        sid="archdirect",
    )
    d.box("app", 238, 64, 284, name="Your application loop", kind="hi")
    d.edge("call", [(380, 104), (380, 152)], label="calls", at=(388, 128))
    d.group("apis", 24, 152, 712, 208, "Examples of direct calls")
    d.box(
        "physics",
        40,
        184,
        332,
        name="Physics",
        code="isaacsim.physics.manager.simulate",
        lines=["advance physics by one step"],
    )
    d.box("renderer", 388, 184, 332, name="Renderer", code="StageRenderer.render", lines=["render a frame"])
    d.box("sensor", 40, 272, 332, name="Sensors", code="ImuModel.measure", lines=["compute a reading from body state"])
    d.box(
        "controller",
        388,
        272,
        332,
        name="Controller",
        code="DifferentialDriveController.forward",
        lines=["compute wheel velocity targets"],
    )
    return d
