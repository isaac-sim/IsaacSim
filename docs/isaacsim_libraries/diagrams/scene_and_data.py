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

"""Diagram: A simulation runs on an OVStage stage and publishes into World State."""

from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram

OUTPUT = "docs/isaacsim_libraries/images/isim_7.0_base_concepts_scene_and_data.svg"


def build() -> Diagram:
    """Build the diagram.

    Returns:
        The diagram.
    """
    d = Diagram(
        "A simulation runs on an OVStage stage and publishes into World State",
        key="Arrows show calls and data flow. Purple = engine reads and commands that physics applies.",
        sid="sad",
    )
    app = d.box("app", 24, 80, 160, name="Application code", lines=["user script or service"])
    prims = d.box("prims", 288, 80, 184, name="Client prims", code="RigidBody, Articulation", lines=["typed wrappers"])
    ctx = d.box("context", 576, 80, 160, name="Context", code="LocalContext", lines=["one data API"], kind="hi")
    d.edge("wrap", [(app["r"], prims["cy"]), (prims["l"], prims["cy"])], label="wrap, define")
    d.edge("access", [(prims["r"], prims["cy"]), (ctx["l"], ctx["cy"])], label="read, write")

    d.group("simulation", 24, 200, 712, 264, "Simulation")
    ws = d.box("ws", 200, 240, 184, name="World State", code="WorldState", lines=["values on the stage"], kind="ok")
    stage = d.box(
        "stage", 200, 360, 184, name="OVStage stage", code="isaacsim.usd.ovstage", lines=["the simulation's stage"]
    )
    d.edge("storage", [(292, ws["bot"]), (292, stage["top"])], label="stored on", at=(300, 340))
    parts = d.box("participants", 528, 240, 192, name="Participants", lines=["physics, sensors,", "controllers"])
    sim = d.box("sim", 528, 360, 192, name="Simulation", code="Simulation", lines=["schedules activations"])

    d.edge(
        "runs-on",
        [(sim["l"], sim["cy"]), (stage["r"], stage["cy"])],
        label="runs on",
        at=((stage["r"] + sim["l"]) / 2, sim["cy"] - 8),
        anchor="middle",
    )
    d.edge(
        "activates", [(sim["cx"], sim["top"]), (parts["cx"], parts["bot"])], label="activates", at=(sim["cx"] + 8, 340)
    )
    d.edge(
        "publishes",
        [(parts["l"], parts["cy"]), (ws["r"], ws["cy"])],
        label="publish",
        at=((ws["r"] + parts["l"]) / 2, ws["cy"] - 8),
        anchor="middle",
    )
    d.edge(
        "reads",
        [(600, ctx["bot"]), (600, 176), (ws["cx"], 176), (ws["cx"], ws["top"])],
        label="reads during a run",
        at=(ws["cx"] + 8, 220),
    )
    d.edge(
        "engine",
        [(704, ctx["bot"]), (704, parts["top"])],
        kind="new",
        label="engine data (physics)",
        at=(696, 192),
        anchor="end",
    )
    return d
