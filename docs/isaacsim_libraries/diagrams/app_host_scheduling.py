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

"""Diagram: Requests queue work; the run loop owns the simulation."""

from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram

OUTPUT = "source/libraries/isaacsim/application/host/docs/images/app_host_scheduling.svg"


def build() -> Diagram:
    """Build the diagram.

    Returns:
        The diagram.
    """
    d = Diagram(
        "Requests queue work; the run loop owns the simulation",
        key="Lower pipeline positions run first in each step: capture 1, clock 50, renderer 100.",
        sid="hs",
    )
    http = d.box("http", 24, 72, 160, name="HTTP threads", lines=["one per request"])
    routes = d.box("routes", 232, 72, 208, name="Routes", code="Router, AppHost routes")
    edits = d.box("edits", 232, 184, 208, name="Scene edits", code="StageAccess, ViewportSet")
    inbox = d.box("inbox", 528, 184, 208, name="Command inbox", code="CommandInbox")
    queue = d.box(
        "queue", 232, 304, 208, name="Scene command queue", code="SceneCommands", lines=["capture participant"]
    )
    host = d.box(
        "host",
        528,
        304,
        208,
        name="Run loop",
        code="SimulationHost",
        lines=["owner thread: step, pace,", "suspend"],
        kind="hi",
    )

    d.edge("route", [(http["r"], http["cy"]), (routes["l"], routes["cy"])], label="route")
    d.edge("to-edits", [(routes["cx"], routes["bot"]), (routes["cx"], edits["top"])])
    d.edge("to-inbox", [(routes["r"], routes["cy"]), (inbox["cx"], routes["cy"]), (inbox["cx"], inbox["top"])])
    d.edge("queue-writes", [(edits["cx"], edits["bot"]), (edits["cx"], queue["top"])], label="queue writes")
    d.edge("submit", [(inbox["cx"], inbox["bot"]), (inbox["cx"], host["top"])], label="submit verbs")
    d.edge("activations", [(host["l"], 344), (queue["r"], 344)], label="activations")

    d.group("world", 24, 448, 712, 120, "World")
    ctx = d.box("ctx", 40, 480, 128, name="Context", code="LocalContext")
    sim = d.box("sim", 184, 480, 128, name="Simulation", lines=["schedules steps"])
    clock = d.box("clock", 336, 480, 128, name="Clock", code="SimulationClock")
    phys = d.box("physics", 480, 480, 104, name="Physics")
    rend = d.box("renderer", 600, 480, 120, name="Renderer", lines=["OpenGL or OVRTX"])
    d.edge("p1", [(clock["r"], 500), (phys["l"], 500)])
    d.edge("p2", [(phys["r"], 500), (rend["l"], 500)])

    d.edge(
        "reads",
        [(http["cx"], http["bot"]), (http["cx"], ctx["top"])],
        label="World State and",
        at=(http["cx"] + 8, 272),
    )
    d.label("reads-2", http["cx"] + 8, 288, "context reads, any time", quiet=False)
    d.edge(
        "steps",
        [(host["cx"], host["bot"]), (host["cx"], 424), (sim["cx"], 424), (sim["cx"], sim["top"])],
        label="steps",
        at=(sim["cx"] + 8, 416),
    )
    return d
