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

"""Diagram: The app host serves reads, edits and frames over HTTP."""

from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram

OUTPUT = "docs/isaacsim_libraries/images/isim_7.0_base_concepts_app_host.svg"


def build() -> Diagram:
    """Build the diagram.

    Returns:
        The diagram.
    """
    d = Diagram(
        "The app host serves reads, edits and frames over HTTP",
        key="Thick = crosses a process.",
        sid="ah",
    )
    d.group("browser", 24, 72, 712, 104, "Browser or desktop window")
    panels = d.box("panels", 40, 104, 328, name="Stage and property panels", lines=["read values, send edits"])
    panes = d.box("panes", 392, 104, 328, name="Viewport panes", lines=["show rendered frames"])

    d.group("host", 24, 208, 712, 392, "App host process")
    routes = d.box("routes", 40, 240, 328, name="HTTP routes", code="world-state:read, world-state:write")
    streams = d.box("streams", 392, 240, 328, name="Frame streams", code="JPEG, PNG, or WebRTC video")
    server = d.box("server", 40, 360, 200, name="Simulation server", code="SimulationServer", lines=["in process"])
    edit = d.box(
        "edit",
        264,
        360,
        200,
        name="Edit participant",
        code="ExternalClientParticipant",
        lines=["applies in its activation"],
    )
    rend = d.box("renderer", 520, 360, 200, name="Renderer participant", lines=["renders the stage"])
    world = d.box(
        "world",
        40,
        488,
        424,
        name="World",
        code="Simulation, LocalContext, WorldState",
        lines=["the run and its published values"],
        kind="hi",
    )

    d.edge(
        "http",
        [(panels["cx"], panels["bot"]), (panels["cx"], routes["top"])],
        kind="cross",
        label="HTTP JSON",
        at=(panels["cx"] + 8, 196),
    )
    d.edge(
        "frames-out",
        [(streams["cx"], streams["top"]), (streams["cx"], panes["bot"])],
        kind="cross",
        label="frames",
        at=(streams["cx"] + 8, 196),
    )
    d.edge("read", [(140, routes["bot"]), (140, server["top"])], label="read", at=(148, 336))
    d.edge("write", [(320, routes["bot"]), (320, edit["top"])], label="write", at=(328, 336))
    d.edge(
        "frames", [(rend["cx"], rend["top"]), (rend["cx"], streams["bot"])], label="frames", at=(rend["cx"] + 8, 336)
    )
    d.edge(
        "ctx",
        [(server["cx"], server["bot"]), (server["cx"], world["top"])],
        label="reads the context",
        at=(server["cx"] + 8, 464),
    )
    d.edge(
        "publish", [(edit["cx"], edit["bot"]), (edit["cx"], world["top"])], label="publishes", at=(edit["cx"] + 8, 464)
    )
    d.edge(
        "renders",
        [(world["r"], world["cy"]), (rend["cx"], world["cy"]), (rend["cx"], rend["bot"])],
        label="published state",
        at=(rend["cx"] + 8, 464),
    )
    return d
