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

"""Diagram: Other processes connect to a scheduled simulation."""

from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram

OUTPUT = "docs/isaacsim_libraries/images/isim_7.0_base_concepts_processes.svg"


def build() -> Diagram:
    """Build the diagram.

    Returns:
        The diagram.
    """
    d = Diagram(
        "Other processes connect to a scheduled simulation",
        key="Thick = crosses a process. Purple = needs the server to accept run commands.",
        sid="pr",
    )
    d.group("client", 24, 72, 256, 264, "Client process")
    d.group("host", 312, 72, 424, 264, "Host process runs Simulation")
    rc = d.box(
        "remote-context",
        40,
        112,
        224,
        name="RemoteContext",
        code="make_remote_context()",
        lines=["data and run control"],
    )
    rp = d.box(
        "remote-participant",
        40,
        232,
        224,
        name="Remote participant",
        code="SimulationView",
        lines=["host sets the endpoint rate"],
    )
    srv = d.box(
        "server",
        328,
        112,
        160,
        h=192,
        name="Simulation server",
        code="SimulationServer",
        lines=["serves one simulation", "through its listeners"],
    )
    lc = d.box("local-context", 552, 112, 168, name="LocalContext", code="LocalContext", lines=["host data access"])
    sim = d.box("simulation", 552, 232, 168, name="Simulation", code="Simulation", lines=["schedules activations"])
    d.edge(
        "rc-data",
        [(rc["r"], rc["cy"] - 12), (srv["l"], rc["cy"] - 12)],
        kind="cross",
        label="gRPC",
        at=((rc["r"] + srv["l"]) / 2, rc["cy"] - 20),
        anchor="middle",
    )
    d.edge("rc-control", [(rc["r"], rc["cy"] + 12), (srv["l"], rc["cy"] + 12)], kind="cross new")
    d.edge(
        "rp-steps",
        [(rp["r"], rp["cy"]), (srv["l"], rp["cy"])],
        kind="cross",
        label="gRPC",
        at=((rp["r"] + srv["l"]) / 2, rp["cy"] - 8),
        anchor="middle",
    )
    d.edge(
        "data",
        [(srv["r"], lc["cy"]), (lc["l"], lc["cy"])],
        label="data",
        at=((srv["r"] + lc["l"]) / 2, lc["cy"] - 8),
        anchor="middle",
    )
    d.edge(
        "route",
        [(srv["r"], sim["cy"]), (sim["l"], sim["cy"])],
        label="relays",
        at=((srv["r"] + sim["l"]) / 2, sim["cy"] - 8),
        anchor="middle",
    )
    return d
