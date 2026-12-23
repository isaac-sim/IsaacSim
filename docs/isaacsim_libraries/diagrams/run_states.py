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

"""Diagram: A simulation pauses between runs and ends in a terminal state."""

from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram

OUTPUT = "docs/isaacsim_libraries/images/isim_7.0_base_concepts_run_states.svg"


def build() -> Diagram:
    """Build the diagram.

    Returns:
        The diagram.
    """
    d = Diagram(
        "A simulation pauses between runs and ends in a terminal state",
        key="From any nonterminal state, stop() completes the run and fail() ends it with a failure.",
        sid="rs",
    )
    d.group("active", 8, 56, 744, 152, "Nonterminal states")
    created = d.box("created", 24, 96, 176, name="CREATED", lines=["after make_simulation()"])
    paused = d.box("paused", 296, 96, 160, name="PAUSED", lines=["between runs"])
    running = d.box("running", 568, 96, 168, name="RUNNING", lines=["also while pausing"], kind="hi")
    completed = d.box("completed", 296, 272, 160, name="COMPLETED", lines=["terminal"], kind="ok")
    failed = d.box("failed", 568, 272, 168, name="FAILED", lines=["terminal"], kind="bad")
    y_go, y_back = paused["cy"] - 12, paused["cy"] + 12
    d.edge("create", [(created["r"], paused["cy"]), (paused["l"], paused["cy"])], label="create()")
    d.edge(
        "start",
        [(paused["r"], y_go), (running["l"], y_go)],
        label="play(), step(), step_to(), run_until()",
        at=((paused["r"] + running["l"]) / 2, paused["top"] - 8),
        anchor="middle",
    )
    d.edge(
        "pause",
        [(running["l"], y_back), (paused["r"], y_back)],
        kind="reply",
        label="target reached, or pause()",
        at=((paused["r"] + running["l"]) / 2, paused["bot"] + 18),
        anchor="middle",
    )
    d.edge(
        "stop",
        [(paused["cx"], 208), (paused["cx"], completed["top"])],
        label="stop()",
        at=(paused["cx"] + 8, 232),
    )
    d.edge(
        "fail",
        [(running["cx"], 208), (running["cx"], failed["top"])],
        label="fail(), error or timeout",
        at=(running["cx"] - 8, 232),
        anchor="end",
    )
    return d
