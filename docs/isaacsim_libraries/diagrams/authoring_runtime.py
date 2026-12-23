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

"""Diagram: Author a stage, then a simulation runs on it."""

from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram

OUTPUT = "docs/isaacsim_libraries/images/isim_7.0_base_concepts_authoring_runtime.svg"


def build() -> Diagram:
    """Build the diagram.

    Returns:
        The diagram.
    """
    d = Diagram(
        "Author a stage, then a simulation runs on it",
        key="Authoring ends at the first start. Purple = the path that skips OpenUSD.",
        sid="ar",
    )
    code = d.box("code", 280, 64, 200, name="Your code", lines=["authoring or loading"])

    d.group("authoring", 24, 176, 296, 232, "OpenUSD")
    ou = d.box("openusd", 40, 216, 264, name="OpenUSD stage", lines=["editable and savable"])
    src = d.box("usd", 40, 328, 264, name="USD file or string", lines=["or a new stage"])
    d.edge("open", [(src["cx"], src["top"]), (ou["cx"], ou["bot"])], label="create, open", at=(src["cx"] + 8, 316))

    d.group("runtime", 440, 176, 296, 232, "OVStage")
    stage = d.box("stage", 456, 216, 264, name="OVStage stage", lines=["editable until first start"], kind="hi")
    sim = d.box("sim", 456, 328, 264, name="Simulation", lines=["runs participants on the stage"])
    d.edge("runs-on", [(sim["cx"], sim["top"]), (stage["cx"], stage["bot"])], label="runs on", at=(sim["cx"] + 8, 316))

    d.edge(
        "finalize",
        [(ou["r"], ou["cy"]), (stage["l"], stage["cy"])],
        label="finalize",
        at=((ou["r"] + stage["l"]) / 2, ou["cy"] - 8),
        anchor="middle",
    )
    d.edge(
        "author",
        [(code["l"], code["cy"]), (ou["cx"], code["cy"]), (ou["cx"], ou["top"])],
        label="author",
        at=(ou["cx"] + 8, 160),
    )
    d.edge(
        "direct",
        [(code["r"], code["cy"]), (stage["cx"], code["cy"]), (stage["cx"], stage["top"])],
        kind="new",
        label="author or load a file or string",
        at=(stage["cx"] - 8, 160),
        anchor="end",
    )
    return d
