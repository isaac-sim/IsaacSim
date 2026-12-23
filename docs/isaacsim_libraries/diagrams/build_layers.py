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

"""Diagram: Each build layer starts the next and owns one kind of input."""

from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram

OUTPUT = "docs/isaacsim_libraries/images/isim_7.0_base_development_build_layers.svg"


def build() -> Diagram:
    """Build the diagram.

    Returns:
        The diagram.
    """
    d = Diagram(
        "Each build layer starts the next and owns one kind of input",
        key="Left: the programs that run, top to bottom. Right: what each one prepares or writes.",
        sid="bl",
    )
    L, R, W, RW = 40, 456, 328, 264
    rows = [72, 176, 280, 384, 488]
    left = [
        ("launcher", "Launcher", "build.sh, build.bat", "passes the command line on"),
        ("bootstrap", "Pixi bootstrap", "tools/pixi.sh", "starts the pinned Pixi"),
        ("runner", "Environment runner", "tools/pixi_run.py", "picks environments, then the target"),
        ("driver", "Library build driver", "source/libraries/tools/build.py", "runs each build step in order"),
        ("cmake", "CMake and Ninja", "source/libraries", "configure and compile the modules"),
    ]
    right = {
        "bootstrap": ("pixi-bin", "Pixi release", "_build/cache/pixi", "downloaded, SHA-256 checked"),
        "runner": ("envs", "Pixi environments", ".pixi/envs", "locked by pixi.lock"),
        "driver": ("packman", "Packman dependencies", "deps/*.packman.xml", "native packages"),
        "cmake": ("tree", "Build tree", "_build/isaacsim-libraries-release", "binaries and staged Python"),
    }
    labels = {"bootstrap": "downloads", "runner": "installs", "driver": "pulls", "cmake": "writes"}
    boxes = {}
    for y, (bid, name, code, line) in zip(rows, left, strict=True):
        boxes[bid] = d.box(bid, L, y, W, name=name, code=code, lines=[line])
        if bid in right:
            rid, rname, rcode, rline = right[bid]
            rb = d.box(rid, R, y, RW, name=rname, code=rcode, lines=[rline])
            b = boxes[bid]
            d.edge(
                bid + "-uses",
                [(b["r"], b["cy"]), (rb["l"], b["cy"])],
                label=labels[bid],
                at=((b["r"] + rb["l"]) / 2, b["cy"] - 8),
                anchor="middle",
            )
    for (a, _, _, _), (b, _, _, _) in zip(left, left[1:], strict=False):
        ba, bb = boxes[a], boxes[b]
        d.edge(
            a + "-runs",
            [(ba["cx"], ba["bot"]), (bb["cx"], bb["top"])],
            label="runs",
            at=(ba["cx"] + 8, (ba["bot"] + bb["top"]) / 2 + 4),
        )

    return d
