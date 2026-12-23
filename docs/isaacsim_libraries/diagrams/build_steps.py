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

"""Diagram: What a build runs, in order."""

from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram

OUTPUT = "docs/isaacsim_libraries/images/isim_7.0_base_development_build_steps.svg"


def build() -> Diagram:
    """Build the diagram.

    Returns:
        The diagram.
    """
    d = Diagram(
        "What a build runs, in order",
        key="Each step runs only when its condition holds. Purple = runs only when you ask for it.",
        sid="bs",
    )
    X, W = 200, 360
    steps = [
        ("environments", "1 Prepare environments", "tools/pixi_run.py", "install the locked Pixi environments", "n"),
        ("pull", "2 Pull native dependencies", "packman", "skipped with --no-pull", "n"),
        ("configure", "3 Configure", "cmake -G Ninja", "the profile selects the CMake options", "n"),
        ("compile", "4 Compile", "cmake --build", "stops after configure with --generate", "n"),
        (
            "devenv",
            "5 Stage the developer environment",
            "developer-environment",
            "standard profile, locked dependencies, no --target",
            "n",
        ),
        ("test", "6 Test", "ctest", "with --test", "new"),
        ("wheels", "7 Assemble wheels", "pyproject.toml backends", "with --wheel", "new"),
        ("examples", "8 Build the source examples", "source/cli/_run.py build", "build.sh without a target", "n"),
    ]
    y, prev = 72, None
    for sid_, name, code, line, kind in steps:
        b = d.box(sid_, X, y, W, name=name, code=code, lines=[line], kind=kind)
        if prev is not None:
            d.edge(sid_ + "-after", [(prev["cx"], prev["bot"]), (b["cx"], b["top"])])
        prev = b
        y = b["bot"] + 24
    return d
