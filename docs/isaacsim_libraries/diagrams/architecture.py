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

"""Diagram: Application APIs and data access."""

from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram

OUTPUT = "docs/isaacsim_libraries/images/isim_7.0_base_concepts_architecture.svg"


def build() -> Diagram:
    """Build the diagram.

    Returns:
        The diagram.
    """
    d = Diagram(
        "Which APIs does my application use?",
        key="Choose APIs by task. Client prims use a context for data access.",
        sid="arch",
    )
    d.group("app", 24, 64, 712, 104, "APIs your code can call")
    d.box("client", 40, 96, 216, name="Client prims", code="RigidBody, Articulation", kind="hi")
    d.box("simulation", 272, 96, 216, name="Simulation", lines=["attach participants, step"])
    d.box("direct", 504, 96, 216, name="Direct calls", lines=["run your own loop"])
    d.edge("access", [(148, 152), (148, 224)], label="read and write through", at=(156, 196))
    d.group("data", 24, 224, 712, 104, "Choose a context")
    d.box("local", 40, 256, 332, name="LocalContext", lines=["author a stage or access a local simulation"])
    d.box("remote", 388, 256, 332, name="RemoteContext", lines=["join a scheduled simulation in another process"])
    return d
