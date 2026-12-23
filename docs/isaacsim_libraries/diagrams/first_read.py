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

"""Diagram: How a velocity read can use published PhysX data."""

from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram, Sequence

OUTPUT = "docs/isaacsim_libraries/images/isim_7.0_base_concepts_first_read.svg"


def build() -> Diagram:
    """Build the diagram.

    Returns:
        The diagram.
    """
    s = Sequence(
        "How a velocity read can use published PhysX data",
        key="Dashed = a reply. Purple = physics publication.",
        lanes=[
            ("code", "Your code", "LocalContext call"),
            ("ctx", "LocalContext", "routes the read"),
            ("ws", "World State", "published rows"),
            ("engine", "Engine", "PhysX"),
            ("physics", "Physics", "participant"),
        ],
        sid="fr",
    )
    s.call("code", "ctx", "1 read velocities")
    s.call("ctx", "ws", "2 published?")
    s.call("ws", "ctx", "3 no rows", reply=True)
    s.call("ctx", "engine", "4 read the engine")
    s.call("engine", "ctx", "5 values", reply=True)
    s.note(["ctx"], ["6 ask physics to", "publish the selection"])
    s.call("ctx", "code", "7 values", reply=True)
    s.sep("next physics output")
    s.call("physics", "ws", "8 publish the selection", new=True)
    s.call("code", "ctx", "9 read velocities")
    s.call("ctx", "ws", "10 published?")
    s.call("ws", "ctx", "11 rows", reply=True)
    s.call("ctx", "code", "12 latest values", reply=True)
    s.note(["engine"], ["not called"])
    return s.diagram()
