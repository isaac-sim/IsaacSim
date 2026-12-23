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

"""Diagram: Backend-neutral participants run the engines and renderers that you select."""

from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram

OUTPUT = "docs/isaacsim_libraries/images/isim_7.0_base_concepts_engines.svg"


def build() -> Diagram:
    """Build the diagram.

    Returns:
        The diagram.
    """
    d = Diagram(
        "Backend-neutral participants run the engines and renderers that you select",
        key="Top row: participants that attach to the simulation. Bottom row: what configuration selects under them.",
        sid="en",
    )
    sim = d.box("simulation", 268, 72, 224, name="Simulation", code="isaacsim.simulation")
    phys = d.box("physics", 32, 200, 216, name="Physics participant", code="make_physics()", lines=["steps one engine"])
    rend = d.box(
        "renderer", 272, 200, 216, name="Renderer participant", code="make_renderer()", lines=["renders RenderProducts"]
    )
    sens = d.box(
        "sensors", 512, 200, 216, name="Sensor participant", code="make_participant()", lines=["runs sensor providers"]
    )
    physx = d.box("physx", 32, 352, 100, name="PhysX", code="physx")
    newton = d.box("newton", 148, 352, 100, name="Newton", code="newton")
    libs = d.box("renderer-libs", 272, 352, 216, name="Renderer libraries", code="full.rtx, lite.gl, lite.vk")
    prov = d.box("sensor-providers", 512, 352, 216, name="Sensor providers", code="physics, rendered")
    y_att = sim["cy"]
    d.edge("attach-physics", [(phys["cx"], phys["top"]), (phys["cx"], y_att), (sim["l"], y_att)])
    d.edge(
        "attach-renderer",
        [(rend["cx"], rend["top"]), (rend["cx"], sim["bot"])],
        label="attach",
        at=(rend["cx"] + 8, 160),
    )
    d.edge("attach-sensors", [(sens["cx"], sens["top"]), (sens["cx"], y_att), (sim["r"], y_att)])
    d.edge(
        "physx-sel",
        [(physx["cx"], phys["bot"]), (physx["cx"], physx["top"])],
        label="by name",
        at=(physx["cx"] + 8, 312),
    )
    d.edge("newton-sel", [(newton["cx"], phys["bot"]), (newton["cx"], newton["top"])])
    d.edge(
        "libs-sel",
        [(libs["cx"], rend["bot"]), (libs["cx"], libs["top"])],
        label="provider_config",
        at=(libs["cx"] + 8, 312),
    )
    d.edge(
        "prov-sel", [(prov["cx"], sens["bot"]), (prov["cx"], prov["top"])], label="providers", at=(prov["cx"] + 8, 312)
    )
    return d
