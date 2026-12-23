# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Register an existing local viewer as a host visualizer and find it in the host's viewport sources."""

import json
from collections.abc import Callable
from urllib.request import urlopen

from isaacsim.application.host import AppHost, World
from isaacsim.simulation import RationalRate


def open_world(scene: str, wake: Callable[[], None]) -> World:
    """Open an empty world."""
    return World.open(
        '#usda 1.0\n(upAxis = "Z"; metersPerUnit = 1; kilogramsPerUnit = 1)\ndef Xform "World" {}\n',
        scene=scene,
        rate=RationalRate(60),
        on_capture_submit=wake,
    )


host = AppHost(open_world=open_world, scene="example.usda")

# [start-visualizer]
from isaacsim.viewports.adapters import EmbeddedVisualizer

host.visualizers.register(
    "debug",
    lambda: EmbeddedVisualizer("http://127.0.0.1:8080"),
    label="Debug visualizer",
    provider="viser",
)
# [end-visualizer]

with host:
    with urlopen(f"{host.url}/viewport-sources", timeout=5) as response:
        sources = json.loads(response.read())
listed = {source["id"]: source for source in sources["sources"]}
assert listed["visualizer:debug"]["label"] == "Debug visualizer"
assert listed["visualizer:debug"]["provider"] == "viser"
