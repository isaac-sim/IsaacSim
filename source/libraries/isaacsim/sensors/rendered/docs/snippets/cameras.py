# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Render a camera sensor with OpenGL through a sensor participant's rendered provider, and read its images."""

# [start-cameras]
import isaacsim.usd.ovstage  # noqa: F401 - register the USD backend  # isort: skip
from contextlib import closing

from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.common.interfaces import RationalRate
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.rendering.lite.gl import RENDERER_ID, GlConfig
from isaacsim.sensors.outputs import read_output_frames
from isaacsim.sensors.participant import make_participant
from isaacsim.sensors.rendered import make_render_provider
from isaacsim.simulation import make_simulation

# A cube for a camera to look at.
SCENE = """#usda 1.0
(
    upAxis = "Z"
    metersPerUnit = 1
    kilogramsPerUnit = 1
)
def Cube "Cube" {
 double size = 1
}
"""

stage = make_usd_context(Backend.OVSTAGE)
stage.create_from_string(SCENE)
# The camera's product selects a color and a depth image.
camera = CameraSensor.define(stage, "/Camera", outputs=["LdrColor", "DistanceToImagePlaneSD"], provider=RENDERER_ID)
camera.set_local_poses(translations=[[0.0, 0.0, 5.0]])
camera.get_render_products().set_resolutions([64, 48])
color_var, depth_var = camera.get_render_vars().paths
# The first render compiles the renderer's shaders inside an activation, which takes minutes against a cold cache.
with (
    closing(stage),
    make_simulation(
        stage.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
    ) as simulation,
):
    simulation.create()
    cameras = make_participant(
        context=stage,
        rate=RationalRate(30, 1),
        name="isaacsim.example.cameras",
        providers={RENDERER_ID: make_render_provider(GlConfig())},
    )
    simulation.attach_participant("cameras", cameras, position=1)
    simulation.step(100_000_000)

    # Each RenderVar is a simple output of the AOV its sourceName selects; one read through a context over the stage
    # takes both images from one state.
    with closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context:
        color, depth = read_output_frames(context, [color_var, depth_var]).frames
    rgba = color.field().numpy() if color.valid else None
    meters = depth.field().numpy() if depth.valid else None

    assert rgba is not None and rgba.shape == (48, 64, 4) and rgba.any()
    assert meters is not None and meters.shape == (48, 64, 1)
    simulation.stop()
# [end-cameras]
