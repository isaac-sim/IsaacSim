# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Render a RenderProduct with an OVRTX participant and read its color pixels."""

# doc-snippet: requires=cuda
# doc-snippet: locks=ovrtx_renderer

import isaacsim.rendering.full.rtx  # noqa: F401  # Registers schemas before the stage exists.
import numpy as np
from isaacsim.common.frames import decode_frame_metadata
from isaacsim.context.usd import Backend, make_usd_context

SCENE = """#usda 1.0
(
    metersPerUnit = 1
    upAxis = "Z"
)
def Xform "World"
{
    def Cube "Cube"
    {
        double size = 2
    }
    def DomeLight "Dome"
    {
        float inputs:intensity = 1000
    }
    def Camera "Camera"
    {
        float focalLength = 24
        double3 xformOp:translate = (0, 0, 10)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
def Scope "Render"
{
    def RenderProduct "Product"
    {
        rel camera = </World/Camera>
        rel orderedVars = [</Render/Product/LdrColor>]
        uniform int2 resolution = (32, 24)

        def RenderVar "LdrColor"
        {
            uniform string sourceName = "LdrColor"
            uniform token dataType = "color4f"
        }
    }
}
"""

stage = make_usd_context(Backend.OVSTAGE)
stage.create_from_string(SCENE)
stage_id = stage.stage_id

# isort: off
# [start-render]
from contextlib import closing

import isaacsim.rendering.manager as manager
import isaacsim.rendering.full.rtx as rtx
from isaacsim.common.frames import frame_attribute
import isaacsim.simulation as orchestration
from isaacsim.common.interfaces import RationalRate
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend

config = manager.RendererConfig()
config.render_products = ["/Render/Product"]
config.rate = RationalRate(30, 1)
config.provider_config = rtx.RtxConfig()

# First use compiles shaders, which can take minutes.
timeout_ns = 420_000_000_000
with orchestration.make_simulation(
    stage_id, startup_timeout_ns=timeout_ns, activation_timeout_ns=timeout_ns
) as simulation:
    simulation.create()
    renderer = manager.make_renderer(config)
    simulation.attach_participant("renderer", renderer, position=2)
    simulation.step(100_000_000)
    # Read the published frame through a context over the stage.
    with closing(make_local_context(stage_id, Backend.OVSTAGE)) as context:
        values = context.read("/Render/Product/LdrColor", frame_attribute("/Render/Product"))
    pixels = values[1].numpy()[0]
# [end-render]
# isort: on

assert pixels.shape == (24, 32, 4) and pixels.dtype == np.uint8
assert pixels[..., :3].max() > pixels[..., :3].min(), "Expected a visible cube"
assert decode_frame_metadata(values[0]).output_ordinal > 0
stage.close()
