# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Render a stage directly, without a simulation, and read the color pixels it publishes."""

# doc-snippet: requires=cuda
# doc-snippet: locks=ovrtx_renderer

import isaacsim.rendering.full.rtx  # noqa: F401  # Registers the renderer schemas before the stage exists.
import numpy as np
from isaacsim.common.frames import decode_frame_metadata, frame_attribute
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
# [start-direct]
import isaacsim.rendering.manager as manager
import isaacsim.rendering.full.rtx as rtx

config = manager.RendererConfig()
config.render_products = ["/Render/Product"]
config.provider_config = rtx.RtxConfig()

with manager.StageRenderer(stage_id, config) as renderer:
    renderer.render()
    # [end-direct]
    # isort: on
    capture_id = renderer.capture_id
    values = stage.read("/Render/Product/LdrColor", frame_attribute("/Render/Product"))
    pixels = values[1].numpy()[0]

assert capture_id > 0
assert pixels.shape == (24, 32, 4) and pixels.dtype == np.uint8
assert pixels[..., :3].max() > pixels[..., :3].min(), "Expected a visible cube"
assert decode_frame_metadata(values[0]).output_ordinal == capture_id
stage.close()
