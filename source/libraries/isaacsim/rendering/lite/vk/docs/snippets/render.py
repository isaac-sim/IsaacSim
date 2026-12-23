# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Render a RenderProduct with Vulkan through the renderer participant and read its color pixels."""

# doc-snippet: requires=cuda
# doc-snippet: locks=ovrtx_renderer

import numpy as np
from isaacsim.common.frames import decode_frame_metadata, frame_attribute
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.simulation import make_simulation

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
simulation = make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000)
simulation.create()

# isort: off
# [start-render]
import isaacsim.rendering.lite.vk as vk
from isaacsim.rendering import manager

config = manager.RendererConfig()
config.render_products = ["/Render/Product"]
config.provider_config = vk.VkConfig(
    shading=vk.ShadingSettings(mode=vk.ShadingMode.DIFFUSE),
    ambient_occlusion=vk.AmbientOcclusionSettings(enabled=False),
)
renderer = manager.make_renderer(config)
simulation.attach_participant("renderer", renderer, position=2)
# [end-render]
# isort: on

simulation.step(100_000_000)
# Read the published frame through a context over the stage.
context = make_local_context(stage.stage_id, Backend.OVSTAGE)
values = context.read("/Render/Product/LdrColor", frame_attribute("/Render/Product"))
pixels = values[1].numpy()[0]
assert pixels.shape == (24, 32, 4) and pixels.dtype == np.uint8
assert pixels[..., :3].max() > pixels[..., :3].min(), "Expected a visible cube"
assert values[2].numpy().size == 0, "Expected no render error"
assert decode_frame_metadata(values[0]).time == 100_000_000, "Expected the last frame at the end of the 100 ms step"
context.close()
simulation.close()
stage.close()
