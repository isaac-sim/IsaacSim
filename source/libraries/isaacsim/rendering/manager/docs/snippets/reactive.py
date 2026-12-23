# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Render with an OVRTX participant only when a detector participant publishes a request."""

# doc-snippet: requires=cuda
# doc-snippet: locks=ovrtx_renderer

from collections.abc import Iterator

import isaacsim.rendering.full.rtx as rtx
import isaacsim.rendering.manager as manager
import isaacsim.simulation as orchestration
from isaacsim.common.frames import decode_frame_metadata, frame_attribute
from isaacsim.common.interfaces import ISimulationView, RationalRate
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.simulation import PythonParticipant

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


def detect(view: ISimulationView) -> Iterator[None]:
    """Publish a write, which requests a frame, in the third 10 ms activation only."""
    index = 0
    while True:
        if index == 2:
            view.write("/World/Cube", "captureRequest", [index])
        index += 1
        yield


stage = make_usd_context(Backend.OVSTAGE)
stage.create_from_string(SCENE)
config = manager.RendererConfig()
config.render_products = ["/Render/Product"]
config.rate = RationalRate(30, 1)
config.provider_config = rtx.RtxConfig()
renderer = manager.make_renderer(config)
simulation = orchestration.make_simulation(
    stage.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
)
simulation.create()
simulation.attach_participant("detector", PythonParticipant(detect, rate=RationalRate(100)), position=1)

# [start-reactive]
simulation.attach_participant("renderer", renderer, position=2, reactive=True, trigger_producers=["detector"])
# [end-reactive]

# Read the published frames through a context over the stage.
context = make_local_context(stage.stage_id, Backend.OVSTAGE)
simulation.step(60_000_000)
metadata = context.read("/Render/Product/LdrColor", frame_attribute("/Render/Product"))[0]
frame = decode_frame_metadata(metadata)
assert frame.time == 20_000_000, f"Expected only the requested frame at 20 ms, got {frame.time}"
simulation.step(50_000_000)
later = decode_frame_metadata(context.read("/Render/Product/LdrColor", frame_attribute("/Render/Product"))[0])
assert later.output_ordinal == frame.output_ordinal, "The renderer rendered without a request"
context.close()
simulation.close()
stage.close()
