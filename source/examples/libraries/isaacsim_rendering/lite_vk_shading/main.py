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

"""Render a cube with Vulkan, then change its shading and ambient occlusion while it renders.

The renderer is the renderer participant of ``isaacsim.rendering.manager`` on the Vulkan renderer.
``VkConfig`` names the provider and its settings when the renderer is created, and ``set_provider_config``
replaces them before the next frame. ``main()`` prints how much each change alters the rendered image.
"""

from __future__ import annotations

from contextlib import ExitStack

import isaacsim.rendering.lite.vk as vk
import isaacsim.simulation as simulation_api
import numpy as np
from isaacsim.common import frames
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.rendering import manager

PRODUCT = "/Render/Product"
COLOR = "/Render/Product/LdrColor"
#: One frame at 60 Hz, in nanoseconds.
FRAME = 16_666_667

# A red cube on a grey ground, lit by the sun and the sky, seen from above and to the side.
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
        color3f[] primvars:displayColor = [(1, 0, 0)]
        double3 xformOp:translate = (0, 0, 1)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def Cube "Ground"
    {
        double size = 1
        color3f[] primvars:displayColor = [(0.8, 0.8, 0.8)]
        double3 xformOp:scale = (20, 20, 0.1)
        uniform token[] xformOpOrder = ["xformOp:scale"]
    }
    def DistantLight "Sun"
    {
        float inputs:intensity = 1000
        float inputs:angle = 1
        double3 xformOp:rotateXYZ = (30, 20, 0)
        uniform token[] xformOpOrder = ["xformOp:rotateXYZ"]
    }
    def DomeLight "Sky"
    {
        float inputs:intensity = 1000
    }
    def Camera "Camera"
    {
        float focalLength = 24
        double3 xformOp:translate = (0, -8, 6)
        double3 xformOp:rotateXYZ = (55, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ"]
    }
}
def Scope "Render"
{
    def RenderProduct "Product"
    {
        rel camera = </World/Camera>
        rel orderedVars = [</Render/Product/LdrColor>]
        uniform int2 resolution = (320, 240)

        def RenderVar "LdrColor"
        {
            uniform string sourceName = "LdrColor"
            uniform token dataType = "color4f"
        }
    }
}
"""


def render(simulation: simulation_api.Simulation, context: LocalContext) -> np.ndarray:
    """Render a few frames, so temporal effects settle, and return the last frame's RGB pixels.

    Args:
        simulation: Simulation that runs the Vulkan renderer.
        context: Context over the simulation's stage, which reads the frame the renderer published.

    Returns:
        The RGB channels of the last frame, as integers.
    """
    for _ in range(3):
        simulation.step(FRAME)
    _, pixels, _, _ = context.read(COLOR, frames.frame_attribute(PRODUCT))
    # Row 0 is the one path read; its last axis is RGBA.
    return pixels.numpy()[0][..., :3].astype(int)


def main() -> None:
    """Render the cube with Lit shading, then with Diffuse shading, then enable ambient occlusion."""
    with ExitStack() as cleanup:
        stage = make_usd_context(Backend.OVSTAGE)
        stage.create_from_string(SCENE)
        cleanup.callback(stage.close)

        config = manager.RendererConfig()
        config.render_products = [PRODUCT]
        # Vulkan defaults to Lit shading with global illumination, shadows and reflections; ambient occlusion
        # is disabled.
        config.provider_config = vk.VkConfig()
        renderer = manager.make_renderer(config)

        # The first frame compiles Vulkan's shaders and materials, which can take minutes on a cold cache.
        simulation = simulation_api.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000)
        cleanup.enter_context(simulation)
        simulation.create()
        simulation.attach_participant("viewport", renderer, position=1)
        # Read frames through a context that borrows the stage; it closes before the stage.
        context = make_local_context(stage.stage_id, Backend.OVSTAGE)
        cleanup.callback(context.close)
        lit = render(simulation, context)
        print(f"Lit: mean color {lit.mean(axis=(0, 1)).round(1).tolist()}")

        # Diffuse shades base color with direct Lambert light only; the renderer applies it before the next
        # frame.
        renderer.set_provider_config(vk.VkConfig(shading=vk.ShadingSettings(mode=vk.ShadingMode.DIFFUSE)))
        diffuse = render(simulation, context)
        print(f"Diffuse changes the frame by {np.abs(diffuse - lit).mean():.1f} levels on average.")

        # Back to Lit, enabling ambient occlusion to darken the creases around the cube.
        renderer.set_provider_config(vk.VkConfig(ambient_occlusion=vk.AmbientOcclusionSettings(enabled=True)))
        with_occlusion = render(simulation, context)
        # Occlusion only darkens the creases, so report the largest change rather than a whole-frame average.
        change = np.abs(with_occlusion - lit).max()
        print(f"Turning ambient occlusion on changes it by up to {change} levels in the creases.")
    print("Rendered with three Vulkan configurations.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
