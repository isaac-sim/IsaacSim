# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Consume native Vulkan images through the public renderer and viewport APIs."""

import os
import sys
from contextlib import closing

import isaacsim.simulation as orchestration
import numpy as np
import pytest
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.viewports.adapters import ContextOutput

vk = pytest.importorskip("isaacsim.rendering.lite.vk")
from isaacsim.rendering import manager  # noqa: E402
from isaacsim_test import SIMULATION_STAGE_HEADER

pytestmark = pytest.mark.skipif(sys.platform != "linux", reason="DMA-BUF output requires Linux")

SCENE = SIMULATION_STAGE_HEADER + """def Cube "Cube" {
 double size = 1
}
def Camera "Camera" {
 double3 xformOp:translate = (0, 0, 5)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}
def RenderVar "Color" {
 string sourceName = "LdrColor"
}
def RenderProduct "Product" {
 rel camera = </Camera>
 rel orderedVars = [</Color>]
 int2 resolution = (64, 48)
}
"""


@pytest.mark.parametrize("cpu_readback", [True, False])
def test_native_images_survive_resize_and_close_and_allow_image_fallback(cpu_readback: bool) -> None:
    """Retain native allocations across resize and close, and restore CPU frames when export is disabled.

    Args:
        cpu_readback: Whether exported frames must also retain host pixels.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE)
    try:
        config = manager.RendererConfig()
        config.provider_config = vk.VkConfig()
        config.render_products = ["/Product"]
        config.gpu_presentation = not cpu_readback
        config.cpu_readback = cpu_readback
        renderer = manager.make_renderer(config)
        with (
            orchestration.make_simulation(stage.stage_id) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant("lite_vk", renderer, position=1)
            output = ContextOutput(stage, "/Color", product="/Product")
            simulation.step(20_000_000)
            if cpu_readback:
                # The viewer starts with host frames and enables native export only when a client requests it.
                assert output.read_frame().owner.texture_info is None
                renderer.set_product_gpu_presentation("/Product", True)
                simulation.step(20_000_000)
            first = output.read_frame()
            description = first.owner.texture_info
            if os.environ.get("ISAACSIM_REQUIRE_NATIVE_TEXTURE"):
                assert description is not None
            elif description is None:
                pytest.skip("Native export unavailable on this Vulkan driver")
            descriptor = description["handle"]["nativePixmap"]["planes"][0]["fd"]
            assert description["codedSize"] == {"width": 64, "height": 48}
            if cpu_readback:
                original_pixels = np.asarray(first.pixels).copy()
                assert original_pixels.shape == (48, 64, 4)
            else:
                assert first.pixels is None
            context.write(["/Product"], "resolution", np.asarray([[79, 53]], dtype=np.int32))
            simulation.step(20_000_000)
            resized = output.read_frame()
            assert resized.frame_id > first.frame_id
            assert resized.owner.texture_info["codedSize"] == {"width": 79, "height": 53}
            os.fstat(descriptor)
            # Image fallback must work even if the preceding native frame omitted host pixels.
            renderer.set_product_gpu_presentation("/Product", False)
            simulation.step(20_000_000)
            fallback = output.read_frame()
            assert fallback.owner.texture_info is None
            assert fallback.pixels.shape == (53, 79, 4)
            assert np.asarray(fallback.pixels)[..., 3].max() > 0
            renderer.set_product_gpu_presentation("/Product", True)
            simulation.step(20_000_000)
            restored = output.read_frame()
            assert restored.owner.texture_info is not None
            output.close()
        os.fstat(descriptor)
        assert first.owner.texture_info == description
        assert resized.owner.texture_info["codedSize"] == {"width": 79, "height": 53}
        if cpu_readback:
            np.testing.assert_array_equal(np.asarray(first.pixels), original_pixels)
    finally:
        stage.close()
