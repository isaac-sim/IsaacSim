# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Consume real OVRTX publications through ContextOutput; rendering needs a GPU."""

from __future__ import annotations

import gc
import os
import sys
from collections.abc import Iterator
from contextlib import ExitStack, closing

import isaacsim.simulation as orchestration
import pytest
from isaacsim.common.exceptions import StatusError
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, UsdContext, make_usd_context
from isaacsim.viewports.adapters import ContextOutput, RenderProductSource

rtx = pytest.importorskip("isaacsim.rendering.full.rtx")
import isaacsim.rendering.manager as manager  # noqa: E402
from isaacsim_test import SIMULATION_STAGE_HEADER

PRODUCT = "/Render/Product"
COLOR = "/Render/Product/LdrColor"
FRAME = 16_666_667

SCENE = SIMULATION_STAGE_HEADER + """def Xform "World"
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

_STAGES: list[UsdContext] = []


@pytest.fixture(autouse=True)
def _close_stages() -> Iterator[None]:
    """Close the stages created by a test after its simulations are released."""
    yield
    gc.collect()
    while _STAGES:
        _STAGES.pop().close()


def make_config(rate_hz: int = 60) -> manager.RendererConfig:
    """Create a configuration that renders the test product with the RTX renderer.

    Args:
        rate_hz: Requested renderer cadence in hertz.

    Returns:
        Renderer configuration with the requested cadence.
    """
    config = manager.RendererConfig()
    config.render_products = [PRODUCT]
    config.rate = orchestration.RationalRate(rate_hz, 1)
    config.provider_config = rtx.RtxConfig()
    return config


def test_shared_render_var_keeps_each_products_frame() -> None:
    """Read both product resolutions of a shared RenderVar through the public adapter."""
    extra = """
def RenderProduct "Second" {
 rel camera = </World/Camera>
 rel orderedVars = [</Render/Product/LdrColor>]
 int2 resolution = (64, 48)
}
"""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE + extra)
    _STAGES.append(stage)
    config = make_config()
    config.render_products = [PRODUCT, "/Second"]
    renderer = manager.make_renderer(config)
    with (
        orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("full_rtx", renderer, position=1)
        first = ContextOutput(context, COLOR, product=PRODUCT)
        second = ContextOutput(context, COLOR, product="/Second")
        for _ in range(2):
            simulation.step(FRAME)
            assert first.read_frame().pixels.shape[:2] == (24, 32)
            assert second.read_frame().pixels.shape[:2] == (48, 64)
        with pytest.raises(TypeError, match="product"):
            ContextOutput(context, COLOR)
        with pytest.raises(StatusError, match="No value|not found"):
            ContextOutput(context, COLOR, product="/Missing")


@pytest.mark.parametrize("close_first", ["lite_gl", "full_rtx"])
def test_native_backends_share_egl_display_lifetime(close_first: str) -> None:
    """Closing either backend preserves the other backend's native texture publication.

    Args:
        close_first: Backend whose simulation closes while the other continues rendering.
    """
    if sys.platform != "linux":
        pytest.skip("Linux EGL DMA-BUF coexistence")
    gl = pytest.importorskip("isaacsim.rendering.lite.gl")
    simulations, stages = {}, {}
    with ExitStack() as resources:
        for name in ("full_rtx", "lite_gl"):
            stage = make_usd_context(Backend.OVSTAGE)
            resources.callback(stage.close)
            stage.create_from_string(SCENE)
            stages[name] = stage
            if name == "full_rtx":
                config = make_config()
            else:
                config = manager.RendererConfig()
                config.provider_config = gl.GlConfig()
            config.render_products = [PRODUCT]
            config.gpu_presentation = True
            renderer = manager.make_renderer(config)
            simulation = resources.enter_context(
                orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000)
            )
            simulation.create()
            simulation.attach_participant(name, renderer, position=1)
            simulation.step(20_000_000)
            simulations[name] = simulation
            information = ContextOutput(stage, COLOR, product=PRODUCT).read_frame().owner.texture_info
            if os.environ.get("ISAACSIM_REQUIRE_NATIVE_TEXTURE"):
                assert information is not None, f"{name} did not export a native image"
            elif information is None:
                pytest.skip(f"{name} native export unavailable on this driver")
        survivor = "full_rtx" if close_first == "lite_gl" else "lite_gl"
        before = ContextOutput(stages[survivor], COLOR, product=PRODUCT).read_frame()
        simulations[close_first].close()
        for _ in range(3):
            simulations[survivor].step(20_000_000)
            after = ContextOutput(stages[survivor], COLOR, product=PRODUCT).read_frame()
            assert after.frame_id > before.frame_id
            assert after.owner.texture_info is not None
        descriptor = after.owner.texture_info["handle"]["nativePixmap"]["planes"][0]["fd"]
    os.fstat(descriptor)


def test_viewport_switches_between_rendered_outputs_of_its_product() -> None:
    """A viewport lists its product's outputs, switches open subscriptions to depth, and previews it as color."""
    from isaacsim.viewports.adapters import Viewport
    from isaacsim.viewports.manager import ViewportManager

    distance = f"{PRODUCT}/DistanceToImagePlaneSD"
    position = f"{PRODUCT}/Camera3dPositionSD"
    scene = SCENE.replace(
        "rel orderedVars = [</Render/Product/LdrColor>]",
        f"rel orderedVars = [</Render/Product/LdrColor>, <{distance}>, <{position}>]",
    ).replace(
        """            uniform token dataType = "color4f"
        }
""",
        """            uniform token dataType = "color4f"
        }

        def RenderVar "DistanceToImagePlaneSD"
        {
            uniform string sourceName = "DistanceToImagePlaneSD"
            uniform token dataType = "float"
        }

        def RenderVar "Camera3dPositionSD"
        {
            uniform string sourceName = "Camera3dPositionSD"
            uniform token dataType = "float3"
        }
""",
    )
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    _STAGES.append(stage)
    renderer = manager.make_renderer(make_config())
    viewports = ViewportManager()
    with (
        orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("full_rtx", renderer, position=1)
        try:
            with Viewport(RenderProductSource(context, PRODUCT)) as viewport:
                assert viewport.source.render_vars == (COLOR, distance, position)
                assert viewport.source.render_var == COLOR
                described = {entry["path"]: entry for entry in viewport.source.describe_render_vars()}
                assert described[COLOR]["active"] and described[COLOR]["preview"] is None
                assert described[distance]["selectable"] and described[distance]["preview"]
                assert not described[position]["selectable"] and described[position]["reason"]
                with pytest.raises(ValueError, match="cannot be displayed"):
                    viewport.source.select_render_var(position)
                with pytest.raises(ValueError, match="not an output"):
                    viewport.source.select_render_var(f"{PRODUCT}/Missing")
                viewport.register(viewports)
                pane = viewports.open(viewport.source_id, owner="a")["id"]
                viewports.update(pane, owner="a", visible=True, width=32, height=24)
                # Step while a manager worker connects the pane: the connection reads the context, and must not
                # hold the GIL while a step that needs it runs.
                for _ in range(200):
                    simulation.step(FRAME)
                    if viewports.read_frame(pane, owner="a"):
                        break
                color = viewports.read_frame(pane, owner="a")
                assert color.pixels.shape == (24, 32, 4)
                # The open subscription reads depth at once, without reconnecting or a new publication: every output
                # of the product is published at the same ordinal, so the retained color frame must not be reused.
                viewport.source.select_render_var(distance)
                assert viewport.source.render_var == distance
                depth = viewports.read_frame(pane, owner="a")
                assert depth.pixels.shape != color.pixels.shape
                simulation.step(FRAME)
                depth = viewports.read_frame(pane, owner="a")
                assert depth.pixels.shape[:2] == (24, 32) and depth.pixels.shape != color.pixels.shape
                preview = viewport.source.preview_pixels(depth)
                assert preview.shape == (24, 32, 3)
                # A color frame read before the switch does not match the depth preview.
                with pytest.raises(ValueError):
                    viewport.source.preview_pixels(color)
                viewport.source.select_render_var(COLOR)
                simulation.step(FRAME)
                assert viewports.read_frame(pane, owner="a").pixels.shape == (24, 32, 4)
        finally:
            viewports.stop()
            assert viewports.wait_stopped()
