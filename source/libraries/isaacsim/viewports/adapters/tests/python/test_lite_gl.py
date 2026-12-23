# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Consume real OpenGL publications through ContextOutput on an orchestration worker."""

import os
import sys
from contextlib import closing
from typing import Any

import numpy as np
import pytest
from isaacsim import simulation as orchestration
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.common.frames import decode_frame_metadata, frame_attribute, frame_metadata_attribute
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.viewports.adapters import ContextOutput

gl = pytest.importorskip("isaacsim.rendering.lite.gl")
from isaacsim.rendering import manager  # noqa: E402
from isaacsim_test import SIMULATION_STAGE_HEADER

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


def _read_native(context: Any) -> Any:
    """Read the product's newest frame together with its retained native image."""
    return ContextOutput(
        context,
        "/Color",
        product="/Product",
    ).read_frame()


@pytest.mark.parametrize("bad_camera", [False, True])
def test_rejected_product_does_not_stop_other_products(bad_camera: bool) -> None:
    """Recover from actual renderer errors without a client-side AOV allowlist.

    Args:
        bad_camera: Whether to reject the camera rather than the output variable.
    """
    extra = """
def RenderVar "BadOutput" {
 string sourceName = "UnsupportedOutput"
}
def RenderProduct "BadProduct" {
 rel camera = </Camera>
 rel orderedVars = [</BadOutput>]
 int2 resolution = (64, 48)
}
"""
    if bad_camera:
        extra = extra.replace("UnsupportedOutput", "LdrColor").replace("</Camera>", "</MissingCamera>")
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE + extra)
    try:
        config = manager.RendererConfig()
        config.provider_config = gl.GlConfig()
        config.render_products = ["/BadProduct", "/Product"]
        renderer = manager.make_renderer(config)
        with (
            orchestration.make_simulation(stage.stage_id) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant("lite_gl", renderer, position=1)
            simulation.step(20_000_000)
            first = ContextOutput(stage, "/Color", product="/Product").read_frame()
            assert first.pixels.shape == (48, 64, 4)
            # The renderer publishes an error row for the rejected product; consumers see the producer's failure.
            with pytest.raises(StatusError) as rejected:
                ContextOutput(stage, "/BadOutput", product="/BadProduct").read_frame()
            assert rejected.value.code == StatusCode.INTERNAL_ERROR
            if not bad_camera:
                # The library rendered the product but not its only RenderVar.
                assert "did not produce" in str(rejected.value), rejected.value
            simulation.step(20_000_000)
            assert ContextOutput(stage, "/Color", product="/Product").read_frame().frame_id > first.frame_id
            context.write(["/BadProduct"], "camera", [["/Camera"]])
            context.write(["/BadOutput"], "sourceName", ["LdrColor"])
            simulation.step(20_000_000)
            recovered = ContextOutput(stage, "/BadOutput", product="/BadProduct").read_frame()
            assert recovered.pixels.shape == (48, 64, 4)
            assert ContextOutput(stage, "/Color", product="/Product").read_frame().frame_id > first.frame_id
    finally:
        stage.close()


def test_a_skipped_render_var_publishes_an_error_and_the_rest_render() -> None:
    """A RenderVar the renderer cannot produce gets an error row instead of keeping its last frame."""
    extra = """
def RenderVar "Normals" {
 string sourceName = "Normals"
}
def RenderProduct "Mixed" {
 rel camera = </Camera>
 rel orderedVars = [</Color>, </Normals>]
 int2 resolution = (64, 48)
}
"""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE + extra)
    try:
        config = manager.RendererConfig()
        config.provider_config = gl.GlConfig()
        config.render_products = ["/Mixed"]
        renderer = manager.make_renderer(config)
        with (
            orchestration.make_simulation(stage.stage_id) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant("lite_gl", renderer, position=1)
            # Rendered at first, the RenderVar then asks for an output the renderer cannot produce.
            context.write(["/Normals"], "sourceName", ["LdrColor"])
            simulation.step(20_000_000)
            assert ContextOutput(stage, "/Normals", product="/Mixed").read_frame().pixels.shape == (48, 64, 4)
            context.write(["/Normals"], "sourceName", ["Normals"])
            for _ in range(2):
                simulation.step(20_000_000)
                color = ContextOutput(stage, "/Color", product="/Mixed").read_frame()
                assert color.pixels.shape == (48, 64, 4)
                # Its earlier frame is replaced by an error, not kept.
                with pytest.raises(StatusError) as skipped:
                    ContextOutput(stage, "/Normals", product="/Mixed").read_frame()
                assert skipped.value.code == StatusCode.INTERNAL_ERROR
                assert "did not produce" in str(skipped.value)
    finally:
        stage.close()


def test_shared_render_var_keeps_each_products_frame() -> None:
    """Select both resolutions of a shared RenderVar without returning another product's pixels."""
    extra = """
def RenderProduct "Second" {
 rel camera = </Camera>
 rel orderedVars = [</Color>]
 int2 resolution = (32, 24)
}
"""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE + extra)
    try:
        config = manager.RendererConfig()
        config.provider_config = gl.GlConfig()
        config.render_products = ["/Product", "/Second"]
        renderer = manager.make_renderer(config)
        first = ContextOutput(stage, "/Color", product="/Product")
        second = ContextOutput(stage, "/Color", product="/Second")
        with orchestration.make_simulation(stage.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("lite_gl", renderer, position=1)
            for _ in range(2):
                simulation.step(20_000_000)
                assert first.read_frame().pixels.shape == (48, 64, 4)
                assert second.read_frame().pixels.shape == (24, 32, 4)
                assert first.read_frame().source == "/Product:/Color"
                assert second.read_frame().source == "/Second:/Color"
            with pytest.raises(TypeError, match="product"):
                ContextOutput(stage, "/Color")
    finally:
        stage.close()


def test_participant_retains_frames_after_shutdown() -> None:
    """Render on the worker and retain an image across subsequent steps and close."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE)
    try:
        config = manager.RendererConfig()
        config.provider_config = gl.GlConfig()
        config.render_products = ["/Product"]
        renderer = manager.make_renderer(config)
        output = ContextOutput(stage, "/Color", product="/Product")
        with orchestration.make_simulation(stage.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("lite_gl", renderer, position=1)
            simulation.step(20_000_000)
            first = output.read_frame()
            assert first.pixels.shape == (48, 64, 4)
            assert np.ptp(first.pixels[:, :, :3]) > 0
            saved = first.pixels.copy()
            second_read = output.read_frame()
            assert np.shares_memory(first.pixels, second_read.pixels)
            assert not first.pixels.flags.writeable
            renderer.set_product_enabled("/Product", False)
            simulation.step(20_000_000)
            assert output.read_frame().frame_id == first.frame_id
            renderer.set_product_enabled("/Product", True)
            simulation.step(20_000_000)
            assert output.read_frame().frame_id > first.frame_id
        np.testing.assert_array_equal(first.pixels, saved)
    finally:
        stage.close()


@pytest.mark.parametrize("cpu_readback", [False, True])
def test_gpu_export_is_optional_and_retained_after_shutdown(cpu_readback: bool) -> None:
    """Configured GPU output survives later renders and shutdown without changing pixel availability.

    Args:
        cpu_readback: Whether the renderer publishes CPU pixels alongside native textures.
    """
    if sys.platform != "linux":
        pytest.skip("Linux DMA-BUF export")
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE)
    try:
        config = manager.RendererConfig()
        config.provider_config = gl.GlConfig()
        config.render_products = ["/Product"]
        config.gpu_presentation = True
        config.cpu_readback = cpu_readback
        renderer = manager.make_renderer(config)
        with orchestration.make_simulation(stage.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("lite_gl", renderer, position=1)
            simulation.step(20_000_000)
            retained = _read_native(stage)
            info = retained.owner.texture_info
            if info is None:
                assert retained.pixels.shape == (48, 64, 4)
                pytest.skip("Native export unavailable on this driver")
            descriptor = info["handle"]["nativePixmap"]["planes"][0]["fd"]
            if cpu_readback:
                assert retained.pixels.shape == (48, 64, 4)
            else:
                assert retained.pixels is None
                with pytest.raises(RuntimeError, match="CPU readback"):
                    retained.read_pixels()
            held = []
            for _ in range(20):
                simulation.step(20_000_000)
                held.append(_read_native(stage))
            # Exhausted export allocations still produce a usable CPU fallback.
            assert held[-1].owner.texture_info is None
            assert held[-1].pixels.shape == (48, 64, 4)
            held.clear()
            simulation.step(20_000_000)
            assert _read_native(stage).owner.texture_info is not None
        os.fstat(descriptor)
        assert info["codedSize"] == {"width": 64, "height": 48}
    finally:
        stage.close()


def test_cpu_participant_publishes_context_buffers() -> None:
    """Read the CPU participant output through client APIs without requiring DMA-BUF support."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE)
    try:
        config = manager.RendererConfig()
        config.provider_config = gl.GlConfig()
        config.render_products = ["/Product"]
        renderer = manager.make_renderer(config)
        with (
            orchestration.make_simulation(stage.stage_id) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant("lite_gl", renderer, position=1)
            simulation.step(20_000_000)
            held = stage.read("/Color", frame_attribute("/Product"))
            assert held[1].shape[1:] == (48, 64, 4)
            assert np.array_equal(
                held[1].numpy()[0],
                ContextOutput(stage, "/Color", product="/Product").read_frame().pixels.reshape(48, 64, 4),
            )
            metadata, timestamps = context.read_with_timestamps("/Color", frame_metadata_attribute("/Product"))
            assert metadata[0].shape == (1, 4)
            simulation.step(20_000_000)
            exact = context.read("/Color", frame_attribute("/Product"), time=timestamps[0])
            np.testing.assert_array_equal(exact[0].numpy(), held[0].numpy())
            assert exact[1].ptr == held[1].ptr
            newest = stage.read("/Color", frame_attribute("/Product"))[0].numpy()[0, 1]
            assert newest > decode_frame_metadata(held[0]).input_ordinal
    finally:
        stage.close()
