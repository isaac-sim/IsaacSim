# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Local producer publication through the same frame contract used by participants."""

import os
import sys
import time
from contextlib import closing
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest
from cameras import PRODUCT, define_camera
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.common.frames import decode_frame_metadata, frame_attribute
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.rendering import manager
from isaacsim.viewports.adapters import ContextOutput, RenderProductSource, Viewport
from viewer_http import wait_for_frame

gl = pytest.importorskip("isaacsim.rendering.lite.gl")


def make_config(
    products: list[str], *, gpu_presentation: bool = False, cpu_readback: bool = True
) -> manager.RendererConfig:
    """Configure an OpenGL renderer.

    Args:
        products: RenderProduct paths to render.
        gpu_presentation: Whether to publish native DMA-BUF images where OpenGL can export them.
        cpu_readback: Whether to publish pixels beside native images.

    Returns:
        The renderer configuration.
    """
    config = manager.RendererConfig()
    config.render_products = products
    config.provider_config = gl.GlConfig()
    config.gpu_presentation = gpu_presentation
    config.cpu_readback = cpu_readback
    return config


def make_stage_renderer(
    stage: LocalContext,
    products: list[str] | None = None,
    *,
    gpu_presentation: bool = False,
    cpu_readback: bool = True,
) -> manager.StageRenderer:
    """Render products of a context with OpenGL, without a simulation.

    Args:
        stage: Context whose stage to render.
        products: RenderProduct paths to render; the default product when None.
        gpu_presentation: Whether to publish native DMA-BUF images where OpenGL can export them.
        cpu_readback: Whether to publish pixels beside native images.

    Returns:
        The stage renderer.
    """
    config = make_config(products or [PRODUCT], gpu_presentation=gpu_presentation, cpu_readback=cpu_readback)
    return manager.StageRenderer(stage.stage_id, config)


def is_exported(frame: Any) -> bool:
    """Report whether a read frame carries a native DMA-BUF image.

    Args:
        frame: Frame read from a ``ContextOutput`` or viewer.

    Returns:
        True when the frame has a native texture.
    """
    return frame.owner is not None and frame.owner.texture_info is not None


def require_native_export(frame: Any) -> None:
    """Skip the rest of a test where OpenGL exported no native image and published host pixels instead.

    OpenGL exports DMA-BUF images only where its EGL device supports it: not on Windows, on Mesa's software device, or on
    GPUs whose driver does not export them, such as some headless CI hosts. Such frames must still carry host pixels.
    Set ``ISAACSIM_TEST_REQUIRE_NATIVE_EXPORT=1`` on a host known to export to fail instead of skipping.

    Args:
        frame: Frame read after a render with ``gpu_presentation`` enabled.
    """
    if is_exported(frame):
        return
    assert frame.pixels is not None, "OpenGL published neither a native image nor fallback pixels"
    if os.environ.get("ISAACSIM_TEST_REQUIRE_NATIVE_EXPORT") == "1":
        pytest.fail("OpenGL published host pixels instead of a native image on a host that must export")
    pytest.skip("OpenGL's EGL device exports no DMA-BUF images here; it published host pixels")


def test_viewport_reads_retained_frames_of_an_explicit_render_var() -> None:
    """Consume real producer output through a stage context, naming the product's render var."""
    from isaacsim.viewer import Viewer, ViewerConfig
    from isaacsim.viewports.adapters import Viewport

    stage = make_local_context()
    stage.create()
    define_camera(stage, resolution=(12, 8))
    stage.finalize()
    try:
        with make_stage_renderer(stage) as renderer:
            renderer.render()
            product_frame = stage.read("/Render/ViewportProduct/LdrColor", frame_attribute("/Render/ViewportProduct"))
            pixels = product_frame[1].numpy()[0].copy()
            with Viewport(
                RenderProductSource(stage, PRODUCT, render_var="/Render/ViewportProduct/LdrColor")
            ) as viewport:
                with Viewer(viewport, ViewerConfig(desktop=False)) as viewer:
                    held = viewer.read_frame()
                    assert not viewer.ready
                    assert held.input_ordinal == decode_frame_metadata(product_frame[0]).input_ordinal
                    assert held.output_ordinal == decode_frame_metadata(product_frame[0]).output_ordinal
                    np.testing.assert_array_equal(held.read_pixels(), pixels)
    finally:
        stage.close()
    np.testing.assert_array_equal(held.read_pixels(), pixels)
    np.testing.assert_array_equal(product_frame[1].numpy()[0], pixels)


@pytest.mark.skipif(sys.platform != "linux", reason="Linux native texture broker")
def test_two_viewers_keep_browser_pixels_when_native_viewer_updates_last() -> None:
    """An Electron viewer cannot suppress a second viewer's browser frames or output configuration on close."""
    from isaacsim.viewer import Viewer, ViewerConfig
    from isaacsim.viewports.adapters import Viewport

    stage = make_local_context()
    stage.create()
    define_camera(stage, resolution=(32, 24))
    stage.finalize()
    try:
        with (
            make_stage_renderer(stage, gpu_presentation=True) as renderer,
            Viewport(RenderProductSource(stage, PRODUCT)) as first,
            Viewport(RenderProductSource(stage, PRODUCT)) as second,
            Viewer(first, ViewerConfig(desktop=False)) as native,
            Viewer(second, ViewerConfig(desktop=False)) as browser,
        ):
            renderer.render()
            panes = []
            for viewer, viewport in ((native, first), (browser, second)):
                owner = viewer._host.sessions.connect().session_id
                pane = viewer.manager.open(viewport.source_id, owner=owner)["id"]
                viewer.manager.update(pane, owner=owner, visible=True, width=32, height=24)
                deadline = time.monotonic() + 3
                while viewer.manager.state(pane, owner=owner)["phase"] != "ready":
                    assert time.monotonic() < deadline
                    time.sleep(0.005)
                panes.append((owner, pane))
            gpu = native._frames._gpu
            slot = gpu.describe(*panes[0])
            gpu.presenter._open(SimpleNamespace(view=lambda: slot, session=SimpleNamespace(session_id=panes[0][0])))
            browser.control()
            # The native viewer updates last; its presentation must not take the browser viewer's pixels away.
            native.control()
            renderer.render()
            # The browser viewer serves its pane's image over HTTP once its delivery worker has encoded one.
            _, image, headers = wait_for_frame(browser, *panes[1])
            content_type = headers["Content-Type"]
            assert content_type in ("image/jpeg", "image/png")
            assert image.startswith(b"\x89PNG\r\n\x1a\n" if content_type == "image/png" else b"\xff\xd8")
            assert gpu.uses_gpu(panes[0])
            native_frame = gpu.read_frame(slot)
            assert native_frame is not None
            native.close()
            renderer.render()
            assert browser.manager.read_frame(panes[1][1], owner=panes[1][0]).pixels.shape == (24, 32, 4)
            # The browser kept its pixels while the same output also carried the native viewer's image.
            require_native_export(native_frame)
    finally:
        stage.close()


def test_one_viewer_shows_two_products_of_one_context() -> None:
    """A renderer publishes two products one at a time, and one viewer captures and requests each by source."""
    from isaacsim.viewer import Viewer, ViewerConfig
    from isaacsim.viewports.adapters import CameraNavigation

    stage = make_local_context()
    stage.create()
    for side, resolution in (("Left", (32, 24)), ("Right", (16, 12))):
        define_camera(
            stage,
            camera=f"/Viewer/{side}",
            product=f"/Viewer/{side}Product",
            resolution=resolution,
        )
    stage.finalize()
    try:
        with (
            make_stage_renderer(stage, ["/Viewer/LeftProduct", "/Viewer/RightProduct"]) as renderer,
            Viewport(
                RenderProductSource(stage, "/Viewer/LeftProduct"),
                navigation=CameraNavigation(path="/Viewer/Left"),
                label="Left",
            ) as left,
            Viewport(
                RenderProductSource(stage, "/Viewer/RightProduct"),
                navigation=CameraNavigation(path="/Viewer/Right"),
                label="Right",
            ) as right,
            Viewer([left, right], ViewerConfig(desktop=False)) as viewer,
        ):

            def render_only(product: str) -> None:
                for other in renderer.renderer.render_products:
                    renderer.renderer.set_product_enabled(other, other == product)
                renderer.render()

            assert (left.source_id, right.source_id) == (
                "/Viewer/LeftProduct/LdrColor",
                "/Viewer/RightProduct/LdrColor",
            )
            assert [(source["id"], source["label"]) for source in viewer.manager.sources()] == [
                ("/Viewer/LeftProduct/LdrColor", "Left"),
                ("/Viewer/RightProduct/LdrColor", "Right"),
            ]
            viewer.control()
            assert viewer.needs_render
            # Each product publishes its own ordinal; neither replaces the other's frame.
            render_only("/Viewer/LeftProduct")
            viewer.control()
            assert viewer.needs_render, "the right viewport has not rendered yet"
            render_only("/Viewer/RightProduct")
            viewer.control()
            assert not viewer.needs_render
            assert viewer.read_frame(timeout=5).read_pixels().shape == (24, 32, 4)
            assert viewer.read_frame(source_id=right.source_id, timeout=5).read_pixels().shape == (12, 16, 4)
            # Moving one camera asks only that viewport for a new frame.
            right_publication = right.read_publication()
            left.navigate({"orbit": [0.1, 0.0]})
            viewer.control()
            assert viewer.needs_render
            render_only("/Viewer/LeftProduct")
            viewer.control()
            assert not viewer.needs_render
            assert right.read_publication() == right_publication
    finally:
        stage.close()


@pytest.mark.parametrize("gpu", [False, True])
def test_native_presentation_keeps_explicit_cpu_captures_and_resize(gpu: bool) -> None:
    """Explicit CPU output supports retained screenshots alongside optional GPU output and resize.

    Args:
        gpu: Request optional native export, or exercise CPU output without an export.
    """
    from isaacsim.client.prims import Prim
    from isaacsim.viewer import Viewer, ViewerConfig
    from isaacsim.viewports.adapters import ContextOutput, Viewport

    stage = make_local_context()
    stage.create()
    define_camera(stage, resolution=(32, 24))
    stage.finalize()
    try:
        with (
            make_stage_renderer(stage, gpu_presentation=gpu) as renderer,
            Viewport(RenderProductSource(stage, PRODUCT)) as viewport,
        ):
            with Viewer(viewport, ViewerConfig(desktop=False)) as viewer:
                viewer.control()
                renderer.render()
                with closing(
                    ContextOutput(stage, "/Render/ViewportProduct/LdrColor", "/Render/ViewportProduct")
                ) as output:
                    native = output.read_frame()
                    if gpu:
                        require_native_export(native)
                    else:
                        assert not is_exported(native)
                    assert native.pixels.shape == (24, 32, 4)
                    held = viewer.read_frame()
                    assert held.pixels.shape == (24, 32, 4)
                    pixels = held.read_pixels().copy()
                    Prim(stage, "/Render/ViewportProduct").set_attribute_values(
                        "resolution", np.asarray([[48, 36]], dtype=np.int32)
                    )
                    for _ in range(8):
                        renderer.render()
                    current = viewer.read_frame()
                    assert is_exported(current) == gpu
                    assert current.pixels.shape == (36, 48, 4)
                    assert current.capture_id > held.capture_id
                    np.testing.assert_array_equal(held.read_pixels(), pixels)
    finally:
        stage.close()
    np.testing.assert_array_equal(held.read_pixels(), pixels)


@pytest.mark.parametrize("gpu", [False, True])
def test_native_completion_survives_concurrent_import_resize_and_shutdown(gpu: bool) -> None:
    """Finish GPU writes before descriptor access, including images retained beyond renderer shutdown.

    Args:
        gpu: Export native images without CPU readback, or publish CPU pixels only.
    """
    from concurrent.futures import ThreadPoolExecutor

    from isaacsim.client.prims import Prim

    stage = make_local_context()
    stage.create()
    define_camera(stage, resolution=(64, 48))
    stage.finalize()
    retained = []
    try:
        with make_stage_renderer(stage, gpu_presentation=gpu, cpu_readback=not gpu) as renderer:
            assert renderer.capture_id == 0
            previous = 0
            with (
                closing(ContextOutput(stage, "/Render/ViewportProduct/LdrColor", "/Render/ViewportProduct")) as output,
                ThreadPoolExecutor(max_workers=2) as pool,
            ):
                reads = []

                def check_read(read: Any, shape: tuple[int, int, int]) -> None:
                    info, pixels = read.result(timeout=2)
                    assert info["pixelFormat"] == "rgba"
                    assert info["codedSize"] == {"width": shape[1], "height": shape[0]}
                    assert pixels is None

                for index in range(20):
                    if index == 10:
                        Prim(stage, "/Render/ViewportProduct").set_attribute_values(
                            "resolution", np.asarray([[80, 60]], dtype=np.int32)
                        )
                    renderer.render()
                    frame = output.read_frame()
                    assert frame.capture_id == renderer.capture_id
                    assert frame.capture_id > previous
                    previous = frame.capture_id
                    if gpu and index == 0:
                        require_native_export(frame)
                    assert is_exported(frame) == gpu
                    shape = (48, 64, 4) if index < 10 else (60, 80, 4)
                    if not gpu:
                        assert frame.pixels.shape == shape
                        if index in (0, 10):
                            retained.append((frame, shape, frame.read_pixels().copy()))
                        continue
                    if index in (0, 10):
                        retained.append((frame, shape, None))
                    else:
                        reads.append((pool.submit(lambda frame=frame: (frame.owner.texture_info, frame.pixels)), shape))
                    # Each pending read holds its frame's image, and OpenGL exports a bounded number at a time.
                    while len(reads) > 4:
                        check_read(*reads.pop(0))
                for read in reads:
                    check_read(*read)
        # These leases have not been imported yet; shutdown must have drained their completion fences.
        for frame, shape, pixels in retained:
            if pixels is None:
                assert frame.owner.texture_info["codedSize"] == {"width": shape[1], "height": shape[0]}
            else:
                np.testing.assert_array_equal(frame.read_pixels(), pixels)
    finally:
        stage.close()


def test_native_only_render_does_not_request_pixel_readback() -> None:
    """Complete renders that only export native images, publishing no pixels."""
    stage = make_local_context()
    stage.create()
    define_camera(stage, resolution=(32, 24))
    stage.finalize()
    try:
        with make_stage_renderer(stage, gpu_presentation=True, cpu_readback=False) as renderer:
            previous = 0
            for _ in range(3):
                renderer.render()
                capture = renderer.capture_id
                assert capture > previous
                values = stage.read("/Render/ViewportProduct/LdrColor", frame_attribute("/Render/ViewportProduct"))
                with closing(
                    ContextOutput(stage, "/Render/ViewportProduct/LdrColor", "/Render/ViewportProduct")
                ) as output:
                    require_native_export(output.read_frame())
                assert values[1].numpy().size == 0
                assert decode_frame_metadata(values[0]).output_ordinal == capture
                assert renderer.capture_id == capture
                previous = capture
    finally:
        stage.close()


@pytest.mark.parametrize("gpu,cpu", [(False, True), (True, True), (True, False)])
def test_scheduled_output_configuration_is_independent_of_viewport_lifecycle(gpu: bool, cpu: bool) -> None:
    """Closing a viewport cannot change configured output or invalidate a retained frame.

    Args:
        gpu: Enable optional native images.
        cpu: Enable CPU pixels alongside any images.
    """
    from isaacsim.simulation import make_simulation
    from isaacsim.viewer import Viewer, ViewerConfig

    with closing(make_local_context()) as context:
        context.create()
        define_camera(context, resolution=(32, 24))
        context.finalize()
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            with Viewport(
                RenderProductSource(context, PRODUCT, render_var="/Render/ViewportProduct/LdrColor")
            ) as viewport:
                with Viewer(viewport, ViewerConfig(desktop=False)) as viewer:
                    simulation.attach_participant("viewer_control", viewer.control, position=1)
                    config = make_config([PRODUCT], gpu_presentation=gpu, cpu_readback=cpu)
                    simulation.attach_participant("renderer", manager.make_renderer(config), position=2)
                    simulation.step(20_000_000)
                    with closing(
                        ContextOutput(context, "/Render/ViewportProduct/LdrColor", "/Render/ViewportProduct")
                    ) as output:
                        retained = output.read_frame()
                        if gpu:
                            require_native_export(retained)
                        exported = is_exported(retained)
                        assert exported == gpu
                        assert (retained.pixels is not None) == (cpu or not exported)
                        if retained.pixels is not None:
                            saved = retained.read_pixels().copy()
                        viewer.close()
                        viewport.close()
                        simulation.step(20_000_000)
                        latest = output.read_frame()
                        assert latest.capture_id > retained.capture_id
                        assert is_exported(latest) == gpu
                        assert (latest.pixels is not None) == (cpu or not exported)
                        if retained.pixels is not None:
                            np.testing.assert_array_equal(retained.read_pixels(), saved)
                        # Reads never render or advance the publication.
                        assert output.read_frame().capture_id == latest.capture_id


def test_renderer_requires_an_output() -> None:
    """Reject configurations that publish neither native images nor pixels."""
    config = make_config([PRODUCT], cpu_readback=False)
    with pytest.raises(StatusError, match="needs gpuPresentation") as participant:
        manager.make_renderer(config)
    assert participant.value.code == StatusCode.INVALID_ARGUMENT
    with closing(make_local_context()) as context:
        context.create()
        define_camera(context)
        context.finalize()
        with pytest.raises(StatusError, match="needs gpuPresentation") as direct:
            manager.StageRenderer(context.stage_id, config)
        assert direct.value.code == StatusCode.INVALID_ARGUMENT
