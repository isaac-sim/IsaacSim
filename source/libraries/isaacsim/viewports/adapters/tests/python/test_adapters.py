# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Heterogeneous output lifetimes and visualizer authoring, without a GPU or optional SDK."""

from __future__ import annotations

import threading
import time
from collections.abc import Iterator

import numpy as np
import pytest
from isaacsim.viewports.adapters import CameraOutput, EmbeddedVisualizer, RendererOutput
from isaacsim.viewports.manager import ViewportFrame, ViewportManager
from isaacsim.viewports.visualizers import VisualizerManager


@pytest.mark.parametrize(
    "url", ["https://example.com", "file:///tmp/view", "http://localhost:8080", "http://a:b@127.0.0.1"]
)
def test_embedded_visualizer_rejects_unapproved_origins(url: str) -> None:
    """Verify embedded visualizer rejects unapproved origins.

    Args:
        url: Test input for url.
    """
    with pytest.raises(ValueError):
        EmbeddedVisualizer(url)


def test_external_viewer_does_not_claim_to_render_unhandled_objects() -> None:
    """Verify external viewer does not claim to render unhandled objects."""
    backend = EmbeddedVisualizer("http://127.0.0.1:8080")
    backend.replace_scene({})
    with pytest.raises(ValueError, match="does not accept"):
        backend.replace_scene({"point": {"value": [1, 2, 3]}})
    backend.close()


@pytest.fixture
def renderer_output() -> Iterator[RendererOutput]:
    """Provide the base image-preview adapter without a renderer or stage."""
    output = RendererOutput(lambda: None)
    try:
        yield output
    finally:
        output.close()


@pytest.mark.parametrize("source", ["DepthSD", "DistanceToCameraSD", "DistanceToImagePlaneSD"])
def test_distance_previews_preserve_raw_frames(source: str) -> None:
    """Convert invalid backgrounds and finite distances without modifying the retained sensor values, without an output.

    Args:
        source: Distance output variable.
    """
    depth = np.array([[2, 4, 6, np.inf, np.nan, 0]], dtype=np.float32)
    original = depth.copy()
    frame = ViewportFrame(depth, 1)
    assert RendererOutput.describe_preview(source)["data_type"] == "float"
    np.testing.assert_array_equal(RendererOutput.preview_pixels(frame, source)[0, :, 0], [1, 0.5, 0, 0, 0, 0])
    np.testing.assert_array_equal(frame.read_pixels(), original)
    np.testing.assert_array_equal(RendererOutput.preview_pixels(ViewportFrame(np.ones((1, 2, 1)), 2), source), 1)


@pytest.mark.parametrize("wrapped", [False, True])
def test_normal_preview_is_opt_in(wrapped: bool, renderer_output: RendererOutput) -> None:
    """Map signed normals to RGB while non-raw sources and ordinary color keep their original pixels, from any output.

    Args:
        wrapped: Whether to wrap the adapter as a camera output.
        renderer_output: Native output adapter owned by the fixture.
    """
    output = renderer_output
    if wrapped:
        output = CameraOutput(output, lambda frame: None)
    normals = np.array([[[-1, 0, 1], [0, 0, 0], [np.nan, 0, 1]]], dtype=np.float32)
    original = normals.copy()
    frame = ViewportFrame(normals, 1)
    assert output.describe_preview("NormalSD")["data_type"] == "normal3f"
    np.testing.assert_array_equal(output.preview_pixels(frame, "NormalSD")[0], [[0, 0.5, 1], [0, 0, 0], [0, 0, 0]])
    np.testing.assert_array_equal(frame.read_pixels(), original)
    assert output.describe_preview("NormalSD", "lpe") == {}
    np.testing.assert_array_equal(output.preview_pixels(frame, "NormalSD", "lpe"), original)
    np.testing.assert_array_equal(output.preview_pixels(frame, "LdrColor"), original)


def test_camera_calibration_wrapper_preserves_picking() -> None:
    """Keep source picking available through a calibration adapter and stop it on close."""
    from types import SimpleNamespace

    backend = SimpleNamespace(
        describe=lambda: {"type": "image"},
        set_demand=lambda **demand: None,
        close=lambda: None,
        picking_capabilities=lambda: {"point": True},
        pick=lambda request: {"hits": [{"object_id": "marker"}]},
    )
    output = CameraOutput(backend, lambda frame: None)
    assert output.picking_capabilities()["point"]
    assert output.pick({"x": 0.2, "y": 0.3}) == {"hits": [{"object_id": "marker"}]}
    output.close()
    assert not output.picking_capabilities()["point"]
    with pytest.raises(RuntimeError, match="closed"):
        output.pick({"x": 0.2, "y": 0.3})


def test_camera_output_closes_native_output(renderer_output: RendererOutput) -> None:
    """Closing a camera wrapper forwards valid demand dimensions and closes its output."""
    wrapped = CameraOutput(renderer_output, lambda frame: None)
    wrapped.set_demand(visible=True, width=640, height=480)
    assert not wrapped.closed and not renderer_output.closed
    wrapped.close()
    wrapped.close()
    assert wrapped.closed and renderer_output.closed
    assert renderer_output.read_frame() is None


def test_closed_answers_without_waiting_for_a_running_read() -> None:
    """``closed`` reports promptly while a read holds the output, including while ``close()`` waits behind it."""
    started, release = threading.Event(), threading.Event()

    def read() -> None:
        started.set()
        assert release.wait(5)

    output = RendererOutput(read)
    reader = threading.Thread(target=output.read_frame)
    closer = threading.Thread(target=output.close)
    reader.start()
    try:
        assert started.wait(2)
        began = time.monotonic()
        assert not output.closed
        closer.start()
        time.sleep(0.05)
        # `close()` waits for the read before marking the output closed.
        assert not output.closed
        assert time.monotonic() - began < 1
    finally:
        release.set()
        reader.join(5)
        if closer.ident is not None:
            closer.join(5)
    assert output.closed


def test_close_releases_the_last_requested_demand() -> None:
    """Closing an output hides it once at its last requested size, then ignores further demand."""
    demands = []
    output = RendererOutput(lambda: None, demand=lambda **demand: demands.append(demand))
    output.set_demand(visible=True, width=640, height=480)
    assert not output.closed
    output.close()
    output.close()
    assert output.closed
    output.set_demand(visible=True, width=320, height=240)
    assert demands == [
        {"visible": True, "width": 640, "height": 480},
        {"visible": False, "width": 640, "height": 480},
    ]


def test_camera_output_releases_wrapped_demand_on_close() -> None:
    """A camera wrapper forwards its final hidden demand to the wrapped output before closing it."""
    demands = []
    inner = RendererOutput(lambda: None, demand=lambda **demand: demands.append(demand))
    wrapped = CameraOutput(inner, lambda frame: None)
    wrapped.set_demand(visible=True, width=64, height=32)
    wrapped.close()
    assert demands[-1] == {"visible": False, "width": 64, "height": 32}
    assert inner.read_frame() is None


@pytest.mark.parametrize(
    "url",
    [
        "http://127.0.0.1:65536",
        "http://127.0.0.1:",
        "http://127.0.0.1/a\\b",
        "http://127.0.0.1/a\nb",
        "http://127.0.0.1/\x7f",
    ],
)
def test_embedded_visualizer_rejects_invalid_ports_and_characters(url: str) -> None:
    """A loopback URL still needs a valid port and no control characters or backslashes.

    Args:
        url: Loopback URL with an invalid port or character.
    """
    with pytest.raises(ValueError, match="http://127.0.0.1"):
        EmbeddedVisualizer(url)


def test_embedded_visualizer_forwards_scenes_and_cleans_up_once() -> None:
    """Each scene reaches the writer until close, which runs the cleanup once and drops later scenes."""
    scenes, cleanups = [], []
    backend = EmbeddedVisualizer(
        "http://127.0.0.1:8080/view", replace_scene=scenes.append, close=lambda: cleanups.append(1)
    )
    assert backend.describe() == {"type": "embedded", "url": "http://127.0.0.1:8080/view", "scene_updates": True}
    backend.set_demand(visible=True, width=64, height=32)
    backend.replace_scene({"point": {"value": [1, 2, 3]}})
    assert scenes == [{"point": {"value": [1, 2, 3]}}]
    backend.close()
    backend.close()
    backend.replace_scene({"point": {"value": [4, 5, 6]}})
    assert scenes == [{"point": {"value": [1, 2, 3]}}] and cleanups == [1]
    assert EmbeddedVisualizer("http://127.0.0.1").describe()["scene_updates"] is False


def test_embedded_visualizer_reports_callback_failures() -> None:
    """Non-callable callbacks are type errors, and a failing writer surfaces as RuntimeError."""
    with pytest.raises(TypeError):
        EmbeddedVisualizer("http://127.0.0.1", replace_scene=1)
    with pytest.raises(TypeError):
        EmbeddedVisualizer("http://127.0.0.1", close="cleanup")

    def fail(objects: dict) -> None:
        raise OSError("viewer is gone")

    backend = EmbeddedVisualizer("http://127.0.0.1", replace_scene=fail)
    with pytest.raises(RuntimeError, match="viewer is gone"):
        backend.replace_scene({"point": {"value": [1, 2, 3]}})
    backend.close()


def test_a_factory_may_return_a_native_visualizer_backend() -> None:
    """A native backend from a Python factory is called directly, without the Python backend adapter."""
    scenes = []

    def replace_scene(objects: dict) -> None:
        if "fail" in objects:
            raise OSError("viewer is gone")
        scenes.append(objects)

    backend = EmbeddedVisualizer("http://127.0.0.1:8080/view", replace_scene=replace_scene)
    viewports = ViewportManager()
    visualizers = VisualizerManager(viewports)
    visualizers.register("debug", lambda: backend, label="Debug", provider="test")
    visualizers.put_object("debug", "point", {"value": [1, 2, 3]})
    try:
        viewport = viewports.open("visualizer:debug", owner="client")["id"]
        deadline = time.monotonic() + 3
        while viewports.state(viewport, owner="client")["phase"] == "starting" and time.monotonic() < deadline:
            time.sleep(0.005)
        state = viewports.state(viewport, owner="client")
        assert state["phase"] == "ready", state
        assert scenes == [{"point": {"value": [1, 2, 3]}}]
        # The Python backend adapter would report the native backend's RuntimeError again under its type name.
        with pytest.raises(RuntimeError, match="OSError: viewer is gone") as error:
            visualizers.put_object("debug", "fail", {"value": 0})
        assert "RuntimeError" not in str(error.value)
    finally:
        viewports.stop()
    assert viewports.wait_stopped()


def test_renderer_output_rejects_invalid_callbacks_and_dimensions() -> None:
    """Callbacks that are not callable raise TypeError; demand outside [1, 8192] raises ValueError and is not sent."""
    for read in (None, 1):
        with pytest.raises(TypeError):
            RendererOutput(read)
    with pytest.raises(TypeError):
        RendererOutput(lambda: None, demand=1)
    demands = []
    output = RendererOutput(lambda: None, demand=lambda **demand: demands.append(demand))
    for width, height in ((0, 1), (1, 0), (8193, 1), (1, 8193)):
        with pytest.raises(ValueError, match=f"{width}x{height} are outside"):
            output.set_demand(visible=True, width=width, height=height)
    output.set_demand(visible=True, width=8192, height=1)
    output.close()
    assert demands == [{"visible": True, "width": 8192, "height": 1}, {"visible": False, "width": 8192, "height": 1}]


def test_camera_output_attaches_the_camera_of_each_frame() -> None:
    """The reader receives each frame and its snapshot is attached; None leaves the frame uncalibrated."""
    from isaacsim.viewports.manager import CameraSnapshot

    frames = iter([ViewportFrame(np.zeros((2, 4, 4), np.uint8), ordinal) for ordinal in (1, 2, 3)])
    asked = []

    def camera_for_frame(frame: ViewportFrame) -> CameraSnapshot | None:
        asked.append(frame.frame_id)
        if frame.frame_id == 3:
            raise LookupError("no calibration recorded for capture 3")
        return CameraSnapshot(np.eye(4), np.eye(4), 4, 2) if frame.frame_id == 1 else None

    output = CameraOutput(RendererOutput(lambda: next(frames)), camera_for_frame)
    first = output.read_frame()
    assert first.frame_id == 1 and first.camera.width == 4
    assert output.read_frame().camera is None
    with pytest.raises(RuntimeError, match="no calibration recorded for capture 3"):
        output.read_frame()
    assert asked == [1, 2, 3]
    output.close()
    with pytest.raises(TypeError):
        CameraOutput(RendererOutput(lambda: None), None)


def test_camera_output_closes_the_wrapped_output_when_hiding_fails() -> None:
    """A failing hidden demand is raised, and the wrapped output is still closed."""

    def demand(*, visible: bool, width: int, height: int) -> None:
        if not visible:
            raise OSError("producer is gone")

    inner = RendererOutput(lambda: None, demand=demand)
    wrapped = CameraOutput(inner, lambda frame: None)
    wrapped.set_demand(visible=True, width=64, height=32)
    with pytest.raises(RuntimeError, match="producer is gone"):
        wrapped.close()
    assert wrapped.closed and inner.closed
