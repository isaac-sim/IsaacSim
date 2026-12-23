# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Viewport consumers read context buffers without owning a native renderer."""

from __future__ import annotations

import time
from collections.abc import Iterator
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing
from typing import Any

import numpy as np
import pytest
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.common.frames import frame_attribute, frame_metadata_attribute
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.viewports.adapters import CallbackSource, CameraNavigation, ContextOutput, RenderProductSource, Viewport
from isaacsim_test import SIMULATION_STAGE_HEADER


@pytest.mark.parametrize("backend", [Backend.OPENUSD, Backend.OVSTAGE])
def test_navigation_writes_the_original_camera_matrix(backend: Backend) -> None:
    """Reuse the navigation matrix directly, preserving translation and row-vector rotation conventions."""
    from isaacsim.viewports.authoring import OrbitCamera
    from pxr import Gf

    stage = make_usd_context(Backend.OPENUSD)
    stage.create_from_string(
        SIMULATION_STAGE_HEADER + 'def Xform "Parent" {\n double3 xformOp:translate = (10, 20, 30)\n'
        ' uniform token[] xformOpOrder = ["xformOp:translate"]\n}'
    )
    define_camera(stage, camera="/Parent/Camera")
    if backend == Backend.OVSTAGE:
        source = stage.export_to_string()
        stage.close()
        stage = make_usd_context(backend)
        stage.create_from_string(source)
    try:
        with Viewport(
            RenderProductSource(stage, PRODUCT), navigation=CameraNavigation(path="/Parent/Camera")
        ) as viewport:
            for azimuth in (-180, -37, 0, 90, 180):
                camera = OrbitCamera((1, 2, 3), 7, azimuth, 22, (0, 0, 1))
                transform = camera.matrix()
                viewport.write_camera_transform(transform)
                assert not viewport.flush_camera()
                np.testing.assert_allclose(viewport._orbit.matrix(), transform, atol=1e-12)
                position = stage.read("/Parent/Camera", "xform:world:position").numpy()[0]
                quaternion = stage.read("/Parent/Camera", "xform:world:orientation").numpy()[0]
                stored = Gf.Matrix4d(1)
                stored.SetRotate(Gf.Quatd(float(quaternion[3]), Gf.Vec3d(*quaternion[:3])))
                stored.SetTranslateOnly(Gf.Vec3d(*position))
                np.testing.assert_allclose(np.asarray(stored).ravel(), transform, atol=1e-12)
    finally:
        stage.close()


#: RenderProduct that `define_camera` authors by default.
PRODUCT = "/Render/ViewportProduct"


def define_camera(
    stage: Any,
    *,
    camera: str = "/ViewportCamera",
    product: str = PRODUCT,
    resolution: tuple[int, int] = (1280, 720),
    outputs: tuple[str, ...] = ("LdrColor",),
) -> None:
    """Define a viewport camera with a wide lens and its render product, the way the viewer examples do.

    Args:
        stage: Authoring context.
        camera: Camera prim path.
        product: RenderProduct path; its outputs are its children, such as ``{product}/LdrColor``.
        resolution: Product width and height in pixels.
        outputs: RenderVar source names, in order.
    """
    from isaacsim.client.prims.sensors.rendered import CameraSensor

    # The OpenGL renderer's ID, spelled out: the adapters do not depend on a renderer, and these tests draw nothing.
    sensor = CameraSensor.define(stage, camera, product_paths=[product], outputs=list(outputs), provider="lite.gl")
    sensor.get_render_products().set_resolutions(list(resolution))
    lens = sensor.get_cameras()
    lens.set_focal_lengths([1.8147562])
    lens.set_clipping_ranges(near_distances=[1.0], far_distances=[10_000_000.0])
    lens.set_local_poses(translations=[0.0, 0.0, 7.0], orientations=[0.0, 0.0, 0.0, 1.0])


def test_frame_consumers_do_not_load_renderers() -> None:
    """Import client subscriptions and backend previews without loading either renderer implementation."""
    import subprocess
    import sys

    subprocess.run(
        [
            sys.executable,
            "-c",
            "import sys; import isaacsim.viewports.adapters; "
            "assert not any(m.startswith('isaacsim.rendering') for m in sys.modules); "
            "assert 'isaacsim.viewports.authoring.bindings._bindings' not in sys.modules",
        ],
        check=True,
    )


def test_pane_sizes_never_change_product_resolution() -> None:
    """Independent viewers only change presentation, including when their last pane closes."""
    from isaacsim.viewports.manager import ViewportManager

    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    define_camera(stage, resolution=(12, 8))
    manager = ViewportManager()
    try:
        with (
            Viewport(RenderProductSource(stage, PRODUCT)) as first,
            Viewport(RenderProductSource(stage, PRODUCT), source_id="second") as second,
        ):
            # Viewers read the borrowed context through the viewport.
            assert first.source.context is stage and second.source.context is stage
            assert first.source_id == "/Render/ViewportProduct/LdrColor" and second.source_id == "second"
            assert not first.visible
            first.register(manager)
            second.register(manager)
            a = manager.open(first.source_id, owner="a")["id"]
            b = manager.open(second.source_id, owner="b")["id"]
            manager.update(a, owner="a", visible=True, width=32, height=96)
            manager.update(b, owner="b", visible=True, width=800, height=480)
            assert first.visible and second.visible
            np.testing.assert_array_equal(stage.read("/Render/ViewportProduct", "resolution").numpy(), [[12, 8]])
            manager.close(a, owner="a")
            assert not first.visible and second.visible
            stage.write("/Render/ViewportProduct", "resolution", np.asarray([[24, 16]], dtype=np.int32))
            manager.close(b, owner="b")
            assert not second.visible
            np.testing.assert_array_equal(stage.read("/Render/ViewportProduct", "resolution").numpy(), [[24, 16]])
    finally:
        manager.stop()
        assert manager.wait_stopped()
        stage.close()


def test_registration_follows_one_manager_at_a_time() -> None:
    """A viewport registers with one manager, refuses to leave open subscriptions, and can move after a stop."""
    from isaacsim.viewports.manager import ViewportManager

    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    define_camera(stage)
    first, second = ViewportManager(), ViewportManager()
    try:
        with Viewport(RenderProductSource(stage, PRODUCT), label="Main") as viewport:
            viewport.unregister()  # Nothing registered yet.
            viewport.register(first)
            assert [(source["id"], source["label"]) for source in first.sources()] == [(viewport.source_id, "Main")]
            with pytest.raises(RuntimeError, match="already registered"):
                viewport.register(second)
            pane = first.open(viewport.source_id, owner="a")["id"]
            with pytest.raises(ValueError, match="open viewports"):
                viewport.unregister()
            first.close(pane, owner="a")
            viewport.unregister()
            assert first.sources() == []
            viewport.register(second)
            # A stopped manager has already released the source, so unregistering only forgets it.
            second.stop()
            assert second.wait_stopped()
            assert not viewport.visible
            viewport.unregister()
            viewport.register(first)
        with pytest.raises(RuntimeError, match="closed"):
            viewport.register(second)
    finally:
        for manager in (first, second):
            manager.stop()
            assert manager.wait_stopped()
        stage.close()


@pytest.mark.parametrize(
    "transform",
    [
        np.zeros(16),
        np.full(16, np.nan),
        np.eye(3).ravel(),
        np.array([[1, 0, 0, 0.5], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], dtype=np.float64).ravel(),
    ],
    ids=["zero", "nan", "shape", "projective"],
)
def test_navigation_rejects_invalid_transforms(transform: np.ndarray) -> None:
    """Reject navigation matrices that are not finite rigid camera transforms."""
    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    try:
        define_camera(stage)
        with Viewport(
            RenderProductSource(stage, PRODUCT), navigation=CameraNavigation(path="/ViewportCamera")
        ) as viewport:
            with pytest.raises(ValueError):
                viewport.write_camera_transform(transform)
    finally:
        stage.close()


def test_viewport_constructor_rejects_missing_render_var() -> None:
    """Fail at construction when the output paths do not exist instead of on the first read."""
    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    try:
        define_camera(stage)
        with pytest.raises(StatusError):
            Viewport(RenderProductSource(stage, PRODUCT, render_var="/Missing"))
    finally:
        stage.close()


def test_producer_error_rows_raise_the_producer_failure() -> None:
    """Report a published error row as the producer's failure instead of an empty frame."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(
        SIMULATION_STAGE_HEADER + 'def RenderVar "Color" {\n string sourceName = "LdrColor"\n}\n'
        'def RenderProduct "Product" {\n rel orderedVars = [</Color>]\n int2 resolution = (4, 3)\n}\n'
    )
    try:
        metadata = np.asarray([[1, 1, 1, 0]], dtype=np.uint64)
        error = np.array([list(b"broken output")], dtype=np.uint8)
        stage.write(
            "/Color",
            frame_attribute("/Product"),
            (metadata, np.zeros((1, 0), np.uint8), error, np.zeros((1, 0), np.uint64)),
        )
        stage.write("/Color", frame_metadata_attribute("/Product"), (metadata,))
        with pytest.raises(StatusError, match="broken output") as failure:
            ContextOutput(stage, "/Color", product="/Product").read_frame()
        assert failure.value.code == StatusCode.INTERNAL_ERROR
    finally:
        stage.close()


def test_navigation_accepts_single_precision_and_rejects_writes_after_close() -> None:
    """Accept float32 rigid transforms, then refuse navigation once the viewport is closed."""
    from isaacsim.viewports.authoring import OrbitCamera

    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    try:
        define_camera(stage)
        transform = np.asarray(OrbitCamera((1, 2, 3), 7, 37, 22, (0, 0, 1)).matrix(), dtype=np.float32)
        viewport = Viewport(RenderProductSource(stage, PRODUCT), navigation=CameraNavigation(path="/ViewportCamera"))
        viewport.write_camera_transform(transform)
        np.testing.assert_allclose(
            stage.read("/ViewportCamera", "xform:world:position").numpy()[0], transform[12:15], atol=1e-5
        )
        viewport.close()
        with pytest.raises(RuntimeError, match="closed"):
            viewport.write_camera_transform(transform)
    finally:
        stage.close()


@pytest.mark.parametrize("reset", [False, True])
def test_scheduled_navigation_respects_parent_and_camera_reset(reset: bool) -> None:
    """Write a world pose through an activation view without changing the authored parent.

    Args:
        reset: Whether the camera ignores its parent transform.
    """
    from isaacsim.context.local import make_local_context
    from isaacsim.simulation import PythonParticipant, make_simulation
    from isaacsim.viewports.authoring import OrbitCamera

    authored = make_usd_context(Backend.OPENUSD)
    authored.create_from_string(
        SIMULATION_STAGE_HEADER + 'def Xform "Parent" {\n double3 xformOp:translate = (10, 20, 30)\n'
        ' uniform token[] xformOpOrder = ["xformOp:translate"]\n}'
    )
    define_camera(authored, camera="/Parent/Camera")
    if reset:
        order = authored.read("/Parent/Camera", "xformOpOrder")[0]
        authored.write("/Parent/Camera", "xformOpOrder", [["!resetXformStack!", *order]])
    source = authored.export_to_string()
    authored.close()
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(source)
    # Cached fabric transforms of ordinary authored ancestors are not authoritative.
    stale = np.eye(4)
    stale[3, :3] = (100, 200, 300)
    stage.write("/Parent", "omni:fabric:worldMatrix", stale.reshape(1, 16))
    desired = np.asarray(OrbitCamera((1, 2, 3), 7, 31, 22, (0, 0, 1)).matrix()).reshape(4, 4)
    try:
        with (
            make_simulation(stage.stage_id) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            with Viewport(
                RenderProductSource(context, PRODUCT, render_var="/Render/ViewportProduct/LdrColor"),
                navigation=CameraNavigation(path="/Parent/Camera"),
            ) as viewport:

                def navigate(view):
                    viewport.write_camera_transform(desired.ravel(), context=view)
                    yield

                simulation.attach_participant("capture", PythonParticipant(navigate), position=1)
                simulation.step(1)
                local = context.read("/Parent/Camera", "omni:xform").numpy().reshape(4, 4)
                parent = np.eye(4)
                if not reset:
                    parent[3, :3] = (10, 20, 30)
                np.testing.assert_allclose(local @ parent, desired, atol=1e-12)
                simulation.close()
    finally:
        stage.close()


@pytest.mark.parametrize("backend", [Backend.OPENUSD, Backend.OVSTAGE])
def test_camera_navigation_without_a_viewer(backend: Backend) -> None:
    """Each viewport owns its navigation and coalesces gestures without a window or application host."""
    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    define_camera(stage)
    define_camera(
        stage,
        camera="/SecondCamera",
        product="/SecondProduct",
    )
    if backend == Backend.OVSTAGE:
        source = stage.export_to_string()
        stage.close()
        stage = make_usd_context(backend)
        stage.create_from_string(source)
    first_camera = CameraNavigation(path="/ViewportCamera", eye=(4, -3, 2), target=(1, 2, 0.5))
    second_camera = CameraNavigation(path="/SecondCamera", eye=(-3, 2, 4))
    try:
        with (
            Viewport(RenderProductSource(stage, PRODUCT), navigation=first_camera) as first,
            Viewport(RenderProductSource(stage, "/SecondProduct"), navigation=second_camera) as second,
        ):
            assert first.navigation is first_camera
            assert first.flush_camera()
            assert second.flush_camera()
            np.testing.assert_allclose(
                stage.read(first_camera.path, "xform:world:position").numpy()[0], first_camera.eye
            )
            before = second.navigation_state()
            writes = []
            write = first.source._write_camera

            def record(path, transform, **kwargs):
                writes.append(transform)
                write(path, transform, **kwargs)

            first.source._write_camera = record
            first.navigate({"orbit": [10, 5]})
            first.navigate({"pan": [0.1, 0.2]})
            assert first.flush_camera()
            assert not first.flush_camera()
            assert len(writes) == 1
            assert second.navigation_state() == before
            np.testing.assert_allclose(
                stage.read(second_camera.path, "xform:world:position").numpy()[0], second_camera.eye
            )
        # The viewport owns the binding, not the scene prim or the borrowed context.
        np.testing.assert_allclose(stage.read(second_camera.path, "xform:world:position").numpy()[0], second_camera.eye)
        with pytest.raises(RuntimeError, match="closed"):
            first.navigate({"orbit": [1, 0]})
    finally:
        stage.close()


def test_click_reports_the_world_ray_without_moving_the_camera() -> None:
    """A click maps a normalized image point through the camera lens to a world-space ray."""
    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    define_camera(stage, resolution=(640, 480))
    camera = CameraNavigation(path="/ViewportCamera", eye=(4, -3, 2), target=(1, 2, 0.5))
    rays = []
    try:
        with Viewport(
            RenderProductSource(stage, PRODUCT), navigation=camera, on_click=lambda *ray: rays.append(ray)
        ) as viewport:
            assert viewport.flush_camera()
            viewport.navigate({"click": [0.5, 0.5]})
            viewport.navigate({"click": [0.0, 0.0]})
            with pytest.raises(ValueError, match="click"):
                viewport.navigate({"click": [float("nan"), 0.0]})
            assert not viewport.flush_camera()
        right, up, back = np.reshape(camera.orbit.matrix(), (4, 4))[:3, :3]
        tangent = 20.955 / (2 * 18.147562)
        corner = -back - tangent * right + tangent * 480 / 640 * up
        np.testing.assert_allclose(rays[0][0], camera.eye)
        forward = np.subtract(camera.target, camera.eye)
        np.testing.assert_allclose(rays[0][1], forward / np.linalg.norm(forward), atol=1e-6)
        np.testing.assert_allclose(rays[1][1], corner / np.linalg.norm(corner), atol=1e-6)
        with pytest.raises(ValueError, match="requires navigation"):
            Viewport(RenderProductSource(stage, PRODUCT), on_click=print)
    finally:
        stage.close()


def test_click_callback_runs_unlocked_after_queued_gestures() -> None:
    """A click ray uses the pose before its request's gestures, and the callback may close the viewport."""
    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    define_camera(stage, resolution=(640, 480))
    camera = CameraNavigation(path="/ViewportCamera", eye=(4, -3, 2), target=(1, 2, 0.5))
    calls = []

    def try_lock() -> bool:
        if not viewport._lock.acquire(timeout=0):
            return False
        viewport._lock.release()
        return True

    def on_click(origin: np.ndarray, direction: np.ndarray) -> None:
        # The lock is reentrant, so probe it from another thread to prove it is released.
        with ThreadPoolExecutor() as pool:
            assert pool.submit(try_lock).result(), "Viewport lock held during on_click"
        calls.append((origin, viewport.navigation_state()))
        if len(calls) == 2:
            viewport.close()

    viewport = Viewport(RenderProductSource(stage, PRODUCT), navigation=camera, on_click=on_click)
    try:
        assert viewport.flush_camera()
        state = viewport.navigate({"click": [0.5, 0.5], "orbit": [20, 0]})
        np.testing.assert_allclose(calls[0][0], camera.eye)
        assert calls[0][1] == state != camera.orbit.as_dict()
        assert viewport.flush_camera()
        viewport.navigate({"click": [0.25, 0.75]})
        assert len(calls) == 2
        with pytest.raises(RuntimeError, match="closed"):
            viewport.navigate({"click": [0.5, 0.5]})
    finally:
        viewport.close()
        stage.close()


def test_click_errors_are_wrapped_and_clicks_need_a_callback() -> None:
    """Callback failures are not reported as invalid gestures, and clicks without on_click are rejected."""
    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    define_camera(stage)

    def on_click(origin: np.ndarray, direction: np.ndarray) -> None:
        raise ValueError("application bug")

    try:
        with Viewport(
            RenderProductSource(stage, PRODUCT), navigation=CameraNavigation(path="/ViewportCamera"), on_click=on_click
        ) as viewport:
            with pytest.raises(RuntimeError, match="on_click failed: application bug") as raised:
                viewport.navigate({"click": [0.5, 0.5], "orbit": [20, 0]})
            assert isinstance(raised.value.__cause__, ValueError)
            assert viewport.flush_camera()
            for point in ([1.5, 0.5], [0.5, float("inf")], [0.5]):
                with pytest.raises(ValueError):
                    viewport.navigate({"click": point})
        with Viewport(
            RenderProductSource(stage, PRODUCT), navigation=CameraNavigation(path="/ViewportCamera")
        ) as viewport:
            with pytest.raises(ValueError):
                viewport.navigate({"click": [0.5, 0.5]})
    finally:
        stage.close()


def test_click_reads_the_authored_lens() -> None:
    """The click ray follows the camera focal length and aperture rather than defaults."""
    from isaacsim.client.prims import Camera as CameraPrim

    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    define_camera(stage, resolution=(400, 400))
    lens = CameraPrim(stage, "/ViewportCamera")
    lens.set_focal_lengths([2.0])
    lens.set_apertures(horizontal_apertures=[4.0])
    camera = CameraNavigation(path="/ViewportCamera", eye=(0, -5, 0), target=(0, 0, 0))
    rays = []
    try:
        with Viewport(
            RenderProductSource(stage, PRODUCT), navigation=camera, on_click=lambda *ray: rays.append(ray)
        ) as viewport:
            viewport.navigate({"click": [1.0, 0.0]})
        right, up, back = np.reshape(camera.orbit.matrix(), (4, 4))[:3, :3]
        corner = right + up - back
        np.testing.assert_allclose(rays[0][1], corner / np.linalg.norm(corner), atol=1e-6)
    finally:
        stage.close()


@pytest.mark.parametrize(
    ("author", "message"),
    [
        (lambda camera, product: camera.set_aperture_offsets(horizontal_offsets=[0.5]), "aperture offsets"),
        (lambda camera, product: camera.set_aperture_offsets(vertical_offsets=[0.5]), "aperture offsets"),
        (lambda camera, product: camera.set_projections(["orthographic"]), "perspective"),
        (lambda camera, product: product.set_data_windows_ndc([[0.0, 0.0, 0.5, 1.0]]), "dataWindowNDC"),
        (lambda camera, product: camera.set_focal_lengths([0.0]), "positive"),
        (lambda camera, product: camera.set_focal_lengths([float("nan")]), "positive"),
        (lambda camera, product: camera.set_apertures(horizontal_apertures=[float("inf")]), "positive"),
        (lambda camera, product: camera.set_apertures(horizontal_apertures=[0.0]), "positive"),
    ],
    ids=[
        "horizontal-offset",
        "vertical-offset",
        "orthographic",
        "crop",
        "zero-focal-length",
        "nan-focal-length",
        "infinite-aperture",
        "zero-aperture",
    ],
)
def test_click_rejects_lenses_it_cannot_model(author: Any, message: str) -> None:
    """Clicks are refused at construction rather than reporting rays that miss the clicked pixel."""
    from isaacsim.client.prims import Camera as CameraPrim
    from isaacsim.client.prims.render import RenderProduct

    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    define_camera(stage)
    author(CameraPrim(stage, "/ViewportCamera"), RenderProduct(stage, PRODUCT))
    try:
        with pytest.raises(ValueError, match=message):
            Viewport(
                RenderProductSource(stage, PRODUCT), navigation=CameraNavigation(path="/ViewportCamera"), on_click=print
            )
        Viewport(RenderProductSource(stage, PRODUCT), navigation=CameraNavigation(path="/ViewportCamera")).close()
    finally:
        stage.close()


def test_viewport_without_camera_preserves_authored_pose() -> None:
    """Omitting CameraNavigation keeps presentation read-only and never queues an initial camera write."""
    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    define_camera(stage)
    try:
        before = stage.read("/ViewportCamera", "xform:world:position").numpy().copy()
        with Viewport(RenderProductSource(stage, PRODUCT)) as viewport:
            assert viewport.navigation is None
            assert viewport.navigation_state() == {}
            assert not viewport.flush_camera()
            with pytest.raises(ValueError, match="disabled"):
                viewport.navigate({"orbit": [1, 0]})
        np.testing.assert_array_equal(stage.read("/ViewportCamera", "xform:world:position").numpy(), before)
    finally:
        stage.close()


def test_reconnecting_panes_keep_only_live_outputs() -> None:
    """Each reconnect drops the outputs the manager already closed, so a long-running viewer does not grow."""
    from isaacsim.viewports.manager import ViewportManager

    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    define_camera(stage)
    manager = ViewportManager()
    try:
        with Viewport(RenderProductSource(stage, PRODUCT)) as viewport:
            viewport.register(manager)
            for cycle in range(5):
                pane = manager.open(viewport.source_id, owner="a")["id"]
                manager.update(pane, owner="a", visible=True, width=4, height=3)
                deadline = time.monotonic() + 3
                while manager.state(pane, owner="a")["phase"] != "ready":
                    assert time.monotonic() < deadline
                    time.sleep(0.005)
                assert len(viewport.source._outputs) == 1, f"cycle {cycle} kept closed outputs"
                output = viewport.source._outputs[0]
                assert not output.closed
                # Closing the last pane releases the connection on a manager worker.
                manager.close(pane, owner="a")
                deadline = time.monotonic() + 3
                while not output.closed:
                    assert time.monotonic() < deadline
                    time.sleep(0.005)
    finally:
        manager.stop()
        assert manager.wait_stopped()
        stage.close()


def test_close_stops_outputs_that_a_manager_still_holds() -> None:
    """Closing before the manager stops leaves no output reading the released context."""
    from isaacsim.viewports.manager import ViewportManager

    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    manager = ViewportManager()
    try:
        define_camera(stage)
        viewport = Viewport(RenderProductSource(stage, PRODUCT), navigation=CameraNavigation(path="/ViewportCamera"))
        viewport.register(manager)
        pane = manager.open(viewport.source_id, owner="a")["id"]
        manager.update(pane, owner="a", visible=True, width=4, height=3)
        deadline = time.monotonic() + 3
        while manager.state(pane, owner="a")["phase"] != "ready":
            assert time.monotonic() < deadline
            time.sleep(0.005)
        output = viewport.source._outputs[0]
        viewport.close()
        viewport.close()
        assert viewport.source.context is None and viewport.source._outputs == []
        # The manager still holds the output, which now reports no frame instead of reading the context.
        assert output.read_frame() is None
        assert manager.read_frame(pane, owner="a") is None
        with pytest.raises(RuntimeError, match="closed"):
            viewport.read_capture_id()
        # A new subscription cannot connect to a closed viewport.
        manager.close(pane, owner="a")
        reopened = manager.open(viewport.source_id, owner="b")["id"]
        manager.update(reopened, owner="b", visible=True, width=4, height=3)
        deadline = time.monotonic() + 3
        while manager.state(reopened, owner="b")["phase"] != "failed":
            assert time.monotonic() < deadline
            time.sleep(0.005)
    finally:
        manager.stop()
        assert manager.wait_stopped()
        stage.close()


def test_viewport_reads_explicit_output_through_a_read_only_context() -> None:
    """Explicit output selection needs no relationship inspection on the context, such as a participant's view."""
    from isaacsim.simulation import PythonParticipant, make_simulation

    # A view lacks IStage, so the source reads the product's outputs as rows. It still implements IPrim: an output
    # takes an IContext, and every one that Python can create, other than a Simulation, implements IPrim too.
    authored = make_usd_context(Backend.OPENUSD)
    authored.create()
    define_camera(authored)
    text = authored.export_to_string()
    authored.close()
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(text)
    captures = []

    def show(view: Any) -> Iterator[None]:
        with Viewport(RenderProductSource(view, PRODUCT, render_var=f"{PRODUCT}/LdrColor")) as viewport:
            captures.append(viewport.read_capture_id())
        while True:
            yield

    try:
        with make_simulation(stage.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("viewport", PythonParticipant(show), position=1)
            simulation.step(1)
        assert captures == [0]
    finally:
        stage.close()


@pytest.mark.parametrize("pose", ["down", "rolled"])
def test_camera_rejects_unrepresentable_poses_before_writing(pose: str) -> None:
    """A direct pose must not leave navigation describing a different camera."""
    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    try:
        define_camera(stage)
        with Viewport(
            RenderProductSource(stage, PRODUCT), navigation=CameraNavigation(path="/ViewportCamera")
        ) as viewport:
            viewport.flush_camera()
            before = stage.read("/ViewportCamera", "xform:world:orientation").numpy().copy()
            state = viewport.navigation_state()
            transform = np.asarray(CameraNavigation(path="/ViewportCamera").orbit.matrix()).reshape(4, 4)
            if pose == "down":
                transform[:3, :3] = np.eye(3)
            else:
                transform[:2, :3] = transform[[1, 0], :3]
                transform[0, :3] *= -1
            with pytest.raises(ValueError, match="no roll"):
                viewport.write_camera_transform(transform)
            assert viewport.navigation_state() == state
            assert not viewport.flush_camera()
            np.testing.assert_array_equal(stage.read("/ViewportCamera", "xform:world:orientation").numpy(), before)
    finally:
        stage.close()


@pytest.mark.parametrize("backend", [Backend.OPENUSD, Backend.OVSTAGE])
def test_camera_must_match_the_render_product(backend: Backend) -> None:
    """Refuse navigation of an unrelated prim, for discovered and explicit outputs."""
    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    define_camera(stage, camera="/OtherCamera")
    if backend == Backend.OVSTAGE:
        text = stage.export_to_string()
        stage.close()
        stage = make_usd_context(backend)
        stage.create_from_string(text)
    try:
        for render_var in (None, f"{PRODUCT}/LdrColor"):
            with pytest.raises(ValueError, match="must match"):
                Viewport(
                    RenderProductSource(stage, PRODUCT, render_var=render_var),
                    navigation=CameraNavigation(path="/ViewportCamera"),
                )
            with Viewport(
                RenderProductSource(stage, PRODUCT, render_var=render_var),
                navigation=CameraNavigation(path="/OtherCamera"),
            ):
                pass
    finally:
        stage.close()


def test_scheduled_camera_refuses_unsupported_parent_transforms(monkeypatch: pytest.MonkeyPatch) -> None:
    """An unsupported ancestor transform cannot silently become identity."""
    from types import SimpleNamespace
    from unittest.mock import Mock

    stage = make_usd_context(Backend.OPENUSD)
    stage.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "Parent" {}')
    define_camera(stage, camera="/Parent/Camera")

    def read(view, path, attribute):
        if path == "/Parent" and attribute == "omni:xform":
            raise StatusError("Transform unavailable on this backend", StatusCode.NOT_SUPPORTED)
        raise StatusError("Absent optional attribute", StatusCode.NOT_FOUND)

    monkeypatch.setattr("isaacsim.viewports.authoring.impl.transforms.read_capture_value", read)
    context = SimpleNamespace(write=Mock())
    try:
        camera = CameraNavigation(path="/Parent/Camera")
        with Viewport(RenderProductSource(stage, PRODUCT), navigation=camera) as viewport:
            with pytest.raises(StatusError, match="Transform unavailable"):
                viewport.write_camera_transform(camera.orbit.matrix(), context=context)
            context.write.assert_not_called()
    finally:
        stage.close()


@pytest.mark.parametrize("reset", [False, True])
def test_scheduled_camera_writes_honor_a_runtime_transform_stack_reset(
    monkeypatch: pytest.MonkeyPatch, reset: bool
) -> None:
    """A camera that physics publishes below ``omni:resetXformStack`` gets its world pose as its local transform.

    Args:
        monkeypatch: Pytest monkeypatch fixture.
        reset: Whether the view reports the runtime reset on the camera.
    """
    from types import SimpleNamespace
    from unittest.mock import Mock

    stage = make_usd_context(Backend.OPENUSD)
    stage.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "Parent" {}')
    define_camera(stage, camera="/Parent/Camera")
    parent = np.eye(4)
    parent[3, :3] = (10, 20, 30)
    # The op order records no reset; only the runtime attribute that physics publishes does.
    values = {("/Parent", "omni:xform"): parent, ("/Parent/Camera", "omni:resetXformStack"): reset}

    def read(view: Any, path: str, attribute: str) -> Any:
        if (path, attribute) not in values:
            raise StatusError(f"No value for {attribute!r} on {path!r}", StatusCode.NOT_FOUND)
        return values[(path, attribute)]

    monkeypatch.setattr("isaacsim.viewports.authoring.impl.transforms.read_capture_value", read)
    context = SimpleNamespace(write=Mock())
    try:
        camera = CameraNavigation(path="/Parent/Camera")
        desired = np.asarray(camera.orbit.matrix()).reshape(4, 4)
        with Viewport(RenderProductSource(stage, PRODUCT), navigation=camera) as viewport:
            viewport.write_camera_transform(desired.ravel(), context=context)
        (path, attribute, local), _ = context.write.call_args
        assert (path, attribute) == ("/Parent/Camera", "omni:xform")
        expected = desired if reset else desired @ np.linalg.inv(parent)
        np.testing.assert_allclose(np.asarray(local).reshape(4, 4), expected, atol=1e-12)
    finally:
        stage.close()


def test_viewport_lists_outputs_and_shows_the_first_displayable_one() -> None:
    """A product's outputs keep their order; a numeric output without a preview is listed but never shown."""
    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    product = PRODUCT
    position, color, distance = (
        f"{product}/{name}" for name in ("Camera3dPositionSD", "LdrColor", "DistanceToImagePlaneSD")
    )
    define_camera(stage, outputs=("Camera3dPositionSD", "LdrColor", "DistanceToImagePlaneSD"))
    try:
        with Viewport(RenderProductSource(stage, PRODUCT)) as viewport:
            assert viewport.source.render_vars == (position, color, distance)
            # The first output has no color preview, so the viewport starts on the first one it can display.
            assert viewport.source.render_var == color
            assert viewport.source_id == color
            described = {entry["path"]: entry for entry in viewport.source.describe_render_vars()}
            assert [entry["active"] for entry in described.values()] == [False, True, False]
            assert not described[position]["selectable"] and "float3" in described[position]["reason"]
            assert described[color]["selectable"] and described[color]["preview"] is None
            assert described[distance]["selectable"] and described[distance]["preview"]
            with pytest.raises(ValueError, match="cannot be displayed"):
                viewport.source.select_render_var(position)
            with pytest.raises(ValueError, match="not an output"):
                viewport.source.select_render_var(f"{product}/Missing")
            viewport.source.select_render_var(distance)
            assert viewport.source.render_var == distance
            assert [entry["active"] for entry in viewport.source.describe_render_vars()] == [False, False, True]
            # The publication identity follows the shown output.
            assert viewport.read_publication() == (0, 0)
        with pytest.raises(RuntimeError, match="closed"):
            viewport.source.select_render_var(color)
        with pytest.raises(ValueError, match="cannot be displayed"):
            Viewport(RenderProductSource(stage, PRODUCT, render_var=position))
        # An explicit displayable output is shown first.
        with Viewport(RenderProductSource(stage, PRODUCT, render_var=distance)) as viewport:
            assert viewport.source.render_var == distance
    finally:
        stage.close()


def test_a_product_without_a_displayable_output_needs_an_explicit_choice() -> None:
    """A Viewport refuses a product whose outputs clients cannot display, instead of failing delivery later."""
    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    define_camera(stage, outputs=("Camera3dPositionSD",))
    try:
        with pytest.raises(ValueError, match="no output that clients can display"):
            Viewport(RenderProductSource(stage, PRODUCT))
    finally:
        stage.close()


def test_an_explicit_output_the_product_does_not_list_is_offered_first() -> None:
    """An explicit RenderVar outside the product's list is shown, and listed before the product's own outputs."""
    from isaacsim.client.prims.render import RenderVar

    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    define_camera(stage)
    RenderVar.define(stage, "/Extra/Distance", source_names="DistanceToImagePlaneSD")
    try:
        with Viewport(RenderProductSource(stage, PRODUCT, render_var="/Extra/Distance")) as viewport:
            assert viewport.source.render_var == "/Extra/Distance"
            assert viewport.source.render_vars == ("/Extra/Distance", f"{PRODUCT}/LdrColor")
            assert [entry["active"] for entry in viewport.source.describe_render_vars()] == [True, False]
    finally:
        stage.close()


@pytest.mark.parametrize("reset", [False, True])
def test_scheduled_camera_writes_are_local_to_the_parent(reset: bool) -> None:
    """A scheduled write stores the camera's local transform, relative to its parent unless the camera resets it.

    Args:
        reset: Whether the camera's op order resets the transform stack.
    """
    from isaacsim.viewports.authoring import OrbitCamera

    authored = make_usd_context(Backend.OPENUSD)
    authored.create_from_string(
        SIMULATION_STAGE_HEADER + 'def Xform "Parent" {\n double3 xformOp:translate = (10, 20, 30)\n'
        ' uniform token[] xformOpOrder = ["xformOp:translate"]\n}'
    )
    define_camera(authored, camera="/Parent/Camera")
    if reset:
        order = authored.read("/Parent/Camera", "xformOpOrder")[0]
        authored.write("/Parent/Camera", "xformOpOrder", [["!resetXformStack!", *order]])
    text = authored.export_to_string()
    authored.close()
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(text)
    desired = np.asarray(OrbitCamera((1, 2, 3), 7, 31, 22, (0, 0, 1)).matrix()).reshape(4, 4)
    try:
        with Viewport(
            RenderProductSource(stage, PRODUCT), navigation=CameraNavigation(path="/Parent/Camera")
        ) as viewport:
            # The stage stands in for a participant's view, on this thread.
            viewport.write_camera_transform(desired.ravel(), context=stage)
            local = stage.read("/Parent/Camera", "omni:xform").numpy().reshape(4, 4)
        parent = np.eye(4)
        if not reset:
            parent[3, :3] = (10, 20, 30)
        np.testing.assert_allclose(local @ parent, desired, atol=1e-12)
    finally:
        stage.close()


def test_viewport_refuses_camera_work_it_cannot_do() -> None:
    """Writes need navigation and a rigid rotation, and a closed viewport flushes nothing."""
    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    try:
        define_camera(stage)
        with Viewport(RenderProductSource(stage, PRODUCT)) as fixed:
            assert fixed.on_click is None and fixed.navigation is None
            with pytest.raises(ValueError, match="navigation is disabled"):
                fixed.write_camera_transform(np.eye(4).ravel())
        viewport = Viewport(RenderProductSource(stage, PRODUCT), navigation=CameraNavigation(path="/ViewportCamera"))
        sheared = np.asarray(viewport.navigation.orbit.matrix()).reshape(4, 4)
        sheared[0, :3] *= 2
        with pytest.raises(ValueError, match="rigid rotation"):
            viewport.write_camera_transform(sheared)
        viewport.close()
        with pytest.raises(RuntimeError, match="closed"):
            viewport.flush_camera()
    finally:
        stage.close()


class _FailingSource(RenderProductSource):
    """A source whose close fails, standing in for an output that cannot release its producer."""

    def close(self) -> None:
        super().close()
        raise OSError("producer is gone")


def test_viewport_exit_reports_a_failed_cleanup() -> None:
    """A failed close is raised on a clean exit and noted on an exception that is already propagating."""
    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    try:
        define_camera(stage)
        with pytest.raises(OSError, match="producer is gone"):
            with Viewport(_FailingSource(stage, PRODUCT)):
                pass
        with pytest.raises(KeyError) as raised:
            with Viewport(_FailingSource(stage, PRODUCT)):
                raise KeyError("application error")
        assert raised.value.__notes__ == ["Viewport cleanup also failed: producer is gone"]
    finally:
        stage.close()


def test_viewport_identity_is_read_only() -> None:
    """The source identifier and label a manager registered cannot drift from the viewport."""
    viewport = Viewport(CallbackSource(lambda: None), source_id="drawn", label="Drawn")
    with pytest.raises(AttributeError):
        viewport.source_id = "other"
    with pytest.raises(AttributeError):
        viewport.label = "Other"
    assert (viewport.source_id, viewport.label) == ("drawn", "Drawn")
    viewport.close()
