# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Overlay edits use the shared visualizer transaction model."""

from typing import Any

import numpy as np
import pytest
from isaacsim.viewports.adapters import GizmoOverlay
from isaacsim.viewports.manager import CameraSnapshot, ViewportFrame, ViewportManager
from isaacsim.viewports.visualizers import VisualizerManager


def test_overlay_drag_commit_cancel_and_missing_camera() -> None:
    """Screen handles author through explicit callbacks; world handles need frame camera data."""
    manager = ViewportManager()
    writes = []

    def write(path: str, attribute: str, value: Any, generation: int) -> dict[str, Any]:
        writes.append((path, attribute, value, generation))
        return {"applied": True}

    visualizers = VisualizerManager(manager, write_property=write)
    overlay = GizmoOverlay(visualizers, "handles")
    visualizers.register("handles", lambda: overlay, label="Handles", provider="overlay")
    visualizers.put_object("handles", "cube", {"space": "screen", "value": [0.5, 0.5, 0]})
    visualizers.bind_property("handles", "cube", path="/Cube", attribute="translation")
    image = np.zeros((100, 100, 4), np.uint8)
    frame = ViewportFrame(image, 1)
    assert overlay.compose(frame, image).any()
    assert overlay.pointer("down", 0.5, 0.5)
    overlay.pointer("move", 0.6, 0.6)
    overlay.pointer("cancel", 0, 0)
    assert writes == []
    overlay.compose(frame, image)
    overlay.pointer("down", 0.5, 0.5)
    overlay.pointer("move", 0.6, 0.6)
    overlay.pointer("up", 0.6, 0.6)
    assert writes == [("/Cube", "translation", [0.6, 0.6, 0], 0)]
    visualizers.put_object("handles", "world", {"space": "world", "value": [0, 0, 0]})
    overlay.compose(frame, image)
    assert "world" not in overlay.handles()
    overlay.compose(
        ViewportFrame(image, 2, camera=CameraSnapshot(np.eye(4), np.eye(4), image.shape[1], image.shape[0])), image
    )
    assert "world" in overlay.handles()
    manager.stop()


def test_overlay_ignores_overflowing_projection() -> None:
    """Finite inputs can overflow during projection; never convert NaN to a pixel index."""
    manager = ViewportManager()
    visualizers = VisualizerManager(manager)
    overlay = GizmoOverlay(visualizers, "handles")
    visualizers.register("handles", lambda: overlay, label="Handles", provider="overlay")
    visualizers.put_object("handles", "world", {"space": "world", "value": [1e308, 1e308, 0]})
    projection = np.eye(4)
    projection[0] = [1e308, -1e308, 0, 0]
    pixels = np.zeros((16, 16, 4), np.uint8)
    frame = ViewportFrame(pixels, 1, camera=CameraSnapshot(np.eye(4), projection, 16, 16))
    assert not overlay.compose(frame, pixels).any()
    assert not overlay.handles()
    manager.stop()


def _perspective(near: float = 1.0, far: float = 100.0) -> np.ndarray:
    """Column-vector projection with a 90 degree field of view and a square image."""
    return np.array(
        [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, (near + far) / (near - far), 2 * near * far / (near - far)], [0, 0, -1, 0]],
        dtype=np.float64,
    )


class _Scene:
    """A visualizer scene with an overlay, recording the property writes that commits make."""

    def __init__(self) -> None:
        self.manager = ViewportManager()
        writes: list[tuple[str, str, Any]] = []
        self.writes = writes

        # The manager keeps its callbacks, so they must not reference this object or the manager.
        def write(path: str, attribute: str, value: Any, generation: int) -> dict[str, Any]:
            writes.append((path, attribute, value))
            return {"applied": True}

        self.visualizers = VisualizerManager(self.manager, write_property=write)
        self.overlay = GizmoOverlay(self.visualizers, "handles")
        overlay = self.overlay
        self.visualizers.register("handles", lambda: overlay, label="Handles", provider="overlay")

    def put(self, name: str, value: Any, space: str) -> None:
        self.visualizers.put_object("handles", name, {"space": space, "value": value})
        self.visualizers.bind_property("handles", name, path=f"/{name}", attribute="translation")

    def close(self) -> None:
        self.manager.stop()
        assert self.manager.wait_stopped()


def test_world_handles_drag_at_their_clip_depth() -> None:
    """A world-space handle is projected through the capture's camera and dragged back to world space."""
    scene = _Scene()
    try:
        scene.put("cube", [0.0, 0.0, -5.0], "world")
        image = np.zeros((101, 101, 4), np.uint8)
        frame = ViewportFrame(image, 1, camera=CameraSnapshot(np.eye(4), _perspective(), 101, 101))
        scene.overlay.compose(frame, image)
        np.testing.assert_allclose(scene.overlay.handles()["cube"]["position"][:2], [0.5, 0.5])
        assert scene.overlay.pointer("down", 0.5, 0.5)
        assert scene.overlay.pointer("move", 0.75, 0.25)
        # The preview is drawn while the drag is active.
        scene.overlay.compose(frame, image)
        np.testing.assert_allclose(scene.overlay.handles()["cube"]["position"][:2], [0.75, 0.25], atol=1e-9)
        assert scene.overlay.pointer("up", 0.75, 0.25)
        # The view-space depth stays at -5, so normalized (0.75, 0.25) is (2.5, 2.5) at that depth.
        ((path, attribute, value),) = scene.writes
        assert (path, attribute) == ("/cube", "translation")
        np.testing.assert_allclose(value, [2.5, 2.5, -5.0], atol=1e-9)
    finally:
        scene.close()


def test_world_drag_with_a_singular_camera_is_rejected() -> None:
    """A capture whose camera cannot be inverted cannot be dragged in world space."""
    scene = _Scene()
    try:
        scene.put("cube", [0.0, 0.0, -5.0], "world")
        projection = np.zeros((4, 4))
        projection[0, 0] = projection[1, 1] = 1
        projection[3, 2] = -1
        image = np.zeros((16, 16, 4), np.uint8)
        scene.overlay.compose(ViewportFrame(image, 1, camera=CameraSnapshot(np.eye(4), projection, 16, 16)), image)
        assert scene.overlay.pointer("down", 0.5, 0.5)
        with pytest.raises(ValueError, match="singular"):
            scene.overlay.pointer("move", 0.6, 0.6)
        assert scene.overlay.pointer("cancel", 0, 0)
        assert scene.writes == []
    finally:
        scene.close()


def test_objects_that_cannot_be_projected_are_not_drawn() -> None:
    """Values that are not three numbers, points behind the camera and off-image points draw no handle."""
    scene = _Scene()
    try:
        scene.visualizers.put_object("handles", "text", {"space": "screen", "value": "center"})
        scene.visualizers.put_object("handles", "mixed", {"space": "screen", "value": [0.5, "a", 0]})
        scene.visualizers.put_object("handles", "short", {"space": "screen", "value": [0.5, 0.5]})
        scene.visualizers.put_object("handles", "outside", {"space": "screen", "value": [1.5, 0.5, 0]})
        scene.visualizers.put_object("handles", "behind", {"space": "world", "value": [0, 0, 5]})
        scene.visualizers.put_object("handles", "shown", {"space": "screen", "value": [0.5, 0.5, 0]})
        image = np.zeros((16, 16, 4), np.uint8)
        scene.overlay.compose(ViewportFrame(image, 1, camera=CameraSnapshot(np.eye(4), _perspective(), 16, 16)), image)
        assert set(scene.overlay.handles()) == {"shown"}
    finally:
        scene.close()


def test_pointer_events_follow_one_edit_at_a_time() -> None:
    """Only a down on a handle starts an edit; other events without one, and a second down, start nothing."""
    scene = _Scene()
    try:
        scene.put("cube", [0.5, 0.5, 0.0], "screen")
        image = np.zeros((100, 100, 4), np.uint8)
        scene.overlay.compose(ViewportFrame(image, 1), image)
        assert not scene.overlay.pointer("move", 0.5, 0.5)
        assert not scene.overlay.pointer("up", 0.5, 0.5)
        assert not scene.overlay.pointer("cancel", 0.5, 0.5)
        # 20 pixels away is outside the 12 pixel pick radius.
        assert not scene.overlay.pointer("down", 0.7, 0.5)
        assert scene.overlay.pointer("down", 0.5, 0.5)
        assert scene.overlay.pointer("down", 0.5, 0.5)
        assert len(scene.visualizers.previews("handles", owner="debug")) == 1
        # An unknown event is rejected without ending the edit.
        for event in ("moved", "Up", ""):
            with pytest.raises(ValueError, match="is not down, move, up or cancel"):
                scene.overlay.pointer(event, 0.6, 0.6)
        with pytest.raises(ValueError, match="finite"):
            scene.overlay.pointer("move", float("nan"), 0.5)
        # Up commits the preview, which no rejected event moved.
        assert scene.overlay.pointer("up", 0.6, 0.6)
        assert scene.writes == [("/cube", "translation", [0.5, 0.5, 0.0])]
    finally:
        scene.close()


def test_overlay_rejects_invalid_arguments() -> None:
    """Construction, images, unregistered scenes and a released manager are reported with their exception types."""
    import gc

    manager = ViewportManager()
    try:
        visualizers = VisualizerManager(manager)
        with pytest.raises(TypeError):
            GizmoOverlay(None, "handles")
        with pytest.raises(ValueError):
            GizmoOverlay(visualizers, "")
        with pytest.raises(ValueError):
            GizmoOverlay(visualizers, "handles", owner="")
        overlay = GizmoOverlay(visualizers, "unregistered")
        frame = ViewportFrame(np.zeros((4, 4, 4), np.uint8), 1)
        for pixels in (np.zeros((4, 4, 3), np.uint8), np.zeros((4, 4, 4), np.float32), np.zeros((4, 4), np.uint8)):
            with pytest.raises(ValueError, match="RGBA8"):
                overlay.compose(frame, pixels)
        with pytest.raises(KeyError):
            overlay.compose(frame, frame.pixels)
        del visualizers
        gc.collect()
        with pytest.raises(RuntimeError, match="released"):
            overlay.compose(frame, frame.pixels)
    finally:
        manager.stop()
        assert manager.wait_stopped()
