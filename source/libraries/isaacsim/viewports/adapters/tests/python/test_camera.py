# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check world-space camera placement and navigation constraints."""

from __future__ import annotations

import numpy as np
import pytest
from isaacsim.viewports.adapters import CameraNavigation
from isaacsim.viewports.authoring import OrbitCamera


@pytest.mark.parametrize("world_up", [(0, 0, 1), (0, 1, 0), (0.6, 0, 0.8)])
def test_camera_looks_from_eye_to_target(world_up: tuple[float, float, float]) -> None:
    """Conversion preserves position and look direction for different world-up axes.

    Args:
        world_up: Unit vector defining the stage's vertical axis.
    """
    camera = CameraNavigation(path="/ViewportCamera", eye=(4, -3, 2), target=(1, 2, 0.5), world_up=world_up)
    orbit = camera.orbit
    matrix = np.asarray(orbit.matrix()).reshape(4, 4)
    direction = np.asarray(camera.target) - camera.eye
    direction /= np.linalg.norm(direction)
    np.testing.assert_allclose(matrix[3, :3], camera.eye, atol=1e-12)
    np.testing.assert_allclose(-matrix[2, :3], direction, atol=1e-12)
    np.testing.assert_allclose(matrix[:3, :3] @ matrix[:3, :3].T, np.eye(3), atol=1e-12)
    moved = orbit.orbit(10, 5)
    assert moved.target == camera.target
    assert moved.distance == pytest.approx(np.linalg.norm(np.asarray(camera.target) - camera.eye))


@pytest.mark.parametrize(
    "options, message",
    [
        ({"path": "Camera"}, "absolute prim path"),
        ({"path": "/"}, "absolute prim path"),
        ({"path": "/Cam/"}, "absolute prim path"),
        ({"path": "//Cam"}, "absolute prim path"),
        ({"path": "/World//Cam"}, "absolute prim path"),
        ({"eye": (1, 2)}, "three finite"),
        ({"target": (1, 2, 3, 4)}, "three finite"),
        ({"eye": (float("nan"), 0, 1)}, "three finite"),
        ({"target": (0, float("inf"), 1)}, "three finite"),
        ({"world_up": (0, 0, 2)}, "unit vector"),
        ({"eye": (0, 0, 0)}, "eye-to-target distance"),
        ({"eye": (0.01, 0, 0)}, "eye-to-target distance"),
        ({"eye": (10001, 0, 0)}, "eye-to-target distance"),
        ({"eye": (0, 0, 2)}, "world-up axis"),
        ({"eye": (0, 0, -2)}, "world-up axis"),
    ],
)
def test_camera_rejects_invalid_placement(options: dict, message: str) -> None:
    """Invalid placement fails before a viewport opens resources.

    Args:
        options: Invalid camera configuration.
        message: Expected validation error.
    """
    with pytest.raises(ValueError, match=message):
        CameraNavigation(**{"path": "/Camera", **options})


def test_default_camera_preserves_initial_view() -> None:
    """The eye-based default retains the previous six-unit orbit and viewing direction."""
    previous = OrbitCamera((0.0, 0.0, 0.0), 6.0, -37.0, 22.0, (0.0, 0.0, 1.0))
    np.testing.assert_allclose(CameraNavigation(path="/ViewportCamera").orbit.matrix(), previous.matrix(), atol=1e-6)


@pytest.mark.parametrize(
    "up", [(0.70710678, 0.70710678, 0), tuple(np.array([1, 1, 1], dtype=np.float32) / np.sqrt(np.float32(3)))]
)
def test_float32_unit_vector_is_normalized(up: tuple[float, float, float]) -> None:
    """Accept ordinary rounded unit vectors and normalize before computing a rigid camera pose."""
    orbit = CameraNavigation(path="/ViewportCamera", world_up=up).orbit
    matrix = np.asarray(orbit.matrix()).reshape(4, 4)
    np.testing.assert_allclose(matrix[:3, :3] @ matrix[:3, :3].T, np.eye(3), atol=1e-12)


@pytest.mark.parametrize("convert", [list, np.asarray])
def test_camera_owns_hashable_vector_values(convert) -> None:
    """Accept array-like inputs while retaining immutable placement and value equality."""
    eye = convert([4.0, -3.0, 2.0])
    camera = CameraNavigation(path="/ViewportCamera", eye=eye, target=convert([0, 0, 0]), world_up=convert([0, 0, 1]))
    same = CameraNavigation(path="/ViewportCamera", eye=(4, -3, 2))
    assert camera == same and hash(camera) == hash(same)
    eye[0] = 99
    assert camera.eye == (4, -3, 2)


def test_camera_path_is_required() -> None:
    """Navigation names the camera prim it moves; there is no default camera."""
    with pytest.raises(TypeError, match="path"):
        CameraNavigation(eye=(4, -3, 2))


@pytest.mark.parametrize("vector", ["abc", 3.0, None, ("1", "x", "2")])
def test_camera_rejects_vectors_that_are_not_numbers(vector: object) -> None:
    """A vector that does not convert to three numbers is reported with the field that holds it.

    Args:
        vector: Value that is not a sequence of three numbers.
    """
    with pytest.raises(ValueError, match="Camera eye must have three finite coordinates, got"):
        CameraNavigation(path="/Camera", eye=vector)
