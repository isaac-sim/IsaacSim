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

"""Orbit-camera math."""

from __future__ import annotations

import dataclasses
import itertools
import math

import numpy as np
import pytest
from isaacsim.viewports.authoring import OrbitCamera, angles_for_forward, framing_distance, standard_view_angles

Z_UP = (0.0, 0.0, 1.0)


def camera(**overrides: object) -> OrbitCamera:
    """Provide camera behavior for the test.

    Args:
        **overrides: Test input for overrides.

    Returns:
        Value supplied by the test fixture.
    """
    values = {"target": (1.0, 2.0, 3.0), "distance": 10.0, "azimuth_deg": 30.0, "elevation_deg": 20.0}
    values.update(overrides)
    return OrbitCamera(world_up=Z_UP, **values)


def matrix(value: OrbitCamera) -> np.ndarray:
    """Provide matrix behavior for the test.

    Args:
        value: Value to validate and apply.

    Returns:
        Row-major camera-to-world transform.
    """
    return np.asarray(value.matrix()).reshape(4, 4)


@pytest.mark.parametrize("up", [(0.0, 0.0, 1.0), (0.0, 1.0, 0.0)])
def test_the_matrix_is_a_rigid_transform_looking_at_the_target(up: tuple[float, float, float]) -> None:
    """Verify the matrix is a rigid transform looking at the target.

    Args:
        up: Test input for up.
    """
    value = OrbitCamera((1.0, 2.0, 3.0), 10.0, 30.0, 20.0, up)
    transform = matrix(value)
    rotation = transform[:3, :3]
    assert np.allclose(rotation @ rotation.T, np.eye(3)) and np.linalg.det(rotation) == pytest.approx(1.0)
    eye = transform[3, :3]
    assert np.allclose(eye, value.eye)
    forward = -rotation[2]
    assert np.allclose(eye + forward * value.distance, value.target)
    # Up stays on the world-up side.
    assert np.dot(rotation[1], up) > 0


def test_orbit_keeps_the_target_and_distance_and_clamps_elevation() -> None:
    """Verify orbit keeps the target and distance and clamps elevation."""
    moved = camera().orbit(400.0, 100.0)
    assert moved.target == (1.0, 2.0, 3.0) and moved.distance == 10.0
    assert moved.azimuth_deg == pytest.approx(70.0) and moved.elevation_deg == OrbitCamera.MAX_ELEVATION_DEG
    assert math.dist(moved.eye, moved.target) == pytest.approx(10.0)


def test_look_keeps_the_eye() -> None:
    """Verify look keeps the eye."""
    start = camera()
    turned = start.look(15.0, -5.0)
    assert np.allclose(turned.eye, start.eye) and turned.azimuth_deg == pytest.approx(45.0)


def test_dolly_scales_and_clamps_the_distance() -> None:
    """Verify dolly scales and clamps the distance."""
    assert camera().dolly(0.5).distance == 5.0
    assert camera().dolly(1e-9).distance == OrbitCamera.MIN_DISTANCE
    assert camera().dolly(1e9).distance == OrbitCamera.MAX_DISTANCE
    for factor in (0.0, -1.0, float("inf")):
        with pytest.raises(ValueError):
            camera().dolly(factor)


def test_pan_moves_in_the_view_plane_scaled_by_distance() -> None:
    """Verify pan moves in the view plane scaled by distance."""
    start = camera()
    panned = start.pan(0.1, 0.0)
    rotation = matrix(start)[:3, :3]
    offset = np.subtract(panned.target, start.target)
    assert np.allclose(offset, -rotation[0] * 0.1 * start.distance)
    assert np.dot(offset, rotation[2]) == pytest.approx(0.0)


def test_fly_moves_eye_and_target_by_world_units() -> None:
    """Verify fly moves eye and target by world units."""
    start = camera()
    flown = start.fly(0.0, 0.0, 2.0)
    forward = -matrix(start)[2, :3]
    assert np.allclose(np.subtract(flown.eye, start.eye), forward * 2.0)
    assert flown.distance == start.distance
    with pytest.raises(ValueError):
        start.fly(float("nan"), 0.0, 0.0)


def test_from_matrix_recovers_the_pose() -> None:
    """Verify from matrix recovers the pose."""
    start = camera()
    adopted = OrbitCamera.from_matrix(start.matrix(), world_up=Z_UP, distance=start.distance)
    assert np.allclose(adopted.eye, start.eye) and np.allclose(adopted.target, start.target)
    assert np.allclose(adopted.matrix(), start.matrix())
    with pytest.raises(ValueError):
        OrbitCamera.from_matrix([1.0] * 15, world_up=Z_UP, distance=1.0)


@pytest.mark.parametrize(("azimuth", "elevation"), [(0.0, 0.0), (45.0, 30.0), (200.0, -40.0)])
def test_angles_for_forward_inverts_the_basis(azimuth: float, elevation: float) -> None:
    """Verify angles for forward inverts the basis.

    Args:
        azimuth: Test input for azimuth.
        elevation: Test input for elevation.
    """
    forward = -matrix(camera(azimuth_deg=azimuth, elevation_deg=elevation))[2, :3]
    assert angles_for_forward(tuple(forward), Z_UP) == pytest.approx((azimuth, elevation))


def test_standard_views_and_framing() -> None:
    """Verify standard views and framing."""
    assert standard_view_angles("top") == (0.0, 89.0)
    with pytest.raises(ValueError):
        standard_view_angles("isometric")
    assert framing_distance(2.0) > framing_distance(1.0) > 0
    assert framing_distance(0.0) == framing_distance(1.0)
    with pytest.raises(ValueError):
        framing_distance(-1.0)


def test_wire_form() -> None:
    """Verify wire form."""
    wire = camera().as_dict()
    assert set(wire) == {"eye", "target", "distance", "azimuth_deg", "elevation_deg"}
    assert wire["target"] == [1.0, 2.0, 3.0]


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_a_camera_looking_along_the_up_axis_stays_usable(sign: float) -> None:
    """Verify a camera looking along the up axis stays usable.

    Args:
        sign: Test input for sign.
    """
    looking = np.eye(4)
    looking[2, :3] = (0.0, 0.0, sign)
    looking[1, :3] = (0.0, 1.0, 0.0)
    looking[0, :3] = (1.0, 0.0, 0.0) if sign > 0 else (-1.0, 0.0, 0.0)
    adopted = OrbitCamera.from_matrix(looking.reshape(-1), world_up=Z_UP, distance=5.0)
    assert abs(adopted.elevation_deg) == OrbitCamera.MAX_ELEVATION_DEG
    assert len(adopted.matrix()) == 16


@pytest.mark.parametrize("operations", [{"orbit": [10, -5]}, {"pan": [1, 2]}, {"dolly": 2}, {"fly": [1, 2, 3]}])
def test_navigation_dispatches_relative_gestures(operations: dict) -> None:
    """The shared dispatcher preserves each orbit operation's behavior."""
    from isaacsim.viewports.authoring import apply_navigation

    original = camera()
    name, values = next(iter(operations.items()))
    values = [values] if name == "dolly" else values
    assert apply_navigation(original, operations) == getattr(original, name)(*values)


@pytest.mark.parametrize(
    "operations", [{"unknown": []}, {"orbit": [1]}, {"pan": [float("nan"), 0]}, {"dolly": float("inf")}]
)
def test_navigation_rejects_invalid_gestures(operations: dict) -> None:
    """Invalid gestures cannot author non-finite camera matrices."""
    from isaacsim.viewports.authoring import apply_navigation

    with pytest.raises(ValueError):
        apply_navigation(camera(), operations)


@pytest.mark.parametrize(
    "overrides",
    [
        {"target": (0.0, float("nan"), 0.0)},
        {"target": (0.0, 0.0)},
        {"distance": 0.0},
        {"distance": -1.0},
        {"distance": float("inf")},
        {"azimuth_deg": float("nan")},
        {"elevation_deg": float("inf")},
        {"elevation_deg": OrbitCamera.MAX_ELEVATION_DEG + 0.5},
        {"elevation_deg": -90.0},
        {"world_up": (0.0, 0.0, 2.0)},
        {"world_up": (0.0, 0.0, 0.0)},
        {"world_up": (0.0, 0.0, float("nan"))},
    ],
)
def test_constructor_rejects_values_the_operations_cannot_use(overrides: dict) -> None:
    """A camera cannot be built with a non-finite, non-positive, polar, or non-unit field.

    Args:
        overrides: Invalid field values.
    """
    values = {"target": (1.0, 2.0, 3.0), "distance": 10.0, "azimuth_deg": 30.0, "elevation_deg": 20.0}
    with pytest.raises(ValueError):
        OrbitCamera(**{"world_up": Z_UP, **values, **overrides})


@pytest.mark.parametrize(
    "overrides",
    [
        {"target": (None, 0.0, 0.0)},
        {"target": "abc"},
        {"target": 1.0},
        {"target": (True, 0.0, 0.0)},
        {"world_up": ("0", "0", "1")},
        {"distance": None},
        {"distance": "5"},
        {"distance": True},
        {"azimuth_deg": "30"},
        {"elevation_deg": b"20"},
        {"target": {1.0, 2.0, 3.0}},
        {"target": {"x": 1.0, "y": 2.0, "z": 3.0}},
    ],
)
def test_constructor_rejects_values_that_are_not_real_numbers(overrides: dict) -> None:
    """A string, bool, or other non-real field raises TypeError instead of being coerced.

    Args:
        overrides: Fields of the wrong type.
    """
    with pytest.raises(TypeError):
        camera(**overrides)


def test_constructor_accepts_numpy_numbers_and_sequences() -> None:
    """NumPy scalars and arrays are real numbers and sequences of them."""
    value = OrbitCamera(np.array([1, 2, 3]), np.float32(10), np.int64(30), np.float64(20), np.array([0.0, 0.0, 1.0]))
    assert value.target == (1.0, 2.0, 3.0) and value.distance == 10.0 and value.azimuth_deg == 30.0


def test_constructor_rejects_endless_and_too_large_values() -> None:
    """An endless iterator is rejected without hanging, and an int too large for a float raises ValueError."""
    with pytest.raises(ValueError, match="three finite coordinates"):
        camera(target=itertools.count())
    with pytest.raises(ValueError, match="does not fit"):
        camera(distance=10**400)
    with pytest.raises(ValueError, match="does not fit"):
        camera(target=(10**400, 0, 0))


def test_constructor_accepts_usd_vectors() -> None:
    """USD ``Gf`` vectors, such as a prim's position or the stage up axis, are sequences of three numbers."""
    from pxr import Gf

    for vector in (Gf.Vec3d, Gf.Vec3f, Gf.Vec3h):
        value = OrbitCamera(vector(1, 2, 3), 10.0, 30.0, 20.0, vector(0, 0, 1))
        assert value.target == (1.0, 2.0, 3.0) and value.world_up == (0.0, 0.0, 1.0)


def test_constructor_stores_floats_and_normalizes_a_rounded_up_axis() -> None:
    """Integer and float32-rounded inputs become float fields, and the limits stay class constants."""
    up = (0.0, 0.0, 1.0 + 5.0e-7)
    value = OrbitCamera((1, 2, 3), 10, 30, 20, up)
    assert value.target == (1.0, 2.0, 3.0) and all(isinstance(component, float) for component in value.target)
    assert value.world_up == (0.0, 0.0, 1.0)
    assert isinstance(value.distance, float)
    # An out-of-range distance is accepted, so scenes in small units keep their view; dolly clamps it.
    assert OrbitCamera((0, 0, 0), OrbitCamera.MAX_DISTANCE * 2, 0, 0).dolly(1.0).distance == OrbitCamera.MAX_DISTANCE
    assert [field.name for field in dataclasses.fields(OrbitCamera)] == [
        "target",
        "distance",
        "azimuth_deg",
        "elevation_deg",
        "world_up",
    ]


def test_from_matrix_rejects_a_matrix_without_a_viewing_direction() -> None:
    """A matrix whose third row is zero has no viewing direction."""
    with pytest.raises(ValueError):
        OrbitCamera.from_matrix([0.0] * 16, world_up=Z_UP, distance=1.0)


def test_navigation_applies_operations_in_a_fixed_order() -> None:
    """Operations apply in the order orbit, look, pan, dolly, fly whatever the order of the keys."""
    from isaacsim.viewports.authoring import apply_navigation

    start = camera()
    expected = start.orbit(10.0, 5.0).pan(0.1, 0.0).dolly(0.5)
    assert apply_navigation(start, {"dolly": 0.5, "pan": [0.1, 0.0], "orbit": [10.0, 5.0]}) == expected
    with pytest.raises(TypeError):
        apply_navigation(start, {"orbit": [None, 0.0]})
