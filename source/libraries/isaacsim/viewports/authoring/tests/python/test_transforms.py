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

"""World transform composition."""

from __future__ import annotations

from typing import Any

import isaacsim.viewports.authoring as authoring
import numpy as np
import pytest
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.viewports.authoring.impl import transforms


def _translation(x: float) -> np.ndarray:
    matrix = np.eye(4)
    matrix[3, 0] = x
    return matrix


@pytest.mark.parametrize(
    ("code", "details", "absent"),
    [
        (StatusCode.INVALID_ARGUMENT, {"absent": "attribute", "path": "/Prim"}, True),
        (StatusCode.NOT_FOUND, {}, True),
        (StatusCode.OUT_OF_RANGE, {}, True),
        (StatusCode.INVALID_ARGUMENT, {}, False),
        (StatusCode.PRECONDITION_FAILED, {"absent": "attribute", "path": "/Prim"}, False),
    ],
)
def test_read_optional_returns_the_default_only_for_a_missing_value(
    monkeypatch: pytest.MonkeyPatch, code: StatusCode, details: dict, absent: bool
) -> None:
    """An absent read, or a missing or out-of-range value, gives the default; other failures propagate.

    Args:
        monkeypatch: Pytest monkeypatch fixture.
        code: Status code of the failed read.
        details: Status details of the failed read.
        absent: Whether the read counts as a missing value.
    """

    def read(view: Any, path: str, attribute: str) -> Any:
        raise StatusError("failed", code, details)

    monkeypatch.setattr(transforms, "read_capture_value", read)
    if absent:
        assert transforms.read_optional(None, "/Prim", "omni:xform", "default") == "default"
    else:
        with pytest.raises(StatusError):
            transforms.read_optional(None, "/Prim", "omni:xform", "default")


@pytest.mark.parametrize("bodies", [None, set()])
def test_world_matrix_stops_at_a_runtime_transform_stack_reset(
    monkeypatch: pytest.MonkeyPatch, bodies: set[str] | None
) -> None:
    """A prim reset only by ``omni:resetXformStack`` holds its world pose, so its ancestors are not applied again.

    Args:
        monkeypatch: Pytest monkeypatch fixture.
        bodies: Known body paths, or None to read rigid-body enablement.
    """
    values = {
        ("/Parent", "omni:xform"): _translation(5.0),
        ("/Parent/Body", "omni:xform"): _translation(2.0),
        ("/Parent/Body", "omni:resetXformStack"): True,
        ("/Parent/Body/Child", "omni:xform"): _translation(1.0),
    }

    def read(view: Any, path: str, attribute: str) -> Any:
        if (path, attribute) not in values:
            raise StatusError(f"No value for {attribute!r} on {path!r}", StatusCode.NOT_FOUND)
        return values[(path, attribute)]

    monkeypatch.setattr(transforms, "read_capture_value", read)
    np.testing.assert_allclose(transforms.world_matrix(None, "/Parent/Body/Child", bodies)[3, :3], [3.0, 0.0, 0.0])
    values[("/Parent/Body", "omni:resetXformStack")] = False
    np.testing.assert_allclose(transforms.world_matrix(None, "/Parent/Body/Child", bodies)[3, :3], [8.0, 0.0, 0.0])


@pytest.mark.parametrize(
    ("reset", "expected"),
    [
        ({}, [8.0, 0.0, 0.0]),
        ({("/Parent/Camera", "omni:resetXformStack"): True}, [0.0, 0.0, 0.0]),
        ({("/Parent/Camera", "xformOpOrder"): ["!resetXformStack!", "xformOp:transform"]}, [0.0, 0.0, 0.0]),
    ],
)
def test_parent_world_matrix_is_identity_below_a_transform_stack_reset(
    monkeypatch: pytest.MonkeyPatch, reset: dict, expected: list[float]
) -> None:
    """A prim's local transform is relative to its parent's world transform unless the prim resets the stack.

    Args:
        monkeypatch: Pytest monkeypatch fixture.
        reset: Extra attribute values that make the camera reset the transform stack.
        expected: Translation of the parent world transform.
    """
    values = {
        ("/Root", "omni:xform"): _translation(5.0),
        ("/Root/Parent", "omni:xform"): _translation(3.0),
        ("/Root/Parent/Camera", "omni:xform"): _translation(1.0),
        **{(f"/Root{path}", attribute): value for (path, attribute), value in reset.items()},
    }

    def read(view: Any, path: str, attribute: str) -> Any:
        if (path, attribute) not in values:
            raise StatusError(f"No value for {attribute!r} on {path!r}", StatusCode.NOT_FOUND)
        return values[(path, attribute)]

    monkeypatch.setattr(transforms, "read_capture_value", read)
    parent = authoring.parent_world_matrix(None, "/Root/Parent/Camera")
    np.testing.assert_allclose(parent[3, :3], expected)
    # The parent transform and the camera's local transform compose to the camera's world transform.
    np.testing.assert_allclose(
        _translation(1.0) @ parent, authoring.world_matrix(None, "/Root/Parent/Camera"), atol=1e-12
    )


def test_parent_world_matrix_uses_a_physics_body_world_pose(monkeypatch: pytest.MonkeyPatch) -> None:
    """Below a known physics body, the parent transform is the body's published world pose.

    Args:
        monkeypatch: Pytest monkeypatch fixture.
    """
    values = {
        ("/Body", "omni:fabric:worldMatrix"): _translation(7.0),
        ("/Body", "omni:xform"): _translation(100.0),
    }

    def read(view: Any, path: str, attribute: str) -> Any:
        if (path, attribute) not in values:
            raise StatusError(f"No value for {attribute!r} on {path!r}", StatusCode.NOT_FOUND)
        return values[(path, attribute)]

    monkeypatch.setattr(transforms, "read_capture_value", read)
    np.testing.assert_allclose(authoring.parent_world_matrix(None, "/Body/Camera", {"/Body"})[3, :3], [7.0, 0, 0])


def test_rotation_removes_scale_and_shear_and_rejects_improper_transforms() -> None:
    """Return the proper rotation of a flat or 4 by 4 transform; reject mirrored or degenerate transforms."""
    angle = 0.3
    turn = np.array([[np.cos(angle), np.sin(angle), 0.0], [-np.sin(angle), np.cos(angle), 0.0], [0.0, 0.0, 1.0]])
    matrix = np.eye(4)
    matrix[:3, :3] = np.diag([2.0, 3.0, 0.5]) @ turn
    matrix[3, :3] = [4.0, 5.0, 6.0]
    np.testing.assert_allclose(authoring.rotation(matrix), turn, atol=1e-12)
    np.testing.assert_allclose(authoring.rotation(matrix.ravel().tolist()), turn, atol=1e-12)
    sheared = matrix.copy()
    sheared[1, 0] += 0.7
    axes = authoring.rotation(sheared)
    np.testing.assert_allclose(axes @ axes.T, np.eye(3), atol=1e-12)
    assert np.linalg.det(axes) == pytest.approx(1.0)
    for linear in (np.diag([-1.0, 1.0, 1.0]), np.diag([1.0, 1.0, 0.0]), np.full((3, 3), np.nan)):
        invalid = np.eye(4)
        invalid[:3, :3] = linear
        with pytest.raises(ValueError):
            authoring.rotation(invalid)
    with pytest.raises(ValueError):
        authoring.rotation([1.0] * 15)
