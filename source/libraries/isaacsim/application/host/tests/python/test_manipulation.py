# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Rigid-body pose backend entity caching, pose holds, restoration, and paused publication."""

from __future__ import annotations

import itertools
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest
from isaacsim.application.host.impl.manipulation import RigidBodyPoseBackend


class Tensor:
    """Minimal tensor exposing the numpy accessor used by the backend."""

    def __init__(self, values: Any) -> None:
        self.values = np.asarray(values, dtype=float)

    def numpy(self) -> np.ndarray:
        """Return the wrapped array."""
        return self.values


class FakeBody:
    """Records rigid-body writes and serves fixed poses and velocities."""

    instances: list[FakeBody] = []

    def __init__(self, context: Any, paths: list[str]) -> None:
        self.context, self.paths = context, paths
        self.pose_writes: list[tuple[np.ndarray, np.ndarray]] = []
        self.velocity_writes: list[tuple[np.ndarray, np.ndarray]] = []
        FakeBody.instances.append(self)

    def get_world_poses(self) -> tuple[Tensor, Tensor]:
        """Return a fixed position and orientation."""
        return Tensor([[1.0, 2.0, 3.0]]), Tensor([[0.0, 0.0, 0.0, 1.0]])

    def get_velocities(self) -> tuple[Tensor, Tensor]:
        """Return fixed linear and angular velocities."""
        return Tensor([[4.0, 5.0, 6.0]]), Tensor([[7.0, 8.0, 9.0]])

    def set_world_poses(self, positions: np.ndarray, orientations: np.ndarray) -> None:
        """Record the pose write."""
        self.pose_writes.append((positions, orientations))

    def set_velocities(self, linear_velocities: np.ndarray, angular_velocities: np.ndarray) -> None:
        """Record the velocity write."""
        self.velocity_writes.append((linear_velocities, angular_velocities))


class FakeView:
    """Serves existing world matrices and transform-stack resets, and records published values."""

    def __init__(self, matrix: np.ndarray) -> None:
        self.matrix = matrix
        self.resets: dict[str, bool] = {}
        self.writes: list[tuple[list[str], str, np.ndarray]] = []

    def read(self, paths: list[str], name: str) -> Tensor:
        """Return the current world matrix or transform-stack resets for the requested attribute."""
        if name == "omni:resetXformStack":
            return Tensor(np.array([self.resets.get(path, False) for path in paths]))
        assert name == "omni:fabric:worldMatrix"
        return Tensor(self.matrix)

    def write(self, paths: list[str], name: str, values: np.ndarray) -> None:
        """Record a publication."""
        if name == "omni:resetXformStack":
            self.resets.update(zip(paths, np.asarray(values, dtype=bool).tolist(), strict=True))
        self.writes.append((paths, name, np.asarray(values).copy()))


@pytest.fixture
def backend(monkeypatch: pytest.MonkeyPatch) -> RigidBodyPoseBackend:
    """Backend over one allowed body with a fake rigid-body entity and a paused world."""
    FakeBody.instances.clear()
    monkeypatch.setattr("isaacsim.client.prims.physics.RigidBody", FakeBody)
    world = SimpleNamespace(local_context="context", running=False)
    backend = RigidBodyPoseBackend({"/World/Cube"}, world)
    # No run journal: physics settles what is filed at once, so the settled count differs at every read.
    settled = itertools.count()
    monkeypatch.setattr(backend, "_settled", lambda: next(settled))
    return backend


def test_unlisted_body_is_rejected_before_entity_creation(backend: RigidBodyPoseBackend) -> None:
    """Bodies outside the allowlist raise a descriptive error and never create an entity."""
    with pytest.raises(ValueError, match="independent dynamic rigid body"):
        backend.capture("/World/Other")
    assert FakeBody.instances == []


def test_capture_returns_copies_and_reuses_entity(backend: RigidBodyPoseBackend) -> None:
    """Capture returns position, orientation, and velocities as copies from one cached entity."""
    first = backend.capture("/World/Cube")
    second = backend.capture("/World/Cube")
    assert len(FakeBody.instances) == 1
    assert FakeBody.instances[0].context == "context" and FakeBody.instances[0].paths == ["/World/Cube"]
    np.testing.assert_array_equal(first[0], [[1, 2, 3]])
    np.testing.assert_array_equal(first[1], [[0, 0, 0, 1]])
    np.testing.assert_array_equal(first[2], [[4, 5, 6]])
    np.testing.assert_array_equal(first[3], [[7, 8, 9]])
    first[0][0, 0] = 99
    assert second[0][0, 0] == 1


def test_a_paused_hold_writes_nothing_and_resume_files_its_pose_and_zero_velocities(
    backend: RigidBodyPoseBackend,
) -> None:
    """While paused a hold is kept, captured and displayed; file_held writes it once; a running hold writes at once."""
    position, orientation = np.array([[1.0, 0.0, 5.0]]), np.array([[0.0, 0.0, 0.0, 1.0]])
    backend.hold("/World/Cube", position, orientation, view=None)
    body = FakeBody.instances[0]
    assert (body.pose_writes, body.velocity_writes) == ([], [])
    position[0, 0] = 7  # The held and displayed poses must be copies.
    np.testing.assert_array_equal(backend._paused_poses["/World/Cube"][0], [[1, 0, 5]])
    captured = backend.capture("/World/Cube")
    np.testing.assert_array_equal(captured[0], [[1, 0, 5]])
    np.testing.assert_array_equal(captured[2], np.zeros((1, 3)))
    backend.file_held()
    np.testing.assert_array_equal(body.pose_writes[0][0], [[1, 0, 5]])
    np.testing.assert_array_equal(body.velocity_writes[0][0], np.zeros((1, 3)))
    np.testing.assert_array_equal(body.velocity_writes[0][1], np.zeros((1, 3)))
    backend.file_held()
    assert len(body.pose_writes) == 1
    # After resume, capture reads physics again.
    np.testing.assert_array_equal(backend.capture("/World/Cube")[0], [[1, 2, 3]])
    backend._paused_poses.clear()
    backend.world.running = True
    backend.hold("/World/Cube", position, orientation, view=None)
    assert backend._paused_poses == {}
    np.testing.assert_array_equal(body.pose_writes[1][0], position)


def test_file_held_raises_a_refusal_of_physics(backend: RigidBodyPoseBackend) -> None:
    """A body that refuses its held pose fails the resume instead of being dropped."""
    backend.hold("/World/Cube", np.array([[1.0, 2.0, 3.0]]), np.array([[0.0, 0.0, 0.0, 1.0]]), view=None)

    def refuse(*args: Any, **kwargs: Any) -> None:
        raise ValueError("refused")

    backend._entity("/World/Cube").set_world_poses = refuse
    with pytest.raises(ValueError, match="refused"):
        backend.file_held()
    assert backend._held == {}


def test_flush_publishes_paused_pose_preserving_scale(backend: RigidBodyPoseBackend) -> None:
    """Flush publishes the held pose as physics does, keeps authored scale, and clears the queue."""
    existing = np.diag([2.0, 3.0, 4.0, 1.0])
    view = FakeView(existing)
    angle = np.pi / 2
    orientation = np.array([[0.0, 0.0, np.sin(angle / 2), np.cos(angle / 2)]])
    backend.flush(view)
    assert view.writes == []
    backend.hold("/World/Cube", np.array([[1.0, 2.0, 3.0]]), orientation, view)
    backend.flush(view)
    # The body's local transform holds its world pose below a reset transform stack.
    assert [(paths, name) for paths, name, _ in view.writes] == [
        (["/World/Cube"], "omni:resetXformStack"),
        (["/World/Cube"], "omni:xform"),
    ]
    published = view.writes[1][2].reshape(4, 4)
    np.testing.assert_allclose(published[3, :3], [1, 2, 3])
    # Row vectors: the local scale diag(2, 3, 4) applies before the quarter turn about +Z.
    np.testing.assert_allclose(published[:3, :3], [[0, 2, 0], [-3, 0, 0], [0, 0, 4]], atol=1e-12)
    backend.flush(view)
    assert len(view.writes) == 2
    # A later hold leaves the reset in place and publishes only the pose.
    backend.hold("/World/Cube", np.array([[4.0, 5.0, 6.0]]), orientation, view)
    backend.flush(view)
    assert [name for _, name, _ in view.writes[2:]] == ["omni:xform"]


@pytest.mark.parametrize("running", [False, True], ids=["paused", "running"])
def test_restore_reapplies_captured_pose_and_velocities(backend: RigidBodyPoseBackend, running: bool) -> None:
    """Restoring a capture writes its pose and its original velocities: at once while running, else at resume."""
    backend.world.running = running
    captured = backend.capture("/World/Cube")
    backend.restore("/World/Cube", captured, view=None)
    body = FakeBody.instances[0]
    assert len(body.pose_writes) == int(running)
    backend.file_held()
    np.testing.assert_array_equal(body.pose_writes[-1][0], captured[0])
    assert len(body.velocity_writes) == 1
    np.testing.assert_array_equal(body.velocity_writes[-1][0], captured[2])
    np.testing.assert_array_equal(body.velocity_writes[-1][1], captured[3])
