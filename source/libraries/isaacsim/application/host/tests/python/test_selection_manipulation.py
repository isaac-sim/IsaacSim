# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Live groups preserve native member ownership, offsets, and cancellation state."""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest
from isaacsim.application.host.impl.selection_manipulation import SelectionManipulation
from isaacsim.viewports.authoring import AuthoringSession, LiveManipulation
from pxr import Usd, UsdGeom


class Backend:
    """In-memory physics poses including velocities for cancellation."""

    def __init__(self) -> None:
        self.paths = {"/A", "/B"}
        self.poses = {
            path: (
                np.array([[x, 0.0, 0.0]]),
                np.array([[0.0, 0.0, 0.0, 1.0]]),
                np.array([[1.0, 2.0, 3.0]]),
                np.array([[4.0, 5.0, 6.0]]),
            )
            for path, x in [("/A", -2.0), ("/B", 2.0)]
        }
        self.writes = []
        self.failures = []
        self.world = SimpleNamespace(simulation=SimpleNamespace(fail=self.failures.append))

    def capture(self, path: str) -> tuple:
        """Copy every pose and velocity component."""
        return tuple(value.copy() for value in self.poses[path])

    def hold(self, path: str, position: Any, orientation: Any, view: Any) -> None:
        """Hold the supplied pose with zero velocity."""
        self.writes.append(path)
        self.poses[path] = (position.copy(), orientation.copy(), np.zeros((1, 3)), np.zeros((1, 3)))

    def restore(self, path: str, captured: Any, view: Any) -> None:
        """Restore the entire captured state."""
        self.poses[path] = tuple(value.copy() for value in captured)

    def flush(self, view: Any) -> None:
        """No presentation buffers are needed by this backend."""


@pytest.fixture
def group(tmp_path: Path, monkeypatch: Any) -> tuple:
    """Build a real native lease controller around fake physics poses."""
    stage = Usd.Stage.CreateNew(str(tmp_path / "group.usda"))
    for path, x in [("/A", -2), ("/B", 2)]:
        cube = UsdGeom.Cube.Define(stage, path)
        cube.AddTranslateOp().Set((x, 0, 0))
    stage.GetRootLayer().Save()
    session = AuthoringSession(stage.GetRootLayer().identifier)
    backend, now = Backend(), [0.0]
    controller = SelectionManipulation(LiveManipulation(backend, clock=lambda: now[0]), session)

    def matrix(view: Any, path: str, bodies: set) -> np.ndarray:
        result = np.eye(4)
        result[3, :3] = backend.poses[path][0][0]
        return result

    monkeypatch.setattr("isaacsim.application.host.impl.selection_manipulation.world_matrix", matrix)
    return controller, backend, SimpleNamespace(current_time=1), now


def test_live_group_rotation_preserves_offsets_and_cancel_restores_velocities(group: tuple) -> None:
    """Rotate bodies around their shared center, then restore every captured body."""
    controller, backend, view, _ = group
    initial = {path: backend.capture(path) for path in backend.paths}
    command = {"paths": ["/A", "/B"], "gesture": "group", "sequence": 0, "action": "begin"}
    pose = controller.apply("owner", command, view)
    np.testing.assert_allclose(pose["position"], [0, 0, 0])
    with pytest.raises(ValueError, match="already"):
        controller.apply("other", {"paths": ["/A"], "gesture": "single", "sequence": 0, "action": "begin"}, view)
    view.current_time = 2
    controller.apply(
        "owner",
        {**command, "sequence": 1, "action": "update", "position": [1, 0, 0], "orientation": [0, 0, 2**-0.5, 2**-0.5]},
        view,
    )
    np.testing.assert_allclose(backend.poses["/A"][0], [[1, -2, 0]], atol=1e-6)
    np.testing.assert_allclose(backend.poses["/B"][0], [[1, 2, 0]], atol=1e-6)
    controller.apply("owner", {**command, "sequence": 2, "action": "cancel"}, view)
    for path in backend.paths:
        for restored, before in zip(backend.poses[path], initial[path], strict=True):
            np.testing.assert_allclose(restored, before)
    assert controller.tick(view)["held"] == []


def test_busy_member_prevents_partial_group_acquisition(group: tuple) -> None:
    """A group cannot acquire its free member while another member is held elsewhere."""
    controller, backend, view, _ = group
    controller.apply("other", {"paths": ["/B"], "gesture": "single", "sequence": 0, "action": "begin"}, view)
    with pytest.raises(ValueError, match="already"):
        controller.apply("owner", {"paths": ["/A", "/B"], "gesture": "group", "sequence": 0, "action": "begin"}, view)
    assert "/A" not in backend.writes
    assert controller.tick(view)["held"] == ["/B"]


def test_expired_group_cannot_resume_and_live_scaling_is_rejected(group: tuple) -> None:
    """Group ownership expires with member leases and cannot bypass live scale restrictions."""
    controller, _, view, now = group
    command = {"paths": ["/A", "/B"], "gesture": "group", "sequence": 0, "action": "begin"}
    controller.apply("owner", command, view)
    with pytest.raises(ValueError, match="scaling"):
        controller.apply("owner", {**command, "sequence": 1, "action": "update", "scale": [2, 2, 2]}, view)
    now[0] = 4
    assert controller.tick(view)["held"] == []
    with pytest.raises(ValueError, match="expired"):
        controller.apply("owner", {**command, "sequence": 1, "action": "heartbeat"}, view)


@pytest.mark.parametrize("paths", [["/A"], ["/A", "/B"]], ids=["single", "group"])
@pytest.mark.parametrize("finish", ["end", "cancel", "expire"])
def test_finished_gesture_is_rejected_without_failing_simulation(group: tuple, paths: list[str], finish: str) -> None:
    """Reject reused gesture identifiers without changing bodies or failing the shared simulation.

    Args:
        group: Native controller and in-memory physics backend.
        paths: Selected body paths.
        finish: How the original gesture finishes.
    """
    controller, backend, view, now = group
    command = {"paths": paths, "gesture": "reused", "sequence": 0, "action": "begin"}
    controller.apply("owner", command, view)
    if finish == "expire":
        now[0] = 4
    else:
        controller.apply("owner", {**command, "action": finish, "sequence": 1}, view)
    writes = list(backend.writes)
    poses = {path: backend.capture(path) for path in paths}
    with pytest.raises(ValueError, match="already"):
        controller.apply("owner", command, view)
    assert backend.failures == []
    assert backend.writes == writes
    assert controller.live.release_expired()["held"] == []
    for path in paths:
        for actual, expected in zip(backend.poses[path], poses[path], strict=True):
            np.testing.assert_array_equal(actual, expected)
    controller.apply("owner", {**command, "gesture": "fresh"}, view)
    assert controller.live.release_expired()["held"] == paths


def test_finished_gesture_identifier_is_scoped_to_owner(group: tuple) -> None:
    """Allow another owner to use the same external gesture identifier."""
    controller, backend, view, _ = group
    command = {"paths": ["/A", "/B"], "gesture": "shared-id", "sequence": 0, "action": "begin"}
    controller.apply("owner", command, view)
    controller.apply("owner", {**command, "action": "end", "sequence": 1}, view)
    controller.apply("other", command, view)
    assert backend.failures == []
    assert controller.live.release_expired()["held"] == ["/A", "/B"]


@pytest.mark.parametrize("error_type", [RuntimeError, ValueError])
def test_partial_acquisition_failure_requires_reset(
    group: tuple, monkeypatch: Any, error_type: type[Exception]
) -> None:
    """A backend failure after changing a body cannot be treated as a clean rejection.

    Args:
        group: Native controller and in-memory physics backend.
        monkeypatch: Fixture for injecting a failure after a backend write.
        error_type: Backend failure type, including validation-like errors after mutation.
    """
    controller, backend, view, _ = group
    hold = backend.hold

    def fail_second(path: str, position: Any, orientation: Any, activation: Any) -> None:
        hold(path, position, orientation, activation)
        if path == "/B":
            raise error_type("Failed after velocity write")

    monkeypatch.setattr(backend, "hold", fail_second)
    with pytest.raises(error_type, match="velocity"):
        controller.apply("owner", {"paths": ["/A", "/B"], "gesture": "group", "sequence": 0, "action": "begin"}, view)
    assert any("reset required" in failure for failure in backend.failures)


def test_group_with_released_member_retires_and_ends_remaining_members(group: tuple) -> None:
    """Releasing one member natively retires the group and releases the surviving member."""
    controller, backend, view, _ = group
    command = {"paths": ["/A", "/B"], "gesture": "group", "sequence": 0, "action": "begin"}
    controller.apply("owner", command, view)
    record = controller._groups[("owner", "group")]
    controller.live.apply("owner", controller._member(record, 0, "end", 1), view)
    assert controller.tick(view)["held"] == []
    assert controller._groups == {}
    with pytest.raises(ValueError, match="expired"):
        controller.apply("owner", {**command, "sequence": 1, "action": "end"}, view)
    assert backend.failures == []


def test_group_rejects_members_outside_dynamic_body_allowlist(group: tuple) -> None:
    """Every group member must be an independent dynamic body before any member is acquired."""
    controller, backend, view, _ = group
    backend.paths = {"/A"}
    with pytest.raises(ValueError, match="independent dynamic body"):
        controller.apply("owner", {"paths": ["/A", "/B"], "gesture": "group", "sequence": 0, "action": "begin"}, view)
    assert backend.writes == []


def test_group_rollback_failure_is_reported_in_addition_to_acquisition_failure(group: tuple, monkeypatch: Any) -> None:
    """A failed rollback adds its own reset-required failure before the acquisition failure."""
    controller, backend, view, _ = group
    hold = backend.hold

    def fail_second(path: str, position: Any, orientation: Any, activation: Any) -> None:
        hold(path, position, orientation, activation)
        if path == "/B":
            raise RuntimeError("acquire failed")

    def fail_restore(path: str, captured: Any, activation: Any) -> None:
        raise RuntimeError("restore failed")

    monkeypatch.setattr(backend, "hold", fail_second)
    monkeypatch.setattr(backend, "restore", fail_restore)
    with pytest.raises(RuntimeError, match="acquire failed"):
        controller.apply("owner", {"paths": ["/A", "/B"], "gesture": "group", "sequence": 0, "action": "begin"}, view)
    assert len(backend.failures) == 2
    assert "rollback failed" in backend.failures[0] and "restore failed" in backend.failures[0]
    assert "acquisition failed" in backend.failures[1] and "acquire failed" in backend.failures[1]


def test_group_gesture_history_is_bounded(group: tuple) -> None:
    """The oldest retired group identifier is forgotten once the history limit is exceeded."""
    controller, _, view, _ = group
    limit = controller.live.gesture_history_limit
    for index in range(limit + 1):
        command = {"paths": ["/A", "/B"], "gesture": str(index), "sequence": 0, "action": "begin"}
        controller.apply("owner", command, view)
        controller.apply("owner", {**command, "action": "end", "sequence": 1}, view)
    assert len(controller._gestures) == limit
    assert ("owner", "0") not in controller._gestures
    controller.apply("owner", {"paths": ["/A", "/B"], "gesture": "0", "sequence": 0, "action": "begin"}, view)
    assert controller.live.release_expired()["held"] == ["/A", "/B"]


def test_group_command_sequence_must_increase(group: tuple) -> None:
    """A repeated group sequence number is rejected without changing member poses."""
    controller, backend, view, _ = group
    command = {"paths": ["/A", "/B"], "gesture": "group", "sequence": 0, "action": "begin"}
    controller.apply("owner", command, view)
    writes = list(backend.writes)
    with pytest.raises(ValueError, match="must increase"):
        controller.apply(
            "owner", {**command, "action": "update", "position": [0, 0, 1], "orientation": [0, 0, 0, 1]}, view
        )
    assert backend.writes == writes


def test_group_publication_failure_requires_reset(group: tuple, monkeypatch: Any) -> None:
    """A member failure while publishing a group update fails the simulation and propagates."""
    controller, backend, view, _ = group
    command = {"paths": ["/A", "/B"], "gesture": "group", "sequence": 0, "action": "begin"}
    controller.apply("owner", command, view)

    def fail_hold(path: str, position: Any, orientation: Any, activation: Any) -> None:
        raise RuntimeError("publish failed")

    monkeypatch.setattr(backend, "hold", fail_hold)
    update = {**command, "sequence": 1, "action": "update", "position": [0, 0, 1], "orientation": [0, 0, 0, 1]}
    with pytest.raises(RuntimeError, match="publish failed"):
        controller.apply("owner", update, view)
    assert len(backend.failures) == 1
    assert "Group pose publication failed" in backend.failures[0]
