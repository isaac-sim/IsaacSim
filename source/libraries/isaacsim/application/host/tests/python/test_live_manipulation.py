# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Physics-backed drag regression: move, rotate, cancel, pause, release, and reset."""

from __future__ import annotations

import os
from collections.abc import Iterator
from pathlib import Path
from typing import Any

import isaacsim.physics_engines.physx  # noqa: F401 - register schemas before any test populates OVStage
import numpy as np
import pytest
from isaacsim.application.host.impl.manipulation import RigidBodyPoseBackend
from isaacsim.application.host.impl.scene_commands import SceneCommands
from isaacsim.application.host.impl.world import NativeParticipant, World
from isaacsim.simulation import RationalRate
from isaacsim.viewports.authoring import LiveManipulation

RESOURCE_ROOT = Path(os.environ.get("ISAACSIM_TEST_RESOURCE_ROOT", Path(__file__).resolve().parents[2]))
SCENE = RESOURCE_ROOT / "resources/tests/falling_cube.usda"


@pytest.fixture
def live_clock() -> Any:
    """Provide live clock for the test.

    Returns:
        Value supplied by the test helper.
    """
    return [0.0]


@pytest.fixture
def live_world(live_clock: list[float]) -> Iterator[Any]:
    """Real OvPhysX participant; no renderer, UI mocks, or separately stepped physics loop.

    Args:
        live_clock: Mutable clock used to advance the test.

    Yields:
        The initialized test fixture.
    """
    from isaacsim.physics.manager import make_physics

    world = World.open(
        SCENE.read_text(),
        scene=str(SCENE),
        rate=RationalRate(60),
        participants=lambda: [NativeParticipant("physics", make_physics(), 70, simulation=True)],
    )
    worker = SceneCommands(rate=world.rate)
    world.simulation.attach_participant("manipulation", worker.capture, position=60)
    world.command_sources.append(worker)
    world.pose_backend = RigidBodyPoseBackend({"/World/Cube"}, world)
    live = LiveManipulation(world.pose_backend, clock=lambda: live_clock[0])
    worker.add_reader("holds", live.tick)
    world.step_frame()
    yield world, worker, live
    world.close()


def command(parts: Any, action: str, sequence: int, *, owner: str = "client", **values: Any) -> Any:
    """Apply a real participant command and return its receipt future.

    Args:
        parts: Test fixture or input value.
        action: Test fixture or input value.
        sequence: Test fixture or input value.
        owner: Test fixture or input value.
        **values: Test fixture or input value.

    Returns:
        Value supplied by the test helper.
    """
    world, worker, live = parts
    path, gesture = values.pop("path", "/World/Cube"), values.pop("gesture", "drag")
    # As the route passes it on: the list of paths, and the last one as the gesture's path.
    body = dict(action=action, paths=[path], path=path, gesture=gesture, sequence=sequence, **values)
    future = worker.submit_command(
        f"{owner}:{sequence}",
        str(body),
        ("live-pose",),
        lambda view: live.apply(owner, body, view),
        fail_closed=False,
    )
    if world.running:
        world.step_simulation_frame()
    else:
        world.step_frame()
    return future


def matrix(world: Any) -> Any:
    """Read the authoritative physics output column.

    Args:
        world: Current simulation world.

    Returns:
        Value supplied by the test helper.
    """
    return world.published.read(["/World/Cube"], "omni:fabric:worldMatrix").numpy().reshape(4, 4)


def test_stopped_authoring_drag_advances_ordinals_without_physics(live_world: Any) -> None:
    """Verify stopped authoring drag advances ordinals without physics.

    Args:
        live_world: World and manipulation fixtures.
    """
    from isaacsim.application.host.impl.authoring_sync import AuthoringSync
    from isaacsim.viewports.authoring import AuthoringSession
    from pxr import UsdGeom

    world, _, _ = live_world
    session = AuthoringSession(str(SCENE))
    sync = AuthoringSync(session.stage)
    time = world.sim_time_ns
    first = world.commands.snapshot.activation

    def author(action: str, sequence: int, **values: Any) -> Any:
        """Provide author for the test.

        Args:
            action: Test fixture or input value.
            sequence: Test fixture or input value.
            **values: Test fixture or input value.

        Returns:
            Value supplied by the test helper.
        """
        body = dict(action=action, path="/World/Cube", gesture="author", sequence=sequence, **values)
        future = world.commands.submit_command(
            f"author:{sequence}",
            str(body),
            ("transform",),
            lambda view: session.transform(
                "client", body, apply=lambda path, local: sync.publish_transform(view, path, local)
            ),
            capture_result=True,
        )
        world.step_frame()
        return future.result(timeout=1)

    author("begin", 0)
    author("update", 1, position=[2, 0, 5], orientation=[0, 0, 0, 1])
    author("update", 2, position=[3, 0, 5], orientation=[0, 0, 0, 1])
    author("end", 3)
    np.testing.assert_allclose(matrix(world)[3, :3], [3, 0, 5])
    assert world.sim_time_ns == time
    assert world.commands.snapshot.activation > first
    prim = session.stage.GetPrimAtPath("/World/Cube")
    np.testing.assert_allclose(np.asarray(UsdGeom.Xformable(prim).GetLocalTransformation())[3, :3], [3, 0, 5])


def test_live_physics_move_rotate_release_and_cancel(live_world: Any) -> None:
    """Verify live physics move rotate release and cancel.

    Args:
        live_world: World and manipulation fixtures.
    """
    world, worker, live = live_world
    for _ in range(6):
        world.step_simulation_frame()
    start = matrix(world).copy()
    assert start[3, 2] < 3  # Physics actually advances.
    command(live_world, "begin", 0).result(timeout=1)
    angle = np.pi / 4
    q = [0, 0, np.sin(angle), np.cos(angle)]
    command(live_world, "update", 1, position=[0, 0, 5], orientation=q).result(timeout=1)
    held = matrix(world)
    assert held[3, 2] == pytest.approx(5, abs=0.01)
    assert held[0, 1] == pytest.approx(1, abs=0.01)
    for _ in range(12):
        world.step_simulation_frame()
    assert matrix(world)[3, 2] == pytest.approx(5, abs=0.01)
    command(live_world, "cancel", 2).result(timeout=1)
    assert matrix(world)[3, 2] == pytest.approx(start[3, 2], abs=0.08)
    command(live_world, "begin", 3, gesture="second").result(timeout=1)
    command(live_world, "update", 4, gesture="second", position=[0, 0, 5], orientation=[0, 0, 0, 1]).result(timeout=1)
    command(live_world, "end", 5, gesture="second").result(timeout=1)
    for _ in range(120):
        world.step_simulation_frame()
    assert matrix(world)[3, 2] == pytest.approx(0.5, abs=0.06)  # Ground contact, not visual-only translation.
    assert worker.failure is None


def test_paused_pose_does_not_advance_time_and_rejects_other_owner(live_world: Any) -> None:
    """Verify paused pose does not advance time and rejects other owner.

    Args:
        live_world: World and manipulation fixtures.
    """
    world, worker, _ = live_world
    world.step_simulation_frame()
    world.set_running(False)
    before = world.sim_time_ns
    command(live_world, "begin", 0).result(timeout=1)
    command(live_world, "update", 1, position=[1, 0, 4], orientation=[0, 0, 0, 1]).result(timeout=1)
    np.testing.assert_allclose(matrix(world)[3, :3], [1, 0, 4])
    assert world.sim_time_ns == before
    with pytest.raises(ValueError, match="belongs"):
        command(live_world, "end", 2, owner="other").result(timeout=1)
    command(live_world, "cancel", 3).result(timeout=1)
    assert matrix(world)[3, 2] < 3.01
    for _ in range(60):
        world.step_frame()
    before_resume = matrix(world)[3, 2]
    world.step_simulation_frame()
    assert matrix(world)[3, 2] > before_resume - 0.05
    assert worker.failure is None


def test_lease_expiry_releases_body(live_world: Any, live_clock: list[float]) -> None:
    """Verify lease expiry releases body.

    Args:
        live_world: World and manipulation fixtures.
        live_clock: Mutable clock used to advance the test.
    """
    world, _, _ = live_world
    world.step_simulation_frame()
    command(live_world, "begin", 0).result(timeout=1)
    command(live_world, "update", 1, position=[0, 0, 5], orientation=[0, 0, 0, 1]).result(timeout=1)
    live_clock[0] = 4
    for _ in range(30):
        world.step_simulation_frame()
    assert matrix(world)[3, 2] < 4.5


@pytest.mark.parametrize("finish", ["end", "cancel"])
def test_paused_selection_drag_publishes_once_per_activation(live_world: Any, finish: str) -> None:
    """Exercise the viewer's selection controller against real paused publication rules.

    Args:
        live_world: Real physics world and its manipulation command worker.
        finish: Whether to retain the moved pose or restore the original pose.
    """
    from isaacsim.application.host.impl.selection_manipulation import (
        SelectionManipulation,
    )
    from isaacsim.viewports.authoring import AuthoringSession

    world, worker, live = live_world
    controller = SelectionManipulation(live, AuthoringSession(str(SCENE)))
    worker.add_reader("holds", controller.tick)
    parts = world, worker, controller
    world.step_simulation_frame()
    world.set_running(False)
    before, initial = world.sim_time_ns, matrix(world).copy()
    command(parts, "begin", 0).result(timeout=1)
    for sequence in range(1, 4):
        position = [sequence, 0, 4]
        command(parts, "update", sequence, position=position, orientation=[0, 0, 0, 1]).result(timeout=1)
        np.testing.assert_allclose(matrix(world)[3, :3], position)
    command(parts, finish, 4).result(timeout=1)
    expected = initial[3, :3] if finish == "cancel" else [3, 0, 4]
    np.testing.assert_allclose(matrix(world)[3, :3], expected)
    assert world.sim_time_ns == before
    assert worker.failure is None


@pytest.mark.parametrize("running", [False, True], ids=["paused", "playing"])
def test_external_transform_edit_during_live_hold(live_world: Any, running: bool) -> None:
    """Live physics holds win the body's pose, while external transform edits keep their authored values."""
    from types import SimpleNamespace

    from isaacsim.application.host.impl.external_client import ExternalWrite
    from isaacsim.application.host.impl.property_write import prepare_properties
    from isaacsim.application.host.impl.stage_access import StageAccess

    world, worker, live = live_world
    world.step_simulation_frame()
    world.set_running(running)
    command(live_world, "begin", 0).result(2)
    stage = StageAccess(SimpleNamespace())
    for index, x in enumerate((10.0, 20.0), start=1):
        external = world.external_client.write(
            [ExternalWrite(("/World/Cube",), "xformOp:translate", np.array([[x, 2.0, 3.0]]), "double3")],
            prepare=lambda view, batch: prepare_properties(stage, world, view, batch, authoring=None, component=None),
            extra_columns=("omni:xform",),
        )
        manipulation = command(live_world, "update", index, position=[1, 0, 4], orientation=[0, 0, 0, 1])
        assert manipulation.result(2) == external.result(2)
        # A body's omni:xform is its world pose. While playing, physics publishes the hold after the edit; while
        # paused, the edit is the last write of the frame and places the body until the next hold.
        expected = [1, 0, 4] if running else [x, 2, 3]
        local = world.published.read(["/World/Cube"], "omni:xform").numpy().reshape(4, 4)
        np.testing.assert_allclose(local[3, :3], expected, atol=0.01)
        np.testing.assert_allclose(matrix(world)[3, :3], expected, atol=0.01)
        np.testing.assert_allclose(world.published.read(["/World/Cube"], "xformOp:translate").numpy(), [[x, 2, 3]])
        assert worker.failure is None
        assert world.external_client._commands.failure is None
    command(live_world, "end", 3).result(2)


def _statistics(world: Any) -> dict[str, int]:
    from isaacsim.context.local import run_command_statistics

    return run_command_statistics(world.local_context.stage_id)


@pytest.mark.parametrize("resume", ["set_running", "step_simulation_frame"])
def test_paused_drags_file_nothing_until_resume_files_the_held_pose(live_world: Any, resume: str) -> None:
    """Drag and end, then drag and cancel, while paused: nothing is filed, and resuming files the first drag's pose.

    Args:
        live_world: World and manipulation fixtures.
        resume: How the world resumes: the run loop's play, which sets it running, or a single-frame step.
    """
    world, worker, _ = live_world
    world.step_simulation_frame()
    world.set_running(False)
    before = _statistics(world)
    command(live_world, "begin", 0).result(timeout=1)
    command(live_world, "update", 1, position=[1, 0, 4], orientation=[0, 0, 0, 1]).result(timeout=1)
    command(live_world, "end", 2).result(timeout=1)
    command(live_world, "begin", 3, gesture="second").result(timeout=1)
    command(live_world, "update", 4, gesture="second", position=[2, 0, 4], orientation=[0, 0, 0, 1]).result(1)
    # The cancel restores the pose captured at the second drag's begin: the first drag's, held while paused.
    command(live_world, "cancel", 5, gesture="second").result(timeout=1)
    np.testing.assert_allclose(matrix(world)[3, :3], [1, 0, 4], atol=1e-5)
    for _ in range(5):
        world.step_frame()
    assert _statistics(world)["filed"] == before["filed"], _statistics(world)
    if resume == "set_running":
        world.set_running(True)
        # One pose and one velocity command, filed while physics is still suspended.
        assert _statistics(world)["filed"] == before["filed"] + 2, _statistics(world)
    world.step_simulation_frame()
    statistics = _statistics(world)
    assert (statistics["applied"] - before["applied"], statistics["pending"]) == (2, 0), statistics
    # One frame of gravity from rest moves the body by under 3 mm.
    np.testing.assert_allclose(matrix(world)[3, :3], [1, 0, 4], atol=0.01)
    assert worker.failure is None


def _resume_after_a_paused_drag_with_slow_physics(rate: int = 10) -> tuple[Any, Any]:
    """Open a world whose physics steps slower than its 60 Hz frames, drag the cube to (1, 0, 4) while paused, resume.

    Args:
        rate: Physics steps per second.

    Returns:
        The world, and the world, worker and manipulation parts for :func:`command`.
    """
    from isaacsim.physics.manager import PhysicsConfig, make_physics

    config = PhysicsConfig()
    config.rate = RationalRate(rate)
    world = World.open(
        SCENE.read_text(),
        scene=str(SCENE),
        rate=RationalRate(60),
        participants=lambda: [NativeParticipant("physics", make_physics(config), 70, simulation=True)],
    )
    try:
        worker = SceneCommands(rate=world.rate)
        world.simulation.attach_participant("manipulation", worker.capture, position=60)
        world.command_sources.append(worker)
        world.pose_backend = RigidBodyPoseBackend({"/World/Cube"}, world)
        live = LiveManipulation(world.pose_backend, clock=lambda: 0.0)
        worker.add_reader("holds", live.tick)
        parts = (world, worker, live)
        world.step_frame()
        world.step_simulation_frame()
        world.set_running(False)
        command(parts, "begin", 0).result(timeout=1)
        command(parts, "update", 1, position=[1, 0, 4], orientation=[0, 0, 0, 1]).result(timeout=1)
        command(parts, "end", 2).result(timeout=1)
        world.set_running(True)
    except BaseException:
        world.close()
        raise
    return world, parts


def _finish(world: Any, future: Any) -> None:
    for _ in range(12):
        if future.done():
            break
        world.step_simulation_frame()
    future.result(timeout=1)


def _slow_world(text: str, scene: Path, paths: list[str], *, rate: int = 10, group: bool = False) -> tuple[Any, Any]:
    """Open a 60 Hz world whose physics steps at ``rate``, with a 60 Hz manipulation worker over ``paths``.

    Args:
        text: USD layer text of the scene.
        scene: Path of the scene file.
        paths: Bodies the pose backend may manipulate.
        rate: Physics steps per second.
        group: Drive the bodies with a selection controller, which accepts group gestures, instead of a single-body one.

    Returns:
        The world, and the world, worker and controller parts for :func:`command`.
    """
    from isaacsim.physics.manager import PhysicsConfig, make_physics

    config = PhysicsConfig()
    config.rate = RationalRate(rate)
    world = World.open(
        text,
        scene=str(scene),
        rate=RationalRate(60),
        participants=lambda: [NativeParticipant("physics", make_physics(config), 70, simulation=True)],
    )
    try:
        worker = SceneCommands(rate=world.rate)
        world.simulation.attach_participant("manipulation", worker.capture, position=60)
        world.command_sources.append(worker)
        world.pose_backend = RigidBodyPoseBackend(set(paths), world)
        controller = LiveManipulation(world.pose_backend, clock=lambda: 0.0)
        if group:
            from isaacsim.application.host.impl.selection_manipulation import SelectionManipulation
            from isaacsim.viewports.authoring import AuthoringSession

            controller = SelectionManipulation(controller, AuthoringSession(str(scene)))
        worker.add_reader("holds", controller.tick)
        world.step_frame()
        for _ in range(3):
            world.step_simulation_frame()
    except BaseException:
        world.close()
        raise
    return world, (world, worker, controller)


def _after_a_physics_step(world: Any, frames: int = 40) -> int:
    """Step frames until physics applies pending writes, so the next frames start a fresh physics period.

    Args:
        world: Running world with writes pending for physics.
        frames: Most frames to step; more than one physics period.

    Returns:
        The run's applied-command count after that step.

    Raises:
        AssertionError: Physics applied nothing within ``frames`` frames.
    """
    applied = _statistics(world)["applied"]
    for _ in range(frames):
        world.step_simulation_frame()
        if _statistics(world)["applied"] != applied:
            return _statistics(world)["applied"]
    raise AssertionError(f"physics applied nothing in {frames} frames: {_statistics(world)}")


@pytest.mark.parametrize("finish", ["end", "cancel"])
def test_a_regrab_before_physics_steps_starts_from_the_last_drags_pose(finish: str) -> None:
    """A drag begun before physics applied the previous drag's last pose starts from that pose, and cancels to it.

    Physics at 5 Hz steps every twelve 60 Hz frames. The first drag's last update and end, and the second drag's
    begin, take a frame or two each, so they fit between two physics steps: physics still shows the first drag's
    earlier pose when the second begins.

    Args:
        finish: How the second drag finishes: without moving, or cancelled.
    """
    world, parts = _slow_world(SCENE.read_text(), SCENE, ["/World/Cube"], rate=5)
    try:
        _finish(world, command(parts, "begin", 0, gesture="first"))
        _finish(world, command(parts, "update", 1, gesture="first", position=[1, 0, 4], orientation=[0, 0, 0, 1]))
        for _ in range(12):
            world.step_simulation_frame()
        applied = _after_a_physics_step(world)
        _finish(world, command(parts, "update", 2, gesture="first", position=[2, 0, 4], orientation=[0, 0, 0, 1]))
        _finish(world, command(parts, "end", 3, gesture="first"))
        _finish(world, command(parts, "begin", 4, gesture="second"))
        assert _statistics(world)["applied"] == applied, "physics applied the last pose before the second drag began"
        _finish(world, command(parts, finish, 5, gesture="second"))
        for _ in range(30):
            world.step_simulation_frame()
        assert _statistics(world)["pending"] == 0, _statistics(world)
        # Gravity moves the body along z only.
        np.testing.assert_allclose(matrix(world)[3, :2], [2, 0], atol=1e-2)
        assert parts[1].failure is None
    finally:
        world.close()


def test_a_regrab_after_physics_applied_the_last_hold_starts_from_physics_pose(live_world: Any) -> None:
    """A drag begun after physics applied the previous drag's pose starts from physics' pose, and cancels to it.

    The body falls after the first drag ends; cancelling the second drag must not lift it back to the first drag's
    pose.

    Args:
        live_world: World and manipulation fixtures.
    """
    world, worker, _ = live_world
    world.step_simulation_frame()
    assert world.running
    command(live_world, "begin", 0).result(timeout=1)
    command(live_world, "update", 1, position=[1, 0, 4], orientation=[0, 0, 0, 1]).result(timeout=1)
    command(live_world, "end", 2).result(timeout=1)
    for _ in range(30):
        world.step_simulation_frame()
    fallen = matrix(world)[3, 2]
    assert fallen < 3.8, fallen
    command(live_world, "begin", 3, gesture="second").result(timeout=1)
    command(live_world, "cancel", 4, gesture="second").result(timeout=1)
    world.step_simulation_frame()
    assert matrix(world)[3, 2] < fallen + 0.01, (fallen, matrix(world)[3, :3])
    assert worker.failure is None


def test_a_gesture_after_resume_and_before_physics_steps_captures_the_filed_pose() -> None:
    """A gesture begun after resume, before physics' first step, captures the pose filed at resume, not physics' older one.

    Physics at 10 Hz steps after several 60 Hz frames, so the second gesture begins before physics applied the first
    drag's pose; cancelling it restores that pose rather than the pose before the paused drag.
    """
    world, parts = _resume_after_a_paused_drag_with_slow_physics()
    try:
        applied = _statistics(world)["applied"]
        _finish(world, command(parts, "begin", 3, gesture="second"))
        assert _statistics(world)["applied"] == applied, "physics applied the filed pose before the gesture began"
        _finish(world, command(parts, "cancel", 4, gesture="second"))
        for _ in range(12):
            world.step_simulation_frame()
        assert _statistics(world)["pending"] == 0, _statistics(world)
        # Gravity moves the body along z only.
        np.testing.assert_allclose(matrix(world)[3, :2], [1, 0], atol=1e-3)
        assert parts[1].failure is None
    finally:
        world.close()


def test_a_hold_after_resume_that_supersedes_the_filed_pose_is_what_a_capture_returns() -> None:
    """A running hold supersedes the pose filed at resume before physics steps; a capture then returns the hold's pose.

    The hold files writes that replace the pending filed ones, so the run's filed and coalesced counts grow while
    physics has taken nothing: the capture must not read physics' pose from before the paused drag.
    """
    world, parts = _resume_after_a_paused_drag_with_slow_physics()
    try:
        backend = world.pose_backend
        before = _statistics(world)
        backend.hold("/World/Cube", np.array([[2, 0, 4]], np.float32), np.array([[0, 0, 0, 1]], np.float32), None)
        after = _statistics(world)
        assert after["coalesced"] > before["coalesced"], after
        assert after["applied"] == before["applied"], "physics stepped during the hold"
        np.testing.assert_allclose(backend.capture("/World/Cube")[0], [[2, 0, 4]])
    finally:
        world.close()


def test_a_third_gesture_after_resume_cancels_to_the_second_gestures_pose_before_physics_steps() -> None:
    """Gestures after resume hold the body each frame before physics steps; cancelling a third restores the second's.

    The second gesture's holds supersede the pose filed at resume, while physics, at 2 Hz, has taken nothing, so the
    third gesture captures the second's pose, and its cancel restores it rather than the pose before the paused drag.
    """
    world, parts = _resume_after_a_paused_drag_with_slow_physics(rate=2)
    try:
        applied = _statistics(world)["applied"]
        _finish(world, command(parts, "begin", 3, gesture="second"))
        _finish(world, command(parts, "update", 4, gesture="second", position=[2, 0, 4], orientation=[0, 0, 0, 1]))
        _finish(world, command(parts, "end", 5, gesture="second"))
        _finish(world, command(parts, "begin", 6, gesture="third"))
        assert _statistics(world)["applied"] == applied, "physics stepped before the third gesture began"
        _finish(world, command(parts, "cancel", 7, gesture="third"))
        for _ in range(40):
            world.step_simulation_frame()
        assert _statistics(world)["pending"] == 0, _statistics(world)
        np.testing.assert_allclose(matrix(world)[3, :2], [2, 0], atol=1e-3)
        assert parts[1].failure is None
    finally:
        world.close()


def test_a_hold_whose_lease_expires_while_paused_is_filed_at_resume(live_world: Any, live_clock: list[float]) -> None:
    """A paused hold released by lease expiry keeps its held pose, which physics applies at resume.

    Args:
        live_world: World and manipulation fixtures.
        live_clock: Mutable clock used to advance the test.
    """
    world, _, live = live_world
    world.step_simulation_frame()
    world.set_running(False)
    command(live_world, "begin", 0).result(timeout=1)
    command(live_world, "update", 1, position=[1, 0, 4], orientation=[0, 0, 0, 1]).result(timeout=1)
    live_clock[0] = 4
    world.step_frame()
    assert live.release_expired()["held"] == []
    world.step_simulation_frame()
    np.testing.assert_allclose(matrix(world)[3, :3], [1, 0, 4], atol=0.01)


_FLOATING = (
    """#usda 1.0
(
    kilogramsPerUnit = 1
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "World"
{
    def PhysicsScene "PhysicsScene"
    {
        float physics:gravityMagnitude = 0
    }
"""
    + "".join(f"""
    def Cube "Cube{index}" (
        apiSchemas = ["PhysicsCollisionAPI", "PhysicsRigidBodyAPI"]
    )
    {{
        double size = 0.5
        double3 xformOp:translate = ({2 * index}, 0, 3)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}
""" for index in range(4))
    + "}\n"
)


def test_a_group_held_while_paused_is_filed_once_and_applied_in_the_first_resumed_step(tmp_path: Path) -> None:
    """Drag one body, then hold a group of four for 30 s of paused frames, then resume.

    Nothing is filed while paused, however many frames redraw. Resuming files one pose and one velocity command per
    body, which physics applies in its first resumed step. Gravity is off and the bodies never touch, so that step
    leaves them at the displayed poses, at rest.

    Args:
        tmp_path: Directory for the scene file.
    """
    from isaacsim.application.host.impl.selection_manipulation import SelectionManipulation
    from isaacsim.physics.manager import make_physics
    from isaacsim.viewports.authoring import AuthoringSession

    scene = tmp_path / "floating.usda"
    scene.write_text(_FLOATING)
    paths = [f"/World/Cube{index}" for index in range(4)]
    world = World.open(
        _FLOATING,
        scene=str(scene),
        rate=RationalRate(60),
        participants=lambda: [NativeParticipant("physics", make_physics(), 70, simulation=True)],
    )
    try:
        worker = SceneCommands(rate=world.rate)
        world.simulation.attach_participant("manipulation", worker.capture, position=60)
        world.command_sources.append(worker)
        world.pose_backend = RigidBodyPoseBackend(set(paths), world)
        controller = SelectionManipulation(
            LiveManipulation(world.pose_backend, clock=lambda: 0.0), AuthoringSession(str(scene))
        )
        worker.add_reader("holds", controller.tick)
        parts = world, worker, controller
        world.step_frame()
        world.step_simulation_frame()
        world.set_running(False)
        before = _statistics(world)

        def group(action: str, sequence: int, **values: Any) -> None:
            body = dict(action=action, paths=paths, space="World", gesture="group", sequence=sequence, **values)
            future = worker.submit_command(
                f"client:{sequence}", str(body), ("live-pose",), lambda view: controller.apply("client", body, view)
            )
            world.step_frame()
            future.result(timeout=1)

        command(parts, "begin", 0, path=paths[0]).result(timeout=1)
        command(parts, "update", 1, path=paths[0], position=[0, 1, 3], orientation=[0, 0, 0, 1]).result(timeout=1)
        command(parts, "end", 2, path=paths[0]).result(timeout=1)
        group("begin", 3)
        group("update", 4, position=[3, 2, 4], orientation=[0, 0, 0, 1])
        for _ in range(30 * 60):
            world.step_frame()
            assert _statistics(world)["pending"] == 0
        group("end", 5)
        displayed = [world.published.read([path], "omni:fabric:worldMatrix").numpy().reshape(4, 4) for path in paths]
        assert _statistics(world)["filed"] == before["filed"], _statistics(world)
        world.set_running(True)
        assert _statistics(world)["filed"] == before["filed"] + 8, _statistics(world)
        world.step_simulation_frame()
        statistics = _statistics(world)
        assert (statistics["applied"] - before["applied"], statistics["pending"]) == (8, 0), statistics
        for path, shown in zip(paths, displayed, strict=True):
            published = world.published.read([path], "omni:fabric:worldMatrix").numpy().reshape(4, 4)
            np.testing.assert_allclose(published, shown, atol=1e-4)
        from isaacsim.client.prims.physics import RigidBody

        linear, angular = RigidBody(world.local_context, paths).get_velocities()
        np.testing.assert_allclose(linear.numpy(), 0.0, atol=1e-6)
        np.testing.assert_allclose(angular.numpy(), 0.0, atol=1e-6)
        assert worker.failure is None
    finally:
        world.close()


def _group(parts: Any, paths: list[str], gesture: str, action: str, sequence: int, **values: Any) -> Any:
    """Apply a group command through the selection controller and return its receipt.

    Args:
        parts: The world, worker and selection controller.
        paths: Selected prim paths.
        gesture: Gesture identifier.
        action: Gesture action.
        sequence: Command sequence within the gesture.
        **values: Pose fields of an update.

    Returns:
        The receipt: the group's pivot position and xyzw orientation.
    """
    world, worker, controller = parts
    body = dict(action=action, paths=paths, space="World", gesture=gesture, sequence=sequence, **values)
    future = worker.submit_command(
        f"client:{gesture}:{sequence}",
        str(body),
        ("live-pose",),
        lambda view: controller.apply("client", body, view),
        capture_result=True,
    )
    world.step_simulation_frame()
    _finish(world, future)
    return future.result(timeout=1)


def _published_position(world: Any, path: str) -> Any:
    return world.published.read([path], "omni:fabric:worldMatrix").numpy().reshape(4, 4)[3, :3]


@pytest.mark.parametrize("rotation_begins", ["before_physics_steps", "after_physics_steps"])
def test_a_group_rotation_begun_before_physics_applies_a_move_turns_about_the_moved_center(
    tmp_path: Path, rotation_begins: str
) -> None:
    """A group move then a 90 degree group rotation, with physics at 5 Hz, turns about the moved center either way.

    The members begin the rotation from their latest held poses, and the pivot comes from those poses, so a rotation
    begun before physics applied the move turns about the moved center, as one begun after does.

    Args:
        tmp_path: Directory for the scene file.
        rotation_begins: Whether the rotation begins before or after physics applies the move.
    """
    scene = tmp_path / "floating.usda"
    scene.write_text(_FLOATING)
    paths = ["/World/Cube0", "/World/Cube1"]
    world, parts = _slow_world(_FLOATING, scene, paths, rate=5, group=True)
    try:
        first = _group(parts, paths, "move", "begin", 0)
        applied = _after_a_physics_step(world)
        _group(parts, paths, "move", "update", 1, position=[first["position"][0], 1, 3], orientation=[0, 0, 0, 1])
        _group(parts, paths, "move", "end", 2)
        if rotation_begins == "after_physics_steps":
            for _ in range(12):
                world.step_simulation_frame()
        receipt = _group(parts, paths, "turn", "begin", 3)
        stepped = _statistics(world)["applied"] != applied
        assert stepped == (rotation_begins == "after_physics_steps"), _statistics(world)
        # The pivot is the moved center, whether or not physics applied the move.
        np.testing.assert_allclose(receipt["position"], [1, 1, 3], atol=1e-3)
        sine = cosine = np.sqrt(0.5)
        _group(parts, paths, "turn", "update", 4, position=receipt["position"], orientation=[0, 0, sine, cosine])
        _group(parts, paths, "turn", "end", 5)
        for _ in range(24):
            world.step_simulation_frame()
        # The members, moved to (0, 1, 3) and (2, 1, 3), turn 90 degrees about their center (1, 1, 3).
        final = np.array([_published_position(world, path) for path in paths])
        np.testing.assert_allclose(final, [[1, 0, 3], [1, 2, 3]], atol=1e-3)
        assert parts[1].failure is None
    finally:
        world.close()


def test_an_absolute_update_after_a_quick_single_body_regrab_lands_where_it_asks(tmp_path: Path) -> None:
    """A selection gesture on one body begun before physics applied the previous one moves it to the updated pose.

    The begin receipt is the body's pose from the previous gesture, so an absolute update is not offset by the move
    physics has not applied yet.

    Args:
        tmp_path: Directory for the scene file.
    """
    scene = tmp_path / "floating.usda"
    scene.write_text(_FLOATING)
    paths = ["/World/Cube0"]
    world, parts = _slow_world(_FLOATING, scene, paths, rate=5, group=True)
    try:
        _group(parts, paths, "first", "begin", 0)
        applied = _after_a_physics_step(world)
        _group(parts, paths, "first", "update", 1, position=[2, 0, 3], orientation=[0, 0, 0, 1])
        _group(parts, paths, "first", "end", 2)
        receipt = _group(parts, paths, "second", "begin", 3)
        assert _statistics(world)["applied"] == applied, "physics applied the first gesture before the second began"
        np.testing.assert_allclose(receipt["position"], [2, 0, 3], atol=1e-3)
        _group(parts, paths, "second", "update", 4, position=[3, 0, 3], orientation=[0, 0, 0, 1])
        _group(parts, paths, "second", "end", 5)
        for _ in range(24):
            world.step_simulation_frame()
        np.testing.assert_allclose(_published_position(world, paths[0]), [3, 0, 3], atol=1e-3)
        assert parts[1].failure is None
    finally:
        world.close()


_NESTED = """#usda 1.0
(
    kilogramsPerUnit = 1
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "World"
{
    def PhysicsScene "PhysicsScene"
    {
        float physics:gravityMagnitude = 0
    }

    def Xform "Body" (
        apiSchemas = ["PhysicsRigidBodyAPI"]
    )
    {
        double3 xformOp:translate = (0, 0, 3)
        uniform token[] xformOpOrder = ["xformOp:translate"]

        def Cube "Geom" (
            apiSchemas = ["PhysicsCollisionAPI"]
        )
        {
            double size = 0.5
        }
    }
}
"""


def test_a_selection_naming_a_bodys_child_takes_its_axes_from_the_bodys_begin_pose(tmp_path: Path) -> None:
    """A selection of a body and its child, begun before physics applied a turn of the body, uses the turned axes.

    The child is not a write target, but as the last selected path it supplies the pivot's axes, which follow the
    body's pose from the previous gesture rather than physics' older one.

    Args:
        tmp_path: Directory for the scene file.
    """
    scene = tmp_path / "nested.usda"
    scene.write_text(_NESTED)
    body, child = "/World/Body", "/World/Body/Geom"
    world, parts = _slow_world(_NESTED, scene, [body], rate=5, group=True)
    try:
        sine = cosine = np.sqrt(0.5)
        _group(parts, [body], "turn", "begin", 0)
        applied = _after_a_physics_step(world)
        _group(parts, [body], "turn", "update", 1, position=[1, 0, 3], orientation=[0, 0, sine, cosine])
        _group(parts, [body], "turn", "end", 2)
        receipt = _group(parts, [body, child], "both", "begin", 3)
        assert _statistics(world)["applied"] == applied, "physics applied the turn before the selection began"
        np.testing.assert_allclose(receipt["position"], [1, 0, 3], atol=1e-3)
        # Both signs of a quaternion are the same turn; a turn the other way gives a dot product of 0.
        np.testing.assert_allclose(abs(np.dot(receipt["orientation"], [0, 0, sine, cosine])), 1, atol=1e-3)
        _group(parts, [body, child], "both", "cancel", 4)
        assert parts[1].failure is None
    finally:
        world.close()


def test_a_group_with_a_tiny_scaled_body_takes_its_pivot_from_the_scaled_begin_poses(tmp_path: Path) -> None:
    """A quick group re-grab with a body at uniform scale 1e-4 keeps that scale in the pivot's bounds.

    The group's bounds span the tiny cube at the origin and a 0.5 m cube at x = 2. The re-grab begins before physics
    applied a 1 m move along y, so the pivot is the moved center of those scaled bounds.

    Args:
        tmp_path: Directory for the scene file.
    """
    text = _FLOATING.replace(
        """        double3 xformOp:translate = (0, 0, 3)
        uniform token[] xformOpOrder = ["xformOp:translate"]""",
        """        double3 xformOp:translate = (0, 0, 3)
        double3 xformOp:scale = (0.0001, 0.0001, 0.0001)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]""",
    )
    assert text != _FLOATING
    scene = tmp_path / "tiny.usda"
    scene.write_text(text)
    paths = ["/World/Cube0", "/World/Cube1"]
    world, parts = _slow_world(text, scene, paths, rate=5, group=True)
    try:
        first = _group(parts, paths, "move", "begin", 0)
        # The bounds run from the tiny cube's half size, 2.5e-5, below the origin to 2.25.
        center = (2.25 - 2.5e-5) / 2
        np.testing.assert_allclose(first["position"], [center, 0, 3], atol=1e-6)
        applied = _after_a_physics_step(world)
        _group(parts, paths, "move", "update", 1, position=[center, 1, 3], orientation=[0, 0, 0, 1])
        _group(parts, paths, "move", "end", 2)
        receipt = _group(parts, paths, "again", "begin", 3)
        assert _statistics(world)["applied"] == applied, "physics applied the move before the re-grab"
        np.testing.assert_allclose(receipt["position"], [center, 1, 3], atol=1e-6)
        _group(parts, paths, "again", "cancel", 4)
        assert parts[1].failure is None
    finally:
        world.close()


def test_an_applied_pose_does_not_outlive_another_bodys_later_hold(tmp_path: Path) -> None:
    """A body re-grabbed after physics applied its last hold starts from physics' pose while another body stays held.

    The controller re-holds the other body every activation without a capture. That hold must not keep the first
    body's applied pose as if it were still pending, or a cancel of the re-grab would lift the fallen body back up.

    Args:
        tmp_path: Directory for the scene file.
    """
    text = _FLOATING.replace("        float physics:gravityMagnitude = 0\n", "")
    scene = tmp_path / "falling.usda"
    scene.write_text(text)
    world, parts = _slow_world(text, scene, ["/World/Cube0", "/World/Cube1"])
    try:

        def z() -> float:
            return world.published.read(["/World/Cube0"], "omni:fabric:worldMatrix").numpy().reshape(4, 4)[3, 2]

        cube0, cube1 = "/World/Cube0", "/World/Cube1"
        _finish(world, command(parts, "begin", 0, path=cube1, gesture="held"))
        _finish(world, command(parts, "begin", 1, path=cube0, gesture="first"))
        _finish(
            world,
            command(parts, "update", 2, path=cube0, gesture="first", position=[0, 0, 4], orientation=[0, 0, 0, 1]),
        )
        _finish(world, command(parts, "end", 3, path=cube0, gesture="first"))
        for _ in range(30):
            world.step_simulation_frame()
        _after_a_physics_step(world)
        fallen = z()
        assert fallen < 3.9, fallen
        # One activation after physics stepped: the controller re-holds Cube1, and a heartbeat keeps its lease.
        _finish(world, command(parts, "heartbeat", 4, path=cube1, gesture="held"))
        _finish(world, command(parts, "begin", 5, path=cube0, gesture="second"))
        _finish(world, command(parts, "cancel", 6, path=cube0, gesture="second"))
        for _ in range(7):
            world.step_simulation_frame()
        assert z() < fallen + 0.01, (fallen, z())
        assert parts[1].failure is None
    finally:
        world.close()


def test_a_paused_gesture_on_another_body_keeps_a_running_drags_pending_pose_across_resume(tmp_path: Path) -> None:
    """A drag's pose that physics has not applied when the world pauses is still what a re-grab after resume starts from.

    The world pauses before physics applies the first drag's last pose. A paused gesture on another body is filed at
    resume; that filing must keep the first drag's pending pose, so a re-grab of the first body begun before physics
    steps cancels to it rather than to physics' older pose. Physics at 2 Hz leaves 30 frames for the commands between
    a physics step and the re-grab.

    Args:
        tmp_path: Directory for the scene file.
    """
    scene = tmp_path / "floating.usda"
    scene.write_text(_FLOATING)
    cube0, cube1 = "/World/Cube0", "/World/Cube1"
    world, parts = _slow_world(_FLOATING, scene, [cube0, cube1], rate=2)
    try:
        _finish(world, command(parts, "begin", 0, path=cube0, gesture="first"))
        applied = _after_a_physics_step(world)
        _finish(
            world,
            command(parts, "update", 1, path=cube0, gesture="first", position=[0, 2, 3], orientation=[0, 0, 0, 1]),
        )
        _finish(world, command(parts, "end", 2, path=cube0, gesture="first"))
        world.set_running(False)
        command(parts, "begin", 3, path=cube1, gesture="paused").result(timeout=1)
        command(parts, "end", 4, path=cube1, gesture="paused").result(timeout=1)
        world.set_running(True)
        _finish(world, command(parts, "begin", 5, path=cube0, gesture="second"))
        assert _statistics(world)["applied"] == applied, "physics applied the first drag's pose before the re-grab"
        _finish(world, command(parts, "cancel", 6, path=cube0, gesture="second"))
        for _ in range(40):
            world.step_simulation_frame()
        assert _statistics(world)["pending"] == 0, _statistics(world)
        published = world.published.read([cube0], "omni:fabric:worldMatrix").numpy().reshape(4, 4)
        np.testing.assert_allclose(published[3, :3], [0, 2, 3], atol=1e-3)
        assert parts[1].failure is None
    finally:
        world.close()
