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

"""World poses written during a run that no engine takes, which the run takes as input to the stage's transforms."""

from __future__ import annotations

import threading
from collections.abc import Generator, Iterator
from contextlib import contextmanager
from typing import Any

import numpy as np
import pytest
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.simulation import (
    PythonParticipant,
    RationalRate,
    SimulationState,
    SimulationViewContext,
    StatusCode,
    StatusError,
    make_simulation,
)
from isaacsim_test import SIMULATION_STAGE_HEADER

# /Plain and /Stored are turned a quarter about Z, so a position-only pose has orientation lanes to keep; /Stored also
# stores a packed pose, as a native publisher stores one. /Other is a third, unturned transform, and /Parent/Child a
# transform under another.
_SCENE = SIMULATION_STAGE_HEADER + """def Xform "Plain"
{
    double3 xformOp:translate = (0, 5, 0)
    quatf xformOp:orient = (0.70710677, 0, 0, 0.70710677)
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]
}
def Xform "Other"
{
    double3 xformOp:translate = (0, 7, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Xform "Stored"
{
    double3 xformOp:translate = (0, 6, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Xform "Parent"
{
    double3 xformOp:translate = (0, 9, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    def Xform "Child"
    {
        double3 xformOp:translate = (1, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
"""

_TURNED = [0.0, 0.0, 0.70710677, 0.70710677]
_RATE = RationalRate(100)
_TICK_NS = 10_000_000


def _write_stored_column(stage_pointer: int, path: str, name: str, values: np.ndarray) -> None:
    """Write one prim's array value of an attribute directly to World State, as a native publisher does.

    Args:
        stage_pointer: Native pointer of the OVStage stage.
        path: Prim path.
        name: Attribute name.
        values: The value, one row.
    """
    import ovstage
    from isaacsim.usd.ovstage import borrow_stage

    stage = borrow_stage(stage_pointer)
    with ovstage.PathDictionary(stage) as dictionary, dictionary.create_path_list_from_strings([path]) as listed:
        query = stage.query_from_path_list(listed)
        floor = stage.get_attribute_write_floor()
        ordinal = stage.fetch_ordinal(floor) + 1
        stage.release_ordinal_query(floor).wait()
        stage.write_attribute(query, name, ordinal, values, is_array=True).wait()
        stage.advance_write_floor(ordinal).wait()
        stage.release_query(query).wait()


class _Host:
    """A context over the scene with no engine, and a simulation whose participant's activation a test can hold open."""

    def __init__(self, context: LocalContext, simulation: Any) -> None:
        self.context = context
        self.simulation = simulation
        self._hold = threading.Event()
        self._held = threading.Event()
        self._hold.set()

    def drive(self, holder: Any) -> None:
        """Step the participant, pausing in its activation while the hold is cleared.

        Args:
            holder: The participant's view.
        """
        while holder.step():
            if not self._hold.is_set():
                self._held.set()
                self._hold.wait()

    @contextmanager
    def held_run(self) -> Iterator[int]:
        """Hold the activation of the next step open, so the run is in progress, until the block ends.

        Yields:
            The time of the last completed step.
        """
        completed = self.simulation.current_time
        self._held.clear()
        self._hold.clear()
        stepping = threading.Thread(target=lambda: self.simulation.step(_TICK_NS))
        stepping.start()
        try:
            assert self._held.wait(timeout=30)
            assert self.simulation.state == SimulationState.RUNNING
            yield completed
        finally:
            self._hold.set()
            stepping.join(timeout=30)


@contextmanager
def _scene() -> Iterator[LocalContext]:
    """Open the scene, with a packed pose stored for /Stored.

    Yields:
        The context over it.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_SCENE)
    stage.create_prim_attribute("/Stored", "rigid-body:transforms", "float[]")
    context = make_local_context(stage.stage_id, Backend.OVSTAGE)
    try:
        _write_stored_column(
            context.stage_pointer,
            "/Stored",
            "rigid-body:transforms",
            np.array([[0, 6, 0, *_TURNED]], np.float32),
        )
        yield context
    finally:
        context.close()
        stage.close()


@contextmanager
def _host() -> Iterator[_Host]:
    """Open the scene and step it once.

    Yields:
        The host.
    """
    with _scene() as context, make_simulation(context.stage_id) as simulation:
        simulation.create()
        simulation.attach_participant("holder", position=1)
        host = _Host(context, simulation)
        worker = threading.Thread(
            target=host.drive, args=(simulation.bind_view(SimulationViewContext("holder", rate=_RATE)),)
        )
        worker.start()
        try:
            simulation.step(_TICK_NS)
            yield host
        finally:
            simulation.stop()
            worker.join(timeout=30)


class _SlowStart(PythonParticipant):
    """A Python participant whose initialization signals that it began, then waits until released."""

    def __init__(self) -> None:
        def task(_data: Any) -> Generator[None, None, None]:
            while True:
                yield

        super().__init__(task, rate=_RATE)
        self.began = threading.Event()
        self.release = threading.Event()

    def initialize(self, view: Any) -> None:
        """Signal, wait until released, then initialize.

        Args:
            view: Activation-scoped simulation view supplied by the runtime.
        """
        self.began.set()
        self.release.wait(timeout=30)
        super().initialize(view)


_PATHS = pytest.mark.parametrize("path", ["/Plain", "/Stored"], ids=["stage-matrix", "published-pose"])


@_PATHS
def test_a_whole_world_pose_that_no_engine_takes_is_input_at_the_runs_earliest_open_position(path: str) -> None:
    """Write a transform's whole pose during a run with no engine: the run plans it into the stage at its next open input.

    An activation held open keeps that position past the step after the last completed one, and a stored packed pose is
    written as that column.

    Args:
        path: The transform written.
    """
    with _host() as host:
        with host.held_run() as completed:
            host.context.write(path, "rigid-body:transforms", np.array([[1, 2, 3, 0, 0, 0, 1]], np.float32))
        host.simulation.step(_TICK_NS)
        values, times = host.context.read_with_timestamps(path, "rigid-body:transforms")
        np.testing.assert_allclose(values.numpy(), [[1, 2, 3, 0, 0, 0, 1]], atol=1e-6)
        assert times[0] > completed + 1


@_PATHS
def test_a_whole_world_pose_written_while_a_step_is_in_progress_is_planned_over_the_latest_published_state(
    path: str,
) -> None:
    """Write a transform's whole pose while a step that changed it is in progress: the run takes it at its next input.

    The step's input, sealed before the held activation, changed the transform, so the completed state before the step
    no longer holds the values the plan reads.

    Args:
        path: The transform written.
    """
    with _host() as host:
        step_time = host.simulation.current_time + _TICK_NS
        # While paused, the run's next input: the step the held run makes.
        host.context.write(path, "rigid-body:transforms", np.array([[1, 2, 3, 0, 0, 0, 1]], np.float32))
        pose = np.array([[4, 5, 6, *_TURNED]], np.float32)
        with host.held_run():
            host.context.write(path, "rigid-body:transforms", pose)
        host.simulation.step(_TICK_NS)
        values, times = host.context.read_with_timestamps(path, "rigid-body:transforms")
        np.testing.assert_allclose(values.numpy(), pose, atol=1e-6)
        assert times[0] > step_time


@pytest.mark.parametrize("batch", [False, True], ids=["alone", "in-a-batch"])
def test_a_whole_world_pose_written_while_a_step_is_in_progress_is_placed_under_the_parent_that_step_moved(
    batch: bool,
) -> None:
    """Write a child's whole pose while a step that moved its parent is in progress: it lands at the requested pose.

    Args:
        batch: Write the pose in a batch with a stage attribute, which plans it as its single write.
    """
    with _host() as host:
        # While paused, the run's next input: the step the held run makes.
        host.context.write("/Parent", "rigid-body:transforms", np.array([[3, 0, 0, *_TURNED]], np.float32))
        pose = np.array([[1, 2, 3, 0, 0, 0, 1]], np.float32)
        with host.held_run():
            if batch:
                host.context.write_batch(
                    [
                        (["/Parent/Child"], "rigid-body:transforms", pose),
                        (["/Other"], "custom:weight", np.array([[3.0]], np.float32)),
                    ]
                )
            else:
                host.context.write("/Parent/Child", "rigid-body:transforms", pose)
        host.simulation.step(_TICK_NS)
        values, _ = host.context.read_with_timestamps("/Parent/Child", "rigid-body:transforms")
        np.testing.assert_allclose(values.numpy(), pose, atol=1e-5)


@_PATHS
@pytest.mark.parametrize("pose", [[1, 2, 3], [0, 0, 0, 1]], ids=["position-only", "orientation-only"])
def test_a_partial_world_pose_is_refused_once_the_input_after_the_completed_state_is_sealed(
    path: str, pose: list[float]
) -> None:
    """Refuse a position or orientation alone during a run with no engine once an activation sealed its input position.

    It merges into the completed state, so it takes the position after it, which the held activation has sealed; a
    later position would restore the other component over input queued in between.

    Args:
        path: The transform written.
        pose: The pose written.
    """
    with _host() as host:
        before, _ = host.context.read_with_timestamps(path, "rigid-body:transforms")
        with host.held_run():
            with pytest.raises(StatusError) as refused:
                host.context.write(path, "rigid-body:transforms", np.array([pose], np.float32))
        assert refused.value.code == StatusCode.OUT_OF_RANGE, refused.value
        host.simulation.step(_TICK_NS)
        after, _ = host.context.read_with_timestamps(path, "rigid-body:transforms")
        np.testing.assert_allclose(after.numpy(), before.numpy(), atol=1e-6)


@_PATHS
def test_a_partial_world_pose_is_merged_at_the_input_after_the_completed_state_while_it_is_open(path: str) -> None:
    """Write a position alone during the first start, before any activation: the run merges it into the stored pose.

    Args:
        path: The transform written.
    """
    slow = _SlowStart()
    with _scene() as context, make_simulation(context.stage_id) as simulation:
        simulation.create()
        simulation.attach_participant("slow", slow, position=1)
        simulation.play()
        try:
            assert slow.began.wait(timeout=30)
            assert simulation.state == SimulationState.RUNNING
            context.write(path, "rigid-body:transforms", np.array([[1, 2, 3]], np.float32))
        finally:
            slow.release.set()
            simulation.pause()
        assert simulation.wait_until_paused(timeout_ns=30_000_000_000)
        # The run takes the input at its first step, which the pause can precede.
        simulation.step(_TICK_NS)
        values, _ = context.read_with_timestamps(path, "rigid-body:transforms")
        np.testing.assert_allclose(values.numpy(), [[1, 2, 3, *_TURNED]], atol=1e-6)
        simulation.stop()


def test_whole_world_poses_of_several_transforms_take_their_own_rows() -> None:
    """Write whole poses of two transforms in reverse scene order during a run with no engine: each takes its row."""
    poses = np.array([[1, 2, 3, 0, 0, 0, 1], [4, 5, 6, *_TURNED]], np.float32)
    with _host() as host:
        with host.held_run():
            host.context.write(["/Other", "/Plain"], "rigid-body:transforms", poses)
        host.simulation.step(_TICK_NS)
        values, _ = host.context.read_with_timestamps(["/Other", "/Plain"], "rigid-body:transforms")
        np.testing.assert_allclose(values.numpy(), poses, atol=1e-6)


def test_a_batch_of_world_poses_that_no_engine_takes_is_one_input_planned_as_their_single_writes() -> None:
    """Write a batch of whole poses during a run with no engine: the run takes them as one input, each planned alone.

    The matrix of /Plain and the stored packed pose of /Stored change at one publication time, as two single writes
    would change them at the run's earliest open input position.
    """
    poses = {
        "/Plain": np.array([[1, 2, 3, 0, 0, 0, 1]], np.float32),
        "/Stored": np.array([[4, 5, 6, *_TURNED]], np.float32),
        "/Other": np.array([[7, 8, 9, 0, 0, 0, 1]], np.float32),
    }
    with _host() as host:
        with host.held_run() as completed:
            host.context.write_batch(
                [
                    (["/Plain"], "rigid-body:transforms", poses["/Plain"]),
                    (["/Stored"], "rigid-body:transforms", poses["/Stored"]),
                    (["/Other"], "articulation:root-transforms", poses["/Other"]),
                ]
            )
        host.simulation.step(_TICK_NS)
        stamps = set()
        for path, pose in poses.items():
            values, times = host.context.read_with_timestamps(path, "rigid-body:transforms")
            np.testing.assert_allclose(values.numpy(), pose, atol=1e-6)
            stamps.add(times[0])
        matrix, matrix_times = host.context.read_with_timestamps("/Plain", "omni:xform")
        np.testing.assert_allclose(matrix.numpy().reshape(4, 4)[3, :3], [1, 2, 3], atol=1e-6)
        assert matrix.numpy().dtype == np.float64
        stamps.add(matrix_times[0])
        assert len(stamps) == 1 and min(stamps) > completed + 1, stamps


def test_a_world_pose_and_a_stage_attribute_in_one_batch_are_one_input() -> None:
    """Write a pose with a stage attribute during a run with no engine: both change at one publication time."""
    with _host() as host:
        with host.held_run():
            host.context.write_batch(
                [
                    (["/Other"], "custom:weight", np.array([[3.0]], np.float32)),
                    (["/Plain"], "rigid-body:transforms", np.array([[1, 2, 3, 0, 0, 0, 1]], np.float32)),
                ]
            )
        host.simulation.step(_TICK_NS)
        weight, weight_times = host.context.read_with_timestamps("/Other", "custom:weight")
        pose, pose_times = host.context.read_with_timestamps("/Plain", "rigid-body:transforms")
        assert weight.numpy().ravel().tolist() == [3.0]
        np.testing.assert_allclose(pose.numpy(), [[1, 2, 3, 0, 0, 0, 1]], atol=1e-6)
        assert list(weight_times) == list(pose_times)


def test_a_batch_with_a_partial_world_pose_is_refused_whole_once_its_input_is_sealed() -> None:
    """Refuse a sealed batch with a position alone during a run with no engine, as its single write is refused.

    The position after the completed state is sealed, and nothing of the batch applies: not its whole pose, nor its
    stage attribute.
    """
    with _host() as host:
        before, _ = host.context.read_with_timestamps("/Other", "rigid-body:transforms")
        with host.held_run():
            with pytest.raises(StatusError) as refused:
                host.context.write_batch(
                    [
                        (["/Other"], "rigid-body:transforms", np.array([[1, 2, 3, 0, 0, 0, 1]], np.float32)),
                        (["/Plain"], "rigid-body:transforms", np.array([[4, 5, 6]], np.float32)),
                        (["/Other"], "custom:weight", np.array([[3.0]], np.float32)),
                    ]
                )
        assert refused.value.code == StatusCode.OUT_OF_RANGE, refused.value
        host.simulation.step(_TICK_NS)
        after, _ = host.context.read_with_timestamps("/Other", "rigid-body:transforms")
        np.testing.assert_allclose(after.numpy(), before.numpy(), atol=1e-6)
        with pytest.raises(StatusError):
            host.context.read("/Other", "custom:weight")


@pytest.mark.parametrize("pose", [[4, 5, 6], [0, 0, 0, 1]], ids=["position-only", "orientation-only"])
def test_a_batch_with_a_partial_world_pose_is_one_input_after_the_completed_state_while_it_is_open(
    pose: list[float],
) -> None:
    """Write a batch with a whole pose and a partial one during the first start, before any activation.

    The run takes the batch at the position after the completed state, where the partial pose merges into the stored
    one.

    Args:
        pose: The partial pose of /Plain.
    """
    slow = _SlowStart()
    with _scene() as context, make_simulation(context.stage_id) as simulation:
        simulation.create()
        simulation.attach_participant("slow", slow, position=1)
        simulation.play()
        try:
            assert slow.began.wait(timeout=30)
            assert simulation.state == SimulationState.RUNNING
            context.write_batch(
                [
                    (["/Other"], "rigid-body:transforms", np.array([[1, 2, 3, 0, 0, 0, 1]], np.float32)),
                    (["/Plain"], "rigid-body:transforms", np.array([pose], np.float32)),
                ]
            )
        finally:
            slow.release.set()
            simulation.pause()
        assert simulation.wait_until_paused(timeout_ns=30_000_000_000)
        simulation.step(_TICK_NS)
        whole, whole_times = context.read_with_timestamps("/Other", "rigid-body:transforms")
        partial, partial_times = context.read_with_timestamps("/Plain", "rigid-body:transforms")
        np.testing.assert_allclose(whole.numpy(), [[1, 2, 3, 0, 0, 0, 1]], atol=1e-6)
        expected = [*pose, *_TURNED] if len(pose) == 3 else [0, 5, 0, *pose]
        np.testing.assert_allclose(partial.numpy(), [expected], atol=1e-6)
        assert list(whole_times) == list(partial_times)


@pytest.mark.parametrize(
    "moved",
    ["omni:xform", "omni:fabric:localMatrix", "omni:fabric:worldMatrix", "omni:fabric:resetXformStack"],
    ids=["local-matrix", "stored-local-matrix", "world-matrix", "stored-reset"],
)
def test_a_batch_that_poses_a_prim_another_column_moves_is_refused_during_a_run(moved: str) -> None:
    """Refuse a pose of /Plain in a batch with a column that moves it during a run with no engine, in either order.

    As at a time, the pose would be planned over the transform before the batch.

    Args:
        moved: The attribute of the column that moves /Plain.
    """
    matrix = np.eye(4)
    matrix[3, 0] = 10.0
    moving = (
        ["/Plain"],
        moved,
        np.array([[True]]) if moved.endswith("resetXformStack") else matrix.reshape(1, 16),
    )
    posing = (["/Plain"], "rigid-body:transforms", np.array([[1, 2, 3, 0, 0, 0, 1]], np.float32))
    with _host() as host:
        with host.held_run():
            for columns in ([moving, posing], [posing, moving]):
                with pytest.raises(StatusError) as refused:
                    host.context.write_batch(columns)
                assert refused.value.code == StatusCode.INVALID_ARGUMENT, refused.value
