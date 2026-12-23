# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test the reusable multi-articulation policy I/O contract."""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import warp as wp
from cuda_stall import calibrate_stall, prepare_cuda_stall, read_on_stream, stall_cuda_stream, write_on_stream
from isaacsim.robot_motion.motion_generation import JointState, RobotSpec, RobotState
from isaacsim.robot_motion.policy import ArticulationPolicyAdapter, BatchedArticulationPolicyAdapter
from isaacsim.robot_motion.policy.impl import articulation

_PATHS = ("/World/B", "/World/A")
_NAMES = ("left", "right")
_FIELDS = (
    "articulation:root-transforms",
    "articulation:root-velocities",
    "articulation:dof-positions",
    "articulation:dof-velocities",
)


@pytest.fixture(
    params=["cpu", pytest.param("cuda:0", marks=pytest.mark.skipif(not wp.is_cuda_available(), reason="requires CUDA"))]
)
def batch(request: pytest.FixtureRequest, monkeypatch: pytest.MonkeyPatch) -> SimpleNamespace:
    """Prepare distinct borrowed rows and record the batched Client boundary."""
    device = request.param
    fields = [
        wp.array([[1, 2, 3, 0, 0, 0, 1], [4, 5, 6, 0, 0, 0, 1]], dtype=wp.float32, device=device),
        wp.array([[7, 8, 9, 1, 2, 3], [10, 11, 12, 4, 5, 6]], dtype=wp.float32, device=device),
        wp.array([[0.25, 0.5], [0.75, 1.0]], dtype=wp.float32, device=device),
        wp.array([[1.25, 1.5], [1.75, 2.0]], dtype=wp.float32, device=device),
    ]
    context = SimpleNamespace(read_batch=Mock(return_value=fields))
    setter = Mock()
    view = SimpleNamespace(paths=_PATHS, dof_names=_NAMES, set_dof_position_targets=setter, get_context=lambda: context)
    build_view = Mock(return_value=view)
    monkeypatch.setattr(articulation, "Articulation", build_view)
    robots = [SimpleNamespace(paths=[path], dof_names=_NAMES, get_context=lambda: context) for path in _PATHS]
    adapter = BatchedArticulationPolicyAdapter(robots, device=device)
    build_view.assert_called_once_with(context, _PATHS)
    return SimpleNamespace(
        adapter=adapter, context=context, fields=fields, setter=setter, robots=robots, view=view, device=device
    )


def test_batch_read_is_ordered_and_does_not_alias_live_buffers(batch: SimpleNamespace) -> None:
    """Use one grouped read and keep snapshots valid after borrowed inputs and a row mask change."""
    first, second = batch.adapter.read()
    batch.context.read_batch.assert_called_once_with(_PATHS, _FIELDS)
    assert str(first.joints.data_array.device) == str(second.sites.position_data.device) == batch.device
    batch.fields[0].fill_(-1)
    batch.fields[2].fill_(-1)
    first.joints.valid_array.zero_()
    np.testing.assert_array_equal(
        [first.sites.position_data.numpy()[0], second.sites.position_data.numpy()[0]], [[1, 2, 3], [4, 5, 6]]
    )
    np.testing.assert_array_equal(
        [first.joints.data_array.numpy(), second.joints.data_array.numpy()],
        [[[0.25, 0.5], [1.25, 1.5], [0, 0]], [[0.75, 1.0], [1.75, 2.0], [0, 0]]],
    )
    expected = [[True, True], [True, True], [False, False]]
    np.testing.assert_array_equal(second.joints.valid_array.numpy(), expected)
    for state in batch.adapter.read():
        np.testing.assert_array_equal(state.joints.valid_array.numpy(), expected)
    np.testing.assert_array_equal(first.sites.position_data.numpy(), [[1, 2, 3]])
    # The later read saw the changed inputs; the earlier snapshots keep their own joint tables.
    np.testing.assert_array_equal(
        [first.joints.data_array.numpy(), second.joints.data_array.numpy()],
        [[[0.25, 0.5], [1.25, 1.5], [0, 0]], [[0.75, 1.0], [1.75, 2.0], [0, 0]]],
    )


def test_batch_rejects_mismatched_state_shape(batch: SimpleNamespace) -> None:
    """Reject a table missing one row at the field that violated the contract."""
    batch.fields[2] = batch.fields[2][:1]
    with pytest.raises(RuntimeError, match="dof-positions"):
        batch.adapter.read()


@pytest.mark.parametrize(
    ("variant", "message"),
    [
        ("empty", "at least one"),
        ("layout", "same nonempty joint layout"),
        ("multiple", "must be a single articulation"),
        ("duplicate", "distinct articulation"),
        ("duplicate-joint", "unique joint names"),
        ("stage", "articulations of one stage"),
        ("order", "keep the requested articulation order"),
    ],
)
def test_batch_rejects_ambiguous_articulations(batch: SimpleNamespace, variant: str, message: str) -> None:
    """Reject configurations whose row or joint identity cannot be used for target writes."""
    if variant == "empty":
        batch.robots.clear()
    elif variant == "layout":
        batch.robots[1].dof_names = _NAMES[::-1]
    elif variant == "multiple":
        batch.robots[1].paths = list(_PATHS)
    elif variant == "stage":
        # Two stages can hold a robot at the same path; the first context would serve the wrong one.
        batch.robots[0].get_context = lambda: SimpleNamespace(stage_id=11)
        batch.robots[1].get_context = lambda: SimpleNamespace(stage_id=12)
    elif variant == "duplicate":
        batch.robots[1].paths = batch.robots[0].paths
    elif variant == "duplicate-joint":
        for robot in (*batch.robots, batch.view):
            robot.dof_names = ("left", "left")
    else:
        batch.view.paths = _PATHS[::-1]
    with pytest.raises(ValueError, match=message):
        BatchedArticulationPolicyAdapter(batch.robots, device=batch.device)
    if variant == "duplicate-joint":
        with pytest.raises(ValueError, match=message):
            ArticulationPolicyAdapter(batch.robots[0], device=batch.device)


def test_batch_accepts_separate_handles_and_uses_the_first_context(
    batch: SimpleNamespace, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Group robots whose articulations hold different context handles to one simulation."""
    build_view = Mock(return_value=batch.view)
    monkeypatch.setattr(articulation, "Articulation", build_view)
    # Every context handle is a distinct object, as each ``make_physics_context()`` call returns. A
    # physics context reports no stage; handles that report one must agree.
    batch.context.stage_id = 7
    other = SimpleNamespace(read_batch=Mock(side_effect=AssertionError("unused")))
    batch.robots[1].get_context = lambda: other
    batch.robots.append(
        SimpleNamespace(paths=["/World/C"], dof_names=_NAMES, get_context=lambda: SimpleNamespace(stage_id=7))
    )
    batch.view.paths = (*_PATHS, "/World/C")
    adapter = BatchedArticulationPolicyAdapter(batch.robots, device=batch.device)
    build_view.assert_called_once_with(batch.context, (*_PATHS, "/World/C"))
    assert adapter.joint_names == _NAMES


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires CUDA")
def test_cuda_batch_reports_a_state_device_that_differs_from_the_adapter(monkeypatch: pytest.MonkeyPatch) -> None:
    """Name both devices when the adapter is created on a device other than the physics tensors'."""
    context = SimpleNamespace(read_batch=Mock(return_value=[wp.zeros((2, 7), dtype=wp.float32, device="cpu")] * 4))
    view = SimpleNamespace(paths=_PATHS, dof_names=_NAMES, get_context=lambda: context)
    monkeypatch.setattr(articulation, "Articulation", Mock(return_value=view))
    robots = [SimpleNamespace(paths=[path], dof_names=_NAMES, get_context=lambda: context) for path in _PATHS]
    with pytest.raises(RuntimeError, match=r"root-transforms must be float32 .* on cuda:0, .* on cpu"):
        BatchedArticulationPolicyAdapter(robots, device="cuda:0").read()


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires CUDA")
@pytest.mark.parametrize("batch", ["cuda:0"], indirect=True)
def test_cuda_batch_read_completes_before_the_borrowed_state_is_reused(batch: SimpleNamespace) -> None:
    """Finish the snapshot copies inside ``read``, because the context reuses its tables afterwards."""
    batch.adapter.read()
    context_stream = wp.Stream(batch.device)
    reused = [wp.full(field.shape, -1.0, dtype=wp.float32, device=batch.device) for field in batch.fields]
    scratch = prepare_cuda_stall(batch.device)
    # A read that did not wait would return at once, so no other work has to finish beside the stall.
    cycles = calibrate_stall(lambda: None, scratch)
    # The snapshot copies queue behind unfinished work on the caller's stream.
    stall = stall_cuda_stream(cycles, scratch)
    first, second = batch.adapter.read()
    # The stall has ended only if the read waited for the caller's stream, and with it for the copies
    # queued behind the stall.
    assert stall.is_complete
    # The context owns its tables again and writes them outside the caller's stream order.
    for table, values in zip(batch.fields, reused, strict=True):
        write_on_stream(table, values, context_stream)
    np.testing.assert_array_equal(
        [first.sites.position_data.numpy()[0], second.sites.position_data.numpy()[0]], [[1, 2, 3], [4, 5, 6]]
    )
    np.testing.assert_array_equal(
        [first.joints.data_array.numpy(), second.joints.data_array.numpy()],
        [[[0.25, 0.5], [1.25, 1.5], [0, 0]], [[0.75, 1.0], [1.75, 2.0], [0, 0]]],
    )


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires CUDA")
@pytest.mark.parametrize("batch", ["cuda:0"], indirect=True)
def test_cuda_batch_apply_hands_the_setter_completed_targets(batch: SimpleNamespace) -> None:
    """Finish queued command writes and the table assembly before the setter reads on its own stream."""
    consumer = wp.Stream(batch.device)
    stalls, ended, received = [], [], []

    def consume(values: wp.array) -> None:
        # The Client reads the table on its own stream, without waiting for the caller's, so the caller's
        # work must be over when the adapter hands the table to it.
        ended.extend(stall.is_complete for stall in stalls)
        received.append(read_on_stream(values, consumer))

    batch.view.set_dof_position_targets = consume
    mask = wp.array([[True, True], [False, False], [False, False]], dtype=wp.bool, device="cpu")
    sources = [
        wp.array([[first, first + 1], [0, 0], [0, 0]], dtype=wp.float32, device=batch.device) for first in (11, 21)
    ]
    data = [wp.zeros_like(source) for source in sources]
    commands = [
        RobotState(robot_spec=batch.adapter.robot_spec, joints=JointState(list(_NAMES), values, mask))
        for values in data
    ]
    batch.adapter.apply(commands)
    scratch = prepare_cuda_stall(batch.device)
    # An apply that did not wait would call the setter at once, so no other work has to finish beside the stall.
    cycles = calibrate_stall(lambda: None, scratch)
    received.clear()
    # The policies' writes of the commands queue behind unfinished work on the caller's stream.
    stalls.append(stall_cuda_stream(cycles, scratch))
    for values, source in zip(data, sources, strict=True):
        wp.copy(values, source)
    batch.adapter.apply(commands)
    assert ended == [True]
    np.testing.assert_array_equal(received, [[[11, 12], [21, 22]]])


def test_batch_validates_every_command_before_one_target_write(batch: SimpleNamespace) -> None:
    """Reject sparse or mismatched rows without any setter and submit valid rows together."""

    def target(
        first: float, *, names: tuple[str, str] = _NAMES, complete: bool = True, device: str | None = None
    ) -> RobotState:
        data = wp.array([[first, first + 1], [0, 0], [0, 0]], dtype=wp.float32, device=device or batch.device)
        mask = wp.array([[True, complete], [False, False], [False, False]], dtype=wp.bool, device="cpu")
        spec = RobotSpec(joint_space=list(names), site_space=["root"])
        return RobotState(robot_spec=spec, joints=JointState(list(names), data, mask))

    first = target(11.0)
    with pytest.raises(ValueError, match="one command per articulation"):
        batch.adapter.apply([first])
    with pytest.raises(ValueError, match="needs a command"):
        batch.adapter.apply([first, None])
    with pytest.raises(ValueError, match="joint space"):
        batch.adapter.apply([first, target(21.0, names=_NAMES[::-1])])
    with pytest.raises(ValueError, match="complete position-only"):
        batch.adapter.apply([first, target(21.0, complete=False)])
    invalid = target(21.0, complete=False)
    invalid.joints.position_names.append("right")
    with pytest.raises(ValueError, match="complete position-only"):
        batch.adapter.apply([first, invalid])
    invalid = target(21.0)
    invalid.joints.valid_array[0].zero_()
    with pytest.raises(ValueError, match="complete position-only"):
        batch.adapter.apply([first, invalid])
    other = "cpu" if wp.get_device(batch.device).is_cuda else "cuda:0"
    if wp.is_cuda_available():
        with pytest.raises(ValueError, match="configured device"):
            batch.adapter.apply([first, target(21.0, device=other)])
    batch.setter.assert_not_called()
    batch.adapter.apply([first, target(21.0)])
    batch.setter.assert_called_once()
    np.testing.assert_array_equal(batch.setter.call_args.args[0].numpy(), [[11, 12], [21, 22]])
