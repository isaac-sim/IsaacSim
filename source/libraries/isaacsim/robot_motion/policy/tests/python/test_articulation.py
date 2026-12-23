# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Sparse robot command routing without scene assets."""

from __future__ import annotations

from collections.abc import Sequence

import numpy as np
import pytest
import warp as wp
from cuda_stall import calibrate_stall, prepare_cuda_stall, read_on_stream, stall_cuda_stream, write_on_stream
from isaacsim.robot_motion.motion_generation import (
    RobotSpec,
    RobotState,
    SpatialState,
)
from isaacsim.robot_motion.policy import ArticulationPolicyAdapter
from test_policy import _joint_state


class RecordingArticulation:
    """Supply live CPU state and record setters with sentinel targets."""

    def __init__(self) -> None:
        self.paths = ["/Robot"]
        self.dof_names = ("a", "b", "c")
        self.attributes = {
            "root-transforms": wp.array([[0, 0, 1, 0, 0, 0, 1]], dtype=wp.float32, device="cpu"),
            "root-velocities": wp.zeros((1, 6), dtype=wp.float32, device="cpu"),
            "dof-positions": wp.zeros((1, 3), dtype=wp.float32, device="cpu"),
            "dof-velocities": wp.zeros((1, 3), dtype=wp.float32, device="cpu"),
        }
        self.positions = np.array([11.0, 22.0, 33.0])
        self.velocities = np.array([44.0, 55.0, 66.0])
        self.efforts = np.array([77.0, 88.0, 99.0])
        self.writes = []
        self.batch_reads = []

    def get_context(self) -> RecordingArticulation:
        """Return this fixture's grouped data provider.

        Returns:
            The fixture providing the snapshots.
        """
        return self

    def read_batch(self, paths: Sequence[str], attributes: Sequence[str]) -> list[wp.array | np.ndarray]:
        """Return owned snapshots of the requested state fields.

        Args:
            paths: Selection containing the fixture's articulation.
            attributes: State fields to return in order.

        Returns:
            Independent arrays for the requested fields.
        """
        assert list(paths) == self.paths
        self.batch_reads.append(tuple(attributes))
        values = [self.attributes[name.removeprefix("articulation:")] for name in attributes]
        return [wp.clone(value) if isinstance(value, wp.array) else value.copy() for value in values]

    def set_dof_position_targets(self, values: wp.array, *, dof_indices: wp.array | None = None) -> None:
        """Record selected position writes while preserving other joints.

        Args:
            values: Position targets in selection order.
            dof_indices: Selected joints in articulation order, or None for all joints.
        """
        self._record_write("positions", values, dof_indices)

    def set_dof_velocity_targets(self, values: wp.array, *, dof_indices: wp.array | None = None) -> None:
        """Record selected velocity writes while preserving other joints.

        Args:
            values: Velocity targets in selection order.
            dof_indices: Selected joints in articulation order, or None for all joints.
        """
        self._record_write("velocities", values, dof_indices)

    def set_dof_efforts(self, values: wp.array, *, dof_indices: wp.array | None = None) -> None:
        """Record selected effort writes while preserving other joints.

        Args:
            values: Efforts in selection order.
            dof_indices: Selected joints in articulation order, or None for all joints.
        """
        self._record_write("efforts", values, dof_indices)

    def _record_write(self, field: str, values: wp.array, dof_indices: wp.array | None) -> None:
        """Apply either a full-row or indexed setter to the recording fixture.

        Args:
            field: Name of the target row to update.
            values: Targets in selection order.
            dof_indices: Selected joints, or None for the full row.
        """
        selection = None if dof_indices is None else tuple(dof_indices.numpy().tolist())
        getattr(self, field)[slice(None) if selection is None else list(selection)] = values.numpy()[0]
        self.writes.append((field, selection))


def command(
    values: list[list[float]],
    *,
    positions: tuple[int, ...] = (),
    velocities: tuple[int, ...] = (),
    efforts: tuple[int, ...] = (),
    device: str = "cpu",
) -> RobotState:
    """Create independently backed sparse commands in the articulation's joint order.

    Args:
        values: Dense position, velocity, and effort storage.
        positions: Joints carrying position commands.
        velocities: Joints carrying velocity commands.
        efforts: Joints carrying effort commands.
        device: Storage device, including CPU for rejection tests.

    Returns:
        Sparse command backed by independent storage.
    """
    return RobotState(
        robot_spec=RobotSpec(joint_space=["a", "b", "c"], site_space=["root"]),
        joints=_joint_state(
            ["a", "b", "c"],
            wp.array(values, dtype=wp.float32, device=device),
            position_indices=positions,
            velocity_indices=velocities,
            effort_indices=efforts,
        ),
    )


def test_implicit_first_apply_and_new_layout_preserve_unselected_joints() -> None:
    """Automatic preparation routes new buffers/layouts without filling passive joints."""
    robot = RecordingArticulation()
    adapter = ArticulationPolicyAdapter(robot)
    desired = adapter.robot_spec.joint_state(
        positions=(["a", "c"], wp.array([1, 3], dtype=wp.float32, device="cpu")),
        efforts=(["b"], wp.array([8], dtype=wp.float32, device="cpu")),
        as_robot_state=True,
    )
    adapter.apply(desired)
    np.testing.assert_allclose(robot.positions, [1, 22, 3])
    np.testing.assert_allclose(robot.velocities, [44, 55, 66])
    np.testing.assert_allclose(robot.efforts, [77, 8, 99])
    # Reusing a layout must use the new command's storage, not a cached old buffer.
    adapter.apply(
        adapter.robot_spec.joint_state(
            names=["a", "c"], positions=wp.array([10, 30], dtype=wp.float32, device="cpu"), as_robot_state=True
        )
    )
    np.testing.assert_allclose(robot.positions, [10, 22, 30])
    adapter.apply(
        adapter.robot_spec.joint_state(
            names=["b"], velocities=wp.array([0.5], dtype=wp.float32, device="cpu"), as_robot_state=True
        )
    )
    np.testing.assert_allclose(robot.velocities, [44, 0.5, 66])


@pytest.mark.parametrize("full", ["positions", "velocities", "efforts"])
def test_full_command_rows_use_existing_dense_setters(full: str) -> None:
    """Choose the full-width setter per field, without changing a sparse field's selection.

    Args:
        full: Command field that supplies targets for every joint.
    """
    robot = RecordingArticulation()
    fields = ("positions", "velocities", "efforts")
    selections = dict.fromkeys(fields, ())
    selections[full] = (0, 1, 2)
    sparse = fields[(fields.index(full) + 1) % len(fields)]
    selections[sparse] = (1,)
    adapter = ArticulationPolicyAdapter(robot)
    full_values = np.arange(1, 4, dtype=np.float32) + 3 * fields.index(full)
    sparse_values = [2 + 3 * fields.index(sparse)]
    desired = adapter.robot_spec.joint_state(
        **{
            full: wp.array(full_values, device="cpu"),
            sparse: (["b"], wp.array(sparse_values, dtype=wp.float32, device="cpu")),
        },
        as_robot_state=True,
    )
    adapter.apply(desired)
    expected = {full: None, sparse: (1,)}
    assert robot.writes == [(field, expected[field]) for field in fields if field in expected]
    for row, field in enumerate(fields):
        expected_values = np.arange(1, 4) * 11 + 33 * row
        indices = list(selections[field])
        expected_values[indices] = np.arange(1, 4)[indices] + 3 * row
        np.testing.assert_array_equal(getattr(robot, field), expected_values)


@pytest.mark.parametrize(
    "invalid",
    [
        "joint_order",
        "root",
        "no_joints",
        "noncontiguous",
        pytest.param("device", marks=pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")),
    ],
)
def test_invalid_command_does_not_write_physics(invalid: str) -> None:
    """Reject an incompatible command before any partial physics update.

    Args:
        invalid: Incompatible joint layout, storage, device, or unsupported root command.
    """
    robot = RecordingArticulation()
    adapter = ArticulationPolicyAdapter(robot)
    desired = command([[1, 2, 3], [4, 5, 6], [7, 8, 9]], positions=(0,), device="cpu")
    if invalid == "device":
        desired = command([[1, 2, 3], [4, 5, 6], [7, 8, 9]], positions=(0,), device="cuda:0")
    if invalid == "joint_order":
        desired = RobotState(
            robot_spec=RobotSpec(joint_space=["c", "b", "a"], site_space=["root"]),
            joints=_joint_state(["c", "b", "a"], desired.joints.data_array, position_indices=(0,)),
        )
    if invalid == "root":
        desired = RobotState(
            robot_spec=RobotSpec(joint_space=["a", "b", "c"], site_space=["root"]),
            joints=desired.joints,
            sites=SpatialState.from_name(
                ["root"], positions=(["root"], (wp.zeros(3, dtype=wp.float32, device="cpu")).reshape((1, -1)))
            ),
        )
    if invalid == "no_joints":
        desired = RobotState(robot_spec=adapter.robot_spec)
    if invalid == "noncontiguous":
        data = wp.zeros((3, 6), dtype=wp.float32, device="cpu")[:, ::2]
        desired = RobotState(
            robot_spec=adapter.robot_spec, joints=_joint_state(["a", "b", "c"], data, position_indices=(0,))
        )
    with pytest.raises(ValueError):
        adapter.apply(desired)
    assert not robot.writes


def test_read_returns_fresh_cpu_snapshots() -> None:
    """Each read copies state, so later physics updates do not change earlier snapshots."""
    robot = RecordingArticulation()
    adapter = ArticulationPolicyAdapter(robot)
    first = adapter.read()
    np.testing.assert_allclose(first.joints.positions.numpy(), [0, 0, 0])
    robot.attributes["dof-positions"].fill_(2)
    robot.attributes["root-transforms"].numpy()[0, 0] = 4
    second = adapter.read()
    expected_fields = (
        "articulation:root-transforms",
        "articulation:root-velocities",
        "articulation:dof-positions",
        "articulation:dof-velocities",
    )
    assert robot.batch_reads == [expected_fields, expected_fields]
    np.testing.assert_allclose(second.joints.positions.numpy(), [2, 2, 2])
    np.testing.assert_allclose(first.joints.positions.numpy(), [0, 0, 0])
    # The controller consumes the joint table itself, not the gathered positions cached above.
    np.testing.assert_allclose(first.joints.data_array.numpy()[0], [0, 0, 0])
    np.testing.assert_allclose(second.joints.data_array.numpy()[0], [2, 2, 2])
    assert first.sites.position_data.reshape((-1,)).numpy()[0] == 0
    assert second.sites.position_data.reshape((-1,)).numpy()[0] == 4
    first.sites.position_data.reshape((-1,)).fill_(-1)
    first.joints.valid_array.fill_(False)
    np.testing.assert_array_equal(second.sites.position_data.reshape((-1,)).numpy(), [4, 0, 1])
    np.testing.assert_array_equal(second.joints.valid_array.numpy(), [[True] * 3, [True] * 3, [False] * 3])


class DLPackArticulation(RecordingArticulation):
    """Return state as DLPack producers that are not Warp arrays.

    Args:
        dtype: NumPy element type exported through DLPack.
    """

    def __init__(self, dtype: type = np.float32) -> None:
        super().__init__()
        self.attributes = {
            "root-transforms": np.array([[1, 2, 3, 0, 0, 2**-0.5, 2**-0.5]], dtype),
            "root-velocities": np.array([[4, 5, 6, 7, 8, 9]], dtype),
            "dof-positions": np.array([[0.1, 0.2, 0.3]], dtype),
            "dof-velocities": np.array([[1.0, 2.0, 3.0]], dtype),
        }


def test_read_accepts_cpu_dlpack_producers() -> None:
    """Non-Warp CPU float32 snapshots retain their field order through DLPack."""
    state = ArticulationPolicyAdapter(DLPackArticulation()).read()
    np.testing.assert_allclose(state.sites.position_data.reshape((-1,)).numpy(), [1, 2, 3])
    np.testing.assert_allclose(state.sites.orientation_data.reshape((-1,)).numpy(), [0, 0, 2**-0.5, 2**-0.5], rtol=1e-6)
    np.testing.assert_allclose(state.sites.linear_velocity_data.reshape((-1,)).numpy(), [4, 5, 6])
    np.testing.assert_allclose(state.sites.angular_velocity_data.reshape((-1,)).numpy(), [7, 8, 9])
    np.testing.assert_allclose(state.joints.positions.numpy(), [0.1, 0.2, 0.3], rtol=1e-6)
    np.testing.assert_allclose(state.joints.velocities.numpy(), [1, 2, 3])
    with pytest.raises(RuntimeError, match=r"root-transforms must be float32 .* returned float64 with shape \(1, 7\)"):
        ArticulationPolicyAdapter(DLPackArticulation(np.float64)).read()


def test_read_rejects_incorrect_batch_layout() -> None:
    """Reject joint arrays that do not match the articulation's joint count."""
    robot = RecordingArticulation()
    robot.attributes["dof-velocities"] = wp.zeros((1, 2), dtype=wp.float32, device="cpu")
    with pytest.raises(
        RuntimeError, match=r"dof-velocities must be float32 with shape \(1, 3\) on cpu.* with shape \(1, 2\) on cpu"
    ):
        ArticulationPolicyAdapter(robot).read()


def _borrowed_cuda_articulation(monkeypatch: pytest.MonkeyPatch) -> DLPackArticulation:
    """Supply CUDA state that the adapter borrows, as a live context's read leases do.

    Args:
        monkeypatch: Replaces the fixture's copying read with a borrowing one.

    Returns:
        Fixture whose ``attributes`` are the buffers every read returns.
    """
    robot = DLPackArticulation()
    robot.attributes = {name: wp.array(value, device="cuda:0") for name, value in robot.attributes.items()}

    def borrow(paths: Sequence[str], attributes: Sequence[str]) -> list[wp.array]:
        assert list(paths) == robot.paths
        return [robot.attributes[name.removeprefix("articulation:")] for name in attributes]

    monkeypatch.setattr(robot, "read_batch", borrow)
    return robot


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
def test_cuda_snapshot_and_sparse_position_targets(monkeypatch: pytest.MonkeyPatch) -> None:
    """Copy actual borrowed CUDA state and route sparse targets without commanding passive joints."""
    robot = _borrowed_cuda_articulation(monkeypatch)
    adapter = ArticulationPolicyAdapter(robot, device="cuda:0")
    snapshot = adapter.read()
    robot.attributes["dof-positions"].fill_(2.0)
    robot.attributes["root-transforms"].fill_(3.0)
    assert snapshot.sites.position_data.device.is_cuda
    assert snapshot.joints.positions.device.is_cuda
    np.testing.assert_allclose(snapshot.sites.position_data.numpy(), [[1, 2, 3]])
    np.testing.assert_allclose(snapshot.joints.positions.numpy(), [0.1, 0.2, 0.3])

    values = [[0.4, 0.5, 0.6], [0.0] * 3, [0.0] * 3]
    sparse = command(values, positions=(0, 2), device="cuda:0")
    assert sparse.joints.positions.device.is_cuda
    adapter.apply(sparse)
    assert robot.writes == [("positions", (0, 2))]
    np.testing.assert_allclose(robot.positions, [0.4, 22, 0.6])
    rejected = command(values, positions=(0,), velocities=(2,), device="cuda:0")
    with pytest.raises(ValueError, match="position targets only"):
        adapter.apply(rejected)
    assert robot.writes == [("positions", (0, 2))]


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
def test_cuda_read_reports_a_state_device_that_differs_from_the_adapter(monkeypatch: pytest.MonkeyPatch) -> None:
    """Name both devices when the adapter is created on a device other than the physics tensors'."""
    with pytest.raises(RuntimeError, match=r"root-transforms must be float32 .* on cpu, .* on cuda:0"):
        ArticulationPolicyAdapter(_borrowed_cuda_articulation(monkeypatch)).read()
    with pytest.raises(RuntimeError, match=r"root-transforms must be float32 .* on cuda:0, .* on cpu"):
        ArticulationPolicyAdapter(RecordingArticulation(), device="cuda:0").read()


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
def test_cuda_read_returns_fresh_snapshots(monkeypatch: pytest.MonkeyPatch) -> None:
    """Each CUDA read owns its joint table, so a later read does not change an earlier snapshot."""
    robot = _borrowed_cuda_articulation(monkeypatch)
    adapter = ArticulationPolicyAdapter(robot, device="cuda:0")
    first = adapter.read()
    robot.attributes["dof-positions"].fill_(2)
    second = adapter.read()
    np.testing.assert_allclose(first.joints.data_array.numpy()[0], [0.1, 0.2, 0.3])
    np.testing.assert_allclose(second.joints.data_array.numpy()[0], [2, 2, 2])


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
def test_cuda_read_completes_before_the_borrowed_state_is_reused(monkeypatch: pytest.MonkeyPatch) -> None:
    """Finish the snapshot copies inside ``read``, because the context reuses its buffers afterwards."""
    robot = _borrowed_cuda_articulation(monkeypatch)
    adapter = ArticulationPolicyAdapter(robot, device="cuda:0")
    adapter.read()
    context_stream = wp.Stream("cuda:0")
    reused = {
        name: wp.full(value.shape, 9.0, dtype=wp.float32, device="cuda:0") for name, value in robot.attributes.items()
    }
    scratch = prepare_cuda_stall("cuda:0")
    # A read that did not wait would return at once, so no other work has to finish beside the stall.
    cycles = calibrate_stall(lambda: None, scratch)
    # The snapshot copies queue behind unfinished work on the caller's stream.
    stall = stall_cuda_stream(cycles, scratch)
    snapshot = adapter.read()
    # The stall has ended only if the read waited for the caller's stream, and with it for the copies
    # queued behind the stall.
    assert stall.is_complete
    # The context owns its buffers again and writes them outside the caller's stream order.
    for name, buffer in robot.attributes.items():
        write_on_stream(buffer, reused[name], context_stream)
    np.testing.assert_allclose(snapshot.joints.positions.numpy(), [0.1, 0.2, 0.3])
    np.testing.assert_allclose(snapshot.joints.velocities.numpy(), [1, 2, 3])
    np.testing.assert_allclose(snapshot.sites.position_data.numpy(), [[1, 2, 3]])


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
def test_cuda_apply_hands_the_setter_completed_targets(monkeypatch: pytest.MonkeyPatch) -> None:
    """Finish queued command writes before the setter reads outside the caller's stream order."""
    robot = _borrowed_cuda_articulation(monkeypatch)
    consumer = wp.Stream("cuda:0")
    stalls, ended, received = [], [], []

    def consume(values: wp.array, *, dof_indices: wp.array | None = None) -> None:
        # The Client reads the buffer on its own stream, without waiting for the caller's, so the caller's
        # work must be over when the adapter hands the buffer to it.
        ended.extend(stall.is_complete for stall in stalls)
        received.append(read_on_stream(values, consumer))

    monkeypatch.setattr(robot, "set_dof_position_targets", consume)
    adapter = ArticulationPolicyAdapter(robot, device="cuda:0")
    source = wp.array([[0.4, 0.5, 0.6], [0.0] * 3, [0.0] * 3], dtype=wp.float32, device="cuda:0")
    data = wp.zeros_like(source)
    adapter.apply(command([[0.0] * 3] * 3, positions=(0, 1, 2), device="cuda:0"))
    scratch = prepare_cuda_stall("cuda:0")
    # An apply that did not wait would call the setter at once, so no other work has to finish beside the stall.
    cycles = calibrate_stall(lambda: None, scratch)
    received.clear()
    # The policy's write of the command queues behind unfinished work on the caller's stream.
    stalls.append(stall_cuda_stream(cycles, scratch))
    wp.copy(data, source)
    adapter.apply(
        RobotState(
            robot_spec=adapter.robot_spec, joints=_joint_state(["a", "b", "c"], data, position_indices=(0, 1, 2))
        )
    )
    assert ended == [True]
    np.testing.assert_allclose(received, [[[0.4, 0.5, 0.6]]])


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
def test_cuda_sparse_apply_synchronizes_after_the_gather_and_before_the_setter(monkeypatch: pytest.MonkeyPatch) -> None:
    """Pin the call order of a sparse write, which a stalled stream does not expose.

    With the synchronization removed, a consumer on another stream still reads a finished gather,
    so the stall-based test above cannot fail for a subset of joints.
    """
    events = []
    robot = _borrowed_cuda_articulation(monkeypatch)
    monkeypatch.setattr(robot, "set_dof_position_targets", lambda values, *, dof_indices=None: events.append("setter"))
    adapter = ArticulationPolicyAdapter(robot, device="cuda:0")
    desired = command([[0.4, 0.5, 0.6], [0.0] * 3, [0.0] * 3], positions=(0, 2), device="cuda:0")
    joint_state = type(desired.joints)
    gather = joint_state.positions.fget
    monkeypatch.setattr(joint_state, "positions", property(lambda self: (events.append("gather"), gather(self))[1]))
    synchronize = wp.synchronize_stream
    monkeypatch.setattr(wp, "synchronize_stream", lambda stream: (events.append("synchronize"), synchronize(stream))[1])
    adapter.apply(desired)
    assert events == ["gather", "synchronize", "setter"]
