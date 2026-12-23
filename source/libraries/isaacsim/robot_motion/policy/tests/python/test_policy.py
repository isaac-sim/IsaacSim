# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Device-policy behavioral regressions independent of a robot asset or inference provider."""

from __future__ import annotations

import hashlib
import subprocess
import sys
from contextlib import closing
from pathlib import Path

import numpy as np
import pytest
import warp as wp
from cuda_stall import calibrate_stall, prepare_cuda_stall, stall_cuda_stream
from isaacsim.robot_motion.motion_generation import (
    JointState,
    RobotSpec,
    RobotState,
    SpatialState,
)
from isaacsim.robot_motion.policy import (
    IsaacLabPolicyController,
    PolicyArtifact,
    PolicyBinding,
    Term,
    bind_policy,
    load_policy_model,
)
from isaacsim.robot_motion.policy.impl import kernels


def _joint_state(names, data, *, position_indices=(), velocity_indices=(), effort_indices=()):
    valid = np.zeros(data.shape, dtype=bool)
    for row, indices in enumerate((position_indices, velocity_indices, effort_indices)):
        valid[row, list(indices)] = True
    return JointState(names, data, wp.array(valid, dtype=wp.bool, device="cpu"))


class Model:
    """Return prepared device actions and count lifecycle calls.

    Args:
        values: Fixed action values uploaded during test preparation.
        device: Device that owns the result.
    """

    def __init__(self, values: list[float], device: str = "cpu") -> None:
        self.action = wp.array([values], dtype=wp.float32, device=device)
        self.calls = 0
        self.resets = 0
        self.closed = 0

    def __call__(self, observation: wp.array) -> wp.array:
        """Return the fixed device action.

        Args:
            observation: Borrowed float32 observations with shape (1, O).

        Returns:
            Borrowed float32 action buffer with shape (1, A).
        """
        self.calls += 1
        return self.action

    def reset(self) -> None:
        """Count resets."""
        self.resets += 1

    def close(self) -> None:
        """Count releases."""
        self.closed += 1


DEFAULT_SPEC = RobotSpec(joint_space=["a", "b", "c"], site_space=["root"])


@pytest.fixture
def measured_robot() -> RobotState:
    """Provide an independent measured state for each policy test."""
    return _measured_state()


def _measured_state() -> RobotState:
    """Provide an independent measured state for each policy test."""
    return DEFAULT_SPEC.state(
        joints=DEFAULT_SPEC.joint_state(
            positions=wp.array([1, 2, 3], dtype=wp.float32, device="cpu"),
            velocities=wp.array([4, 5, 6], dtype=wp.float32, device="cpu"),
        ),
        sites=DEFAULT_SPEC.spatial_state(
            orientations=wp.array([[0, 0, 0, 1]], dtype=wp.float32, device="cpu"),
            linear_velocities=wp.array([[1, 2, 3]], dtype=wp.float32, device="cpu"),
            angular_velocities=wp.array([[4, 5, 6]], dtype=wp.float32, device="cpu"),
        ),
    )


def test_import_without_inference_or_kit() -> None:
    """Import the facade without the optional collector, inference providers, or Kit."""
    program = """
import importlib.abc, sys
sys.modules['ovperf_collector'] = None
class Block(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, *args):
        if (fullname.split('.')[0] in {'onnx', 'torch', 'onnxruntime', 'warp_nn', 'newton', 'omni', 'carb'}
                or fullname.startswith(('isaacsim.application', 'isaacsim.viewer', 'isaacsim.rendering', 'isaacsim.viewports',
                                        'isaacsim.physics.manager', 'isaacsim.physics_engines'))):
            raise AssertionError('Forbidden eager import: ' + fullname)
sys.meta_path.insert(0, Block())
from isaacsim.robot_motion.policy import ArticulationPolicyAdapter, IsaacLabPolicyController, PolicyArtifact
"""
    subprocess.run([sys.executable, "-c", program], check=True)


@pytest.mark.parametrize(
    "semantic,position,velocity",
    [
        ("joint_pos", (0,), (0, 1, 2)),
        ("joint_vel", (0, 1, 2), (0,)),
    ],
)
def test_observations_require_selected_measurements(
    measured_robot: RobotState, semantic: str, position: tuple, velocity: tuple
) -> None:
    """A dense buffer with absent referenced measurements cannot be evaluated.

    Args:
        measured_robot: Current CPU joint and root measurements.
        semantic: Joint observation under test.
        position: Valid measured position indices.
        velocity: Valid measured velocity indices.
    """
    interface = bind_policy(
        PolicyBinding((Term(semantic, 1, ("b",)),), (Term("joint_position", 1, ("b",)),)),
        robot_joint_space=("a", "b", "c"),
    )
    controller = IsaacLabPolicyController(Model([0.0]), interface, robot_spec=DEFAULT_SPEC)
    partial = DEFAULT_SPEC.state(
        joints=DEFAULT_SPEC.joint_state(
            positions=(
                [DEFAULT_SPEC.joint_space[i] for i in position],
                wp.ones(len(position), dtype=wp.float32, device="cpu"),
            ),
            velocities=(
                [DEFAULT_SPEC.joint_space[i] for i in velocity],
                wp.ones(len(velocity), dtype=wp.float32, device="cpu"),
            ),
        ),
        sites=measured_robot.sites,
    )
    try:
        assert controller.forward(estimated_state=partial, setpoint_state=None, t=0.0) is None
    finally:
        controller.close()


def test_verified_artifact_bytes(tmp_path: Path) -> None:
    """Reject changed bytes, unsupported formats, and remote paths.

    Args:
        tmp_path: Isolated temporary directory supplied by pytest.
    """
    model = tmp_path / "policy.onnx"
    model.write_bytes(b"verified bytes")
    artifact = PolicyArtifact.from_files(
        str(model), "env.yaml", "io.yaml", model_sha256=hashlib.sha256(b"verified bytes").hexdigest()
    )
    assert artifact.read_model() == b"verified bytes"
    model.write_bytes(b"changed")
    with pytest.raises(ValueError, match="SHA-256"):
        artifact.read_model()
    with pytest.raises(ValueError, match="Unsupported"):
        PolicyArtifact.from_files("policy.unknown", "env.yaml", "io.yaml")
    with pytest.raises(ValueError, match="local"):
        PolicyArtifact.from_files("https://example.com/policy.onnx", "env.yaml", "io.yaml")


def test_history_sparse_action_previous_and_reset(measured_robot: RobotState) -> None:
    """Preserve exported ordering, history, raw actions, and reset semantics."""
    interface = bind_policy(
        PolicyBinding(
            (Term("joint_pos_rel", 2, ("c", "a"), (0.5, 0.25), 2.0, (-1, 1), 2), Term("last_action", 2)),
            (Term("joint_position", 2, ("c", "a"), (0.5, -0.5), 0.25),),
        ),
        robot_joint_space=["a", "b", "c"],
    )
    model = Model([2, -1])
    controller = IsaacLabPolicyController(model, interface, robot_spec=DEFAULT_SPEC)
    robot = measured_robot
    assert controller.reset(t=0.0)
    output = controller.forward(estimated_state=robot, t=0.0)
    np.testing.assert_allclose(controller.observation.numpy(), [[2, 1.5, 2, 1.5, 0, 0]])
    assert output.joints.position_names == ["a", "c"]
    np.testing.assert_allclose(output.joints.positions.numpy(), [-0.75, 1])

    history_before = controller.observation.numpy().copy()
    incomplete = RobotState(robot_spec=DEFAULT_SPEC, sites=robot.sites)
    assert controller.forward(estimated_state=incomplete, t=0.01) is None
    assert model.calls == 1
    np.testing.assert_array_equal(controller.observation.numpy(), history_before)

    robot.joints.data_array.fill_(0)
    assert controller.forward(estimated_state=robot, t=0.02) is not None
    np.testing.assert_allclose(controller.observation.numpy(), [[2, 1.5, -1, -0.5, 2, -1]])
    controller.reset(t=0.0)
    controller.forward(estimated_state=robot, t=0.0)
    np.testing.assert_allclose(controller.observation.numpy(), [[-1, -0.5, -1, -0.5, 0, 0]])
    assert model.calls == 3 and model.resets == 2
    controller.close()
    controller.close()
    assert model.closed == 1


def test_single_frame_observations_skip_history_and_preserve_feedback(
    measured_robot: RobotState, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Use the current sample directly when none of the observation terms need previous frames."""
    interface = bind_policy(
        PolicyBinding(
            (Term("joint_pos_rel", 2, ("c", "a"), (0.5, 0.25), 2.0, (-1, 1)), Term("last_action", 2)),
            (Term("joint_position", 2, ("c", "a"), scale=0.25),),
        ),
        robot_joint_space=("a", "b", "c"),
    )
    model = Model([2, -1])
    robot = measured_robot
    launch = wp.launch

    def without_history(kernel: wp.Kernel, *args: object, **kwargs: object) -> None:
        assert kernel is not kernels._append_history, "Single-frame observations must not launch history packing."
        launch(kernel, *args, **kwargs)

    with closing(IsaacLabPolicyController(model, interface, robot_spec=DEFAULT_SPEC)) as controller:
        monkeypatch.setattr(wp, "launch", without_history)
        assert controller.reset(estimated_state=robot, t=0)
        controller.forward(estimated_state=robot, t=0)
        np.testing.assert_array_equal(controller.observation.numpy(), [[2, 1.5, 0, 0]])
        robot.joints.data_array.zero_()
        controller.forward(estimated_state=robot, t=0.02)
        np.testing.assert_array_equal(controller.observation.numpy(), [[-1, -0.5, 2, -1]])
        assert controller.reset(estimated_state=robot, t=0)
        controller.forward(estimated_state=robot, t=0)
        np.testing.assert_array_equal(controller.observation.numpy(), [[-1, -0.5, 0, 0]])


def test_velocity_command_relative_velocity_and_velocity_effort_actions(measured_robot: RobotState) -> None:
    """Map the velocity command, relative joint velocities, and velocity/effort action rows."""
    interface = bind_policy(
        PolicyBinding(
            (Term("generated_commands", 3), Term("joint_vel_rel", 2, ("c", "a"), (0.5, -1.0))),
            (Term("joint_velocity", 1, ("b",), (0.25,), 2.0), Term("joint_effort", 1, ("c",), (1.0,), 0.5)),
        ),
        robot_joint_space=["a", "b", "c"],
    )
    controller = IsaacLabPolicyController(Model([3.0, -4.0]), interface, robot_spec=DEFAULT_SPEC)
    command = DEFAULT_SPEC.spatial_state(
        linear_velocities=wp.array([0.4, -0.2, 9.0], dtype=wp.float32, device="cpu").reshape((1, -1)),
        angular_velocities=wp.array([7.0, 8.0, 0.3], dtype=wp.float32, device="cpu").reshape((1, -1)),
        as_robot_state=True,
    )
    try:
        output = controller.forward(estimated_state=measured_robot, setpoint_state=command, t=0.0)
        # Commands are vx, vy and yaw rate; joint velocities are measured minus exported defaults.
        np.testing.assert_allclose(controller.observation.numpy(), [[0.4, -0.2, 0.3, 5.5, 5.0]], rtol=1e-6)
        assert (output.joints.position_names, output.joints.velocity_names, output.joints.effort_names) == (
            [],
            ["b"],
            ["c"],
        )
        np.testing.assert_allclose(output.joints.velocities.numpy(), [6.25])
        np.testing.assert_allclose(output.joints.efforts.numpy(), [-1.0])
        controller.forward(estimated_state=measured_robot, t=0.02)
        np.testing.assert_allclose(controller.observation.numpy()[0, :3], [0.0, 0.0, 0.0])
    finally:
        controller.close()


def test_orientation_faults_only_policies_that_observe_the_root_frame(measured_robot: RobotState) -> None:
    """An invalid root orientation cannot corrupt joint-only observations."""
    actions = (Term("joint_position", 1, ("a",)),)
    robot = measured_robot
    robot.sites.orientation_data.reshape((-1,)).zero_()
    for observations, fault in (((Term("joint_pos", 1, ("a",)),), 0), ((Term("projected_gravity", 3),), 1)):
        interface = bind_policy(PolicyBinding(observations, actions), robot_joint_space=["a", "b", "c"])
        controller = IsaacLabPolicyController(Model([0.0]), interface, robot_spec=DEFAULT_SPEC)
        try:
            controller.forward(estimated_state=robot, t=0.0)
            assert controller.fault.numpy()[0] == fault, observations[0].semantic
        finally:
            controller.close()


def test_xyzw_frame_rotation_and_latched_fault(measured_robot: RobotState) -> None:
    """Rotate into the body frame and latch invalid actions until reset."""
    interface = bind_policy(
        PolicyBinding(
            (Term("base_lin_vel", 3), Term("base_ang_vel", 3), Term("projected_gravity", 3)),
            (Term("joint_position", 1, ("a",), (0.3,), 0.5),),
        ),
        robot_joint_space=["a", "b", "c"],
    )
    robot = measured_robot
    robot.sites.orientation_data.reshape((-1,)).assign(np.asarray([0, 0, 2**-0.5, 2**-0.5], dtype=np.float32))
    model = Model([float("nan")])
    controller = IsaacLabPolicyController(model, interface, robot_spec=DEFAULT_SPEC)
    output = controller.forward(estimated_state=robot, t=0)
    np.testing.assert_allclose(controller.observation.numpy(), [[2, -1, 3, 5, -4, 6, 0, 0, -1]], atol=1e-5)
    np.testing.assert_allclose(output.joints.positions.numpy(), [0.3])
    assert controller.fault.numpy()[0] == 1
    model.action.fill_(1)
    output = controller.forward(estimated_state=robot, t=0.02)
    np.testing.assert_allclose(output.joints.positions.numpy(), [0.3])
    controller.reset(estimated_state=robot, t=0)
    output = controller.forward(estimated_state=robot, t=0)
    np.testing.assert_allclose(output.joints.positions.numpy(), [0.8])
    controller.close()


def test_invalid_action_layout_and_overlapping_joints(measured_robot: RobotState) -> None:
    """Reject ambiguous ownership and incompatible model shapes."""
    description = PolicyBinding(
        (Term("joint_pos", 1, ("a",)),), (Term("joint_position", 1, ("a",)), Term("joint_effort", 1, ("a",)))
    )
    with pytest.raises(ValueError, match="same joint"):
        bind_policy(description, robot_joint_space=["a", "b", "c"])
    with pytest.raises(ValueError, match="clipping"):
        bind_policy(
            PolicyBinding(
                description.observation_terms, (Term("joint_position", 1, ("a",), clip=(float("inf"), float("inf"))),)
            ),
            robot_joint_space=["a", "b", "c"],
        )
    interface = bind_policy(
        PolicyBinding(description.observation_terms, description.action_terms[:1]), robot_joint_space=["a", "b", "c"]
    )
    model = Model([1, 2])
    controller = IsaacLabPolicyController(model, interface, robot_spec=DEFAULT_SPEC)
    with pytest.raises(ValueError, match="action_width"):
        controller.forward(estimated_state=measured_robot, t=0)
    controller.close()


@pytest.mark.parametrize("invalid_input", [True, False])
def test_nonfinite_before_clipping_and_action_overflow(measured_robot: RobotState, invalid_input: bool) -> None:
    """Latch both clipped infinite observations and finite actions that overflow.

    Args:
        measured_robot: Current CPU joint and root measurements.
        invalid_input: Inject an infinite observation, or otherwise overflow the action transform.
    """
    interface = bind_policy(
        PolicyBinding(
            (Term("joint_pos", 1, ("a",), clip=(-1, 1)),),
            (Term("joint_position", 1, ("a",), (0.3,), 2.0, (-1, 1)),),
        ),
        robot_joint_space=["a", "b", "c"],
    )
    robot = measured_robot
    if invalid_input:
        robot.joints.data_array.fill_(float("inf"))
    controller = IsaacLabPolicyController(Model([1.0 if invalid_input else 3e38]), interface, robot_spec=DEFAULT_SPEC)
    try:
        output = controller.forward(estimated_state=robot, t=0)
        assert controller.fault.numpy()[0] == 1
        np.testing.assert_allclose(output.joints.positions.numpy(), [0.3])
    finally:
        controller.close()


def test_forward_returns_independent_command_snapshots(measured_robot: RobotState) -> None:
    """Each forward call returns a new command that later calls do not mutate."""
    interface = bind_policy(
        PolicyBinding((Term("joint_pos", 1, ("a",)),), (Term("joint_position", 1, ("a",)),)),
        robot_joint_space=["a", "b", "c"],
    )
    model = Model([1])
    controller = IsaacLabPolicyController(model, interface, robot_spec=DEFAULT_SPEC)
    try:
        first = controller.forward(estimated_state=measured_robot, t=0)
        np.testing.assert_allclose(first.joints.positions.numpy(), [1])
        model.action.fill_(2)
        second = controller.forward(estimated_state=measured_robot, t=0.02)
        controller.reset(t=0)
        np.testing.assert_allclose(first.joints.positions.numpy(), [1])
        np.testing.assert_allclose(first.joints.data_array.numpy()[0], [1, 0, 0])
        np.testing.assert_allclose(second.joints.positions.numpy(), [2])
        assert first.joints.data_array.ptr != second.joints.data_array.ptr
    finally:
        controller.close()


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
@pytest.mark.parametrize("action", ["joint_velocity", "joint_effort"])
def test_cuda_binding_rejects_unsupported_actions_before_model_preparation(action: str) -> None:
    """Reject unsupported deployment commands at the binding boundary."""
    binding = PolicyBinding((Term("base_lin_vel", 3),), (Term(action, 1, ("a",)),))
    assert bind_policy(binding, robot_joint_space=("a",)).device.is_cpu
    with pytest.raises(ValueError, match="CUDA policies support joint-position actions only"):
        bind_policy(binding, robot_joint_space=("a",), device="cuda:0")


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
def test_cuda_loading_policy_inherits_binding_device_and_rejects_incompatible_placement(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Default to the bound device and check explicit overrides before provider import."""
    from isaacsim.robot_motion.policy.impl import model

    gpu = bind_policy(
        PolicyBinding((Term("base_lin_vel", 3),), (Term("joint_position", 1, ("a",)),)),
        robot_joint_space=("a",),
        device="cuda:0",
    )
    expected = Model([0.0], "cuda:0")
    calls = []
    artifact = PolicyArtifact.from_files("model.onnx", "env.yaml", "io.yaml")

    def create(selected: PolicyArtifact, interface: object) -> Model:
        calls.append((selected, interface))
        return expected

    monkeypatch.setattr(model, "WarpOnnxPolicyModel", create)
    monkeypatch.setattr(model, "TorchScriptPolicyModel", create)
    assert load_policy_model(artifact, gpu) is expected
    assert load_policy_model(artifact, gpu, device="cuda:0") is expected
    with pytest.raises(ValueError, match="same device"):
        load_policy_model(artifact, gpu, device="cpu")
    torch = PolicyArtifact.from_files("model.pt", "env.yaml", "io.yaml", model_sha256="0" * 64)
    assert load_policy_model(torch, gpu, runtime="torch") is expected
    assert calls == [(artifact, gpu), (artifact, gpu), (torch, gpu)]


def _history_controller(device: str) -> IsaacLabPolicyController:
    """Create a controller whose observation carries joint history and the previous action.

    Args:
        device: Device of the binding and the fixed-action model.

    Returns:
        Controller that shows a stale history or previous action in its observation.
    """
    binding = bind_policy(
        PolicyBinding(
            (Term("joint_pos", 2, ("c", "a"), history_length=2), Term("last_action", 2)),
            (Term("joint_position", 2, ("c", "a"), scale=0.25),),
        ),
        robot_joint_space=("a", "b", "c"),
        device=device,
    )
    return IsaacLabPolicyController(Model([2, -1], device), binding, robot_spec=DEFAULT_SPEC)


def _device_state(device: str) -> RobotState:
    """Create the nontrivial three-joint state on one device.

    Args:
        device: Device of the joint and root values.

    Returns:
        State with its own storage.
    """
    cpu = _measured_state()
    sites = cpu.sites
    return RobotState(
        robot_spec=DEFAULT_SPEC,
        joints=_joint_state(
            ["a", "b", "c"],
            cpu.joints.data_array.to(device),
            position_indices=(0, 1, 2),
            velocity_indices=(0, 1, 2),
        ),
        # SpatialState.from_name builds CPU storage; the constructor keeps the device of its arrays.
        sites=SpatialState(
            ["root"],
            sites.position_data.to(device),
            sites.linear_velocity_data.to(device),
            sites.orientation_data.to(device),
            sites.angular_velocity_data.to(device),
            sites.force_data.to(device),
            sites.moment_data.to(device),
            sites.force_position_data.to(device),
            sites.valid_array,
        ),
    )


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
def test_cuda_controller_keeps_history_and_sparse_outputs_on_device() -> None:
    """Match CPU controller history and sparse results across caller streams and reset."""
    with (
        closing(_history_controller("cpu")) as cpu,
        closing(_history_controller("cuda:0")) as gpu,
        closing(_history_controller("cuda:0")) as spare,
    ):
        cpu_state = _device_state("cpu")
        streams = [wp.Stream("cuda:0"), wp.Stream("cuda:0")]
        # Each caller owns its inputs; nothing but the controller orders the two streams.
        gpu_states = [_device_state("cuda:0"), _device_state("cuda:0")]
        spare_state = _device_state("cuda:0")
        # Releasing a CUDA array waits for the stalled stream, so the calibration keeps its results.
        kept = []

        def tick_on_the_second_stream() -> None:
            # Every operation a tick below runs beside the stall, so none blocks on its first use.
            with wp.ScopedStream(streams[1], sync_enter=False, sync_exit=True):
                spare.reset(t=0.0)
                spare_state.joints.data_array.fill_(3.0)
                kept.append(spare.forward(estimated_state=spare_state, t=0.0))
                kept.append(wp.clone(spare.observation))

        scratch = prepare_cuda_stall("cuda:0")
        # A whole tick on the second stream must end while the first stream is still stalled.
        cycles = calibrate_stall(tick_on_the_second_stream, scratch)
        captured = []
        for tick in range(3):
            if tick == 2:
                cpu.reset(t=0.0)
            cpu_state.joints.data_array.fill_(float(tick + 3))
            expected = cpu.forward(estimated_state=cpu_state, t=tick).joints
            caller = tick % 2
            with wp.ScopedStream(streams[caller], sync_enter=False, sync_exit=False):
                if caller == 0:
                    # This tick's inputs and results queue behind unfinished work. The next tick, on the
                    # other stream, would run first if the controller did not order the two.
                    stall_cuda_stream(cycles, scratch)
                if tick == 2:
                    gpu.reset(t=0.0)
                gpu_states[caller].joints.data_array.fill_(float(tick + 3))
                actual = gpu.forward(estimated_state=gpu_states[caller], t=tick).joints
                observation = wp.clone(gpu.observation)
                assert actual.position_names == expected.position_names == ["a", "c"]
                assert actual.data_array.device.is_cuda
                captured.append((actual, expected, observation, cpu.observation.numpy().copy()))
        # Each result is ordered on the stream that asked for it, so finish both before reading here.
        wp.synchronize_device("cuda:0")
        for actual, expected, observation, expected_observation in captured:
            np.testing.assert_array_equal(actual.positions.numpy(), expected.positions.numpy())
            np.testing.assert_array_equal(observation.numpy(), expected_observation)


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
def test_cuda_controller_reset_follows_an_update_pending_on_another_stream() -> None:
    """Order a reset after an update that another caller stream has not finished."""
    with (
        closing(_history_controller("cpu")) as cpu,
        closing(_history_controller("cuda:0")) as gpu,
        closing(_history_controller("cuda:0")) as spare,
    ):
        cpu_state = _device_state("cpu")
        streams = [wp.Stream("cuda:0"), wp.Stream("cuda:0")]
        gpu_states = [_device_state("cuda:0"), _device_state("cuda:0")]
        spare_state = _device_state("cuda:0")
        # Releasing a CUDA array waits for the stalled stream, so every result is kept.
        kept = []

        def reset_and_tick_on_the_second_stream() -> None:
            with wp.ScopedStream(streams[1], sync_enter=False, sync_exit=True):
                spare.reset(t=0.0)
                spare_state.joints.data_array.fill_(4.0)
                kept.append(spare.forward(estimated_state=spare_state, t=0.0))
                kept.append(wp.clone(spare.observation))

        scratch = prepare_cuda_stall("cuda:0")
        cycles = calibrate_stall(reset_and_tick_on_the_second_stream, scratch)
        cpu_state.joints.data_array.fill_(3.0)
        cpu.forward(estimated_state=cpu_state, t=0.0)
        cpu.reset(t=0.0)
        cpu_state.joints.data_array.fill_(4.0)
        cpu.forward(estimated_state=cpu_state, t=1.0)
        with wp.ScopedStream(streams[0], sync_enter=False, sync_exit=False):
            # The first update, and the previous action it stores, queue behind unfinished work.
            stall_cuda_stream(cycles, scratch)
            gpu_states[0].joints.data_array.fill_(3.0)
            kept.append(gpu.forward(estimated_state=gpu_states[0], t=0.0))
        with wp.ScopedStream(streams[1], sync_enter=False, sync_exit=False):
            gpu.reset(t=0.0)
            gpu_states[1].joints.data_array.fill_(4.0)
            kept.append(gpu.forward(estimated_state=gpu_states[1], t=1.0))
            observation = wp.clone(gpu.observation)
        wp.synchronize_device("cuda:0")
        np.testing.assert_array_equal(observation.numpy(), cpu.observation.numpy())


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
def test_cuda_controller_close_releases_the_model_after_a_pending_update() -> None:
    """Finish an update that is still queued before close hands the model its release."""
    controller = _history_controller("cuda:0")
    state_on_device = _device_state("cuda:0")
    scratch = prepare_cuda_stall("cuda:0")
    caller = wp.Stream("cuda:0")
    # The first update loads its kernels, which can block the host for as long as a stall.
    kept = [controller.forward(estimated_state=state_on_device, t=0.0)]
    wp.synchronize_device("cuda:0")
    released = []
    with wp.ScopedStream(caller, sync_enter=False, sync_exit=False):
        stall = stall_cuda_stream(250_000_000, scratch)
        kept.append(controller.forward(estimated_state=state_on_device, t=1.0))
    # The stall has ended only if close waited for the update queued behind it.
    controller._model.close = lambda: released.append(stall.is_complete)
    controller.close()
    assert released == [True]


@pytest.mark.parametrize("argument", ["estimated_state", "setpoint_state"])
def test_rejected_state_preserves_episode_and_model_state(measured_robot: RobotState, argument: str) -> None:
    """Reject incompatible states without resetting or advancing policy history.

    Args:
        measured_robot: Compatible measured joint and root state.
        argument: Controller state argument receiving an incompatible spec.
    """
    with closing(_history_controller("cpu")) as controller, closing(_history_controller("cpu")) as reference:
        assert controller.reset(t=0.0) is True
        assert reference.reset(t=0.0) is True
        controller.forward(estimated_state=measured_robot, t=0.0)
        reference.forward(estimated_state=measured_robot, t=0.0)
        observation = controller.observation.numpy().copy()
        invalid = RobotSpec(joint_space=["c", "b", "a"], site_space=["root"]).state()
        inputs = {"estimated_state": measured_robot, argument: invalid}
        assert controller.forward(**inputs, t=1.0) is None
        assert controller.reset(**inputs, t=1.0) is False
        assert controller._model.calls == 1
        assert controller._model.resets == 1
        np.testing.assert_array_equal(controller.observation.numpy(), observation)
        measured_robot.joints.data_array.fill_(7.0)
        actual = controller.forward(estimated_state=measured_robot, t=2.0)
        expected = reference.forward(estimated_state=measured_robot, t=2.0)
        np.testing.assert_array_equal(actual.joints.data_array.numpy(), expected.joints.data_array.numpy())
        np.testing.assert_array_equal(controller.observation.numpy(), reference.observation.numpy())


def test_custom_root_in_shared_spec(measured_robot: RobotState) -> None:
    """Use the selected site's measurements and commands when other sites have valid data."""
    spec = RobotSpec(joint_space=DEFAULT_SPEC.joint_space, site_space=["tool", "base"])
    binding = bind_policy(
        PolicyBinding((Term("base_lin_vel", 3), Term("generated_commands", 3)), (Term("joint_position", 1, ("a",)),)),
        robot_joint_space=spec.joint_space,
    )
    zeros = wp.zeros((1, 3), dtype=wp.float32, device="cpu")
    velocities = wp.array([[9, 9, 9], [1, 2, 3]], dtype=wp.float32, device="cpu")
    measured = spec.state(
        joints=measured_robot.joints,
        sites=spec.spatial_state(
            orientations=(["base"], wp.array([[0, 0, 0, 1]], dtype=wp.float32, device="cpu")),
            linear_velocities=velocities,
            angular_velocities=(["base"], zeros),
        ),
    )
    command = spec.spatial_state(linear_velocities=velocities, angular_velocities=velocities, as_robot_state=True)
    model = Model([0.0])
    with pytest.raises(ValueError, match="root.*site_space"):
        IsaacLabPolicyController(model, binding, spec)
    with pytest.raises(ValueError, match="joint order"):
        IsaacLabPolicyController(model, binding, RobotSpec(joint_space=["c", "b", "a"], site_space=["root"]))
    with closing(IsaacLabPolicyController(model, binding, spec, root_site_name="base")) as controller:
        assert controller.forward(estimated_state=measured, setpoint_state=command, t=0).robot_spec is spec
        np.testing.assert_array_equal(controller.observation.numpy(), [[1, 2, 3, 1, 2, 3]])
        controller.forward(estimated_state=measured, t=0)
        np.testing.assert_array_equal(controller.observation.numpy(), [[1, 2, 3, 0, 0, 0]])
        other_state = measured_robot
        assert controller.reset(estimated_state=other_state, setpoint_state=other_state, t=0) is False
        assert controller.forward(estimated_state=other_state, t=0) is None
        assert controller.forward(estimated_state=measured, setpoint_state=other_state, t=0) is None


@pytest.mark.parametrize(
    "source,quantity",
    [
        ("estimated_state", "orientations"),
        ("estimated_state", "linear_velocities"),
        ("estimated_state", "angular_velocities"),
        ("setpoint_state", "linear_velocities"),
        ("setpoint_state", "angular_velocities"),
    ],
)
def test_missing_root_quantity(measured_robot: RobotState, source: str, quantity: str) -> None:
    """Reject the missing field even when another site supplies it."""
    spec = RobotSpec(joint_space=DEFAULT_SPEC.joint_space, site_space=["root", "tool"])
    binding = bind_policy(
        PolicyBinding((Term("base_lin_vel", 3),), (Term("joint_position", 1, ("a",)),)),
        robot_joint_space=spec.joint_space,
    )
    fields = {
        "orientations": wp.zeros((1, 4), dtype=wp.float32, device="cpu"),
        "linear_velocities": wp.zeros((1, 3), dtype=wp.float32, device="cpu"),
        "angular_velocities": wp.zeros((1, 3), dtype=wp.float32, device="cpu"),
    }
    full = spec.state(joints=measured_robot.joints, sites=spec.spatial_state(names=["root"], **fields))
    partial = spec.spatial_state(
        **{key: (["tool" if key == quantity else "root"], data) for key, data in fields.items()}
    )
    inputs = {"estimated_state": full, "setpoint_state": full}
    inputs[source] = spec.state(joints=full.joints, sites=partial)
    with closing(IsaacLabPolicyController(Model([0]), binding, spec)) as controller:
        assert controller.forward(**inputs, t=0) is None
