# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Connect a prepared controller to the current public Client articulation."""

from __future__ import annotations

from collections.abc import Sequence

import numpy as np
import warp as wp
from isaacsim.client.prims.physics import Articulation
from isaacsim.common.interfaces import IContext
from isaacsim.common.profiling import ovpc
from isaacsim.robot_motion.motion_generation import (
    JointState,
    RobotSpec,
    RobotState,
    SpatialState,
)

from .configuration import PolicyEnvConfig

_STATE_FIELDS = (
    "articulation:root-transforms",
    "articulation:root-velocities",
    "articulation:dof-positions",
    "articulation:dof-velocities",
)
# The site of a policy RobotSpec that holds the articulation root.
_ROOT_SITE = "root"


def _read_state_fields(
    context: IContext, paths: Sequence[str], device: wp.Device, shape: tuple[int, int]
) -> tuple[wp.array, wp.array, wp.array, wp.array]:
    """Fetch and validate the four live state tensors in articulation order.

    Args:
        context: Live physics context supplying the state.
        paths: Articulation paths in result order.
        device: Expected tensor device.
        shape: Number of robots and joints per robot.

    Returns:
        Root pose, root twist, joint positions, and joint velocities.

    Raises:
        RuntimeError: A field has an incompatible device, dtype, or shape.
        StatusError: The context rejects the grouped read.
    """
    fields = context.read_batch(paths, _STATE_FIELDS)
    pose, twist, positions, velocities = (
        value if isinstance(value, wp.array) else wp.from_dlpack(value) for value in fields
    )
    robots, joints = shape
    for field, value, width in zip(
        _STATE_FIELDS, (pose, twist, positions, velocities), (7, 6, joints, joints), strict=True
    ):
        if value.device != device or value.dtype != wp.float32 or value.shape != (robots, width):
            raise RuntimeError(
                f"Live articulation state {field} must be float32 with shape ({robots}, {width}) on {device}, "
                f"but the physics context returned {getattr(value.dtype, '__name__', value.dtype)} "
                f"with shape {tuple(value.shape)} on {value.device}."
            )
    return pose, twist, positions, velocities


def _snapshot_roots(pose: wp.array, twist: wp.array) -> tuple[SpatialState, ...]:
    """Copy each root pose and twist out of borrowed physics storage into a ``root`` site.

    The copies stay on the device of the tables. On CUDA they run in order on the current Warp stream.

    Args:
        pose: One row per robot of root XYZ position and XYZW orientation.
        twist: One row per robot of world-frame linear and angular velocities.

    Returns:
        One owned site state per robot, in row order.
    """
    robots, device = pose.shape[0], pose.device
    # SpatialState argument order: position, linear velocity, orientation, angular velocity.
    sources = (pose[:, :3], twist[:, :3], pose[:, 3:], twist[:, 3:])
    measured = [wp.empty(source.shape, dtype=wp.float32, device=device) for source in sources]
    for destination, source in zip(measured, sources, strict=True):
        wp.copy(destination, source)
    # A root site carries no force, moment, or force position.
    unmeasured = [wp.zeros((robots, 3), dtype=wp.float32, device=device) for _ in range(3)]
    valid = np.zeros((1, 7), dtype=np.bool_)
    valid[:, :4] = True
    return tuple(
        SpatialState(
            [_ROOT_SITE],
            *(table[row : row + 1] for table in (*measured, *unmeasured)),
            # A caller can mutate a snapshot's mask; give each snapshot its own.
            wp.array(valid, dtype=wp.bool, device="cpu"),
        )
        for row in range(robots)
    )


def _joint_names(articulation: Articulation) -> tuple[str, ...]:
    """Return the articulation's unambiguous joint order.

    Args:
        articulation: Live Client articulation.

    Returns:
        Joint names in native order.

    Raises:
        ValueError: Joint names are not unique.
    """
    names = tuple(articulation.dof_names)
    if len(set(names)) != len(names):
        raise ValueError("Policy I/O requires unique joint names.")
    return names


def _validate_joint_command(command: RobotState, joint_names: tuple[str, ...], device: wp.Device) -> JointState:
    """Return the command's validated joint state before any physics write.

    Args:
        command: Desired joint-only state.
        joint_names: Joint space in articulation order.
        device: Expected command device.

    Returns:
        Joint state with contiguous float32 storage on the expected device.

    Raises:
        ValueError: The command is missing or does not match the joint layout or device.
    """
    if command is None:
        raise ValueError("The articulation policy adapter needs a command, but a controller returned none.")
    joints = command.joints
    if joints is None or command.sites is not None:
        raise ValueError("The articulation policy adapter accepts joint-only commands.")
    if tuple(joints.robot_joint_space) != joint_names:
        raise ValueError("Command joint space differs from the articulation.")
    values = joints.data_array
    if (
        values.device != device
        or values.dtype != wp.float32
        or values.shape != (3, len(joint_names))
        or not values.is_contiguous
    ):
        raise ValueError(
            "Command storage must be contiguous float32 on the configured device with shape (3, number of joints)."
        )
    return joints


class ArticulationPolicyAdapter:
    """Read device state snapshots and apply joint commands without advancing physics.

    The adapter borrows one articulation. The application owns initialization,
    reset, stepping, and shutdown. Root orientations use the native motion API's
    XYZW convention, as do configuration poses from :class:`PolicyEnvConfig`.
    The articulation must have unique joint names.

    Args:
        articulation: Current Client articulation for exactly one robot in a live physics context.
        device: Warp device shared with the controller and model. It must be the device that holds
            the physics tensors; the first read reports a different one.

    Raises:
        ValueError: The articulation wraps more or fewer than one robot, or its joint names are not unique.
    """

    def __init__(self, articulation: Articulation, *, device: str = "cpu") -> None:
        self.articulation = articulation
        self.device = wp.get_device(device)
        if len(articulation.paths) != 1:
            raise ValueError("Policy adapter requires one articulation.")
        self.joint_names = _joint_names(articulation)
        self.robot_spec = RobotSpec(joint_space=list(self.joint_names), site_space=[_ROOT_SITE])

    @ovpc.profile(
        name="ArticulationPolicyAdapter.read",
        category="isaacsim.robot_motion.policy",
        modes=ovpc.InstrumentationMode.NVTX | ovpc.InstrumentationMode.RECORD,
    )
    def read(self) -> RobotState:
        """Read the live root and joint state as one owned snapshot on the configured device.

        On CUDA, the call waits for the caller's current Warp stream, which finishes the snapshot
        copies and any work queued on that stream before them.

        Returns:
            State that remains valid after later reads and physics steps.

        Raises:
            RuntimeError: The context returns data outside the expected float32 layout on the configured device.
            StatusError: The live context cannot read one or more requested state fields.

        Example:
            Read a snapshot from a live articulation during its control activation.

            .. code-block:: python

                from isaacsim.robot_motion.policy import ArticulationPolicyAdapter

                adapter = ArticulationPolicyAdapter(robot)
                state = adapter.read()
        """
        joint_count = len(self.joint_names)
        pose, twist, positions, velocities = _read_state_fields(
            self.articulation.get_context(), self.articulation.paths, self.device, (1, joint_count)
        )

        # Joint fields are already in articulation order; fill the two valid rows directly.
        if self.device.is_cuda:
            data = wp.zeros((3, joint_count), dtype=wp.float32, device=self.device)
            try:
                wp.copy(data[0], positions.reshape(-1))
                wp.copy(data[1], velocities.reshape(-1))
                (sites,) = _snapshot_roots(pose, twist)
            finally:
                # The context's DLPack read leases must outlive all snapshot copies.
                wp.synchronize_stream(wp.get_stream(self.device))
        else:
            host = np.zeros((3, joint_count), dtype=np.float32)
            host[0] = positions.numpy()[0]
            host[1] = velocities.numpy()[0]
            data = wp.array(host, device=self.device, copy=False)
            (sites,) = _snapshot_roots(pose, twist)
        valid = np.empty((3, joint_count), dtype=np.bool_)
        valid[:2] = True
        valid[2] = False
        return RobotState(
            robot_spec=self.robot_spec,
            sites=sites,
            joints=JointState(list(self.joint_names), data, wp.array(valid, device="cpu", copy=False)),
        )

    @ovpc.profile(
        name="ArticulationPolicyAdapter.apply",
        category="isaacsim.robot_motion.policy",
        modes=ovpc.InstrumentationMode.NVTX | ovpc.InstrumentationMode.RECORD,
    )
    def apply(self, desired: RobotState) -> None:
        """Write joint targets to implicit physics drives without stepping simulation.

        On CUDA, the call waits for the caller's current Warp stream before the write, so produce the
        command on that stream or on one it is ordered after.

        Args:
            desired: Joint targets on the configured device. CUDA supports position targets.
                Unselected joints keep their targets.

        Raises:
            ValueError: The command layout or device differs from the articulation, or a CUDA
                command includes velocities or efforts.
            StatusError: The live context rejects a joint-target write.

        Example:
            Apply the owned command from a prepared controller before physics steps.

            .. code-block:: python

                state = adapter.read()
                desired = controller.forward(estimated_state=state, setpoint_state=command, t=0.0)
                if desired is not None:
                    adapter.apply(desired)
        """
        joints = _validate_joint_command(desired, self.joint_names, self.device)
        writes = (
            (self.articulation.set_dof_position_targets, joints.position_indices, "positions"),
            (self.articulation.set_dof_velocity_targets, joints.velocity_indices, "velocities"),
            (self.articulation.set_dof_efforts, joints.effort_indices, "efforts"),
        )
        if self.device.is_cuda and (joints.velocity_indices.size or joints.effort_indices.size):
            raise ValueError("CUDA policy commands support joint position targets only.")
        pending = []
        for row, (setter, indices, field) in enumerate(writes):
            if indices.size == 0:
                continue
            # JointState reports unique indices in joint-space order. A full
            # selection can write the existing row without a gather or mask.
            if indices.size == len(self.joint_names):
                pending.append((setter, joints.data_array[row : row + 1], {}))
            else:
                pending.append((setter, getattr(joints, field).reshape((1, -1)), {"dof_indices": indices}))
        if self.device.is_cuda:
            # The Client setter consumes a completed CUDA input. Finish earlier Warp work and the
            # gathers queued above before handing the buffers over.
            wp.synchronize_stream(wp.get_stream(self.device))
        for setter, values, selection in pending:
            setter(values, **selection)


# Pack the separate PhysX tables into the (position, velocity, effort) rows of each JointState.
@wp.kernel
def _pack_joint_state(
    positions: wp.array2d(dtype=wp.float32),
    velocities: wp.array2d(dtype=wp.float32),
    destination: wp.array3d(dtype=wp.float32),
) -> None:
    robot, joint = wp.tid()
    destination[robot, 0, joint] = positions[robot, joint]
    destination[robot, 1, joint] = velocities[robot, joint]
    destination[robot, 2, joint] = 0.0


class BatchedArticulationPolicyAdapter:
    """Read several robots in one call and apply one table of position targets.

    Robots must be in one live simulation, with a nonempty layout of the same
    unique joint names in order. The first articulation's context performs the
    grouped I/O, so it must resolve every articulation; the others can hold their
    own handles to the same simulation. Contexts that report a stage must report
    the same one. A context that reports none, such as a physics context, is
    trusted to address the first articulation's simulation. Read results and
    write commands follow the input articulation order.
    This adapter does not run inference or advance physics. Use it from one
    caller at a time.

    Args:
        articulations: Nonempty sequence of distinct single-robot Client articulations.
        device: Warp device for all state and targets. It must be the device that holds the
            physics tensors; the first read reports a different one.

    Raises:
        ValueError: The sequence is empty, an input wraps more or fewer than one robot, two inputs
            wrap the same robot, the joint names are empty, repeated, or differ between robots, two
            contexts report different stages, or the grouped Client view does not preserve the
            requested row order and joint layout.
        RuntimeError: The first articulation's context is a stage context that does not find every
            articulation.
        StatusError: The first articulation's context is a physics context that does not resolve every
            articulation, or it cannot read the articulation metadata.
    """

    def __init__(self, articulations: Sequence[Articulation], *, device: str = "cpu") -> None:
        robots = tuple(articulations)
        if not robots:
            raise ValueError("Batched policy I/O requires at least one articulation.")
        if any(len(robot.paths) != 1 for robot in robots):
            raise ValueError("Each input to batched policy I/O must be a single articulation.")
        paths = tuple(robot.paths[0] for robot in robots)
        if len(set(paths)) != len(paths):
            raise ValueError("Batched policy I/O requires distinct articulation paths.")
        self.joint_names = _joint_names(robots[0])
        if not self.joint_names or any(tuple(robot.dof_names) != self.joint_names for robot in robots[1:]):
            raise ValueError("Batched policy I/O requires the same nonempty joint layout for every articulation.")
        self.robot_spec = RobotSpec(joint_space=list(self.joint_names), site_space=[_ROOT_SITE])
        # Context handles are not comparable, and several can address one simulation. A context that
        # reports its stage must agree with the others; beyond that, the grouped view is the authority:
        # it resolves every robot through the context that will do the I/O.
        stages = {getattr(robot.get_context(), "stage_id", None) for robot in robots} - {None}
        if len(stages) > 1:
            raise ValueError("Batched policy I/O requires articulations of one stage.")
        context = robots[0].get_context()
        self._view = Articulation(context, paths)
        if tuple(self._view.paths) != paths or tuple(self._view.dof_names) != self.joint_names:
            raise ValueError(
                "The grouped view of the first articulation's context must keep the requested articulation "
                "order and the shared joint layout."
            )
        self.device = wp.get_device(device)
        self._context = context
        self._paths = paths
        self._shape = (len(paths), len(self.joint_names))
        self._targets = wp.empty(self._shape, dtype=wp.float32, device=self.device)
        valid = np.ones((len(paths), 3, len(self.joint_names)), dtype=np.bool_)
        valid[:, 2] = False
        self._valid_template = wp.array(valid, dtype=wp.bool, device="cpu")
        wp.load_module(module=_pack_joint_state.module, device=self.device)

    @ovpc.profile(
        name="BatchedArticulationPolicyAdapter.read",
        category="isaacsim.robot_motion.policy",
        modes=ovpc.InstrumentationMode.NVTX | ovpc.InstrumentationMode.RECORD,
    )
    def read(self) -> tuple[RobotState, ...]:
        """Read all states together and return independent snapshots in input order.

        On CUDA, the call waits for the caller's current Warp stream, which finishes the snapshot
        copies and any work queued on that stream before them.

        Returns:
            Owned states that remain valid after a later read or physics step.

        Raises:
            RuntimeError: The context supplied a state field with an incompatible shape, dtype, or device.
            StatusError: The live context cannot read a requested field.

        Example:
            Read state for two robots in the same simulation with the same joint order.

            .. code-block:: python

                from isaacsim.robot_motion.policy import BatchedArticulationPolicyAdapter

                adapter = BatchedArticulationPolicyAdapter([first_robot, second_robot])
                first_state, second_state = adapter.read()
        """
        pose, twist, positions, velocities = _read_state_fields(self._context, self._paths, self.device, self._shape)
        robots, joints = self._shape
        joint_data = wp.empty((robots, 3, joints), dtype=wp.float32, device=self.device)
        # A caller can mutate a snapshot's mask; do not share the template with it.
        valid = wp.clone(self._valid_template)
        try:
            wp.launch(
                _pack_joint_state,
                dim=self._shape,
                inputs=[positions, velocities],
                outputs=[joint_data],
                device=self.device,
            )
            sites = _snapshot_roots(pose, twist)
            return tuple(
                RobotState(
                    robot_spec=self.robot_spec,
                    sites=sites[row],
                    joints=JointState(list(self.joint_names), joint_data[row], valid[row]),
                )
                for row in range(robots)
            )
        finally:
            # Complete GPU copies before releasing the context's borrowed read tensors.
            if self.device.is_cuda:
                wp.synchronize_stream(wp.get_stream(self.device))

    @ovpc.profile(
        name="BatchedArticulationPolicyAdapter.apply",
        category="isaacsim.robot_motion.policy",
        modes=ovpc.InstrumentationMode.NVTX | ovpc.InstrumentationMode.RECORD,
    )
    def apply(self, commands: Sequence[RobotState]) -> None:
        """Validate every command, then submit the complete position-target table.

        On CUDA, the call waits for the caller's current Warp stream before the write, so produce the
        commands on that stream or on one it is ordered after.

        Args:
            commands: One complete, position-only command per robot, in input order.

        Raises:
            ValueError: A command is missing or not a complete joint-position row
                on the configured device and in native joint order.
            StatusError: The live context rejects the grouped target write.

        Example:
            Apply separately computed commands in one physics call.

            .. code-block:: python

                adapter.apply([first_command, second_command])
        """
        if len(commands) != self._shape[0]:
            raise ValueError("Batched policy I/O requires one command per articulation.")
        rows = [_validate_joint_command(command, self.joint_names, self.device) for command in commands]
        for joints in rows:
            # The public name lists are cached metadata; only the mask describes the actual command rows.
            valid = joints.valid_array.numpy()
            if not valid[0].all() or valid[1:].any():
                raise ValueError("Batched policy I/O requires complete position-only targets in native joint order.")
        for row, joints in enumerate(rows):
            wp.copy(self._targets[row], joints.data_array[0])
        if self.device.is_cuda:
            # The Client setter consumes a completed CUDA input on its own stream.
            wp.synchronize_stream(wp.get_stream(self.device))
        self._view.set_dof_position_targets(self._targets)


@ovpc.profile(
    name="articulation.configure_articulation",
    category="isaacsim.robot_motion.policy",
    modes=ovpc.InstrumentationMode.NVTX,
)
def configure_articulation(articulation: Articulation, configuration: PolicyEnvConfig) -> None:
    """Apply exported implicit-drive properties, preserving unspecified values.

    Overrides go through the articulation's context, so they apply both before physics starts and to a live
    articulation. On a USD stage, armature and velocity limits are written to the attributes the physics
    parsers resolve. The context must expose each property selected for an override, including
    velocity limits when configured. Setting a gain records the gains of every joint, so the context
    must report them all. These reads finish before the first write.

    Args:
        articulation: Public Client articulation on an authoring context or a live simulation.
        configuration: Parsed environment configuration with implicit actuators.

    Raises:
        ValueError: Actuator groups do not uniquely cover the joints or a property is invalid.
        NotImplementedError: A selected actuator is not implicit.
        StatusError: The context cannot read the gains of every joint or the requested velocity limits,
            or rejects an update.

    Example:
        Apply exported drive settings to a live articulation before its first physics step.

        .. code-block:: python

            from isaacsim.robot_motion.policy import PolicyEnvConfig, configure_articulation

            configuration = PolicyEnvConfig.from_file("env.yaml")
            configure_articulation(robot, configuration)
    """
    names = tuple(articulation.dof_names)
    properties = configuration.joint_properties(names)

    def configured_indices(values: Sequence[float | None]) -> list[int]:
        return [index for index, value in enumerate(values) if value is not None]

    stiffnesses = configured_indices(properties.stiffness)
    dampings = configured_indices(properties.damping)
    armatures = configured_indices(properties.armature)
    velocity_limits = configured_indices(properties.velocity_limits)
    # Finish every read the setters depend on before the first write, so a failed read leaves all values unchanged.
    if stiffnesses or dampings:
        # The gain setter records the gains of every joint, including the ones this call leaves alone.
        articulation.get_dof_gains()
    if velocity_limits:
        # Some contexts do not expose this column.
        articulation.get_dof_max_velocities(dof_indices=velocity_limits)

    for values, selected, argument in (
        (properties.stiffness, stiffnesses, "stiffnesses"),
        (properties.damping, dampings, "dampings"),
    ):
        if selected:
            articulation.set_dof_gains(**{argument: [[values[index] for index in selected]]}, dof_indices=selected)
    for values, selected, setter in (
        (properties.armature, armatures, articulation.set_dof_armatures),
        (properties.effort_limits, configured_indices(properties.effort_limits), articulation.set_dof_max_efforts),
        (properties.velocity_limits, velocity_limits, articulation.set_dof_max_velocities),
    ):
        if selected:
            setter([[values[index] for index in selected]], dof_indices=selected)


@ovpc.profile(
    name="articulation.reset_articulation",
    category="isaacsim.robot_motion.policy",
    modes=ovpc.InstrumentationMode.NVTX,
)
def reset_articulation(
    robot: Articulation,
    configuration: PolicyEnvConfig,
    *,
    entity_name: str = "robot",
    reset_root_pose: bool = False,
) -> None:
    """Restore exported CPU joint state, root velocities, and implicit-drive targets.

    Position targets use initial joint positions. Velocity and effort targets are
    cleared. The application owns root placement: the world pose is preserved
    unless ``reset_root_pose`` is True. Exported root velocities are applied in world
    axes. Unapplied root-pose fields are not interpreted. All applied state values must fit in finite float32
    before any writes. The caller resets controller history separately.

    Args:
        robot: Live public Client articulation.
        configuration: Exported environment configuration.
        entity_name: Entity key in the exported scene configuration.
        reset_root_pose: Apply configured exported root position and orientation as
            absolute world-space values, including for a fixed-base articulation.
            Unconfigured pose components are preserved. Enable only when the
            exported pose is the intended application world pose, not an environment-relative offset.

    Raises:
        ValueError: More or fewer than one articulation is selected, the named entity is invalid,
            or a state component being reset is invalid.
        StatusError: The context cannot serve the requested articulation state.

    Example:
        Reset a live CPU Client articulation after physics initialization while preserving its placement.

        .. code-block:: python

            from isaacsim.robot_motion.policy import PolicyEnvConfig, reset_articulation

            configuration = PolicyEnvConfig.from_file("env.yaml")
            reset_articulation(robot, configuration)
    """
    if len(robot.paths) != 1:
        raise ValueError("Policy reset requires one articulation.")
    linear_velocity, angular_velocity = configuration.scene_entity_root_velocities(entity_name)
    positions, velocities = configuration.scene_entity_joint_default_state(entity_name, robot.dof_names)
    position, orientation = configuration.scene_entity_root_pose(entity_name) if reset_root_pose else (None, None)

    # Prepare every float32 buffer before changing live state. Python floats may
    # be finite but outside the physics tensor's representable range.
    float32_max = float.fromhex("0x1.fffffep+127")

    def prepare(field: str, values: Sequence[float]) -> wp.array:
        if not all(abs(value) <= float32_max for value in values):
            raise ValueError(f"'scene.{entity_name}.init_state.{field}' must contain finite float32 values.")
        return wp.array([values], dtype=wp.float32, device="cpu")

    joint_positions = prepare("joint_pos", positions)
    joint_velocities = prepare("joint_vel", velocities)
    root_position = prepare("pos", position) if position is not None else None
    root_orientation = prepare("rot", orientation) if orientation is not None else None
    root_linear = prepare("lin_vel", linear_velocity)
    root_angular = prepare("ang_vel", angular_velocity)
    zero = wp.zeros((1, len(positions)), dtype=wp.float32, device="cpu")

    robot.set_dof_positions(joint_positions)
    robot.set_dof_velocities(joint_velocities)
    robot.set_dof_position_targets(joint_positions)
    robot.set_dof_velocity_targets(zero)
    robot.set_dof_efforts(zero)
    if root_position is not None or root_orientation is not None:
        robot.set_world_poses(positions=root_position, orientations=root_orientation, rotation_format="xyzw")
    robot.set_velocities(linear_velocities=root_linear, angular_velocities=root_angular)
