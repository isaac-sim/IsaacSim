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

"""Operational-space effort control with sensor-frame wrench feedback."""

from __future__ import annotations

from pathlib import Path
from typing import TYPE_CHECKING

import carb
import numpy as np
import warp as wp
from isaacsim.robot_motion.experimental.motion_generation import (
    BaseController,
    RobotSpec,
    RobotState,
    SignalKey,
    SpatialState,
    check_robot_state_specs,
)

if TYPE_CHECKING:
    import newton
    import pxr.Gf
    import pxr.Usd


@wp.kernel
def _sensor_wrench_to_world(
    body_q: wp.array[wp.transform],
    tool_body: int,
    tool_pose_body: wp.transform,
    sensor_pose_tcp: wp.transform,
    measured_sensor: wp.array[wp.spatial_vector],
    measured_world: wp.array[wp.spatial_vector],
) -> None:
    tool_world = body_q[tool_body] * tool_pose_body
    sensor_world = tool_world * sensor_pose_tcp
    rotation = wp.transform_get_rotation(sensor_world)
    force = wp.quat_rotate(rotation, wp.spatial_top(measured_sensor[0]))
    moment = wp.quat_rotate(rotation, wp.spatial_bottom(measured_sensor[0]))
    offset = wp.transform_get_translation(sensor_world) - wp.transform_get_translation(tool_world)

    # Shift the sensor-origin moment to the TCP; both components now use world axes.
    measured_world[0] = wp.spatial_vector(force, moment + wp.cross(offset, force))


@wp.kernel
def _desired_wrench_to_world(
    operational_frame: wp.array[wp.transform],
    desired_operational: wp.array[wp.spatial_vector],
    desired_world: wp.array[wp.spatial_vector],
) -> None:
    rotation = wp.transform_get_rotation(operational_frame[0])

    # Desired moments are already about the TCP, so only rotate their components.
    desired_world[0] = wp.spatial_vector(
        wp.quat_rotate(rotation, wp.spatial_top(desired_operational[0])),
        wp.quat_rotate(rotation, wp.spatial_bottom(desired_operational[0])),
    )


def _read_rigid_transform(matrix: pxr.Gf.Matrix4d, label: str) -> wp.transform:
    """Convert a USD row-vector transform to Warp, rejecting scale and shear."""
    rotation = np.asarray(matrix)[:3, :3]
    if (
        not np.all(np.isfinite(matrix))
        or not np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-6)
        or not np.isclose(np.linalg.det(rotation), 1.0)
    ):
        raise ValueError(f"The {label} transform must be rigid, without scale or shear.")
    quaternion = matrix.ExtractRotationQuat()
    return wp.transform(
        wp.vec3(*matrix.ExtractTranslation()), wp.quat(*quaternion.GetImaginary(), quaternion.GetReal())
    )


def _copy_site_vector(
    sites: SpatialState | None, name: str, port: wp.array, *, wrench: bool, optional: bool = False
) -> bool:
    """Pack force/moment or linear/angular velocity fields in Newton's linear-first order."""
    fields = (
        (("force", "forces"), ("moment", "moments"))
        if wrench
        else (("linear_velocity", "linear_velocities"), ("angular_velocity", "angular_velocities"))
    )
    if wrench and sites is not None and name in sites.force_position_names:
        raise ValueError("Supply resultant moments about the site origin, without force_positions.")
    vector = np.zeros(6, dtype=np.float32)
    for index, (field, values_name) in enumerate(fields):
        names = [] if sites is None else getattr(sites, f"{field}_names")
        if name not in names:
            if optional:
                continue
            carb.log_warn(f"Operational-space control requires {field} data for site {name!r}.")
            return False
        vector[3 * index : 3 * index + 3] = getattr(sites, values_name).numpy()[names.index(name)]
    port.assign(vector.reshape(1, 6))
    return True


class OperationalSpaceController(BaseController):
    """Control one tool pose and wrench through selected joint efforts.

    Desired site positions, orientations, and twists are expressed in the operational
    frame; orientations use scalar-first quaternions. Desired forces and moments use
    the operational axes, with moments about the TCP. Measured forces and moments
    use the sensor axes and sensor origin, identified by ``sensor_site_name``.
    ``sensor_pose_tcp`` is the constant pose of that sensor in TCP coordinates.
    Twists are relative to the operational frame, treated as stationary for each call.
    Forces use newtons and moments use newton-meters.

    Measured wrenches must use the sign of the load transmitted from the wrist into
    the tool (the tool's action on the environment). Readings are assumed to be
    contact wrenches; this controller performs no payload compensation. No sensor
    is created by this class. Supply resultant moments about the stated origins;
    separate force application positions are not supported.

    Joint measurements cover the whole model. The model must contain one fixed-base
    articulation with scalar moving joints and unique moving-joint leaf names.
    Keep its structure and dynamics parameters unchanged for the controller lifetime.
    Null-space posture positions and optional velocities come from target joints.
    Missing target twists and null-space velocities mean zero. Both pose fields and
    both wrench fields are required when their respective inputs are used.

    Construction captures dynamics and frame conversions on CPU and CUDA. State validation
    and input copies run outside the graph. Outputs are independent joint-effort states.
    This is a stateless effort controller: it does not integrate a desired trajectory.

    Pass a caller-created ``SignalKey`` instead of a constant to select a live gain or frame.
    Declare that key in ``robot_spec.signals`` and supply its value through ``setpoint_state``
    on every forward call. Signals use ``wp.float32`` on the model device with a leading robot
    dimension. Per-robot shapes are ``(6,)`` for motion/wrench gains, ``(7,)`` for the operational
    pose, ``(4,)`` for selection quaternions, and ``(len(controlled_joint_names),)`` for posture gains.
    Pose components are translation XYZ followed by quaternion XYZW; selection quaternions also
    use XYZW. Six-axis gains use linear XYZ followed by angular XYZ. Posture gains follow
    controlled-joint order. For gain and frame arguments, ``None`` is only valid for inputs disabled by their feature flags.

    Args:
        robot_spec: Shared joint and site interface.
        model: Dynamics model containing the tool site.
        controlled_joint_names: Ordered moving joints to control; defines per-joint gain order.
        tool_site_name: Exact model site leaf name, declared in the spec.
        motion_stiffness: Scalar, six-axis spatial vector, or one-element spatial-vector array;
            a ``SignalKey`` selects a live gain. Units are 1/s² with inertia decoupling, otherwise force/position.
        motion_damping: Motion velocity gain, same format; units are 1/s with inertia decoupling,
            otherwise force/velocity. A ``SignalKey`` selects a live gain.
        sensor_site_name: Spec site holding measured wrench; ``None`` uses the tool site.
        sensor_pose_tcp: Fixed sensor pose in TCP coordinates, with Warp's scalar-last quaternion.
            This locates the measurement origin, not the operational frame.
        operational_frame_pose_world: Operational frame world pose, a transform or one-element array;
            a ``SignalKey`` selects a live pose.
        use_inertia_decoupling: Enable operational-space inertia compensation.
        use_partial_inertia_decoupling: Ignore translation/rotation inertia coupling.
        use_gravity_compensation: Add model gravity compensation.
        use_wrench_feedforward: Apply the desired wrench as feedforward.
        use_wrench_feedback: Add proportional correction from the measured sensor wrench.
        use_motion_wrench_projection: Project the motion wrench again after inertia decoupling.
        motion_selection_axes: Six motion weights in the selection frames; requires wrench control.
        wrench_selection_axes: Six wrench weights in the selection frames; required with wrench control.
        wrench_stiffness: Scalar or six-axis wrench feedback gain; a ``SignalKey`` selects a live gain.
        linear_selection_frame_operational: Force selection orientation relative to the operational
            frame; a ``SignalKey`` selects a live quaternion.
        angular_selection_frame_operational: Moment selection orientation, same format and convention.
        use_null_space_control: Enable a secondary posture task; Newton requires more than six controlled DOFs.
        null_space_stiffness: Scalar or per-joint posture gain; a ``SignalKey`` selects a live gain.
        null_space_damping: Scalar or per-joint posture damping; a ``SignalKey`` selects a live gain.

    Raises:
        TypeError: If the spec or Newton arguments have invalid types.
        ValueError: If topology, site selection, transforms, signal declarations, or Newton options are invalid.

    Example:

        .. code-block:: python

            controller = OperationalSpaceController(
                robot_spec=spec, model=model, controlled_joint_names=arm_joints,
                tool_site_name="tool", motion_stiffness=100.0, motion_damping=20.0,
            )
            desired = controller.forward(estimated_state=measured, setpoint_state=target, t=0.0)
            if desired is not None:
                print(desired.joints.effort_names, desired.joints.efforts.numpy())

        To update a gain on every step, pass a declared signal key to the constructor.

        .. code-block:: python

            gain = SignalKey("tracking_gain", wp.float32, (6,))
            spec = RobotSpec(joint_space=joint_names, site_space=["tool"], signals=[gain])
            controller = OperationalSpaceController(
                robot_spec=spec, model=model, controlled_joint_names=arm_joints,
                tool_site_name="tool", motion_stiffness=gain, motion_damping=20.0,
            )
            target = spec.state(
                sites=spec.spatial_state(
                    names=["tool"], positions=target_positions, orientations=target_orientations,
                ),
                tracking_gain=wp.full((1, 6), 100.0, dtype=wp.float32, device=model.device),
            )
            desired = controller.forward(estimated_state=measured, setpoint_state=target, t=0.0)
            if desired is not None:
                print(desired.joints.efforts.numpy())
    """

    def __init__(
        self,
        *,
        robot_spec: RobotSpec,
        model: newton.Model,
        controlled_joint_names: list[str],
        tool_site_name: str,
        motion_stiffness: float | wp.spatial_vector | wp.array | SignalKey,
        motion_damping: float | wp.spatial_vector | wp.array | SignalKey,
        sensor_site_name: str | None = None,
        sensor_pose_tcp: wp.transform = wp.transform(wp.vec3(0.0, 0.0, 0.0), wp.quat(0.0, 0.0, 0.0, 1.0)),
        operational_frame_pose_world: wp.transform | wp.array | SignalKey = wp.transform(
            wp.vec3(0.0, 0.0, 0.0), wp.quat(0.0, 0.0, 0.0, 1.0)
        ),
        use_inertia_decoupling: bool = True,
        use_partial_inertia_decoupling: bool = False,
        use_gravity_compensation: bool = True,
        use_wrench_feedforward: bool = False,
        use_wrench_feedback: bool = False,
        use_motion_wrench_projection: bool = False,
        motion_selection_axes: wp.spatial_vector | wp.array | None = None,
        wrench_selection_axes: wp.spatial_vector | wp.array | None = None,
        wrench_stiffness: float | wp.spatial_vector | wp.array | SignalKey | None = None,
        linear_selection_frame_operational: wp.quat | wp.array | SignalKey = wp.quat(0.0, 0.0, 0.0, 1.0),
        angular_selection_frame_operational: wp.quat | wp.array | SignalKey = wp.quat(0.0, 0.0, 0.0, 1.0),
        use_null_space_control: bool = False,
        null_space_stiffness: float | wp.array | SignalKey | None = None,
        null_space_damping: float | wp.array | SignalKey | None = None,
    ) -> None:
        from newton import ShapeFlags
        from newton.controllers import ControllerOperationalSpace

        if not isinstance(robot_spec, RobotSpec):
            raise TypeError("robot_spec must be a RobotSpec.")
        if model.articulation_count != 1:
            raise ValueError("The model must contain exactly one articulation.")
        coord_counts = np.diff(model.joint_q_start.numpy())
        dof_counts = np.diff(model.joint_qd_start.numpy())
        if not np.array_equal(coord_counts, dof_counts) or np.any(dof_counts > 1):
            raise ValueError("Only fixed-base models with scalar moving joints are supported.")
        self._joint_names = [
            label.rsplit("/", 1)[-1] for label, count in zip(model.joint_label, dof_counts, strict=True) if count == 1
        ]
        if len(set(self._joint_names)) != len(self._joint_names):
            raise ValueError("Model moving joints must have unique leaf names.")
        missing = set(self._joint_names) - set(robot_spec.joint_space)
        if missing:
            raise ValueError(f"Model joints are missing from robot_spec.joint_space: {sorted(missing)}.")
        if len(set(controlled_joint_names)) != len(controlled_joint_names):
            raise ValueError("controlled_joint_names must be unique to preserve the output mapping.")
        unknown = set(controlled_joint_names) - set(self._joint_names)
        if unknown:
            raise ValueError(f"Controlled joints are not moving model joints: {sorted(unknown)}.")
        if tool_site_name not in robot_spec.site_space:
            raise ValueError("tool_site_name must be declared in robot_spec.site_space.")

        # Resolve exact joint and site names to indices, avoiding pattern matching in Newton.
        joint_indices = dict(zip(self._joint_names, np.flatnonzero(dof_counts == 1).tolist(), strict=True))
        selected_joints = [joint_indices[name] for name in controlled_joint_names]
        sites = [
            i
            for i, (label, flags) in enumerate(zip(model.shape_label, model.shape_flags.numpy(), strict=True))
            if flags & int(ShapeFlags.SITE) and label.rsplit("/", 1)[-1] == tool_site_name
        ]
        if len(sites) != 1:
            raise ValueError(f"Expected exactly one model site named {tool_site_name!r}; found {len(sites)}.")
        sensor_name = tool_site_name if sensor_site_name is None else sensor_site_name
        if use_wrench_feedback and sensor_name not in robot_spec.site_space:
            raise ValueError("sensor_site_name must be declared in robot_spec.site_space for wrench feedback.")
        self._robot_spec = robot_spec
        self._model = model
        self._controlled_joint_names = list(controlled_joint_names)
        self._tool_site_name = tool_site_name
        self._sensor_site_name = sensor_name
        self._controller = ControllerOperationalSpace(
            model=model,
            joints=selected_joints,
            tool_sites=sites,
            motion_stiffness=None if isinstance(motion_stiffness, SignalKey) else motion_stiffness,
            motion_damping=None if isinstance(motion_damping, SignalKey) else motion_damping,
            operational_frame_pose_world=(
                None if isinstance(operational_frame_pose_world, SignalKey) else operational_frame_pose_world
            ),
            use_inertia_decoupling=use_inertia_decoupling,
            use_partial_inertia_decoupling=use_partial_inertia_decoupling,
            use_gravity_compensation=use_gravity_compensation,
            use_wrench_feedforward=use_wrench_feedforward,
            use_wrench_feedback=use_wrench_feedback,
            use_motion_wrench_projection=use_motion_wrench_projection,
            motion_selection_axes=motion_selection_axes,
            wrench_selection_axes=wrench_selection_axes,
            wrench_stiffness=None if isinstance(wrench_stiffness, SignalKey) else wrench_stiffness,
            linear_selection_frame_operational=(
                None
                if isinstance(linear_selection_frame_operational, SignalKey)
                else linear_selection_frame_operational
            ),
            angular_selection_frame_operational=(
                None
                if isinstance(angular_selection_frame_operational, SignalKey)
                else angular_selection_frame_operational
            ),
            use_null_space_control=use_null_space_control,
            null_space_stiffness=None if isinstance(null_space_stiffness, SignalKey) else null_space_stiffness,
            null_space_damping=None if isinstance(null_space_damping, SignalKey) else null_space_damping,
        )
        self._input = self._controller.input()
        self._output = self._controller.output()

        self._live_inputs = {}
        for name, value in (
            ("motion_stiffness", motion_stiffness),
            ("motion_damping", motion_damping),
            ("wrench_stiffness", wrench_stiffness),
            ("null_space_stiffness", null_space_stiffness),
            ("null_space_damping", null_space_damping),
            ("operational_frame_pose_world", operational_frame_pose_world),
            ("linear_selection_frame_operational", linear_selection_frame_operational),
            ("angular_selection_frame_operational", angular_selection_frame_operational),
        ):
            port = getattr(self._input, name)
            if port is None:
                if isinstance(value, SignalKey):
                    raise ValueError(f"{name} does not support a signal when its input is disabled.")
                continue
            if not isinstance(value, SignalKey):
                raise ValueError(f"{name} requires a constant value or a SignalKey.")
            shape = (port.view(wp.float32).size,)
            if value.dtype != wp.float32 or value.shape != shape:
                raise ValueError(f"{name} signal must have dtype wp.float32 and shape {shape}.")
            if robot_spec.signals.get(value.name) != value:
                raise ValueError(f"{name} signal {value.name!r} must be declared in robot_spec.signals.")
            self._live_inputs[name] = value

        # Wrench conversion needs the operational frame in an array, whether fixed or live.
        if self._input.desired_wrench_world is not None:
            if isinstance(operational_frame_pose_world, SignalKey):
                self._operational_frame = self._input.operational_frame_pose_world
            elif isinstance(operational_frame_pose_world, wp.array):

                # Snapshot the fixed frame, matching the dynamics controller's constructor semantics.
                self._operational_frame = wp.clone(operational_frame_pose_world)
            else:
                self._operational_frame = wp.array(
                    [operational_frame_pose_world], dtype=wp.transform, device=model.device
                )
            self._desired_wrench = wp.zeros_like(self._input.desired_wrench_world)
        if self._input.measured_wrench_world is not None:
            if not isinstance(sensor_pose_tcp, wp.transform):
                raise TypeError("sensor_pose_tcp must be a Warp transform.")
            sensor_values = np.asarray(sensor_pose_tcp, dtype=float)
            if not np.all(np.isfinite(sensor_values)) or not np.isclose(np.linalg.norm(sensor_values[3:]), 1.0):
                raise ValueError("sensor_pose_tcp must be finite with a unit quaternion.")
            self._sensor_pose_tcp = wp.transform(*sensor_values.tolist())
            self._tool_body = int(model.shape_body.numpy()[sites[0]])
            self._tool_pose_body = wp.transform(*model.shape_transform.numpy()[sites[0]].tolist())
            self._sensor_wrench = wp.zeros_like(self._input.measured_wrench_world)
            self._sensor_state = model.state()

        # Capture on CPU or CUDA; each forward call fills these buffers before replay.
        with wp.ScopedDevice(model.device), wp.ScopedCapture() as capture:
            self._step()
        self._graph = capture.graph

    @classmethod
    def from_usd_stage(
        cls,
        *,
        stage: pxr.Usd.Stage,
        prim_path: str,
        tool_prim_path: str,
        robot_spec: RobotSpec,
        controlled_joint_names: list[str],
        motion_stiffness: float | wp.spatial_vector | wp.array | SignalKey,
        motion_damping: float | wp.spatial_vector | wp.array | SignalKey,
        operational_frame_pose_world: wp.transform | wp.array | SignalKey = wp.transform(
            wp.vec3(0.0, 0.0, 0.0), wp.quat(0.0, 0.0, 0.0, 1.0)
        ),
        use_inertia_decoupling: bool = True,
        use_partial_inertia_decoupling: bool = False,
        use_gravity_compensation: bool = True,
        use_wrench_feedforward: bool = False,
        use_wrench_feedback: bool = False,
        use_motion_wrench_projection: bool = False,
        motion_selection_axes: wp.spatial_vector | wp.array | None = None,
        wrench_selection_axes: wp.spatial_vector | wp.array | None = None,
        wrench_stiffness: float | wp.spatial_vector | wp.array | SignalKey | None = None,
        linear_selection_frame_operational: wp.quat | wp.array | SignalKey = wp.quat(0.0, 0.0, 0.0, 1.0),
        angular_selection_frame_operational: wp.quat | wp.array | SignalKey = wp.quat(0.0, 0.0, 0.0, 1.0),
        use_null_space_control: bool = False,
        null_space_stiffness: float | wp.array | SignalKey | None = None,
        null_space_damping: float | wp.array | SignalKey | None = None,
        sensor_prim_path: str | None = None,
        gravity: tuple[float, float, float] | None = None,
        device: str | None = None,
    ) -> OperationalSpaceController:
        """Import a robot and create an internal site from an existing tool-frame prim.

        The tool prim may be an ordinary transform beneath an imported rigid body.
        Its leaf name identifies the site in ``robot_spec.site_space``. Import
        includes unsaved edits but never modifies the stage. The stage must use
        meters and kilograms. World placement and stage axes are preserved.
        Tool and body transforms must be rigid, without scale or shear.
        Author the tool frame before construction; subsequent USD edits are not tracked.

        Args:
            stage: Open USD stage.
            prim_path: Absolute path enclosing the complete articulation.
            tool_prim_path: Absolute path to the tool frame within the robot subtree.
            robot_spec: Shared joint and site interface.
            controlled_joint_names: Ordered joints to control.
            motion_stiffness: Scalar, six-axis spatial vector, or one-element spatial-vector array;
                a ``SignalKey`` selects a live gain. Units are 1/s² with inertia decoupling, otherwise force/position.
            motion_damping: Motion velocity gain, same format; units are 1/s with inertia decoupling,
                otherwise force/velocity. A ``SignalKey`` selects a live gain.
            operational_frame_pose_world: Operational frame world pose, a transform or one-element array;
                a ``SignalKey`` selects a live pose.
            use_inertia_decoupling: Enable operational-space inertia compensation.
            use_partial_inertia_decoupling: Ignore translation/rotation inertia coupling.
            use_gravity_compensation: Add model gravity compensation.
            use_wrench_feedforward: Apply the desired wrench as feedforward.
            use_wrench_feedback: Add proportional correction from the measured sensor wrench.
            use_motion_wrench_projection: Project the motion wrench again after inertia decoupling.
            motion_selection_axes: Six motion weights in the selection frames; requires wrench control.
            wrench_selection_axes: Six wrench weights in the selection frames; required with wrench control.
            wrench_stiffness: Scalar or six-axis wrench feedback gain; a ``SignalKey`` selects a live gain.
            linear_selection_frame_operational: Force selection orientation relative to the operational
                frame; a ``SignalKey`` selects a live quaternion.
            angular_selection_frame_operational: Moment selection orientation, same format and convention.
            use_null_space_control: Enable a secondary posture task; Newton requires more than six controlled DOFs.
            null_space_stiffness: Scalar or per-joint posture gain; a ``SignalKey`` selects a live gain.
            null_space_damping: Scalar or per-joint posture damping; a ``SignalKey`` selects a live gain.
            sensor_prim_path: Sensor frame rigidly connected to the tool; ``None`` uses the tool frame.
                Its leaf name identifies the measured wrench site in the spec.
            gravity: Optional world acceleration in m/s²; otherwise read from the stage physics scene.
            device: Warp device for the imported model.

        Returns:
            Controller owning the imported model and generated tool site.

        Raises:
            ValueError: If paths, units, tool transform, owning body, or model are unsupported.

        Example:

            .. code-block:: python

                controller = OperationalSpaceController.from_usd_stage(
                    stage=stage, prim_path="/World/Robot", tool_prim_path="/World/Robot/hand/tool",
                    robot_spec=spec, controlled_joint_names=joint_names, motion_stiffness=100.0, motion_damping=20.0,
                )
                print(controller.robot_spec is spec)
                # True
        """
        from newton import JointType, ModelBuilder
        from pxr import Sdf, UsdGeom, UsdPhysics

        root = Sdf.Path(prim_path)
        tool_path = Sdf.Path(tool_prim_path)
        if not root.IsAbsolutePath() or not root.IsPrimPath() or not stage.GetPrimAtPath(root):
            raise ValueError(f"Robot prim does not exist at an absolute prim path: {prim_path!r}.")
        tool = stage.GetPrimAtPath(tool_path)
        if not tool_path.IsAbsolutePath() or not tool_path.IsPrimPath() or not tool_path.HasPrefix(root) or not tool:
            raise ValueError("tool_prim_path must identify a prim inside the robot subtree.")
        if not UsdGeom.Xformable(tool):
            raise ValueError("The tool prim must be transformable.")
        if not np.isclose(UsdGeom.GetStageMetersPerUnit(stage), 1.0) or not np.isclose(
            UsdPhysics.GetStageKilogramsPerUnit(stage), 1.0
        ):
            raise ValueError("USD controller import requires stage units of meters and kilograms.")

        up_axis = str(UsdGeom.GetStageUpAxis(stage))
        if gravity is None:
            # Physics scenes commonly live outside the selected robot subtree.
            scenes = [UsdPhysics.Scene(prim) for prim in stage.Traverse() if prim.IsA(UsdPhysics.Scene)]
            if len(scenes) > 1:
                raise ValueError("Multiple physics scenes require an explicit gravity vector.")
            direction = np.array([0.0, -1.0, 0.0] if up_axis == "Y" else [0.0, 0.0, -1.0])
            magnitude = 9.81
            if scenes:
                authored_direction = np.asarray(scenes[0].GetGravityDirectionAttr().Get(), dtype=float)
                if np.linalg.norm(authored_direction) > 0:
                    direction = authored_direction / np.linalg.norm(authored_direction)
                authored_magnitude = scenes[0].GetGravityMagnitudeAttr().Get()
                if authored_magnitude >= 0:
                    magnitude = authored_magnitude
            gravity = tuple(direction * magnitude)
        if np.shape(gravity) != (3,) or not np.all(np.isfinite(gravity)):
            raise ValueError("gravity must contain three finite acceleration values.")

        builder = ModelBuilder(up_axis=up_axis)
        imported = builder.add_usd(
            stage,
            root_path=prim_path,
            apply_up_axis_from_stage=True,
            load_sites=False,
            load_visual_shapes=False,
            load_static_visual_shapes=False,
        )

        # The import map identifies actual model bodies, including fixed links.
        body_prim = tool
        while body_prim and str(body_prim.GetPath()) not in imported["path_body_map"]:
            body_prim = body_prim.GetParent()
        if not body_prim or not body_prim.GetPath().HasPrefix(root):
            raise ValueError("The tool prim must belong to an imported robot rigid body.")
        body_index = imported["path_body_map"][str(body_prim.GetPath())]
        cache = UsdGeom.XformCache()
        body_world = cache.GetLocalToWorldTransform(body_prim)
        relative = cache.GetLocalToWorldTransform(tool) * body_world.GetInverse()

        tool_pose = _read_rigid_transform(relative, "tool relative")
        _read_rigid_transform(body_world, "body world")
        tool_name = tool.GetName()
        builder.add_site(body_index, label=tool_name, xform=tool_pose)
        sensor_name = tool_name
        sensor_pose = wp.transform(wp.vec3(0.0, 0.0, 0.0), wp.quat(0.0, 0.0, 0.0, 1.0))
        if sensor_prim_path is not None:
            sensor_path = Sdf.Path(sensor_prim_path)
            sensor = stage.GetPrimAtPath(sensor_path)
            if (
                not sensor_path.IsAbsolutePath()
                or not sensor_path.IsPrimPath()
                or not sensor_path.HasPrefix(root)
                or not sensor
                or not UsdGeom.Xformable(sensor)
            ):
                raise ValueError("sensor_prim_path must identify a transformable prim inside the robot subtree.")
            sensor_body = sensor
            while sensor_body and str(sensor_body.GetPath()) not in imported["path_body_map"]:
                sensor_body = sensor_body.GetParent()
            if not sensor_body or not sensor_body.GetPath().HasPrefix(root):
                raise ValueError("The sensor must belong to an imported robot rigid body.")
            sensor_index = imported["path_body_map"][str(sensor_body.GetPath())]

            # Fixed joints may separate the wrist sensor from the tool's rigid body.
            connected = {body_index}
            for _ in range(builder.body_count):
                previous = len(connected)
                for parent, child, kind in zip(
                    builder.joint_parent, builder.joint_child, builder.joint_type, strict=True
                ):
                    if kind == JointType.FIXED and parent >= 0 and (parent in connected or child in connected):
                        connected.update((parent, child))
                if len(connected) == previous:
                    break
            if sensor_index not in connected:
                raise ValueError("The sensor and tool frames must be connected only by fixed joints.")
            sensor_pose = _read_rigid_transform(
                cache.GetLocalToWorldTransform(sensor) * cache.GetLocalToWorldTransform(tool).GetInverse(),
                "sensor relative to tool",
            )
            sensor_name = sensor.GetName()

        # Both the simulator and the internal dynamics model must use the same gravity.
        builder.gravity = wp.vec3(*gravity)
        return cls(
            robot_spec=robot_spec,
            model=builder.finalize(device=device),
            controlled_joint_names=controlled_joint_names,
            tool_site_name=tool_name,
            sensor_site_name=sensor_name,
            sensor_pose_tcp=sensor_pose,
            motion_stiffness=motion_stiffness,
            motion_damping=motion_damping,
            operational_frame_pose_world=operational_frame_pose_world,
            use_inertia_decoupling=use_inertia_decoupling,
            use_partial_inertia_decoupling=use_partial_inertia_decoupling,
            use_gravity_compensation=use_gravity_compensation,
            use_wrench_feedforward=use_wrench_feedforward,
            use_wrench_feedback=use_wrench_feedback,
            use_motion_wrench_projection=use_motion_wrench_projection,
            motion_selection_axes=motion_selection_axes,
            wrench_selection_axes=wrench_selection_axes,
            wrench_stiffness=wrench_stiffness,
            linear_selection_frame_operational=linear_selection_frame_operational,
            angular_selection_frame_operational=angular_selection_frame_operational,
            use_null_space_control=use_null_space_control,
            null_space_stiffness=null_space_stiffness,
            null_space_damping=null_space_damping,
        )

    @classmethod
    def from_usd_file(
        cls,
        *,
        file_path: str | Path,
        prim_path: str,
        tool_prim_path: str,
        robot_spec: RobotSpec,
        controlled_joint_names: list[str],
        motion_stiffness: float | wp.spatial_vector | wp.array | SignalKey,
        motion_damping: float | wp.spatial_vector | wp.array | SignalKey,
        operational_frame_pose_world: wp.transform | wp.array | SignalKey = wp.transform(
            wp.vec3(0.0, 0.0, 0.0), wp.quat(0.0, 0.0, 0.0, 1.0)
        ),
        use_inertia_decoupling: bool = True,
        use_partial_inertia_decoupling: bool = False,
        use_gravity_compensation: bool = True,
        use_wrench_feedforward: bool = False,
        use_wrench_feedback: bool = False,
        use_motion_wrench_projection: bool = False,
        motion_selection_axes: wp.spatial_vector | wp.array | None = None,
        wrench_selection_axes: wp.spatial_vector | wp.array | None = None,
        wrench_stiffness: float | wp.spatial_vector | wp.array | SignalKey | None = None,
        linear_selection_frame_operational: wp.quat | wp.array | SignalKey = wp.quat(0.0, 0.0, 0.0, 1.0),
        angular_selection_frame_operational: wp.quat | wp.array | SignalKey = wp.quat(0.0, 0.0, 0.0, 1.0),
        use_null_space_control: bool = False,
        null_space_stiffness: float | wp.array | SignalKey | None = None,
        null_space_damping: float | wp.array | SignalKey | None = None,
        sensor_prim_path: str | None = None,
        gravity: tuple[float, float, float] | None = None,
        device: str | None = None,
    ) -> OperationalSpaceController:
        """Open a USD file and delegate to ``from_usd_stage``.

        Args:
            file_path: USD file to open using the USD asset resolver.
            prim_path: Absolute path enclosing the articulation.
            tool_prim_path: Absolute path to the tool frame within the robot subtree.
            robot_spec: Shared joint and site interface.
            controlled_joint_names: Ordered joints to control.
            motion_stiffness: Scalar, six-axis spatial vector, or one-element spatial-vector array;
                a ``SignalKey`` selects a live gain. Units are 1/s² with inertia decoupling, otherwise force/position.
            motion_damping: Motion velocity gain, same format; units are 1/s with inertia decoupling,
                otherwise force/velocity. A ``SignalKey`` selects a live gain.
            operational_frame_pose_world: Operational frame world pose, a transform or one-element array;
                a ``SignalKey`` selects a live pose.
            use_inertia_decoupling: Enable operational-space inertia compensation.
            use_partial_inertia_decoupling: Ignore translation/rotation inertia coupling.
            use_gravity_compensation: Add model gravity compensation.
            use_wrench_feedforward: Apply the desired wrench as feedforward.
            use_wrench_feedback: Add proportional correction from the measured sensor wrench.
            use_motion_wrench_projection: Project the motion wrench again after inertia decoupling.
            motion_selection_axes: Six motion weights in the selection frames; requires wrench control.
            wrench_selection_axes: Six wrench weights in the selection frames; required with wrench control.
            wrench_stiffness: Scalar or six-axis wrench feedback gain; a ``SignalKey`` selects a live gain.
            linear_selection_frame_operational: Force selection orientation relative to the operational
                frame; a ``SignalKey`` selects a live quaternion.
            angular_selection_frame_operational: Moment selection orientation, same format and convention.
            use_null_space_control: Enable a secondary posture task; Newton requires more than six controlled DOFs.
            null_space_stiffness: Scalar or per-joint posture gain; a ``SignalKey`` selects a live gain.
            null_space_damping: Scalar or per-joint posture damping; a ``SignalKey`` selects a live gain.
            sensor_prim_path: Sensor frame rigidly connected to the tool; ``None`` uses the tool frame.
                Its leaf name identifies the measured wrench site in the spec.
            gravity: Optional world acceleration in m/s²; otherwise read from the stage physics scene.
            device: Warp device for the imported model.

        Returns:
            Controller owning the imported model and generated tool site.

        Raises:
            ValueError: If the file cannot be opened or the robot/tool frame is unsupported.

        Example:

            .. code-block:: python

                controller = OperationalSpaceController.from_usd_file(
                    file_path="robot.usda", prim_path="/Robot", tool_prim_path="/Robot/hand/tool",
                    robot_spec=spec, controlled_joint_names=joint_names, motion_stiffness=100.0, motion_damping=20.0,
                )
                print(controller.robot_spec is spec)
                # True
        """
        from pxr import Tf, Usd

        try:
            stage = Usd.Stage.Open(str(file_path))
        except Tf.ErrorException as error:
            raise ValueError(f"Cannot open USD file: {file_path}.") from error
        if stage is None:
            raise ValueError(f"Cannot open USD file: {file_path}.")
        return cls.from_usd_stage(
            stage=stage,
            prim_path=prim_path,
            tool_prim_path=tool_prim_path,
            sensor_prim_path=sensor_prim_path,
            gravity=gravity,
            robot_spec=robot_spec,
            controlled_joint_names=controlled_joint_names,
            device=device,
            motion_stiffness=motion_stiffness,
            motion_damping=motion_damping,
            operational_frame_pose_world=operational_frame_pose_world,
            use_inertia_decoupling=use_inertia_decoupling,
            use_partial_inertia_decoupling=use_partial_inertia_decoupling,
            use_gravity_compensation=use_gravity_compensation,
            use_wrench_feedforward=use_wrench_feedforward,
            use_wrench_feedback=use_wrench_feedback,
            use_motion_wrench_projection=use_motion_wrench_projection,
            motion_selection_axes=motion_selection_axes,
            wrench_selection_axes=wrench_selection_axes,
            wrench_stiffness=wrench_stiffness,
            linear_selection_frame_operational=linear_selection_frame_operational,
            angular_selection_frame_operational=angular_selection_frame_operational,
            use_null_space_control=use_null_space_control,
            null_space_stiffness=null_space_stiffness,
            null_space_damping=null_space_damping,
        )

    @property
    def robot_spec(self) -> RobotSpec:
        """Return the shared robot interface.

        Returns:
            The spec supplied at construction.

        Example:

            .. code-block:: python

                print(controller.robot_spec is spec)
                # True
        """
        return self._robot_spec

    def reset(
        self,
        *,
        estimated_state: RobotState | None = None,
        setpoint_state: RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> bool:
        """Validate state specs; this effort controller has no trajectory to reset.

        Args:
            estimated_state: Optional measured state.
            setpoint_state: Optional target state.
            t: Unused interface timestamp.
            **kwargs: Unused arguments accepted for BaseController compatibility.

        Returns:
            Whether the supplied states use this controller's spec.

        Example:

            .. code-block:: python

                print(controller.reset(t=0.0))
                # True
        """
        return check_robot_state_specs(self.robot_spec, estimated_state, setpoint_state)

    def forward(
        self,
        *,
        estimated_state: RobotState | None = None,
        setpoint_state: RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> RobotState | None:
        """Compute selected joint efforts from full measured joints and a tool target.

        Args:
            estimated_state: All moving-joint positions and velocities, plus sensor-local forces
                and moments at the sensor site when wrench feedback is enabled.
            setpoint_state: Tool pose and optional twist in operational coordinates; desired forces
                and moments about the TCP in operational axes when wrench control is enabled.
                Null-space control additionally requires controlled-joint posture positions.
                Include all configured live signals in this state.
            t: Unused interface timestamp.
            **kwargs: Unused arguments accepted for BaseController compatibility.

        Returns:
            Independent joint efforts, or ``None`` for incompatible specs or missing required data.
            Optional twist and posture velocity fields default to zero on each call.

        Raises:
            ValueError: If a live signal is on a different device from the model,
                or a wrench supplies a separate force application position.

        Example:

            .. code-block:: python

                command = controller.forward(estimated_state=measured, setpoint_state=target, t=0.0)
                if command is not None:
                    print(command.joints.effort_names, command.joints.efforts.numpy())
        """
        if not check_robot_state_specs(self.robot_spec, estimated_state, setpoint_state):
            return None
        if (
            estimated_state is None
            or estimated_state.joints is None
            or setpoint_state is None
            or setpoint_state.sites is None
        ):
            carb.log_warn("Operational-space control requires measured joints and a target site state.")
            return None

        if not self._copy_measurements(estimated_state):
            return None
        if not self._copy_targets(setpoint_state):
            return None
        if not self._copy_live_inputs(setpoint_state):
            return None

        wp.capture_launch(self._graph)
        return self.robot_spec.joint_state(
            names=self._controlled_joint_names,
            efforts=self._output.joint_f,
            as_robot_state=True,
        )

    def _copy_measurements(self, estimated_state: RobotState) -> bool:
        """Copy full joint measurements in model order and the optional sensor-local wrench."""
        for names, values, port in (
            (estimated_state.joints.position_names, estimated_state.joints.positions, self._input.joint_q),
            (estimated_state.joints.velocity_names, estimated_state.joints.velocities, self._input.joint_qd),
        ):
            if not set(self._joint_names).issubset(names):
                carb.log_warn("Operational-space control requires positions and velocities for every model joint.")
                return False
            port.assign(values.numpy()[[names.index(name) for name in self._joint_names]])

        if self._input.measured_wrench_world is not None:
            if not _copy_site_vector(estimated_state.sites, self._sensor_site_name, self._sensor_wrench, wrench=True):
                return False
        return True

    def _copy_targets(self, setpoint_state: RobotState) -> bool:
        """Pack the operational-space tool target and optional controlled-joint posture target."""
        target = setpoint_state.sites
        if self._tool_site_name not in target.position_names or self._tool_site_name not in target.orientation_names:
            carb.log_warn("Operational-space control requires the tool's target position and orientation.")
            return False
        position = target.positions.numpy()[target.position_names.index(self._tool_site_name)]
        orientation = target.orientations.numpy()[target.orientation_names.index(self._tool_site_name)]
        norm = np.linalg.norm(orientation)
        if not np.all(np.isfinite(position)) or not np.isfinite(norm) or norm == 0:
            carb.log_warn("Operational-space control requires a finite pose and nonzero quaternion.")
            return False
        orientation = orientation / norm

        # State quaternions are scalar-first; Warp transforms use scalar-last quaternions.
        self._input.desired_tool_pose_operational.assign(
            np.array([[*position, *orientation[1:], orientation[0]]], dtype=np.float32)
        )
        if not _copy_site_vector(
            target, self._tool_site_name, self._input.desired_twist_operational, wrench=False, optional=True
        ):
            return False
        if self._input.desired_wrench_world is not None:
            if not _copy_site_vector(target, self._tool_site_name, self._desired_wrench, wrench=True):
                return False
        if self._input.joint_q_des_null is not None:
            joints = setpoint_state.joints
            for field, values_name, port, optional in (
                ("position", "positions", self._input.joint_q_des_null, False),
                ("velocity", "velocities", self._input.joint_qd_des_null, True),
            ):
                names = [] if joints is None else getattr(joints, f"{field}_names")
                if optional and not names:
                    port.zero_()
                    continue
                if not set(self._controlled_joint_names).issubset(names):
                    carb.log_warn(f"Null-space control requires {field} data for every controlled joint.")
                    return False
                port.assign(
                    getattr(joints, values_name).numpy()[[names.index(n) for n in self._controlled_joint_names]]
                )

        return True

    def _copy_live_inputs(self, setpoint_state: RobotState) -> bool:
        """Copy declared live signals into the persistent buffers used by the graph."""
        for name, key in self._live_inputs.items():
            value = setpoint_state.signals.get(key)
            if value is None:
                carb.log_warn(f"Operational-space control requires the live signal {key.name!r} on every call.")
                return False
            port = getattr(self._input, name)
            if value.device != port.device:
                raise ValueError(f"Signal {key.name!r} must be on device {port.device}.")

            # Expose vector and transform components as scalars without changing captured buffer addresses.
            wp.copy(port.view(wp.float32).flatten(), value.contiguous().flatten())
        return True

    def _step(self) -> None:
        """Convert wrench frames and compute efforts against persistent graph buffers."""
        if self._input.desired_wrench_world is not None:
            wp.launch(
                _desired_wrench_to_world,
                dim=1,
                inputs=[self._operational_frame, self._desired_wrench],
                outputs=[self._input.desired_wrench_world],
                device=self._model.device,
            )
        if self._input.measured_wrench_world is not None:
            from newton import eval_fk

            eval_fk(self._model, self._input.joint_q, self._input.joint_qd, self._sensor_state)
            wp.launch(
                _sensor_wrench_to_world,
                dim=1,
                inputs=[
                    self._sensor_state.body_q,
                    self._tool_body,
                    self._tool_pose_body,
                    self._sensor_pose_tcp,
                    self._sensor_wrench,
                ],
                outputs=[self._input.measured_wrench_world],
                device=self._model.device,
            )
        self._controller.step(inputs=self._input, outputs=self._output, dt=0.0)
