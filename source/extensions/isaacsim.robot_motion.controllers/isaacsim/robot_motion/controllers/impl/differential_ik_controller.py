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

"""Differential inverse kinematics using an internal kinematic model."""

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
    check_robot_state_specs,
)

if TYPE_CHECKING:
    import newton
    import newton.controllers
    import pxr.Usd


class DifferentialIKController(BaseController):
    """Track a world-space tool pose with selected joint position and velocity targets.

    The model must contain one fixed-base articulation with scalar moving joints.
    Estimated positions and velocities cover every moving joint, including
    uncontrolled joints. Target poses come from the named site in
    ``setpoint_state.sites``; orientations use scalar-first quaternions (w, x, y, z).
    Null-space posture targets come from ``setpoint_state.joints.positions``.
    Keep the supplied model's structure unchanged for the controller's lifetime.

    Call ``reset(estimated_state=..., t=...)`` before ``forward``. By default,
    controlled joints advance from their previous commanded positions and velocities,
    initialized from measurements at reset. Set ``use_internal_integration=False``
    to integrate from live measurements on every call instead. Forward kinematics,
    the Jacobian, and posture control use the same state as integration.
    Both modes use elapsed time since reset or the last successful call. Repeated timestamps produce unchanged position targets but still compute
    velocities. Missing data, incompatible specs, and invalid timestamps return
    ``None`` without advancing the clock. Solver configuration errors propagate
    from Newton.

    Pass a ``SignalKey`` as a gain argument to enable a live input with a caller-chosen name.
    Declare that key in ``robot_spec.signals`` and supply its value through
    ``setpoint_state.signals`` on every forward call.
    Use ``wp.float32`` with shape ``(len(controlled_joint_names),)`` for ``bandwidth`` and
    ``null_space_stiffness``, in controlled-joint order; use shape ``()`` for ``damping``
    and ``null_space_damping``. Signal arrays include a leading robot dimension and must
    reside on the model's device. Fixed or disabled gains require no signal declaration.

    CPU and CUDA models capture the solver and position integration at construction.
    Input copies, validation, and internal-state snapshots remain outside the graph.

    Args:
        robot_spec: Shared joint and site interface.
        model: Model containing an existing tool site.
        controlled_joint_names: Ordered joint names to control; also the order of per-joint gains and limits.
        tool_site_name: Exact site leaf name, also declared in ``robot_spec.site_space``.
        bandwidth: Output velocity gain, scalar or per controlled joint; a ``SignalKey`` selects a live input.
        damping: Damped-least-squares regularization, scalar or single-element array; a ``SignalKey`` selects a live
            input for damped least squares. Use ``None`` for other methods.
        use_internal_integration: Advance controlled joints from previous commands.
            Reset requires full measured positions and velocities. If false, integrate from live measurements instead.
            Uncontrolled joints always use live measurements.
        ik_method: Newton solve method or its string value.
        axis_weight: Six task-axis weights, position then orientation, in world coordinates.
            Zero excludes an axis. A target position or orientation may be omitted when all its axes are excluded.
        adaptive_damping_min: Minimum damping for adaptive damping.
        adaptive_damping_max: Maximum damping for adaptive damping.
        adaptive_damping_threshold: Singular-value threshold for adaptive damping.
        truncated_svd_threshold: Singular-value cutoff for truncated SVD.
        use_joint_limit_avoidance: Enable the soft null-space joint-centering objective; does not enforce hard limits.
        joint_limit_avoidance_gain: Joint-centering gain.
        joint_limit_avoidance_margin: Distance from a limit at which centering starts, in joint units.
        joint_pos_lower: Optional lower limits in controlled-joint order; uses model limits when avoidance is enabled.
        joint_pos_upper: Optional upper limits in controlled-joint order; uses model limits when avoidance is enabled.
        use_null_space_posture_control: Enable tracking joint positions from the target state in the null space.
        null_space_stiffness: Posture gain, scalar or per controlled joint; a ``SignalKey`` selects a live input when
            enabled.
        null_space_damping: Independent projector damping, constant or ``SignalKey`` when a secondary objective
            is enabled. Use ``None`` when both secondary objectives are disabled.
        null_space_axes: Task axes protected by the null-space projector; forwarded to Newton.

    Raises:
        TypeError: If ``robot_spec`` is not a ``RobotSpec``.
        ValueError: If joint/site selection, topology, solver configuration, or signal declarations are unsupported.

    Example:

        .. code-block:: python

            controller = DifferentialIKController(
                robot_spec=spec, model=model, controlled_joint_names=["shoulder", "elbow"],
                tool_site_name="tool", bandwidth=2.0, damping=0.1,
            )
            controller.reset(estimated_state=measured, t=0.0)
            desired = controller.forward(estimated_state=measured, setpoint_state=target, t=0.01)
    """

    def __init__(
        self,
        *,
        robot_spec: RobotSpec,
        model: newton.Model,
        controlled_joint_names: list[str],
        tool_site_name: str,
        bandwidth: float | wp.array | SignalKey,
        damping: float | wp.array | SignalKey | None,
        use_internal_integration: bool = True,
        ik_method: newton.controllers.DifferentialIKMethod | str = "damped_least_squares",
        axis_weight: wp.spatial_vector | wp.array | None = None,
        adaptive_damping_min: float | None = None,
        adaptive_damping_max: float | None = None,
        adaptive_damping_threshold: float | None = None,
        truncated_svd_threshold: float | None = None,
        use_joint_limit_avoidance: bool = False,
        joint_limit_avoidance_gain: float = 0.0,
        joint_limit_avoidance_margin: float = 0.0,
        joint_pos_lower: wp.array | None = None,
        joint_pos_upper: wp.array | None = None,
        use_null_space_posture_control: bool = False,
        null_space_stiffness: float | wp.array | SignalKey | None = None,
        null_space_damping: float | wp.array | SignalKey | None = None,
        null_space_axes: wp.spatial_vector | wp.array | None = None,
    ) -> None:
        from newton import ShapeFlags
        from newton.controllers import ControllerDifferentialIK, DifferentialIKMethod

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
        if not controlled_joint_names or len(set(controlled_joint_names)) != len(controlled_joint_names):
            raise ValueError("controlled_joint_names must be nonempty and unique.")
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
        selected_dofs = model.joint_qd_start.numpy()[selected_joints]
        if use_joint_limit_avoidance:
            if joint_pos_lower is None:
                joint_pos_lower = wp.array(
                    model.joint_limit_lower.numpy()[selected_dofs], dtype=wp.float32, device=model.device
                )
            if joint_pos_upper is None:
                joint_pos_upper = wp.array(
                    model.joint_limit_upper.numpy()[selected_dofs], dtype=wp.float32, device=model.device
                )

        self._controller = ControllerDifferentialIK(
            model=model,
            joints=selected_joints,
            tool_sites=sites,
            bandwidth=None if isinstance(bandwidth, SignalKey) else bandwidth,
            damping=None if isinstance(damping, SignalKey) else damping,
            ik_method=DifferentialIKMethod(ik_method) if isinstance(ik_method, str) else ik_method,
            axis_weight=axis_weight,
            adaptive_damping_min=adaptive_damping_min,
            adaptive_damping_max=adaptive_damping_max,
            adaptive_damping_threshold=adaptive_damping_threshold,
            truncated_svd_threshold=truncated_svd_threshold,
            use_joint_limit_avoidance=use_joint_limit_avoidance,
            joint_limit_avoidance_gain=joint_limit_avoidance_gain,
            joint_limit_avoidance_margin=joint_limit_avoidance_margin,
            joint_pos_lower=joint_pos_lower,
            joint_pos_upper=joint_pos_upper,
            use_null_space_posture_control=use_null_space_posture_control,
            null_space_stiffness=None if isinstance(null_space_stiffness, SignalKey) else null_space_stiffness,
            null_space_damping=None if isinstance(null_space_damping, SignalKey) else null_space_damping,
            null_space_axes=null_space_axes,
        )
        weights = (
            np.ones(6)
            if axis_weight is None
            else np.asarray(axis_weight.numpy() if isinstance(axis_weight, wp.array) else axis_weight).reshape(6)
        )
        self._requires_position = bool(np.any(weights[:3]))
        self._requires_orientation = bool(np.any(weights[3:]))
        self._robot_spec = robot_spec
        self._model = model
        self._controlled_joint_names = list(controlled_joint_names)
        self._tool_site_name = tool_site_name
        self._input = self._controller.input()
        self._output = self._controller.output()
        self._live_gain_signals = {}
        for name, value in (
            ("bandwidth", bandwidth),
            ("damping", damping),
            ("null_space_stiffness", null_space_stiffness),
            ("null_space_damping", null_space_damping),
        ):
            port = getattr(self._input, name)
            if port is None:
                if isinstance(value, SignalKey):
                    raise ValueError(f"{name} does not support a signal when its input is disabled.")
                continue
            if not isinstance(value, SignalKey):
                raise ValueError(f"{name} requires a constant value or a SignalKey.")
            shape = port.shape if name in ("bandwidth", "null_space_stiffness") else ()
            if value.dtype != port.dtype or value.shape != shape:
                raise ValueError(f"{name} signal must have dtype {port.dtype} and shape {shape}.")
            if robot_spec.signals.get(value.name) != value:
                raise ValueError(f"{name} signal {value.name!r} must be declared in robot_spec.signals.")
            self._live_gain_signals[name] = value
        self._use_internal_integration = use_internal_integration
        self._controlled_dofs = selected_dofs
        self._integrated_q: np.ndarray | None = None
        self._integrated_qd: np.ndarray | None = None
        self._previous_time: float | None = None
        self._dt = wp.zeros(1, dtype=wp.float32, device=model.device)
        # Keep `dt` and all input ports at stable addresses so replay reads current values.
        with wp.ScopedDevice(model.device), wp.ScopedCapture() as capture:
            self._controller.step(inputs=self._input, outputs=self._output, dt=self._dt)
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
        bandwidth: float | wp.array | SignalKey,
        damping: float | wp.array | SignalKey | None,
        use_internal_integration: bool = True,
        ik_method: newton.controllers.DifferentialIKMethod | str = "damped_least_squares",
        axis_weight: wp.spatial_vector | wp.array | None = None,
        adaptive_damping_min: float | None = None,
        adaptive_damping_max: float | None = None,
        adaptive_damping_threshold: float | None = None,
        truncated_svd_threshold: float | None = None,
        use_joint_limit_avoidance: bool = False,
        joint_limit_avoidance_gain: float = 0.0,
        joint_limit_avoidance_margin: float = 0.0,
        joint_pos_lower: wp.array | None = None,
        joint_pos_upper: wp.array | None = None,
        use_null_space_posture_control: bool = False,
        null_space_stiffness: float | wp.array | SignalKey | None = None,
        null_space_damping: float | wp.array | SignalKey | None = None,
        null_space_axes: wp.spatial_vector | wp.array | None = None,
        device: str | None = None,
    ) -> DifferentialIKController:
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
            bandwidth: Output velocity gain, scalar or per controlled joint; a ``SignalKey`` selects a live input.
            damping: Damped-least-squares regularization, scalar or single-element array; a ``SignalKey`` selects a live
                input for damped least squares. Use ``None`` for other methods.
            use_internal_integration: Advance controlled joints from previous commands.
                Reset requires full measured positions and velocities. If false, integrate from live measurements instead.
                Uncontrolled joints always use live measurements.
            ik_method: Newton solve method or its string value.
            axis_weight: Six task-axis weights, position then orientation, in world coordinates.
                Zero excludes an axis. A target position or orientation may be omitted when all its axes are excluded.
            adaptive_damping_min: Minimum damping for adaptive damping.
            adaptive_damping_max: Maximum damping for adaptive damping.
            adaptive_damping_threshold: Singular-value threshold for adaptive damping.
            truncated_svd_threshold: Singular-value cutoff for truncated SVD.
            use_joint_limit_avoidance: Enable the soft null-space joint-centering objective; does not enforce hard limits.
            joint_limit_avoidance_gain: Joint-centering gain.
            joint_limit_avoidance_margin: Distance from a limit at which centering starts, in joint units.
            joint_pos_lower: Optional lower limits in controlled-joint order; uses model limits when avoidance is enabled.
            joint_pos_upper: Optional upper limits in controlled-joint order; uses model limits when avoidance is enabled.
            use_null_space_posture_control: Enable tracking joint positions from the target state in the null space.
            null_space_stiffness: Posture gain, scalar or per controlled joint; a ``SignalKey`` selects a live input
                when enabled.
            null_space_damping: Independent projector damping, constant or ``SignalKey`` when a secondary objective
                is enabled. Use ``None`` when both secondary objectives are disabled.
            null_space_axes: Task axes protected by the null-space projector; forwarded to Newton.
            device: Warp device for the imported model.

        Returns:
            Controller owning the imported model and generated tool site.

        Raises:
            ValueError: If paths, units, tool transform, owning body, or model are unsupported.

        Example:

            .. code-block:: python

                controller = DifferentialIKController.from_usd_stage(
                    stage=stage, prim_path="/World/Robot", tool_prim_path="/World/Robot/hand/tool",
                    robot_spec=spec, controlled_joint_names=joint_names, bandwidth=2.0, damping=0.1,
                )
        """
        from newton import ModelBuilder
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

        builder = ModelBuilder(up_axis=str(UsdGeom.GetStageUpAxis(stage)))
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

        # A scaled body frame cannot be represented by the model's rigid site transform.
        for label, matrix in (("body world", body_world), ("tool relative", relative)):
            rotation = np.asarray(matrix)[:3, :3]
            if (
                not np.all(np.isfinite(matrix))
                or not np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-6)
                or not np.isclose(np.linalg.det(rotation), 1.0)
            ):
                raise ValueError(f"The {label} transform must be rigid, without scale or shear.")
        quaternion = relative.ExtractRotationQuat()
        tool_name = tool.GetName()
        builder.add_site(
            body_index,
            label=tool_name,
            xform=wp.transform(
                wp.vec3(*relative.ExtractTranslation()), wp.quat(*quaternion.GetImaginary(), quaternion.GetReal())
            ),
        )
        return cls(
            robot_spec=robot_spec,
            model=builder.finalize(device=device),
            controlled_joint_names=controlled_joint_names,
            tool_site_name=tool_name,
            bandwidth=bandwidth,
            damping=damping,
            use_internal_integration=use_internal_integration,
            ik_method=ik_method,
            axis_weight=axis_weight,
            adaptive_damping_min=adaptive_damping_min,
            adaptive_damping_max=adaptive_damping_max,
            adaptive_damping_threshold=adaptive_damping_threshold,
            truncated_svd_threshold=truncated_svd_threshold,
            use_joint_limit_avoidance=use_joint_limit_avoidance,
            joint_limit_avoidance_gain=joint_limit_avoidance_gain,
            joint_limit_avoidance_margin=joint_limit_avoidance_margin,
            joint_pos_lower=joint_pos_lower,
            joint_pos_upper=joint_pos_upper,
            use_null_space_posture_control=use_null_space_posture_control,
            null_space_stiffness=null_space_stiffness,
            null_space_damping=null_space_damping,
            null_space_axes=null_space_axes,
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
        bandwidth: float | wp.array | SignalKey,
        damping: float | wp.array | SignalKey | None,
        use_internal_integration: bool = True,
        ik_method: newton.controllers.DifferentialIKMethod | str = "damped_least_squares",
        axis_weight: wp.spatial_vector | wp.array | None = None,
        adaptive_damping_min: float | None = None,
        adaptive_damping_max: float | None = None,
        adaptive_damping_threshold: float | None = None,
        truncated_svd_threshold: float | None = None,
        use_joint_limit_avoidance: bool = False,
        joint_limit_avoidance_gain: float = 0.0,
        joint_limit_avoidance_margin: float = 0.0,
        joint_pos_lower: wp.array | None = None,
        joint_pos_upper: wp.array | None = None,
        use_null_space_posture_control: bool = False,
        null_space_stiffness: float | wp.array | SignalKey | None = None,
        null_space_damping: float | wp.array | SignalKey | None = None,
        null_space_axes: wp.spatial_vector | wp.array | None = None,
        device: str | None = None,
    ) -> DifferentialIKController:
        """Open a USD file and delegate to ``from_usd_stage``.

        Args:
            file_path: USD file to open using the USD asset resolver.
            prim_path: Absolute path enclosing the articulation.
            tool_prim_path: Absolute path to the tool frame within the robot subtree.
            robot_spec: Shared joint and site interface.
            controlled_joint_names: Ordered joints to control.
            bandwidth: Output velocity gain, scalar or per controlled joint; a ``SignalKey`` selects a live input.
            damping: Damped-least-squares regularization, scalar or single-element array; a ``SignalKey`` selects a live
                input for damped least squares. Use ``None`` for other methods.
            use_internal_integration: Advance controlled joints from previous commands.
                Reset requires full measured positions and velocities. If false, integrate from live measurements instead.
                Uncontrolled joints always use live measurements.
            ik_method: Newton solve method or its string value.
            axis_weight: Six task-axis weights, position then orientation, in world coordinates.
                Zero excludes an axis. A target position or orientation may be omitted when all its axes are excluded.
            adaptive_damping_min: Minimum damping for adaptive damping.
            adaptive_damping_max: Maximum damping for adaptive damping.
            adaptive_damping_threshold: Singular-value threshold for adaptive damping.
            truncated_svd_threshold: Singular-value cutoff for truncated SVD.
            use_joint_limit_avoidance: Enable the soft null-space joint-centering objective; does not enforce hard limits.
            joint_limit_avoidance_gain: Joint-centering gain.
            joint_limit_avoidance_margin: Distance from a limit at which centering starts, in joint units.
            joint_pos_lower: Optional lower limits in controlled-joint order; uses model limits when avoidance is enabled.
            joint_pos_upper: Optional upper limits in controlled-joint order; uses model limits when avoidance is enabled.
            use_null_space_posture_control: Enable tracking joint positions from the target state in the null space.
            null_space_stiffness: Posture gain, scalar or per controlled joint; a ``SignalKey`` selects a live input
                when enabled.
            null_space_damping: Independent projector damping, constant or ``SignalKey`` when a secondary objective
                is enabled. Use ``None`` when both secondary objectives are disabled.
            null_space_axes: Task axes protected by the null-space projector; forwarded to Newton.
            device: Warp device for the imported model.

        Returns:
            Controller owning the imported model and generated tool site.

        Raises:
            ValueError: If the file cannot be opened or the robot/tool frame is unsupported.

        Example:

            .. code-block:: python

                controller = DifferentialIKController.from_usd_file(
                    file_path="robot.usda", prim_path="/Robot", tool_prim_path="/Robot/hand/tool",
                    robot_spec=spec, controlled_joint_names=joint_names, bandwidth=2.0, damping=0.1,
                )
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
            robot_spec=robot_spec,
            controlled_joint_names=controlled_joint_names,
            device=device,
            bandwidth=bandwidth,
            damping=damping,
            use_internal_integration=use_internal_integration,
            ik_method=ik_method,
            axis_weight=axis_weight,
            adaptive_damping_min=adaptive_damping_min,
            adaptive_damping_max=adaptive_damping_max,
            adaptive_damping_threshold=adaptive_damping_threshold,
            truncated_svd_threshold=truncated_svd_threshold,
            use_joint_limit_avoidance=use_joint_limit_avoidance,
            joint_limit_avoidance_gain=joint_limit_avoidance_gain,
            joint_limit_avoidance_margin=joint_limit_avoidance_margin,
            joint_pos_lower=joint_pos_lower,
            joint_pos_upper=joint_pos_upper,
            use_null_space_posture_control=use_null_space_posture_control,
            null_space_stiffness=null_space_stiffness,
            null_space_damping=null_space_damping,
            null_space_axes=null_space_axes,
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

    def set_joint_limits(self, *, joint_pos_lower: wp.array, joint_pos_upper: wp.array) -> None:
        """Update the limits used by joint-limit avoidance in controlled-joint order.

        Args:
            joint_pos_lower: Lower joint positions.
            joint_pos_upper: Upper joint positions.

        Raises:
            ValueError: If avoidance is disabled or the limits are invalid.

        Example:

            For a controller constructed with ``use_joint_limit_avoidance=True``
            and controlled joints ``["shoulder", "elbow"]``:

            .. code-block:: python

                import warp as wp

                lower = wp.array([-1.5, -1.0], dtype=wp.float32, device=model.device)
                upper = wp.array([1.5, 1.0], dtype=wp.float32, device=model.device)
                controller.set_joint_limits(joint_pos_lower=lower, joint_pos_upper=upper)
        """
        self._controller.set_joint_limits(joint_pos_lower=joint_pos_lower, joint_pos_upper=joint_pos_upper)

    def reset(
        self,
        *,
        estimated_state: RobotState | None = None,
        setpoint_state: RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> bool:
        """Initialize the clock and synchronize internal integration to measurements.

        Args:
            estimated_state: Full measured positions and velocities, required for internal integration.
                Optional when integrating from measurements on each forward call.
            setpoint_state: Optional target state.
            t: Finite current time in seconds.
            **kwargs: Unused arguments accepted for BaseController compatibility.

        Returns:
            Whether reset succeeded. Failed resets preserve the previous clock and internal state.

        Example:

            .. code-block:: python

                success = controller.reset(estimated_state=measured, t=0.0)
                print(success)
                # True
        """
        if not check_robot_state_specs(self.robot_spec, estimated_state, setpoint_state) or not np.isfinite(t):
            return False
        if self._use_internal_integration:
            if estimated_state is None or estimated_state.joints is None:
                carb.log_warn("Internal integration requires measured joints at reset.")
                return False
            joints = estimated_state.joints
            if not set(self._joint_names).issubset(joints.position_names) or not set(self._joint_names).issubset(
                joints.velocity_names
            ):
                carb.log_warn("Internal integration reset requires positions and velocities for every model joint.")
                return False
            positions = joints.positions.numpy()[[joints.position_names.index(n) for n in self._controlled_joint_names]]
            velocities = joints.velocities.numpy()[
                [joints.velocity_names.index(n) for n in self._controlled_joint_names]
            ]
            if not np.all(np.isfinite(positions)) or not np.all(np.isfinite(velocities)):
                carb.log_warn("Internal integration reset requires finite controlled-joint measurements.")
                return False
            self._integrated_q = positions.copy()
            self._integrated_qd = velocities.copy()
        self._previous_time = t
        return True

    def forward(
        self,
        *,
        estimated_state: RobotState | None = None,
        setpoint_state: RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> RobotState | None:
        """Compute joint position and velocity targets for the selected joints.

        Args:
            estimated_state: Positions and velocities for every moving model joint.
            setpoint_state: World-space tool pose, enabled controlled-joint posture target, and required live signals.
            t: Finite current time, no earlier than the last successful call or reset.
            **kwargs: Unused arguments accepted for BaseController compatibility.

        Returns:
            Independent joint position and velocity targets, or ``None`` for missing required data,
            incompatible specs, or an invalid/uninitialized clock.

        Raises:
            ValueError: If a live signal is on a different device from the model.

        Example:

            .. code-block:: python

                controller.reset(estimated_state=measured, t=0.0)
                desired = controller.forward(estimated_state=measured, setpoint_state=target, t=0.01)
                if desired is not None:
                    print(desired.joints.position_names)
                    # ['shoulder', 'elbow']
        """
        if not check_robot_state_specs(self.robot_spec, estimated_state, setpoint_state):
            return None
        if self._previous_time is None or not np.isfinite(t) or t < self._previous_time:
            carb.log_warn("Differential IK requires reset and nondecreasing finite timestamps.")
            return None
        if (
            estimated_state is None
            or estimated_state.joints is None
            or setpoint_state is None
            or setpoint_state.sites is None
        ):
            carb.log_warn("Differential IK requires measured joints and a target site state.")
            return None

        # Keep uncontrolled joints measured; optionally use integrated state for controlled joints.
        for names, values, port, integrated in (
            (
                estimated_state.joints.position_names,
                estimated_state.joints.positions,
                self._input.joint_q,
                self._integrated_q,
            ),
            (
                estimated_state.joints.velocity_names,
                estimated_state.joints.velocities,
                self._input.joint_qd,
                self._integrated_qd,
            ),
        ):
            if not set(self._joint_names).issubset(names):
                carb.log_warn("Differential IK requires positions and velocities for every model joint.")
                return None
            ordered = values.numpy()[[names.index(name) for name in self._joint_names]]
            if self._use_internal_integration:
                ordered[self._controlled_dofs] = integrated
            port.assign(ordered)

        target = setpoint_state.sites
        position = np.zeros(3)
        orientation = np.array([1.0, 0.0, 0.0, 0.0])
        if self._requires_position:
            if self._tool_site_name not in target.position_names:
                carb.log_warn("Differential IK requires the controlled site's target position.")
                return None
            position = target.positions.numpy()[target.position_names.index(self._tool_site_name)]
        if self._requires_orientation:
            if self._tool_site_name not in target.orientation_names:
                carb.log_warn("Differential IK requires the controlled site's target orientation.")
                return None
            orientation = target.orientations.numpy()[target.orientation_names.index(self._tool_site_name)]
            norm = np.linalg.norm(orientation)
            if not np.isfinite(norm) or norm == 0.0:
                carb.log_warn("Differential IK requires a finite, nonzero target quaternion.")
                return None
            orientation = orientation / norm
        if not np.all(np.isfinite(position)):
            carb.log_warn("Differential IK requires a finite target position.")
            return None

        # Convert scalar-first state quaternions to Warp's scalar-last layout.
        self._input.desired_tool_pose_world.assign(
            np.array([[*position, *orientation[1:], orientation[0]]], dtype=np.float32)
        )
        if self._input.q_des_null is not None:
            if setpoint_state.joints is None or not set(self._controlled_joint_names).issubset(
                setpoint_state.joints.position_names
            ):
                carb.log_warn("Null-space posture control requires positions for every controlled joint.")
                return None
            names = setpoint_state.joints.position_names
            self._input.q_des_null.assign(
                setpoint_state.joints.positions.numpy()[[names.index(name) for name in self._controlled_joint_names]]
            )

        # Require every live signal on each call; never reuse an omitted gain.
        for name, key in self._live_gain_signals.items():
            value = setpoint_state.signals.get(key)
            if value is None:
                carb.log_warn(f"Differential IK requires the live signal {key.name!r} for {name} on every call.")
                return None
            port = getattr(self._input, name)
            if value.device != port.device:
                raise ValueError(f"Signal {key.name!r} for {name} must be on device {port.device}.")

            # Remove the signal's robot dimension while preserving captured input buffers.
            wp.copy(port, value.contiguous().flatten())

        self._dt.fill_(t - self._previous_time)
        wp.capture_launch(self._graph)
        desired = self.robot_spec.joint_state(
            names=self._controlled_joint_names,
            positions=self._output.joint_q_target,
            velocities=self._output.joint_qd_target,
            as_robot_state=True,
        )
        if self._use_internal_integration:
            # Commit state only after success, independently of the returned state and reusable output buffers.
            self._integrated_q = self._output.joint_q_target.numpy().copy()
            self._integrated_qd = self._output.joint_qd_target.numpy().copy()
        self._previous_time = t
        return desired
