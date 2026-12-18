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

"""Joint impedance control using an internal Newton dynamics model."""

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
    import pxr.Usd


class JointImpedanceController(BaseController):
    """Single-robot joint impedance controller backed by a Newton model.

    The model must contain one fixed-base articulation with only scalar moving
    joints. Every moving joint must have a unique leaf name
    present in ``robot_spec.joint_space``. State data is matched by name, so its
    order may differ from the model's joint order.

    The controller retains the supplied model. Keep its structure and dynamics
    parameters stable for the controller's lifetime. Estimated positions and
    velocities are required for every moving joint. Target positions are required
    only for controlled joints.
    Omitted target velocities are zero. Outputs contain joint efforts only.

    Each gain accepts a constant or a caller-created ``SignalKey``. Declare live keys in
    ``robot_spec.signals`` with dtype ``wp.float32`` and shape ``(len(controlled_joint_names),)``.
    Supply their arrays through named arguments to ``spec.state(...)`` on every forward step.
    Arrays have shape ``(1, len(controlled_joint_names))`` on the model device and follow
    controlled-joint order. Either gain may remain fixed while the other is live.

    On CPU and CUDA, the dynamics step is captured once at construction and replayed
    after updating the input buffers.
    State validation, joint-name matching, and input copies run outside the graph.

    Args:
        robot_spec: Shared interface for measured, target, and returned states.
        model: Newton model used internally to compute dynamics.
        controlled_joint_names: Nonempty, unique moving-joint names to control, in
            target port and gain array order.
        stiffness: Scalar or per-joint position gains, or a declared ``SignalKey`` for live gains.
        damping: Scalar or per-joint velocity gains, or a declared ``SignalKey`` for live gains.
        use_gravity_compensation: Add gravity compensation to the effort.
        use_coriolis_compensation: Add Coriolis compensation to the effort.
        use_inertia_decoupling: Multiply the PD term by the mass matrix. When
            enabled, ``stiffness`` and ``damping`` have units of 1/s² and 1/s.
            Otherwise they are effort per position and effort per velocity.

    Raises:
        ValueError: If the model topology, joint names, or live signal declarations are unsupported.

    Example:

        .. code-block:: python

            controller = JointImpedanceController(
                robot_spec=spec, model=model, controlled_joint_names=["shoulder", "elbow"],
                stiffness=100.0, damping=20.0,
            )
            controller.reset(estimated_state=estimated, t=0.0)
            desired = controller.forward(estimated_state=estimated, setpoint_state=target, t=0.0)
            if desired is not None:
                print(desired.joints.efforts.numpy())

        To supply stiffness on each step, bind a declared signal to that gain.

        .. code-block:: python

            gain = SignalKey("tracking_gain", wp.float32, (2,))
            spec = RobotSpec(joint_space=["shoulder", "elbow"], signals=[gain])
            controller = JointImpedanceController(
                robot_spec=spec, model=model, controlled_joint_names=["shoulder", "elbow"],
                stiffness=gain, damping=20.0,
            )
            target = spec.state(
                joints=spec.joint_state(positions=target_positions),
                tracking_gain=wp.full((1, 2), 100.0, dtype=wp.float32, device=model.device),
            )
            desired = controller.forward(estimated_state=estimated, setpoint_state=target, t=0.0)
            if desired is not None:
                print(desired.joints.efforts.numpy())
    """

    def __init__(
        self,
        *,
        robot_spec: RobotSpec,
        model: newton.Model,
        controlled_joint_names: list[str],
        stiffness: float | wp.array | SignalKey,
        damping: float | wp.array | SignalKey,
        use_gravity_compensation: bool = True,
        use_coriolis_compensation: bool = True,
        use_inertia_decoupling: bool = True,
    ) -> None:
        # Import Newton only when constructing a Newton-backed controller.
        from newton.controllers import ControllerJointImpedance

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
        self._controlled_joint_names = list(controlled_joint_names)

        # Use exact model joint indices so names are not interpreted as Newton patterns.
        moving_joint_indices = np.flatnonzero(dof_counts == 1).tolist()

        # Map moving joint names to indices in the full model joint list, which also includes fixed joints.
        joint_indices = dict(zip(self._joint_names, moving_joint_indices, strict=True))

        self._robot_spec = robot_spec
        self._model = model
        self._controller = ControllerJointImpedance(
            model=model,
            joints=[joint_indices[name] for name in self._controlled_joint_names],
            stiffness=None if isinstance(stiffness, SignalKey) else stiffness,
            damping=None if isinstance(damping, SignalKey) else damping,
            use_gravity_compensation=use_gravity_compensation,
            use_coriolis_compensation=use_coriolis_compensation,
            use_inertia_decoupling=use_inertia_decoupling,
        )
        self._input = self._controller.input()
        self._output = self._controller.output()
        self._live_gain_signals = {}
        for name, value in (("stiffness", stiffness), ("damping", damping)):
            port = getattr(self._input, name)
            if port is None:
                continue
            if not isinstance(value, SignalKey):
                raise ValueError(f"{name} requires a constant value or a SignalKey.")
            if value.dtype != port.dtype or value.shape != port.shape:
                raise ValueError(f"{name} signal must have dtype {port.dtype} and shape {port.shape}.")
            if robot_spec.signals.get(value.name) != value:
                raise ValueError(f"{name} signal {value.name!r} must be declared in robot_spec.signals.")
            self._live_gain_signals[name] = value

        # Capture on CPU or CUDA against the persistent input and output buffers.
        with wp.ScopedDevice(model.device), wp.ScopedCapture() as capture:
            self._controller.step(inputs=self._input, outputs=self._output, dt=0.0)
        self._graph = capture.graph

    @classmethod
    def from_usd_stage(
        cls,
        *,
        stage: pxr.Usd.Stage,
        prim_path: str,
        robot_spec: RobotSpec,
        controlled_joint_names: list[str],
        stiffness: float | wp.array | SignalKey,
        damping: float | wp.array | SignalKey,
        device: str | None = None,
        gravity: tuple[float, float, float] | None = None,
        use_gravity_compensation: bool = True,
        use_coriolis_compensation: bool = True,
        use_inertia_decoupling: bool = True,
    ) -> JointImpedanceController:
        """Create a controller from a robot subtree in an open USD stage.

        Import the complete articulation, including uncontrolled joints and unsaved
        edits, once at construction. Subsequent measurements come from ``forward``.
        The stage must use metres and kilograms. Stage axes and world placement are
        preserved. The existing fixed-base, scalar-joint restrictions apply.

        Args:
            stage: Open stage containing the robot.
            prim_path: Absolute prim path enclosing the complete robot articulation.
            robot_spec: Shared interface for measured, target, and returned states.
            controlled_joint_names: Ordered moving-joint leaf names to control.
            stiffness: Fixed position gains in controlled joint order, or a declared ``SignalKey``.
            damping: Fixed velocity gains in controlled joint order, or a declared ``SignalKey``.
            device: Warp device for the model, or ``None`` for Warp's current device.
            gravity: World-space acceleration in m/s². If omitted, use the stage's
                single physics scene, or Earth gravity along the negative stage up
                axis when there is no scene. Multiple scenes require an override.
            use_gravity_compensation: Add gravity compensation to the effort.
            use_coriolis_compensation: Add Coriolis compensation to the effort.
            use_inertia_decoupling: Multiply the PD term by the mass matrix.

        Returns:
            Controller owning the imported dynamics model.

        Raises:
            ValueError: If the prim, units, gravity, or model are unsupported.

        Example:

            .. code-block:: python

                controller = JointImpedanceController.from_usd_stage(
                    stage=stage, prim_path="/World/Robot", robot_spec=spec,
                    controlled_joint_names=["shoulder", "elbow"], stiffness=100.0, damping=20.0,
                )
        """
        from newton import ModelBuilder
        from pxr import Sdf, UsdGeom, UsdPhysics

        path = Sdf.Path(prim_path)
        if not path.IsAbsolutePath() or not path.IsPrimPath() or not stage.GetPrimAtPath(path):
            raise ValueError(f"Robot prim does not exist at an absolute prim path: {prim_path!r}.")
        if not np.isclose(UsdGeom.GetStageMetersPerUnit(stage), 1.0) or not np.isclose(
            UsdPhysics.GetStageKilogramsPerUnit(stage), 1.0
        ):
            raise ValueError("USD controller import requires stage units of metres and kilograms.")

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
        builder.add_usd(
            stage,
            root_path=prim_path,
            apply_up_axis_from_stage=True,
            load_visual_shapes=False,
            load_static_visual_shapes=False,
        )

        # Apply resolved world gravity after import, which may otherwise overwrite it.
        builder.gravity = wp.vec3(*gravity)
        return cls(
            robot_spec=robot_spec,
            model=builder.finalize(device=device),
            controlled_joint_names=controlled_joint_names,
            stiffness=stiffness,
            damping=damping,
            use_gravity_compensation=use_gravity_compensation,
            use_coriolis_compensation=use_coriolis_compensation,
            use_inertia_decoupling=use_inertia_decoupling,
        )

    @classmethod
    def from_usd_file(
        cls,
        *,
        file_path: str | Path,
        prim_path: str,
        robot_spec: RobotSpec,
        controlled_joint_names: list[str],
        stiffness: float | wp.array | SignalKey,
        damping: float | wp.array | SignalKey,
        device: str | None = None,
        gravity: tuple[float, float, float] | None = None,
        use_gravity_compensation: bool = True,
        use_coriolis_compensation: bool = True,
        use_inertia_decoupling: bool = True,
    ) -> JointImpedanceController:
        """Open a USD file and create a controller from its robot subtree.

        Uses the same units, gravity, and topology contract as ``from_usd_stage``.

        Args:
            file_path: USD file to open with the USD asset resolver.
            prim_path: Absolute prim path enclosing the complete robot articulation.
            robot_spec: Shared interface for measured, target, and returned states.
            controlled_joint_names: Ordered moving-joint leaf names to control.
            stiffness: Fixed position gains in controlled joint order, or a declared ``SignalKey``.
            damping: Fixed velocity gains in controlled joint order, or a declared ``SignalKey``.
            device: Warp device for the model, or ``None`` for Warp's current device.
            gravity: Optional world-space acceleration override in m/s².
            use_gravity_compensation: Add gravity compensation to the effort.
            use_coriolis_compensation: Add Coriolis compensation to the effort.
            use_inertia_decoupling: Multiply the PD term by the mass matrix.

        Returns:
            Controller owning the imported dynamics model.

        Raises:
            ValueError: If the stage cannot be opened or the robot is unsupported.

        Example:

            .. code-block:: python

                controller = JointImpedanceController.from_usd_file(
                    file_path="robot.usda", prim_path="/World/Robot", robot_spec=spec,
                    controlled_joint_names=["shoulder", "elbow"], stiffness=100.0, damping=20.0,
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
            robot_spec=robot_spec,
            controlled_joint_names=controlled_joint_names,
            stiffness=stiffness,
            damping=damping,
            device=device,
            gravity=gravity,
            use_gravity_compensation=use_gravity_compensation,
            use_coriolis_compensation=use_coriolis_compensation,
            use_inertia_decoupling=use_inertia_decoupling,
        )

    @property
    def robot_spec(self) -> RobotSpec:
        """Return the shared robot interface.

        Returns:
            The spec supplied at construction.

        Example:

            .. code-block:: python

                spec = controller.robot_spec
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
        """Validate state interfaces for this stateless controller.

        Args:
            estimated_state: Optional measured robot state.
            setpoint_state: Optional target robot state.
            t: Current clock time in seconds.
            **kwargs: Unused arguments accepted for BaseController compatibility.

        Returns:
            Whether supplied states share the controller's robot spec.

        Example:

            .. code-block:: python

                success = controller.reset(estimated_state=estimated, t=0.0)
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
        """Compute joint efforts from measured state and joint targets.

        Args:
            estimated_state: Measured positions and velocities for all model joints.
            setpoint_state: Positions and optional velocities for controlled joints, plus all configured live signals.
            t: Current clock time in seconds. The control law is time independent.
            **kwargs: Unused arguments accepted for BaseController compatibility.

        Returns:
            A robot state containing efforts, or ``None`` if required data is missing
            or state specs do not match. Returned data is independent of later calls.

        Raises:
            ValueError: If a live signal is on a different device from the model.

        Example:

            .. code-block:: python

                desired = controller.forward(estimated_state=estimated, setpoint_state=target, t=t)
        """
        if not check_robot_state_specs(self.robot_spec, estimated_state, setpoint_state):
            return None
        if (
            estimated_state is None
            or estimated_state.joints is None
            or setpoint_state is None
            or setpoint_state.joints is None
        ):
            carb.log_warn("Joint impedance control requires measured and target joint states.")
            return None

        # Copy measured and target fields into their Newton input ports.
        for state, field, port, required_names, optional in (
            (estimated_state, "position", self._input.joint_q, self._joint_names, False),
            (estimated_state, "velocity", self._input.joint_qd, self._joint_names, False),
            (setpoint_state, "position", self._input.joint_q_des, self._controlled_joint_names, False),
            (setpoint_state, "velocity", self._input.joint_qd_des, self._controlled_joint_names, True),
        ):
            names = getattr(state.joints, f"{field}_names")

            # Omitted target velocities mean zero, including after a previous nonzero target.
            if optional and not names:
                port.zero_()
                continue

            # Measurements cover the whole model; targets cover only controlled joints.
            if not set(required_names).issubset(names):
                carb.log_warn(f"Joint impedance control requires {field} data for {required_names}.")
                return None
            values = state.joints.velocities if field == "velocity" else state.joints.positions

            # Reorder values into model order for measurements and selection order for targets.
            indices = [names.index(name) for name in required_names]
            port.assign(values.numpy()[indices])

        # Every live gain is required on each call; never retain an omitted value.
        for name, key in self._live_gain_signals.items():
            value = setpoint_state.signals.get(key)
            if value is None:
                carb.log_warn(f"Joint impedance control requires the live signal {key.name!r} on every call.")
                return None
            port = getattr(self._input, name)
            if value.device != port.device:
                raise ValueError(f"Signal {key.name!r} must be on device {port.device}.")

            # Remove the signal's robot dimension and preserve the captured input buffers.
            wp.copy(port, value.contiguous().flatten())

        # Newton's joint impedance law does not use `dt` and has no reset operation.
        wp.capture_launch(self._graph)
        return self.robot_spec.joint_state(
            efforts=(self._controlled_joint_names, self._output.joint_f), as_robot_state=True
        )
