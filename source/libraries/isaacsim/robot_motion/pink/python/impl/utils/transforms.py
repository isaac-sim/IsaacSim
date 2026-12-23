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

"""Convert poses and joint states between Isaac Sim and Pinocchio."""

from __future__ import annotations

import isaacsim.robot_motion.motion_generation as mg
import numpy as np
import pinocchio as pin
import warp as wp


def isaac_sim_position_quaternion_to_se3(
    position: np.ndarray | wp.array | list[float],
    quaternion: np.ndarray | wp.array | list[float],
) -> pin.SE3:
    """Convert Isaac Sim (position, quaternion) to a Pinocchio SE3 transform.

    Args:
        position: Translation [x, y, z].
        quaternion: Finite, nonzero orientation quaternion [x, y, z, w]. Normalized before conversion.

    Returns:
        Pinocchio SE3 rigid-body transform.

    Raises:
        ValueError: If position/quaternion dimensions are invalid, values are nonfinite,
            or the quaternion is zero.

    Example:

        .. code-block:: python

            >>> from isaacsim.robot_motion.pink.impl.utils import isaac_sim_position_quaternion_to_se3

            >>> transform = isaac_sim_position_quaternion_to_se3([0.1, 0.2, 0.3], [0.0, 0.0, 0.0, 1.0])
            >>> transform.translation.tolist()
            [0.1, 0.2, 0.3]
    """
    position = _to_numpy(position).flatten()
    quaternion = _to_numpy(quaternion).flatten()

    if position.size != 3:
        raise ValueError(f"Position must have 3 elements, got {position.size}.")
    if quaternion.size != 4:
        raise ValueError(f"Quaternion must have 4 elements, got {quaternion.size}.")

    if not np.all(np.isfinite(position)) or not np.all(np.isfinite(quaternion)):
        raise ValueError("Position and quaternion must contain only finite values.")
    scale = np.max(np.abs(quaternion))
    if scale == 0:
        raise ValueError("Quaternion must have nonzero norm.")
    # Scale before normalizing to avoid overflow/underflow for finite inputs.
    quaternion = quaternion / scale
    quaternion = quaternion / np.linalg.norm(quaternion)

    rotation = pin.Quaternion(quaternion).toRotationMatrix()
    return pin.SE3(rotation, position)


def se3_to_isaac_sim_position_quaternion(
    transform: pin.SE3,
) -> tuple[np.ndarray, np.ndarray]:
    """Convert a Pinocchio SE3 transform to Isaac Sim (position, quaternion).

    Args:
        transform: Pinocchio SE3 rigid-body transform.

    Returns:
        Tuple of (position, quaternion) where position is shape (3,) and
        quaternion is shape (4,) in (x, y, z, w) format.

    Example:

        .. code-block:: python

            >>> import pinocchio as pin
            >>> from isaacsim.robot_motion.pink.impl.utils import se3_to_isaac_sim_position_quaternion

            >>> position, quaternion = se3_to_isaac_sim_position_quaternion(pin.SE3.Identity())
            >>> position.tolist(), quaternion.tolist()
            ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0])
    """
    position = transform.translation.copy()
    quat_pin = pin.Quaternion(transform.rotation)
    quaternion = np.array([quat_pin.x, quat_pin.y, quat_pin.z, quat_pin.w])
    return position, quaternion


def map_joint_positions_to_pinocchio(
    joint_names: list[str],
    joint_positions: np.ndarray,
    model: pin.Model,
    q_current: np.ndarray | None = None,
) -> np.ndarray:
    """Map Isaac Sim joint positions to a Pinocchio configuration vector.

    Builds a full Pinocchio configuration vector by placing the provided joint values
    at their correct indices in the model. Joints not in ``joint_names`` retain values
    from ``q_current`` (or the model neutral pose if not given). Names absent from
    the model are ignored.

    Args:
        joint_names: Ordered joint names matching ``joint_positions``.
        joint_positions: Joint position values corresponding to ``joint_names``.
        model: Pinocchio model providing joint index mapping.
        q_current: Base configuration to fill unspecified joints. Pass ``None`` to use the model neutral pose.

    Returns:
        Full Pinocchio configuration vector of size ``model.nq``.

    Raises:
        ValueError: If an input vector has the wrong size, or a named model joint has
            unsupported configuration or velocity dimensions.

    Example:

        .. code-block:: python

            >>> import numpy as np
            >>> import pinocchio as pin
            >>> from isaacsim.robot_motion.pink.impl.utils import map_joint_positions_to_pinocchio

            >>> model = pin.buildSampleModelManipulator()
            >>> q = map_joint_positions_to_pinocchio([model.names[1]], np.array([0.25]), model)
            >>> float(q[model.joints[1].idx_q])
            0.25
    """
    if q_current is not None:
        q = _to_numpy(q_current).flatten().copy()
        if q.size != model.nq:
            raise ValueError(f"Expected q_current of size {model.nq}, got {q.size}.")
    else:
        q = pin.neutral(model)

    positions = _to_numpy(joint_positions).flatten()
    if positions.size != len(joint_names):
        raise ValueError(
            f"Expected one position for each of {len(joint_names)} joint names, got {positions.size} positions."
        )

    for i, name in enumerate(joint_names):
        if not model.existJointName(name):
            continue
        joint_id = model.getJointId(name)
        joint = model.joints[joint_id]
        idx_q = joint.idx_q
        if joint.nq == 1 and joint.nv == 1:
            q[idx_q] = positions[i]
        elif _is_continuous_revolute_joint(joint):
            q[idx_q : idx_q + 2] = [np.cos(positions[i]), np.sin(positions[i])]
        else:
            _raise_unsupported_joint(name, joint)

    return q


def map_pinocchio_velocity_to_joint_state(
    velocity: np.ndarray,
    model: pin.Model,
    controlled_joint_names: list[str],
    robot_joint_space: list[str],
    dt: float,
    q_current: np.ndarray,
    current_joint_positions: np.ndarray,
    *,
    q_integrated: np.ndarray | None = None,
) -> mg.JointState:
    """Convert a Pinocchio tangent velocity to an Isaac Sim JointState with integrated positions.

    Integrates the velocity over ``dt`` to produce target positions and packages both
    positions and velocities into a ``JointState`` for the motion generation API.

    Args:
        velocity: Tangent-space velocity vector of size ``model.nv``.
        model: Pinocchio model.
        controlled_joint_names: Names of joints controlled by the IK solver.
        robot_joint_space: Full ordered joint-space of the robot in Isaac Sim.
        dt: Integration timestep in seconds.
        q_current: Current configuration vector (pre-integration).
        current_joint_positions: Current Isaac Sim positions for ``controlled_joint_names``.
            These preserve the unwrapped angle of continuous joints.
        q_integrated: Configuration already integrated from ``q_current`` using ``velocity``
            and ``dt``. If supplied, reuse it instead of integrating again.

    Returns:
        JointState containing integrated target positions and velocities for controlled joints.

    Raises:
        ValueError: If an input vector has the wrong size, or a controlled joint is missing
            from the model or has unsupported configuration or velocity dimensions.

    Example:

        .. code-block:: python

            >>> import numpy as np
            >>> import pinocchio as pin
            >>> from isaacsim.robot_motion.pink.impl.utils import map_pinocchio_velocity_to_joint_state

            >>> model = pin.buildSampleModelManipulator()
            >>> names = [model.names[1]]
            >>> velocity = np.zeros(model.nv)
            >>> velocity[model.joints[1].idx_v] = 0.5
            >>> command = map_pinocchio_velocity_to_joint_state(
            ...     velocity, model, names, names, dt=0.1,
            ...     q_current=pin.neutral(model), current_joint_positions=np.zeros(1),
            ... )
            >>> round(float(command.positions.numpy()[0]), 2)
            0.05
    """
    velocity = _to_numpy(velocity).flatten()
    q_current = _to_numpy(q_current).flatten()
    current_joint_positions = _to_numpy(current_joint_positions).flatten()

    if velocity.size != model.nv:
        raise ValueError(f"Expected velocity of size {model.nv}, got {velocity.size}.")
    if q_current.size != model.nq:
        raise ValueError(f"Expected q_current of size {model.nq}, got {q_current.size}.")
    if current_joint_positions.size != len(controlled_joint_names):
        raise ValueError(
            f"Expected one current position for each of {len(controlled_joint_names)} controlled joint names, "
            f"got {current_joint_positions.size} positions."
        )

    if q_integrated is None:
        q_new = pin.integrate(model, q_current, velocity * dt)
    else:
        q_new = _to_numpy(q_integrated).flatten()
        if q_new.size != model.nq:
            raise ValueError(f"Expected q_integrated of size {model.nq}, got {q_new.size}.")

    target_positions = np.zeros(len(controlled_joint_names))
    target_velocities = np.zeros(len(controlled_joint_names))

    for i, name in enumerate(controlled_joint_names):
        if not model.existJointName(name):
            raise ValueError(f"Controlled joint '{name}' is missing from the Pinocchio model.")
        joint_id = model.getJointId(name)
        joint = model.joints[joint_id]
        idx_q = joint.idx_q
        idx_v = joint.idx_v
        if joint.nq == 1 and joint.nv == 1:
            target_positions[i] = q_new[idx_q]
        elif _is_continuous_revolute_joint(joint):
            wrapped_position = np.arctan2(q_new[idx_q + 1], q_new[idx_q])
            unwrapped_reference = current_joint_positions[i] + velocity[idx_v] * dt
            target_positions[i] = wrapped_position + 2.0 * np.pi * np.round(
                (unwrapped_reference - wrapped_position) / (2.0 * np.pi)
            )
        else:
            _raise_unsupported_joint(name, joint)
        target_velocities[i] = velocity[idx_v]

    return mg.JointState.from_name(
        robot_joint_space=robot_joint_space,
        positions=(controlled_joint_names, wp.from_numpy(target_positions.astype(np.float32))),
        velocities=(controlled_joint_names, wp.from_numpy(target_velocities.astype(np.float32))),
        efforts=None,
    )


def _is_continuous_revolute_joint(joint: pin.JointModel) -> bool:
    """Check whether a Pinocchio joint uses the unit-circle configuration representation.

    Args:
        joint: Pinocchio joint model to inspect.

    Returns:
        True when the joint has one tangent degree of freedom represented by cosine and sine.
    """
    return joint.nq == 2 and joint.nv == 1


def _raise_unsupported_joint(name: str, joint: pin.JointModel) -> None:
    """Raise an error for a joint that cannot be represented by one Isaac Sim position.

    Args:
        name: Joint name.
        joint: Pinocchio joint model to report.

    Raises:
        ValueError: Always raised because the joint has an unsupported number of degrees of freedom.
    """
    raise ValueError(
        f"Joint '{name}' has unsupported Pinocchio dimensions nq={joint.nq}, nv={joint.nv}. "
        "Only one-degree-of-freedom joints are supported."
    )


def _to_numpy(input_array: list[float] | wp.array | np.ndarray) -> np.ndarray:
    """Convert input to a numpy array.

    Args:
        input_array: Array-like input to convert.

    Returns:
        Numpy array view or copy of the input.
    """
    if isinstance(input_array, wp.array):
        return input_array.numpy()
    return np.asarray(input_array, dtype=np.float64)
