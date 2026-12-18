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

"""Workspace-envelope measurement for config-driven robot arms.

An arm cannot reach everywhere, so a task written in absolute world coordinates
is not portable between arms. The envelope makes that concrete: it is the region
the end-effector link can occupy, measured rather than assumed, and it turns an
out-of-reach waypoint into a task-authoring error that can be named before the
arm is blamed for it.

The measurement samples the arm's own joint space and evaluates forward
kinematics, so every position it reports is backed by a joint configuration that
produces it. Nothing here steps physics or runs a solver. An inverse-kinematics
sweep would answer a harder question - whether a *solver* converges - which
mixes the arm's kinematics together with the backend's behavior, and would leave
every negative result needing separation into "no solution exists" and "this
solver did not find one". Forward sampling has neither problem and costs one
transform chain per sample.

Chain transforms are read from the ``UsdPhysics`` joints between the articulation
root and the end-effector link, which is authored data and needs no simulation.
That independence has one cost worth checking: a link scale or an unusual joint
convention could make the authored chain disagree with the simulated one. Every
measurement therefore evaluates its own forward kinematics at the arm's current
posture, compares the result against the simulated end-effector pose, and
refuses to report an envelope built on a chain that does not agree.

The radial bounds are refined by per-joint coordinate search, because a fully
extended and a fully folded arm are each a single point in the joint space that
random sampling does not land on.

The envelope is a **position** envelope over all tool orientations, because
joint-space sampling reaches a position at whatever orientation the sampled
configuration happens to produce. A position reachable with one tool orientation
can be unreachable with another, so pass ``tool_orientation`` to keep only the
samples whose tool frame lands within a tolerance of it and measure how much the
envelope shrinks.
"""

from __future__ import annotations

import math
import time
from collections.abc import Mapping, Sequence
from typing import Any

import isaacsim.core.experimental.utils.stage as stage_utils
import isaacsim.core.experimental.utils.transform as transform_utils
import numpy as np
import warp as wp
from isaacsim.core.experimental.prims import Articulation, RigidPrim
from pxr import Gf, UsdPhysics

from .controllers._utils import rotation_offset_quat_xyzw, slice_ee_jacobian
from .controllers.robot_ik import _collect_chain_joint_records

# USD names a joint axis by token. A revolute joint rotates about it and a
# prismatic joint slides along it, both in the joint's own frame.
_AXIS_VECTORS = {
    "X": (1.0, 0.0, 0.0),
    "Y": (0.0, 1.0, 0.0),
    "Z": (0.0, 0.0, 1.0),
}

# A revolute joint's effect on the end-effector position repeats every turn, so
# a range wider than one turn samples the same positions twice.
_REVOLUTE_SAMPLING_SPAN = 2.0 * math.pi

# Passes of per-joint coordinate search used to refine the radial bounds, and the
# resolution of each pass. The reach is smooth and flat at both extremes, so a
# few coarse sweeps land on them.
_REFINE_PASSES = 6
_REFINE_RESOLUTION = 21

# Mean samples per occupied cell below which the occupancy grid is too sparse for
# a gap in it to be read as a gap in the workspace.
_MIN_CELL_DENSITY = 4.0


def _axis_vector(axis_token: Any) -> np.ndarray:
    """Return a joint axis token as a unit vector.

    Args:
        axis_token: Value of the joint's ``axis`` attribute.

    Returns:
        Unit axis vector, defaulting to ``X`` for an unset attribute.
    """
    return np.asarray(_AXIS_VECTORS.get(str(axis_token), _AXIS_VECTORS["X"]), dtype=np.float64)


def _rotation_matrix_from_usd_quat(
    quaternion: Gf.Quatd | Gf.Quatf | Gf.Quath | Gf.Quaternion | None,
) -> np.ndarray:
    """Return a rotation matrix for a USD quaternion attribute value.

    Args:
        quaternion: Quaternion read from a joint's local rotation attribute, or
            None when the attribute is unset.

    Returns:
        Rotation matrix, identity when the attribute is unset.
    """
    if quaternion is None:
        return np.eye(3, dtype=np.float64)
    # USD exposes the real and imaginary parts separately; core expects `wxyz`.
    orientation = (float(quaternion.GetReal()), *(float(value) for value in quaternion.GetImaginary()))
    return transform_utils.quaternion_to_rotation_matrix(orientation, dtype=wp.float64, device="cpu").numpy()


def _read_local_frames(joint_prim: Any) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Read a joint's two local frames.

    Args:
        joint_prim: Joint prim to read.

    Returns:
        ``body0`` translation and rotation followed by ``body1`` translation and
        rotation, each expressed in its own body's frame.
    """
    joint = UsdPhysics.Joint(joint_prim)
    frames: list[np.ndarray] = []
    for position_attr, rotation_attr in (
        (joint.GetLocalPos0Attr(), joint.GetLocalRot0Attr()),
        (joint.GetLocalPos1Attr(), joint.GetLocalRot1Attr()),
    ):
        position = position_attr.Get() if position_attr else None
        rotation = rotation_attr.Get() if rotation_attr else None
        frames.append(
            np.zeros(3, dtype=np.float64)
            if position is None
            else np.asarray([float(position[index]) for index in range(3)], dtype=np.float64)
        )
        frames.append(_rotation_matrix_from_usd_quat(rotation))
    return frames[0], frames[1], frames[2], frames[3]


class ArmKinematics:
    """Forward kinematics of one arm's root-to-end-effector chain.

    Evaluates the end-effector pose in the articulation root link's frame from
    joint values alone, using the transforms authored on the ``UsdPhysics`` joints
    between the two links. Evaluation is vectorized, so one call covers a whole
    batch of configurations.

    Build one with :func:`build_arm_kinematics` rather than directly, because the
    chain has to be resolved against the loaded articulation first.

    Args:
        dof_names: Chain joint names in kinematic order.
        steps: Per-joint chain transforms, as assembled by
            :func:`build_arm_kinematics`.
        limits: Sampling range per chain joint, ordered like `dof_names`.
    """

    def __init__(self, dof_names: Sequence[str], steps: Sequence[Mapping[str, Any]], limits: np.ndarray) -> None:
        self._dof_names = list(dof_names)
        self._steps = list(steps)
        self._limits = np.asarray(limits, dtype=np.float64).reshape(-1, 2)

    @property
    def dof_names(self) -> list[str]:
        """Return the chain joint names in kinematic order.

        Returns:
            Joint names, matching the column order of a joint-value batch.
        """
        return list(self._dof_names)

    @property
    def limits(self) -> np.ndarray:
        """Return the sampling range per chain joint.

        Returns:
            Lower and upper bound per joint, shape ``(num_joints, 2)``.
        """
        return self._limits.copy()

    def step_offsets(self) -> list[float]:
        """Return how far each chain step displaces the link it leads to.

        Summing these bounds the reach from above, because a chain laid out
        straight is the longest it can be, and the bound needs no posture and no
        simulation to state.

        Returns:
            Offset magnitude per chain step, in stage linear units.

        Example:

        .. code-block:: python

            >>> sum(kinematics.step_offsets())  # doctest: +NO_CHECK
            0.82311
        """
        return [
            float(np.linalg.norm(step["position0"])) + float(np.linalg.norm(step["position1"])) for step in self._steps
        ]

    def compute_poses(self, joint_values: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Evaluate the end-effector pose for a batch of joint configurations.

        Args:
            joint_values: Joint values, shape ``(N, num_joints)``, ordered like
                :attr:`dof_names`.

        Returns:
            End-effector positions of shape ``(N, 3)`` and rotation matrices of
            shape ``(N, 3, 3)``, both in the articulation root link's frame.

        Example:

        .. code-block:: python

            >>> import numpy as np

            >>> positions, rotations = kinematics.compute_poses(np.zeros((1, 6)))  # doctest: +NO_CHECK
        """
        position, rotation, _ = self._walk(joint_values, with_jacobian=False)
        return position, rotation

    def compute_poses_and_jacobians(self, joint_values: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Evaluate poses and geometric Jacobians in one traversal of the chain.

        Args:
            joint_values: Joint values, shape ``(N, num_joints)``, in chain order.

        Returns:
            Positions, rotation matrices, and linear-first Jacobians in the root link frame.
        """
        return self._walk(joint_values, with_jacobian=True)

    def compute_manipulability(self, joint_values: np.ndarray) -> np.ndarray:
        """Evaluate the smallest end-effector Jacobian singular value per configuration.

        This is what separates a position the arm can merely touch from one it can
        be driven around in. The Jacobian is assembled from the same chain the
        poses come from, so it needs no simulation either.

        Args:
            joint_values: Joint values, shape ``(N, num_joints)``, ordered like
                :attr:`dof_names`.

        Returns:
            Smallest singular value per configuration, shape ``(N,)``.

        Example:

        .. code-block:: python

            >>> import numpy as np

            >>> kinematics.compute_manipulability(np.zeros((1, 6)))  # doctest: +NO_CHECK
        """
        return np.linalg.svd(self.compute_jacobians(joint_values), compute_uv=False)[..., -1]

    def compute_jacobians(self, joint_values: np.ndarray) -> np.ndarray:
        """Evaluate the end-effector Jacobian for a batch of joint configurations.

        The angular rows of a revolute joint's column are that joint's axis in
        the articulation root link's frame, and the linear rows of a prismatic
        joint's column are its slide direction, so this is also how a joint's
        motion axis is read without an articulation to query.

        Args:
            joint_values: Joint values, shape ``(N, num_joints)``, ordered like
                :attr:`dof_names`.

        Returns:
            Jacobians of shape ``(N, 6, num_joints)``, in the articulation root
            link's frame, with the linear rows first.

        Example:

        .. code-block:: python

            >>> import numpy as np

            >>> kinematics.compute_jacobians(np.zeros((1, 6))).shape  # doctest: +NO_CHECK
            (1, 6, 6)
        """
        return self._walk(joint_values, with_jacobian=True)[2]

    def _walk(
        self, joint_values: np.ndarray, *, with_jacobian: bool
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray | None]:
        """Compose the chain for a batch of joint configurations.

        Args:
            joint_values: Joint values, shape ``(N, num_joints)``.
            with_jacobian: Also assemble the end-effector Jacobian, which needs
                each joint's axis and origin in the base frame.

        Returns:
            End-effector positions, rotation matrices, and the end-effector
            Jacobian of shape ``(N, 6, num_joints)`` or None.
        """
        values = np.atleast_2d(np.asarray(joint_values, dtype=np.float64))
        count = values.shape[0]
        identity = np.broadcast_to(np.eye(3, dtype=np.float64), (count, 3, 3))
        rotation = identity.copy()
        position = np.zeros((count, 3), dtype=np.float64)
        axes = np.zeros((count, 3, len(self._dof_names)), dtype=np.float64)
        origins = np.zeros((count, 3, len(self._dof_names)), dtype=np.float64)
        prismatic = np.zeros(len(self._dof_names), dtype=bool)

        for step in self._steps:
            column = step["dof_column"]
            motion = np.zeros((count, 3), dtype=np.float64)
            if column is None:
                joint_rotation = identity
            elif step["is_prismatic"]:
                joint_rotation = identity
                motion = values[:, column, None] * step["axis"][None, :]
            else:
                # A rotation vector is the unit joint axis scaled by its angle in radians.
                rotation_vectors = values[:, column, None] * step["axis"][None, :]
                joint_rotation = transform_utils.rotation_vector_to_matrix(
                    rotation_vectors, dtype=wp.float64, device="cpu"
                ).numpy()

            if with_jacobian and column is not None:
                # The joint acts in the frame `T(position0, rotation0)` places, so
                # that is where its axis and origin have to be read from.
                frame = rotation @ step["rotation0"]
                axes[:, :, column] = np.einsum("nij,j->ni", frame, step["axis"])
                origins[:, :, column] = position + np.einsum("nij,j->ni", rotation, step["position0"])
                prismatic[column] = step["is_prismatic"]

            step_rotation = step["rotation0"] @ joint_rotation @ step["rotation1_transpose"]
            step_position = (
                step["position0"][None, :]
                + motion @ step["rotation0"].T
                - np.einsum("nij,j->ni", step_rotation, step["position1"])
            )
            position = position + np.einsum("nij,nj->ni", rotation, step_position)
            rotation = rotation @ step_rotation

        if not with_jacobian:
            return position, rotation, None

        linear = np.cross(axes, position[:, :, None] - origins, axisa=1, axisb=1, axisc=1)
        linear[:, :, prismatic] = axes[:, :, prismatic]
        angular = np.where(prismatic[None, None, :], 0.0, axes)
        return position, rotation, np.concatenate([linear, angular], axis=1)


def build_arm_kinematics(
    articulation_path: str,
    ee_link_name: str,
    *,
    dof_limits: Mapping[str, tuple[float, float]] | None = None,
) -> ArmKinematics:
    """Build the forward kinematics of one arm's root-to-end-effector chain.

    Args:
        articulation_path: Prim path of the articulation root.
        ee_link_name: End-effector link name.
        dof_limits: Sampling range per chain joint. Read from each joint's own
            authored limits when omitted. A revolute range wider than one turn
            is shortened to the turn starting at its lower limit, because a
            wider range samples the same end-effector positions twice.

    Returns:
        Chain kinematics ready to evaluate.

    Raises:
        RuntimeError: If no chain resolves from the articulation root to
            `ee_link_name`, or a joint on it is neither revolute, prismatic, nor
            fixed.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop.arm_workspace import build_arm_kinematics

        >>> build_arm_kinematics("/World/ur3e/root_joint", "wrist_3_link")  # doctest: +NO_CHECK
    """
    records = _collect_chain_joint_records(articulation_path, ee_link_name)
    if not records:
        raise RuntimeError(
            f"No kinematic chain resolves from articulation root '{articulation_path}' to end-effector link "
            f"'{ee_link_name}', so its forward kinematics cannot be built."
        )
    return build_chain_kinematics(records, ee_link_name, stage=stage_utils.get_current_stage(), dof_limits=dof_limits)


def build_chain_kinematics(
    records: Sequence[Mapping[str, Any]],
    ee_link_name: str,
    *,
    stage: Any,
    dof_limits: Mapping[str, tuple[float, float]] | None = None,
) -> ArmKinematics:
    """Assemble chain kinematics from joint records already walked.

    The records carry which joints the chain crosses and in which direction;
    everything else comes from the joints' own authored frames. Taking the stage
    as an argument is what lets a chain be evaluated on a composed in-memory
    stage, before anything is loaded and with no articulation to query.

    Args:
        records: Joint records along the chain in kinematic order, each naming
            its ``joint_path``, ``joint_name``, whether it ``is_fixed``, and
            whether the walk crossed it ``forward``.
        ee_link_name: End-effector link name, used in error messages.
        stage: Stage holding the joints.
        dof_limits: Sampling range per chain joint. Read from each joint's own
            authored limits when omitted.

    Returns:
        Chain kinematics ready to evaluate.

    Raises:
        RuntimeError: If a joint on the chain is neither revolute, prismatic,
            nor fixed.
    """
    steps: list[dict[str, Any]] = []
    dof_names: list[str] = []
    limits: list[tuple[float, float]] = []

    for record in records:
        prim = stage.GetPrimAtPath(record["joint_path"])
        position0, rotation0, position1, rotation1 = _read_local_frames(prim)
        is_prismatic = bool(prim.IsA(UsdPhysics.PrismaticJoint))
        is_revolute = bool(prim.IsA(UsdPhysics.RevoluteJoint))

        if record["is_fixed"]:
            axis = _AXIS_VECTORS["X"]
            column = None
        elif is_revolute or is_prismatic:
            axis_attr = (
                UsdPhysics.PrismaticJoint(prim).GetAxisAttr()
                if is_prismatic
                else UsdPhysics.RevoluteJoint(prim).GetAxisAttr()
            )
            axis = _axis_vector(axis_attr.Get() if axis_attr else None)
            column = len(dof_names)
            dof_names.append(record["joint_name"])
            limits.append(_joint_sampling_range(prim, record["joint_name"], is_prismatic, dof_limits))
        else:
            raise RuntimeError(
                f"Joint '{record['joint_path']}' on the chain to '{ee_link_name}' is neither revolute, "
                "prismatic, nor fixed, so its contribution to the chain is not known."
            )

        if not record["forward"]:
            # A joint relates `body0` to `body1`. A chain walked the other way
            # crosses the same joint inverted, which is its two local frames
            # exchanged and its motion reversed about the same joint frame.
            position0, rotation0, position1, rotation1 = position1, rotation1, position0, rotation0
            axis = -np.asarray(axis, dtype=np.float64)

        steps.append(
            {
                "axis": np.asarray(axis, dtype=np.float64),
                "dof_column": column,
                "is_prismatic": is_prismatic,
                "position0": position0,
                "rotation0": rotation0,
                "position1": position1,
                "rotation1_transpose": rotation1.T,
            }
        )

    return ArmKinematics(dof_names, steps, np.asarray(limits, dtype=np.float64).reshape(-1, 2))


def _joint_sampling_range(
    joint_prim: Any,
    joint_name: str,
    is_prismatic: bool,
    dof_limits: Mapping[str, tuple[float, float]] | None,
) -> tuple[float, float]:
    """Choose the range one chain joint is sampled over.

    Args:
        joint_prim: Joint prim, read when the caller supplies no range.
        joint_name: Joint name, used to look up a supplied range.
        is_prismatic: Whether the joint slides rather than rotates.
        dof_limits: Ranges supplied by the caller, keyed by joint name.

    Returns:
        Lower and upper sampling bound.
    """
    lower: float | None = None
    upper: float | None = None
    joint_key = str(joint_prim.GetPath()) if joint_prim is not None else joint_name
    if dof_limits is not None and (joint_key in dof_limits or joint_name in dof_limits):
        lower, upper = (float(value) for value in dof_limits[joint_key if joint_key in dof_limits else joint_name])
    else:
        joint = UsdPhysics.PrismaticJoint(joint_prim) if is_prismatic else UsdPhysics.RevoluteJoint(joint_prim)
        lower_attr = joint.GetLowerLimitAttr()
        upper_attr = joint.GetUpperLimitAttr()
        raw_lower = lower_attr.Get() if lower_attr else None
        raw_upper = upper_attr.Get() if upper_attr else None
        if raw_lower is not None and raw_upper is not None:
            scale = 1.0 if is_prismatic else math.pi / 180.0
            lower = float(raw_lower) * scale
            upper = float(raw_upper) * scale

    unusable = lower is None or upper is None or not math.isfinite(lower) or not math.isfinite(upper) or lower > upper
    if unusable:
        # An unset or inverted limit pair marks a joint as free. A prismatic joint
        # with no authored travel has no default extent to invent, so it is held.
        return (0.0, 0.0) if is_prismatic else (-0.5 * _REVOLUTE_SAMPLING_SPAN, 0.5 * _REVOLUTE_SAMPLING_SPAN)
    if is_prismatic or upper - lower <= _REVOLUTE_SAMPLING_SPAN:
        return lower, upper
    # Any one full turn inside the range reaches every position the range does.
    return lower, lower + _REVOLUTE_SAMPLING_SPAN


def _refine_reach(kinematics: ArmKinematics, start: np.ndarray, *, maximize: bool) -> float:
    """Refine a radial bound by per-joint coordinate search.

    Random sampling never lands on a fully extended or a fully folded arm,
    because each is a single point in the joint space. Reach is smooth and flat
    at both, so sweeping one joint at a time from the best sample converges on
    them.

    Args:
        kinematics: Chain to evaluate.
        start: Joint values to start from.
        maximize: Search for the furthest reach rather than the closest.

    Returns:
        Refined distance from the arm base to the end effector.
    """
    limits = kinematics.limits
    current = np.asarray(start, dtype=np.float64).reshape(-1).copy()
    best = float(np.linalg.norm(kinematics.compute_poses(current[None, :])[0][0]))

    for _ in range(_REFINE_PASSES):
        improved = False
        for column in range(current.shape[0]):
            lower, upper = limits[column]
            if upper <= lower:
                continue
            candidates = np.repeat(current[None, :], _REFINE_RESOLUTION, axis=0)
            candidates[:, column] = np.linspace(lower, upper, _REFINE_RESOLUTION)
            distances = np.linalg.norm(kinematics.compute_poses(candidates)[0], axis=1)
            index = int(np.argmax(distances) if maximize else np.argmin(distances))
            candidate = float(distances[index])
            if (candidate > best + 1e-9) if maximize else (candidate < best - 1e-9):
                best = candidate
                current = candidates[index]
                improved = True
        if not improved:
            break
    return best


def _build_occupancy(positions: np.ndarray, cell_size: float) -> dict[str, Any]:
    """Bin sampled end-effector positions into a coarse occupancy grid.

    Args:
        positions: Sampled positions in the arm base frame, shape ``(N, 3)``.
        cell_size: Grid cell edge length.

    Returns:
        Grid origin, shape, per-cell sample counts, and boolean occupancy.
    """
    # One empty cell of padding keeps every occupied cell off the array border,
    # so an erosion can treat an off-grid neighbor as unoccupied.
    origin = positions.min(axis=0) - cell_size
    indices = np.floor((positions - origin) / cell_size).astype(np.int64)
    shape = tuple(int(value) for value in indices.max(axis=0) + 2)
    counts = np.zeros(shape, dtype=np.int64)
    np.add.at(counts, (indices[:, 0], indices[:, 1], indices[:, 2]), 1)
    return {"origin": origin, "shape": shape, "counts": counts, "occupancy": counts > 0}


def _erode(mask: np.ndarray) -> np.ndarray:
    """Drop every cell of a boolean grid that has an unoccupied face neighbor.

    Args:
        mask: Boolean occupancy grid.

    Returns:
        Eroded grid of the same shape.
    """
    eroded = np.zeros_like(mask)
    eroded[1:-1, 1:-1, 1:-1] = (
        mask[1:-1, 1:-1, 1:-1]
        & mask[:-2, 1:-1, 1:-1]
        & mask[2:, 1:-1, 1:-1]
        & mask[1:-1, :-2, 1:-1]
        & mask[1:-1, 2:, 1:-1]
        & mask[1:-1, 1:-1, :-2]
        & mask[1:-1, 1:-1, 2:]
    )
    return eroded


def _fit_inner_box(occupancy: np.ndarray) -> tuple[np.ndarray, np.ndarray] | None:
    """Grow a box of occupied cells outward from the grid's deepest interior cell.

    Seeding at the cell furthest from the workspace boundary is what keeps the box
    out of the void around the arm base. A box grown from the centroid of the
    sampled positions would start inside that void.

    Args:
        occupancy: Boolean occupancy grid.

    Returns:
        Inclusive lower and upper cell indices, or None when no cell survives a
        single erosion and there is therefore no interior to grow from.
    """
    deepest = _erode(occupancy)
    if not deepest.any():
        return None
    while True:
        candidate = _erode(deepest)
        if not candidate.any():
            break
        deepest = candidate

    seed = np.asarray(np.unravel_index(int(np.argmax(deepest)), deepest.shape), dtype=np.int64)
    lower = seed.copy()
    upper = seed.copy()
    shape = np.asarray(occupancy.shape, dtype=np.int64)

    growing = True
    while growing:
        growing = False
        for axis in range(3):
            for step in (-1, 1):
                trial_lower = lower.copy()
                trial_upper = upper.copy()
                if step < 0:
                    trial_lower[axis] -= 1
                else:
                    trial_upper[axis] += 1
                if (trial_lower < 0).any() or (trial_upper >= shape).any():
                    continue
                block = tuple(slice(trial_lower[index], trial_upper[index] + 1) for index in range(3))
                if occupancy[block].all():
                    lower, upper = trial_lower, trial_upper
                    growing = True
    return lower, upper


def _link_to_tool_quats(link_wxyz: np.ndarray, offset_degrees: Sequence[float]) -> np.ndarray:
    """Express measured end-effector link orientations in the teleop tool convention.

    ``RobotIKController.update_targets`` drives the link to ``q_target * q_offset``,
    so removing the offset is what makes a measured link orientation comparable
    with a target that would produce it.

    Args:
        link_wxyz: Link orientation or batch in ``wxyz`` order, shape ``(4,)`` or ``(N, 4)``.
        offset_degrees: The definition's end-effector rotation offset.

    Returns:
        Orientations in ``wxyz`` order, shape ``(N, 4)``.
    """
    offset = rotation_offset_quat_xyzw(*offset_degrees)
    inverse = np.asarray([offset[3], -offset[0], -offset[1], -offset[2]], dtype=np.float64)
    link = np.atleast_2d(np.asarray(link_wxyz, dtype=np.float64))
    # Core multiplication expects matching batch shapes for both operands.
    inverse_batch = np.broadcast_to(inverse, link.shape).copy()
    return transform_utils.quaternion_multiplication(link, inverse_batch, dtype=wp.float64, device="cpu").numpy()


def _tool_orientation_angles(
    rotations: np.ndarray,
    offset_degrees: Sequence[float],
    base_rotation: np.ndarray,
    target_wxyz: Sequence[float],
) -> np.ndarray:
    """Return each sample's tool-frame angular distance from a requested orientation.

    Args:
        rotations: Sampled end-effector rotations in the arm base frame, shape
            ``(N, 3, 3)``.
        offset_degrees: The definition's end-effector rotation offset.
        base_rotation: Rotation from the arm base frame to world.
        target_wxyz: Requested tool orientation in ``wxyz`` order.

    Returns:
        Angular distance in radians per sample, shape ``(N,)``.
    """
    link_orientations = transform_utils.rotation_matrix_to_quaternion(
        base_rotation[None] @ rotations, dtype=wp.float64, device="cpu"
    ).numpy()
    tool = _link_to_tool_quats(link_orientations, offset_degrees)
    dots = np.abs(tool @ np.asarray(target_wxyz, dtype=np.float64))
    return 2.0 * np.arccos(np.clip(dots, -1.0, 1.0))


def measure_arm_workspace(
    context: Mapping[str, Any],
    *,
    samples: int = 20000,
    cell_size: float = 0.05,
    seed: int = 0,
    tool_orientation: Sequence[float] | None = None,
    orientation_tolerance: float = math.radians(20.0),
    min_manipulability: float = 0.0,
    reach_margin: float = 0.01,
    fk_tolerance: float = 0.005,
) -> dict[str, dict[str, Any]]:
    """Measure the reachable end-effector region of every configured arm.

    Samples each arm's joint space, evaluates forward kinematics on the sampled
    configurations, and summarises the result three ways: radial bounds refined
    onto the fully extended and fully folded configurations, a coarse occupancy
    grid, and the largest box of occupied cells grown from the grid's deepest
    interior cell. Physics is not stepped and no solver runs.

    The result is a position envelope over all tool orientations unless
    `tool_orientation` is given, in which case only samples whose tool frame
    lands within `orientation_tolerance` of it are kept and the envelope
    describes what is reachable while holding that orientation.

    Reaching a position and being able to work at it are different questions, and
    `min_manipulability` is what separates them. Left at zero the envelope is
    pure reachability, which is the right answer for judging whether a target is
    out of reach: it never calls a reachable target unreachable. Raised, it keeps
    only the samples whose posture is well enough conditioned to be driven, which
    is the right answer for deciding where to put task objects, because the
    positions an arm can only touch by folding back on itself are exactly the
    ones it cannot then move around in. Those two envelopes are not
    interchangeable - measure each for its own purpose.

    Args:
        context: Context returned by
            :func:`~isaacsim.replicator.teleop.setup_arm_controllers_async`.
        samples: Joint configurations to evaluate per arm.
        cell_size: Occupancy grid cell edge length, in stage linear units.
        seed: Seed for the joint-space sampler, so a measurement repeats exactly.
        tool_orientation: Tool orientation in ``wxyz`` order to hold the envelope
            to. Pass None to measure over all orientations.
        orientation_tolerance: How far in radians a sample's tool frame may
            differ from `tool_orientation` and still be kept.
        min_manipulability: Smallest end-effector Jacobian singular value a
            sample's posture has to reach to be kept. Zero keeps every reachable
            posture.
        reach_margin: Relative slack applied to the radial bounds when a position
            is tested against them.
        fk_tolerance: How far the chain's own forward kinematics may disagree
            with the simulated end-effector pose before the measurement is
            refused, in stage linear units.

    Returns:
        Envelope per side. Each carries ``reach_min`` and ``reach_max`` with the
        ``base_position`` and ``base_rotation`` they are measured from, and
        ``bounds`` saying whether those bounds were refined or only sampled.
        ``inner_box`` holds the fitted box in the arm base frame, ``occupancy``
        and ``occupied_cells`` describe the grid, ``box_volume_fraction`` says
        how much of the occupied volume the box captures, ``orientation`` and
        ``manipulability`` record what was filtered out, ``fk_residual`` carries
        the agreement check, and ``elapsed_seconds`` the cost.

    Raises:
        RuntimeError: If an arm's chain cannot be built, drives different joints
            than IK does, keeps no sample at the requested tool orientation, or
            its forward kinematics disagree with the simulated end effector by
            more than `fk_tolerance`.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import measure_arm_workspace

        >>> envelopes = measure_arm_workspace(context)  # doctest: +NO_CHECK
        >>> envelopes["right"]["reach_max"]  # doctest: +NO_CHECK
        0.5457
    """
    return {
        side: _measure_side_workspace(
            context,
            side,
            samples=samples,
            cell_size=cell_size,
            seed=seed,
            tool_orientation=tool_orientation,
            orientation_tolerance=orientation_tolerance,
            min_manipulability=min_manipulability,
            reach_margin=reach_margin,
            fk_tolerance=fk_tolerance,
        )
        for side in context["active_sides"]
    }


def _measure_side_workspace(
    context: Mapping[str, Any],
    side: str,
    *,
    samples: int,
    cell_size: float,
    seed: int,
    tool_orientation: Sequence[float] | None,
    orientation_tolerance: float,
    min_manipulability: float,
    reach_margin: float,
    fk_tolerance: float,
) -> dict[str, Any]:
    """Measure one arm's reachable end-effector region.

    Args:
        context: Context returned by
            :func:`~isaacsim.replicator.teleop.setup_arm_controllers_async`.
        side: Controller side to measure.
        samples: Joint configurations to evaluate.
        cell_size: Occupancy grid cell edge length.
        seed: Seed for the joint-space sampler.
        tool_orientation: Tool orientation to hold the envelope to, or None.
        orientation_tolerance: Angular tolerance on `tool_orientation`.
        min_manipulability: Smallest Jacobian singular value a kept posture needs.
        reach_margin: Relative slack on the radial bounds.
        fk_tolerance: Allowed disagreement with the simulated end effector.

    Returns:
        Envelope for one arm.

    Raises:
        RuntimeError: If the chain cannot be built, drives different joints than
            IK does, keeps no sample after filtering, or disagrees with the
            simulated end effector.
    """
    started = time.perf_counter()
    validation = context["validation"][side]
    robot = context["robots"][side]
    ee_link_name = context["specs"][side]["end_effector"]["link_name"]

    kinematics = build_arm_kinematics(validation.articulation_path, ee_link_name, dof_limits=_read_dof_limits(robot))
    if list(kinematics.dof_names) != list(validation.arm_dof_names):
        raise RuntimeError(
            f"The chain built for the {side} arm drives {kinematics.dof_names}, but IK drives "
            f"{list(validation.arm_dof_names)}, so an envelope measured from it would describe a "
            "different arm."
        )

    base_position, base_rotation = _read_base_frame(robot)
    fk_residual = _check_forward_kinematics(context, side, robot, kinematics, base_position, base_rotation)
    if fk_residual > fk_tolerance:
        raise RuntimeError(
            f"The {side} arm's authored chain places its end effector {fk_residual:.6f} from where the "
            f"simulation reports it, against a tolerance of {fk_tolerance:.6f}. The authored transforms do "
            "not describe the simulated arm - a scaled link is the usual cause - so an envelope measured "
            "from them would be wrong."
        )

    limits = kinematics.limits
    generator = np.random.default_rng(seed)
    joint_values = generator.uniform(limits[:, 0], limits[:, 1], size=(int(samples), limits.shape[0]))
    positions, rotations = kinematics.compute_poses(joint_values)

    kept = np.ones(positions.shape[0], dtype=bool)
    orientation: dict[str, Any] = {"mode": "any", "tolerance": None}
    if tool_orientation is not None:
        angles = _tool_orientation_angles(
            rotations, context["ee_rotation_offsets"][side], base_rotation, tool_orientation
        )
        kept &= angles <= float(orientation_tolerance)
        orientation = {
            "mode": "constrained",
            "tool_orientation": tuple(float(value) for value in tool_orientation),
            "tolerance": float(orientation_tolerance),
        }

    manipulability: dict[str, Any] = {"floor": float(min_manipulability)}
    if min_manipulability > 0.0:
        values = kinematics.compute_manipulability(joint_values)
        kept &= values >= float(min_manipulability)
        manipulability["max_kept"] = float(values[kept].max()) if kept.any() else 0.0

    orientation["kept_samples"] = int(kept.sum())
    orientation["kept_fraction"] = float(kept.mean())
    if not kept.any():
        raise RuntimeError(
            f"Every sampled configuration of the {side} arm was filtered out, so there is no envelope to "
            f"report. Tool orientation held: {orientation['mode']}; manipulability floor: "
            f"{min_manipulability}. Widen the tolerance, lower the floor, or raise the sample count."
        )
    positions = positions[kept]
    joint_values = joint_values[kept]

    distances = np.linalg.norm(positions, axis=1)
    furthest = int(np.argmax(distances))
    closest = int(np.argmin(distances))
    reach_max = float(distances[furthest])
    reach_min = float(distances[closest])
    if tool_orientation is None and min_manipulability <= 0.0:
        # Refinement sweeps one joint at a time, so it leaves both filters
        # immediately: a tool orientation and a manipulability floor each cut a
        # thin subset out of the joint space. A filtered envelope's bounds are
        # therefore sampled rather than refined, which underestimates them.
        reach_max = _refine_reach(kinematics, joint_values[furthest], maximize=True)
        reach_min = _refine_reach(kinematics, joint_values[closest], maximize=False)
        bounds = "refined"
    else:
        bounds = "sampled"

    grid = _build_occupancy(positions, cell_size)
    occupied_cells = int(grid["occupancy"].sum())
    occupied_volume = occupied_cells * float(cell_size) ** 3
    density = float(positions.shape[0]) / max(occupied_cells, 1)

    inner_box: dict[str, Any] | None = None
    box = _fit_inner_box(grid["occupancy"])
    if box is not None:
        # Cell centres rather than cell bounds: a cell counts as occupied because
        # a sample landed in it, and its centre is the point closest to that
        # evidence.
        lower = grid["origin"] + (box[0] + 0.5) * cell_size
        upper = grid["origin"] + (box[1] + 0.5) * cell_size
        extent = upper - lower
        inner_box = {
            "min": tuple(float(value) for value in lower),
            "max": tuple(float(value) for value in upper),
            "extent": tuple(float(value) for value in extent),
            "volume": float(np.prod(extent)),
        }

    base_orientation = transform_utils.rotation_matrix_to_quaternion(
        base_rotation, dtype=wp.float64, device="cpu"
    ).numpy()
    return {
        "arm": context["assignments"][side],
        "side": side,
        "frame": "articulation root link",
        "base_position": tuple(float(value) for value in base_position),
        "base_rotation": tuple(tuple(float(value) for value in row) for row in base_rotation),
        "base_orientation": tuple(float(value) for value in base_orientation),
        "dof_names": list(kinematics.dof_names),
        "joint_ranges": {
            name: (float(limits[index, 0]), float(limits[index, 1])) for index, name in enumerate(kinematics.dof_names)
        },
        "measured_at": _read_tool_pose(context, side),
        "sample_count": int(samples),
        "seed": int(seed),
        "reach_min": reach_min,
        "reach_max": reach_max,
        "bounds": bounds,
        "reach_margin": float(reach_margin),
        "cell_size": float(cell_size),
        "grid_origin": tuple(float(value) for value in grid["origin"]),
        "grid_shape": tuple(int(value) for value in grid["shape"]),
        "occupancy": grid["occupancy"],
        "occupied_cells": occupied_cells,
        "occupied_volume": occupied_volume,
        "cell_density": density,
        "void_test_available": bool(density >= _MIN_CELL_DENSITY),
        "inner_box": inner_box,
        "box_volume_fraction": (
            0.0 if inner_box is None or occupied_volume <= 0.0 else inner_box["volume"] / occupied_volume
        ),
        "orientation": orientation,
        "manipulability": manipulability,
        "fk_residual": fk_residual,
        "elapsed_seconds": time.perf_counter() - started,
    }


def _read_tool_pose(context: Mapping[str, Any], side: str) -> dict[str, Any]:
    """Read one arm's current tool pose in the convention a target is commanded in.

    The envelope records this because it is the posture the arm is actually
    standing in when the measurement is taken - normally its declared home, which
    a definition chose for being well conditioned. That makes it the natural
    origin for an anchor, and the measured reach makes it the natural scale.

    Args:
        context: Context returned by
            :func:`~isaacsim.replicator.teleop.setup_arm_controllers_async`.
        side: Controller side to read.

    Returns:
        World ``position`` of the end-effector link and its ``orientation`` in
        ``wxyz`` order, mapped onto the shared teleop tool convention.
    """
    positions, orientations = context["ee_links"][side].get_world_poses()
    position = np.asarray(positions.numpy(), dtype=np.float64).reshape(-1, 3)[0]
    link = np.asarray(orientations.numpy(), dtype=np.float64).reshape(-1, 4)
    tool = _link_to_tool_quats(link, context["ee_rotation_offsets"][side])[0]
    return {
        "position": tuple(float(value) for value in position),
        "orientation": tuple(float(value) for value in tool),
    }


def _read_dof_limits(robot: Articulation) -> dict[str, tuple[float, float]] | None:
    """Read an articulation's joint limits by joint name.

    These are the limits PhysX enforces, which is what makes them the right
    sampling bounds: a definition can be sampled only over postures the
    simulation would actually allow.

    Args:
        robot: Articulation to read.

    Returns:
        Lower and upper limit per DOF name, or None while the physics tensor
        entity is invalid and the authored limits have to be read instead.
    """
    if not robot.is_physics_tensor_entity_valid():
        return None
    names = list(robot.dof_names or [])
    lower, upper = (array.numpy().reshape(-1) for array in robot.get_dof_limits())
    result = {}
    paths = list(robot.dof_paths[0])
    for index, name in enumerate(names):
        limits = (float(lower[index]), float(upper[index]))
        if len(paths) == len(names):
            result[str(paths[index])] = limits
        if names.count(name) == 1:
            result[name] = limits
    return result


def _read_base_frame(robot: Articulation) -> tuple[np.ndarray, np.ndarray]:
    """Read the world pose of an articulation's root link.

    Args:
        robot: Articulation to read.

    Returns:
        Root link world position and rotation matrix.
    """
    root_link = RigidPrim(str(robot.link_paths[0][0]), reset_xform_op_properties=False)
    positions, orientations = root_link.get_world_poses()
    position = np.asarray(positions.numpy(), dtype=np.float64).reshape(-1, 3)[0]
    orientation = np.asarray(orientations.numpy(), dtype=np.float64).reshape(-1, 4)[0]
    rotation = transform_utils.quaternion_to_rotation_matrix(orientation, dtype=wp.float64, device="cpu").numpy()
    return position, rotation


def _check_forward_kinematics(
    context: Mapping[str, Any],
    side: str,
    robot: Articulation,
    kinematics: ArmKinematics,
    base_position: np.ndarray,
    base_rotation: np.ndarray,
) -> float:
    """Compare the chain's forward kinematics against the simulated end effector.

    Args:
        context: Context returned by
            :func:`~isaacsim.replicator.teleop.setup_arm_controllers_async`.
        side: Controller side being measured.
        robot: Articulation to read joint positions from.
        kinematics: Chain to evaluate.
        base_position: Root link world position.
        base_rotation: Root link world rotation matrix.

    Returns:
        Distance between the predicted and the simulated end-effector position.

    Raises:
        RuntimeError: If the articulation's joint positions cannot be read.
    """
    if not robot.is_physics_tensor_entity_valid():
        raise RuntimeError(
            f"Cannot check the {side} arm's forward kinematics while its physics tensor entity is invalid. "
            "Start the timeline before measuring the workspace."
        )
    positions = robot.get_dof_positions().numpy().reshape(-1)
    indices = context["controller"].get_arm_dof_indices(side)
    predicted = kinematics.compute_poses(np.asarray(positions[indices], dtype=np.float64)[None, :])[0][0]
    measured = np.asarray(context["ee_links"][side].get_world_poses()[0].numpy(), dtype=np.float64).reshape(-1, 3)[0]
    return float(np.linalg.norm(base_rotation @ predicted + base_position - measured))


def measure_arm_manipulability(context: Mapping[str, Any]) -> dict[str, float]:
    """Return the smallest singular value of every configured arm's Jacobian.

    This is how far the arm is from a degenerate configuration. At zero the end
    effector has a direction it cannot be moved in at any joint rate, so a
    differential solver has nothing to follow there. It is read from the
    articulation's own Jacobian rather than from the solver, so it means the same
    thing whichever backend is driving the arm.

    Args:
        context: Context returned by
            :func:`~isaacsim.replicator.teleop.setup_arm_controllers_async`.

    Returns:
        Smallest singular value of the end-effector Jacobian restricted to the
        controlled joints, per side. ``nan`` for a side whose Jacobian cannot be
        read, which is the case while the timeline is stopped.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import measure_arm_manipulability

        >>> measure_arm_manipulability(context)  # doctest: +NO_CHECK
        {'right': 0.1219}
    """
    values: dict[str, float] = {}
    for side in context["active_sides"]:
        robot = context["robots"][side]
        indices = context["controller"].get_arm_dof_indices(side)
        if not indices or not robot.is_physics_tensor_entity_valid():
            values[side] = float("nan")
            continue
        try:
            block = slice_ee_jacobian(
                robot.get_jacobian_matrices().numpy(),
                robot.num_dofs,
                context["ee_link_indices"][side],
                np.asarray(indices, dtype=np.int64),
            )
        except (AssertionError, RuntimeError):
            values[side] = float("nan")
            continue
        values[side] = float(np.linalg.svd(block[0], compute_uv=False)[-1])
    return values


def is_position_in_workspace(envelope: Mapping[str, Any], position: Sequence[float]) -> bool:
    r"""Check a world position against a measured workspace envelope.

    Two tests decide it, and it is the same pair the move report's ``unreachable``
    verdict uses. The first is the radial shell between the envelope's refined
    ``reach_min`` and ``reach_max``, widened by its ``reach_margin``; both bounds
    come from a coordinate search that lands on the fully extended and fully
    folded configurations, so the shell is tight. The shell is a necessary
    condition rather than a sufficient one, because a radius says nothing about
    direction, so the second test asks whether the position sits in an empty patch
    of the occupancy grid.

    The grid test only runs on a grid dense enough for an empty patch to mean
    something, which the envelope reports as ``void_test_available``. A sparse
    envelope therefore falls back to the shell alone and can call an out-of-reach
    direction reachable, which is the safe direction to be wrong in\\: a caller
    is told the target might be reachable rather than told an arm is broken.

    Args:
        envelope: Envelope from :func:`measure_arm_workspace`.
        position: World position of the end-effector link.

    Returns:
        Whether the position lies inside the measured envelope.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import is_position_in_workspace

        >>> is_position_in_workspace(envelopes["right"], (0.3, 0.2, 0.4))  # doctest: +NO_CHECK
        True
    """
    return _classify_position(envelope, position)["inside"]


def measure_envelope_base_drift(envelope: Mapping[str, Any], base_position: Sequence[float]) -> float:
    r"""Return how far an arm's base has moved since its envelope was measured.

    Every reading in an envelope is anchored to the base pose it was taken at\\:
    the radial shell is measured from that origin and the occupancy grid is
    expressed in that frame. Repositioning the arm therefore invalidates the
    whole envelope, and nothing about the envelope itself shows it, because the
    numbers stay perfectly self-consistent while describing a place the arm has
    left.

    Re-measure with :func:`measure_arm_workspace` after a base move rather than
    correcting the reading. The measurement steps no physics and runs no solver,
    so it costs milliseconds.

    Args:
        envelope: Envelope from :func:`measure_arm_workspace`.
        base_position: Current world position of the articulation's root link.

    Returns:
        Distance between the two, in stage linear units.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import measure_envelope_base_drift

        >>> measure_envelope_base_drift(envelopes["right"], (0.0, 0.0, 0.4))  # doctest: +NO_CHECK
        0.0
    """
    measured_at = np.asarray(envelope["base_position"], dtype=np.float64).reshape(3)
    return float(np.linalg.norm(np.asarray(base_position, dtype=np.float64).reshape(3) - measured_at))


def _is_grid_neighborhood_empty(envelope: Mapping[str, Any], position: Sequence[float]) -> bool:
    """Check whether a world position sits in an empty patch of the occupancy grid.

    A single empty cell is not evidence of anything, because a cell is only
    occupied when a sampled configuration happened to land in it. The whole
    surrounding block being empty is, which is why the test is on the
    neighborhood rather than the cell.

    Args:
        envelope: Envelope from :func:`measure_arm_workspace`.
        position: World position of the end-effector link.

    Returns:
        Whether the position's cell and all of its neighbors are unoccupied.
    """
    occupancy = envelope.get("occupancy")
    if occupancy is None:
        return False
    rotation = np.asarray(envelope["base_rotation"], dtype=np.float64).reshape(3, 3)
    base = np.asarray(envelope["base_position"], dtype=np.float64)
    local = rotation.T @ (np.asarray(position, dtype=np.float64) - base)
    cell = np.floor((local - np.asarray(envelope["grid_origin"], dtype=np.float64)) / envelope["cell_size"])
    shape = np.asarray(occupancy.shape, dtype=np.int64)
    lower = np.clip(cell.astype(np.int64) - 1, 0, shape - 1)
    upper = np.clip(cell.astype(np.int64) + 2, 0, shape)
    if (lower >= upper).any():
        return True
    block = tuple(slice(int(lower[index]), int(upper[index])) for index in range(3))
    return not bool(occupancy[block].any())


def _classify_position(envelope: Mapping[str, Any], position: Sequence[float]) -> dict[str, Any]:
    """Test a world position against an envelope and report the numbers behind it.

    Args:
        envelope: Envelope from :func:`measure_arm_workspace`.
        position: World position of the end-effector link.

    Returns:
        Whether the position is inside, its distance from the arm base, the bounds
        it was compared against, and why it was judged outside.
    """
    base = np.asarray(envelope["base_position"], dtype=np.float64)
    distance = float(np.linalg.norm(np.asarray(position, dtype=np.float64) - base))
    margin = float(envelope.get("reach_margin", 0.0))
    upper = float(envelope["reach_max"]) * (1.0 + margin)
    lower = float(envelope["reach_min"]) * (1.0 - margin)
    void_tested = bool(envelope.get("void_test_available"))
    reason = None
    if distance > upper:
        reason = "beyond the measured reach"
    elif distance < lower:
        reason = "inside the unreachable region around the base"
    elif void_tested and _is_grid_neighborhood_empty(envelope, position):
        reason = "in a gap in the measured reachable region"
    return {
        "inside": reason is None,
        "base_distance": distance,
        "reach_min": float(envelope["reach_min"]),
        "reach_max": float(envelope["reach_max"]),
        "reach_margin": margin,
        "void_tested": void_tested,
        "reason": reason,
    }


def workspace_anchor_position(envelope: Mapping[str, Any], fractions: Sequence[float]) -> tuple[float, float, float]:
    r"""Turn an offset given as a fraction of measured reach into a world position.

    This is what makes an arm task portable. An anchor written as
    ``(0.2, 0.0, -0.1)`` is "a fifth of this arm's reach forward and a tenth of
    it down, from wherever this arm's tool sits at its declared posture", so one
    task file places its objects inside a UR3e's workspace and inside a Franka's
    without either arm's coordinates being written into it. Both quantities come
    from the envelope\\: ``measured_at`` is the tool pose the measurement was
    taken from and ``reach_max`` is the scale.

    The anchor is deliberately *not* resolved inside the envelope's
    ``inner_box``. A box inscribed in a reachable set is centred on the thickest
    part of that set, which for an arm is the region it folds back into behind
    its own base - positions it can touch but cannot hold a tool orientation at.
    Anchoring on the declared posture instead keeps a task where the arm is well
    conditioned, which is the only region a commanded pose reliably tracks in.

    Fractions large enough to leave the workspace are legal, which is how a task
    authors a deliberately out-of-reach target. Check the result with
    :func:`is_position_in_workspace` when that is not the intent.

    Args:
        envelope: Envelope from :func:`measure_arm_workspace`.
        fractions: Signed offset along each world axis, as a fraction of the
            measured ``reach_max``.

    Returns:
        World position.

    Raises:
        ValueError: If the envelope does not record the tool pose it was measured
            from, so an anchor has no origin to resolve against.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import workspace_anchor_position

        >>> workspace_anchor_position(envelopes["right"], (0.2, 0.0, -0.1))  # doctest: +NO_CHECK
    """
    measured_at = envelope.get("measured_at")
    if not measured_at:
        raise ValueError(
            f"The envelope for the {envelope.get('side', 'unknown')} arm does not record the tool pose it was "
            "measured from, so a fractional anchor has no origin. Measure it through measure_arm_workspace."
        )
    origin = np.asarray(measured_at["position"], dtype=np.float64).reshape(3)
    offset = np.asarray(fractions, dtype=np.float64).reshape(3) * float(envelope["reach_max"])
    return tuple(float(value) for value in origin + offset)
