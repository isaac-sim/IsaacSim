# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Robot arm IK lifecycle manager - orchestrates per-arm IK solvers for VR teleop.

``RobotIKController`` is the entry point called by ``TeleopManager``.  It
creates and drives a per-arm IK solver (position-based or velocity-based) and
only touches the solver through three methods::

    set_target(position, orientation)
    compute() -> np.ndarray | None
    reset()

Swapping in a different IK backend (Lula, learned policy, etc.) is a drop-in
replacement - just match the same interface.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field
from enum import Enum
from typing import Literal

import carb
import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.prim as prim_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
import omni.usd
from isaacsim.core.experimental.prims import Articulation, RigidPrim
from pxr import Sdf, UsdPhysics

from .._controller_offsets import offset_target_position
from ..coordinate_utils import CoordinateSystem, transform_pose
from ..stage_assessment import assess_teleop_target
from ._utils import (
    DEFAULT_ROTATION_OFFSET_DEG,
    FLOATING_BASE_MESSAGE,
    quat_mul_xyzw,
    rotation_offset_quat_xyzw,
    validate_solver_parameter,
)
from .joint_binding import bind_joint_paths
from .lm_ik import LMIKController
from .pink_ik import PinkIKController
from .position_ik import PositionBasedIKController
from .timing import IKTiming, resolve_control_dt
from .velocity_ik import VelocityBasedIKController


class IKMethod(Enum):
    """Differential IK update methods for position-based solver.

    DAMPED_LEAST_SQUARES:
        Most stable default for VR. Handles singularities better and damps jitter.
    PSEUDOINVERSE:
        Direct tracking when well-conditioned, but can be unstable near singularities.
    TRANSPOSE:
        Lightweight and sometimes reactive, but gain-sensitive and less robust.
    SVD:
        Numerically robust with singular-value thresholding, usually heaviest compute.
    """

    DAMPED_LEAST_SQUARES = "damped-least-squares"
    PSEUDOINVERSE = "pseudoinverse"
    TRANSPOSE = "transpose"
    SVD = "singular-value-decomposition"

    @property
    def description(self) -> str:
        """Return a human-readable description of this IK method.

        Returns:
            The requested value.
        """
        return {
            IKMethod.DAMPED_LEAST_SQUARES: "Most stable default; damped near singularities.",
            IKMethod.PSEUDOINVERSE: "Direct tracking, can be unstable near singularities.",
            IKMethod.TRANSPOSE: "Cheapest update; robust but usually less accurate.",
            IKMethod.SVD: "Robust singular-value filtering; typically heaviest compute.",
        }[self]


class IKSolverType(Enum):
    """Available IK solver backends.

    Each member carries capability metadata so UI and lifecycle code can
    query ``supports_method`` / ``supports_gain`` instead of hard-coding
    solver-specific ``if`` checks.
    """

    POSITION_BASED = "position-based"
    VELOCITY_BASED = "velocity-based"
    LEVENBERG_MARQUARDT = "levenberg-marquardt"
    PINK = "pink"

    @property
    def supports_method(self) -> bool:
        """Whether this solver uses the :class:`IKMethod` selection.

        Returns:
            The requested value.
        """
        return self in (IKSolverType.POSITION_BASED, IKSolverType.VELOCITY_BASED)

    @property
    def supports_gain(self) -> bool:
        """Whether this solver exposes a gain parameter.

        Returns:
            The requested value.
        """
        return self == IKSolverType.VELOCITY_BASED

    @property
    def supports_pink_advanced(self) -> bool:
        """Whether this solver exposes PINK-specific task tuning.

        Returns:
            The requested value.
        """
        return self == IKSolverType.PINK

    @property
    def supported_settings(self) -> frozenset[str]:
        """Solver tuning fields this backend can apply, before method-specific filtering."""
        common = {"target_smoothing_time", "max_joint_speed"}
        specific = {
            self.POSITION_BASED: {"method", "scale", "damping"},
            self.VELOCITY_BASED: {"method", "gain", "damping"},
            self.LEVENBERG_MARQUARDT: {"scale", "damping"},
            self.PINK: {"pink_qp_solver", "pink_response_rate", "pink_posture_cost", "pink_lm_damping"},
        }
        return frozenset(common | specific[self])

    @property
    def label(self) -> str:
        """Human-readable name for UI display.

        Returns:
            The requested value.
        """
        return {
            "position-based": "Position-based",
            "velocity-based": "Velocity-based",
            "levenberg-marquardt": "Levenberg-Marquardt",
            "pink": "PINK",
        }[self.value]

    @property
    def description(self) -> str:
        """One-line description for tooltips.

        Returns:
            The requested value.
        """
        return {
            "position-based": "Single-step Jacobian differential IK with configurable inversion method.",
            "velocity-based": "Velocity-space IK with proportional gain.",
            "levenberg-marquardt": "Bounded nonlinear LM with recomputed FK/Jacobians, adaptive damping, and rejected worsening steps.",
            "pink": "PINK task-based QP IK (Pinocchio backend) with joint limits and posture regularisation.",
        }[self.value]


@dataclass
class IKValidationResult:
    """Result of IK arm validation."""

    valid: bool
    message: str
    articulation_path: str = ""
    link_names: list[str] = field(default_factory=list)
    dof_names: list[str] = field(default_factory=list)
    num_dofs: int = 0
    arm_dofs: int | None = None
    articulation_root_paths: list[str] = field(default_factory=list)
    is_fixed_base: bool | None = None
    arm_dof_names: list[str] = field(default_factory=list)
    arm_dof_indices: list[int] = field(default_factory=list)
    arm_dof_paths: list[str] = field(default_factory=list)


@dataclass
class _ArmState:
    """Per-arm configuration and runtime state."""

    path: str | None = None
    ee_link_name: str = ""
    ee_rot_x_deg: float = DEFAULT_ROTATION_OFFSET_DEG
    ee_rot_y_deg: float = DEFAULT_ROTATION_OFFSET_DEG
    ee_rot_z_deg: float = DEFAULT_ROTATION_OFFSET_DEG
    target_position_offset: tuple[float, float, float] = (0.0, 0.0, 0.0)
    ik_method: IKMethod = IKMethod.SVD
    explicit_num_arm_dofs: int | None = None
    arm_dof_names: list[str] = field(default_factory=list)
    arm_dof_indices: list[int] = field(default_factory=list)
    arm_dof_paths: list[str] = field(default_factory=list)
    runtime_binding_checked: bool = False
    scale: float = 1.0
    damping: float = 0.05
    timing: IKTiming = field(default_factory=IKTiming)
    solver_type: IKSolverType = IKSolverType.POSITION_BASED
    gain: float = 5.0
    pink_qp_solver: str = "daqp"
    pink_posture_cost: float = 1e-3
    pink_lm_damping: float = 1.0
    running: bool = False
    enabled: bool = False
    prev_reachable: bool = True
    velocity_targets_active: bool = False
    resolved_path: str | None = None
    robot: Articulation | None = None
    ee_link: RigidPrim | None = None
    ee_link_index: int = -1
    ctrl: PositionBasedIKController | VelocityBasedIKController | LMIKController | PinkIKController | None = None


_SolverFactory = Callable[
    [_ArmState],
    PositionBasedIKController | VelocityBasedIKController | LMIKController | PinkIKController,
]
_StatusChangedCallback = Callable[[str, bool], None]


# ---------------------------------------------------------------------------
# Solver factory registry
# ---------------------------------------------------------------------------


def _make_position_ik(arm: _ArmState) -> PositionBasedIKController:
    return PositionBasedIKController(
        robot=arm.robot,
        ee_link=arm.ee_link,
        ee_link_index=arm.ee_link_index,
        num_arm_dofs=len(arm.arm_dof_indices),
        arm_dof_indices=arm.arm_dof_indices,
        method=arm.ik_method.value,
        scale=arm.scale,
        damping=arm.damping,
        timing=arm.timing,
    )


def _make_velocity_ik(arm: _ArmState) -> VelocityBasedIKController:
    return VelocityBasedIKController(
        robot=arm.robot,
        ee_link=arm.ee_link,
        ee_link_index=arm.ee_link_index,
        num_arm_dofs=len(arm.arm_dof_indices),
        arm_dof_indices=arm.arm_dof_indices,
        method=arm.ik_method.value,
        damping=arm.damping,
        gain=arm.gain,
        timing=arm.timing,
    )


def _make_lm_ik(arm: _ArmState) -> LMIKController:
    return LMIKController(
        robot=arm.robot,
        ee_link=arm.ee_link,
        ee_link_index=arm.ee_link_index,
        num_arm_dofs=len(arm.arm_dof_indices),
        arm_dof_indices=arm.arm_dof_indices,
        damping=arm.damping,
        scale=arm.scale,
        timing=arm.timing,
    )


def _make_pink_ik(arm: _ArmState) -> PinkIKController:
    return PinkIKController(
        robot=arm.robot,
        ee_link=arm.ee_link,
        ee_link_index=arm.ee_link_index,
        num_arm_dofs=len(arm.arm_dof_indices),
        arm_dof_indices=arm.arm_dof_indices,
        ee_link_name=arm.ee_link_name.rsplit("/", 1)[-1],
        articulation_path=arm.resolved_path,
        # PhysX resolves the articulation at its root link (for example,
        # ``.../ur3e/base_link``), but the USD joints are commonly authored as
        # siblings below the configured robot prim.  Export that original scope
        # so PINK can see the complete kinematic tree.
        export_root_path=arm.path or arm.resolved_path,
        solver=arm.pink_qp_solver,
        posture_cost=arm.pink_posture_cost,
        lm_damping=arm.pink_lm_damping,
        timing=arm.timing,
    )


_SOLVER_FACTORY: dict[IKSolverType, _SolverFactory] = {
    IKSolverType.POSITION_BASED: _make_position_ik,
    IKSolverType.VELOCITY_BASED: _make_velocity_ik,
    IKSolverType.LEVENBERG_MARQUARDT: _make_lm_ik,
    IKSolverType.PINK: _make_pink_ik,
}


def _find_articulation_root_paths(prim_path: str) -> list[str]:
    """List every articulation root at or under a prim path.

    ``Articulation.fetch_articulation_root_api_prim_paths`` returns only the
    first root it finds, so a parent prim holding several robots resolves to one
    of them with no indication that the others exist.

    Args:
        prim_path: Prim path to search.

    Returns:
        Articulation root prim paths in ascending path order.
    """
    return assess_teleop_target(prim_path, "articulation", search_children=True).candidate_paths


def _read_physics_fixed_base(robot: Articulation) -> bool | None:
    """Read whether an articulation has a fixed base from its Jacobian layout.

    ``get_jacobian_matrices`` returns one column per DOF for a fixed base and
    six extra root columns for a floating base.  A world-anchoring joint in USD
    is not sufficient on its own: the articulation root has to be applied to
    that joint, so only the simulated layout answers the question.

    Args:
        robot: Articulation to query.

    Returns:
        Whether the base is fixed, or None while the physics tensor entity is
        invalid - the layout is observable only during simulation.
    """
    try:
        if not robot.is_physics_tensor_entity_valid():
            return None
        return bool(robot.get_jacobian_matrices().numpy().shape[-1] == robot.num_dofs)
    except (AssertionError, AttributeError, RuntimeError):
        return None


def _collect_chain_joint_records(art_path: str, ee_link_name: str) -> list[dict] | None:
    """Collect the joints from an articulation root to a given EE link, in order.

    Builds a body-to-body adjacency graph from USD joints, then BFS-walks
    from the root link to the EE link.  Fixed joints are included, because they
    contribute a constant transform to the chain even though they contribute no
    DOF.

    Each record carries the joint prim path, its name, the two bodies it
    relates, and whether the walk crossed it from ``body0`` to ``body1``.  The
    direction is what lets a caller compose the chain's transforms: a joint
    traversed the other way contributes the inverse of its own transform.

    Args:
        art_path: Prim path of the articulation root.
        ee_link_name: Name of the end-effector link to walk to.

    Returns:
        Joint records along the root-to-EE chain in kinematic order, or None when
        the chain cannot be resolved.
    """
    if not stage_utils.is_stage_set() and omni.usd.get_context().get_stage() is None:
        return None
    stage = stage_utils.get_current_stage()

    try:
        robot = Articulation(art_path)
        if app_utils.is_playing():
            robot.get_dof_positions()
        link_names = list(robot.link_names)
        all_link_paths = [str(p) for p in robot.link_paths[0]]
        if ee_link_name.startswith("/"):
            ee_idx = all_link_paths.index(ee_link_name)
        elif link_names.count(ee_link_name) == 1:
            ee_idx = link_names.index(ee_link_name)
        else:
            return None
        ee_link_path = all_link_paths[ee_idx]
        root_link_path = all_link_paths[0]
    except Exception:
        return None

    if ee_link_path == root_link_path:
        return []

    link_path_set = set(all_link_paths)

    # Search for joints under the articulation root and under the parent
    # of every link (covers assembled robots where gripper links live in
    # a separate subtree).
    search_roots: set[str] = {art_path}
    for lp in all_link_paths:
        search_roots.add(str(Sdf.Path(lp).GetParentPath()))

    visited_joint_paths: set[str] = set()
    adjacency: dict[str, list[dict]] = {}

    for root_path in search_roots:
        prim = stage.GetPrimAtPath(root_path)
        if not prim:
            continue
        joint_prims = prim_utils.get_all_matching_child_prims(
            prim,
            predicate=lambda candidate, _: candidate.IsA(UsdPhysics.Joint),
            include_self=True,
        )
        for p in joint_prims:
            jp = str(p.GetPath())
            if jp in visited_joint_paths:
                continue
            visited_joint_paths.add(jp)

            joint_api = UsdPhysics.Joint(p)
            b0_targets = joint_api.GetBody0Rel().GetTargets()
            b1_targets = joint_api.GetBody1Rel().GetTargets()
            b0 = str(b0_targets[0]) if b0_targets else None
            b1 = str(b1_targets[0]) if b1_targets else None
            if not b0 or not b1 or b0 not in link_path_set or b1 not in link_path_set:
                continue

            # A fixed joint links two bodies without contributing a DOF.
            is_fixed = bool(p.IsA(UsdPhysics.FixedJoint))
            shared = {
                "joint_path": jp,
                "joint_name": Sdf.Path(jp).name,
                "body0_path": b0,
                "body1_path": b1,
                "is_fixed": is_fixed,
            }
            adjacency.setdefault(b0, []).append({**shared, "next_link_path": b1, "forward": True})
            adjacency.setdefault(b1, []).append({**shared, "next_link_path": b0, "forward": False})

    queue: deque[tuple[str, list[dict]]] = deque([(root_link_path, [])])
    visited: set[str] = {root_link_path}

    while queue:
        current, records = queue.popleft()
        if current == ee_link_path:
            return records
        for record in adjacency.get(current, []):
            neighbor = record["next_link_path"]
            if neighbor not in visited:
                visited.add(neighbor)
                queue.append((neighbor, [*records, record]))

    return None


def _collect_chain_joint_names(art_path: str, ee_link_name: str) -> list[str] | None:
    """Collect the movable joint names from an articulation root to a given EE link.

    Args:
        art_path: Prim path of the articulation root.
        ee_link_name: Name of the end-effector link to walk to.

    Returns:
        Joint names along the root-to-EE chain in kinematic order, or None when
        the chain cannot be resolved.
    """
    records = _collect_chain_joint_records(art_path, ee_link_name)
    if records is None:
        return None
    return [record["joint_name"] for record in records if not record["is_fixed"]]


def _count_chain_dofs(art_path: str, ee_link_name: str) -> int | None:
    """Count movable joints from articulation root to a given EE link.

    Args:
        art_path: Prim path of the articulation root.
        ee_link_name: Name of the end-effector link to walk to.

    Returns:
        Number of movable joints on the root-to-EE chain, or None when the
        chain cannot be resolved.
    """
    joint_names = _collect_chain_joint_names(art_path, ee_link_name)
    return None if joint_names is None else len(joint_names)


# ---------------------------------------------------------------------------
# Lifecycle manager
# ---------------------------------------------------------------------------


class RobotIKController:
    """Drives robot arms from VR 6DOF targets via IK.

    Creates a per-arm IK solver (position-based or velocity-based).  The
    manager only calls ``set_target`` / ``compute`` / ``reset`` on the solver
    - replacing the backend requires no changes here.

    Per-side configuration:
    - Articulation prim path (e.g. ``/World/Franka``)
    - End-effector link name (e.g. ``panda_hand``)

    The controlled DOFs are the movable joints on the kinematic chain from the
    articulation root to the end-effector link, matched to articulation DOFs by
    name.  Joints outside that chain - a gripper sharing the articulation, for
    example - are never written to.

    The configured prim path must resolve to exactly one articulation root.
    Jacobian-based solvers require a fixed base; PINK accepts a moving root.
    :meth:`validate` rejects paths spanning several roots and, during
    simulation, floating bases for Jacobian-based solvers. Before simulation,
    the base type is not observable, so a Jacobian-based solver refuses a
    floating base on its first step.

    Args:
        target_coordinate_system: Value for target coordinate system.
    """

    def __init__(self, target_coordinate_system: CoordinateSystem = CoordinateSystem.ISAAC_SIM) -> None:
        self._target_coordinate_system = target_coordinate_system
        self._arms: dict[str, _ArmState] = {
            "left": _ArmState(),
            "right": _ArmState(),
        }
        self._on_status_changed: _StatusChangedCallback | None = None

    def _arm(self, side: str) -> _ArmState:
        return self._arms[side]

    # ------------------------------------------------------------------
    # Global settings
    # ------------------------------------------------------------------

    def set_on_status_changed(self, callback: _StatusChangedCallback | None) -> None:
        """Register a callback invoked when reachability changes.

        Signature: ``callback(side: str, reachable: bool)``.

        Args:
            callback: Value for callback.
        """
        self._on_status_changed = callback

    def set_coordinate_system(self, target_coordinate_system: CoordinateSystem) -> None:
        """Set the source coordinate system for input VR wrist pose data.

        Args:
            target_coordinate_system: Value for target coordinate system.
        """
        self._target_coordinate_system = target_coordinate_system

    # ------------------------------------------------------------------
    # Per-arm configuration
    # ------------------------------------------------------------------

    def set_articulation_path(self, side: Literal["left", "right"], prim_path: str | None) -> None:
        """Set the articulation prim path for one side.

        Args:
            side: Value for side.
            prim_path: Value for prim path.
        """
        arm = self._arm(side)
        if arm.path == prim_path:
            return
        self.destroy(side)
        arm.path = prim_path

    def set_ee_link_name(self, side: Literal["left", "right"], name: str) -> None:
        """Set the end-effector link name for one side.

        Args:
            side: Value for side.
            name: Value for name.
        """
        self._arm(side).ee_link_name = name or ""

    def set_ee_rotation_offsets(
        self,
        side: Literal["left", "right"],
        x_deg: float = DEFAULT_ROTATION_OFFSET_DEG,
        y_deg: float = DEFAULT_ROTATION_OFFSET_DEG,
        z_deg: float = DEFAULT_ROTATION_OFFSET_DEG,
    ) -> None:
        """Set the local-frame XYZ end-effector rotation offsets for one side.

        Args:
            side: Value for side.
            x_deg: Value for x deg.
            y_deg: Value for y deg.
            z_deg: Value for z deg.
        """
        arm = self._arm(side)
        arm.ee_rot_x_deg = float(x_deg)
        arm.ee_rot_y_deg = float(y_deg)
        arm.ee_rot_z_deg = float(z_deg)

    def compute_arm_dofs(self, side: Literal["left", "right"]) -> int | None:
        """Return the number of movable joints from root to the current EE link.

        Uses BFS over the USD joint graph.  Returns ``None`` when the
        chain cannot be determined (no path set, no EE link, etc.).

        Args:
            side: Value for side.

        Returns:
            The requested value.
        """
        arm = self._arm(side)
        if not arm.resolved_path or not arm.ee_link_name:
            return None
        return _count_chain_dofs(arm.resolved_path, arm.ee_link_name)

    def compute_arm_dof_names(self, side: Literal["left", "right"]) -> list[str] | None:
        """Return the movable joint names from root to the current EE link.

        Uses BFS over the USD joint graph.  Returns ``None`` when the
        chain cannot be determined (no path set, no EE link, etc.).

        Args:
            side: Value for side.

        Returns:
            Joint names in kinematic order, or None when the chain is unresolved.

        Example:

        .. code-block:: python

            controller = RobotIKController()
            controller.set_articulation_path("right", "/World/Robot")
            controller.set_ee_link_name("right", "wrist_3_link")
            if controller.validate("right").valid:
                names = controller.compute_arm_dof_names("right")
        """
        arm = self._arm(side)
        if not arm.resolved_path or not arm.ee_link_name:
            return None
        return _collect_chain_joint_names(arm.resolved_path, arm.ee_link_name)

    def get_arm_dof_indices(self, side: Literal["left", "right"]) -> list[int]:
        """Return the articulation DOF indices IK writes to for one side.

        Populated by :meth:`validate` and :meth:`configure`; empty before either
        has succeeded.

        Args:
            side: Value for side.

        Returns:
            DOF indices in ascending articulation order.

        Example:

        .. code-block:: python

            controller = RobotIKController()
            controller.set_articulation_path("right", "/World/Robot")
            controller.set_ee_link_name("right", "wrist_3_link")
            if controller.validate("right").valid:
                indices = controller.get_arm_dof_indices("right")
        """
        return list(self._arm(side).arm_dof_indices)

    def set_num_arm_dofs(self, side: Literal["left", "right"], n: int) -> None:
        """Pin the expected number of arm DOFs for one side.

        The controlled joints are always derived from the root-to-EE kinematic
        chain.  An explicit count is an assertion about that chain, so validation
        fails when the two disagree and names both.  Pass a value below 1 to drop
        the assertion and accept whatever the chain yields.

        Args:
            side: Value for side.
            n: Expected number of movable joints between the root and the EE link.
        """
        self._arm(side).explicit_num_arm_dofs = n if n > 0 else None

    def set_ik_method(self, side: Literal["left", "right"], method: IKMethod) -> None:
        """Set the differential IK method for one side.

        Args:
            side: Value for side.
            method: Value for method.
        """
        arm = self._arm(side)
        arm.ik_method = method
        if arm.ctrl is not None and arm.solver_type.supports_method:
            arm.ctrl.method = method.value

    def get_ik_method(self, side: Literal["left", "right"]) -> IKMethod:
        """Return the current IK method for one side.

        Args:
            side: Value for side.

        Returns:
            The requested value.
        """
        return self._arm(side).ik_method

    def set_scale(self, side: Literal["left", "right"], scale: float) -> None:
        """Set the position/LM step scale, preserving the value while other solvers are selected.

        Args:
            side: Value for side.
            scale: Value for scale.
        """
        arm = self._arm(side)
        arm.scale = validate_solver_parameter(scale, "scale")
        if arm.ctrl is not None and "scale" in arm.solver_type.supported_settings:
            arm.ctrl.scale = arm.scale

    def set_damping(self, side: Literal["left", "right"], damping: float) -> None:
        """Set DLS/LM damping; stored but inactive for PINK and non-DLS methods.

        Args:
            side: Value for side.
            damping: Value for damping.
        """
        arm = self._arm(side)
        arm.damping = max(1e-6, validate_solver_parameter(damping, "damping"))
        if arm.ctrl is not None and "damping" in arm.solver_type.supported_settings:
            arm.ctrl.damping = arm.damping

    def get_scale(self, side: Literal["left", "right"]) -> float:
        """Return the saved step scale, including when inactive for the selected solver."""
        return self._arm(side).scale

    def get_damping(self, side: Literal["left", "right"]) -> float:
        """Return saved DLS/LM damping, including when inactive for the selected method."""
        return self._arm(side).damping

    def get_supported_settings(self, side: Literal["left", "right"]) -> frozenset[str]:
        """Return tuning fields effective for this side's current solver and method.

        Unsupported values can remain stored in a profile for switching back to
        another solver. They are not applied to the active backend.
        """
        arm = self._arm(side)
        settings = arm.solver_type.supported_settings
        if arm.solver_type.supports_method and arm.ik_method != IKMethod.DAMPED_LEAST_SQUARES:
            settings = settings - {"damping"}
        return frozenset(settings)

    def set_target_smoothing_time(self, side: Literal["left", "right"], value: float) -> None:
        """Set target smoothing time in physical time units."""
        arm = self._arm(side)
        arm.timing.smoothing_time = validate_solver_parameter(value, "target_smoothing_time")
        if arm.ctrl is not None:
            arm.ctrl.timing.smoothing_time = arm.timing.smoothing_time

    def get_target_smoothing_time(self, side: Literal["left", "right"]) -> float:
        """Return target smoothing time in physical time units."""
        return self._arm(side).timing.smoothing_time

    def set_max_joint_speed(self, side: Literal["left", "right"], value: float) -> None:
        """Set max joint speed in physical time units."""
        arm = self._arm(side)
        arm.timing.max_joint_speed = validate_solver_parameter(value, "max_joint_speed")
        if arm.ctrl is not None:
            arm.ctrl.timing.max_joint_speed = arm.timing.max_joint_speed

    def get_max_joint_speed(self, side: Literal["left", "right"]) -> float:
        """Return max joint speed in physical time units."""
        return self._arm(side).timing.max_joint_speed

    def set_pink_response_rate(self, side: Literal["left", "right"], value: float) -> None:
        """Set pink response rate in physical time units."""
        arm = self._arm(side)
        arm.timing.response_rate = validate_solver_parameter(value, "pink_response_rate")
        if arm.ctrl is not None:
            arm.ctrl.timing.response_rate = arm.timing.response_rate

    def get_pink_response_rate(self, side: Literal["left", "right"]) -> float:
        """Return pink response rate in physical time units."""
        return self._arm(side).timing.response_rate

    def set_solver_type(self, side: Literal["left", "right"], solver_type: IKSolverType) -> tuple[bool, str]:
        """Switch IK solver type. Lightweight swap if already set up.

        Args:
            side: Value for side.
            solver_type: Value for solver type.

        Returns:
            The requested value.
        """
        arm = self._arm(side)
        if arm.solver_type == solver_type:
            return True, f"Switched to {solver_type.value}"
        available, reason = self.get_solver_availability(solver_type)
        if not available:
            return False, reason
        previous_solver_type = arm.solver_type
        previous_ctrl = arm.ctrl
        arm.solver_type = solver_type
        if arm.robot is not None and arm.ee_link is not None:
            try:
                new_ctrl = self._create_solver(arm)
            except (ImportError, RuntimeError) as exc:
                arm.solver_type = previous_solver_type
                arm.ctrl = previous_ctrl
                message = f"Solver creation failed ({solver_type.value}): {exc}"
                carb.log_warn(f"[Teleop][IK] {message}")
                return False, message
            if previous_ctrl is not None:
                previous_ctrl.reset()
            self._stop_velocity_targets(arm)
            arm.ctrl = new_ctrl
        return True, f"Switched to {solver_type.value}"

    def get_solver_type(self, side: Literal["left", "right"]) -> IKSolverType:
        """Return the current IK solver type for one side.

        Args:
            side: Value for side.

        Returns:
            The requested value.
        """
        return self._arm(side).solver_type

    @staticmethod
    def get_solver_availability(solver_type: IKSolverType) -> tuple[bool, str]:
        """Return whether the requested solver backend is currently available.

        Args:
            solver_type: Value for solver type.

        Returns:
            The requested value.
        """
        if solver_type == IKSolverType.PINK:
            return PinkIKController.get_backend_status()
        return True, ""

    def set_gain(self, side: Literal["left", "right"], value: float) -> None:
        """Set the gain for solvers that support it. Applied live if running.

        Args:
            side: Value for side.
            value: Value for value.
        """
        clamped = max(0.01, validate_solver_parameter(value, "gain"))
        arm = self._arm(side)
        arm.gain = clamped
        if arm.ctrl is not None and arm.solver_type.supports_gain:
            arm.ctrl.gain = clamped

    def get_gain(self, side: Literal["left", "right"]) -> float:
        """Return the current gain value for one side.

        Args:
            side: Value for side.

        Returns:
            The requested value.
        """
        return self._arm(side).gain

    def set_pink_qp_solver(self, side: Literal["left", "right"], solver_name: str) -> tuple[bool, str]:
        """Set the QP backend used by the PINK solver.

        Args:
            side: Value for side.
            solver_name: Value for solver name.

        Returns:
            The requested value.
        """
        try:
            normalized = PinkIKController.normalize_qp_solver_name(solver_name)
        except ValueError as exc:
            return False, str(exc)

        available, reason = PinkIKController.get_qp_solver_status(normalized)
        if not available:
            return False, reason

        arm = self._arm(side)
        arm.pink_qp_solver = normalized
        if isinstance(arm.ctrl, PinkIKController):
            arm.ctrl.qp_solver = normalized
        return True, f"PINK QP solver set to {normalized}"

    def get_pink_qp_solver(self, side: Literal["left", "right"]) -> str:
        """Return the PINK QP solver name for one side.

        Args:
            side: Value for side.

        Returns:
            The requested value.
        """
        return self._arm(side).pink_qp_solver

    @staticmethod
    def get_pink_qp_solver_names() -> tuple[str, ...]:
        """Return the names of all supported PINK QP solver backends.

        Returns:
            The requested value.
        """
        return PinkIKController.supported_qp_solvers()

    @staticmethod
    def get_pink_qp_solver_availability(solver_name: str) -> tuple[bool, str]:
        """Return availability status of a PINK QP solver backend.

        Args:
            solver_name: Value for solver name.

        Returns:
            The requested value.
        """
        return PinkIKController.get_qp_solver_status(solver_name)

    def set_pink_posture_cost(self, side: Literal["left", "right"], value: float) -> None:
        """Set PINK posture regularisation cost.

        Args:
            side: Value for side.
            value: Value for value.
        """
        clamped = validate_solver_parameter(value, "pink_posture_cost")
        arm = self._arm(side)
        arm.pink_posture_cost = clamped
        if isinstance(arm.ctrl, PinkIKController):
            arm.ctrl.posture_cost = clamped

    def get_pink_posture_cost(self, side: Literal["left", "right"]) -> float:
        """Return the PINK posture regularisation cost for one side.

        Args:
            side: Value for side.

        Returns:
            The requested value.
        """
        return self._arm(side).pink_posture_cost

    def set_pink_lm_damping(self, side: Literal["left", "right"], value: float) -> None:
        """Set PINK FrameTask damping.

        Args:
            side: Value for side.
            value: Value for value.
        """
        clamped = max(1e-6, validate_solver_parameter(value, "pink_lm_damping"))
        arm = self._arm(side)
        arm.pink_lm_damping = clamped
        if isinstance(arm.ctrl, PinkIKController):
            arm.ctrl.lm_damping = clamped

    def get_pink_lm_damping(self, side: Literal["left", "right"]) -> float:
        """Return the PINK Levenberg-Marquardt damping for one side.

        Args:
            side: Value for side.

        Returns:
            The requested value.
        """
        return self._arm(side).pink_lm_damping

    # ------------------------------------------------------------------
    # Validation
    # ------------------------------------------------------------------

    def validate(self, side: Literal["left", "right"]) -> IKValidationResult:
        """Validate and discovers the articulation under the given prim path.

        Searches the prim and its descendants for ArticulationRootAPI.  On
        success, populates link_names, dof_names, and num_dofs so the UI can
        auto-fill the EE dropdown and DOF count.

        Fails when the path spans more than one articulation root, when the
        root-to-EE chain does not resolve against the articulation DOFs, or when
        a running simulation reports a floating base for a Jacobian-based solver.
        PINK uses its own kinematic model and accepts a moving root.
        ``is_fixed_base`` is None while simulation is stopped, when the base
        type is not observable.

        Args:
            side: Value for side.

        Returns:
            The requested value.
        """
        arm = self._arm(side)
        if not arm.path or not arm.path.strip():
            return IKValidationResult(valid=False, message="Set prim path first.")

        root_paths = _find_articulation_root_paths(arm.path)
        if not root_paths:
            return IKValidationResult(valid=False, message=f"No ArticulationRootAPI found for '{arm.path}'.")
        if len(root_paths) > 1:
            return IKValidationResult(
                valid=False,
                message=f"'{arm.path}' contains {len(root_paths)} articulation roots: {root_paths}. Select one articulation explicitly.",
                articulation_root_paths=root_paths,
            )
        art_path = root_paths[0]

        arm.resolved_path = art_path

        try:
            robot = Articulation(art_path)
        except Exception as e:
            return IKValidationResult(valid=False, message=f"Invalid articulation: {e}")

        if app_utils.is_playing():
            try:
                robot.get_dof_positions()
            except (AssertionError, RuntimeError) as exc:
                return IKValidationResult(valid=False, message=f"Physics articulation metadata unavailable: {exc}")
        link_names_raw = robot.link_names
        dof_names_raw = robot.dof_names
        if link_names_raw is None or dof_names_raw is None:
            hint = ""
            if str(art_path).endswith("root_joint"):
                hint = " Move ArticulationRootAPI from root_joint to base_link."
            return IKValidationResult(
                valid=False,
                message=(f"Articulation at '{art_path}' has no links/DOFs (invalid root?).{hint}"),
            )

        link_names = list(link_names_raw)
        dof_names = list(dof_names_raw)
        num_dofs = len(dof_names)

        partial = IKValidationResult(
            valid=False,
            message="",
            articulation_path=art_path,
            articulation_root_paths=root_paths,
            link_names=link_names,
            dof_names=dof_names,
            num_dofs=num_dofs,
        )

        partial.is_fixed_base = _read_physics_fixed_base(robot)
        if partial.is_fixed_base is False and arm.solver_type != IKSolverType.PINK:
            partial.message = FLOATING_BASE_MESSAGE.format(context=f"articulation '{art_path}'")
            return partial

        link_paths = [str(path) for path in robot.link_paths[0]]
        if len(link_paths) != len(link_names):
            partial.message = "Articulation link paths are incomplete; initialize physics and revalidate."
            return partial
        partial.link_names = [
            path if link_names.count(name) > 1 else name for name, path in zip(link_names, link_paths)
        ]
        if arm.ee_link_name in link_paths:
            ee_path = arm.ee_link_name
        elif link_names.count(arm.ee_link_name) == 1:
            ee_path = link_paths[link_names.index(arm.ee_link_name)]
        else:
            partial.message = "Select an end-effector link; use its absolute path when link names repeat."
            return partial
        records = _collect_chain_joint_records(art_path, ee_path)
        chain_paths = [record["joint_path"] for record in (records or []) if not record["is_fixed"]]
        chain = [str(Sdf.Path(path).name) for path in chain_paths]
        context = f"arm '{art_path}', EE link '{arm.ee_link_name}'"
        if not chain_paths:
            partial.message = f"No movable joints on the kinematic chain for {context}. Articulation DOFs: {dof_names}."
            return partial
        try:
            bound = dict(zip(bind_joint_paths(robot, chain_paths), chain_paths))
        except ValueError as exc:
            partial.message = f"Ambiguous or missing articulation DOF binding for {context}: {exc}"
            return partial
        if arm.explicit_num_arm_dofs is not None and arm.explicit_num_arm_dofs != len(chain):
            partial.message = (
                f"Configured arm DOF count {arm.explicit_num_arm_dofs} does not match the "
                f"{len(chain)} joints on the kinematic chain for {context}. "
                f"Chain joints: {chain}. Articulation DOFs: {dof_names}."
            )
            return partial

        indices = sorted(bound)
        arm.arm_dof_indices = indices
        arm.arm_dof_paths = [bound[index] for index in indices]
        arm.runtime_binding_checked = False
        arm.arm_dof_names = [dof_names[index] for index in indices]

        partial.valid = True
        partial.arm_dofs = len(indices)
        partial.arm_dof_names = list(arm.arm_dof_names)
        partial.arm_dof_indices = list(indices)
        partial.arm_dof_paths = list(arm.arm_dof_paths)
        partial.message = f"EE: {arm.ee_link_name}, DOFs: {len(indices)}/{num_dofs}"
        return partial

    # ------------------------------------------------------------------
    # Lifecycle: configure / start / stop / destroy
    # ------------------------------------------------------------------

    @staticmethod
    def _create_solver(
        arm: _ArmState,
    ) -> PositionBasedIKController | VelocityBasedIKController | LMIKController | PinkIKController:
        """Instantiate a solver from the current arm config via the factory registry.

        Args:
            arm: Value for arm.

        Returns:
            The requested value.
        """
        factory = _SOLVER_FACTORY.get(arm.solver_type)
        if factory is None:
            raise ValueError(f"Unknown solver type: {arm.solver_type}")
        return factory(arm)

    def configure(self, side: Literal["left", "right"]) -> bool:
        """Validate the articulation and creates the IK solver.

        Heavy operation: validates the prim, creates ``Articulation`` and
        ``RigidPrim`` wrappers, and instantiates the solver.  Call once after
        setting the path and configuration.  Use :meth:`enable` / :meth:`disable`
        to toggle tracking without re-creating resources.

        Args:
            side: Value for side.

        Returns:
            The requested value.
        """
        self.destroy(side)

        result = self.validate(side)
        if not result.valid:
            carb.log_warn(f"[Teleop][IK] Cannot configure {side} arm: {result.message}")
            return False

        arm = self._arm(side)
        if not arm.resolved_path:
            return False

        robot = Articulation(arm.resolved_path)
        if app_utils.is_playing():
            robot.get_dof_positions()
        ee_link_index = (
            [str(path) for path in robot.link_paths[0]].index(arm.ee_link_name)
            if arm.ee_link_name.startswith("/")
            else robot.get_link_indices(arm.ee_link_name).numpy().item()
        )
        ee_link_path = robot.link_paths[0][ee_link_index]

        arm.robot = robot
        arm.ee_link = RigidPrim(ee_link_path, reset_xform_op_properties=False)
        arm.ee_link_index = ee_link_index
        try:
            arm.ctrl = self._create_solver(arm)
        except (ImportError, RuntimeError) as exc:
            carb.log_warn(f"[Teleop][IK] Solver creation failed ({arm.solver_type.value}): {exc}")
            arm.robot = None
            arm.ee_link = None
            return False
        return True

    def enable(self, side: Literal["left", "right"]) -> bool:
        """Enable IK tracking for the given side.

        If the solver has not been created yet (no prior :meth:`configure`),
        ``configure`` is called automatically.  Otherwise this is a lightweight
        flag toggle - the solver and articulation wrapper are preserved.

        Args:
            side: Value for side.

        Returns:
            The requested value.
        """
        arm = self._arm(side)
        if arm.ctrl is None:
            if not self.configure(side):
                return False
        arm.running = True
        arm.enabled = True
        arm.prev_reachable = True
        return True

    def disable(self, side: Literal["left", "right"]) -> None:
        """Disable IK tracking without destroying the solver.

        The solver and articulation wrapper stay alive so that
        :meth:`enable` can resume instantly without re-validation.

        Args:
            side: Value for side.
        """
        self.suspend(side)
        self._arm(side).enabled = False

    def suspend(self, side: Literal["left", "right"]) -> None:
        """Pause IK tracking while keeping the side enabled.

        Timeline Stop uses this so the next Play resumes every side that was
        enabled, and only those.

        Args:
            side: Controller side.
        """
        arm = self._arm(side)
        self._stop_velocity_targets(arm)
        arm.running = False
        arm.runtime_binding_checked = False
        arm.prev_reachable = True

    def reset_configuration(self, side: Literal["left", "right"]) -> None:
        """Release one side and restore all its configuration defaults.

        Args:
            side: Controller side to reset.
        """
        self.destroy(side)
        self._arms[side] = _ArmState()

    def destroy(self, side: Literal["left", "right"]) -> None:
        """Tears down the solver and articulation wrapper for a side.

        Called automatically when the prim path changes or on stage close.

        Args:
            side: Value for side.
        """
        arm = self._arm(side)
        self._stop_velocity_targets(arm)
        if arm.ctrl is not None:
            arm.ctrl.reset()
        arm.running = False
        arm.enabled = False
        arm.ctrl = None
        arm.ee_link = None
        arm.ee_link_index = -1
        arm.robot = None
        arm.arm_dof_names = []
        arm.arm_dof_indices = []
        arm.arm_dof_paths = []
        arm.runtime_binding_checked = False

    def stop_motion(self) -> None:
        """Clear velocity feedforward while retaining controller configuration."""
        for side in ("left", "right"):
            self._stop_velocity_targets(self._arm(side))

    @staticmethod
    def _stop_velocity_targets(arm: _ArmState) -> None:
        if arm.robot is not None and arm.velocity_targets_active:
            try:
                arm.robot.set_dof_velocity_targets(np.zeros(len(arm.arm_dof_indices)), dof_indices=arm.arm_dof_indices)
            except (AssertionError, RuntimeError):
                pass
        arm.velocity_targets_active = False

    def is_configured(self, side: Literal["left", "right"]) -> bool:
        """True if the solver has been created (via configure or auto-start).

        Args:
            side: Value for side.

        Returns:
            The requested value.
        """
        return self._arm(side).ctrl is not None

    def is_running(self, side: Literal["left", "right"]) -> bool:
        """Return True if IK tracking is active for one side.

        Args:
            side: Value for side.

        Returns:
            The requested value.
        """
        return self._arm(side).running

    def is_enabled(self, side: Literal["left", "right"]) -> bool:
        """Return whether tracking was requested, including while stopped.

        Args:
            side: Controller side.

        Returns:
            Whether timeline Play should resume tracking for this side.
        """
        return self._arm(side).enabled

    def is_solution_valid(self, side: Literal["left", "right"]) -> bool:
        """Whether this side's last IK call produced a valid joint command.

        A missing solver or missing target is not a valid solution. This flag
        does not establish that the target is reachable or the robot arrived.
        """
        return self.is_reachable(side)

    def is_reachable(self, side: Literal["left", "right"]) -> bool:
        """Legacy command-validity flag; prefer is_solution_valid for new callers.

        Args:
            side: Value for side.

        Returns:
            The requested value.
        """
        ctrl = self._arm(side).ctrl
        return bool(ctrl.reachable) if ctrl is not None else False

    # ------------------------------------------------------------------
    # Per-frame update
    # ------------------------------------------------------------------

    def set_target_position_offset(self, side: str, translation: tuple[float, float, float]) -> None:
        """Set a controller-local target translation in stage units.

        Args:
            side: Left or right arm.
            translation: Three finite distances in the incoming aim frame.

        Raises:
            ValueError: If the side or translation is invalid.
        """
        if side not in ("left", "right") or len(translation) != 3 or not np.isfinite(translation).all():
            raise ValueError("Choose left or right and three finite position offsets.")
        self._arm(side).target_position_offset = tuple(float(value) for value in translation)

    def get_target_position_offset(self, side: Literal["left", "right"]) -> tuple[float, float, float]:
        """Get the controller-local target translation in stage units.

        Args:
            side: Left or right arm.

        Returns:
            Translation applied in the incoming aim frame.
        """
        return self._arm(side).target_position_offset

    def update_targets(
        self,
        left_pos: tuple[float, float, float] | None,
        left_orient: tuple[float, float, float, float] | None,
        right_pos: tuple[float, float, float] | None,
        right_orient: tuple[float, float, float, float] | None,
        *,
        dt: float | None = None,
    ) -> None:
        """Apply one physics step with the latest world-space controller poses.

        Skips compute/apply when the timeline is not playing - the physics
        tensor is invalid in that state.  Targets are still stored so IK
        starts immediately when the timeline resumes.

        Args:
            left_pos: Value for left pos.
            left_orient: Value for left orient.
            right_pos: Value for right pos.
            right_orient: Value for right orient.
            dt: Physics timestep in seconds; omitted values use the active physics scene.
        """
        timeline_playing = app_utils.is_playing()
        if timeline_playing:
            dt = resolve_control_dt(dt)
        poses = {"left": (left_pos, left_orient), "right": (right_pos, right_orient)}

        for side, (pos, orient) in poses.items():
            arm = self._arm(side)
            if not arm.running or arm.ctrl is None:
                continue
            if pos is None:
                self._stop_velocity_targets(arm)
                continue
            if timeline_playing and not arm.runtime_binding_checked and arm.arm_dof_paths:
                try:
                    indices = bind_joint_paths(arm.robot, arm.arm_dof_paths)
                except ValueError as exc:
                    self.suspend(side)
                    carb.log_error(f"[Teleop][IK] Live joint binding failed: {exc}")
                    continue
                if indices != arm.arm_dof_indices:
                    self._stop_velocity_targets(arm)
                    previous = arm.arm_dof_indices, arm.arm_dof_names
                    arm.arm_dof_indices = indices
                    arm.arm_dof_names = [arm.robot.dof_names[index] for index in indices]
                    try:
                        new_ctrl = self._create_solver(arm)
                    except (ImportError, RuntimeError) as exc:
                        # Keep the old binding so the next Play retries instead of reusing a mismatched solver.
                        arm.arm_dof_indices, arm.arm_dof_names = previous
                        self.suspend(side)
                        carb.log_error(f"[Teleop][IK] Solver rebinding failed ({arm.solver_type.value}): {exc}")
                        continue
                    arm.ctrl.reset()
                    arm.ctrl = new_ctrl
                arm.runtime_binding_checked = True
            t_pos, t_orient = transform_pose(pos, orient, self._target_coordinate_system)
            t_pos = offset_target_position(t_pos, t_orient, arm.target_position_offset)
            if t_orient is not None:
                rotation_offset = rotation_offset_quat_xyzw(arm.ee_rot_x_deg, arm.ee_rot_y_deg, arm.ee_rot_z_deg)
                t_orient = quat_mul_xyzw(t_orient, rotation_offset)
            arm.ctrl.set_target(t_pos, t_orient, dt=dt)
            if timeline_playing:
                self._apply_ik_result(arm, dt=dt)
                reachable = arm.ctrl.reachable
                if reachable != arm.prev_reachable:
                    arm.prev_reachable = reachable
                    if self._on_status_changed is not None:
                        self._on_status_changed(side, reachable)

    def _apply_ik_result(self, arm: _ArmState, *, dt: float | None = None) -> None:
        """Compute IK and applies joint positions to the articulation.

        Args:
            arm: Value for arm.
            dt: Physics timestep in seconds.
        """
        if arm.robot is None or arm.ctrl is None:
            return

        dt = resolve_control_dt(dt)
        joint_positions = arm.ctrl.compute(dt=dt)
        if joint_positions is None or not np.all(np.isfinite(joint_positions)):
            self._stop_velocity_targets(arm)
            return

        try:
            if arm.solver_type in (IKSolverType.VELOCITY_BASED, IKSolverType.PINK):
                # Position drives alone see a shrinking position error as dt
                # decreases. Match the integrated step with velocity feedforward
                # so damping tracks the requested motion at any physics rate.
                current = arm.robot.get_dof_positions().numpy()[0, arm.arm_dof_indices]
                velocity = (joint_positions - current) / dt
                if not np.all(np.isfinite(velocity)):
                    self._stop_velocity_targets(arm)
                    return
                arm.robot.set_dof_velocity_targets(velocity, dof_indices=arm.arm_dof_indices)
                arm.velocity_targets_active = True
            else:
                self._stop_velocity_targets(arm)
            arm.robot.set_dof_position_targets(joint_positions, dof_indices=arm.arm_dof_indices)
        except (AssertionError, RuntimeError):
            self._stop_velocity_targets(arm)
            return


IK_METHOD_VALUE_MAP: dict[str, IKMethod] = {m.value: m for m in IKMethod}
IK_METHOD_VALUE_MAP.update(
    {
        "dls": IKMethod.DAMPED_LEAST_SQUARES,
        "svd": IKMethod.SVD,
        "pinv": IKMethod.PSEUDOINVERSE,
        "transpose": IKMethod.TRANSPOSE,
    }
)
