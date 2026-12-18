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

"""Assess existing stage prims using USD queries only.

Assessment does not instantiate simulation wrappers, initialize physics, load
payloads, or author properties. Structural suitability and simulation binding
are separate observations. Controller runtime validation owns the latter.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Iterator, Sequence
from contextlib import contextmanager
from dataclasses import dataclass, field
from typing import Literal

import isaacsim.core.experimental.utils.prim as prim_utils
from pxr import PhysxSchema, Sdf, Tf, Usd, UsdGeom, UsdPhysics

__all__ = ["TELEOP_CONTROL_KINDS", "GripperAttachment", "StageIssue", "TeleopTargetAssessment", "assess_teleop_target"]

TELEOP_CONTROL_KINDS = ("floating", "articulation", "ik", "grasp", "base", "attachment")


@dataclass(frozen=True)
class StageIssue:
    """A stage finding with a stable code, location, and suggested next action."""

    #: Stable diagnostic code for UI and scripted consumers.
    code: str
    #: USD prim affected by this finding.
    prim_path: str
    #: Readable description of the observed condition.
    message: str
    #: Explicit next action; assessment never applies it.
    suggestion: str = ""
    #: Error blocks structural readiness; warning retains useful evidence.
    severity: Literal["error", "warning"] = "error"


@dataclass(frozen=True)
class GripperAttachment:
    """An enabled fixed-joint path from an arm link to a body in the selected gripper."""

    #: Arm link at the start of the fixed mounting path.
    arm_body_path: str
    #: Body in the selected gripper asset at the end of the mounting path.
    gripper_body_path: str
    #: Enabled fixed joints, ordered from the arm link to the gripper body.
    joint_paths: tuple[str, ...]


@dataclass
class TeleopTargetAssessment:
    """Structural findings for one selection and requested controller kind.

    Candidate paths identify physical targets rather than incidental traversal
    order. No target is chosen when candidates are ambiguous. Joint paths and
    world anchors are authored evidence, not a native DOF or fixed-base verdict.
    """

    #: Original selection or robot scope, retained for placement and model export.
    selected_path: str
    #: Requested check from TELEOP_CONTROL_KINDS.
    control_kind: str
    #: Sorted candidate paths; multiple entries require an explicit choice.
    candidate_paths: list[str] = field(default_factory=list)
    #: Unique resolved target, or None when discovery failed or is ambiguous.
    target_path: str | None = None
    #: Selected body or nearest enclosing body for a diagnostic suggestion.
    rigid_body_path: str | None = None
    #: Owning ArticulationRootAPI prim, which may be a joint.
    articulation_root_path: str | None = None
    #: All connected root annotations, including equivalent annotations of the same assembly.
    articulation_root_paths: list[str] = field(default_factory=list)
    #: Explicit attached asset scope for Floating or arm/gripper attachment checks.
    articulation_selection_path: str | None = None
    #: Articulation annotations found for that asset, without choosing one by traversal order.
    asset_articulation_paths: list[str] = field(default_factory=list)
    #: Enabled fixed joints attaching the asset to the floating control body.
    attachment_joint_paths: list[str] = field(default_factory=list)
    #: Ordered attachment joint paths for each checked articulation root.
    articulation_attachments: dict[str, list[str]] = field(default_factory=dict)
    #: Physical arm-to-gripper connection evidence, without claiming native IK or grasp binding.
    gripper_attachments: list[GripperAttachment] = field(default_factory=list)
    #: Base inferred from the authored graph; native layout remains unverified.
    root_body_path: str | None = None
    #: Rigid bodies connected to the resolved articulation.
    body_paths: list[str] = field(default_factory=list)
    #: Observed joints in the articulation or hand scope.
    joint_paths: list[str] = field(default_factory=list)
    #: Joints carrying authored angular or linear drives.
    drive_joint_paths: list[str] = field(default_factory=list)
    #: Joints carrying mimic metadata.
    mimic_joint_paths: list[str] = field(default_factory=list)
    #: Enabled, included, independently driven movable joints.
    controllable_joint_paths: list[str] = field(default_factory=list)
    #: Movable source joints on the authored root-to-EE path.
    chain_joint_paths: list[str] = field(default_factory=list)
    #: Authored world-anchor evidence; not a native fixed-base verdict.
    world_anchor_joint_paths: list[str] = field(default_factory=list)
    #: Unique resolved source link for an IK check.
    end_effector_path: str | None = None
    #: Body classification used by base control, or the resolved structure kind.
    target_kind: str = "missing"
    #: Modes supported by the authored base evidence.
    available_drive_modes: tuple[str, ...] = ()
    #: Base mode selected by Auto from structural evidence.
    resolved_drive_mode: str | None = None
    #: Whether the target is outside instance proxies and prototypes.
    editable: bool = False
    #: Structured findings tied to source prims and explicit next actions.
    issues: list[StageIssue] = field(default_factory=list)

    @property
    def structural_ready(self) -> bool:
        """Return whether the requested structural checks pass for a unique target."""
        return self.target_path is not None and not any(issue.severity == "error" for issue in self.issues)


@dataclass(frozen=True)
class _Joint:
    path: str
    body0: str | None
    body1: str | None
    movable: bool
    driven: bool
    mimic: bool
    enabled: bool
    excluded: bool
    valid: bool
    anchor_body: str | None


@dataclass
class _Articulation:
    bodies: set[str]
    root_body: str | None
    anchors: list[str]


def _prims(root: Usd.Prim) -> list[Usd.Prim]:
    """Read active, defined prims including instance proxies without loading payloads."""
    return [
        prim
        for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies(Usd.PrimAllPrimsPredicate))
        if prim.IsActive() and prim.IsDefined() and not prim.IsAbstract()
    ]


def _body_owner(prim: Usd.Prim) -> str | None:
    """Find the nearest authored rigid body at or above a prim."""
    if not prim:
        return None
    owner = prim_utils.get_first_matching_parent_prim(
        prim, predicate=lambda candidate, _: candidate.HasAPI(UsdPhysics.RigidBodyAPI), include_self=True
    )
    return str(owner.GetPath()) if owner else None


def _attribute_bool(attribute: Usd.Attribute, default: bool) -> bool:
    """Read a boolean schema attribute while retaining its fallback value."""
    value = attribute.Get()
    return default if value is None else bool(value)


class _Topology:
    """Read the joint graph and root annotations for a single assessment."""

    def __init__(self, stage: Usd.Stage) -> None:
        self.stage = stage
        self.prims = _prims(stage.GetPseudoRoot())
        self.bodies = {str(prim.GetPath()) for prim in self.prims if prim.HasAPI(UsdPhysics.RigidBodyAPI)}
        self.roots = {str(prim.GetPath()) for prim in self.prims if prim.HasAPI(UsdPhysics.ArticulationRootAPI)}
        self.dynamic_bodies = {
            path
            for path in self.bodies
            if _attribute_bool(UsdPhysics.RigidBodyAPI(stage.GetPrimAtPath(path)).GetRigidBodyEnabledAttr(), True)
            and not _attribute_bool(UsdPhysics.RigidBodyAPI(stage.GetPrimAtPath(path)).GetKinematicEnabledAttr(), False)
        }
        self.joints: dict[str, _Joint] = {}
        self.edges: dict[str, list[tuple[str, _Joint]]] = {}
        for prim in self.prims:
            if not prim.IsA(UsdPhysics.Joint):
                continue
            schema = UsdPhysics.Joint(prim)
            bodies = []
            valid = True
            for relationship in (schema.GetBody0Rel(), schema.GetBody1Rel()):
                targets = relationship.GetTargets()
                target = stage.GetPrimAtPath(targets[0]) if len(targets) == 1 else None
                body = _body_owner(target) if target else None
                bodies.append(body)
                # USD joint endpoints may name an existing static Xformable.
                # An unresolved path is distinct from an intentional world frame.
                valid = valid and len(targets) <= 1 and (not targets or bool(target and target.IsA(UsdGeom.Xformable)))
            dynamic = [body if body in self.dynamic_bodies else None for body in bodies]
            anchor_body = (dynamic[0] or dynamic[1]) if bool(dynamic[0]) != bool(dynamic[1]) else None
            joint = _Joint(
                str(prim.GetPath()),
                bodies[0],
                bodies[1],
                not prim.IsA(UsdPhysics.FixedJoint),
                prim.HasAPI(UsdPhysics.DriveAPI, "angular") or prim.HasAPI(UsdPhysics.DriveAPI, "linear"),
                prim.HasAPI(PhysxSchema.PhysxMimicJointAPI),
                _attribute_bool(schema.GetJointEnabledAttr(), True),
                _attribute_bool(schema.GetExcludeFromArticulationAttr(), False),
                valid,
                anchor_body,
            )
            self.joints[joint.path] = joint
            if joint.valid and joint.enabled and joint.anchor_body is None and joint.body0 and joint.body1:
                self.edges.setdefault(joint.body0, []).append((joint.body1, joint))
                self.edges.setdefault(joint.body1, []).append((joint.body0, joint))
        self.articulations = {path: self._articulation(path) for path in self.roots}

    def component(self, seed: str, *, include_excluded: bool = False) -> set[str]:
        """Read a connected component without relying on body-name uniqueness."""
        found = {seed}
        pending = [seed]
        while pending:
            for body, joint in self.edges.get(pending.pop(), ()):
                if joint.excluded and not include_excluded:
                    continue
                if body not in found:
                    found.add(body)
                    pending.append(body)
        return found

    def _articulation(self, root: str) -> _Articulation:
        if root in self.bodies:
            seeds = {root}
        elif root in self.joints:
            joint = self.joints[root]
            seeds = {joint.anchor_body} if joint.anchor_body else {body for body in (joint.body0, joint.body1) if body}
        else:
            seeds = {body for body in self.dynamic_bodies if Sdf.Path(body).HasPrefix(Sdf.Path(root))}
        components = {frozenset(self.component(seed)) for seed in seeds}
        bodies = set().union(*components) if components else set()
        anchors = [
            joint
            for joint in self.joints.values()
            if joint.valid and joint.enabled and not joint.excluded and joint.anchor_body in bodies
        ]
        root_body = None
        if len(components) == 1:
            anchored = {joint.anchor_body for joint in anchors}
            if len(anchored) == 1:
                root_body = next(iter(anchored))
            elif not anchored:
                if root in self.bodies:
                    root_body = root
                else:
                    children = {
                        joint.body1
                        for joint in self.joints.values()
                        if joint.enabled and not joint.excluded and joint.body0 in bodies and joint.body1 in bodies
                    }
                    possible = bodies - children
                    if len(possible) == 1:
                        root_body = next(iter(possible))
        return _Articulation(bodies, root_body, sorted(joint.path for joint in anchors))

    def owners(self, prim: Usd.Prim) -> list[str]:
        """Resolve root annotations through ancestors and authored body connectivity."""
        body = _body_owner(prim)
        path = prim.GetPath()
        members = {body} if body is not None else set()
        if str(path) in self.joints:
            joint = self.joints[str(path)]
            members.update(member for member in (joint.body0, joint.body1) if member)
        return sorted(
            root
            for root, info in self.articulations.items()
            if (
                (body is None or (root not in self.bodies and root not in self.joints))
                and path.HasPrefix(Sdf.Path(root))
            )
            or bool(members.intersection(info.bodies))
        )

    def grasp_owners(self, prim: Usd.Prim) -> list[str]:
        """Prefer a connected assembly root over a hand's retained root annotation."""
        scope = prim.GetPath()
        external_bodies: set[str] = set()
        external_roots: set[str] = set()
        for path, joint in self.joints.items():
            if (
                not Sdf.Path(path).HasPrefix(scope)
                or not joint.valid
                or not joint.enabled
                or joint.excluded
                or joint.anchor_body is not None
            ):
                continue
            for body in (joint.body0, joint.body1):
                if body is None or Sdf.Path(body).HasPrefix(scope):
                    continue
                if body in self.roots:
                    external_bodies.add(body)
                external_roots.update(
                    root for root in self.owners(self.stage.GetPrimAtPath(body)) if not Sdf.Path(root).HasPrefix(scope)
                )
        if external_bodies or external_roots:
            return sorted(external_bodies or external_roots)
        owners = self.owners(prim)
        return owners or sorted(root for root in self.roots if Sdf.Path(root).HasPrefix(scope))

    def structural_roots(self, roots: set[str] | list[str], selected: str) -> list[str]:
        """Group identical authored assemblies without claiming a unique native articulation binding."""
        groups: dict[tuple, list[str]] = {}
        for root in sorted(roots):
            info = self.articulations[root]
            key = (frozenset(info.bodies), info.root_body, tuple(info.anchors)) if info.bodies else (root,)
            groups.setdefault(key, []).append(root)
        result = []
        for annotations in groups.values():
            body = self.articulations[annotations[0]].root_body
            # Prefer the explicit selection, then the annotated physical base.
            # Other aliases are display representatives only, never native binding targets.
            result.append(selected if selected in annotations else body if body in annotations else annotations[0])
        return sorted(result)

    def chain(
        self, start: str, end: str, *, fixed_only: bool = False, include_excluded: bool = False
    ) -> list[_Joint] | None:
        """Read an enabled joint path, optionally including non-articulation attachments."""
        pending = deque([(start, [])])
        seen = {start}
        while pending:
            body, joints = pending.popleft()
            if body == end:
                return joints
            for other, joint in self.edges.get(body, ()):
                if (fixed_only and joint.movable) or (joint.excluded and not include_excluded):
                    continue
                if other not in seen:
                    seen.add(other)
                    pending.append((other, [*joints, joint]))
        return None


class _TopologyBatch:
    """Topologies shared by the assessments of one synchronous block, dropped on any stage change."""

    def __init__(self) -> None:
        self._entries: list[tuple[Usd.Stage, _Topology]] = []
        self._notices: list[tuple[Usd.Stage, Tf.Notice.Listener]] = []

    def read(self, stage: Usd.Stage) -> _Topology:
        """Return the cached topology of a stage, reading it on first use or after a change."""
        for cached_stage, topology in self._entries:
            if cached_stage == stage:
                return topology
        if not any(watched == stage for watched, _notice in self._notices):
            notice = Tf.Notice.Register(Usd.Notice.ObjectsChanged, lambda *_: self._entries.clear(), stage)
            self._notices.append((stage, notice))
        topology = _Topology(stage)
        self._entries.append((stage, topology))
        return topology

    def close(self) -> None:
        """Release change listeners and every cached stage."""
        for _stage, notice in self._notices:
            notice.Revoke()
        self._notices.clear()
        self._entries.clear()


_topology_batch: _TopologyBatch | None = None


@contextmanager
def shared_stage_topology() -> Iterator[None]:
    """Reuse one joint-graph read per stage for the assessments inside this block.

    Any USD change on a cached stage discards its read, and nothing is retained after
    the block. The block must not await, so no other code observes the shared state.
    """
    global _topology_batch
    if _topology_batch is not None:
        yield
        return
    _topology_batch = _TopologyBatch()
    try:
        yield
    finally:
        _topology_batch.close()
        _topology_batch = None


def assess_teleop_target(
    prim_path: str,
    control_kind: str,
    *,
    stage: Usd.Stage | None = None,
    search_children: bool = False,
    ee_link: str = "",
    drive_mode: str = "auto",
    articulation_path: str | None = None,
) -> TeleopTargetAssessment:
    """Assess a stage selection without creating wrappers or changing the scene.

    Args:
        prim_path: Absolute path to the selected prim or asset scope.
        control_kind: Floating, articulation, IK, grasp, base, or arm/gripper attachment check.
        stage: Stage to inspect; omitted uses the current USD context.
        search_children: Discover matching physical targets in the selected scope.
            Multiple candidates require an explicit selection. Grasp joint checks
            always inspect the hand subtree; this flag also discovers nested roots.
        ee_link: Absolute body path or unique source link name for IK.
        drive_mode: Auto, teleport, or velocity for base control.
        articulation_path: Gripper container for an attachment check, or Floating asset / containing Xform. When supplied,
            require an articulation attached to the body through enabled fixed joints.
            Omit for standalone rigid-body assessment.

    Returns:
        Resolved paths, structural findings, and explicit untested simulation status.
        Finding an articulation root or world anchor does not prove native binding
        or fixed-base layout. Payloads are never loaded by this function.

    Raises:
        ValueError: If the control kind or drive mode is unknown.

    Example:

        .. code-block:: python

            report = assess_teleop_target(
                "/World/RobotOffset", "ik", search_children=True, ee_link="tool0"
            )
            for issue in report.issues:
                print(issue.prim_path, issue.message, issue.suggestion)
    """
    if control_kind not in TELEOP_CONTROL_KINDS:
        raise ValueError(f"Unknown control kind: {control_kind}")
    if drive_mode not in ("auto", "teleport", "velocity"):
        raise ValueError(f"Unknown drive mode: {drive_mode}")
    report = TeleopTargetAssessment(prim_path, control_kind)
    if stage is None:
        import omni.usd

        stage = omni.usd.get_context().get_stage()
    if stage is None:
        report.issues.append(StageIssue("no_stage", prim_path, "Stage not available", "Open a USD stage."))
        return report
    if not prim_path or not Sdf.Path.IsValidPathString(prim_path):
        report.issues.append(StageIssue("invalid_path", prim_path, f"Invalid prim path '{prim_path}'."))
        return report
    path = Sdf.Path(prim_path)
    if not path.IsAbsolutePath() or not path.IsPrimPath():
        report.issues.append(StageIssue("invalid_path", prim_path, f"Invalid prim path '{prim_path}'."))
        return report
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsValid():
        report.issues.append(StageIssue("missing_prim", prim_path, f"Prim not found: {prim_path}"))
        return report
    if not prim.IsActive() or not prim.IsDefined() or prim.IsAbstract():
        report.issues.append(StageIssue("inactive_prim", prim_path, "Select an active, defined prim."))
        return report
    scope = _prims(prim) if search_children or control_kind == "grasp" else [prim]
    unloaded = [str(item.GetPath()) for item in scope if not item.IsLoaded()]
    if unloaded:
        report.issues.append(
            StageIssue(
                "unloaded_payload",
                unloaded[0],
                "Stage inspection is incomplete because payloads are unloaded.",
                "Load the required payloads explicitly and check again.",
            )
        )
    topology = _topology_batch.read(stage) if _topology_batch is not None else _Topology(stage)
    if control_kind == "attachment":
        report.target_path = prim_path
        report.target_kind = "arm_gripper_attachment"
        _assess_arm_gripper_attachment(report, topology, prim, articulation_path or "")
        return report
    if control_kind in ("articulation", "ik"):
        candidates = set(topology.owners(prim))
        if search_children:
            candidates.update(root for root in topology.roots if Sdf.Path(root).HasPrefix(path))
        if control_kind == "articulation":
            candidates = set(topology.structural_roots(candidates, prim_path))
    elif control_kind == "floating":
        candidates = (
            {prim_path}
            if prim.HasAPI(UsdPhysics.RigidBodyAPI)
            else {str(item.GetPath()) for item in scope if item.HasAPI(UsdPhysics.RigidBodyAPI)}
        )
    elif control_kind == "base":
        candidates = {prim_path}
        if search_children and not prim.HasAPI(UsdPhysics.RigidBodyAPI):
            bodies = {str(item.GetPath()) for item in scope if item.HasAPI(UsdPhysics.RigidBodyAPI)}
            if bodies:
                candidates = bodies
    else:
        roots = {root for root in topology.roots if Sdf.Path(root).HasPrefix(path)} if search_children else set()
        candidates = roots if len(roots) > 1 else {prim_path}
    report.candidate_paths = sorted(candidates)
    if not candidates:
        if control_kind == "floating":
            message, code = f"Selected prim '{prim_path}' is not a rigid body.", "missing_rigid_body"
        else:
            message, code = f"No articulation found for prim '{prim_path}'.", "missing_articulation"
        report.rigid_body_path = _body_owner(prim)
        suggestion = (
            f"Select the owning rigid body '{report.rigid_body_path}'."
            if report.rigid_body_path
            else "Select an articulation root."
        )
        if control_kind == "floating" and not report.rigid_body_path:
            suggestion = "Select a prim with Rigid Body physics."
        report.issues.append(StageIssue(code, prim_path, message, suggestion))
        return report
    if len(candidates) > 1:
        report.issues.append(
            StageIssue(
                "ambiguous_target",
                prim_path,
                (
                    f"Selection has conflicting articulation-root annotations: {report.candidate_paths}."
                    if control_kind == "articulation"
                    else f"Selection resolves to {len(candidates)} physical targets: {report.candidate_paths}."
                ),
                (
                    "The roots describe different bases or disconnected assemblies. Review root placement and joint connections."
                    if control_kind == "articulation"
                    else "Select one target explicitly."
                ),
            )
        )
        return report
    report.target_path = next(iter(candidates))
    target = stage.GetPrimAtPath(report.target_path)
    report.editable = not target.IsInstanceProxy() and not target.IsInPrototype()
    if not report.editable:
        report.issues.append(
            StageIssue(
                "instance_proxy",
                report.target_path,
                "This target belongs to an instance.",
                "Inspect here; author changes in the source asset or explicitly make an editable instance.",
                "warning",
            )
        )
    owners = topology.grasp_owners(target) if control_kind == "grasp" else topology.owners(target)
    report.articulation_root_paths = list(owners)
    if control_kind in ("articulation", "base"):
        owners = topology.structural_roots(owners, report.target_path)
    if len(owners) == 1:
        report.articulation_root_path = owners[0]
        info = topology.articulations[owners[0]]
        report.body_paths = sorted(info.bodies)
        report.root_body_path = info.root_body
        report.world_anchor_joint_paths = list(info.anchors)
    elif len(owners) > 1 and control_kind != "floating":
        report.issues.append(
            StageIssue(
                "ambiguous_articulation",
                report.target_path,
                f"Multiple articulation-root annotations are connected to this selection: {owners}.",
                "Review root placement and joint connections; these annotations describe different articulation bases.",
                "error",
            )
        )
    involved = set(report.body_paths)
    body = _body_owner(target)
    if body:
        involved.add(body)
    for joint in topology.joints.values():
        if not joint.valid and (joint.body0 in involved or joint.body1 in involved or joint.path == report.target_path):
            report.issues.append(
                StageIssue(
                    "invalid_joint_relationship",
                    joint.path,
                    "Joint body relationship is missing, unresolved, or names multiple bodies.",
                    "Fix the body relationships before configuring control.",
                )
            )
    if control_kind in ("articulation", "ik"):
        report.target_kind = "articulation"
        if control_kind == "ik":
            _assess_ik(report, topology, ee_link)
        else:
            report.joint_paths = sorted(joint.path for joint in _component_joints(topology, report.body_paths))
            if len(owners) <= 1 and not report.body_paths:
                report.issues.append(
                    StageIssue(
                        "missing_links",
                        report.target_path,
                        "ArticulationRootAPI is present but no dynamic rigid body links were resolved.",
                        "Import or author physical links and joints; root metadata alone is insufficient.",
                    )
                )
            elif len(owners) <= 1 and report.root_body_path is None:
                report.issues.append(
                    StageIssue(
                        "unresolved_base",
                        report.target_path,
                        "The authored graph does not identify one connected articulation base.",
                        "Check joint connectivity and articulation-root placement.",
                    )
                )
    elif control_kind == "grasp":
        report.target_kind = "grasp_scope"
        _assess_grasp(report, topology, path)
    else:
        _assess_body(report, topology, target, drive_mode)
        if control_kind == "floating" and articulation_path is not None:
            _assess_floating_attachment(report, topology, articulation_path)
    return report


def _assess_arm_gripper_attachment(
    report: TeleopTargetAssessment, topology: _Topology, arm: Usd.Prim, gripper_path: str
) -> None:
    """Check a prepared gripper's physical mount while allowing the arm's world anchor."""
    report.articulation_selection_path = gripper_path

    def fail(code: str, path: str, message: str, suggestion: str = "") -> None:
        report.issues.append(StageIssue(code, path, message, suggestion))

    if not gripper_path or not Sdf.Path.IsValidPathString(gripper_path):
        fail("missing_gripper_path", gripper_path, "A gripper asset path is required.")
        return
    scope = Sdf.Path(gripper_path)
    if not scope.IsAbsolutePath() or not scope.IsPrimPath():
        fail("invalid_gripper_path", gripper_path, "The gripper path must be an absolute prim path.")
        return
    gripper = topology.stage.GetPrimAtPath(scope)
    if not gripper or not gripper.IsActive() or not gripper.IsDefined() or gripper.IsAbstract():
        fail("missing_gripper", gripper_path, f"Gripper asset prim not found: {gripper_path}")
        return
    if not gripper.IsA(UsdGeom.Xformable) or gripper.HasAPI(UsdPhysics.RigidBodyAPI) or arm.GetPath().HasPrefix(scope):
        fail(
            "invalid_gripper_scope",
            gripper_path,
            "Select the gripper's containing Xform, separate from the arm selection.",
            "Include all gripper links; do not select an individual link or mounting joint.",
        )
        return
    if any(not prim.IsLoaded() for prim in _prims(gripper)):
        fail(
            "unloaded_payload", gripper_path, "The gripper has unloaded payloads.", "Load its payloads and check again."
        )
        return
    members = {body for body in topology.bodies if Sdf.Path(body).HasPrefix(scope)}
    if not members:
        fail("missing_gripper_bodies", gripper_path, "No rigid bodies found in the gripper asset.")
        return
    roots = set(topology.owners(arm)) or {root for root in topology.roots if Sdf.Path(root).HasPrefix(arm.GetPath())}
    roots = {root for root in roots if not Sdf.Path(root).HasPrefix(scope)}
    arm_bodies = set().union(*(topology.articulations[root].bodies for root in roots)) - members
    report.articulation_root_paths = sorted(roots)
    report.asset_articulation_paths = sorted(root for root in topology.roots if Sdf.Path(root).HasPrefix(scope))
    report.body_paths = sorted(arm_bodies | members)
    if not roots or not arm_bodies:
        fail(
            "missing_arm_articulation",
            str(arm.GetPath()),
            "No arm articulation found for the selection.",
            "Select the arm's articulation root, a connected link, or its containing Xform.",
        )
        return
    components = {frozenset(topology.component(body)) for body in arm_bodies}
    if len(components) != 1:
        fail(
            "ambiguous_arm",
            str(arm.GetPath()),
            "The arm selection spans disconnected articulations.",
            "Select a link or root of one arm.",
        )
        return
    connected = topology.component(min(arm_bodies), include_excluded=True)
    report.joint_paths = sorted(
        joint.path
        for joint in topology.joints.values()
        if joint.valid and joint.enabled and joint.body0 in connected and joint.body1 in connected
    )
    for joint in topology.joints.values():
        if (
            joint.enabled
            and (not joint.valid or not (joint.body0 or joint.body1))
            and (joint.body0 in members or joint.body1 in members or Sdf.Path(joint.path).HasPrefix(scope))
        ):
            fail(
                "invalid_joint_relationship",
                joint.path,
                "A gripper joint has an unresolved body relationship.",
                "Correct its body relationships with the Physics authoring tools.",
            )
    if report.issues:
        return
    inactive = members - topology.dynamic_bodies
    if inactive:
        fail(
            "inactive_gripper_body",
            min(inactive),
            f"Gripper body '{min(inactive)}' is disabled or kinematic.",
            "Review its physics before checking the attachment again.",
        )
        return
    anchors = sorted(
        joint.path
        for joint in topology.joints.values()
        if joint.valid and joint.enabled and joint.anchor_body in members
    )
    report.world_anchor_joint_paths = anchors
    if anchors:
        fail(
            "anchored_gripper",
            gripper_path,
            "The gripper still has a world, static, or kinematic mounting constraint.",
            "Review the gripper's extra mounts: " + ", ".join(anchors),
        )
    if not members.issubset(connected):
        fail(
            "unattached_gripper",
            gripper_path,
            "The gripper is not fully connected to the selected arm.",
            "Review the mounting joint and internal gripper joints.",
        )
        return
    routes = [
        (route, source, target)
        for source in sorted(arm_bodies)
        for target in sorted(members)
        if (route := topology.chain(source, target, fixed_only=True, include_excluded=True))
    ]
    if not routes:
        fail(
            "missing_fixed_attachment",
            gripper_path,
            "No enabled fixed-joint attachment connects the arm and gripper.",
            "Review the mounting joint's type, enabled state, and body relationships.",
        )
        return
    route, source, target = min(
        routes, key=lambda item: (len(item[0]), item[1], item[2], tuple(j.path for j in item[0]))
    )
    paths = tuple(joint.path for joint in route)
    report.attachment_joint_paths = list(paths)
    report.gripper_attachments = [GripperAttachment(source, target, paths)]


def _assess_floating_attachment(report: TeleopTargetAssessment, topology: _Topology, asset_path: str) -> None:
    """Check a selected payload and fixed attachment without loading or modifying USD."""
    report.articulation_selection_path = asset_path

    def fail(code: str, path: str, message: str, suggestion: str = "") -> None:
        report.issues.append(StageIssue(code, path, message, suggestion))

    if not asset_path or not Sdf.Path.IsValidPathString(asset_path):
        fail("missing_articulation_path", asset_path, "An articulation / asset path is required.")
        return
    scope = Sdf.Path(asset_path)
    if not scope.IsAbsolutePath() or not scope.IsPrimPath():
        fail("invalid_articulation_path", asset_path, "The articulation / asset path must be an absolute prim path.")
        return
    asset = topology.stage.GetPrimAtPath(scope)
    if not asset or not asset.IsActive() or not asset.IsDefined() or asset.IsAbstract():
        fail("missing_articulation_prim", asset_path, f"Articulation / asset prim not found: {asset_path}")
        return
    if any(not prim.IsLoaded() for prim in _prims(asset)):
        fail(
            "unloaded_payload",
            asset_path,
            "The articulation / asset has unloaded payloads.",
            "Load the asset's payloads.",
        )
        return
    body = report.target_path
    if body == asset_path:
        fail("same_floating_target", asset_path, "The asset must be separate from the control rigid body.")
        return
    members = {path for path in topology.bodies if Sdf.Path(path).HasPrefix(scope)} - {body}
    if asset_path in topology.joints:
        joint = topology.joints[asset_path]
        members.update(path for path in (joint.body0, joint.body1) if path and path != body)
    roots = {root for root in topology.roots if Sdf.Path(root).HasPrefix(scope) and root != body}
    if not roots:
        # A payload can share the handle's single articulation root. A root joint
        # may also be a sibling of a selected rigid link rather than its child.
        roots = {root for root, info in topology.articulations.items() if members.intersection(info.bodies)}
    needs_body_correction = any(issue.code in ("disabled_rigid_body", "kinematic_body") for issue in report.issues)
    if not roots and needs_body_correction and body in topology.roots and members:
        # A disabled handle disconnects the dynamic graph from its own payload.
        # Report the body issue alone; the attachment is checked after the user fixes the body.
        roots = {body}
    report.asset_articulation_paths = sorted(roots)
    if not roots:
        fail("missing_payload_articulation", asset_path, "No articulation was found for the selected asset.")
        return
    if not body or needs_body_correction:
        return
    # Exclusion changes reduced-coordinate ownership, not the physical constraint.
    connected = topology.component(body, include_excluded=True)
    report.body_paths = sorted(set(report.body_paths) | members | connected)
    report.joint_paths = sorted(
        set(report.joint_paths)
        | {
            joint.path
            for joint in topology.joints.values()
            if joint.valid and joint.enabled and joint.body0 in connected and joint.body1 in connected
        }
    )
    anchors = sorted(
        joint.path
        for joint in topology.joints.values()
        if joint.valid and joint.enabled and joint.anchor_body in connected
    )
    for root in sorted(roots):
        payload = {path for path in topology.bodies if Sdf.Path(path).HasPrefix(Sdf.Path(root))} - {body}
        if root in topology.joints:
            joint = topology.joints[root]
            payload.update(path for path in (joint.body0, joint.body1) if path and path != body)
        payload = payload or members.intersection(topology.articulations[root].bodies)
        if not payload:
            fail("missing_payload_bodies", root, "The articulation has no payload rigid bodies.")
            continue
        if not payload.issubset(connected):
            fail(
                "unattached_articulation",
                root,
                "The articulation is not connected to the control rigid body.",
                "Review the joint attachment or narrow the asset scope.",
            )
            continue
        if anchors:
            fail(
                "anchored_floating_asset",
                root,
                "The assembly is anchored to the world or a static / kinematic body.",
                "Review its mounting joints: " + ", ".join(anchors),
            )
            continue
        routes = [
            route
            for member in sorted(payload)
            if (route := topology.chain(body, member, fixed_only=True, include_excluded=True))
        ]
        if not routes:
            fail(
                "missing_fixed_attachment",
                root,
                "The articulation needs an enabled fixed-joint attachment to the body.",
            )
            continue
        route = min(routes, key=lambda path: (len(path), tuple(joint.path for joint in path)))
        report.articulation_attachments[root] = [joint.path for joint in route]
        report.attachment_joint_paths.extend(joint.path for joint in route)
    report.attachment_joint_paths = sorted(set(report.attachment_joint_paths))


def _component_joints(topology: _Topology, body_paths: Sequence[str]) -> list[_Joint]:
    """Return the enabled, included joints that connect only the given bodies."""
    bodies = set(body_paths)
    return [
        joint
        for joint in topology.joints.values()
        if joint.valid and joint.enabled and not joint.excluded and joint.body0 in bodies and joint.body1 in bodies
    ]


def _assess_ik(report: TeleopTargetAssessment, topology: _Topology, ee_link: str) -> None:
    """Check an authored IK chain without using pre-play native metadata."""
    target_path = report.target_path or report.selected_path
    # Disabled or kinematic endpoints act as static frames in the graph. Keep a
    # specific diagnostic when the requested EE itself is such an endpoint.
    for body in sorted(topology.bodies - topology.dynamic_bodies):
        if body != ee_link and not (
            ee_link
            and not ee_link.startswith("/")
            and Sdf.Path(body).name == ee_link
            and Sdf.Path(body).HasPrefix(Sdf.Path(report.selected_path))
        ):
            continue
        schema = UsdPhysics.RigidBodyAPI(topology.stage.GetPrimAtPath(body))
        disabled = not _attribute_bool(schema.GetRigidBodyEnabledAttr(), True)
        report.issues.append(
            StageIssue(
                "disabled_link" if disabled else "kinematic_link",
                body,
                (
                    "The requested EE link has rigid body physics disabled."
                    if disabled
                    else "The requested EE link is kinematic."
                ),
                "Choose an enabled dynamic articulation link or correct its physics explicitly.",
            )
        )
    if not report.body_paths:
        report.issues.append(
            StageIssue(
                "missing_links",
                target_path,
                "No connected dynamic rigid body links could be resolved for this articulation.",
                "Import or author a robot with rigid links and joints.",
            )
        )
        return
    component_joints = _component_joints(topology, report.body_paths)
    report.joint_paths = sorted(joint.path for joint in component_joints)
    if not any(joint.movable for joint in component_joints):
        report.issues.append(
            StageIssue(
                "missing_movable_joints",
                target_path,
                "No movable joints found in this articulation.",
                "An IK controller requires an articulated joint chain; adding a root API to a box is insufficient.",
            )
        )
        return
    if not ee_link:
        report.issues.append(
            StageIssue(
                "missing_end_effector",
                target_path,
                "Articulation is resolved but no EE link is selected yet.",
                "Choose an end-effector body or TCP parent link.",
            )
        )
        return
    matches = [
        body
        for body in report.body_paths
        if body == ee_link or (not ee_link.startswith("/") and Sdf.Path(body).name == ee_link)
    ]
    if len(matches) != 1:
        code = "ambiguous_end_effector" if matches else "missing_end_effector"
        report.issues.append(
            StageIssue(
                code,
                target_path,
                f"EE link '{ee_link}' does not resolve to one articulation body.",
                "Use the absolute body path when link names repeat.",
            )
        )
        return
    report.end_effector_path = matches[0]
    if report.root_body_path is None:
        report.issues.append(
            StageIssue(
                "unresolved_base",
                target_path,
                "The authored graph does not identify one articulation base.",
                "Check joint connectivity and root placement; verify native binding during simulation.",
            )
        )
        return
    chain = topology.chain(report.root_body_path, matches[0])
    if chain is None or not any(joint.movable for joint in chain):
        report.issues.append(
            StageIssue(
                "missing_ik_chain",
                matches[0],
                "No movable root-to-EE kinematic chain found.",
                "Check joint body relationships and choose a body on the arm chain.",
            )
        )
        return
    report.chain_joint_paths = [joint.path for joint in chain if joint.movable]
    report.drive_joint_paths = [joint.path for joint in chain if joint.driven]
    report.mimic_joint_paths = [joint.path for joint in chain if joint.mimic]
    report.controllable_joint_paths = [
        joint.path for joint in chain if joint.movable and joint.driven and not joint.mimic
    ]
    for joint in chain:
        if joint.movable and not joint.driven and not joint.mimic:
            report.issues.append(
                StageIssue(
                    "missing_joint_drive",
                    joint.path,
                    "No authored DriveAPI found on this IK joint.",
                    "Verify that an actuator or runtime drive configuration will apply the IK targets.",
                    "warning",
                )
            )
    for body in report.body_paths:
        schema = UsdPhysics.RigidBodyAPI(topology.stage.GetPrimAtPath(body))
        if not _attribute_bool(schema.GetRigidBodyEnabledAttr(), True):
            report.issues.append(
                StageIssue(
                    "disabled_link",
                    body,
                    "Articulation link has rigid body physics disabled.",
                    "Enable this link's rigid body physics explicitly.",
                )
            )


def _assess_grasp(report: TeleopTargetAssessment, topology: _Topology, scope: Sdf.Path) -> None:
    """Report driven joint paths and mimic exclusions for a hand subtree."""
    target_path = report.target_path or report.selected_path
    joints = [joint for path, joint in topology.joints.items() if Sdf.Path(path).HasPrefix(scope)]
    report.joint_paths = [joint.path for joint in joints]
    report.drive_joint_paths = [joint.path for joint in joints if joint.driven]
    report.mimic_joint_paths = [joint.path for joint in joints if joint.mimic]
    report.controllable_joint_paths = [
        joint.path
        for joint in joints
        if joint.driven and not joint.mimic and joint.movable and joint.enabled and not joint.excluded
    ]
    if not report.controllable_joint_paths:
        report.issues.append(
            StageIssue(
                "missing_controllable_joints",
                target_path,
                "No controllable joints (need DriveAPI without MimicJointAPI)",
                "Choose the hand scope and author enabled joint drives for its actuated joints.",
            )
        )
    if not joints:
        report.issues.append(
            StageIssue("missing_joints", target_path, "No joints found in hierarchy", severity="warning")
        )
    if report.articulation_root_path is None:
        report.issues.append(
            StageIssue(
                "unresolved_grasp_articulation",
                target_path,
                "USD inspection could not resolve a unique owning articulation for this hand scope.",
                "Verify grasp binding during playback; static validation does not inspect live tensor binding.",
                "warning",
            )
        )


def _assess_body(report: TeleopTargetAssessment, topology: _Topology, prim: Usd.Prim, drive_mode: str) -> None:
    """Classify body eligibility and base drive modes from authored schemas."""
    target_path = report.target_path or report.selected_path
    body = _body_owner(prim)
    report.rigid_body_path = body
    if not prim.IsA(UsdGeom.Xformable):
        report.issues.append(
            StageIssue(
                "not_xformable",
                target_path,
                f"'{target_path}' is not Xformable.",
                "Select the rigid base link or a transformable placement prim.",
            )
        )
        return
    report.available_drive_modes = ("teleport",)
    report.target_kind = "non_physics_prim"
    if body == target_path:
        schema = UsdPhysics.RigidBodyAPI(prim)
        if not _attribute_bool(schema.GetRigidBodyEnabledAttr(), True):
            report.target_kind = "disabled_rigid_body"
        elif _attribute_bool(schema.GetKinematicEnabledAttr(), False):
            report.target_kind = "kinematic_rigid_body"
        elif report.articulation_root_path is not None:
            if report.world_anchor_joint_paths:
                report.target_kind = "fixed_articulation"
            elif target_path == report.root_body_path:
                report.target_kind = "floating_articulation"
                report.available_drive_modes += ("velocity",)
            else:
                report.target_kind = "articulation_link"
        else:
            report.target_kind = "dynamic_rigid_body"
            report.available_drive_modes += ("velocity",)
    elif target_path == report.articulation_root_path:
        if report.world_anchor_joint_paths:
            report.target_kind = "fixed_articulation"
        elif report.root_body_path is not None:
            report.target_kind = "floating_articulation"
            report.available_drive_modes += ("velocity",)
        else:
            report.target_kind = "articulation_link"
    report.resolved_drive_mode = "velocity" if "velocity" in report.available_drive_modes else "teleport"
    if report.control_kind == "floating":
        if report.target_kind == "disabled_rigid_body":
            report.issues.append(
                StageIssue(
                    "disabled_rigid_body",
                    target_path,
                    f"'{target_path}' has physics:rigidBodyEnabled set false.",
                    "Enable rigid body physics explicitly.",
                )
            )
        elif report.target_kind == "kinematic_rigid_body":
            report.issues.append(
                StageIssue(
                    "kinematic_body",
                    target_path,
                    f"'{target_path}' is kinematic. Use a dynamic rigid body handle.",
                    "Disable kinematic mode explicitly before dynamic control.",
                )
            )
        if not {"xformOp:translate", "xformOp:orient", "xformOp:scale"}.issubset(prim.GetPropertyNames()):
            report.issues.append(
                StageIssue("transform_ops", target_path, "xformOps will be normalized on enable", severity="warning")
            )
    elif drive_mode == "velocity" and "velocity" not in report.available_drive_modes:
        report.issues.append(
            StageIssue(
                "unsupported_drive_mode",
                target_path,
                f"Velocity mode is unavailable for {report.target_kind}.",
                "Select an enabled, free dynamic base or explicitly choose Teleport.",
            )
        )
