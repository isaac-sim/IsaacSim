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

r"""Bring a robot arm up from a bare USD asset, in five staged passes.

The stages are the ones :mod:`~isaacsim.replicator.teleop.gripper_bringup` uses
for a floating gripper, and they are split on the same line\\: where a value comes
from decides what it costs to obtain. **Inspect** and **Derive** are facts about
the USD asset, so :func:`inspect_arm_asset_async` and :func:`derive_arm_spec_async`
compose it on a throwaway in-memory stage with no simulation and no effect on the
open stage. **Measure** depends on what PhysX makes of that asset, so
:func:`measure_arm_frames_async` reads it off a loaded arm with the timeline
playing. **Calibrate** confirms rather than produces, which is
:func:`verify_arm_async` and its :data:`ARM_GATES`. **Prove** is the five-verdict
move taxonomy that :func:`~isaacsim.replicator.teleop.move_arms_to_targets_async`
already reports, so there is no second predicate here.

Two constraints shape what an arm stage can conclude, and both are named rather
than worked around.

The first is that **Jacobian-based IK requires a fixed base**. A floating base
gives the articulation six extra root columns and shifts every link row, so the
solver would command the wrong joints. The second is that **the base type is not
observable while the timeline is stopped**\\: a world-anchoring joint in USD is
evidence and not proof, because whether PhysX treats it as an anchor depends on
where the articulation root sits relative to it. Inspection therefore reports the
structural evidence and says it is evidence; only the ``fixed_base`` gate, reading
the simulated Jacobian's own shape, settles it.

Nothing here reports a verdict where it can report a number. Where two
observations settle the same quantity, both are carried with the disagreement
between them, because that disagreement is what distinguishes a definition that
is right from one that is merely self-consistent. Five pairs run through the
measurement and the gates\\: the tool axis read from the asset's authored joint
frames against the one the simulated Jacobian points along, the smallest singular
value from the authored chain against the one from the articulation's own
Jacobian, the authored chain's predicted end-effector position against the
simulated body's, the measured reach against the kinematic bound the chain's own
link lengths impose, and each probe's commanded displacement against the one the
tool actually travelled.

Derivation is deliberately incomplete in one place. The rotation that puts the
end effector's own tool axis on target-local -Z is structural, but the roll about
that axis is not: it is only fixed by geometry the end-effector link carries off
that axis, such as an opposing pair of finger bodies. An arm ending in a bare
flange has none, so its roll is a convention shared with whatever tool bolts on,
and :func:`measure_arm_frames_async` reports which of the two cases an arm is in
rather than inventing a value for both.
"""

from __future__ import annotations

import math
import time
from collections import deque
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.bounds as bounds_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import isaacsim.core.experimental.utils.transform as transform_utils
import numpy as np
import warp as wp
from pxr import Sdf, Usd, UsdGeom, UsdPhysics

from ._bringup_utils import (
    _axis_angle_matrix,
    _clean_angle,
    _compose_asset_stage,
    _definition_relative_path,
    _is_diverged,
    _matrix_to_intrinsic_xyz_degrees,
    _principal_axis,
    _rotation_angle_degrees,
    _rotation_offset_matrix,
    _unit,
    to_yaml_types,
)
from .arm_workspace import (
    ArmKinematics,
    _read_base_frame,
    build_arm_kinematics,
    build_chain_kinematics,
    measure_arm_manipulability,
    measure_arm_workspace,
    measure_envelope_base_drift,
)
from .controllers import load_grasp_config
from .coordinate_utils import OXR_FORWARD_AXIS
from .scripted_arm import (
    _apply_home_joint_positions,
    _read_end_effector_poses,
    move_arms_to_targets_async,
    resolve_arm_asset_path_async,
    set_arm_grasp_async,
    validate_arm_spec,
)

# Prim the asset is referenced onto while it is surveyed. The derived definition
# names the arm prim after the arm, so surveying under a neutral root keeps every
# reported path readable as the relative form a definition writes.
_SURVEY_ROOT = "/Arm"

# Target-local direction an end effector's lateral axis is placed on, which is
# what the free roll about the tool axis decides. A jaw pair separates along a
# line rather than a direction, so the roll this implies is fixed only to within
# a half turn.
_TARGET_LATERAL_AXIS = (1.0, 0.0, 0.0)

# Smallest offset between the mount link and the end-effector link that counts as
# an authored tool frame rather than as numerical noise, in stage linear units.
# Two frames a definition puts on one link read as exactly zero here.
_MIN_FLANGE_OFFSET = 1.0e-5

# Share of that offset that has to lie along the tool axis before it is read as
# evidence of which way along the axis points away from the arm. A tool frame
# authored past the flange sits on the axis; one offset sideways states where the
# frame is and not which direction is outward.
_MIN_FLANGE_OFFSET_ALIGNMENT = 0.9

# Joint configurations sampled when searching for a conditioned posture, and the
# coordinate-search passes and resolution used to refine the best of them. The
# manipulability surface is smooth, so a few coarse sweeps land on a maximum.
_HOME_SEARCH_SAMPLES = 4096
_HOME_REFINE_PASSES = 6
_HOME_REFINE_RESOLUTION = 21

# Fraction of a joint's range kept clear of its limits while a conditioned
# posture is searched for. A posture sitting against a limit is well conditioned
# and still has a direction the arm cannot be driven in, which is the failure
# `home_joint_positions` exists to avoid.
_HOME_LIMIT_MARGIN = 0.05

# Joint configurations sampled to measure an arm's workspace during the
# measurement pass, matching the count the arm layer configures with.
_DEFAULT_WORKSPACE_SAMPLES = 4096

# Displacement each tracking probe commands, in metres. Matching the move the
# shipped arms' tracking figures were measured at.
_DEFAULT_PROBE_DISTANCE = 0.100

# World directions each tracking probe is taken along. Tracking error is
# direction-dependent - it spans a factor of two across these six on one shipped
# arm and nearly ten on the other - so a single direction reports one sample of a
# spread rather than the arm's accuracy.
_DEFAULT_PROBE_DIRECTIONS = (
    (1.0, 0.0, 0.0),
    (-1.0, 0.0, 0.0),
    (0.0, 1.0, 0.0),
    (0.0, -1.0, 0.0),
    (0.0, 0.0, 1.0),
    (0.0, 0.0, -1.0),
)

# Frames the arm is settled for after being returned to its starting posture
# between probes, so each probe starts from rest rather than mid-swing.
_DEFAULT_SETTLE_STEPS = 30

# Gates :func:`verify_arm_async` reports, most upstream first. The order follows
# the same discipline the gripper and mobile-base gate tuples do - a
# definition read before a simulated one, and a structural failure named before
# a behavioral one - because a failure at one gate is only interpretable when the
# earlier ones passed. A caller renders a gate display by looping over this.
ARM_GATES = (
    "definition",
    "fixed_base",
    "dof_partition",
    "joint_limits",
    "forward_kinematics",
    "tool_frame",
    "home_posture",
    "workspace_envelope",
    "target_tracks",
    "hand_actuates",
)

# Agreement required between the two readings of the end-effector tool axis, in
# degrees. Both are exact statements about the same chain, one from the asset's
# authored joint frames and one from the simulated Jacobian, so they agree to
# numerical precision on an arm whose authored transforms describe it.
_DEFAULT_TOOL_AXIS_TOLERANCE_DEGREES = 1.0

# Relative agreement required between an integrated hand's measured joint travel
# and the travel its joint map and the asset's authored limits predict. A drive
# stops short of its target by the amount the stiffness leaves standing, so the
# allowance is a fraction of the stroke rather than an absolute distance.
_DEFAULT_HAND_TRAVEL_TOLERANCE = 0.1

# Frames each grasp command is held for before the joints are read. A hand's
# drive is soft enough that a reading taken while it is still travelling reports
# less than its stroke.
_DEFAULT_HAND_SETTLE_STEPS = 60

# Smallest joint displacement counted as actuation, in PhysX's own units. Below
# it a joint is numerical noise away from where the previous command left it.
_DEFAULT_HAND_MOTION_THRESHOLD = 1.0e-4

# How far the rotation the definition declares may sit from the one the measured
# tool axis and roll compose to, in degrees. The failures this catches - a wrong
# end-effector link, a wrong tool axis, a quarter turn in the roll - each cost 90
# degrees or more.
_DEFAULT_OFFSET_TOLERANCE_DEGREES = 5.0

# Relative agreement required between the authored chain's joint limits and the
# ones PhysX enforces. Revolute limits are authored in degrees and enforced in
# radians, so this is the pair that catches an asset authored in the wrong unit.
_DEFAULT_LIMIT_TOLERANCE = 1.0e-3

# Magnitude at or past which a joint limit states "unbounded" rather than naming
# a bound. A continuous joint is authored as an infinity in USD and enforced as
# PhysX's own float ceiling, which are the same statement in two
# representations; subtracting one from the other would report an infinite
# disagreement on an arm whose joints simply do not stop.
_UNBOUNDED_LIMIT_MAGNITUDE = 1.0e30

# How far the authored chain may place the end-effector link from where physics
# reports it, in stage linear units. Matching the tolerance the envelope
# measurement refuses to report a reading past.
_DEFAULT_FK_TOLERANCE = 5.0e-3

# Smallest singular value of the end-effector Jacobian a starting posture has to
# clear. Matches the floor the move taxonomy calls a posture degenerate below.
_DEFAULT_SINGULAR_VALUE_FLOOR = 1.0e-3

# Relative agreement required between the smallest singular value read from the
# articulation's own Jacobian and the one read from the authored chain. Relative
# rather than absolute, because the quantity is a few tenths on one arm and could
# be orders of magnitude smaller on another.
_DEFAULT_MANIPULABILITY_TOLERANCE = 0.05

# How far the arm's base may sit from where its envelope was measured before the
# envelope stops describing the arm, in stage linear units. Matching the arm
# layer's own tolerance for the same question.
_DEFAULT_BASE_DRIFT_TOLERANCE = 1.0e-3

# Required end-effector position accuracy for a tracking probe, in metres.
# Matching the tolerance the scripted move API defaults to.
_DEFAULT_PROBE_TOLERANCE = 0.01

# Fields a caller has to settle itself, recorded in a derived definition's
# provenance so a later visit can tell a derived value from a placeholder.
_UNDERIVABLE_ROLL_NOTE = (
    "not derivable from this asset, because the end-effector link carries no geometry off its own tool "
    "axis; measure_arm_frames_async reports which case the arm is in"
)


def _relative_name(prim_path: str, prefix_length: int) -> str:
    """Return a prim path in the relative form a definition names it in.

    Args:
        prim_path: Absolute prim path.
        prefix_length: Length of the survey root prefix, including its slash.

    Returns:
        The path relative to the survey root, or ``.`` for the root itself.
    """
    return str(prim_path)[prefix_length:] or "."


def _joint_bodies(joint_prim: Usd.Prim) -> tuple[str | None, str | None]:
    """Return the two bodies a joint relates, with an unset side as None.

    A joint with one side unset anchors the other to the world, which is how a
    fixed base is authored. Which side is left unset is an authoring choice and
    both are in the shipped library.

    Args:
        joint_prim: Joint prim to read.

    Returns:
        The ``body0`` and ``body1`` targets, each None when unset or naming the
        pseudo-root.
    """
    joint = UsdPhysics.Joint(joint_prim)
    bodies: list[str | None] = []
    for relationship in (joint.GetBody0Rel(), joint.GetBody1Rel()):
        targets = [str(target) for target in relationship.GetTargets()] if relationship else []
        bodies.append(targets[0] if targets and targets[0] != "/" else None)
    return bodies[0], bodies[1]


def _survey_arm_asset(stage: Usd.Stage, arm_path: str) -> dict[str, Any]:
    """Read every structural fact an arm definition needs off a composed asset.

    Args:
        stage: Stage holding the resolved arm reference.
        arm_path: Prim path of the arm.

    Returns:
        The facts found, with ``blockers`` naming the ones that stop a definition
        being derivable at all and ``findings`` pairing each with the kind of gap
        it is.
    """
    root = stage.GetPrimAtPath(arm_path)
    prefix = len(arm_path) + 1

    survey: dict[str, Any] = {
        "articulation_roots": [],
        "rigid_bodies": [],
        "joints": [],
        "movable_joints": [],
        "fixed_joints": [],
        "world_anchor_joint_name": None,
        "world_anchor_link_name": None,
        "root_link_name": None,
        "blockers": [],
        "findings": [],
    }

    def record(kind: str, message: str) -> None:
        survey["blockers"].append(message)
        survey["findings"].append({"kind": kind, "message": message})

    anchors: list[dict[str, str]] = []
    for prim in Usd.PrimRange(root):
        relative = _relative_name(prim.GetPath(), prefix)
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            survey["articulation_roots"].append(relative)
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            survey["rigid_bodies"].append(relative)
        if not prim.IsA(UsdPhysics.Joint):
            continue

        body0, body1 = _joint_bodies(prim)
        entry: dict[str, Any] = {
            "name": prim.GetName(),
            "path": relative,
            "body0": None if body0 is None else _relative_name(body0, prefix),
            "body1": None if body1 is None else _relative_name(body1, prefix),
        }
        if (body0 is None) != (body1 is None):
            anchored = body1 if body0 is None else body0
            anchors.append({"joint": prim.GetName(), "link": _relative_name(anchored, prefix)})

        for joint_type, kind in (
            (UsdPhysics.RevoluteJoint, "angular"),
            (UsdPhysics.PrismaticJoint, "linear"),
        ):
            if not prim.IsA(joint_type):
                continue
            joint = joint_type(prim)
            lower, upper = (
                joint.GetLowerLimitAttr().Get(),
                joint.GetUpperLimitAttr().Get(),
            )
            axis = joint.GetAxisAttr().Get() if joint.GetAxisAttr() else None
            entry.update(
                {
                    "kind": kind,
                    # A revolute joint's authored limits are degrees; a prismatic
                    # joint's are stage linear units. PhysX enforces both in
                    # radians and linear units, which the `joint_limits` gate
                    # cross-checks.
                    "unit": "degrees" if kind == "angular" else "linear units",
                    "axis": "X" if axis is None else str(axis),
                    "lower_limit": None if lower is None else float(lower),
                    "upper_limit": None if upper is None else float(upper),
                    "has_drive": bool(prim.HasAPI(UsdPhysics.DriveAPI, kind)),
                }
            )
            survey["movable_joints"].append(entry)
        if "kind" not in entry:
            entry["kind"] = "fixed" if prim.IsA(UsdPhysics.FixedJoint) else "other"
            survey["fixed_joints"].append(entry)
        survey["joints"].append(entry)

    if not survey["rigid_bodies"]:
        record(
            "no_rigid_bodies",
            "the asset carries no UsdPhysics.RigidBodyAPI anywhere, so it is a visual mesh rather than a "
            "simulable arm; vendor folders often ship one beside the articulated asset",
        )
    if not survey["movable_joints"]:
        record(
            "no_movable_joints",
            "the asset declares no revolute or prismatic joint, so there is no chain for IK to drive and no "
            "authoring this layer can add creates one",
        )
    if not survey["articulation_roots"]:
        record(
            "no_articulation_root",
            "no prim carries UsdPhysics.ArticulationRootAPI, so PhysX builds no articulation and neither the "
            "DOF list nor the Jacobian IK needs exists",
        )
    elif len(survey["articulation_roots"]) > 1:
        record(
            "several_articulation_roots",
            f"the asset carries {len(survey['articulation_roots'])} articulation roots "
            f"({', '.join(survey['articulation_roots'])}), so which articulation IK binds to is not stated",
        )

    if not anchors:
        record(
            "no_world_anchor",
            "no joint leaves one side unset, so nothing anchors the asset to the world and PhysX gives the "
            "articulation a floating base. Jacobian-based arm IK refuses a floating base, because the "
            "Jacobian gains six root columns and every link row shifts",
        )
    else:
        survey["world_anchor_joint_name"] = anchors[0]["joint"]
        survey["world_anchor_link_name"] = anchors[0]["link"]
        survey["root_link_name"] = anchors[0]["link"]
        if len(anchors) > 1:
            record(
                "several_world_anchors",
                f"{len(anchors)} joints anchor a body to the world "
                f"({', '.join(anchor['joint'] for anchor in anchors)}), so which link the arm is rooted at "
                "is not stated",
            )
    return survey


def _build_link_adjacency(survey: Mapping[str, Any]) -> dict[str, list[dict[str, Any]]]:
    """Build the link-to-link graph the asset's joints describe.

    Only joints relating two known bodies are edges. A joint with one side unset
    anchors the arm to the world and connects nothing.

    Args:
        survey: Facts from :func:`_survey_arm_asset`.

    Returns:
        Neighbouring links per link, each edge naming the joint crossed and
        whether the crossing runs from ``body0`` to ``body1``.
    """
    bodies = set(survey["rigid_bodies"])
    adjacency: dict[str, list[dict[str, Any]]] = {}
    for joint in survey["joints"]:
        first, second = joint["body0"], joint["body1"]
        if first not in bodies or second not in bodies:
            continue
        adjacency.setdefault(first, []).append({"joint": joint, "link": second, "forward": True})
        adjacency.setdefault(second, []).append({"joint": joint, "link": first, "forward": False})
    return adjacency


def _resolve_serial_chain(adjacency: Mapping[str, list[dict[str, Any]]], root_link: str) -> dict[str, Any]:
    """Walk the arm out from its root link until the chain ends or branches.

    A serial arm's end-effector link is where the chain stops being serial. That
    is the last link when nothing hangs off it, which is a bare flange, and the
    link before the fan-out when a tool's moving parts do, which is a hand. The
    tool's own bodies are distal to it and are not candidates themselves, so this
    picks the palm rather than a fingertip.

    Args:
        adjacency: Link graph from :func:`_build_link_adjacency`.
        root_link: Link the arm is anchored to the world at.

    Returns:
        The ordered ``links`` from the root outward, the ``edges`` crossed to
        reach them, why the walk ``stopped``, and the ``branches`` hanging off
        the last link.
    """
    links = [root_link]
    edges: list[dict[str, Any]] = []
    visited = {root_link}
    stopped = "chain terminal"
    branches: list[dict[str, Any]] = []

    while True:
        onward = [edge for edge in adjacency.get(links[-1], ()) if edge["link"] not in visited]
        if not onward:
            break
        if len(onward) > 1:
            stopped = "the chain branches"
            branches = onward
            break
        edges.append(onward[0])
        links.append(onward[0]["link"])
        visited.add(onward[0]["link"])
    return {"links": links, "edges": edges, "stopped": stopped, "branches": branches}


def _collect_distal_links(adjacency: Mapping[str, list[dict[str, Any]]], chain_links: Sequence[str]) -> list[str]:
    """Collect the links a chain's last link carries, beyond the chain itself.

    Args:
        adjacency: Link graph from :func:`_build_link_adjacency`.
        chain_links: Ordered links from the root to the end-effector link.

    Returns:
        Link names distal to the end-effector link, in breadth-first order.
    """
    visited = set(chain_links)
    queue = deque([chain_links[-1]])
    distal: list[str] = []
    while queue:
        for edge in adjacency.get(queue.popleft(), ()):
            if edge["link"] in visited:
                continue
            visited.add(edge["link"])
            distal.append(edge["link"])
            queue.append(edge["link"])
    return distal


def _chain_records(chain: Mapping[str, Any], arm_path: str) -> list[dict[str, Any]]:
    """Express a walked chain as the joint records the kinematics builder reads.

    Args:
        chain: Result of :func:`_resolve_serial_chain`.
        arm_path: Prim path of the arm, which relative joint paths hang off.

    Returns:
        One record per joint crossed, in kinematic order.
    """
    return [
        {
            "joint_path": f"{arm_path}/{edge['joint']['path']}",
            "joint_name": edge["joint"]["name"],
            "is_fixed": edge["joint"].get("kind") in ("fixed", "other"),
            "forward": edge["forward"],
        }
        for edge in chain["edges"]
    ]


def _tool_axis_from_chain(kinematics: ArmKinematics, joint_values: np.ndarray) -> np.ndarray:
    """Read the end effector's own tool axis off a chain's last movable joint.

    A serial arm's final joint turns the tool, so its axis expressed in the
    end-effector link's frame is the direction that link reaches along. This is
    the arm's counterpart of the direction a gripper's jaws sit in from its base
    link, and like it, it is structural rather than a convention.

    Args:
        kinematics: Chain to evaluate.
        joint_values: Posture to read the chain at, shape ``(num_joints,)``.

    Returns:
        Unit tool axis in the end-effector link's own frame.
    """
    values = np.asarray(joint_values, dtype=np.float64).reshape(1, -1)
    _, rotations = kinematics.compute_poses(values)
    jacobian = kinematics.compute_jacobians(values)[0]
    angular = jacobian[3:, -1]
    # A revolute joint's rotation axis is the angular block of its column; a
    # prismatic joint contributes none, and its slide direction is the linear
    # block instead.
    axis = angular if float(np.linalg.norm(angular)) > 0.5 else jacobian[:3, -1]
    return _unit(rotations[0].T @ axis)


def _orient_tool_axis_outward(
    stage: Usd.Stage,
    arm_path: str,
    ee_link_name: str,
    mount_link_name: str | None,
    tool_axis: Sequence[float],
) -> tuple[np.ndarray, dict[str, Any]]:
    r"""Turn a tool axis into a tool *direction*, using the arm's own two tool frames.

    A revolute joint's axis is a line with an arbitrary sign\\: reversing it
    describes the same joint, and both signs are in the shipped library. So the
    chain's last joint states the line the end effector reaches along and says
    nothing about which way along it points away from the arm. Aligning the wrong
    end of that line with target-local -Z costs a half turn in the alignment
    term, which bolts a gripper onto the flange facing backwards.

    An arm that ships a tool frame past its flange settles it, because such a
    frame is authored outward\\: the offset from the mount link's origin to the
    end-effector link's names the outward direction, and it is a position rather
    than a rotation, so no declared rotation offset enters the reading. An arm
    whose mount link *is* its end-effector link authors no such offset, and then
    nothing in the asset prefers one end of the line over the other and the axis
    is kept as the joint authored it.

    Args:
        stage: Stage holding the composed or loaded arm.
        arm_path: Prim path the links hang off.
        ee_link_name: End-effector link name.
        mount_link_name: Mount link name, or None when the arm declares none.
        tool_axis: Tool axis in the end-effector link's own frame, as read off
            the chain's last movable joint.

    Returns:
        The oriented tool axis, and the evidence behind it under
        ``tool_axis_orientation_source``, ``flange_offset``,
        ``flange_offset_span``, ``flange_offset_along_tool_axis``, and
        ``tool_axis_flipped``.
    """
    axis = _unit(tool_axis)
    evidence: dict[str, Any] = {
        "tool_axis_orientation_source": "the chain's last movable joint, which no authored tool frame contradicts",
        "flange_offset": None,
        "flange_offset_span": None,
        "flange_offset_along_tool_axis": None,
        "tool_axis_flipped": False,
    }
    if not mount_link_name or str(mount_link_name) == str(ee_link_name):
        return axis, evidence

    ee_position, ee_rotation = _measure_link_frame(stage, f"{arm_path}/{ee_link_name}")
    mount_position, _mount_rotation = _measure_link_frame(stage, f"{arm_path}/{mount_link_name}")
    offset = ee_rotation.T @ (ee_position - mount_position)
    span = float(np.linalg.norm(offset))
    along = float(np.dot(offset, axis))
    evidence.update(
        {
            "flange_offset": [float(value) for value in offset],
            "flange_offset_span": span,
            "flange_offset_along_tool_axis": along,
        }
    )
    if span < _MIN_FLANGE_OFFSET or abs(along) < span * _MIN_FLANGE_OFFSET_ALIGNMENT:
        return axis, evidence

    evidence["tool_axis_orientation_source"] = (
        "the offset from the mount link to the end-effector link, which an asset authors past its flange"
    )
    if along < 0.0:
        evidence["tool_axis_flipped"] = True
        return -axis, evidence
    return axis, evidence


def _signed_roll_degrees(placed_axis: Sequence[float], target_axis: Sequence[float], about: Sequence[float]) -> float:
    """Return the roll taking one aligned direction onto another, about a third.

    Args:
        placed_axis: Direction after the alignment rotation.
        target_axis: Direction it should land on.
        about: Axis the roll turns about.

    Returns:
        Signed angle in degrees.
    """
    first, second, axis = _unit(placed_axis), _unit(target_axis), _unit(about)
    return float(
        math.degrees(
            math.atan2(
                float(np.dot(axis, np.cross(first, second))),
                float(np.dot(first, second)),
            )
        )
    )


def _fold_roll_degrees(value: float) -> float:
    """Fold a roll onto the half turn a lateral axis determines it to.

    A jaw pair separates along a line rather than a direction, so a roll and the
    same roll a half turn away place it identically. Folding keeps a derived
    value from depending on which body of the pair was read first.

    Args:
        value: Roll in degrees.

    Returns:
        The equivalent roll in the half-open range ``(-180, 0]``.
    """
    folded = math.fmod(float(value), 180.0)
    if folded > 0.0:
        folded -= 180.0
    elif folded <= -180.0:
        folded += 180.0
    return folded


def _derive_rotation_offset(tool_axis: Sequence[float], roll_degrees: float) -> dict[str, Any]:
    """Compose the rotation that maps an arm's tool axis onto the shared convention.

    The offset is built as the shortest-arc rotation putting the tool axis on
    target-local -Z, followed by a roll about the arm's *own* tool axis. Because
    a rotation fixes its own axis, the roll cannot disturb the alignment for any
    value, so the alignment is derived once and the roll stays a free term that
    enters linearly.

    Args:
        tool_axis: Tool axis in the end-effector link's own frame.
        roll_degrees: Roll about that axis, folded into the emitted triple.

    Returns:
        The emitted ``rotation_offset_degrees``, the ``roll_term`` naming which
        of the three the roll landed in, and the two round-trip checks
        ``round_trip_residual_degrees`` and ``alignment_error_degrees``.
    """
    axis = _unit(tool_axis)
    alignment = transform_utils.rotation_between_vectors(axis, OXR_FORWARD_AXIS, dtype=wp.float64, device="cpu").numpy()
    composed = alignment @ _axis_angle_matrix(axis, math.radians(float(roll_degrees)))
    emitted = tuple(_clean_angle(value) for value in _matrix_to_intrinsic_xyz_degrees(composed))

    # Which Euler term the roll occupies follows from the tool axis rather than
    # from a rule, so it is read back by recomposing at a probe roll and naming
    # the term that moved. A quarter turn is used rather than the caller's roll,
    # which may be zero and would then move nothing. On an end-effector link
    # whose tool axis is its own local Z, which is both shipped arms, the roll is
    # the third term.
    without_roll = tuple(_clean_angle(value) for value in _matrix_to_intrinsic_xyz_degrees(alignment))
    probed = tuple(
        _clean_angle(value)
        for value in _matrix_to_intrinsic_xyz_degrees(alignment @ _axis_angle_matrix(axis, math.radians(90.0)))
    )
    # A half turn is the same angle either way round, so the terms are compared
    # modulo a full turn rather than by subtraction.
    moved = [index for index in range(3) if abs(math.remainder(probed[index] - without_roll[index], 360.0)) > 1e-6]
    return {
        "rotation_offset_degrees": list(emitted),
        "alignment_only_degrees": list(without_roll),
        "roll_degrees": float(roll_degrees),
        "roll_term": "XYZ"[moved[0]] if len(moved) == 1 else None,
        "round_trip_residual_degrees": _rotation_angle_degrees(_rotation_offset_matrix(emitted), composed),
        "alignment_error_degrees": float(
            math.degrees(
                math.acos(
                    float(
                        np.clip(
                            np.dot(
                                _unit(_rotation_offset_matrix(emitted) @ axis),
                                OXR_FORWARD_AXIS,
                            ),
                            -1.0,
                            1.0,
                        )
                    )
                )
            )
        ),
    }


def _measure_link_frame(stage: Usd.Stage, link_path: str) -> tuple[np.ndarray, np.ndarray]:
    """Read one link's composed world position and rotation off a stage.

    Args:
        stage: Stage holding the link.
        link_path: Prim path of the link.

    Returns:
        World position and rotation matrix.
    """
    matrix = np.asarray(
        UsdGeom.Xformable(stage.GetPrimAtPath(link_path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default()),
        dtype=np.float64,
    )
    # USD matrices use the row-vector convention, so the basis rows transpose
    # into the column-vector rotation the rest of this module works in.
    rotation = matrix[:3, :3].T
    scale = np.linalg.norm(rotation, axis=0)
    return matrix[3, :3], rotation / np.where(scale > 1e-12, scale, 1.0)


def _measure_lateral_geometry(
    stage: Usd.Stage,
    arm_path: str,
    ee_link_name: str,
    distal_links: Sequence[str],
    tool_axis: Sequence[float],
) -> dict[str, Any]:
    """Measure whatever off-axis geometry the end-effector link carries.

    This is what decides whether the roll about the tool axis is derivable at
    all. An opposing pair of distal bodies - a hand's fingers - separates along a
    line, and the roll follows from placing that line on the shared convention.
    An arm ending in a bare flange carries nothing off its tool axis, so no
    reading of the asset prefers one roll over another and the value is a
    convention shared with whatever tool bolts on.

    Args:
        stage: Stage holding the composed or loaded arm.
        arm_path: Prim path the links hang off.
        ee_link_name: End-effector link name.
        distal_links: Link names distal to the end-effector link.
        tool_axis: Tool axis in the end-effector link's own frame.

    Returns:
        The ``lateral_axis`` in the end-effector link's frame and the
        ``roll_degrees`` that places it on the shared convention when one is
        readable, and ``roll_source`` naming which evidence was used.
    """
    ee_link_path = f"{arm_path}/{ee_link_name}"
    cache = bounds_utils.create_bbox_cache()
    _, ee_rotation = _measure_link_frame(stage, ee_link_path)
    axis = _unit(tool_axis)
    result: dict[str, Any] = {
        "distal_links": list(distal_links),
        "lateral_axis": None,
        "lateral_pair": None,
        "lateral_separation": None,
        "roll_degrees": None,
        "roll_source": "not derivable",
    }

    if len(distal_links) >= 2:
        # Bounding boxes are read through prims taken from the stage that was
        # passed rather than through paths, because a path resolves against
        # whatever stage is open and this also runs on a composed in-memory one.
        centres = []
        for name in distal_links:
            distal_box = np.asarray(
                bounds_utils.compute_aabb(
                    stage.GetPrimAtPath(f"{arm_path}/{name}"),
                    bbox_cache=cache,
                    space="world",
                ),
                dtype=np.float64,
            )
            centres.append((distal_box[:3] + distal_box[3:]) / 2.0)
        # The widest pair spans the tool; any extra bodies are brackets riding
        # along, exactly as they are on a multi-finger gripper.
        pair = max(
            ((i, j) for i in range(len(centres)) for j in range(i + 1, len(centres))),
            key=lambda candidate: float(np.linalg.norm(centres[candidate[0]] - centres[candidate[1]])),
        )
        separation = centres[pair[1]] - centres[pair[0]]
        lateral_axis = _unit(ee_rotation.T @ separation)
        alignment = transform_utils.rotation_between_vectors(
            tool_axis, OXR_FORWARD_AXIS, dtype=wp.float64, device="cpu"
        ).numpy()
        result.update(
            {
                "lateral_axis": [float(value) for value in lateral_axis],
                "lateral_pair": [distal_links[pair[0]], distal_links[pair[1]]],
                "lateral_separation": float(np.linalg.norm(separation)),
                "lateral_axis_dot_tool_axis": float(abs(np.dot(lateral_axis, axis))),
                "roll_degrees": _fold_roll_degrees(
                    _signed_roll_degrees(
                        alignment @ lateral_axis,
                        _TARGET_LATERAL_AXIS,
                        OXR_FORWARD_AXIS,
                    )
                ),
                "roll_source": "opposing distal body pair",
            }
        )
    return result


def _lateral_basis(axis: Sequence[float]) -> tuple[np.ndarray, np.ndarray]:
    """Return two unit directions spanning the plane normal to an axis.

    Args:
        axis: Axis the plane is normal to.

    Returns:
        Two perpendicular unit directions.
    """
    direction = _unit(axis)
    seed = np.array([0.0, 1.0, 0.0]) if abs(float(direction[0])) > 0.9 else np.array([1.0, 0.0, 0.0])
    first = _unit(np.cross(direction, seed))
    return first, _unit(np.cross(direction, first))


def _search_conditioned_posture(
    kinematics: ArmKinematics,
    *,
    samples: int = _HOME_SEARCH_SAMPLES,
    seed: int = 0,
    limit_margin: float = _HOME_LIMIT_MARGIN,
) -> dict[str, Any]:
    r"""Search an arm's joint space for a well-conditioned starting posture.

    A differential solver takes a step proportional to the inverse of the
    end-effector Jacobian, so a posture whose smallest singular value is zero has
    a direction the arm cannot be moved in at any joint rate and the solver has
    nothing to follow from it. That is not a corner case\\: one shipped arm's
    authored default pose is exactly singular, which is why a starting posture is
    a load-bearing output of bring-up rather than a convenience.

    The search samples the joint space, then refines the best sample one joint at
    a time. Both stay clear of the joint limits by `limit_margin`, because a
    posture pinned against a limit is well conditioned and still cannot be driven
    in the direction the limit blocks.

    Args:
        kinematics: Chain to evaluate. Needs no articulation and steps no
            physics, so this runs on a composed in-memory stage.
        samples: Joint configurations sampled before refinement.
        seed: Seed for the sampler, so a search repeats exactly.
        limit_margin: Fraction of each joint's range kept clear of its limits.

    Returns:
        The ``joint_positions`` found and their ``manipulability``, the
        ``sampled_manipulability`` before refinement, the
        ``authored_default_manipulability`` of the all-zero posture the asset
        ships at, and ``elapsed_seconds``.
    """
    started = time.perf_counter()
    limits = kinematics.limits
    span = limits[:, 1] - limits[:, 0]
    lower = limits[:, 0] + span * float(limit_margin)
    upper = limits[:, 1] - span * float(limit_margin)

    generator = np.random.default_rng(int(seed))
    candidates = generator.uniform(lower, upper, size=(int(samples), limits.shape[0]))
    scores = kinematics.compute_manipulability(candidates)
    best = candidates[int(np.argmax(scores))].copy()
    sampled = float(scores.max())

    current = sampled
    for _ in range(_HOME_REFINE_PASSES):
        improved = False
        for column in range(best.shape[0]):
            if upper[column] <= lower[column]:
                continue
            sweep = np.repeat(best[None, :], _HOME_REFINE_RESOLUTION, axis=0)
            sweep[:, column] = np.linspace(lower[column], upper[column], _HOME_REFINE_RESOLUTION)
            values = kinematics.compute_manipulability(sweep)
            index = int(np.argmax(values))
            if float(values[index]) > current + 1e-12:
                current = float(values[index])
                best = sweep[index]
                improved = True
        if not improved:
            break

    zeros = np.zeros((1, limits.shape[0]), dtype=np.float64)
    return {
        "joint_positions": {name: float(best[index]) for index, name in enumerate(kinematics.dof_names)},
        "manipulability": current,
        "sampled_manipulability": sampled,
        "authored_default_manipulability": float(kinematics.compute_manipulability(zeros)[0]),
        "samples": int(samples),
        "seed": int(seed),
        "limit_margin": float(limit_margin),
        "elapsed_seconds": time.perf_counter() - started,
    }


def _roll_from_offset(tool_axis: Sequence[float], offset: np.ndarray) -> float:
    """Read back the roll about the tool axis that a rotation offset carries.

    An offset is composed as an alignment followed by a roll about the arm's own
    tool axis, so removing the alignment leaves the roll and nothing else. This
    is what makes a declared offset comparable with a measured one term by term
    rather than only as a single angle between two rotations.

    Args:
        tool_axis: Tool axis in the end-effector link's own frame.
        offset: Rotation the definition's ``rotation_offset_degrees`` composes to.

    Returns:
        Roll in degrees, folded onto the half turn a lateral axis determines.
    """
    axis = _unit(tool_axis)
    alignment = transform_utils.rotation_between_vectors(axis, OXR_FORWARD_AXIS, dtype=wp.float64, device="cpu").numpy()
    residual = alignment.T @ np.asarray(offset, dtype=np.float64)
    reference = _lateral_basis(axis)[0]
    return _fold_roll_degrees(_signed_roll_degrees(reference, residual @ reference, axis))


def _chain_length_bound(kinematics: ArmKinematics) -> float:
    """Return the furthest an arm's end effector could possibly sit from its base.

    Summing the chain's own link offsets bounds the reach from above, because a
    chain laid out straight is the longest it can be. It is an independent
    statement about the same quantity a sampled envelope measures, and the two
    have to sit the right way round.

    The bound is read off the end-effector position the chain reaches when every
    joint offset is added along one direction, which needs only the frames the
    chain was assembled from.

    Args:
        kinematics: Chain to evaluate.

    Returns:
        Upper bound on the reach, in stage linear units.
    """
    return float(sum(kinematics.step_offsets()))


def _classify_arm_readiness(findings: Sequence[Mapping[str, Any]], survey: Mapping[str, Any]) -> dict[str, Any]:
    r"""Separate what stops a definition being derived from what stops IK driving it.

    The two fail apart, and the distinction is the point of running this before a
    load. An asset with no articulation root is neither\\: there is nothing to
    derive and nothing to drive. An asset that is fully described and anchored
    nowhere is perfectly derivable and cannot be driven, because Jacobian-based
    IK refuses a floating base.

    Args:
        findings: Survey findings, each pairing a ``kind`` with its message.
        survey: Facts from :func:`_survey_arm_asset`.

    Returns:
        ``configurable``, whether a definition can be derived; ``drivable``,
        which is False for a structural refusal and None when nothing structural
        blocks IK and only the simulated Jacobian can settle the base type;
        ``issues`` and their ``issue_kinds``.
    """
    kinds = {finding["kind"] for finding in findings}
    drive_blocking = kinds.intersection(
        {
            "no_rigid_bodies",
            "no_movable_joints",
            "no_articulation_root",
            "several_articulation_roots",
        }
    )
    configure_blocking = kinds.intersection(
        {
            "no_rigid_bodies",
            "no_movable_joints",
            "no_chain",
            "no_world_anchor",
            "several_world_anchors",
            "unsupported_joint",
        }
    )
    return {
        "configurable": not configure_blocking,
        "drivable": False if drive_blocking else None,
        "drivable_reason": (
            "; ".join(finding["message"] for finding in findings if finding["kind"] in drive_blocking)
            if drive_blocking
            else (
                "nothing structural stops IK binding to this articulation, and whether its base is fixed is "
                "not observable while the timeline is stopped. Only the simulated Jacobian's own shape "
                "settles it, which the fixed_base gate reads"
            )
        ),
        "issues": [finding["message"] for finding in findings],
        "issue_kinds": sorted(kinds),
    }


async def inspect_arm_asset_async(
    asset_path: str,
    *,
    base_dir: str | Path | None = None,
    ee_link_name: str | None = None,
) -> dict[str, Any]:
    r"""Report what a USD asset does and does not have for arm teleop, without simulating it.

    This is the first thing to run on a candidate arm and the cheapest, which is
    why it is worth running even though a later stage re-reads most of what it
    finds\\: most candidate assets fail here, and discovering a missing
    articulation root after loading physics wastes the expensive part of the
    loop. It is the arm counterpart of
    :func:`~isaacsim.replicator.teleop.inspect_gripper_asset_async`, and like it,
    nothing raises for a finding about the asset.

    The asset is composed on a throwaway in-memory stage, so this neither reads
    nor modifies the stage you have open and can run before anything is loaded.

    ``configurable`` and ``drivable`` are reported separately because they fail
    apart. An asset with no articulation root is neither. An asset that describes
    a complete arm and anchors none of it to the world is fully derivable and
    cannot be driven, because Jacobian-based IK refuses a floating base.

    **The base type is the one thing this cannot settle.** A joint leaving one
    side unset is how a fixed base is authored, and both shipped arms carry one,
    but whether PhysX treats the articulation as fixed also depends on where the
    articulation root sits relative to that joint. The report therefore carries
    ``fixed_base`` as evidence - what was found, and what it does and does not
    imply - and ``drivable`` is never True, because no reading taken while the
    timeline is stopped can make it so.

    Args:
        asset_path: Asset to survey. A URI, an absolute local path, or a path
            under the Isaac assets root such as
            ``/Isaac/Robots/<vendor>/<asset>.usd``.
        base_dir: Directory a definition-relative `asset_path` is resolved
            against.
        ee_link_name: End-effector link to report the chain to. Resolved from the
            asset when omitted, as the link where the arm stops being serial.

    Returns:
        ``configurable`` and ``drivable`` with ``drivable_reason``, ``issues``,
        and ``issue_kinds``; the ``fixed_base`` evidence block; the structural
        facts under ``articulation_roots``, ``articulation_root_name``,
        ``articulation_root_on_world_anchor``, ``world_anchor_joint_name``,
        ``root_link_name``, ``rigid_bodies``, ``joints``, ``movable_joints``, and
        ``fixed_joints``, each joint carrying its ``kind``, its ``unit``, its
        authored limits, its ``axis``, and whether it ``has_drive``; the chain
        under ``ee_link_name``, ``ee_link_source``, ``ee_link_candidates``,
        ``chain_links``, ``chain_joints``, ``off_chain_joints``, and
        ``distal_links``; the frame under ``tool_axis``, ``tool_axis_label``,
        ``tool_axis_deviation_degrees``, ``tool_axis_orientation_source``,
        ``flange_offset_along_tool_axis``, ``rotation_offset_degrees``,
        ``roll_degrees``, and ``roll_source``; the units under
        ``linear_unit_scale`` and ``meters_per_unit``; and ``findings``, pairing
        every blocker with its kind.

    Raises:
        ValueError: If `asset_path` is empty or resolves to nothing.
        RuntimeError: If the assets root cannot be resolved, or the asset
            resolves but cannot be opened as a USD layer or referenced. None of
            those are findings about the arm.

    Example:

    .. code-block:: python

        >>> import asyncio
        >>> from isaacsim.replicator.teleop import inspect_arm_asset_async

        >>> report = asyncio.ensure_future(
        ...     inspect_arm_asset_async("/Isaac/Robots/UniversalRobots/ur3e/ur3e.usd")
        ... )  # doctest: +NO_CHECK
        >>> report["ee_link_name"]  # doctest: +NO_CHECK
        'wrist_3_link'
    """
    started = time.perf_counter()
    authored = str(asset_path).strip()
    if not authored:
        raise ValueError("Arm 'asset_path' is empty")

    resolved_base_dir = None if base_dir is None else Path(base_dir).expanduser()
    asset_uri = await resolve_arm_asset_path_async(authored, base_dir=resolved_base_dir)
    stage = _compose_asset_stage(asset_uri, root_path=_SURVEY_ROOT)

    survey = _survey_arm_asset(stage, _SURVEY_ROOT)
    findings = list(survey.pop("findings"))
    survey.pop("blockers")

    report: dict[str, Any] = {
        "asset_path": authored,
        "asset_uri": asset_uri,
        "meters_per_unit": float(UsdGeom.GetStageMetersPerUnit(stage)),
        **survey,
    }
    chain, _kinematics = _describe_chain(stage, survey, findings, ee_link_name)
    report.update(chain)
    report.update(_classify_arm_readiness(findings, survey))
    report["fixed_base"] = _describe_fixed_base_evidence(survey)
    report["findings"] = findings
    report["elapsed_seconds"] = time.perf_counter() - started
    return report


def _describe_fixed_base_evidence(survey: Mapping[str, Any]) -> dict[str, Any]:
    """State what the asset says about its base, and what that does not settle.

    Args:
        survey: Facts from :func:`_survey_arm_asset`.

    Returns:
        The ``world_anchor_joint_name`` and ``world_anchor_link_name`` found,
        whether the articulation root sits on that joint, and why the reading is
        evidence rather than an answer.
    """
    anchor = survey.get("world_anchor_joint_name")
    roots = survey.get("articulation_roots") or ()
    return {
        "world_anchor_joint_name": anchor,
        "world_anchor_link_name": survey.get("world_anchor_link_name"),
        "articulation_root_on_world_anchor": bool(anchor is not None and anchor in set(roots)),
        "usd_evidence": (
            "no joint anchors a body to the world, so PhysX gives this articulation a floating base"
            if anchor is None
            else f"'{anchor}' leaves one side unset, which is how a fixed base is authored"
        ),
        "observable_while_stopped": False,
        "settled_by": (
            "the simulated Jacobian's own shape, which carries one column per DOF for a fixed base and six "
            "extra root columns for a floating one. verify_arm_async reads it as the fixed_base gate"
        ),
    }


def _describe_chain(
    stage: Usd.Stage,
    survey: Mapping[str, Any],
    findings: list[dict[str, Any]],
    requested_ee_link: str | None,
) -> tuple[dict[str, Any], ArmKinematics | None]:
    """Resolve the root-to-end-effector chain and everything read along it.

    Args:
        stage: Stage holding the composed arm.
        survey: Facts from :func:`_survey_arm_asset`.
        findings: Findings list, appended to when the chain cannot be resolved.
        requested_ee_link: End-effector link the caller named, or None to resolve
            it from the asset.

    Returns:
        The report fields describing the chain, and the chain kinematics when one
        could be assembled.
    """
    root_link = survey.get("root_link_name")
    if root_link is None:
        return (
            {
                "ee_link_name": None,
                "ee_link_source": None,
                "ee_link_candidates": [],
                "chain_links": [],
                "chain_joints": [],
                "off_chain_joints": [joint["name"] for joint in survey["movable_joints"]],
                "distal_links": [],
                "mount_link_name": None,
                "tool_axis": None,
                "linear_unit_scale": None,
            },
            None,
        )

    adjacency = _build_link_adjacency(survey)
    walk = _resolve_serial_chain(adjacency, root_link)
    candidates = [
        {
            "link_name": link,
            "chain_joints": [
                edge["joint"]["name"] for edge in walk["edges"][:index] if edge["joint"].get("kind") != "fixed"
            ],
        }
        for index, link in enumerate(walk["links"])
        if index > 0
    ]
    resolved_ee = str(requested_ee_link).strip() if requested_ee_link else walk["links"][-1]
    source = (
        "named by the caller"
        if requested_ee_link
        else ("the chain terminates there" if walk["stopped"] == "chain terminal" else walk["stopped"])
    )
    if resolved_ee not in walk["links"]:
        findings.append(
            {
                "kind": "no_chain",
                "message": (
                    f"no serial chain resolves from the root link '{root_link}' to '{resolved_ee}'; the chain "
                    f"walked out through {walk['links']} and stopped because {walk['stopped']}"
                ),
            }
        )
        resolved_ee = walk["links"][-1]
        source = "the caller's link is not on the chain, so the resolved one is reported instead"

    cut = walk["links"].index(resolved_ee)
    chain = {
        "links": walk["links"][: cut + 1],
        "edges": walk["edges"][:cut],
        "stopped": walk["stopped"],
    }
    chain_joint_names = [edge["joint"]["name"] for edge in chain["edges"] if edge["joint"].get("kind") != "fixed"]
    if not chain_joint_names:
        findings.append(
            {
                "kind": "no_chain",
                "message": (
                    f"the chain from the root link '{root_link}' to '{resolved_ee}' crosses no revolute or "
                    "prismatic joint, so there is nothing for IK to drive"
                ),
            }
        )
    unsupported = [edge["joint"]["name"] for edge in chain["edges"] if edge["joint"].get("kind") == "other"]
    if unsupported:
        findings.append(
            {
                "kind": "unsupported_joint",
                "message": (
                    f"the chain crosses {unsupported}, which are neither revolute, prismatic, nor fixed, so "
                    "what they contribute to the chain is not known and the transforms through them are "
                    "read as if they were rigid"
                ),
            }
        )

    # The mount link is the last one reached through movable joints alone, which
    # is the flange a tool bolts onto. It coincides with the end-effector link on
    # a bare arm and sits one fixed joint short of it on an arm shipping a hand.
    mount_link = chain["links"][0]
    for index, edge in enumerate(chain["edges"]):
        if edge["joint"].get("kind") != "fixed":
            mount_link = chain["links"][index + 1]

    result: dict[str, Any] = {
        "ee_link_name": resolved_ee,
        "ee_link_source": source,
        "ee_link_candidates": candidates,
        "chain_links": list(chain["links"]),
        "chain_joints": chain_joint_names,
        "off_chain_joints": [
            joint["name"] for joint in survey["movable_joints"] if joint["name"] not in set(chain_joint_names)
        ],
        "distal_links": _collect_distal_links(adjacency, chain["links"]),
        "mount_link_name": mount_link,
        "tool_axis": None,
        "linear_unit_scale": _read_linear_unit_scale(stage, f"{_SURVEY_ROOT}/{root_link}"),
    }
    if not chain_joint_names:
        return result, None

    kinematics = build_chain_kinematics(_chain_records(chain, _SURVEY_ROOT), resolved_ee, stage=stage)
    joint_axis = _tool_axis_from_chain(kinematics, np.zeros(len(kinematics.dof_names)))
    tool_axis, outward = _orient_tool_axis_outward(stage, _SURVEY_ROOT, resolved_ee, mount_link, joint_axis)
    _, label, deviation = _principal_axis(tool_axis)
    lateral = _measure_lateral_geometry(stage, _SURVEY_ROOT, resolved_ee, result["distal_links"], tool_axis)
    frame = _derive_rotation_offset(tool_axis, lateral["roll_degrees"] or 0.0)
    result.update(
        {
            "tool_axis": [float(value) for value in tool_axis],
            "tool_axis_label": label,
            "tool_axis_deviation_degrees": deviation,
            **outward,
            **lateral,
            **frame,
        }
    )
    return result, kinematics


def _read_linear_unit_scale(stage: Usd.Stage, link_path: str) -> float:
    """Return the scale a link's composed transform carries.

    An articulation authored in millimetres composes at a thousandth of the scale
    one authored in metres does, and every length read off it inherits that, so
    the scale is reported rather than assumed.

    Args:
        stage: Stage holding the link.
        link_path: Prim path of the link.

    Returns:
        Uniform scale factor on the link's composed transform.
    """
    matrix = np.asarray(
        UsdGeom.Xformable(stage.GetPrimAtPath(link_path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default()),
        dtype=np.float64,
    )
    return float(np.linalg.norm(matrix[0, :3]))


async def derive_arm_spec_async(
    asset_path: str,
    *,
    name: str | None = None,
    ee_link_name: str | None = None,
    roll_degrees: float | None = None,
    solver: str = "position-based",
    conditioned_home: bool = True,
    home_seed: int = 0,
    definition_path: str | Path | None = None,
) -> dict[str, Any]:
    r"""Derive an arm definition from a USD asset, without simulating it.

    Everything a definition needs that is a fact about the asset is read from the
    asset\\: the articulation root when the asset names one, the link the arm is
    anchored to the world at, the end-effector link the chain resolves to, the
    joints between them in kinematic order, the flange a tool bolts onto, and the
    two of three Euler terms that put the end effector's own tool axis on
    target-local -Z.

    The joint that axis is read off states a line rather than a direction, so
    which end of it points away from the arm is settled separately\\: an arm
    shipping a tool frame past its flange authors that frame outward, and the
    offset between the two frames says which way that is. ``tool_axis_flipped``
    records whether the reading reversed the joint's own sign and
    ``tool_axis_orientation_source`` names the evidence used.

    The third term is the free roll about that axis. It is derivable only from
    geometry the end-effector link carries off that axis\\: an arm shipping a hand
    has an opposing pair of finger bodies and the roll follows from where they
    separate, while an arm ending in a bare flange has nothing that prefers one
    roll over another. Which case an asset is in is reported as ``roll_source``,
    and an arm in the second case gets `roll_degrees` folded in unchanged so a
    caller can settle it against a mounted tool.

    A starting posture is derived too, and it is not a convenience. The chain's
    own Jacobian is authored data, so the joint space can be searched for a
    well-conditioned posture with nothing loaded - which matters because one
    shipped arm's authored default pose is exactly singular, leaving a
    differential solver no conditioned direction to move in from it.

    The asset is composed on a throwaway in-memory stage, so this neither reads
    nor modifies the stage you have open and can run before anything is loaded.

    Nothing raises for a finding about the asset. An asset with no articulation
    root, no movable joint, or nothing anchoring it to the world is reported under
    ``blockers`` with ``spec`` set to None and every fact that could still be read
    alongside, the way
    :func:`~isaacsim.replicator.teleop.validate_arm_spec` returns every problem in
    a draft, so one pass names everything wrong rather than stopping at the first
    thing.

    The returned ``spec`` is a definition mapping
    :func:`~isaacsim.replicator.teleop.register_arm_spec` accepts, so derive,
    register, and load compose with no definition file written.

    Args:
        asset_path: Value to author as the definition's ``asset_path``. A URI, an
            absolute local path, or a path under the Isaac assets root such as
            ``/Isaac/Robots/<vendor>/<asset>.usd``. The definition-relative form
            needs a directory to resolve against, so pass `definition_path` to use
            it.
        name: Arm name, which the wrapper prim names are derived from. Defaults
            to the asset's file name, lowercased.
        ee_link_name: End-effector link to build the definition around. Resolved
            from the asset when omitted, as the link where the arm stops being
            serial.
        roll_degrees: Roll about the tool axis folded into the emitted Euler
            triple, for an asset whose roll is not derivable. Pass None to use
            the derived roll where there is one and no roll where there is not.
        solver: IK backend the definition selects.
        conditioned_home: Search the joint space for a well-conditioned starting
            posture and emit it as ``home_joint_positions``.
        home_seed: Seed for that search, so a derivation repeats exactly.
        definition_path: File to write the definition to. Pass None to derive
            without writing one.

    Returns:
        A report carrying ``spec``, the definition mapping, or None when
        ``blockers`` is non-empty; ``findings``, which pairs every blocker with
        the kind of gap it is; ``issues`` from the field validator run against it;
        the structural facts under ``articulation_roots``, ``root_link_name``,
        ``chain_links``, ``chain_joints``, ``off_chain_joints``, ``distal_links``,
        ``movable_joints``, and ``mount_link_name``; the frame under
        ``tool_axis``, ``tool_axis_label``, ``tool_axis_orientation_source``,
        ``tool_axis_flipped``, ``rotation_offset_degrees``,
        ``alignment_only_degrees``, ``roll_degrees``, ``roll_term``,
        ``roll_source``, and the ``round_trip_residual_degrees`` and
        ``alignment_error_degrees`` checks; the posture under
        ``conditioned_home``; the units under ``linear_unit_scale`` and
        ``meters_per_unit``; and the paths under ``asset_uri`` and
        ``definition_path``.

    Raises:
        ValueError: If `asset_path` is empty or resolves to nothing.
        RuntimeError: If the assets root cannot be resolved, or the asset resolves
            but cannot be opened as a USD layer or referenced. None of those are
            findings about the arm.

    Example:

    .. code-block:: python

        >>> import asyncio
        >>> from isaacsim.replicator.teleop import derive_arm_spec_async, register_arm_spec

        >>> report = asyncio.ensure_future(
        ...     derive_arm_spec_async("/Isaac/Robots/UniversalRobots/ur3e/ur3e.usd", name="ur3e_derived")
        ... )  # doctest: +NO_CHECK
        >>> register_arm_spec(report["spec"])  # doctest: +NO_CHECK
        'ur3e_derived'
    """
    started = time.perf_counter()
    authored = str(asset_path).strip()
    if not authored:
        raise ValueError("Arm 'asset_path' is empty")
    arm_name = str(name).strip().lower() if name else Path(authored).stem.lower()
    if not arm_name:
        raise ValueError(f"No arm name could be derived from asset_path '{authored}'; pass one as 'name'")

    base_dir = None if definition_path is None else Path(definition_path).expanduser().parent
    asset_uri = await resolve_arm_asset_path_async(authored, base_dir=base_dir)
    stage = _compose_asset_stage(asset_uri, root_path=_SURVEY_ROOT)

    survey = _survey_arm_asset(stage, _SURVEY_ROOT)
    report: dict[str, Any] = {
        "name": arm_name,
        "asset_path": authored,
        "asset_uri": asset_uri,
        "spec": None,
        "blockers": list(survey.pop("blockers")),
        "findings": list(survey.pop("findings")),
        "issues": [],
        "definition_path": None,
        "meters_per_unit": float(UsdGeom.GetStageMetersPerUnit(stage)),
        **survey,
    }
    chain, kinematics = _describe_chain(stage, survey, report["findings"], ee_link_name)
    report.update(chain)
    report["blockers"] = [finding["message"] for finding in report["findings"]]

    if report["blockers"] or kinematics is None:
        report["elapsed_seconds"] = time.perf_counter() - started
        return report

    # A roll the caller supplies overrides a derived one, because an arm whose
    # roll is a convention is exactly the arm a caller has to settle.
    applied_roll = float(roll_degrees) if roll_degrees is not None else float(chain["roll_degrees"] or 0.0)
    frame = _derive_rotation_offset(chain["tool_axis"], applied_roll)
    report.update(frame)
    report["roll_source"] = (
        "supplied by the caller"
        if roll_degrees is not None
        else (chain["roll_source"] if chain["roll_degrees"] is not None else "not derivable")
    )

    home: dict[str, Any] | None = None
    if conditioned_home:
        home = _search_conditioned_posture(kinematics, seed=home_seed)
        report["conditioned_home"] = home

    spec: dict[str, Any] = {
        "name": arm_name,
        "asset_path": authored,
        "root_xform_name": f"{arm_name}_root_xform",
        "arm_prim_name": arm_name,
        "end_effector": {
            "link_name": chain["ee_link_name"],
            "rotation_offset_degrees": list(frame["rotation_offset_degrees"]),
            "chain_joints": list(chain["chain_joints"]),
        },
        "ik": {"solver": str(solver)},
        "mount": {"link_name": chain["mount_link_name"]},
        "provenance": {
            "derived_from": authored,
            "derived_by": "derive_arm_spec_async",
            "end_effector.link_name": f"read from the asset, {chain['ee_link_source']}",
            "end_effector.chain_joints": "read from the joints between the root link and that link",
            "end_effector.rotation_offset_degrees": (
                f"derived alignment of the tool axis {chain['tool_axis_label']} onto target-local -Z, with a "
                f"{applied_roll:g} deg roll about it {report['roll_source']}"
            ),
            "end_effector.rotation_offset_degrees tool axis": (
                f"read off '{chain['chain_joints'][-1]}', whose sign is free, and pointed away from the arm by "
                f"{chain['tool_axis_orientation_source']}"
            ),
            "mount.link_name": "the last link reached through movable joints alone",
        },
    }
    # The articulation root is only worth naming when the asset puts it somewhere
    # a path can reach. An asset carrying it on the prim the reference lands on
    # has nothing under the arm prim to name, so the root is discovered instead.
    articulation_root = next((root for root in survey["articulation_roots"] if root != "."), None)
    if articulation_root is not None:
        spec["articulation_root_name"] = articulation_root
        spec["provenance"]["articulation_root_name"] = "read from the asset"
    if report["roll_source"] == "not derivable":
        spec["provenance"]["end_effector.rotation_offset_degrees roll"] = _UNDERIVABLE_ROLL_NOTE
    if home is not None:
        spec["home_joint_positions"] = dict(home["joint_positions"])
        spec["provenance"]["home_joint_positions"] = (
            f"searched on the authored chain, smallest singular value {home['manipulability']:.5f} against "
            f"{home['authored_default_manipulability']:.5f} at the asset's own default pose"
        )

    report["issues"] = validate_arm_spec(spec)
    report["spec"] = spec

    if definition_path is not None:
        resolved = Path(definition_path).expanduser()
        _write_definition(resolved, spec, authored)
        report["definition_path"] = str(resolved)

    report["elapsed_seconds"] = time.perf_counter() - started
    return report


def _write_definition(path: Path, spec: Mapping[str, Any], authored_asset_path: str) -> None:
    """Write a derived arm definition to a YAML file.

    Args:
        path: File to write.
        spec: Normalized definition mapping.
        authored_asset_path: Value to author as ``asset_path``, rewritten
            relative to the definition when it names a local file.
    """
    import yaml

    definition = to_yaml_types(spec)
    if not authored_asset_path.startswith("builtin://") and Path(authored_asset_path).is_absolute():
        definition["asset_path"] = _definition_relative_path(authored_asset_path, path)

    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as file_obj:
        file_obj.write(
            "# Arm definition derived from a USD asset.\n"
            "# Every value was read or derived from that asset except the roll about the tool axis,\n"
            "# which only geometry off that axis settles, and the starting posture, which was searched\n"
            "# for rather than chosen. 'provenance' records which is which.\n"
            "# Review it against measure_arm_frames_async before promoting it.\n\n"
        )
        yaml.safe_dump(definition, file_obj, sort_keys=False, default_flow_style=False)


def _read_simulated_tool_axis(context: Mapping[str, Any], side: str) -> np.ndarray | None:
    """Read one arm's tool axis off the articulation's own Jacobian.

    The last controlled joint's column carries that joint's world axis, so
    expressing it in the measured end-effector frame gives the tool axis by a path
    that shares nothing with the asset's authored joint frames. Two readings of
    one quantity is what makes either of them evidence.

    Args:
        context: Context returned by
            :func:`~isaacsim.replicator.teleop.setup_arm_controllers_async`.
        side: Controller side to read.

    Returns:
        Unit tool axis in the end-effector link's own frame, or None while the
        Jacobian cannot be read.
    """
    robot = context["robots"][side]
    indices = context["controller"].get_arm_dof_indices(side)
    if not indices or not robot.is_physics_tensor_entity_valid():
        return None
    try:
        jacobian = robot.get_jacobian_matrices().numpy()
    except (AssertionError, RuntimeError):
        return None
    # One 6-row block per link, with the root link absent on a fixed base.
    block = jacobian[0, context["ee_link_indices"][side] - 1]
    angular = block[3:, indices[-1]]
    axis = angular if float(np.linalg.norm(angular)) > 0.5 else block[:3, indices[-1]]
    _, orientations = context["ee_links"][side].get_world_poses()
    rotation = transform_utils.quaternion_to_rotation_matrix(
        np.asarray(orientations.numpy(), dtype=np.float64).reshape(-1, 4)[0], dtype=wp.float64, device="cpu"
    ).numpy()
    return _unit(rotation.T @ axis)


def _distal_links_on_stage(stage: Usd.Stage, arm_path: str, link_paths: Sequence[str], ee_link_index: int) -> list[str]:
    """List the links a loaded arm's end-effector link carries.

    Distal means further out in the kinematic tree, not deeper in the prim
    hierarchy: both shipped arms author every link as a sibling under the arm
    prim, so a hierarchy test finds nothing on either.

    Args:
        stage: Stage holding the loaded arm.
        arm_path: Prim path the links hang off.
        link_paths: Prim paths of every link, in articulation order.
        ee_link_index: Link index of the end-effector link.

    Returns:
        Link names distal to the end-effector link, in breadth-first order.
    """
    names = {str(path): str(Sdf.Path(path).name) for path in link_paths}
    adjacency: dict[str, list[str]] = {}
    root = stage.GetPrimAtPath(arm_path)
    if not root or not root.IsValid():
        return []
    for prim in Usd.PrimRange(root):
        if not prim.IsA(UsdPhysics.Joint):
            continue
        first, second = _joint_bodies(prim)
        if first not in names or second not in names:
            continue
        adjacency.setdefault(first, []).append(second)
        adjacency.setdefault(second, []).append(first)

    ee_path = str(link_paths[ee_link_index])
    root_path = str(link_paths[0])
    # Close the route back to the articulation root before walking outward, so
    # only the subtree the end-effector link carries is collected.
    queue: deque[tuple[str, list[str]]] = deque([(root_path, [root_path])])
    visited = {ee_path}
    while queue:
        current, trail = queue.popleft()
        if current == ee_path:
            visited.update(trail)
            break
        for neighbor in adjacency.get(current, ()):
            if neighbor not in trail:
                queue.append((neighbor, [*trail, neighbor]))

    distal: list[str] = []
    outward = deque([ee_path])
    while outward:
        for neighbor in adjacency.get(outward.popleft(), ()):
            if neighbor in visited:
                continue
            visited.add(neighbor)
            distal.append(names[neighbor])
            outward.append(neighbor)
    return distal


def _read_authored_joint_limits(articulation_path: str, joint_names: Sequence[str]) -> dict[str, tuple[float, float]]:
    """Read the limits authored on an arm's chain joints, in PhysX's own units.

    A revolute joint's limits are authored in degrees and enforced in radians, so
    the conversion is part of the reading rather than applied by the caller.

    Args:
        articulation_path: Prim path of the articulation root.
        joint_names: Chain joint names to read.

    Returns:
        Lower and upper authored limit per joint name, omitting a joint whose
        limits are unset.
    """
    stage = stage_utils.get_current_stage()
    wanted = set(joint_names)
    limits: dict[str, tuple[float, float]] = {}
    root = stage.GetPrimAtPath(str(Sdf.Path(articulation_path).GetParentPath()))
    for prim in Usd.PrimRange(root if root and root.IsValid() else stage.GetPrimAtPath(articulation_path)):
        if prim.GetName() not in wanted:
            continue
        for joint_type, is_angular in (
            (UsdPhysics.RevoluteJoint, True),
            (UsdPhysics.PrismaticJoint, False),
        ):
            if not prim.IsA(joint_type):
                continue
            joint = joint_type(prim)
            lower, upper = (
                joint.GetLowerLimitAttr().Get(),
                joint.GetUpperLimitAttr().Get(),
            )
            if lower is None or upper is None:
                continue
            scale = math.pi / 180.0 if is_angular else 1.0
            limits[prim.GetName()] = (float(lower) * scale, float(upper) * scale)
    return limits


def _read_joint_unit_scales(articulation_path: str, joint_names: Sequence[str]) -> dict[str, float]:
    """Read the factor converting each joint's authored drive target into PhysX units.

    A joint map's ``target_range`` is authored in the units USD drives use, which
    are degrees for a revolute joint and stage linear units for a prismatic one,
    while PhysX reports a revolute DOF in radians. Comparing a commanded range
    against a measured travel is only a comparison once both are in one unit.

    Args:
        articulation_path: Prim path of the articulation root.
        joint_names: Joint names to read.

    Returns:
        Scale per joint name, omitting a name that is neither a revolute nor a
        prismatic joint under the articulation.
    """
    stage = stage_utils.get_current_stage()
    wanted = set(joint_names)
    scales: dict[str, float] = {}
    root = stage.GetPrimAtPath(str(Sdf.Path(articulation_path).GetParentPath()))
    for prim in Usd.PrimRange(root if root and root.IsValid() else stage.GetPrimAtPath(articulation_path)):
        if prim.GetName() not in wanted:
            continue
        if prim.IsA(UsdPhysics.RevoluteJoint):
            scales[prim.GetName()] = math.pi / 180.0
        elif prim.IsA(UsdPhysics.PrismaticJoint):
            scales[prim.GetName()] = 1.0
    return scales


async def measure_arm_frames_async(
    context: Mapping[str, Any],
    *,
    workspace_samples: int = _DEFAULT_WORKSPACE_SAMPLES,
    workspace_seed: int = 0,
    home_seed: int = 0,
    probe_distance: float = _DEFAULT_PROBE_DISTANCE,
    probe_directions: Sequence[Sequence[float]] = _DEFAULT_PROBE_DIRECTIONS,
    settle_steps: int = _DEFAULT_SETTLE_STEPS,
) -> dict[str, dict[str, Any]]:
    r"""Measure what a loaded arm's frames, posture, and tracking do.

    Three things a definition needs are decided by what PhysX makes of the asset
    rather than by anything authored in it, so they are measured here rather than
    derived\\: whether the tool axis the asset's joint frames imply is the one the
    simulated Jacobian points along, whether the declared starting posture is
    conditioned enough for a differential solver to move from, and how closely the
    arm actually holds a commanded pose.

    Nothing is re-measured that the arm layer already measures. The workspace
    envelope comes from
    :func:`~isaacsim.replicator.teleop.measure_arm_workspace`, the posture
    conditioning from
    :func:`~isaacsim.replicator.teleop.measure_arm_manipulability`, and the
    envelope's own staleness from
    :func:`~isaacsim.replicator.teleop.measure_envelope_base_drift`.

    Each measurement is reported beside an independently obtained value for the
    same quantity and the disagreement between them. The tool axis from the
    asset's authored joint frames is reported against the one the simulated
    Jacobian points along; the smallest singular value from the authored chain
    against the one from the articulation's own Jacobian; the measured reach
    against the bound the chain's own link lengths impose; and each probe's
    commanded displacement against the one the tool travelled.

    The arm is returned to the posture it started at between probes and left
    there, so the probes stay independent of each other and a caller measuring
    again starts where this began.

    Args:
        context: Context returned by
            :func:`~isaacsim.replicator.teleop.setup_arm_controllers_async`.
        workspace_samples: Joint configurations sampled for the envelope.
        workspace_seed: Seed for the envelope sampler.
        home_seed: Seed for the conditioned-posture search.
        probe_distance: Displacement each tracking probe commands, in metres.
        probe_directions: World directions the probes are taken along. Tracking
            error is direction-dependent, spanning a factor of two across the six
            signed world axes on one shipped arm and nearly ten on the other, so
            one direction reports one sample of a spread rather than the arm's
            accuracy.
        settle_steps: Frames the arm is settled for after being returned to its
            starting posture between probes.

    Returns:
        Measurements per side. Each carries the frame under ``tool_axis``,
        ``tool_axis_source``, ``tool_axis_orientation_source``,
        ``simulated_tool_axis``,
        ``tool_axis_disagreement_degrees``, ``rotation_offset_degrees``,
        ``derived_rotation_offset_degrees``, ``alignment_error_degrees``,
        ``offset_disagreement_degrees``, ``roll_degrees``,
        ``declared_roll_degrees``, ``roll_correction_degrees``, and
        ``roll_source``; the posture under ``manipulability``,
        ``chain_manipulability``, ``manipulability_disagreement``,
        ``authored_default_manipulability``, ``declared_home_joint_positions``,
        and ``conditioned_home``; the workspace under ``envelope``,
        ``chain_length_bound``, ``reach_headroom``, and ``base_drift``; and the
        tracking under ``probes``, ``worst_position_error``,
        ``best_position_error``, and ``probe_statuses``.

    Raises:
        RuntimeError: If the timeline is not playing, since the simulated
            Jacobian and every tracking probe need it, or if an arm's chain
            cannot be built.

    Example:

    .. code-block:: python

        >>> import asyncio
        >>> from isaacsim.replicator.teleop import measure_arm_frames_async

        >>> measured = asyncio.ensure_future(measure_arm_frames_async(context))  # doctest: +NO_CHECK
        >>> measured["right"]["tool_axis_disagreement_degrees"]  # doctest: +NO_CHECK
        7e-06
    """
    if not app_utils.is_playing():
        raise RuntimeError(
            "Arm measurement reads the simulated Jacobian and commands tracking probes, so the timeline has "
            "to be playing"
        )

    measured: dict[str, dict[str, Any]] = {}
    for side in context["active_sides"]:
        measured[side] = _measure_side_frames(
            context,
            side,
            workspace_samples=workspace_samples,
            workspace_seed=workspace_seed,
            home_seed=home_seed,
        )
    for side in context["active_sides"]:
        measured[side].update(
            await _probe_tracking_async(
                context,
                side,
                distance=float(probe_distance),
                directions=probe_directions,
                settle_steps=int(settle_steps),
            )
        )
    return measured


def _measure_side_frames(
    context: Mapping[str, Any],
    side: str,
    *,
    workspace_samples: int,
    workspace_seed: int,
    home_seed: int,
) -> dict[str, Any]:
    """Measure one arm's frames, conditioning, and envelope, with nothing commanded.

    Args:
        context: Context returned by
            :func:`~isaacsim.replicator.teleop.setup_arm_controllers_async`.
        side: Controller side to measure.
        workspace_samples: Joint configurations sampled for the envelope.
        workspace_seed: Seed for the envelope sampler.
        home_seed: Seed for the conditioned-posture search.

    Returns:
        The measurements that need no commanded motion.

    Raises:
        RuntimeError: If the arm's chain cannot be built.
    """
    started = time.perf_counter()
    spec = context["specs"][side]
    validation = context["validation"][side]
    robot = context["robots"][side]
    ee_link_name = spec["end_effector"]["link_name"]
    declared_offset = tuple(float(value) for value in spec["end_effector"]["rotation_offset_degrees"])

    kinematics = build_arm_kinematics(validation.articulation_path, ee_link_name)
    positions = robot.get_dof_positions().numpy().reshape(-1)
    indices = context["controller"].get_arm_dof_indices(side)
    current = np.asarray(positions[indices], dtype=np.float64)

    stage = stage_utils.get_current_stage()
    link_paths = [str(path) for path in robot.link_paths[0]]
    arm_path = str(Sdf.Path(link_paths[context["ee_link_indices"][side]]).GetParentPath())

    # Oriented against the arm's own tool frames, exactly as the derivation
    # orients it, so a declared offset and a measured one stay comparable term by
    # term rather than differing by the half turn the joint's sign is free in.
    tool_axis, outward = _orient_tool_axis_outward(
        stage,
        arm_path,
        ee_link_name,
        (spec.get("mount") or {}).get("link_name"),
        _tool_axis_from_chain(kinematics, current),
    )
    simulated_axis = _read_simulated_tool_axis(context, side)
    # The Jacobian reads the same joint, so its sign is free in the same way.
    # Both readings are expressed in the orientation the derivation settled on,
    # which is what makes them one quantity measured twice.
    if simulated_axis is not None and outward["tool_axis_flipped"]:
        simulated_axis = -simulated_axis
    _, label, deviation = _principal_axis(tool_axis)

    distal = _distal_links_on_stage(stage, arm_path, link_paths, context["ee_link_indices"][side])
    lateral = _measure_lateral_geometry(stage, arm_path, ee_link_name, distal, tool_axis)

    declared_matrix = _rotation_offset_matrix(declared_offset)
    declared_roll = _roll_from_offset(tool_axis, declared_matrix)
    derived_roll = lateral["roll_degrees"] if lateral["roll_degrees"] is not None else declared_roll
    derived = _derive_rotation_offset(tool_axis, derived_roll)

    manipulability = float(measure_arm_manipulability(context)[side])
    chain_manipulability = float(kinematics.compute_manipulability(current[None, :])[0])
    conditioned = _search_conditioned_posture(kinematics, seed=home_seed)

    # The envelope the arm was configured with describes this arm at this base
    # pose already, so it is read rather than taken again. A context configured
    # without one falls back to measuring, which costs milliseconds.
    envelope = (context.get("workspace") or {}).get(side)
    envelope_source = "measured at configure time"
    envelope_issue: str | None = None
    if envelope is None:
        envelope_source = "measured here"
        try:
            envelope = measure_arm_workspace(
                {**context, "active_sides": (side,)},
                samples=int(workspace_samples),
                seed=int(workspace_seed),
            )[side]
        except (RuntimeError, ValueError) as exc:
            envelope_source = "unavailable"
            envelope_issue = str(exc)

    bound = _chain_length_bound(kinematics)
    base_position, base_rotation = _read_base_frame(robot)
    # The authored chain's prediction and the simulated body's own pose are two
    # statements of where the end effector is. Both are carried rather than only
    # their difference, because a residual alone cannot say which reading moved.
    predicted = base_rotation @ kinematics.compute_poses(current[None, :])[0][0] + base_position
    measured_position = np.asarray(context["ee_links"][side].get_world_poses()[0].numpy(), dtype=np.float64).reshape(
        -1, 3
    )[0]
    return {
        "arm": context["assignments"][side],
        "side": side,
        "ee_link_name": ee_link_name,
        "articulation_path": validation.articulation_path,
        "chain_joints": list(validation.arm_dof_names),
        "tool_axis": [float(value) for value in tool_axis],
        "tool_axis_label": label,
        "tool_axis_deviation_degrees": deviation,
        "tool_axis_source": "the authored chain's last movable joint",
        **outward,
        "simulated_tool_axis": (None if simulated_axis is None else [float(v) for v in simulated_axis]),
        "tool_axis_disagreement_degrees": (
            float("nan")
            if simulated_axis is None
            else float(
                math.degrees(math.acos(float(np.clip(abs(float(np.dot(tool_axis, simulated_axis))), -1.0, 1.0))))
            )
        ),
        "rotation_offset_degrees": list(declared_offset),
        "derived_rotation_offset_degrees": list(derived["rotation_offset_degrees"]),
        "alignment_only_degrees": list(derived["alignment_only_degrees"]),
        "roll_term": derived["roll_term"],
        "alignment_error_degrees": float(
            math.degrees(
                math.acos(
                    float(
                        np.clip(
                            float(
                                np.dot(
                                    _unit(declared_matrix @ tool_axis),
                                    OXR_FORWARD_AXIS,
                                )
                            ),
                            -1.0,
                            1.0,
                        )
                    )
                )
            )
        ),
        "offset_disagreement_degrees": _rotation_angle_degrees(
            declared_matrix, _rotation_offset_matrix(derived["rotation_offset_degrees"])
        ),
        "roll_degrees": lateral["roll_degrees"],
        "declared_roll_degrees": declared_roll,
        "roll_correction_degrees": (
            None if lateral["roll_degrees"] is None else _fold_roll_degrees(lateral["roll_degrees"] - declared_roll)
        ),
        "roll_source": lateral["roll_source"],
        "envelope_source": envelope_source,
        "lateral_axis": lateral["lateral_axis"],
        "lateral_pair": lateral["lateral_pair"],
        "lateral_separation": lateral["lateral_separation"],
        "distal_links": lateral["distal_links"],
        "manipulability": manipulability,
        "chain_manipulability": chain_manipulability,
        "manipulability_disagreement": abs(manipulability - chain_manipulability),
        "authored_default_manipulability": conditioned["authored_default_manipulability"],
        "declared_home_joint_positions": dict(context["home_joint_positions"].get(side, {})),
        "conditioned_home": conditioned,
        "envelope": envelope,
        "envelope_issue": envelope_issue,
        "fk_predicted_position": [float(value) for value in predicted],
        "fk_measured_position": [float(value) for value in measured_position],
        "fk_residual": float(np.linalg.norm(predicted - measured_position)),
        "chain_length_bound": bound,
        "reach_headroom": (None if envelope is None else bound - float(envelope["reach_max"])),
        "base_position": [float(value) for value in base_position],
        "base_drift": (None if envelope is None else measure_envelope_base_drift(envelope, base_position)),
        "elapsed_seconds": time.perf_counter() - started,
    }


async def _probe_tracking_async(
    context: Mapping[str, Any],
    side: str,
    *,
    distance: float,
    directions: Sequence[Sequence[float]],
    settle_steps: int,
) -> dict[str, Any]:
    """Command one arm a fixed displacement along each direction and read the result.

    The commanded displacement and the one the tool travelled are two statements
    of the same move, and comparing them as vectors rather than as distances is
    what separates an arm that tracked short from one that tracked somewhere else.

    Args:
        context: Context returned by
            :func:`~isaacsim.replicator.teleop.setup_arm_controllers_async`.
        side: Controller side to probe.
        distance: Displacement each probe commands.
        directions: World directions the probes are taken along.
        settle_steps: Frames the arm is settled for after returning to its starting posture.

    Returns:
        One entry per probe under ``probes``, with the worst and best position
        error over them and the verdicts they produced.
    """
    robot = context["robots"][side]
    dof_names = list(robot.dof_names or [])
    dof_positions = np.asarray(robot.get_dof_positions().numpy(), dtype=np.float64).reshape(-1)
    if len(dof_names) != len(dof_positions):
        raise RuntimeError(
            f"Could not snapshot '{side}' arm joint state: articulation exposes {len(dof_names)} DOF names "
            f"but returned {len(dof_positions)} positions."
        )
    starting_joint_positions = dict(zip(dof_names, dof_positions.tolist()))
    articulation_path = context["validation"][side].articulation_path
    stopped_joint_velocities = np.zeros((1, len(dof_names)), dtype=np.float32)

    async def restore_starting_joint_positions() -> None:
        _apply_home_joint_positions(articulation_path, starting_joint_positions)
        robot.set_dof_velocities(stopped_joint_velocities)
        for _ in range(max(0, int(settle_steps))):
            await app_utils.update_app_async(steps=1)
        _apply_home_joint_positions(articulation_path, starting_joint_positions)
        robot.set_dof_velocities(stopped_joint_velocities)

    held_targets = _read_end_effector_poses(context)
    probes: list[dict[str, Any]] = []
    try:
        for direction in directions:
            await restore_starting_joint_positions()
            start_position, start_orientation = _read_end_effector_poses(context)[side]
            offset = float(distance) * _unit(direction)
            target = (
                tuple(float(value) for value in np.asarray(start_position, dtype=np.float64) + offset),
                start_orientation,
            )
            report = await move_arms_to_targets_async(context, {**held_targets, side: target})
            arm_report = report["arms"][side]
            end_position, _ = _read_end_effector_poses(context)[side]
            travelled = np.asarray(end_position, dtype=np.float64) - np.asarray(start_position, dtype=np.float64)
            probes.append(
                {
                    "direction": [float(value) for value in _unit(direction)],
                    "status": arm_report["status"],
                    "commanded_distance": float(arm_report["commanded_distance"]),
                    "travelled_distance": float(np.linalg.norm(travelled)),
                    "displacement_disagreement": float(np.linalg.norm(travelled - offset)),
                    "position_error": float(arm_report["position_error"]),
                    "orientation_error": float(arm_report["orientation_error"]),
                    "min_singular_value": float(arm_report["diagnostics"]["min_singular_value"]),
                }
            )
    finally:
        await restore_starting_joint_positions()

    return {
        "probes": probes,
        "probe_distance": float(distance),
        "probe_statuses": sorted({probe["status"] for probe in probes}),
        "worst_position_error": max((probe["position_error"] for probe in probes), default=float("nan")),
        "best_position_error": min((probe["position_error"] for probe in probes), default=float("nan")),
        "worst_displacement_disagreement": max(
            (probe["displacement_disagreement"] for probe in probes),
            default=float("nan"),
        ),
    }


def _gate_definition(context: Mapping[str, Any], side: str) -> dict[str, Any]:
    """Check that the definition is valid and that every joint it names resolved to a DOF.

    The joints a definition names and the DOFs the loaded articulation exposes
    are two independent statements of what this arm can be driven through, and the
    arm is drivable only where they agree. A definition naming a joint the asset
    does not have resolves to nothing, and an arm configured against it drives a
    shorter chain than it declares.
    """
    spec = context["specs"][side]
    validation = context["validation"][side]
    issues = validate_arm_spec(spec)

    dof_names = list(validation.dof_names)
    declared = list(spec["end_effector"].get("chain_joints") or validation.arm_dof_names)
    resolved = [name for name in declared if name in dof_names]
    unresolved = [name for name in declared if name not in dof_names]

    declared_home = list(spec.get("home_joint_positions") or {})
    unresolved_home = [name for name in declared_home if name not in dof_names]
    if unresolved:
        issues.append(
            f"end_effector.chain_joints names {unresolved}, which are not articulation DOFs; the loaded "
            f"articulation exposes {dof_names}"
        )
    if unresolved_home:
        issues.append(f"home_joint_positions names {unresolved_home}, which are not articulation DOFs")
    if not resolved:
        issues.append("no joint the definition names resolved to a DOF on the loaded articulation")

    return {
        "arm": context["assignments"][side],
        "ee_link_name": spec["end_effector"]["link_name"],
        "declared_chain_joints": declared,
        "resolved_chain_joints": resolved,
        "unresolved_chain_joints": unresolved,
        "declared_joint_count": len(declared),
        "resolved_joint_count": len(resolved),
        "joint_count_disagreement": len(declared) - len(resolved),
        "declared_home_joints": declared_home,
        "unresolved_home_joints": unresolved_home,
        "dof_names": dof_names,
        "issues": issues,
        "passed": not issues,
    }


def _gate_fixed_base(context: Mapping[str, Any], side: str) -> dict[str, Any]:
    """Check that the articulation has the fixed base Jacobian-based IK requires.

    A fixed-base articulation's Jacobian carries one column per DOF; a floating
    base prepends six root columns and shifts every link row. The column count and
    the DOF count are therefore two independent statements of the same thing, and
    their difference is either zero or exactly six - there is no near miss.

    The USD evidence is reported beside the simulated reading rather than in place
    of it. A world-anchoring joint is how a fixed base is authored, but whether
    PhysX honours it depends on where the articulation root sits, so the authored
    side is evidence and the Jacobian is the answer.
    """
    robot = context["robots"][side]
    validation = context["validation"][side]
    result: dict[str, Any] = {
        "articulation_path": validation.articulation_path,
        "num_dofs": int(validation.num_dofs),
        "usd_says_fixed": bool(validation.is_fixed_base),
    }
    if not robot.is_physics_tensor_entity_valid():
        return {
            **result,
            "checked": False,
            "reason": "the physics tensor entity is invalid, so the Jacobian layout cannot be read",
            "passed": False,
        }
    try:
        columns = int(robot.get_jacobian_matrices().numpy().shape[-1])
    except (AssertionError, RuntimeError) as exc:
        return {**result, "checked": False, "reason": str(exc), "passed": False}

    disagreement = columns - int(robot.num_dofs)
    return {
        **result,
        "checked": True,
        "jacobian_columns": columns,
        "column_disagreement": disagreement,
        "simulation_says_fixed": disagreement == 0,
        "finding": (
            None
            if disagreement == 0
            else (
                f"the Jacobian carries {disagreement} columns more than the articulation has DOFs, which is "
                "the six root columns of a floating base; anchor the arm with a joint leaving one side unset "
                "and put the articulation root where PhysX sees it"
            )
        ),
        "passed": disagreement == 0,
    }


def _gate_dof_partition(context: Mapping[str, Any], side: str) -> dict[str, Any]:
    """Check that the joints IK writes to are exactly the root-to-end-effector chain.

    The chain walked over the USD joint graph and the DOF indices resolved by name
    against the articulation's own DOF list are two independent statements of the
    partition, arrived at from the asset and from the simulation. They agree only
    when the definition, the asset, and PhysX all describe the same arm.

    The off-chain DOFs are named rather than counted. PhysX orders DOFs by
    kinematic depth, so an arm sharing its articulation with a gripper can have
    the gripper's joints interleaved with its own, and a partition taken as a
    positional prefix would drive a finger.

    An arm carrying its own hand shares one articulation between IK and a grasp
    controller, so the hand's joints are checked to be off the chain here. A
    finger joint that reached the chain would be written by both controllers
    every frame, and the resulting fight is visible only as an end effector that
    tracks badly for no reason IK can report.
    """
    validation = context["validation"][side]
    controller = context["controller"]
    dof_names = list(validation.dof_names)
    walked = list(controller.compute_arm_dof_names(side) or [])
    indices = list(controller.get_arm_dof_indices(side))
    from_indices = [dof_names[index] for index in indices if 0 <= index < len(dof_names)]
    off_chain = [name for index, name in enumerate(dof_names) if index not in set(indices)]
    grasp_names = list(context.get("grasp_dof_names", {}).get(side, ()))
    grasp_indices = list(context.get("grasp_dof_indices", {}).get(side, ()))
    shared = sorted(set(indices) & set(grasp_indices))

    issues: list[str] = []
    if walked != from_indices:
        issues.append(
            f"the chain walked over the joint graph is {walked}, but the DOF indices IK writes to name "
            f"{from_indices}"
        )
    if not indices:
        issues.append("no DOF index resolved from the root-to-end-effector chain, so IK drives nothing")
    claimed_twice = sorted(set(grasp_names) & set(from_indices))
    if claimed_twice or shared:
        issues.append(f"IK and the grasp controller both claim {claimed_twice or shared}")
    return {
        "chain_from_joint_graph": walked,
        "chain_from_dof_indices": from_indices,
        "arm_dof_indices": indices,
        "off_chain_dof_names": off_chain,
        "grasp_dof_names": grasp_names,
        "grasp_dof_indices": grasp_indices,
        "shared_dof_indices": shared,
        "num_dofs": int(validation.num_dofs),
        "chain_joint_count": len(from_indices),
        "joint_count_disagreement": len(walked) - len(from_indices),
        "indices_are_a_prefix": indices == list(range(len(indices))),
        "issues": issues,
        "passed": not issues,
    }


async def _gate_hand_actuates(
    context: Mapping[str, Any],
    side: str,
    settle_steps: int,
    travel_tolerance: float,
    motion_threshold: float,
) -> dict[str, Any]:
    r"""Check that a commanded grasp moves an integrated hand's joints as far as its map and limits predict.

    The travel a hand's joint map asks for and the travel its asset's authored
    limits allow are two independent statements about the same stroke, and the
    measured travel is a third. The predicted travel is the commanded range
    clipped to the authored span, because a map asking for more than the joint
    has cannot get it and a joint asked for less does not volunteer the rest.
    Their disagreement separates the failures a single number hides\\: a map
    naming joints the articulation never exposes moves nothing, a map geared into
    a fraction of the authored span moves a fraction of it, and a drive too soft
    to reach its target falls short of both by the standing error.

    The joints are returned to the open pose and the return error is reported, so
    a hand that reaches its closed pose but cannot get back is a named failure
    rather than a posture the next gate inherits.

    Whether the stroke closes on an object is not settled here. That is the Prove
    stage, and :func:`~isaacsim.replicator.teleop.verify_grasp_held` is the
    predicate for it.
    """
    spec = context["specs"][side]
    if spec.get("grasp_controller") is None:
        return {
            "checked": False,
            "grasp_dof_names": [],
            "reason": "this arm declares no hand of its own, so there is no grasp to command",
            "passed": True,
        }

    robot = context["robots"][side]
    names = list(context["grasp_dof_names"].get(side, ()))
    if not robot.is_physics_tensor_entity_valid():
        return {
            "checked": False,
            "grasp_dof_names": names,
            "reason": "the physics tensor entity is invalid, so the commanded joints cannot be read",
            "passed": False,
        }

    config, errors = load_grasp_config(spec["grasp_controller"]["config_path"])
    if config is None:
        return {
            "checked": False,
            "grasp_dof_names": names,
            "reason": f"the grasp joint map could not be loaded: {errors}",
            "passed": False,
        }

    articulation_path = context["validation"][side].articulation_path
    indices = list(context["grasp_dof_indices"].get(side, ()))
    scales = _read_joint_unit_scales(articulation_path, names)
    authored = _read_authored_joint_limits(articulation_path, names)
    commanded = {mapping.name: mapping.target_range for mapping in config.joints}

    await set_arm_grasp_async(context, False, settle_steps=settle_steps)
    opened = _read_grasp_dof_positions(robot, indices)
    await set_arm_grasp_async(context, True, settle_steps=settle_steps)
    closed = _read_grasp_dof_positions(robot, indices)
    await set_arm_grasp_async(context, False, settle_steps=settle_steps)
    reopened = _read_grasp_dof_positions(robot, indices)

    joints: dict[str, Any] = {}
    for position, name in enumerate(names):
        scale = scales.get(name, 1.0)
        target_range = commanded.get(name, (0.0, 0.0))
        commanded_range = abs(float(target_range[1]) - float(target_range[0])) * scale
        limit_span = abs(authored[name][1] - authored[name][0]) if name in authored else float(commanded_range)
        predicted = min(commanded_range, limit_span)
        travel = abs(float(closed[position]) - float(opened[position]))
        joints[name] = {
            "commanded_range": commanded_range,
            "authored_limit_span": limit_span,
            "predicted_travel": predicted,
            "measured_travel": travel,
            "travel_disagreement": travel - predicted,
            "return_error": abs(float(reopened[position]) - float(opened[position])),
            "limits_read": name in authored,
            "actuated": travel >= motion_threshold,
        }

    predicted_travel = sum(entry["predicted_travel"] for entry in joints.values())
    measured_travel = sum(entry["measured_travel"] for entry in joints.values())
    disagreement = abs(measured_travel - predicted_travel)
    largest = max(measured_travel, predicted_travel)
    relative_disagreement = disagreement / largest if largest > 1e-12 else 0.0
    return_error = max((entry["return_error"] for entry in joints.values()), default=0.0)

    issues: list[str] = []
    if not joints:
        issues.append(
            "no joint the grasp joint map names is a DOF on this articulation, so the commanded grasp reached nothing"
        )
    unmoved = [name for name, entry in joints.items() if not entry["actuated"]]
    if unmoved:
        issues.append(f"a commanded grasp moved {unmoved} by less than {motion_threshold}")
    if joints and relative_disagreement > travel_tolerance:
        issues.append(
            f"the hand travelled {measured_travel:.6f} where its joint map and authored limits predict "
            f"{predicted_travel:.6f}, a relative disagreement of {relative_disagreement:.3f}"
        )
    if joints and return_error > travel_tolerance * max(largest, motion_threshold):
        issues.append(f"the hand did not return to its open pose, leaving {return_error:.6f} standing")
    return {
        "checked": True,
        "joints": joints,
        "grasp_dof_names": names,
        "predicted_travel": predicted_travel,
        "measured_travel": measured_travel,
        "travel_disagreement": disagreement,
        "relative_travel_disagreement": relative_disagreement,
        "return_error": return_error,
        "settle_steps": int(settle_steps),
        "issues": issues,
        "passed": not issues,
    }


def _read_grasp_dof_positions(robot: Any, indices: Sequence[int]) -> list[float]:
    """Read a subset of one articulation's DOF positions."""
    positions = robot.get_dof_positions().numpy().reshape(-1)
    return [float(positions[index]) for index in indices]


def _is_unbounded_limit(value: float) -> bool:
    """State whether a joint limit says "unbounded" rather than naming a bound.

    A continuous joint carries an infinity in USD and PhysX's own float ceiling
    once loaded. Both mean the joint does not stop, so both have to be
    recognized as the same reading rather than compared as numbers.

    Args:
        value: Limit to classify, in PhysX's own units.

    Returns:
        True when the limit states that the joint is unbounded.
    """
    return not math.isfinite(value) or abs(value) >= _UNBOUNDED_LIMIT_MAGNITUDE


def _gate_joint_limits(context: Mapping[str, Any], side: str, tolerance: float) -> dict[str, Any]:
    r"""Check that the limits PhysX enforces are the ones the asset authored.

    A revolute joint's limits are authored in degrees and enforced in radians, so
    the authored value converted and the enforced value are two readings of the
    same bound by paths that share no unit convention. An asset that authored
    radians into a degrees field reads a factor of 57 apart here, and every
    downstream reading taken from the joint space - the envelope, the conditioned
    posture, the joints-at-limit diagnostic - is measured over the wrong range
    while looking entirely plausible.

    A continuous joint is the one case where the two readings are the same
    statement in different representations\\: USD authors an infinity and PhysX
    enforces its float ceiling. Those bounds are compared as boundedness rather
    than as numbers, because an unbounded joint has no unit and so cannot carry
    a unit error. Requiring the two sides to agree on *which* bounds are
    unbounded still catches a limit that went missing between authoring and
    loading.
    """
    validation = context["validation"][side]
    robot = context["robots"][side]
    chain = list(validation.arm_dof_names)
    if not robot.is_physics_tensor_entity_valid():
        return {
            "checked": False,
            "reason": "the physics tensor entity is invalid, so the enforced limits cannot be read",
            "passed": False,
        }

    authored = _read_authored_joint_limits(validation.articulation_path, chain)
    lower, upper = (array.numpy().reshape(-1) for array in robot.get_dof_limits())
    dof_names = list(validation.dof_names)

    compared: list[dict[str, Any]] = []
    unreadable: list[str] = []
    mismatched: list[str] = []
    unbounded_joints: list[str] = []
    for name in chain:
        if name not in authored or name not in dof_names:
            unreadable.append(name)
            continue
        index = dof_names.index(name)
        enforced = (float(lower[index]), float(upper[index]))
        authored_pair = authored[name]
        bounded: list[bool] = []
        disagreements: list[float] = []
        for authored_bound, enforced_bound in zip(authored_pair, enforced):
            authored_unbounded = _is_unbounded_limit(authored_bound)
            bounded.append(not authored_unbounded)
            if authored_unbounded != _is_unbounded_limit(enforced_bound):
                # One side names a bound and the other does not, so subtracting
                # them would report a distance rather than the disagreement.
                mismatched.append(name)
            elif not authored_unbounded:
                disagreements.append(abs(enforced_bound - authored_bound))
        unbounded = not any(bounded)
        if unbounded:
            unbounded_joints.append(name)
        compared.append(
            {
                "joint": name,
                "authored": authored_pair,
                "enforced": enforced,
                "disagreement": max(disagreements, default=0.0),
                "unbounded": unbounded,
                # A joint that does not stop has no range to report.
                "range": float("inf") if unbounded else enforced[1] - enforced[0],
            }
        )

    worst = max((entry["disagreement"] for entry in compared), default=0.0)
    # The widest *bounded* limit. PhysX's float ceiling would otherwise scale
    # every real disagreement to nothing on an arm with a continuous joint.
    bounds = [abs(value) for entry in compared for value in entry["enforced"] if not _is_unbounded_limit(value)]
    relative = worst / max(max(bounds, default=1.0), 1e-9)
    passed = bool(not unreadable and not mismatched and math.isfinite(relative) and relative <= tolerance)
    if mismatched:
        finding = (
            "the asset and PhysX disagree about which joints stop, so a bound went missing or appeared "
            f"between authoring and loading: {sorted(set(mismatched))}"
        )
    elif not passed and not unreadable:
        finding = (
            "the authored limits and the ones PhysX enforces disagree by more than rounding, which is "
            "what an asset authoring radians into a degrees limit attribute reads as"
        )
    else:
        finding = None
    return {
        "checked": True,
        "joints": compared,
        "unreadable_joints": unreadable,
        "unbounded_joints": unbounded_joints,
        "mismatched_boundedness_joints": sorted(set(mismatched)),
        "max_disagreement": worst,
        "relative_disagreement": relative,
        "tolerance": float(tolerance),
        "finding": finding,
        "passed": passed,
    }


def _gate_forward_kinematics(measured: Mapping[str, Any], tolerance: float) -> dict[str, Any]:
    """Check that the asset's authored chain places the end effector where physics does.

    The position the authored chain predicts and the position the simulated body
    reports are two statements of where one link is, arrived at from the asset
    and from the simulation. Both are reported with the distance between them,
    because a residual on its own cannot say which of the two readings moved.

    The envelope, the conditioned posture, and the tool axis are all read off the
    authored chain, so a chain that does not describe the simulated arm makes
    every one of them self-consistent and wrong. A scaled link is the usual cause.
    """
    residual = float(measured["fk_residual"])
    envelope = measured.get("envelope")
    return {
        "checked": True,
        "predicted_position": list(measured["fk_predicted_position"]),
        "measured_position": list(measured["fk_measured_position"]),
        "residual": residual,
        "envelope_residual": (None if envelope is None else float(envelope["fk_residual"])),
        "tolerance": float(tolerance),
        "chain_joints": list(measured["chain_joints"]),
        "passed": bool(not _is_diverged(residual) and residual <= tolerance),
    }


def _gate_tool_frame(measured: Mapping[str, Any], axis_tolerance: float, offset_tolerance: float) -> dict[str, Any]:
    """Check that the definition's rotation offset is the one this arm's frame calls for.

    Two pairs run through this gate. The tool axis read from the asset's authored
    joint frames is reported against the one the simulated Jacobian points along,
    which is what catches a definition built on the wrong end-effector link. The
    rotation the definition declares is reported against the one the measured axis
    and roll compose to, which is what catches a quarter turn in the offset.

    The roll is separated from the alignment rather than folded in, because only
    the alignment is a fact about the arm. An end-effector link carrying no
    geometry off its own tool axis leaves the roll a convention, and a gate that
    demanded a particular value would be asserting a standard the asset says
    nothing about.
    """
    axis_disagreement = float(measured["tool_axis_disagreement_degrees"])
    offset_disagreement = float(measured["offset_disagreement_degrees"])
    roll_derived = measured["roll_degrees"] is not None
    correction = measured["roll_correction_degrees"]
    return {
        "tool_axis": list(measured["tool_axis"]),
        "tool_axis_label": measured["tool_axis_label"],
        "tool_axis_deviation_degrees": float(measured["tool_axis_deviation_degrees"]),
        "simulated_tool_axis": measured["simulated_tool_axis"],
        "tool_axis_disagreement_degrees": axis_disagreement,
        "tool_axis_tolerance_degrees": float(axis_tolerance),
        "declared_rotation_offset_degrees": list(measured["rotation_offset_degrees"]),
        "derived_rotation_offset_degrees": list(measured["derived_rotation_offset_degrees"]),
        "alignment_error_degrees": float(measured["alignment_error_degrees"]),
        "offset_disagreement_degrees": offset_disagreement,
        "offset_tolerance_degrees": float(offset_tolerance),
        "roll_term": measured["roll_term"],
        "roll_degrees": measured["roll_degrees"],
        "declared_roll_degrees": measured["declared_roll_degrees"],
        "roll_correction_degrees": correction,
        "roll_source": measured["roll_source"],
        "lateral_axis": measured["lateral_axis"],
        "lateral_pair": measured["lateral_pair"],
        "finding": (
            None
            if not roll_derived or abs(float(correction)) <= offset_tolerance
            else (
                f"the end effector's own lateral axis asks for a roll {correction:+.2f} deg from the declared "
                "one, so the declared roll turns the tool about its approach axis"
            )
        ),
        "passed": bool(
            math.isfinite(axis_disagreement)
            and axis_disagreement <= axis_tolerance
            and float(measured["alignment_error_degrees"]) <= offset_tolerance
            and (not roll_derived or offset_disagreement <= offset_tolerance)
        ),
    }


def _gate_home_posture(measured: Mapping[str, Any], floor: float, tolerance: float) -> dict[str, Any]:
    r"""Check that the arm starts from a posture a differential solver can move from.

    The smallest singular value of the end-effector Jacobian is read twice, once
    from the articulation's own Jacobian and once from the chain assembled out of
    the asset's authored joint frames. They are the same quantity by two paths
    that share nothing, so their disagreement measures whether the authored chain
    describes the simulated arm at this posture specifically.

    The asset's own default pose is reported beside both. It is not a spare
    reading\\: one shipped arm's default is exactly singular, so a definition
    declaring no starting posture would load and then have no conditioned
    direction to move in, which is the failure this gate exists to name.
    """
    manipulability = float(measured["manipulability"])
    chain_value = float(measured["chain_manipulability"])
    largest = max(abs(manipulability), abs(chain_value))
    relative = abs(manipulability - chain_value) / largest if largest > 1e-12 else float("nan")
    conditioned = measured["conditioned_home"]
    return {
        "manipulability": manipulability,
        "chain_manipulability": chain_value,
        "disagreement": abs(manipulability - chain_value),
        "relative_disagreement": relative,
        "tolerance": float(tolerance),
        "singular_value_floor": float(floor),
        "authored_default_manipulability": float(measured["authored_default_manipulability"]),
        "declared_home_joint_positions": dict(measured["declared_home_joint_positions"]),
        "conditioned_manipulability": float(conditioned["manipulability"]),
        "conditioned_home_joint_positions": dict(conditioned["joint_positions"]),
        "headroom_over_floor": manipulability - float(floor),
        "finding": (
            None
            if manipulability > floor
            else (
                "the arm is standing at a degenerate posture, where the end effector has a direction it "
                "cannot be moved in at any joint rate; declare home_joint_positions, and the conditioned "
                "posture reported here is one that clears the floor"
            )
        ),
        "passed": bool(
            math.isfinite(manipulability)
            and manipulability > floor
            and math.isfinite(relative)
            and relative <= tolerance
        ),
    }


def _gate_workspace_envelope(measured: Mapping[str, Any], drift_tolerance: float) -> dict[str, Any]:
    """Check that the measured reach sits under the bound the arm's own links impose.

    A chain laid out straight is the longest it can be, so the sum of its link
    offsets bounds the reach from above. The sampled envelope and that bound are
    independent - one from evaluating postures, one from adding up geometry - and
    a reach exceeding the bound is impossible rather than merely surprising.

    The base drift is checked alongside, because every reading in an envelope is
    anchored to the base pose it was taken at and nothing about the envelope shows
    that the arm has since been moved.
    """
    envelope = measured.get("envelope")
    if envelope is None:
        return {
            "checked": False,
            "reason": measured.get("envelope_issue") or "no envelope was measured",
            "passed": False,
        }
    reach = float(envelope["reach_max"])
    bound = float(measured["chain_length_bound"])
    drift = measured["base_drift"]
    return {
        "checked": True,
        "reach_max": reach,
        "reach_min": float(envelope["reach_min"]),
        "chain_length_bound": bound,
        "reach_headroom": bound - reach,
        "reach_fraction_of_bound": reach / bound if bound > 1e-12 else float("nan"),
        "bounds": envelope["bounds"],
        "sample_count": int(envelope["sample_count"]),
        "elapsed_seconds": float(envelope["elapsed_seconds"]),
        "base_drift": drift,
        "base_drift_tolerance": float(drift_tolerance),
        "finding": (
            None
            if bound - reach >= 0.0
            else "the sampled reach exceeds the arm's own link lengths, so the chain and the envelope "
            "disagree about the same arm"
        ),
        "passed": bool(
            math.isfinite(reach)
            and reach > 0.0
            and bound - reach >= 0.0
            and drift is not None
            and drift <= drift_tolerance
        ),
    }


def _gate_target_tracks(measured: Mapping[str, Any], tolerance: float) -> dict[str, Any]:
    """Check that the arm holds the poses it is commanded to.

    Each probe commands a pure translation, so the tool should travel exactly the
    commanded vector. The commanded displacement and the measured one are
    independent, and comparing them as vectors rather than as distances separates
    an arm that stopped short from one that went somewhere else.

    The verdict comes from the move taxonomy rather than from a threshold of this
    gate's own, so a probe that fails because its target left the workspace is
    reported as the task-authoring error it is rather than as a tracking defect.
    """
    probes = list(measured.get("probes") or ())
    if not probes:
        return {
            "checked": False,
            "reason": "no tracking probe was commanded",
            "passed": False,
        }
    statuses = list(measured["probe_statuses"])
    worst = float(measured["worst_position_error"])
    return {
        "checked": True,
        "probe_count": len(probes),
        "probe_distance": float(measured["probe_distance"]),
        "statuses": statuses,
        "worst_position_error": worst,
        "best_position_error": float(measured["best_position_error"]),
        "worst_displacement_disagreement": float(measured["worst_displacement_disagreement"]),
        "tolerance": float(tolerance),
        "probes": probes,
        "finding": (
            None
            if statuses == ["tracked"]
            else f"probes reported {', '.join(statuses)}; the per-probe diagnostics name which direction"
        ),
        "passed": bool(statuses == ["tracked"] and math.isfinite(worst) and worst <= tolerance),
    }


async def verify_arm_async(
    context: Mapping[str, Any],
    *,
    measured: Mapping[str, Mapping[str, Any]] | None = None,
    workspace_samples: int = _DEFAULT_WORKSPACE_SAMPLES,
    probe_distance: float = _DEFAULT_PROBE_DISTANCE,
    probe_directions: Sequence[Sequence[float]] = _DEFAULT_PROBE_DIRECTIONS,
    tool_axis_tolerance_degrees: float = _DEFAULT_TOOL_AXIS_TOLERANCE_DEGREES,
    offset_tolerance_degrees: float = _DEFAULT_OFFSET_TOLERANCE_DEGREES,
    limit_tolerance: float = _DEFAULT_LIMIT_TOLERANCE,
    fk_tolerance: float = _DEFAULT_FK_TOLERANCE,
    singular_value_floor: float = _DEFAULT_SINGULAR_VALUE_FLOOR,
    manipulability_tolerance: float = _DEFAULT_MANIPULABILITY_TOLERANCE,
    base_drift_tolerance: float = _DEFAULT_BASE_DRIFT_TOLERANCE,
    probe_tolerance: float = _DEFAULT_PROBE_TOLERANCE,
    hand_settle_steps: int = _DEFAULT_HAND_SETTLE_STEPS,
    hand_travel_tolerance: float = _DEFAULT_HAND_TRAVEL_TOLERANCE,
    hand_motion_threshold: float = _DEFAULT_HAND_MOTION_THRESHOLD,
) -> dict[str, Any]:
    """Run the arm readiness gates and report every result.

    This is the Calibrate stage, and it produces confirmation rather than new
    values. Every gate reports a measurement beside an independently obtained
    value for the same quantity and the disagreement between them, never a bare
    verdict, because a number that agrees with a second observation is evidence
    and a number on its own is not.

    The gates run in :data:`ARM_GATES` order, which is most upstream first, and
    none of them stops the others: a report naming one failure hides the rest, and
    an arm usually fails for one reason with visible consequences in several
    places. A failure at one gate is only interpretable when the earlier ones
    passed, so the first failing gate names the problem to fix.

    ``definition`` and ``dof_partition`` read what the definition and the loaded
    articulation say. ``fixed_base`` and ``joint_limits`` read the simulation
    directly. Most of the rest read the measurement, which is where the commanded
    motion happens, so this call itself commands nothing beyond taking a
    measurement when it is not given one and, on an arm carrying its own hand,
    opening and closing that hand for ``hand_actuates``. That gate runs last
    because a hand verdict is only interpretable once the arm carrying it is
    established, and because it is the one gate that commands motion of its own.

    One failure does stop the others. A floating-base articulation indexes its
    Jacobian differently, so every gate after the one that detects it would be
    reading the wrong columns and naming a cause it cannot see. Those gates are
    refused rather than run.

    What this stage does not settle is whether the arm reaches the targets a task
    puts in front of it. That is the Prove stage, and it is already the
    five-verdict taxonomy
    :func:`~isaacsim.replicator.teleop.move_arms_to_targets_async` reports, which
    the ``target_tracks`` gate uses rather than duplicating.

    Args:
        context: Context returned by
            :func:`~isaacsim.replicator.teleop.setup_arm_controllers_async`.
        measured: Report from :func:`measure_arm_frames_async`, whose evidence
            five of the gates read rather than re-measuring. Pass None to have one
            taken, which commands a tracking probe along each direction and
            returns the arm to its starting posture.
        workspace_samples: Joint configurations sampled for the envelope when a
            measurement is taken here.
        probe_distance: Displacement each tracking probe commands.
        probe_directions: World directions the probes are taken along.
        tool_axis_tolerance_degrees: How far the tool axis read from the authored
            chain may sit from the one the simulated Jacobian points along.
        offset_tolerance_degrees: How far the declared rotation offset may sit
            from the one the measured frame composes to.
        limit_tolerance: Relative agreement required between the authored joint
            limits and the ones PhysX enforces.
        fk_tolerance: How far the authored chain may place the end-effector link
            from where physics reports it, in stage linear units.
        singular_value_floor: Smallest singular value of the end-effector
            Jacobian the starting posture has to clear.
        manipulability_tolerance: Relative agreement required between the
            smallest singular value read from the articulation and the one read
            from the authored chain.
        base_drift_tolerance: How far the arm's base may sit from where its
            envelope was measured.
        probe_tolerance: Required end-effector position accuracy for a tracking
            probe.
        hand_settle_steps: Frames each grasp command is held for before an
            integrated hand's joints are read.
        hand_travel_tolerance: Relative agreement required between an integrated
            hand's measured joint travel and the travel its joint map and the
            asset's authored limits predict.
        hand_motion_threshold: Smallest joint displacement counted as actuation.

    Returns:
        ``passed`` for the arm as a whole and ``sides``, holding one report per
        side. Each side carries ``arm``, ``passed``, ``failed_gates`` in
        :data:`ARM_GATES` order, ``findings`` naming the real problem behind each
        failure, ``measured`` as the evidence the gates read, and a ``gates``
        mapping with the numbers behind every verdict.

    Raises:
        RuntimeError: If the timeline is not playing, since most of the gates
            observe a simulated articulation.

    Example:

    .. code-block:: python

        >>> import asyncio
        >>> from isaacsim.replicator.teleop import ARM_GATES, verify_arm_async

        >>> report = asyncio.ensure_future(verify_arm_async(context))  # doctest: +NO_CHECK
        >>> [name for name in ARM_GATES if name in report["sides"]["right"]["failed_gates"]]  # doctest: +NO_CHECK
        []
    """
    if not app_utils.is_playing():
        raise RuntimeError("Arm verification observes a simulated articulation, so the timeline has to be playing")

    if measured is None:
        measured = await measure_arm_frames_async(
            context,
            workspace_samples=workspace_samples,
            probe_distance=probe_distance,
            probe_directions=probe_directions,
        )

    sides: dict[str, Any] = {}
    for side in context["active_sides"]:
        side_measured = measured[side]
        gates: dict[str, Any] = {
            "definition": _gate_definition(context, side),
            "fixed_base": _gate_fixed_base(context, side),
        }
        # A floating-base articulation indexes its Jacobian differently, so every
        # later gate would be reading the wrong columns and naming a cause it
        # cannot see. They are refused rather than run.
        if not gates["fixed_base"]["passed"]:
            refused = {
                "checked": False,
                "reason": "the base is not fixed, so nothing read from the Jacobian after it is a reading",
                "passed": False,
            }
            for name in ARM_GATES:
                gates.setdefault(name, dict(refused))
        else:
            gates["dof_partition"] = _gate_dof_partition(context, side)
            gates["joint_limits"] = _gate_joint_limits(context, side, limit_tolerance)
            gates["forward_kinematics"] = _gate_forward_kinematics(side_measured, fk_tolerance)
            gates["tool_frame"] = _gate_tool_frame(side_measured, tool_axis_tolerance_degrees, offset_tolerance_degrees)
            gates["home_posture"] = _gate_home_posture(side_measured, singular_value_floor, manipulability_tolerance)
            gates["workspace_envelope"] = _gate_workspace_envelope(side_measured, base_drift_tolerance)
            gates["target_tracks"] = _gate_target_tracks(side_measured, probe_tolerance)
            gates["hand_actuates"] = await _gate_hand_actuates(
                context,
                side,
                hand_settle_steps,
                hand_travel_tolerance,
                hand_motion_threshold,
            )

        failed = [name for name in ARM_GATES if not gates[name]["passed"]]
        findings = []
        for name in failed:
            gate = gates[name]
            findings += [f"{name}: {issue}" for issue in gate.get("issues", ())]
            for key in ("finding", "reason"):
                if gate.get(key):
                    findings.append(f"{name}: {gate[key]}")
        sides[side] = {
            "arm": context["assignments"][side],
            "passed": not failed,
            "failed_gates": failed,
            "findings": findings,
            "measured": side_measured,
            "gates": gates,
        }
    return {
        "passed": all(report["passed"] for report in sides.values()),
        "sides": sides,
    }
