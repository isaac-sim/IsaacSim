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

r"""Bring a floating gripper up from a bare USD asset, in five staged passes.

What a stage costs follows from where its values come from, and that is what
gives the pipeline its shape. **Inspect** and **Derive** are facts about the USD
asset, so :func:`inspect_gripper_asset_async` and
:func:`derive_floating_gripper_spec_async` compose it on a throwaway in-memory
stage with no simulation and no effect on the open stage. **Measure** depends on
how PhysX resolves the joint drives and the mimic coupling, so
:func:`measure_floating_gripper_frames_async` reads it off a loaded rig with the
timeline playing, the way :func:`~isaacsim.replicator.teleop.measure_arm_workspace`
reads an arm's envelope off a configured arm. **Calibrate** confirms rather than
produces, which is :func:`verify_floating_gripper_async` and its
:data:`GRIPPER_GATES`. **Prove** is settled only by attempting a grasp, which is
:func:`verify_grasp_async` and its :data:`GRASP_GATES`, built on
:func:`read_grasp_snapshot` and :func:`verify_grasp_held`.

The Prove stage keeps its own gate tuple rather than extending
:data:`GRIPPER_GATES`, because its three checks need a task object and a
commanded motion where the gripper gates need only the gripper. They also
separate three causes that one grasp verdict cannot\\: an approach that collided
with the object on the way down, a close that stalled before reaching it, and a
close that ran through where it was.

Run them in order, because a failure at one stage is only interpretable when the
previous stage passed. Inspect earns its place by being free even though a later
stage re-reads most of what it finds\\: most candidate assets fail there, and
discovering a missing rigid body after loading physics wastes the expensive part
of the loop. It is also where a missing root joint, a misplaced articulation
root, or an undriven joint becomes a repair overlay, and that overlay is an
artifact worth keeping, so every later stage runs against the asset the finished
definition will load.

Nothing here reports a verdict where it can report a number. Where two
observations settle the same quantity, both are carried with the disagreement
between them, because that disagreement is what distinguishes a definition that
is right from one that is merely self-consistent. Seven pairs run through the
measurement and the gates\\: the approach axis declared by the definition against
the one the loaded rig points along, the linear unit scale the base link is
authored at against the one the created tool frame implies, the jaw separation
axis from one jaw's travel against the axis between the jaw pair's centroids, the
jaw stroke from centroid separation against the stroke from the clear gap between
the jaw faces, the opening probed at the jaw faces against the one their bounding
boxes report, the commanded target orientation against the tracked one, and the
composed-USD base-link pose every bounding box is read through against the
simulated body's own.

Derivation is deliberately incomplete, and the gaps are the point. Which way a
parallel gripper's jaws should close is a task decision the asset cannot imply,
so the roll about the approach axis is left for the measurement pass; a hand that
grasps against an offset palm needs a lateral tool-centre-point term nothing
about the asset implies; and whether an open hand fits around an object at all is
settled by attempting a grasp.
"""

from __future__ import annotations

import math
import time
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.bounds as bounds_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import isaacsim.core.experimental.utils.transform as transform_utils
import numpy as np
import warp as wp
from isaacsim.core.experimental.prims import Articulation, RigidPrim, XformPrim
from isaacsim.core.simulation_manager import SimulationManager
from pxr import PhysxSchema, Usd, UsdGeom, UsdPhysics

from ._bringup_utils import (
    _angle_between_degrees,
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
from ._definitions import get_teleop_definition_dirs_path
from ._xform_utils import read_world_pose_arrays
from .controllers import load_grasp_config
from .coordinate_utils import OXR_FORWARD_AXIS
from .scripted_floating_gripper import (
    _gripper_subtree,
    get_floating_gripper_spec,
    move_floating_grippers_to_targets_async,
    resolve_floating_gripper_asset_path_async,
    set_floating_gripper_grasp_async,
    validate_floating_gripper_spec,
)
from .scripted_motion import make_pose

# Prim the asset is referenced onto while it is surveyed. The derived definition
# names the gripper prim after the gripper, so surveying under the same name
# keeps every reported path readable against the definition it produces.
_SURVEY_ROOT = "/Gripper"

# How far a measured direction may sit from the nearest signed principal axis and
# still be reported as that axis. Gripper assets are authored on axes, so a
# direction a couple of degrees off one is bounding-box noise, and snapping keeps
# the emitted Euler angles clean multiples of 90 rather than values like 89.4
# that look derived without being more accurate. The deviation is always reported
# beside the label, because on a multi-finger hand it can be tens of degrees.
_AXIS_SNAP_TOLERANCE_DEGREES = 12.0

# Below this, a measured roll correction is bounding-box noise rather than a real
# misalignment, so no correction is called for.
_ROLL_TOLERANCE_DEGREES = 1.0

# Above this, jaw travel runs along the approach axis rather than across it, so
# the widest body pair is not an opposing pair and no roll can be read from it.
_PARALLEL_JAW_TOLERANCE = 0.95

# Above this but below the parallel-jaw cut-off, jaw travel is oblique to the
# plane the roll is read in. The projection is defined but poorly conditioned, so
# a correction derived from it converges slowly or in the wrong direction without
# ever tripping the cut-off.
_ROLL_CONDITIONING_TOLERANCE = 0.15

# Narrower than this and no object worth grasping fits between the jaws, so
# sizing a test object to the opening is not worth attempting.
_MINIMUM_GRASPABLE_WIDTH = 0.015

# Fraction of the stroke the open jaw gap may fall short by before the jaws are
# taken to pass through each other rather than meeting. The two quantities are
# measured differently - the stroke from the jaw centroids and the gap from the
# jaw faces - so they agree only approximately even on jaws that do meet, and a
# relative margin is what keeps that difference from reading as overtravel. A
# three-jaw centric gripper falls a twentieth short and holds objects; a
# fingerless two-jaw gripper falls a third to nine tenths short and holds nothing.
_JAW_OVERTRAVEL_MARGIN = 0.2

# Sine of the angle from vertical below which an approach axis is taken to be
# vertical, so no horizontal direction perpendicular to it is distinguished. A
# near-degenerate cross product leaves a direction that is pure numerical noise
# and whose norm still passes any small magnitude threshold.
_VERTICAL_APPROACH_TOLERANCE = 0.05

# Fraction of the clear jaw gap a test object is sized to, which leaves the jaws
# room to close onto it rather than merely to clear it.
_TEST_OBJECT_GAP_FRACTION = 0.75

# Probe lines cast across the section the two jaws share, per direction
# perpendicular to the jaw axis. A jaw surface is only a face where the other jaw
# has material opposite it, so the grid has to resolve the band the two actually
# oppose over: the Robotiq Hand-E's pads oppose across 20 mm of a jaw pair tens of
# millimetres wider, and a grid too coarse to land inside that band measures
# nothing.
_FACE_PROBE_SAMPLES = 13

# Fraction of the jaw pair's own span along the jaw axis each probe ray starts
# beyond it. A ray that begins outside both jaws has its first hit on a jaw's
# facing surface rather than on an interior one, which is what makes the reading
# a face rather than an extent.
_FACE_PROBE_STANDOFF = 0.25

# Where the openings a report carries were read from, and the basis string each
# one earns. The basis names the method rather than the intent, because the
# failure this exists for is a field labelled as a face measurement while the
# number came from a bounding box.
_GAP_FROM_FACES = "probed jaw faces"
_GAP_FROM_BOXES = "jaw bounding boxes"
_GAP_BASIS = {
    _GAP_FROM_FACES: "clear gap probed between the open jaw faces",
    _GAP_FROM_BOXES: "clear gap between the open jaw bounding boxes",
}

# Where a derived grasp joint map is written when the caller names neither a
# definition path nor a joint map of its own. Under Kit's per-user data
# directory, beside the teleop window's autosaved profile, so deriving a gripper
# never writes into an installed extension or a source checkout.
_DERIVED_SUBDIRECTORY = "derived_grippers"

# Fields a caller has to settle itself, recorded in a derived definition's
# provenance so a later visit can tell a derived value from a copied default.
_UNTUNED_GAINS_NOTE = "defaults, not tuned against a grasp"

# Survey findings that name an authoring convention rather than a property of the
# asset properties, so repair_floating_gripper_asset completes the asset instead of the
# asset being rejected. Everything else a survey reports is a fact about the
# gripper, which is the distinction inspect_gripper_asset_async exists to draw.
_REPAIRABLE_FINDING_KINDS = frozenset({"no_root_joint"})

# Survey findings that stop the loader binding the asset to a floating body at
# all, as opposed to the ones that leave it attachable but with no definition
# derivable from it. An asset with unbounded joint limits attaches and cannot
# carry a grasp joint map; an asset with no rigid body attaches to nothing.
_ATTACH_BLOCKING_FINDING_KINDS = frozenset(
    {
        "no_rigid_bodies",
        "no_joints",
        "all_joints_mimic",
        "root_joint_untargeted",
        "base_link_missing",
        "base_link_not_rigid",
    }
)

# Gates :func:`verify_floating_gripper_async` reports, most upstream first. The
# order follows the same discipline the arm and mobile-base gate tuples do -
# a stage read before a simulated one, and a structural failure named before a
# behavioral one - because a failure at one gate is only interpretable when the
# earlier ones passed. A caller renders a gate display by looping over this.
GRIPPER_GATES = (
    "definition",
    "attach_frames",
    "pose_feedback",
    "unit_scale",
    "tool_frame",
    "orientation_tracks",
    "approach_axis",
    "lateral_axes",
    "jaws_actuate",
    "jaw_closure",
)

# Gates :func:`verify_grasp_async` reports, most upstream first. Kept apart from
# :data:`GRIPPER_GATES` rather than appended to it, because these three are the
# Prove stage\: every one of them needs a task object and a commanded motion,
# where the gripper gates observe the gripper alone and hold for any object. A
# caller that has no object to offer can still run the gripper gates, and one
# that has is told which of three causes a failed grasp had.
GRASP_GATES = (
    "approach_clear",
    "close_engages",
    "lift_holds",
)

# Verdicts ``close_engages`` reports. Three rather than two, because on a grasp
# that works the close is meant to stall\: the object is what stops it, so a
# close that runs its whole free travel is the failure rather than the success,
# and a close that stalls before reaching the object is a third outcome again.
CLOSE_ENGAGEMENT_VERDICTS = ("engaged", "stalled_short", "never_engaged")

# How far the gripper base link may drift relative to the floating root while
# nothing is commanded, in stage linear units. The root joint fixes the two, so a
# joint that did not take shows up as metres rather than micrometres.
_DEFAULT_HOLD_TOLERANCE = 1.0e-3

# Frames the rig is held for while the root joint and the tracked orientation are
# observed. Matches the hold used for arm checks.
_DEFAULT_HOLD_STEPS = 20

# Agreement required between the composed-USD pose every bounding box is read
# through and the simulated body's own, in stage linear units.
_DEFAULT_POSE_TOLERANCE = 1.0e-3

# Relative agreement required between the linear unit scale read from the loaded
# base link and the scale the created tool frame implies. Relative rather than
# absolute because a millimetre-authored asset reads 0.001, where any absolute
# bound loose enough to be meaningful would admit a factor of two.
_DEFAULT_UNIT_SCALE_TOLERANCE = 1.0e-3

# How far outside the jaws' own depth span the tool centre point may sit, as a
# fraction of that span. A tool frame is the point the jaws close on, so the jaws
# measure their own bound and no constant is needed. The allowance covers a tool
# frame deliberately placed at the fingertips or inside the palm.
_DEFAULT_TOOL_FRAME_MARGIN = 0.5

# How far the tracked orientation may sit from the commanded one, in degrees.
# Measured on every validated gripper at well under a degree; a wrong quarter or
# half turn in the rotation offset costs 90 or 180, so this only has to separate
# settling from a misaligned frame.
_DEFAULT_ORIENTATION_TOLERANCE_DEGREES = 5.0

# How far the approach axis the definition declares, carried into world, may sit
# from the direction the jaws were measured in. The failures this catches - a
# wrong base link, a wrong approach axis, a wrong rotation offset - each cost a
# quarter or a half turn, while a multi-finger hand's jaw centroid sits tens of
# degrees off its own approach axis without anything being wrong.
_DEFAULT_APPROACH_TOLERANCE_DEGREES = 45.0

# Displacement each tool-frame axis probe commands, and how far the tool point
# may land from where it was asked to, both in metres. Matching the values the
# axis calibration on every validated gripper was run at.
_DEFAULT_PROBE_DISTANCE = 0.05
_DEFAULT_PROBE_TOLERANCE = 0.02

# Smallest joint travel that counts as a jaw actuating, in radians for a revolute
# joint and stage linear units for a prismatic one.
_DEFAULT_JAW_MOTION = 1.0e-3

# Frames between samples while the jaws are settled to rest, and the cap on how
# long they are given. A gripper that has not stopped inside the cap is reported
# as still moving rather than read anyway.
_SETTLE_SAMPLE_FRAMES = 10
_DEFAULT_SETTLE_LIMIT = 900

# Per-sample DOF change below which the jaws count as at rest, in radians or
# stage linear units. An order of magnitude under the smallest travel that counts
# as actuating, so coming to rest is distinguishable from moving slowly.
_DEFAULT_REST_TOLERANCE = 1.0e-5

# Relative agreement required between the jaw stroke measured at rest and the one
# the caller's measurement reported. The two are the same quantity by the same
# method, so anything beyond bounding-box noise means the measurement was taken
# while the jaws were still moving and every jaw quantity in it is understated.
_DEFAULT_STROKE_AGREEMENT = 0.05

# World direction "up" means for a lateral axis probe. The lateral probes follow
# the commanded tool frame rather than fixed world axes, but a raise is a raise
# whatever the tool is doing.
_WORLD_UP = (0.0, 0.0, 1.0)

# Commanded lift a grasp verdict is judged against, in metres, and the fraction
# of it the object has to gain. The fraction is what keeps the check from
# demanding that a compliant grasp lose nothing to settling.
_DEFAULT_LIFT_HEIGHT = 0.30
_DEFAULT_RISE_FRACTION = 0.6

# How far the object may sit from the tool centre point and still count as held,
# in metres. Sized for a large hand, where the object rests against a palm rather
# than at the point between two jaw faces.
_DEFAULT_GRASP_RADIUS = 0.08

# How far the object's displacement may differ from the tool's, in metres, before
# it counts as having slipped rather than travelled with the tool.
_DEFAULT_SLIP_TOLERANCE = 0.05

# How far the object may move while the gripper descends onto it, in metres, on
# top of whatever drift it shows at rest over the same frames. A rigid body
# resting on a surface drifts by micrometres, so this is a floor under that
# reading rather than the whole allowance, and the descent faults it separates -
# a tool centre point authored too shallow, a wrong approach axis, a gripper body
# wider than the space it descends into - move the object by millimetres or tip
# it over entirely.
_DEFAULT_APPROACH_DISPLACEMENT_TOLERANCE = 2.0e-3

# Fraction of its free travel a close may leave unused and still count as having
# run the whole of it. The travel with the object between the jaws and the travel
# without it are the same quantity by the same method, so this matches
# `_DEFAULT_STROKE_AGREEMENT` for the same reason: past bounding-box noise, the
# difference between the two is the object stopping the jaws.
_DEFAULT_FULL_TRAVEL_FRACTION = _DEFAULT_STROKE_AGREEMENT

# How far the travel a close achieved may sit from the travel the object's width
# predicts and still count as having stalled on the object, as a fraction of the
# free travel. The prediction maps the opening the jaws admit onto their travel,
# and those two are measured differently - the opening from the jaw faces and the
# travel from the centroids - so they agree only approximately on jaws that swing
# rather than slide. That is the same disagreement `_JAW_OVERTRAVEL_MARGIN`
# exists for, so it carries the same margin.
_DEFAULT_ENGAGEMENT_MARGIN = _JAW_OVERTRAVEL_MARGIN


def _snap_axis(vector: Sequence[float]) -> tuple[np.ndarray, str, float, bool]:
    """Snap a direction to the nearest signed principal axis when it is close.

    Args:
        vector: Direction to snap.

    Returns:
        The snapped axis or the unchanged direction, the nearest axis label, the
        deviation in degrees, and whether snapping was applied.
    """
    axis, label, deviation = _principal_axis(vector)
    if deviation <= _AXIS_SNAP_TOLERANCE_DEGREES:
        return axis, label, deviation, True
    return _unit(vector), label, deviation, False


def _local_point(stage: Usd.Stage, link_path: str, world_point: Sequence[float]) -> np.ndarray:
    """Express a world point in a link's own frame and units.

    Args:
        stage: Stage holding the link.
        link_path: Prim path of the link.
        world_point: Point in world coordinates.

    Returns:
        The point in the link's local frame.
    """
    transform = UsdGeom.Xformable(stage.GetPrimAtPath(link_path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    inverse = np.asarray(transform.GetInverse(), dtype=np.float64)
    # USD matrices use the row-vector convention, so a point multiplies from the left.
    return (np.append(np.asarray(world_point, dtype=np.float64), 1.0) @ inverse)[:3]


def _aabb_corners(aabb: Sequence[float]) -> np.ndarray:
    """Return the eight corners of an axis-aligned bounding box.

    Args:
        aabb: Bounding box as ``[min_x, min_y, min_z, max_x, max_y, max_z]``.

    Returns:
        Corner positions, shape ``(8, 3)``.
    """
    box = np.asarray(aabb, dtype=np.float64)
    return np.array(
        [[box[i], box[j], box[k]] for i in (0, 3) for j in (1, 4) for k in (2, 5)],
        dtype=np.float64,
    )


def _survey_asset(stage: Usd.Stage, gripper_path: str) -> dict[str, Any]:
    """Read every structural fact a definition needs off a composed gripper asset.

    Args:
        stage: Stage holding the resolved gripper reference.
        gripper_path: Prim path of the gripper.

    Returns:
        The facts found, with ``blockers`` naming the ones that stop a definition
        being derivable at all and ``findings`` pairing each with the kind of gap
        it is, so a caller can tell one an attach repair fills from one nothing
        this layer can fill.
    """
    root = stage.GetPrimAtPath(gripper_path)
    # Relative to the gripper prim and without a leading slash, which is the form
    # a definition names a link or a joint in. The gripper prim itself is the
    # asset root, reported as `.`, which is where an asset built to bolt onto an
    # arm puts its articulation root.
    prefix = len(gripper_path) + 1

    def relative_path(prim: Usd.Prim) -> str:
        return str(prim.GetPath())[prefix:] or "."

    survey: dict[str, Any] = {
        "articulation_roots": [],
        "fixed_joints": [],
        "rigid_bodies": [],
        "joints": [],
        "drive_joints": [],
        "mimic_joints": [],
        "blockers": [],
        "findings": [],
    }

    def record(kind: str, message: str) -> None:
        survey["blockers"].append(message)
        survey["findings"].append({"kind": kind, "message": message})

    for prim in Usd.PrimRange(root):
        relative = relative_path(prim)
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            survey["articulation_roots"].append(relative)
        if prim.IsA(UsdPhysics.FixedJoint):
            survey["fixed_joints"].append(relative)
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            survey["rigid_bodies"].append(relative)
        is_mimic = prim.HasAPI(PhysxSchema.PhysxMimicJointAPI)
        for joint_type, kind in ((UsdPhysics.RevoluteJoint, "angular"), (UsdPhysics.PrismaticJoint, "linear")):
            if not prim.IsA(joint_type):
                continue
            joint = joint_type(prim)
            lower, upper = joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get()
            entry = {
                "name": prim.GetName(),
                "path": relative,
                "kind": kind,
                # A revolute joint's limits and targets are degrees; a prismatic
                # joint's are stage linear units.
                "unit": "degrees" if kind == "angular" else "linear units",
                "lower_limit": None if lower is None else float(lower),
                "upper_limit": None if upper is None else float(upper),
                "has_drive": bool(prim.HasAPI(UsdPhysics.DriveAPI, kind)),
                "is_mimic": is_mimic,
            }
            survey["joints"].append(entry)
            survey["mimic_joints" if is_mimic else "drive_joints"].append(entry)

    if not survey["rigid_bodies"]:
        record(
            "no_rigid_bodies",
            "the asset carries no UsdPhysics.RigidBodyAPI anywhere, so it is a visual mesh rather than a "
            "simulable gripper; vendor folders often ship one beside the articulated asset",
        )
    if not survey["joints"]:
        record(
            "no_joints",
            "the asset declares no revolute or prismatic joint, so there is nothing to open or close and no "
            "authoring this layer can add creates one",
        )
    elif not survey["drive_joints"]:
        record(
            "all_joints_mimic",
            f"every joint carries PhysxMimicJointAPI ({', '.join(joint['name'] for joint in survey['mimic_joints'])}), "
            "so PhysX drives them all from a primary joint that is not there and the gripper can never be closed",
        )

    # The loader binds the floating rigid body by retargeting an authored fixed
    # joint directly under the asset root, so only a joint at that depth counts.
    root_joint = next((path for path in survey["fixed_joints"] if "/" not in path), None)
    survey["root_joint_name"] = root_joint
    survey["base_link_name"] = None
    if root_joint is None:
        record(
            "no_root_joint",
            "no UsdPhysics.FixedJoint sits directly under the asset root, so there is nothing to retarget onto "
            f"the floating body; fixed joints found: {survey['fixed_joints'] or 'none'}. An end effector built to "
            "bolt onto an arm omits this joint because the arm supplies it, which repair_floating_gripper_asset "
            "authors and save_floating_gripper_overlay_async persists",
        )
        return survey

    root_joint_path = f"{gripper_path}/{root_joint}"
    targets = UsdPhysics.FixedJoint(stage.GetPrimAtPath(root_joint_path)).GetBody1Rel().GetTargets()
    if not targets:
        record(
            "root_joint_untargeted",
            f"the root joint at '{root_joint}' names no body1 target, so which link the floating body should be "
            "welded to is not stated by the asset",
        )
        return survey
    survey["base_link_name"] = str(targets[0])[prefix:]

    base_link_path = f"{gripper_path}/{survey['base_link_name']}"
    base_link_prim = stage.GetPrimAtPath(base_link_path)
    if not base_link_prim or not base_link_prim.IsValid():
        record(
            "base_link_missing",
            f"the root joint's body1 target '{survey['base_link_name']}' names no prim on the composed asset",
        )
        return survey
    if not base_link_prim.HasAPI(UsdPhysics.RigidBodyAPI):
        record(
            "base_link_not_rigid",
            f"the base link '{survey['base_link_name']}' is not a rigid body, so nothing can be welded to the "
            "floating root",
        )
    return survey


def _measure_asset_geometry(
    stage: Usd.Stage,
    gripper_path: str,
    survey: Mapping[str, Any],
    tcp_fraction: float,
) -> dict[str, Any]:
    """Derive the approach axis and the tool-centre-point offset from the asset's geometry.

    The approach axis runs from the base link toward the centroid of the movable
    bodies, which is where a gripper reaches. The tool centre point is placed a
    fraction of the way along those bodies' span on that axis, in the base link's
    own units, so the offset the loader authors as a local translation lands in
    the right place whatever scale the link carries.

    Args:
        stage: Stage holding the resolved gripper reference.
        gripper_path: Prim path of the gripper.
        survey: Facts from :func:`_survey_asset`.
        tcp_fraction: Where between the movable bodies' near and far extents the
            tool centre point sits, with 0.5 their midpoint and 1.0 their tip.

    Returns:
        The geometry found, with ``blockers`` naming anything that stopped it.
    """
    geometry: dict[str, Any] = {"blockers": [], "findings": [], "movable_bodies": []}
    base_link_name = survey["base_link_name"]
    base_link_path = f"{gripper_path}/{base_link_name}"

    def record(kind: str, message: str) -> None:
        geometry["blockers"].append(message)
        geometry["findings"].append({"kind": kind, "message": message})

    matrix = np.asarray(
        UsdGeom.Xformable(stage.GetPrimAtPath(base_link_path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default()),
        dtype=np.float64,
    )
    # A millimetre-authored articulation carries the scale on the link, and
    # `tcp.translation` inherits it, so this is what makes the emitted offset
    # unambiguous rather than something a caller has to infer.
    geometry["linear_unit_scale"] = float(np.linalg.norm(matrix[0, :3]))
    geometry["meters_per_unit"] = float(UsdGeom.GetStageMetersPerUnit(stage))

    movable = [path for path in survey["rigid_bodies"] if path != base_link_name]
    geometry["movable_bodies"] = list(movable)
    if not movable:
        record(
            "no_movable_bodies",
            f"the base link '{base_link_name}' is the asset's only rigid body, so there are no movable bodies to "
            "read an approach axis or a tool centre point from",
        )
        return geometry

    cache = bounds_utils.create_bbox_cache()
    centres, depths_source = [], []
    for path in movable:
        prim = stage.GetPrimAtPath(f"{gripper_path}/{path}")
        aabb = bounds_utils.compute_aabb(prim, bbox_cache=cache, space="world")
        centres.append(_local_point(stage, base_link_path, (aabb[:3] + aabb[3:]) / 2.0))
        depths_source.append([_local_point(stage, base_link_path, corner) for corner in _aabb_corners(aabb)])

    midpoint = np.mean(centres, axis=0)
    if float(np.linalg.norm(midpoint)) <= 1e-9:
        record(
            "degenerate_centroid",
            f"the movable bodies' centroid coincides with the base link origin, so the direction '{base_link_name}' "
            "reaches along is not defined by the asset's geometry",
        )
        return geometry

    approach, label, deviation, snapped = _snap_axis(midpoint)
    geometry["approach_axis"] = tuple(float(value) for value in approach)
    geometry["approach_axis_raw"] = tuple(float(value) for value in _unit(midpoint))
    geometry["approach_axis_label"] = label
    geometry["approach_axis_deviation_degrees"] = deviation
    geometry["approach_axis_snapped"] = snapped

    # Depth of the movable bodies along the approach axis, so the tool centre
    # point sits between their near and far extents rather than at their centroid.
    depths = [float(np.dot(point, approach)) for corners in depths_source for point in corners]
    near, far = min(depths), max(depths)
    depth = near + (far - near) * float(tcp_fraction)
    geometry["movable_depth_span"] = (near, far)
    geometry["tcp_depth"] = depth
    geometry["tcp_fraction"] = float(tcp_fraction)
    geometry["tcp_translation"] = tuple(round(float(value), 4) for value in approach * depth)
    return geometry


def _derive_rotation_offset(approach_axis: Sequence[float], roll_degrees: float) -> dict[str, Any]:
    r"""Derive the Euler triple taking an asset's approach axis onto target-local -Z.

    The roll is right-multiplied about the asset's own approach axis, which leaves
    the alignment intact because a rotation fixes its own axis. Composing it here
    rather than adding degrees to one Euler term is what makes the correction
    independent of which axis the asset approaches along, so a measured roll needs
    no working out of which of the three terms happens to carry it, and enters
    linearly.

    Args:
        approach_axis: Asset-local direction the gripper reaches along.
        roll_degrees: Roll about that axis, in degrees.

    Returns:
        The emitted ``rotation_offset_degrees``, and the two residuals that check
        it\\: ``round_trip_residual_degrees`` for whether the triple reproduces the
        rotation it was decomposed from, and ``approach_alignment_error_degrees``
        for whether it does its job of placing the approach axis on target-local
        -Z.
    """
    axis = _unit(approach_axis)
    alignment = transform_utils.rotation_between_vectors(axis, OXR_FORWARD_AXIS, dtype=wp.float64, device="cpu").numpy()
    composed = alignment @ _axis_angle_matrix(axis, math.radians(float(roll_degrees)))
    degrees = tuple(_clean_angle(value) for value in _matrix_to_intrinsic_xyz_degrees(composed))

    # Recompose through the helper the floating controller itself uses, so the
    # check is against the runtime rather than against this module's convention.
    # A non-zero residual means the emitted triple does not reproduce the rotation
    # it was derived from, which is the failure that leaves a gripper pointing
    # wrong while every number in the definition looks plausible.
    recomposed = _rotation_offset_matrix(degrees)
    trace = float(np.clip((np.trace(recomposed.T @ composed) - 1.0) / 2.0, -1.0, 1.0))
    return {
        "rotation_offset_degrees": degrees,
        "roll_degrees": float(roll_degrees),
        "round_trip_residual_degrees": float(np.degrees(np.arccos(trace))),
        "approach_alignment_error_degrees": _angle_between_degrees(recomposed @ axis, OXR_FORWARD_AXIS),
    }


def derive_grasp_joints(drive_joints: Sequence[Mapping[str, Any]], invert_grasp: bool) -> dict[str, Any]:
    """Turn an asset's non-mimic joints into a grasp joint map.

    Args:
        drive_joints: Non-mimic revolute and prismatic joints from the survey.
        invert_grasp: Emit each ``target_range`` closed-to-open rather than
            open-to-closed, for an asset whose wider joint limit is its closed
            pose.

    Returns:
        The ``joints`` entries, any ``blockers`` that stopped one being derived,
        and those blockers paired with their ``findings`` kind.
    """
    joints, blockers, findings = [], [], []
    for joint in drive_joints:
        limits = (joint["lower_limit"], joint["upper_limit"])
        if any(limit is None or not math.isfinite(limit) for limit in limits):
            message = (
                f"joint '{joint['name']}' has limits {list(limits)}, so no target range can be derived from them. "
                "A joint map takes a normalized input onto a bounded target range, so this asset needs its joint "
                "limits authored before it can be configured"
            )
            blockers.append(message)
            findings.append({"kind": "unbounded_joint_limits", "message": message})
            continue
        lower, upper = (float(limit) for limit in limits)
        # Input 0 is open and input 1 is closed, so a target range runs from the
        # open limit to the closed one. The wider limit is taken as open, which
        # the measurement pass confirms by comparing jaw separation and reports as
        # inverted when it is the other way round.
        open_limit, closed_limit = (lower, upper) if invert_grasp else (upper, lower)
        joints.append(
            {
                "name": joint["name"],
                "input_range": [0.0, 1.0],
                "target_range": [round(open_limit, 6), round(closed_limit, 6)],
            }
        )
    return {"joints": joints, "blockers": blockers, "findings": findings}


def _derived_output_dir() -> Path:
    """Return the per-user directory a derived grasp joint map is written to."""
    return Path(get_teleop_definition_dirs_path()).parent / _DERIVED_SUBDIRECTORY


def _write_grasp_config(path: Path, joints: Sequence[Mapping[str, Any]], mimic_names: Sequence[str]) -> None:
    """Write a derived grasp joint map.

    Args:
        path: File to write.
        joints: Joint map entries.
        mimic_names: Mimic joints on the asset, named in the header because
            listing one here would fight the solver instead of driving the grasp.
    """
    import yaml

    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as file_obj:
        file_obj.write(
            "# Grasp joint map derived from the asset's non-mimic revolute and prismatic joints.\n"
            "# 'input_range' is the normalized trigger, where 0 is open and 1 is closed.\n"
            "# 'target_range' is degrees for a revolute joint and stage linear units for a\n"
            "# prismatic one, and runs from the open limit to the closed one.\n"
            f"# Mimic joints on this asset, deliberately absent: {', '.join(mimic_names) or 'none'}.\n"
            "# PhysX drives a mimic joint from its primary joint, so naming one here fights the\n"
            "# solver and the gripper never closes.\n\n"
        )
        yaml.safe_dump({"joints": to_yaml_types(list(joints))}, file_obj, sort_keys=False, default_flow_style=False)


def _write_definition(path: Path, spec: Mapping[str, Any], asset_path: str) -> None:
    """Write a derived definition, naming companion files relative to it.

    Args:
        path: File to write.
        spec: Derived definition.
        asset_path: Value the specification's ``asset_path`` should carry, already
            named relative to this file when the asset sits beside it.
    """
    import yaml

    definition = to_yaml_types(spec)
    definition["asset_path"] = asset_path
    grasp = definition.get("grasp_controller")
    config_path = str(grasp.get("config_path", "")) if isinstance(grasp, dict) else ""
    if config_path and not config_path.startswith("builtin://") and Path(config_path).is_absolute():
        grasp["config_path"] = _definition_relative_path(config_path, path)

    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as file_obj:
        file_obj.write(
            "# Floating-gripper definition derived from a USD asset.\n"
            "# Every value was read or derived from that asset except the roll about the approach\n"
            "# axis, which only measuring a loaded gripper settles, and the controller gains, which\n"
            "# are defaults. 'provenance' records which is which.\n"
            "# Companion files are named relative to this one whenever they sit beside it, so the\n"
            "# set can be moved or checked out anywhere and still load; keep them together.\n"
            "# Review it against measure_floating_gripper_frames_async before promoting it.\n\n"
        )
        yaml.safe_dump(definition, file_obj, sort_keys=False, default_flow_style=False)


async def derive_floating_gripper_spec_async(
    asset_path: str,
    *,
    name: str | None = None,
    tcp_fraction: float = 0.6,
    roll_degrees: float = 0.0,
    invert_grasp: bool = False,
    definition_path: str | Path | None = None,
    grasp_config_path: str | Path | None = None,
) -> dict[str, Any]:
    r"""Derive a floating-gripper definition from a USD asset, without simulating it.

    Everything a definition needs that is a fact about the asset is read from the
    asset\\: the root joint the loader retargets, the base link it binds to, the
    non-mimic joints a grasp map should drive and their authored limits, the
    direction the gripper reaches along, the tool-centre-point offset in the base
    link's own units, and the two of three Euler terms that place that direction
    on target-local -Z. The third term is free roll about that axis, which decides
    which way the fingers close; it is a task decision the asset cannot imply, so
    it is left at `roll_degrees` for :func:`measure_floating_gripper_frames_async`
    to settle.

    The asset is composed on a throwaway in-memory stage, so this neither reads
    nor modifies the stage you have open and can run before anything is loaded.

    Nothing raises for a finding about the asset. An asset with no root joint, no
    drivable joint, or no movable body is reported under ``blockers`` with
    ``spec`` set to None and every fact that could still be read alongside, the
    way :func:`~isaacsim.replicator.teleop.validate_floating_gripper_spec` returns
    every problem in a draft, so one pass names everything wrong rather than
    stopping at the first thing.

    The returned ``spec`` is a definition mapping
    :func:`~isaacsim.replicator.teleop.register_floating_gripper_spec` accepts, so
    derive, register, and load compose with no definition file written. The grasp
    joint map is the exception, because the loader reads it from disk\\: one is
    written for you unless `grasp_config_path` names an existing map, and
    ``grasp_config_path`` in the report always says which file the specification
    points at.

    Args:
        asset_path: Value to author as the definition's ``asset_path``. A URI, an
            absolute local path, or a path under the Isaac assets root such as
            ``/Isaac/Robots/<vendor>/<asset>.usd``. The definition-relative form
            needs a directory to resolve against, so pass `definition_path` to use
            it.
        name: Gripper name, which the wrapper prim names are derived from.
            Defaults to the asset's file name, lowercased.
        tcp_fraction: Where between the movable bodies' near and far extents on
            the approach axis the tool centre point sits, with 0.5 their midpoint
            and 1.0 their tip.
        roll_degrees: Roll about the approach axis folded into the emitted Euler
            triple. Pass the correction
            :func:`measure_floating_gripper_frames_async` reports to close the
            loop; because the roll enters linearly, one correction is exact and a
            second measurement confirms rather than iterates.
        invert_grasp: Emit each ``target_range`` closed-to-open rather than
            open-to-closed, for an asset whose wider joint limit is its closed
            pose. The measurement pass reports which way round it is.
        definition_path: File to write the definition to, with the grasp joint map
            written beside it and named relatively so the pair stays loadable
            after being moved. Pass None to derive without writing a definition.
        grasp_config_path: Existing grasp joint map for the definition to point
            at, as an absolute path or a ``builtin://<name>`` URI. Pass None to
            have one derived and written.

    Returns:
        A report carrying ``spec``, the definition mapping, or None when
        ``blockers`` is non-empty; ``findings``, which pairs every blocker with
        the kind of gap it is; ``issues`` from the field validator run against
        it; the structural facts under ``base_link_name``, ``root_joint_name``,
        ``drive_joints``, ``mimic_joints``, ``joints``, ``rigid_bodies``,
        ``fixed_joints``, and ``articulation_roots``; the geometry under
        ``approach_axis``, ``approach_axis_label``,
        ``approach_axis_deviation_degrees``, ``tcp_translation``, ``tcp_depth``,
        ``movable_depth_span``, ``linear_unit_scale``, and ``movable_bodies``; the
        frame under ``rotation_offset_degrees`` with its
        ``round_trip_residual_degrees`` and ``approach_alignment_error_degrees``
        checks; the grasp map under ``grasp_joints``; and the paths under
        ``asset_uri``, ``definition_path``, and ``grasp_config_path``.

    Raises:
        ValueError: If `asset_path` is empty or resolves to nothing, or if
            `tcp_fraction` is not a number.
        RuntimeError: If the assets root cannot be resolved, or the asset resolves
            but cannot be opened as a USD layer or referenced. None of those are
            findings about the gripper.

    Example:

    .. code-block:: python

        >>> import asyncio
        >>> from isaacsim.replicator.teleop import (
        ...     derive_floating_gripper_spec_async,
        ...     register_floating_gripper_spec,
        ... )

        >>> report = asyncio.ensure_future(
        ...     derive_floating_gripper_spec_async(
        ...         "/Isaac/Robots/Schunk/egu_50/schunk_egu_50.usd", name="egu50"
        ...     )
        ... )  # doctest: +NO_CHECK
        >>> register_floating_gripper_spec(report["spec"])  # doctest: +NO_CHECK
        'egu50'
    """
    started = time.perf_counter()
    authored = str(asset_path).strip()
    if not authored:
        raise ValueError("Floating-gripper 'asset_path' is empty")
    gripper_name = str(name).strip().lower() if name else Path(authored).stem.lower()
    if not gripper_name:
        raise ValueError(f"No gripper name could be derived from asset_path '{authored}'; pass one as 'name'")

    base_dir = None if definition_path is None else Path(definition_path).expanduser().parent
    asset_uri = await resolve_floating_gripper_asset_path_async(authored, base_dir=base_dir)
    stage = _compose_asset_stage(asset_uri, root_path=_SURVEY_ROOT)

    survey = _survey_asset(stage, _SURVEY_ROOT)
    report: dict[str, Any] = {
        "name": gripper_name,
        "asset_path": authored,
        "asset_uri": asset_uri,
        "spec": None,
        "blockers": list(survey.pop("blockers")),
        "findings": list(survey.pop("findings")),
        "issues": [],
        "definition_path": None,
        "grasp_config_path": None,
        **survey,
    }

    if report["base_link_name"] is not None:
        geometry = _measure_asset_geometry(stage, _SURVEY_ROOT, survey, tcp_fraction)
        report["blockers"] += geometry.pop("blockers")
        report["findings"] += geometry.pop("findings")
        report.update(geometry)

    grasp = derive_grasp_joints(survey["drive_joints"], invert_grasp)
    report["blockers"] += grasp["blockers"]
    report["findings"] += grasp["findings"]
    report["grasp_joints"] = grasp["joints"]
    report["invert_grasp"] = bool(invert_grasp)

    if "approach_axis" in report:
        frame = _derive_rotation_offset(report["approach_axis"], roll_degrees)
        report.update(frame)
    if report["blockers"]:
        report["elapsed_seconds"] = time.perf_counter() - started
        return report

    resolved_definition_path = None if definition_path is None else Path(definition_path).expanduser()
    if grasp_config_path is not None:
        resolved_grasp_path = str(grasp_config_path)
    else:
        grasp_directory = _derived_output_dir() if resolved_definition_path is None else resolved_definition_path.parent
        grasp_file = grasp_directory / f"{gripper_name}_grasp.yaml"
        _write_grasp_config(grasp_file, report["grasp_joints"], [joint["name"] for joint in survey["mimic_joints"]])
        resolved_grasp_path = str(grasp_file)
    report["grasp_config_path"] = resolved_grasp_path

    spec: dict[str, Any] = {
        "name": gripper_name,
        "asset_path": authored,
        "root_xform_name": f"{gripper_name}_root_xform",
        "rigid_root_name": f"{gripper_name}_rigid_root",
        "gripper_prim_name": gripper_name,
        "base_link_name": report["base_link_name"],
        "root_joint_name": report["root_joint_name"],
        "tcp": {
            "parent_link": report["base_link_name"],
            "prim_name": "Tcp",
            "translation": list(report["tcp_translation"]),
            "linear_unit_scale": report["linear_unit_scale"],
        },
        "floating_controller": {
            "position_kp": 20.0,
            "position_kd": 0.5,
            "orientation_kp": 20.0,
            "orientation_kd": 0.2,
            "rotation_offset_degrees": list(report["rotation_offset_degrees"]),
            "approach_axis": list(report["approach_axis"]),
        },
        "grasp_controller": {"config_path": resolved_grasp_path},
        "provenance": {
            "derived_from": authored,
            "derived_by": "derive_floating_gripper_spec_async",
            "base_link_name": "read from the asset's root joint",
            "root_joint_name": "read from the asset",
            "tcp.translation": f"derived, at {float(tcp_fraction):g} of the movable bodies' span",
            "tcp.linear_unit_scale": "read from the base link's transform",
            "floating_controller.approach_axis": "derived from the movable bodies' centroid",
            "floating_controller.rotation_offset_degrees": (
                f"derived alignment with a {float(roll_degrees):g} deg roll about the approach axis"
            ),
            "floating_controller gains": _UNTUNED_GAINS_NOTE,
            "grasp_controller.joints": "read from the asset's non-mimic joints and their authored limits",
        },
    }
    report["issues"] = validate_floating_gripper_spec(spec)
    report["spec"] = spec

    if resolved_definition_path is not None:
        relative_asset = authored
        if not authored.startswith("builtin://") and Path(authored).is_absolute():
            relative_asset = _definition_relative_path(authored, resolved_definition_path)
        _write_definition(resolved_definition_path, spec, relative_asset)
        report["definition_path"] = str(resolved_definition_path)

    report["elapsed_seconds"] = time.perf_counter() - started
    return report


def _largest_rigid_body(stage: Usd.Stage, gripper_path: str, rigid_bodies: Sequence[str]) -> str | None:
    """Name the bulkiest rigid body in a gripper asset.

    An asset with no root joint states no base link, so the housing has to be
    guessed before its linear unit scale or its jaw geometry can be read. The
    bulkiest body is the housing on every asset in the library, and the guess is
    reported as inferred because a repair authors the real joint against the
    definition's own ``base_link_name`` rather than against this.

    Args:
        stage: Stage holding the resolved gripper reference.
        gripper_path: Prim path of the gripper.
        rigid_bodies: Rigid-body paths relative to the gripper prim.

    Returns:
        The bulkiest body's relative path, or None when the asset has none.
    """
    if not rigid_bodies:
        return None
    cache = bounds_utils.create_bbox_cache()

    def volume(relative: str) -> float:
        box = np.asarray(
            bounds_utils.compute_aabb(stage.GetPrimAtPath(f"{gripper_path}/{relative}"), bbox_cache=cache),
            dtype=np.float64,
        )
        return float(np.prod(np.maximum(box[3:] - box[:3], 0.0)))

    return max(rigid_bodies, key=volume)


def _classify_attach_readiness(findings: Sequence[Mapping[str, Any]], survey: Mapping[str, Any]) -> dict[str, Any]:
    """Separate the attach gaps a repair fills from the ones nothing at this layer fills.

    Three of the things a floating attach needs are authoring conventions rather
    than asset properties, so an asset that omits them is completed by
    :func:`~isaacsim.replicator.teleop.repair_floating_gripper_asset` rather than
    rejected. Everything else in a survey is a property of the asset, and saying
    which is which is the whole value of running this before a load.

    Args:
        findings: Survey findings, each pairing a ``kind`` with its message.
        survey: Facts from :func:`_survey_asset`.

    Returns:
        A ``repair`` block naming each fix and whether it is needed, ``issues``
        holding the findings no repair addresses, their ``issue_kinds``, and
        ``attachable``, which is False only for a finding that stops the loader
        binding the asset to a floating body at all.
    """
    kinds = {finding["kind"] for finding in findings}
    root_joint = survey.get("root_joint_name")
    articulation_roots = set(survey.get("articulation_roots") or ())
    drive_candidates = survey.get("drive_joints") or ()
    attachable = not kinds.intersection(_ATTACH_BLOCKING_FINDING_KINDS)

    # An attachable asset carries its articulation root on the root joint the
    # loader retargets, which is where every gripper in the library that attaches
    # as shipped puts it. A root anywhere else nests one articulation inside
    # another, and the result reports a plausible tracking error while nothing
    # physically moves.
    #
    # No fix is offered for an asset that cannot attach at all. A repair supplies
    # an authoring convention, and there is no convention that turns a visual mesh
    # into an articulation.
    repair: dict[str, Any] = {
        "root_joint": attachable and root_joint is None,
        "articulation_root": attachable and (root_joint is None or articulation_roots != {root_joint}),
        "drives": attachable and bool(drive_candidates) and not any(joint["has_drive"] for joint in drive_candidates),
    }
    repair["needed"] = any(repair.values())
    repair["actions"] = [
        message
        for needed, message in (
            (repair["root_joint"], "author a UsdPhysics.FixedJoint at '<gripper>/root_joint' targeting the base link"),
            (repair["articulation_root"], "move the articulation root onto that joint"),
            (repair["drives"], "apply UsdPhysics.DriveAPI to the non-mimic revolute and prismatic joints"),
        )
        if needed
    ]
    return {
        "repair": repair,
        "issues": [finding["message"] for finding in findings if finding["kind"] not in _REPAIRABLE_FINDING_KINDS],
        "issue_kinds": sorted(kinds - _REPAIRABLE_FINDING_KINDS),
        "attachable": attachable,
    }


async def inspect_gripper_asset_async(
    asset_path: str,
    *,
    base_dir: str | Path | None = None,
    tcp_fraction: float = 0.6,
) -> dict[str, Any]:
    r"""Report what a USD asset does and does not have for a floating attach, without simulating it.

    This is the first thing to run on a candidate gripper and the cheapest, which
    is why it is worth running even though a later stage re-reads most of what it
    finds\\: most candidate assets fail here, and discovering a missing rigid body
    after loading physics wastes the expensive part of the loop. It is the
    end-effector counterpart of
    :func:`~isaacsim.replicator.teleop.inspect_mobile_base`, and like it, nothing
    raises for a finding about the asset.

    The asset is composed on a throwaway in-memory stage, so this neither reads
    nor modifies the stage you have open and can run before anything is loaded.

    The report's load-bearing distinction is ``repair`` against ``issues``. Three
    of the things an attach needs - a fixed root joint directly under the asset
    root, the articulation root on that joint, and a drive on each non-mimic
    joint - are authoring conventions, so an asset that omits them is completed
    by :func:`~isaacsim.replicator.teleop.repair_floating_gripper_asset` and
    persisted by
    :func:`~isaacsim.replicator.teleop.save_floating_gripper_overlay_async`.
    Everything under ``issues`` is a property of the asset instead, and no
    authoring this layer can do addresses it.

    ``attachable`` and ``configurable`` are reported separately because they fail
    apart. An asset with no rigid body attaches to nothing, so it is neither. An
    asset whose joint limits are unbounded attaches perfectly well and still
    carries no grasp joint map, because a map takes a normalized input onto a
    bounded target range. Vendor folders ship both variants under near-identical
    names, so collapsing the two would make the choice between them invisible.

    Args:
        asset_path: Asset to survey. A URI, an absolute local path, or a path
            under the Isaac assets root such as
            ``/Isaac/Robots/<vendor>/<asset>.usd``.
        base_dir: Directory a definition-relative `asset_path` is resolved
            against.
        tcp_fraction: Where between the movable bodies' near and far extents on
            the approach axis a tool centre point would sit, matching
            :func:`derive_floating_gripper_spec_async` so the reported offset is
            the one that stage would emit.

    Returns:
        ``attachable``, whether the loader can bind the asset to a floating body
        at all, and ``configurable``, whether a definition can be derived from it,
        which is False when ``issues`` is non-empty; the ``repair`` block and its
        ``actions``; ``issues`` and ``issue_kinds``; the structural facts under
        ``root_joint_name``, ``base_link_name``, ``base_link_inferred``,
        ``articulation_roots``, ``fixed_joints``, ``rigid_bodies``,
        ``movable_bodies``, ``joints``, ``drive_joints``, and ``mimic_joints``,
        each joint carrying its ``kind``, its ``unit``, its authored limits, and
        whether it ``has_drive`` and ``is_mimic``; the joint-map candidates under
        ``grasp_joints``; the units under ``linear_unit_scale`` and
        ``meters_per_unit``; the geometry under ``approach_axis``,
        ``approach_axis_label``, ``tcp_translation``, and ``asset_extents``; and
        ``findings``, pairing every blocker with its kind.

    Raises:
        ValueError: If `asset_path` is empty or resolves to nothing.
        RuntimeError: If the assets root cannot be resolved, or the asset
            resolves but cannot be opened as a USD layer or referenced. None of
            those are findings about the gripper.

    Example:

    .. code-block:: python

        >>> import asyncio
        >>> from isaacsim.replicator.teleop import inspect_gripper_asset_async

        >>> report = asyncio.ensure_future(
        ...     inspect_gripper_asset_async("/Isaac/Robots/Robotiq/Hand-E/Robotiq_Hand_E_base.usd")
        ... )  # doctest: +NO_CHECK
        >>> report["repair"]["actions"]  # doctest: +NO_CHECK
        ["author a UsdPhysics.FixedJoint at '<gripper>/root_joint' targeting the base link"]
    """
    started = time.perf_counter()
    authored = str(asset_path).strip()
    if not authored:
        raise ValueError("Floating-gripper 'asset_path' is empty")

    resolved_base_dir = None if base_dir is None else Path(base_dir).expanduser()
    asset_uri = await resolve_floating_gripper_asset_path_async(authored, base_dir=resolved_base_dir)
    stage = _compose_asset_stage(asset_uri, root_path=_SURVEY_ROOT)

    survey = _survey_asset(stage, _SURVEY_ROOT)
    findings = list(survey.pop("findings"))
    survey.pop("blockers")

    # An asset with no root joint states no base link, so one is inferred to keep
    # the unit scale and the jaw geometry readable at this stage. Every Robotiq
    # gripper in the library is in that class, and the linear unit scale is the
    # reading a caller most needs before writing a `tcp.translation`.
    base_link_inferred = survey["base_link_name"] is None and bool(survey["rigid_bodies"])
    if base_link_inferred:
        survey["base_link_name"] = _largest_rigid_body(stage, _SURVEY_ROOT, survey["rigid_bodies"])

    report: dict[str, Any] = {
        "asset_path": authored,
        "asset_uri": asset_uri,
        "base_link_inferred": base_link_inferred,
        **survey,
    }
    if survey["base_link_name"] is not None:
        geometry = _measure_asset_geometry(stage, _SURVEY_ROOT, survey, tcp_fraction)
        geometry.pop("blockers")
        findings += geometry.pop("findings")
        report.update(geometry)

    # Whether the authored limits can carry a normalized joint map is a fact
    # about the asset and free to read here, and it is the finding that separates
    # the two variants a vendor folder ships under near-identical names.
    grasp = derive_grasp_joints(survey["drive_joints"], False)
    findings += grasp["findings"]
    report["grasp_joints"] = grasp["joints"]

    cache = bounds_utils.create_bbox_cache()
    extents = np.asarray(
        bounds_utils.compute_aabb(stage.GetPrimAtPath(_SURVEY_ROOT), bbox_cache=cache), dtype=np.float64
    )
    report["asset_extents"] = tuple(float(value) for value in np.maximum(extents[3:] - extents[:3], 0.0))

    report.update(_classify_attach_readiness(findings, survey))
    report["findings"] = findings
    report["configurable"] = not report["issues"]
    report["elapsed_seconds"] = time.perf_counter() - started
    return report


def _jaw_prim_paths(gripper_path: str, base_link_path: str) -> list[str]:
    """Return a gripper's movable jaw bodies.

    Args:
        gripper_path: Prim path of the gripper.
        base_link_path: Prim path of the base link, which is not a jaw.

    Returns:
        Prim paths of every rigid body under the gripper except the base link.
    """
    bodies = _gripper_subtree(
        stage_utils.get_current_stage(),
        gripper_path,
        lambda prim: prim.HasAPI(UsdPhysics.RigidBodyAPI),
    )
    return [str(prim.GetPath()) for prim in bodies if str(prim.GetPath()) != base_link_path]


def _jaw_geometry(jaw_paths: Sequence[str]) -> dict[str, Any]:
    """Measure the jaw bodies' midpoint, separation, and separation axis in world.

    Args:
        jaw_paths: Prim paths of the movable jaw bodies.

    Returns:
        The jaws' world ``midpoint``, centroid ``separation`` and ``axis``, their
        individual ``centres`` and ``aabbs``, and the indices of the widest
        ``pair``.
    """
    cache = bounds_utils.create_bbox_cache()
    aabbs = [
        np.asarray(bounds_utils.compute_aabb(path, bbox_cache=cache, space="world"), dtype=np.float64)
        for path in jaw_paths
    ]
    centres = [(aabb[:3] + aabb[3:]) / 2.0 for aabb in aabbs]
    # The widest pair spans the jaws; any extra bodies are brackets riding along.
    pair = max(
        ((i, j) for i in range(len(centres)) for j in range(i + 1, len(centres))),
        key=lambda candidate: float(np.linalg.norm(centres[candidate[0]] - centres[candidate[1]])),
    )
    separation = centres[pair[1]] - centres[pair[0]]
    return {
        "midpoint": np.mean(centres, axis=0),
        "separation": float(np.linalg.norm(separation)),
        "axis": _unit(separation),
        "centres": centres,
        "aabbs": aabbs,
        # Carried so a face probe can tell which jaw a hit belongs to. A gap read
        # between two jaws is only a gap when both surfaces behind it are theirs.
        "paths": [str(path) for path in jaw_paths],
        "pair": pair,
    }


def _box_clear_gap(geometry: Mapping[str, Any], axis: Sequence[float]) -> float:
    """Measure the opening between the two jaws' bounding boxes along the jaw axis.

    This is a bound on the opening rather than the opening, and the name says so
    because a field that claims a face measurement while carrying a box one is
    the failure this function was extracted from. A bounding box includes a
    finger's mounting bracket, and a bracket that crosses the centre line tens of
    millimetres from the pads puts a jaw's box where the other jaw is while their
    faces are nowhere near each other. Measured on the Robotiq Hand-E the two
    readings differ by a factor of three.

    It is kept because it is free and because it is the second observation the
    probed gap is reported against, which is what puts the size of the error on
    record per asset rather than leaving it to be rediscovered.

    Args:
        geometry: Jaw geometry from :func:`_jaw_geometry`.
        axis: Jaw separation axis.

    Returns:
        Distance between the jaws' bounding boxes along the axis. Negative when
        the two boxes overlap, which is a bracket crossing the centre line as
        often as it is a jaw pair that interleaves.
    """
    direction = _unit(axis)
    intervals = []
    for index in geometry["pair"]:
        projections = _aabb_corners(geometry["aabbs"][index]) @ direction
        intervals.append((float(projections.min()), float(projections.max())))
    lower, upper = sorted(intervals, key=lambda interval: interval[0])
    return upper[0] - lower[1]


def _perpendicular_basis(axis: Sequence[float]) -> tuple[np.ndarray, np.ndarray]:
    """Return two unit directions that span the plane normal to an axis.

    Args:
        axis: Direction the plane is normal to.

    Returns:
        Two orthonormal directions perpendicular to `axis` and to each other.
    """
    direction = _unit(axis)
    # Seeded from whichever world axis the direction is furthest from, so the
    # cross product is never near-degenerate and the basis is reproducible.
    seed = np.zeros(3, dtype=np.float64)
    seed[int(np.argmin(np.abs(direction)))] = 1.0
    first = _unit(np.cross(direction, seed))
    return first, _unit(np.cross(direction, first))


def _physx_ray_caster() -> Any | None:
    """Return a callable that reports every collider a ray passes through, or None.

    The colliders rather than the authored meshes are what a probe has to read,
    because a collider approximation can silently differ from the geometry it was
    authored from - PhysX refuses a triangle mesh on a dynamic body and falls back
    to a convex hull, which fills a concave finger's recess. A ray answers the
    question the simulation itself would answer.

    Returns:
        A callable taking an origin, a direction and a distance and returning the
        rigid body path, collider path and distance of every hit along the ray,
        or None while no physics scene query is available.
    """
    try:
        import carb
        from omni.physx import get_physx_scene_query_interface

        query = get_physx_scene_query_interface()
    except Exception:
        return None
    if query is None:
        return None

    def cast(origin: Sequence[float], direction: Sequence[float], distance: float) -> list[tuple[str, str, float]]:
        hits: list[tuple[str, str, float]] = []

        def report(hit: Any) -> bool:
            hits.append((str(hit.rigid_body), str(hit.collision), float(hit.distance)))
            # Keep traversing: a ray that stops at its first hit reports the
            # nearest jaw's outer surface and never reaches the facing one.
            return True

        try:
            query.raycast_all(
                carb.Float3(*(float(value) for value in origin)),
                carb.Float3(*(float(value) for value in direction)),
                float(distance),
                report,
            )
        except Exception:
            return []
        return hits

    return cast


def _hits_jaw(hit: tuple[str, str, float], jaw_path: str) -> bool:
    """Decide whether one ray hit landed on a given jaw body.

    Args:
        hit: Rigid body path, collider path and distance of one hit.
        jaw_path: Prim path of the jaw body.

    Returns:
        Whether the hit belongs to that jaw or to geometry beneath it.
    """
    body, collider, _distance = hit
    return body == jaw_path or collider == jaw_path or collider.startswith(f"{jaw_path}/")


def _probe_face_gap(
    geometry: Mapping[str, Any],
    axis: Sequence[float],
    *,
    cast: Any | None = None,
    samples: int = _FACE_PROBE_SAMPLES,
) -> dict[str, Any]:
    r"""Measure the clear opening between the two jaws by probing their faces.

    The opening a gripper offers is the distance between the surfaces that face
    each other, and only where they face each other. Bounding boxes answer a
    different question\\: a box spans a finger's mounting bracket as readily as
    its pad, so a bracket crossing the centre line reports an opening the pads
    never approach and an overlap that never happens.

    Two rays per probe line settle it, cast from outside the jaw pair in opposite
    directions along the jaw axis. Each ray's first hit on the jaw it approaches
    is that jaw's facing surface, so the pair of them brackets the clear space
    between the two faces at that point in the section.

    A line counts only where both rays found their jaw, and that condition is
    what excludes the brackets. Two brackets that pass each other do so at
    different points in the section, so no line sees both, and a bracket opposite
    empty space bounds nothing. The reported gap is the narrowest over the lines
    that do oppose, because the narrowest is what stops the jaws.

    Args:
        geometry: Jaw geometry from :func:`_jaw_geometry`.
        axis: Jaw separation axis.
        cast: Ray caster to probe with, taking an origin, a direction and a
            distance. Pass None to use the physics scene's own.
        samples: Probe lines per perpendicular direction.

    Returns:
        Whether the gap is ``measurable`` and the ``gap`` itself, the
        ``widest_gap`` and ``median_gap`` across the opposed lines, how many
        ``opposed_lines`` of ``probe_lines`` found both faces, the ``band``
        the two jaws oppose over and its ``band_offset`` from the jaw pair's
        midpoint, and a ``reason`` when nothing was measurable.
    """
    direction = np.asarray(axis, dtype=np.float64)
    length = float(np.linalg.norm(direction))
    if direction.shape != (3,) or not np.isfinite(direction).all() or not math.isfinite(length) or length < 1e-8:
        return {
            "measurable": False,
            "reason": "the jaws supplied no finite separation axis; check joint motion before probing their faces",
            "gap": float("nan"),
            "opposed_lines": 0,
            "probe_lines": 0,
        }
    direction /= length
    caster = _physx_ray_caster() if cast is None else cast
    if caster is None:
        return {
            "measurable": False,
            "reason": "no physics scene query is available, so the jaw faces cannot be probed",
            "gap": float("nan"),
            "opposed_lines": 0,
            "probe_lines": 0,
        }

    first, second = geometry["pair"]
    # Ordered along the axis so near and far are directions rather than indices,
    # which is what makes each ray's first hit on its jaw a facing surface.
    if float(np.dot(geometry["centres"][first], direction)) > float(np.dot(geometry["centres"][second], direction)):
        first, second = second, first
    near_path, far_path = geometry["paths"][first], geometry["paths"][second]
    corners = [_aabb_corners(np.asarray(geometry["aabbs"][index], dtype=np.float64)) for index in (first, second)]

    # The section the two jaws share is the only place they can oppose, so the
    # probe grid covers that rather than either jaw's own extent.
    across, along = _perpendicular_basis(direction)
    region = []
    for perpendicular in (across, along):
        spans = [_projected_span(box, perpendicular) for box in corners]
        lower, upper = max(span[0] for span in spans), min(span[1] for span in spans)
        if upper < lower:
            return {
                "measurable": False,
                "reason": (
                    "the two jaw bodies share no cross-section perpendicular to the jaw axis, so no point on "
                    "either one faces the other and there is no opening between them to measure"
                ),
                "gap": float("nan"),
                "opposed_lines": 0,
                "probe_lines": 0,
            }
        region.append((lower, upper))

    axis_spans = [_projected_span(box, direction) for box in corners]
    low, high = min(span[0] for span in axis_spans), max(span[1] for span in axis_spans)
    centre = (low + high) / 2.0
    standoff = max((high - low) / 2.0, 1.0e-6) * (1.0 + _FACE_PROBE_STANDOFF)

    count = max(int(samples), 2)
    gaps: list[float] = []
    opposed: list[tuple[float, float]] = []
    for offset_across in np.linspace(region[0][0], region[0][1], count):
        for offset_along in np.linspace(region[1][0], region[1][1], count):
            point = direction * centre + across * float(offset_across) + along * float(offset_along)
            forward = caster(point - direction * standoff, direction, 2.0 * standoff)
            backward = caster(point + direction * standoff, -direction, 2.0 * standoff)
            far = [hit[2] for hit in forward if _hits_jaw(hit, far_path)]
            near = [hit[2] for hit in backward if _hits_jaw(hit, near_path)]
            if not far or not near:
                continue
            gaps.append((centre - standoff + min(far)) - (centre + standoff - min(near)))
            opposed.append((float(offset_across), float(offset_along)))

    probe_lines = count * count
    if not gaps:
        return {
            "measurable": False,
            "reason": (
                f"none of the {probe_lines} probe lines across the jaw pair's shared section found a surface on "
                "both jaws, so the two never face each other and no opening between them is measurable"
            ),
            "gap": float("nan"),
            "opposed_lines": 0,
            "probe_lines": probe_lines,
        }

    midpoint = np.asarray(geometry["midpoint"], dtype=np.float64)
    coordinates = np.asarray(opposed, dtype=np.float64)
    band = coordinates.max(axis=0) - coordinates.min(axis=0)
    band_centre = (coordinates.max(axis=0) + coordinates.min(axis=0)) / 2.0
    midpoint_coordinates = np.array([float(np.dot(midpoint, across)), float(np.dot(midpoint, along))])
    return {
        "measurable": True,
        "reason": None,
        # The narrowest opposed line, because that is where the jaws meet first
        # and therefore what an object between them is stopped by.
        "gap": float(np.min(gaps)),
        "widest_gap": float(np.max(gaps)),
        "median_gap": float(np.median(gaps)),
        "opposed_lines": len(gaps),
        "probe_lines": probe_lines,
        "band": (float(band[0]), float(band[1])),
        "band_offset": tuple(float(value) for value in (band_centre - midpoint_coordinates)),
    }


def _kinematic_jaw_axis(opened: Mapping[str, Any], closed: Mapping[str, Any]) -> np.ndarray:
    """Derive the jaw separation axis from how far each jaw travelled.

    Differencing the two jaws' centroids gives an axis skewed by whatever
    asymmetric brackets each jaw body's bounding box happens to include.
    Differencing one jaw's centroid between the open and closed states instead
    measures pure travel, and the bracket geometry cancels because it is the same
    body in both states.

    Args:
        opened: Jaw geometry with the jaws commanded open.
        closed: Jaw geometry with the jaws commanded closed.

    Returns:
        Unit jaw separation axis in world coordinates.
    """
    first, second = opened["pair"]
    travel = [
        np.asarray(opened["centres"][index], dtype=np.float64) - np.asarray(closed["centres"][index], dtype=np.float64)
        for index in (first, second)
    ]
    return _unit(travel[1] - travel[0])


def _roll_correction(
    approach_axis: Sequence[float],
    jaw_axis: Sequence[float],
    desired_axis: Sequence[float],
) -> float:
    """Return how far the jaw axis sits from a desired direction, about the approach axis.

    The jaw axis is perpendicular to the approach axis, so both lie in the plane
    normal to it, and measuring the angle inside that plane gives the offset
    directly. The jaw axis has no inherent sign, because either jaw can be the
    first, so the result is folded onto a half turn.

    This is the measured offset rather than the roll that removes it. Which sign
    of roll removes it depends on the asset's axes, so a caller closing the loop
    tries the measured sign and its negation and keeps whichever leaves the
    smaller residual.

    Args:
        approach_axis: Measured world approach axis.
        jaw_axis: Measured world jaw separation axis.
        desired_axis: World direction the jaws should close along.

    Returns:
        Signed angle in degrees, in the half-open interval from -90 to 90.

    Raises:
        ValueError: If `desired_axis` is parallel to `approach_axis`, so the jaws
            would have to close along the direction they point.
    """
    normal = _unit(approach_axis)
    desired = _unit(desired_axis)
    # Test the angle rather than the projected length: a near-parallel desired
    # axis leaves a residual whose direction is numerical noise but whose norm can
    # still pass a magnitude threshold, which silently yields a meaningless
    # correction.
    if abs(float(np.dot(desired, normal))) > 0.999:
        raise ValueError(
            f"desired_jaw_axis {tuple(round(float(value), 4) for value in desired)} is parallel to the measured "
            f"approach axis {tuple(round(float(value), 4) for value in normal)}, so the jaws would have to close "
            "along the direction they point"
        )
    reference = _unit(desired - normal * float(np.dot(desired, normal)))
    orthogonal = np.cross(normal, reference)
    jaw = _unit(np.asarray(jaw_axis, dtype=np.float64) - normal * float(np.dot(jaw_axis, normal)))
    angle = float(np.degrees(np.arctan2(float(np.dot(jaw, orthogonal)), float(np.dot(jaw, reference)))))
    while angle > 90.0:
        angle -= 180.0
    while angle <= -90.0:
        angle += 180.0
    return angle


def _read_world_pose(prim_path: str) -> tuple[np.ndarray, np.ndarray]:
    """Read a prim's composed world position and rotation.

    Args:
        prim_path: Prim path to read.

    Returns:
        World position and rotation matrix.
    """
    positions, orientations = XformPrim(prim_path).get_world_poses()
    position = np.asarray(positions.numpy(), dtype=np.float64).reshape(-1, 3)[0]
    orientation = np.asarray(orientations.numpy(), dtype=np.float64).reshape(-1, 4)[0]
    rotation = transform_utils.quaternion_to_rotation_matrix(orientation, dtype=wp.float64, device="cpu").numpy()
    return position, rotation


def _read_simulated_position(prim_path: str) -> np.ndarray | None:
    """Read a rigid body's simulated world position.

    Args:
        prim_path: Prim path of the rigid body.

    Returns:
        World position, or None while the body cannot be read as a simulated
        rigid body.
    """
    try:
        simulation = SimulationManager.get_physics_simulation_view()
        if simulation is None:
            return None
        # Read the existing body directly: RigidPrim construction can author missing
        # physics schemas, and its USD fallback is not evidence of simulated motion.
        body = simulation.create_rigid_body_view(prim_path)
        transforms = np.asarray(body.get_transforms().numpy(), dtype=np.float64)
        if transforms.shape != (1, 7) or not np.all(np.isfinite(transforms)):
            return None
        return transforms[0, :3].copy()
    except Exception:
        return None


def _classify_jaw_travel(approach_dot_jaw: float, parallel_jaw_tolerance: float) -> str:
    """Classify how jaw travel sits relative to the approach axis.

    Args:
        approach_dot_jaw: Dot product of the measured approach and jaw axes.
        parallel_jaw_tolerance: Magnitude above which travel is along the approach
            axis rather than across it.

    Returns:
        One of ``parallel_jaw``, ``ill_conditioned``, or ``not_parallel_jaw``.
    """
    magnitude = abs(float(approach_dot_jaw))
    if magnitude > float(parallel_jaw_tolerance):
        return "not_parallel_jaw"
    if magnitude > _ROLL_CONDITIONING_TOLERANCE:
        return "ill_conditioned"
    return "parallel_jaw"


def _classify_opening(
    open_gap: float,
    closed_gap: float,
    stroke: float,
    minimum_graspable_width: float,
    gap_source: str = _GAP_FROM_BOXES,
) -> dict[str, Any]:
    """Decide what a gripper can hold, and why it can hold nothing.

    What a gripper holds is the clear gap between its open jaw faces, not its
    stroke, which over-reports the gap and sometimes by a factor of ten. Where no
    gap can be read at all the stroke is the only available bound, and the basis
    the width came from is reported with it, because a width labelled as a face
    measurement while carrying a bounding-box one anchored months of wrong
    diagnosis on one asset.

    A gripper whose jaws stop short of each other has a *minimum* object size as
    well as a maximum, and it is the closed opening. For jaws that meet it is
    zero, which is why it never had to be named until an asset whose pads stop
    50 mm apart was measured properly.

    Two limitations stop a gripper holding anything, and they are independent, so
    reading one gate for both reports the wrong one. A gripper whose jaws travel
    further than the gap they leave has to pass them through each other to close,
    so an object between them is passed rather than pinched however wide that gap
    is, which is what an asset shipped as bare base jaws with no customer fingers
    does. A gripper whose jaws do meet can still be too small for the object.

    Comparing the open gap against the stroke is what separates those two, rather
    than asking whether the closed jaw boxes overlap. Jaws that swing rather than
    slide carry knuckles across the centre line, so their closed boxes overlap
    while their fingers meet exactly as intended.

    Args:
        open_gap: Clear gap between the jaw faces with the jaws commanded open.
        closed_gap: Clear gap between the jaw faces with the jaws commanded
            closed, reported as an overlap and not read as a verdict.
        stroke: Jaw travel between the open and closed poses.
        minimum_graspable_width: Opening below which no object worth grasping fits.
        gap_source: Where the two gaps were read from, which decides the basis
            the reported width claims.

    Returns:
        The ``graspable_width`` and the ``graspable_width_basis`` it came from,
        whether ``gap_measurable`` and whether the jaws ``jaws_overtravel`` with
        the ``jaws_overtravel_floor`` they were compared against and their
        ``closed_overlap``, the ``minimum_object_width`` the closed opening
        imposes and whether that is a real ``has_minimum_object_size``, whether
        the gripper is ``graspable``, a ``graspable_finding`` naming which
        limitation applies when it is not, and the ``suggested_object_width`` a
        test object should be sized to.
    """
    measurable = open_gap > 0.0
    width = float(open_gap if measurable else stroke)
    # Only claimed for jaws whose faces are genuinely apart when open, since a gap
    # that is not measurable at all bounds nothing.
    overtravel_floor = float(stroke) * (1.0 - _JAW_OVERTRAVEL_MARGIN)
    overtravel = measurable and open_gap < overtravel_floor
    fits = width >= float(minimum_graspable_width)
    # Jaws that stop short of each other cannot reach an object narrower than the
    # opening they stop at, however far they travel.
    minimum_object = max(0.0, float(closed_gap)) if measurable else 0.0
    result: dict[str, Any] = {
        "graspable_width": width,
        "graspable_width_basis": _GAP_BASIS[gap_source] if measurable else "jaw stroke",
        "graspable_width_source": gap_source if measurable else "jaw stroke",
        "minimum_graspable_width": float(minimum_graspable_width),
        "gap_measurable": measurable,
        "jaws_overtravel": overtravel,
        "jaws_overtravel_floor": overtravel_floor,
        "closed_overlap": max(0.0, -float(closed_gap)),
        "minimum_object_width": minimum_object,
        "has_minimum_object_size": minimum_object >= float(minimum_graspable_width),
        "graspable": fits and not overtravel,
        "graspable_finding": None,
        "suggested_object_width": None,
    }
    if result["graspable"]:
        # Sized to close onto the object rather than merely to clear it, and never
        # below the opening the jaws stop at, which nothing narrower can reach.
        result["suggested_object_width"] = max(
            float(minimum_graspable_width), minimum_object, round(width * _TEST_OBJECT_GAP_FRACTION, 3)
        )
        return result

    if overtravel:
        result["graspable_finding"] = (
            f"the jaws travel {stroke * 1000.0:.1f} mm but leave only {open_gap * 1000.0:.1f} mm between their "
            f"faces, overlapping by {result['closed_overlap'] * 1000.0:.1f} mm once closed, so they pass each "
            "other rather than meeting at a common point and an object between them is passed rather than "
            "pinched. This is the signature of an asset shipped as bare base jaws with no customer fingers bolted "
            "on; add finger geometry to the jaw bodies"
        )
    else:
        result["graspable_finding"] = (
            f"the jaws admit {width * 1000.0:.1f} mm and travel {stroke * 1000.0:.1f} mm, so they do meet and this "
            "is a small gripper built for small parts rather than a misconfigured one. Use it on an object sized "
            "to the gap, or pick a larger gripper"
        )
    return result


def _measure_side_frames(
    context: Mapping[str, Any],
    side: str,
    opened: Mapping[str, Any],
    closed: Mapping[str, Any],
    jaw_paths: Sequence[str],
    *,
    desired_jaw_axis: Sequence[float] | None,
    parallel_jaw_tolerance: float,
    minimum_graspable_width: float,
) -> dict[str, Any]:
    """Assemble one gripper's measurements from its open and closed jaw geometry.

    Args:
        context: Context from
            :func:`~isaacsim.replicator.teleop.setup_floating_gripper_controllers_async`.
        side: Controller side being measured.
        opened: Jaw geometry with the jaws commanded open.
        closed: Jaw geometry with the jaws commanded closed.
        jaw_paths: Prim paths of the movable jaw bodies.
        desired_jaw_axis: World direction the jaws should close along, or None to
            use a horizontal direction perpendicular to the measured approach axis.
        parallel_jaw_tolerance: Magnitude of the approach-jaw dot product above
            which no roll is derived.
        minimum_graspable_width: Opening below which nothing can be grasped.

    Returns:
        One side's measurements.
    """
    paths = context["paths"][side]
    spec = get_floating_gripper_spec(context["assignments"][side])
    base_position, base_rotation = _read_world_pose(paths["base_link"])
    tcp_position, _ = _read_world_pose(paths["tcp"])

    approach = _unit(opened["midpoint"] - base_position)
    _, approach_label, approach_deviation = _principal_axis(approach)
    jaw_axis = _kinematic_jaw_axis(opened, closed)
    _, jaw_label, jaw_deviation = _principal_axis(jaw_axis)

    approach_dot_jaw = float(np.dot(approach, jaw_axis))
    regime = _classify_jaw_travel(approach_dot_jaw, parallel_jaw_tolerance)

    stroke = opened["separation"] - closed["separation"]
    # Both readings are kept whichever one the verdict uses, because the size of
    # their disagreement is the only thing that puts a bracket-corrupted box
    # measurement on record instead of leaving it to be rediscovered per asset.
    open_box_gap = _box_clear_gap(opened, jaw_axis)
    closed_box_gap = _box_clear_gap(closed, jaw_axis)
    open_probe = opened.get("face_probe") or {"measurable": False}
    closed_probe = closed.get("face_probe") or {"measurable": False}
    probed = bool(open_probe["measurable"] and closed_probe["measurable"])
    open_gap = float(open_probe["gap"]) if probed else open_box_gap
    closed_gap = float(closed_probe["gap"]) if probed else closed_box_gap
    gap_source = _GAP_FROM_FACES if probed else _GAP_FROM_BOXES
    opening = _classify_opening(open_gap, closed_gap, stroke, minimum_graspable_width, gap_source)

    if desired_jaw_axis is None:
        # Horizontal and perpendicular to the approach axis, which is the
        # direction an upright cylinder has to be pinched along.
        horizontal = np.cross(np.array([0.0, 0.0, 1.0]), approach)
        if float(np.linalg.norm(horizontal)) > _VERTICAL_APPROACH_TOLERANCE:
            desired = _unit(horizontal)
            desired_source = "auto"
        else:
            # A tool pointing straight down is perpendicular to every horizontal
            # direction, so none of them is the one an upright object needs and
            # the cross product above carries only noise. World +X is chosen so
            # the roll is measured against something stable and repeatable.
            desired = np.array([1.0, 0.0, 0.0])
            desired_source = "auto_vertical_approach"
    else:
        desired = _unit(desired_jaw_axis)
        desired_source = "declared"

    correction, skipped_reason = None, None
    if regime == "not_parallel_jaw":
        # A parallel gripper's jaws travel across the approach axis. Travel along
        # it instead means the widest body pair is not an opposing pair, which is
        # true of a multi-finger hand whose fingers curl inward rather than
        # translating apart, and projecting that onto the perpendicular plane
        # leaves only noise.
        skipped_reason = (
            f"jaw travel runs along the approach axis rather than across it (approach . jaw = "
            f"{approach_dot_jaw:+.4f}, against a cut-off of {float(parallel_jaw_tolerance):.2f}), so the widest "
            "body pair is not an opposing pair and no roll can be read from its travel. Set the roll from a "
            "captured frame instead"
        )
    else:
        correction = _roll_correction(approach, jaw_axis, desired)

    # Where the definition says the gripper points, carried into world through the
    # base link's measured rotation, is an independent statement of the same
    # direction the jaws were just used to measure. Comparing the two is what
    # separates a definition that is right from one that is merely
    # self-consistent: a wrong approach axis, a wrong rotation offset, and a wrong
    # base link each leave every other number in the report looking plausible.
    #
    # `rotation_offset_degrees` exists to put the asset's approach axis onto
    # target-local -Z, so inverting it recovers that axis from the field the
    # runtime actually uses. A definition that also declares `approach_axis`
    # states it directly, and that is preferred because it is the value under
    # test; the offset is the fallback, so the check is available on every
    # definition rather than only on a derived one.
    offset_matrix = _rotation_offset_matrix(spec["floating_controller"]["rotation_offset_degrees"])
    declared_approach = spec["floating_controller"].get("approach_axis")
    if declared_approach is None:
        declared_local = offset_matrix.T @ np.asarray(OXR_FORWARD_AXIS, dtype=np.float64)
        declared_source = "inferred from rotation_offset_degrees"
    else:
        declared_local = _unit(declared_approach)
        declared_source = "declared as floating_controller.approach_axis"
    approach_disagreement = _angle_between_degrees(base_rotation @ declared_local, approach)

    # The tool frame is authored from `tcp.translation` in the parent link's own
    # units, so the ratio between the offset it actually stands at and the
    # authored numbers is the link's linear unit scale, measured on the loaded rig
    # rather than read from the asset's transform.
    configured_translation = np.asarray(spec["tcp"]["translation"], dtype=np.float64)
    measured_offset = base_rotation.T @ (tcp_position - base_position)
    authored_norm = float(np.linalg.norm(configured_translation))
    measured_scale = float(np.linalg.norm(measured_offset)) / authored_norm if authored_norm > 1e-12 else float("nan")
    declared_scale = spec["tcp"].get("linear_unit_scale")

    simulated_base = _read_simulated_position(paths["base_link"])
    base_pose_disagreement = None if simulated_base is None else float(np.linalg.norm(simulated_base - base_position))

    # Depth the jaw bodies themselves occupy along the approach axis, which is
    # the span a tool centre point has to fall inside to be the point the jaws
    # close on. Measuring it leaves the tool frame checkable against the gripper model
    # rather than against an assumed offset.
    jaw_depths = [
        float(np.dot(corner - base_position, approach)) for aabb in opened["aabbs"] for corner in _aabb_corners(aabb)
    ]

    return {
        "gripper": context["assignments"][side],
        "side": side,
        "jaw_paths": list(jaw_paths),
        "base_link_position": tuple(float(value) for value in base_position),
        "tcp_position": tuple(float(value) for value in tcp_position),
        # A composed-USD read is what every bounding box here is taken through, so
        # a body the simulation has moved and USD has not would make the whole
        # report stale while every number in it stayed self-consistent.
        "base_link_pose_disagreement": base_pose_disagreement,
        "approach_axis": tuple(float(value) for value in approach),
        "approach_axis_label": approach_label,
        "approach_axis_deviation_degrees": approach_deviation,
        "approach_axis_declared": tuple(float(value) for value in declared_local),
        "approach_axis_declared_source": declared_source,
        "approach_axis_disagreement_degrees": approach_disagreement,
        "jaw_axis": tuple(float(value) for value in jaw_axis),
        "jaw_axis_label": jaw_label,
        "jaw_axis_deviation_degrees": jaw_deviation,
        "jaw_axis_from_centroids": tuple(float(value) for value in opened["axis"]),
        "jaw_axis_disagreement_degrees": _angle_between_degrees(jaw_axis, opened["axis"]),
        "approach_dot_jaw": approach_dot_jaw,
        "jaw_travel_regime": regime,
        "is_parallel_jaw": regime != "not_parallel_jaw",
        "parallel_jaw_tolerance": float(parallel_jaw_tolerance),
        "roll_conditioning_tolerance": _ROLL_CONDITIONING_TOLERANCE,
        "open_separation": opened["separation"],
        "closed_separation": closed["separation"],
        "stroke": stroke,
        "open_gap": open_gap,
        "closed_gap": closed_gap,
        "gap_source": gap_source,
        # The bounding-box reading the probed one replaced, with the disagreement
        # between them. A bracket crossing the centre line shows up here as a
        # difference of tens of millimetres on an opening of tens of millimetres.
        "open_gap_from_boxes": open_box_gap,
        "closed_gap_from_boxes": closed_box_gap,
        "open_gap_disagreement": open_gap - open_box_gap,
        "closed_gap_disagreement": closed_gap - closed_box_gap,
        "face_probe": {"opened": open_probe, "closed": closed_probe},
        # Face intervals and centroids measure the same travel by different
        # routes, so they agree for jaws that translate rigidly and diverge for
        # jaws that rotate or interleave.
        "stroke_from_gaps": open_gap - closed_gap,
        "stroke_disagreement": abs((open_gap - closed_gap) - stroke),
        **opening,
        "grasp_polarity": "inverted" if opened["separation"] <= closed["separation"] + 1e-4 else "open_wider",
        "desired_jaw_axis": tuple(float(value) for value in desired),
        "desired_jaw_axis_source": desired_source,
        "roll_correction_degrees": correction,
        "roll_correction_skipped_reason": skipped_reason,
        "roll_correction_needed": None if correction is None else abs(correction) > _ROLL_TOLERANCE_DEGREES,
        "roll_correction_tolerance_degrees": _ROLL_TOLERANCE_DEGREES,
        # The fold onto a half turn leaves the sign ambiguous, and which sign
        # reduces the residual depends on the asset's axes. Both are worth trying,
        # measured sign first, keeping whichever leaves the smaller residual.
        "roll_correction_candidates": None if correction is None else (correction, -correction),
        "rotation_offset_degrees": tuple(float(v) for v in spec["floating_controller"]["rotation_offset_degrees"]),
        "tcp": {
            "parent_link": spec["tcp"]["parent_link"],
            "configured_translation": tuple(float(value) for value in configured_translation),
            "measured_offset": tuple(float(value) for value in measured_offset),
            "declared_linear_unit_scale": None if declared_scale is None else float(declared_scale),
            "measured_linear_unit_scale": measured_scale,
            "linear_unit_scale_disagreement": (
                float("nan") if declared_scale is None else abs(measured_scale - float(declared_scale))
            ),
            "depth_along_approach": float(np.dot(tcp_position - base_position, approach)),
            "jaw_midpoint_depth": float(np.dot(opened["midpoint"] - base_position, approach)),
            "jaw_depth_span": (min(jaw_depths), max(jaw_depths)),
            "offset_from_jaw_midpoint": float(np.linalg.norm(tcp_position - opened["midpoint"])),
        },
    }


async def measure_floating_gripper_frames_async(
    context: Mapping[str, Any],
    *,
    desired_jaw_axis: Sequence[float] | None = None,
    settle_steps: int = 60,
    parallel_jaw_tolerance: float = _PARALLEL_JAW_TOLERANCE,
    minimum_graspable_width: float = _MINIMUM_GRASPABLE_WIDTH,
) -> dict[str, dict[str, Any]]:
    r"""Measure what a loaded gripper's frames and jaws do, which inspection cannot settle.

    Four fields a definition needs are decided by how PhysX resolves the joint
    drives and the mimic coupling rather than by anything authored in the asset,
    so they are measured here rather than derived\\: the roll about the approach
    axis, whether the grasp config runs open-to-closed or backwards, the direction
    the jaws separate along, and how far they travel. The clear gap between the
    open jaw faces comes with them, and it rather than the stroke is what limits
    object size.

    That gap is probed at the faces, by casting rays across the section the two
    jaws share and keeping the lines where both were found. It is not taken from
    the jaw bounding boxes, because a box spans a finger's mounting bracket as
    readily as its pad and a bracket that crosses the centre line reports an
    opening the pads never approach - by a factor of three on one asset measured
    here. The bounding-box reading is still carried, with the disagreement, so
    the size of that error is on record per asset.

    The gripper is commanded open, then closed, then open again, so the timeline
    has to be playing and the jaws have to be clear of obstacles. Measurements are
    taken on the loaded rig rather than on the raw asset, so every number already
    includes the definition's ``rotation_offset_degrees``.

    Each measurement is reported beside an independently obtained value for the
    same quantity and the disagreement between them, because a number that agrees
    with a second observation is evidence and a number on its own is not. The jaw
    axis from one jaw's travel is reported against the axis between the jaw pair's
    centroids, which mounting brackets skew; the stroke from centroid separation
    against the stroke from the jaw faces, which diverge once the jaws rotate
    rather than translate; the approach axis the definition states, carried into
    world, against the measured one; the asset's authored linear unit scale
    against the scale the created tool frame implies; and the composed-USD
    base-link pose, which every bounding box here is read through, against the
    simulated body's own.

    Args:
        context: Context returned by
            :func:`~isaacsim.replicator.teleop.setup_floating_gripper_controllers_async`.
        desired_jaw_axis: World direction the jaws should close along, which the
            reported roll correction is measured against. Pass None for a
            horizontal direction perpendicular to the measured approach axis,
            which is what pinching an upright cylinder needs.
        settle_steps: Frames each grasp command is held for before the jaws are
            read, so a heavy jaw is measured where it comes to rest rather than in
            transit.
        parallel_jaw_tolerance: Magnitude of ``approach . jaw`` above which jaw
            travel is taken to run along the approach axis rather than across it,
            and no roll is derived. The dot product itself is always reported,
            because one cut-off separates two cases where there are three\\: clean
            parallel jaws, an ill-conditioned middle band that curling fingers
            fall into, and hands whose widest pair does not oppose at all.
        minimum_graspable_width: Opening in metres below which the gripper is
            reported as holding nothing, and no test object is suggested.

    Returns:
        Measurements per side. Each carries the frames under ``approach_axis``,
        ``jaw_axis``, and ``rotation_offset_degrees`` with their labels,
        deviations, and disagreements; the jaws under ``open_separation``,
        ``closed_separation``, ``stroke``, ``open_gap``, ``closed_gap``,
        ``stroke_from_gaps``, and ``stroke_disagreement``; where those two gaps
        came from under ``gap_source``, ``face_probe``, ``open_gap_from_boxes``,
        ``closed_gap_from_boxes``, and their two disagreements; the
        classification under ``approach_dot_jaw``, ``jaw_travel_regime``, and
        ``is_parallel_jaw``; the opening under ``graspable_width``,
        ``graspable_width_basis``, ``minimum_object_width``, ``graspable``,
        ``graspable_finding``, and ``suggested_object_width``; the
        grasp config under ``grasp_polarity``; the roll under
        ``roll_correction_degrees``, ``roll_correction_candidates``,
        ``roll_correction_needed``, and ``roll_correction_skipped_reason``; and the
        tool frame under ``tcp``, whose ``jaw_depth_span`` is the depth the jaw
        bodies occupy along the approach axis and therefore the span the tool
        centre point has to fall inside.

    Raises:
        RuntimeError: If a side exposes fewer than two movable bodies, so there is
            no jaw pair to measure, or if no side has a configured grasp
            controller, so the jaws cannot be commanded at all.
        ValueError: If `desired_jaw_axis` is parallel to a measured approach axis.

    Example:

    .. code-block:: python

        >>> import asyncio
        >>> from isaacsim.replicator.teleop import measure_floating_gripper_frames_async

        >>> measured = asyncio.ensure_future(
        ...     measure_floating_gripper_frames_async(context)
        ... )  # doctest: +NO_CHECK
        >>> measured["right"]["graspable_width"]  # doctest: +NO_CHECK
        0.0904
    """
    if not context.get("grasp_sides"):
        raise RuntimeError(
            "No side in this context has a configured grasp controller, so the jaws cannot be commanded and "
            "nothing about their travel can be measured. A gripper that configures with zero controllable joints "
            "either names mimic joints in its grasp joint map or carries no UsdPhysics.DriveAPI at all."
        )

    jaws: dict[str, list[str]] = {}
    for side in context["active_sides"]:
        paths = context["paths"][side]
        jaws[side] = _jaw_prim_paths(paths["gripper"], paths["base_link"])
        if len(jaws[side]) < 2:
            raise RuntimeError(
                f"The {side} gripper exposes {len(jaws[side])} movable rigid body under {paths['gripper']}, so "
                f"there is no jaw pair whose separation could be measured. Bodies found: {jaws[side] or 'none'}."
            )

    # Measured open first, because the approach axis is defined in the pose the
    # gripper reaches in.
    await set_floating_gripper_grasp_async(context, False, settle_steps=int(settle_steps))
    await app_utils.update_app_async(steps=5)
    opened = {side: _jaw_geometry(jaws[side]) for side in context["active_sides"]}

    await set_floating_gripper_grasp_async(context, True, settle_steps=int(settle_steps))
    await app_utils.update_app_async(steps=5)
    closed = {side: _jaw_geometry(jaws[side]) for side in context["active_sides"]}

    # The faces are probed in the pose they are in, so the closed one is read
    # here and the open one after the jaws are commanded back. The axis they are
    # probed along comes from the jaws' own travel rather than from their
    # centroids, so it needs both poses and neither probe can run before this
    # point. No extra command is issued for either: this is the same open, close,
    # open the measurement already makes.
    axes = {side: _kinematic_jaw_axis(opened[side], closed[side]) for side in context["active_sides"]}
    for side in context["active_sides"]:
        closed[side]["face_probe"] = _probe_face_gap(closed[side], axes[side])

    # Left open, so a caller measuring again or running a task starts from the
    # same state this began in rather than from a stale closed command.
    await set_floating_gripper_grasp_async(context, False, settle_steps=int(settle_steps))
    await app_utils.update_app_async(steps=5)
    for side in context["active_sides"]:
        opened[side]["face_probe"] = _probe_face_gap(opened[side], axes[side])

    return {
        side: _measure_side_frames(
            context,
            side,
            opened[side],
            closed[side],
            jaws[side],
            desired_jaw_axis=desired_jaw_axis,
            parallel_jaw_tolerance=parallel_jaw_tolerance,
            minimum_graspable_width=minimum_graspable_width,
        )
        for side in context["active_sides"]
    }


def _commanded_target_pose(context: Mapping[str, Any], side: str) -> tuple[np.ndarray, np.ndarray] | None:
    """Read the world pose the floating controller is currently tracking.

    The controller follows its debug marker, so the marker's world pose is the
    commanded target rather than a display of it. Reading it back is what makes a
    commanded-against-measured comparison available without issuing a move.

    Args:
        context: Context from
            :func:`~isaacsim.replicator.teleop.setup_floating_gripper_controllers_async`.
        side: Controller side to read.

    Returns:
        Target world position and ``wxyz`` orientation, or None while the marker
        is unavailable.
    """
    pose = context["markers"].get_marker_world_pose(side)
    if pose is None:
        return None
    position, orientation_xyzw = pose
    return (
        np.asarray(position, dtype=np.float64).reshape(3),
        np.asarray((orientation_xyzw[3], *orientation_xyzw[:3]), dtype=np.float64),
    )


def _read_body_pose(prim_path: str) -> tuple[np.ndarray, np.ndarray, str]:
    """Read a body's world pose, preferring the simulated body over authored USD.

    Physics writes back to authored USD only when the stage is configured for it,
    so a driven body read the other way is a constant.

    Args:
        prim_path: Prim to read.

    Returns:
        World position, world rotation matrix, and which read path supplied them.
    """
    try:
        positions, orientations = RigidPrim(prim_path, reset_xform_op_properties=False).get_world_poses()
        source = "simulated"
    except Exception:
        positions, orientations = XformPrim(prim_path).get_world_poses()
        source = "authored"
    position = np.asarray(positions.numpy(), dtype=np.float64).reshape(-1, 3)[0]
    orientation = np.asarray(orientations.numpy(), dtype=np.float64).reshape(-1, 4)[0]
    rotation = transform_utils.quaternion_to_rotation_matrix(orientation, dtype=wp.float64, device="cpu").numpy()
    return position, rotation, source


def _gripper_articulation(paths: Mapping[str, str]) -> Articulation | None:
    """Return a handle on the loaded gripper's articulation, or None when it has none.

    Args:
        paths: Prim paths for one gripper.

    Returns:
        An articulation whose DOF names are readable, or None.
    """
    for key in ("gripper", "rigid_root"):
        try:
            articulation = Articulation(paths[key])
            if articulation.dof_names:
                return articulation
        except Exception:
            continue
    return None


def _read_dof_positions(articulation: Articulation) -> dict[str, float]:
    """Return one articulation's DOF positions keyed by joint name.

    Args:
        articulation: Articulation to read.

    Returns:
        DOF position per joint name, empty when the articulation cannot be read.
    """
    try:
        positions = np.asarray(articulation.get_dof_positions().numpy(), dtype=np.float64).reshape(-1)
    except Exception:
        return {}
    return {str(name): float(value) for name, value in zip(articulation.dof_names or (), positions)}


async def _settle_dofs_async(
    articulation: Articulation, max_steps: int, tolerance: float
) -> tuple[dict[str, float], int, bool]:
    """Step until an articulation's DOFs stop moving, and report how long that took.

    A fixed frame count is not a settle. A gripper whose drive is soft relative to
    its stroke is still in transit when the count elapses, and every quantity read
    then is a point on the way rather than the pose the jaws rest in - which
    understates both the stroke and the clear gap while every number stays
    self-consistent. Stepping to rest instead makes the frames the gripper needs a
    measurement rather than a setting.

    Args:
        articulation: Articulation to watch.
        max_steps: Frames to give it before reporting that it never settled.
        tolerance: Per-sample change below which the DOFs count as at rest.

    Returns:
        The settled DOF positions, the frames stepped, and whether rest was
        reached.
    """
    previous = _read_dof_positions(articulation)
    steps = 0
    while steps < max(1, int(max_steps)):
        await app_utils.update_app_async(steps=_SETTLE_SAMPLE_FRAMES)
        steps += _SETTLE_SAMPLE_FRAMES
        current = _read_dof_positions(articulation)
        change = max((abs(value - previous.get(name, value)) for name, value in current.items()), default=0.0)
        previous = current
        if change <= tolerance:
            return current, steps, True
    return previous, steps, False


_DIVERGENCE_FINDING = (
    "the articulation has left the metre scale entirely rather than moved, which is what PhysX does with a closed "
    "linkage whose loop joints carry no PhysxMimicJointAPI: it drops those joints from the DOF list and turns them "
    "into loop constraints, and an unbounded joint limit alongside them leaves the solver nothing to converge on. "
    "This is a physics-engine limitation rather than an authoring gap, so no repair or definition change corrects "
    "it; a gripper whose loop joints are mimic keeps its articulation a tree and is unaffected"
)


def _gate_definition(context: Mapping[str, Any], side: str, articulation: Articulation | None) -> dict[str, Any]:
    """Check that the definition is valid and that every joint it names resolved to a DOF.

    The joints a grasp joint map names and the DOFs the loaded articulation
    exposes are two independent statements of what this gripper can be commanded
    to move, and the gripper is drivable only where they agree. A map that names
    mimic joints resolves to nothing, because PhysX drives a mimic joint from its
    primary and never exposes it, and a gripper that configures with zero
    controllable joints is the visible result.
    """
    spec = get_floating_gripper_spec(context["assignments"][side])
    paths = context["paths"][side]
    issues = validate_floating_gripper_spec(spec)

    config, errors = load_grasp_config(spec["grasp_controller"]["config_path"])
    declared = [] if config is None else [mapping.name for mapping in config.joints]
    issues += [f"grasp joint map: {error}" for error in errors]

    dof_names = [] if articulation is None else [str(name) for name in (articulation.dof_names or ())]
    resolved = [name for name in declared if name in dof_names]
    unresolved = [name for name in declared if name not in dof_names]

    mimic_names = {
        prim.GetName()
        for prim in _gripper_subtree(
            stage_utils.get_current_stage(),
            paths["gripper"],
            lambda prim: prim.HasAPI(PhysxSchema.PhysxMimicJointAPI),
        )
    }
    named_mimic = sorted(mimic_names.intersection(declared))
    if named_mimic:
        issues.append(
            f"the grasp joint map names mimic joints {named_mimic}, which PhysX drives from their primary joint "
            "rather than exposing as DOFs, so commanding them fights the solver instead of closing the gripper"
        )
    if declared and not resolved:
        issues.append(
            f"none of the {len(declared)} joint(s) the grasp joint map names resolved to a DOF on the loaded "
            f"articulation, whose DOFs are {dof_names or 'none'}"
        )
    if not declared:
        issues.append("the grasp joint map names no joint, so there is nothing to open or close")

    return {
        "gripper": context["assignments"][side],
        "declared_grasp_joints": declared,
        "resolved_grasp_joints": resolved,
        "unresolved_grasp_joints": unresolved,
        "declared_joint_count": len(declared),
        "resolved_joint_count": len(resolved),
        "joint_count_disagreement": len(declared) - len(resolved),
        "dof_names": dof_names,
        "mimic_joints_named": named_mimic,
        "issues": issues,
        "passed": not issues and bool(resolved) and not unresolved,
    }


async def _gate_attach_frames(context: Mapping[str, Any], side: str, steps: int, tolerance: float) -> dict[str, Any]:
    """Check that the attach prims exist and that the root joint is holding the gripper on.

    The base link's offset from the floating root is rigid, because the root joint
    welds one to the other, so reading that offset through the simulated bodies
    and through composed USD gives two independent statements of the same rigid
    quantity. A joint that did not take lets the two separate, and an
    articulation that has diverged leaves the metre scale in both.
    """
    paths = context["paths"][side]
    stage = stage_utils.get_current_stage()
    issues: list[str] = []
    for key, label in (
        ("rigid_root", "the floating rigid root"),
        ("base_link", "base_link_name"),
        ("tcp", "the tool frame"),
    ):
        prim = stage.GetPrimAtPath(paths[key])
        if not prim or not prim.IsValid():
            issues.append(f"{label} names no prim at {paths[key]}")

    joint_prim = stage.GetPrimAtPath(paths["root_joint"])
    if not joint_prim or not joint_prim.IsValid() or not joint_prim.IsA(UsdPhysics.FixedJoint):
        issues.append(f"root_joint_name names no UsdPhysics.FixedJoint at {paths['root_joint']}")
    else:
        joint = UsdPhysics.FixedJoint(joint_prim)
        retargeted = [str(target) for target in joint.GetBody0Rel().GetTargets()]
        welded = [str(target) for target in joint.GetBody1Rel().GetTargets()]
        if retargeted != [paths["rigid_root"]]:
            issues.append(
                f"the root joint's body0 is {retargeted or 'unset'} rather than the floating root "
                f"{paths['rigid_root']}, so the gripper is not bolted to the body the controller drives"
            )
        if welded != [paths["base_link"]]:
            issues.append(
                f"the root joint's body1 is {welded or 'unset'} rather than the base link {paths['base_link']}"
            )

    result: dict[str, Any] = {
        "rigid_root": paths["rigid_root"],
        "root_joint": paths["root_joint"],
        "base_link": paths["base_link"],
        "steps": int(steps),
        "tolerance": float(tolerance),
        "issues": issues,
    }
    if issues:
        return {**result, "passed": False}

    def read_offset() -> tuple[np.ndarray, np.ndarray]:
        root_position, root_rotation, _ = _read_body_pose(paths["rigid_root"])
        simulated, _, _ = _read_body_pose(paths["base_link"])
        authored, _ = _read_world_pose(paths["base_link"])
        return root_rotation.T @ (simulated - root_position), root_rotation.T @ (authored - root_position)

    reference, _ = read_offset()
    drift, disagreement, excursion = 0.0, 0.0, 0.0
    # A non-finite reading has to be tested for rather than compared, because it
    # loses every comparison it takes part in and would leave a wrecked
    # articulation reporting a drift of zero.
    diverged = _is_diverged(*reference)
    for _ in range(max(1, int(steps))):
        await app_utils.update_app_async(steps=1)
        simulated_offset, authored_offset = read_offset()
        position = _read_body_pose(paths["base_link"])[0]
        readings = (
            float(np.linalg.norm(simulated_offset - reference)),
            float(np.linalg.norm(simulated_offset - authored_offset)),
            float(np.max(np.abs(position))) if np.all(np.isfinite(position)) else float("nan"),
        )
        if _is_diverged(*readings):
            diverged = True
            continue
        drift = max(drift, readings[0])
        disagreement = max(disagreement, readings[1])
        excursion = max(excursion, readings[2])
    return {
        **result,
        "offset_from_root": tuple(float(value) for value in reference),
        "max_drift": drift,
        "read_path_disagreement": disagreement,
        "max_excursion": excursion,
        "diverged": diverged,
        "finding": _DIVERGENCE_FINDING if diverged else None,
        "passed": not diverged and drift <= tolerance,
    }


def _gate_pose_feedback(measured: Mapping[str, Any], tolerance: float) -> dict[str, Any]:
    """Check that the composed-USD pose every bounding box is read through is the simulated pose.

    Every jaw measurement is taken through a composed-USD bounding box, so a body
    the simulation has moved and USD has not would leave the whole report stale
    while every number in it stayed self-consistent.
    """
    disagreement = measured["base_link_pose_disagreement"]
    if disagreement is None:
        return {
            "checked": False,
            "reason": (
                "the base link could not be read as a simulated rigid body, so there is no second pose to "
                "compare the composed-USD read against"
            ),
            "passed": True,
        }
    diverged = _is_diverged(disagreement)
    return {
        "checked": True,
        "simulated_vs_authored": float(disagreement),
        "tolerance": float(tolerance),
        "diverged": diverged,
        "finding": _DIVERGENCE_FINDING if diverged else None,
        "passed": not diverged and float(disagreement) <= tolerance,
    }


def _gate_unit_scale(
    context: Mapping[str, Any], side: str, measured: Mapping[str, Any], tolerance: float
) -> dict[str, Any]:
    """Check that the tool frame stands at the scale the loaded base link is authored at.

    The base link's composed world scale and the scale the created tool frame
    implies are two independent readings of the same linear unit, one from the
    transform physics uses and one from the offset the definition's authored
    ``tcp.translation`` actually produced. A millimetre-authored articulation
    given a metre-scaled translation reads a factor of a thousand apart here,
    which is the failure that puts a commanded target three orders of magnitude
    away with every other number looking plausible.
    """
    paths = context["paths"][side]
    matrix = np.asarray(
        UsdGeom.Xformable(
            stage_utils.get_current_stage().GetPrimAtPath(paths["base_link"])
        ).ComputeLocalToWorldTransform(Usd.TimeCode.Default()),
        dtype=np.float64,
    )
    asset_scale = float(np.linalg.norm(matrix[0, :3]))
    tool_frame_scale = float(measured["tcp"]["measured_linear_unit_scale"])
    declared = measured["tcp"]["declared_linear_unit_scale"]

    largest = max(abs(asset_scale), abs(tool_frame_scale))
    relative = abs(tool_frame_scale - asset_scale) / largest if largest > 1e-12 else float("nan")
    declared_relative = (
        float("nan") if declared is None else abs(float(declared) - asset_scale) / max(abs(asset_scale), 1e-12)
    )
    return {
        "asset_linear_unit_scale": asset_scale,
        "tool_frame_linear_unit_scale": tool_frame_scale,
        "declared_linear_unit_scale": None if declared is None else float(declared),
        "disagreement": abs(tool_frame_scale - asset_scale),
        "relative_disagreement": relative,
        "declared_relative_disagreement": declared_relative,
        "tolerance": float(tolerance),
        "millimetre_authored": asset_scale < 0.5,
        "passed": bool(
            math.isfinite(relative) and relative <= tolerance and (declared is None or declared_relative <= tolerance)
        ),
    }


def _gate_tool_frame(
    context: Mapping[str, Any], side: str, measured: Mapping[str, Any], margin: float
) -> dict[str, Any]:
    """Check that the tool frame exists under its configured parent link and sits between the jaws.

    A tool centre point is the point the jaws close on, so the jaws measure their
    own bound: the depth they occupy along the approach axis is the span the tool
    frame has to fall inside. The authored depth and the measured jaw extent are
    independent, one read from the definition and one from where the bodies
    actually are, and a tool frame under the wrong parent link or authored at the
    wrong depth lands outside.
    """
    paths = context["paths"][side]
    spec = get_floating_gripper_spec(context["assignments"][side])
    stage = stage_utils.get_current_stage()
    tool = measured["tcp"]

    issues: list[str] = []
    parent_path = f"{paths['gripper']}/{spec['tcp']['parent_link']}"
    parent_prim = stage.GetPrimAtPath(parent_path)
    if not parent_prim or not parent_prim.IsValid():
        issues.append(f"tcp.parent_link '{spec['tcp']['parent_link']}' names no prim at {parent_path}")
    tcp_prim = stage.GetPrimAtPath(paths["tcp"])
    if not tcp_prim or not tcp_prim.IsValid():
        issues.append(f"no tool frame was created at {paths['tcp']}")

    near, far = (float(value) for value in tool["jaw_depth_span"])
    span = far - near
    allowance = abs(span) * float(margin)
    depth = float(tool["depth_along_approach"])
    outside = max(0.0, near - allowance - depth, depth - (far + allowance))
    return {
        "tcp": paths["tcp"],
        "parent_link": spec["tcp"]["parent_link"],
        "authored_translation": tuple(float(value) for value in tool["configured_translation"]),
        "measured_offset": tuple(float(value) for value in tool["measured_offset"]),
        "depth_along_approach": depth,
        "jaw_depth_span": (near, far),
        "jaw_midpoint_depth": float(tool["jaw_midpoint_depth"]),
        "offset_from_jaw_midpoint": float(tool["offset_from_jaw_midpoint"]),
        "margin": float(allowance),
        "depth_outside_jaw_span": outside,
        "issues": issues,
        "passed": not issues and not _is_diverged(depth) and outside <= 0.0,
    }


async def _gate_orientation_tracks(
    context: Mapping[str, Any], side: str, steps: int, tolerance: float
) -> dict[str, Any]:
    """Check that the gripper holds the orientation it is being commanded to.

    The definition's ``rotation_offset_degrees`` exists to map the asset's base
    link onto the shared teleop tool convention, so the commanded target
    orientation composed with that offset is where the base link should be. That
    composition and the base link's measured orientation are two independent
    statements of the same rotation, and the error between them is a wrong offset
    term or gains too soft to hold the target - never both, since a wrong term
    costs a quarter or a half turn.

    The error is also sampled over a hold, because an offset that is right and
    gains that cannot hold it look identical in a single reading.
    """
    target = _commanded_target_pose(context, side)
    if target is None:
        return {
            "checked": False,
            "reason": f"the {side} debug marker is unavailable, so no commanded orientation can be read",
            "passed": False,
        }

    spec = get_floating_gripper_spec(context["assignments"][side])
    offset = _rotation_offset_matrix(spec["floating_controller"]["rotation_offset_degrees"])
    target_rotation = transform_utils.quaternion_to_rotation_matrix(target[1], dtype=wp.float64, device="cpu").numpy()
    commanded = target_rotation @ offset

    paths = context["paths"][side]
    _, measured_rotation, source = _read_body_pose(paths["base_link"])
    error = _rotation_angle_degrees(measured_rotation, commanded)
    worst = error
    for _ in range(max(1, int(steps))):
        await app_utils.update_app_async(steps=1)
        worst = max(worst, _rotation_angle_degrees(_read_body_pose(paths["base_link"])[1], commanded))

    # A quarter or a half turn is a wrong offset term rather than a tracking
    # shortfall, and naming which one saves reading the three terms by hand.
    finding = None
    if worst > tolerance:
        if worst > 150.0:
            finding = "the orientation is inverted, so a sign in rotation_offset_degrees is wrong"
        elif worst > 60.0:
            finding = "an axis is swapped, so one quarter-turn term in rotation_offset_degrees is wrong"
        else:
            finding = "a partial misalignment, so the offset is right and the gains are too soft to hold the target"
    return {
        "checked": True,
        "read_path": source,
        "rotation_offset_degrees": tuple(
            float(value) for value in spec["floating_controller"]["rotation_offset_degrees"]
        ),
        "orientation_error_degrees": error,
        "max_orientation_error_degrees": worst,
        "steps": int(steps),
        "tolerance": float(tolerance),
        "finding": finding,
        "passed": math.isfinite(worst) and worst <= tolerance,
    }


def _gate_approach_axis(measured: Mapping[str, Any], tolerance: float) -> dict[str, Any]:
    """Check that the gripper points the way its definition says it does.

    The approach axis the definition states, carried into world through the base
    link's measured rotation, and the direction from the base link to the jaws are
    two independent statements of where the gripper reaches. A wrong approach
    axis, a wrong rotation offset, and a wrong base link each leave every other
    number in a report looking plausible and show up only here.

    The axis label is reported beside the vector and never in place of it. On a
    multi-finger hand a label can sit tens of degrees from the direction it names,
    so the deviation is evidence rather than something to hide.
    """
    disagreement = float(measured["approach_axis_disagreement_degrees"])
    return {
        "declared": tuple(float(value) for value in measured["approach_axis_declared"]),
        "declared_source": measured["approach_axis_declared_source"],
        "measured": tuple(float(value) for value in measured["approach_axis"]),
        "measured_label": measured["approach_axis_label"],
        "label_deviation_degrees": float(measured["approach_axis_deviation_degrees"]),
        "disagreement_degrees": disagreement,
        "jaw_axis_disagreement_degrees": float(measured["jaw_axis_disagreement_degrees"]),
        "approach_dot_jaw": float(measured["approach_dot_jaw"]),
        "jaw_travel_regime": measured["jaw_travel_regime"],
        "tolerance": float(tolerance),
        "passed": math.isfinite(disagreement) and disagreement <= tolerance,
    }


async def _command_target_async(
    context: Mapping[str, Any],
    side: str,
    position: np.ndarray,
    orientation: np.ndarray,
    *,
    tolerance: float,
    settle_steps: int,
) -> dict[str, Any]:
    """Command one side to a floating-root pose and hold it, leaving other sides where they are.

    The orientation tolerance is deliberately unbounded, because the marker the
    controller tracks and the body it drives differ by the definition's rotation
    offset, so a convergence gate on their difference could never be met.
    Orientation is checked by ``orientation_tracks``, which divides that offset
    out instead.

    Args:
        context: Context from
            :func:`~isaacsim.replicator.teleop.setup_floating_gripper_controllers_async`.
        side: Controller side to move.
        position: Target world position for the floating root.
        orientation: Target world ``wxyz`` orientation.
        tolerance: Position accuracy the move is gated on.
        settle_steps: Frames the final target is held for, so the tool catches up
            rather than being read in transit.

    Returns:
        The move report.
    """
    targets = {}
    for other in context["active_sides"]:
        if other == side:
            targets[other] = make_pose(position, orientation)
            continue
        held = _commanded_target_pose(context, other)
        targets[other] = make_pose(*held) if held is not None else make_pose(position, orientation)

    result = await move_floating_grippers_to_targets_async(
        context,
        targets,
        sample_count=12,
        position_tolerance=float(tolerance),
        orientation_tolerance=math.pi,
        max_steps_per_target=20,
    )
    if settle_steps > 0:
        await app_utils.update_app_async(steps=int(settle_steps))
    return result


async def _gate_lateral_axes(
    context: Mapping[str, Any],
    side: str,
    measured: Mapping[str, Any],
    distance: float,
    tolerance: float,
    settle_steps: int,
) -> dict[str, Any]:
    """Check that commanding each tool-frame direction moves the tool that way.

    Each probe commands a pure translation of the floating root, so the tool point
    should travel exactly the commanded vector. The commanded vector and the
    measured tool displacement are independent, and comparing them as vectors
    rather than as distances is what separates the two frame errors: the approach
    term being wrong turns forward into a lateral direction, while the roll term
    being wrong leaves forward correct and rotates left, right, and up about it.

    The probes are taken relative to the pose the rig is already at and the rig is
    returned to it between each one, so the probes stay independent of each other
    and the gates after this one start where the gates before it left off.
    """
    target = _commanded_target_pose(context, side)
    if target is None:
        return {
            "checked": False,
            "reason": f"the {side} debug marker is unavailable, so no probe can be commanded",
            "passed": False,
        }
    home_position, home_orientation = target

    rotation = transform_utils.quaternion_to_rotation_matrix(home_orientation, dtype=wp.float64, device="cpu").numpy()
    forward = _unit(rotation @ np.asarray(OXR_FORWARD_AXIS, dtype=np.float64))
    up = np.asarray(_WORLD_UP, dtype=np.float64)
    lateral = np.cross(forward, up)
    if float(np.linalg.norm(lateral)) <= _VERTICAL_APPROACH_TOLERANCE:
        # A tool pointing straight up or down is perpendicular to every
        # horizontal direction, so the cross product carries only noise and the
        # commanded frame's own +X is used instead.
        lateral = rotation @ np.array([1.0, 0.0, 0.0], dtype=np.float64)
    right = _unit(lateral)

    probes: list[dict[str, Any]] = []
    for name, direction in (
        ("up", up),
        ("right", right),
        ("left", -right),
        ("approach", forward),
    ):
        commanded = _unit(direction) * float(distance)
        before, _ = _read_world_pose(context["paths"][side]["tcp"])
        move = await _command_target_async(
            context,
            side,
            home_position + commanded,
            home_orientation,
            tolerance=tolerance,
            settle_steps=settle_steps,
        )
        after, _ = _read_world_pose(context["paths"][side]["tcp"])
        observed = after - before
        error = float(np.linalg.norm(observed - commanded))
        diverged = _is_diverged(error, *observed)
        probes.append(
            {
                "probe": name,
                "commanded": tuple(float(value) for value in commanded),
                "measured": tuple(float(value) for value in observed),
                "disagreement": error,
                "direction_error_degrees": _angle_between_degrees(observed, commanded),
                "reached": bool(move["reached"]),
                "diverged": diverged,
                "passed": bool(move["reached"]) and not diverged and error <= tolerance,
            }
        )
        await _command_target_async(
            context, side, home_position, home_orientation, tolerance=tolerance, settle_steps=settle_steps
        )
        if diverged:
            break

    diverged = any(probe["diverged"] for probe in probes)
    return {
        "checked": True,
        "distance": float(distance),
        "tolerance": float(tolerance),
        "tool_forward": tuple(float(value) for value in forward),
        "tool_right": tuple(float(value) for value in right),
        "roll_correction_degrees": measured["roll_correction_degrees"],
        "probes": probes,
        "diverged": diverged,
        "finding": _DIVERGENCE_FINDING if diverged else None,
        "passed": bool(probes) and all(probe["passed"] for probe in probes),
    }


async def _gate_jaws_actuate(
    context: Mapping[str, Any],
    side: str,
    measured: Mapping[str, Any],
    articulation: Articulation | None,
    settle_steps: int,
    motion_threshold: float,
    settle_limit: int,
    rest_tolerance: float,
    stroke_agreement: float,
) -> dict[str, Any]:
    r"""Check that a commanded grasp moves the joints, that moving them moves the jaws, and that they come to rest.

    Joint travel and jaw separation are independent observations of the same
    actuation, and reading only one reports the wrong failure. A joint map naming
    joints the articulation never exposes gives no joint travel at all; a mimic
    coupling geared wrong gives full joint travel and no jaw travel. The grasp
    polarity is the third case, where both move and the wider joint limit turns
    out to be the closed pose rather than the open one, so closing opens.

    Each phase is then settled to rest rather than to a frame count, and the
    frames that took is compared against the frames the caller allowed. That
    comparison is why this gate sits directly upstream of ``jaw_closure``\\: a
    gripper still in transit when the count elapsed has its stroke and its clear
    gap measured on the way rather than at rest, which understates both and moves
    the overtravel floor the closure verdict is read against. The frames reported
    here are the ``settle_steps`` to re-measure at.
    """
    if articulation is None:
        return {"checked": False, "reason": "the loaded gripper exposes no articulation DOFs", "passed": False}

    config, _errors = load_grasp_config(
        get_floating_gripper_spec(context["assignments"][side])["grasp_controller"]["config_path"]
    )
    commanded = (
        {}
        if config is None
        else {mapping.name: abs(mapping.target_range[1] - mapping.target_range[0]) for mapping in config.joints}
    )

    # Both the joints and the jaw bodies are read at rest, so the jaw stroke this
    # gate measures and the one the caller's measurement reported are the same
    # quantity in the same units by the same method, taken at rest and at the
    # caller's settle count. Their disagreement is how much the measurement was
    # taken in transit.
    jaw_paths = list(measured["jaw_paths"])
    jaw_axis = np.asarray(measured["jaw_axis"], dtype=np.float64)

    opened, open_frames, open_settled = await _settle_dofs_async(articulation, settle_limit, rest_tolerance)
    opened_jaws = _jaw_geometry(jaw_paths)

    await set_floating_gripper_grasp_async(context, True, settle_steps=int(settle_steps))
    closed, close_frames, close_settled = await _settle_dofs_async(articulation, settle_limit, rest_tolerance)
    closed_jaws = _jaw_geometry(jaw_paths)

    await set_floating_gripper_grasp_async(context, False, settle_steps=int(settle_steps))
    reopened, reopen_frames, reopen_settled = await _settle_dofs_async(articulation, settle_limit, rest_tolerance)

    stroke_at_rest = float(opened_jaws["separation"] - closed_jaws["separation"])
    # Read the same way the measurement read it, so the two are one quantity by
    # one method and their disagreement is the jaws' transit rather than a
    # difference between a probed face and a bounding box.
    rest_probe = _probe_face_gap(opened_jaws, jaw_axis)
    open_gap_at_rest = float(rest_probe["gap"]) if rest_probe["measurable"] else _box_clear_gap(opened_jaws, jaw_axis)
    open_gap_at_rest_source = _GAP_FROM_FACES if rest_probe["measurable"] else _GAP_FROM_BOXES

    joints: dict[str, Any] = {}
    for name in sorted(set(commanded).intersection(opened)):
        travel = abs(closed.get(name, opened[name]) - opened[name])
        joints[name] = {
            # The commanded range is in the joint map's own units - degrees for a
            # revolute joint and stage linear units for a prismatic one - so it is
            # reported beside the measured travel rather than differenced with it.
            "commanded_range": commanded[name],
            "measured_travel": travel,
            "return_error": abs(reopened.get(name, opened[name]) - opened[name]),
            "actuated": travel >= motion_threshold,
        }

    max_travel = max((entry["measured_travel"] for entry in joints.values()), default=0.0)
    return_error = max((entry["return_error"] for entry in joints.values()), default=0.0)
    stroke = float(measured["stroke"])
    polarity = measured["grasp_polarity"]
    settled = open_settled and close_settled and reopen_settled
    frames_to_rest = max(open_frames, close_frames, reopen_frames)
    largest_stroke = max(abs(stroke_at_rest), abs(stroke))
    at_rest_disagreement = abs(stroke_at_rest - stroke)
    relative_at_rest_disagreement = at_rest_disagreement / largest_stroke if largest_stroke > 1e-12 else 0.0
    in_transit = relative_at_rest_disagreement > stroke_agreement

    finding = None
    if not joints:
        finding = (
            "no joint the grasp joint map names is a DOF on the loaded articulation, so the commanded grasp "
            "reached nothing"
        )
    elif max_travel < motion_threshold:
        finding = (
            f"the commanded grasp moved no joint more than {max_travel:.2e}, so the map's target ranges either "
            "name the wrong units or the drives carry no authority"
        )
    elif abs(stroke) < motion_threshold:
        finding = (
            f"the joints travelled {max_travel:.4f} while the jaws separated by {stroke:.2e}, so the motion is not "
            "reaching the jaw bodies. A mimic joint geared past its own limit does this, and comparing each mimic's "
            "authored limit against its primary's times the observed gearing is what finds it"
        )
    elif polarity == "inverted":
        finding = (
            "closing the gripper widened the jaws, so the grasp joint map's target_range runs closed-to-open. "
            "Reverse it, or re-derive with invert_grasp set"
        )
    elif not settled:
        finding = (
            f"the jaws were still moving after {frames_to_rest} frames, so no pose they rest in was reached and "
            "nothing measured from their geometry is a resting measurement. Raise the drive stiffness, or give the "
            "settle a longer limit"
        )
    elif in_transit:
        finding = (
            f"the jaws travel {stroke_at_rest * 1000.0:.1f} mm once at rest, against the "
            f"{stroke * 1000.0:.1f} mm the measurement reported at {int(settle_steps)} settle frames. The jaws were "
            f"therefore still in transit when that count elapsed, so every jaw quantity handed to this gate is a "
            "point on the way rather than the pose they rest in - which understates the stroke and the clear gap "
            f"and moves the overtravel floor the closure verdict is read against. The clear gap at rest is "
            f"{open_gap_at_rest * 1000.0:.1f} mm against the {measured['open_gap'] * 1000.0:.1f} mm reported. "
            f"Re-measure with settle_steps={frames_to_rest} or more"
        )
    return {
        "checked": True,
        "joints": joints,
        "max_travel": max_travel,
        "return_error": return_error,
        "jaw_stroke": stroke,
        "jaw_stroke_at_rest": stroke_at_rest,
        "stroke_at_rest_disagreement": at_rest_disagreement,
        "relative_stroke_at_rest_disagreement": relative_at_rest_disagreement,
        "stroke_agreement_tolerance": float(stroke_agreement),
        "open_gap_at_rest": open_gap_at_rest,
        "open_gap_at_rest_source": open_gap_at_rest_source,
        "grasp_polarity": polarity,
        "motion_threshold": float(motion_threshold),
        "commanded_settle_steps": int(settle_steps),
        "frames_to_rest": frames_to_rest,
        "open_frames_to_rest": open_frames,
        "measured_in_transit": in_transit,
        "settled": settled,
        "finding": finding,
        "passed": (
            bool(joints)
            and max_travel >= motion_threshold
            and abs(stroke) >= motion_threshold
            and polarity == "open_wider"
            and settled
            and not in_transit
            and return_error <= max(max_travel * 0.5, motion_threshold)
        ),
    }


def _gate_jaw_closure(measured: Mapping[str, Any]) -> dict[str, Any]:
    """Check that the jaws meet rather than pass through each other.

    The clear gap between the open jaw faces and the stroke the jaw centroids
    travel are measured differently and bound the same closure, so comparing them
    is what separates the two asset limitations that stop a gripper holding
    anything. Jaws that travel further than the gap they leave have to pass
    through each other to close, so an object between them is passed rather than
    pinched however wide that gap is. Jaws that do meet can still be too small for
    a given object, and that is a fact about the object rather than a defect in
    the gripper, so it is reported as a width and never as a failure.

    Do not read either gap off the jaw bounding boxes. Jaws that swing rather
    than slide carry their knuckles across the centre line, so their closed boxes
    overlap while their fingers meet exactly as intended, and a mounting bracket
    does the same to the open ones. The gaps this gate reads are probed at the
    faces, and ``graspable_width_basis`` names which method produced them.
    """
    overtravel = bool(measured["jaws_overtravel"])
    width = float(measured["graspable_width"])
    finding = None
    if overtravel:
        shortfall = float(measured["jaws_overtravel_floor"]) - float(measured["open_gap"])
        if width >= float(measured["minimum_graspable_width"]):
            finding = (
                f"the jaws leave {measured['open_gap'] * 1000.0:.1f} mm between their faces while travelling "
                f"{measured['stroke'] * 1000.0:.1f} mm, so they overlap by "
                f"{measured['closed_overlap'] * 1000.0:.1f} mm once closed and interleave rather than meeting at a "
                "common point. The gap is wide enough to admit an object and there is no opposing pad pair for it to "
                "sit between, so the object is passed rather than pinched. Bolt opposing finger geometry onto the "
                "jaw bodies; no definition change corrects it"
            )
        else:
            finding = (
                f"the jaws leave only {measured['open_gap'] * 1000.0:.1f} mm between their faces while travelling "
                f"{measured['stroke'] * 1000.0:.1f} mm, which is below the "
                f"{float(measured['minimum_graspable_width']) * 1000.0:.1f} mm an object needs, so nothing worth "
                "grasping fits between them at all. This is an asset shipped as bare base jaws with the "
                "customer-specific fingers absent; add finger geometry to the jaw bodies"
            )
        finding = f"{finding}. The gap falls {shortfall * 1000.0:.1f} mm short of the overtravel floor"
    elif not measured["gap_measurable"]:
        finding = (
            f"no clear gap is measurable between the jaws at all, so the {measured['stroke'] * 1000.0:.1f} mm "
            "stroke is the only available bound on what fits"
        )
    elif width < float(measured["minimum_graspable_width"]):
        finding = (
            f"the jaws admit {width * 1000.0:.1f} mm and travel {measured['stroke'] * 1000.0:.1f} mm, so they do "
            "meet and this is a small gripper built for small parts rather than a misconfigured one. Use it on an "
            "object sized to the gap, or pick a larger gripper"
        )
    elif measured["has_minimum_object_size"]:
        # Not a failure and not a defect: it is the second bound a gripper can
        # carry, and an object below it is invisible to the jaws however far they
        # travel. Nothing asked for it until an asset was measured at its faces.
        finding = (
            f"the jaws stop {float(measured['minimum_object_width']) * 1000.0:.1f} mm apart, so this gripper has a "
            f"minimum object size as well as a maximum and its band is "
            f"{float(measured['minimum_object_width']) * 1000.0:.1f} mm to {width * 1000.0:.1f} mm. Anything "
            "narrower passes between the faces untouched"
        )
    return {
        "open_gap": float(measured["open_gap"]),
        "closed_gap": float(measured["closed_gap"]),
        "stroke": float(measured["stroke"]),
        "stroke_from_gaps": float(measured["stroke_from_gaps"]),
        "stroke_disagreement": float(measured["stroke_disagreement"]),
        "overtravel_floor": float(measured["jaws_overtravel_floor"]),
        "closed_overlap": float(measured["closed_overlap"]),
        "jaws_overtravel": overtravel,
        "gap_measurable": bool(measured["gap_measurable"]),
        "graspable_width": width,
        "graspable_width_basis": measured["graspable_width_basis"],
        "minimum_object_width": float(measured["minimum_object_width"]),
        "has_minimum_object_size": bool(measured["has_minimum_object_size"]),
        "fits_minimum_object": width >= float(measured["minimum_graspable_width"]),
        "suggested_object_width": measured["suggested_object_width"],
        "finding": finding,
        "passed": not overtravel,
    }


async def verify_floating_gripper_async(
    context: Mapping[str, Any],
    *,
    measured: Mapping[str, Mapping[str, Any]] | None = None,
    desired_jaw_axis: Sequence[float] | None = None,
    settle_steps: int = 60,
    hold_steps: int = _DEFAULT_HOLD_STEPS,
    hold_tolerance: float = _DEFAULT_HOLD_TOLERANCE,
    pose_tolerance: float = _DEFAULT_POSE_TOLERANCE,
    unit_scale_tolerance: float = _DEFAULT_UNIT_SCALE_TOLERANCE,
    tool_frame_margin: float = _DEFAULT_TOOL_FRAME_MARGIN,
    orientation_tolerance_degrees: float = _DEFAULT_ORIENTATION_TOLERANCE_DEGREES,
    approach_tolerance_degrees: float = _DEFAULT_APPROACH_TOLERANCE_DEGREES,
    probe_distance: float = _DEFAULT_PROBE_DISTANCE,
    probe_tolerance: float = _DEFAULT_PROBE_TOLERANCE,
    jaw_motion_threshold: float = _DEFAULT_JAW_MOTION,
    settle_limit: int = _DEFAULT_SETTLE_LIMIT,
    rest_tolerance: float = _DEFAULT_REST_TOLERANCE,
    stroke_agreement: float = _DEFAULT_STROKE_AGREEMENT,
) -> dict[str, Any]:
    """Run the floating-gripper readiness gates and report every result.

    This is the Calibrate stage, and it produces confirmation rather than new
    values. Every gate reports a measurement beside an independently obtained
    value for the same quantity and the disagreement between them, never a bare
    verdict, because a number that agrees with a second observation is evidence
    and a number on its own is not. Each of the silent failures found in this
    layer was caught by cross-checking two observations and none by a better
    single check.

    The gates run in :data:`GRIPPER_GATES` order, which is most upstream first,
    and none of them stops the others: a report naming one failure hides the rest,
    and a gripper usually fails for one reason with visible consequences in
    several places. A failure at one gate is only interpretable when the earlier
    ones passed, so the first failing gate names the problem to fix.

    ``definition``, ``pose_feedback``, ``unit_scale``, ``tool_frame``,
    ``approach_axis``, and ``jaw_closure`` read what is already on the stage and
    in the measurement. ``attach_frames`` and ``orientation_tracks`` hold the rig
    and watch it. ``lateral_axes`` commands four probes and returns the rig to the
    pose it started at, and ``jaws_actuate`` commands a close and an open, so the
    gripper is left with its jaws open where it began.

    One failure does stop the others. An articulation that has left the metre
    scale has no pose, so every gate after the two that detect it would be reading
    noise and naming a cause it cannot see. Those gates are refused rather than
    run, because a diverged rig reported as an inverted grasp map is worse than no
    answer.

    What this stage does not settle is whether a grasp holds. That is decided by
    attempting one, which is the Prove stage - see :func:`verify_grasp_async` and
    :data:`GRASP_GATES`.

    Args:
        context: Context returned by
            :func:`~isaacsim.replicator.teleop.setup_floating_gripper_controllers_async`.
        measured: Report from
            :func:`measure_floating_gripper_frames_async`, whose evidence six of
            the gates read rather than re-measuring. Pass None to have one taken,
            which commands the jaws open, closed, and open again.
        desired_jaw_axis: World direction the jaws should close along, forwarded
            to the measurement when one is taken here.
        settle_steps: Frames each grasp command is held for.
        hold_steps: Frames the rig is held for by the gates that watch it.
        hold_tolerance: How far the base link may drift relative to the floating
            root over that hold, in stage linear units.
        pose_tolerance: Agreement required between the composed-USD base-link
            pose and the simulated body's own.
        unit_scale_tolerance: Relative agreement required between the base link's
            linear unit scale and the scale the tool frame implies.
        tool_frame_margin: How far outside the jaws' own depth span the tool
            centre point may sit, as a fraction of that span.
        orientation_tolerance_degrees: How far the tracked orientation may sit
            from the commanded one.
        approach_tolerance_degrees: How far the declared approach axis, carried
            into world, may sit from the measured one. Generous on purpose: the
            failures it catches cost a quarter or a half turn, and a multi-finger
            hand's jaw centroid sits tens of degrees off its approach axis with
            nothing wrong.
        probe_distance: Displacement each tool-frame axis probe commands.
        probe_tolerance: How far a probe may land from where it was commanded.
        jaw_motion_threshold: Smallest joint travel that counts as a jaw
            actuating.
        settle_limit: Frames the jaws are given to come to rest before they are
            reported as still moving rather than read anyway.
        rest_tolerance: Per-sample DOF change below which the jaws count as at
            rest.
        stroke_agreement: Relative agreement required between the jaw stroke
            measured at rest and the one `measured` reported. A disagreement
            beyond it means the measurement was taken while the jaws were still
            moving, so ``jaws_actuate`` fails and names the settle count to
            re-measure at rather than letting ``jaw_closure`` read understated
            numbers.

    Returns:
        ``passed`` for the gripper as a whole and ``sides``, holding one report
        per side. Each side carries ``gripper``, ``passed``, ``failed_gates`` in
        :data:`GRIPPER_GATES` order, ``findings`` naming the real problem behind
        each failure, ``measured`` as the evidence the gates read, and a ``gates``
        mapping with the numbers behind every verdict.

    Raises:
        RuntimeError: If the timeline is not playing, since most of the gates
            observe simulated bodies, or if the measurement cannot be taken.
        ValueError: If `desired_jaw_axis` is parallel to a measured approach axis.

    Example:

    .. code-block:: python

        >>> import asyncio
        >>> from isaacsim.replicator.teleop import GRIPPER_GATES, verify_floating_gripper_async

        >>> report = asyncio.ensure_future(verify_floating_gripper_async(context))  # doctest: +NO_CHECK
        >>> [name for name in GRIPPER_GATES if name in report["sides"]["right"]["failed_gates"]]  # doctest: +NO_CHECK
        ['jaw_closure']
    """
    if not app_utils.is_playing():
        raise RuntimeError("Floating-gripper verification observes simulated bodies, so the timeline has to be playing")

    if measured is None:
        measured = await measure_floating_gripper_frames_async(
            context, desired_jaw_axis=desired_jaw_axis, settle_steps=settle_steps
        )

    sides: dict[str, Any] = {}
    for side in context["active_sides"]:
        side_measured = measured[side]
        articulation = _gripper_articulation(context["paths"][side])
        gates: dict[str, Any] = {
            "definition": _gate_definition(context, side, articulation),
            "attach_frames": await _gate_attach_frames(context, side, hold_steps, hold_tolerance),
            "pose_feedback": _gate_pose_feedback(side_measured, pose_tolerance),
        }
        # An articulation that has left the metre scale has no pose, so every
        # later gate would be reading noise and naming a cause it cannot see. The
        # remaining gates are refused rather than run, which is what keeps a
        # diverged rig from being reported as an inverted grasp map.
        if any(gates[name].get("diverged") for name in ("attach_frames", "pose_feedback")):
            refused = {
                "checked": False,
                "reason": "the articulation diverged, so nothing measured after it is a reading",
                "passed": False,
            }
            for name in GRIPPER_GATES:
                gates.setdefault(name, dict(refused))
        else:
            gates["unit_scale"] = _gate_unit_scale(context, side, side_measured, unit_scale_tolerance)
            gates["tool_frame"] = _gate_tool_frame(context, side, side_measured, tool_frame_margin)
            gates["orientation_tracks"] = await _gate_orientation_tracks(
                context, side, hold_steps, orientation_tolerance_degrees
            )
            gates["approach_axis"] = _gate_approach_axis(side_measured, approach_tolerance_degrees)
            gates["lateral_axes"] = await _gate_lateral_axes(
                context, side, side_measured, probe_distance, probe_tolerance, settle_steps
            )
            gates["jaws_actuate"] = await _gate_jaws_actuate(
                context,
                side,
                side_measured,
                articulation,
                settle_steps,
                jaw_motion_threshold,
                settle_limit,
                rest_tolerance,
                stroke_agreement,
            )
            gates["jaw_closure"] = _gate_jaw_closure(side_measured)
        failed = [name for name in GRIPPER_GATES if not gates[name]["passed"]]
        findings = []
        for name in failed:
            gate = gates[name]
            findings += [f"{name}: {issue}" for issue in gate.get("issues", ())]
            for key in ("finding", "reason"):
                if gate.get(key):
                    findings.append(f"{name}: {gate[key]}")
        sides[side] = {
            "gripper": context["assignments"][side],
            "passed": not failed,
            "failed_gates": failed,
            "findings": findings,
            "measured": side_measured,
            "gates": gates,
        }
    return {"passed": all(report["passed"] for report in sides.values()), "sides": sides}


def read_grasp_snapshot(
    context: Mapping[str, Any],
    object_path: str,
    *,
    side: str | None = None,
    label: str = "",
) -> dict[str, Any]:
    r"""Record the tool point and an object's world positions at one moment.

    Two of these bracket a lift, and :func:`verify_grasp_held` judges the pair.
    They are split because the reading is the part with a trap in it and the
    judgement is not\\: the object is a physics-driven body, so it is read through
    the simulation tensor view rather than through the authored transform, which would report
    the pose the object was authored at for the whole run.

    Args:
        context: Context from
            :func:`~isaacsim.replicator.teleop.setup_floating_gripper_controllers_async`.
        object_path: Prim path of the object being grasped.
        side: Controller side whose tool point is recorded. Defaults to the
            context's first active side.
        label: Name carried into the snapshot, so a report can say which moment
            it came from.

    Returns:
        The ``label``, the ``object_path``, the ``side``, the ``tcp`` and
        ``object`` world positions, and the ``tcp_object_distance`` between them.

    Raises:
        KeyError: If the context carries no resolved paths for that side.
        RuntimeError: If the object cannot be read as a simulated rigid body, so
            no pose a grasp could change is available.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import read_grasp_snapshot

        >>> before = read_grasp_snapshot(context, "/World/Objects/BluePost", label="before_grasp")  # doctest: +NO_CHECK
        >>> before["tcp_object_distance"]  # doctest: +NO_CHECK
        0.0121
    """
    resolved_side = side if side is not None else context["active_sides"][0]
    tcp_position, _ = read_world_pose_arrays(str(context["paths"][resolved_side]["tcp"]))
    tcp_position = np.asarray(tcp_position, dtype=np.float64).reshape(3)
    object_position = _read_simulated_position(object_path)
    if object_position is None:
        raise RuntimeError(
            f"'{object_path}' could not be read as a simulated rigid body. Keep playback running and wait for "
            "physics initialization. Choose an enabled dynamic body with UsdPhysics.RigidBodyAPI; "
            "authored transforms cannot establish that physics lifted the object."
        )
    return {
        "label": str(label),
        "object_path": str(object_path),
        "side": resolved_side,
        "tcp": tuple(float(value) for value in tcp_position),
        "object": tuple(float(value) for value in object_position),
        "tcp_object_distance": float(np.linalg.norm(object_position - tcp_position)),
    }


def verify_grasp_held(
    before: Mapping[str, Any],
    after: Mapping[str, Any],
    *,
    lift_height: float = _DEFAULT_LIFT_HEIGHT,
    rise_fraction: float = _DEFAULT_RISE_FRACTION,
    grasp_radius: float = _DEFAULT_GRASP_RADIUS,
    slip_tolerance: float = _DEFAULT_SLIP_TOLERANCE,
) -> dict[str, Any]:
    r"""Judge whether a lift held the object, from two snapshots bracketing it.

    This is the Prove stage, and it is the one stage neither inspecting the asset
    nor probing the jaws can reach\\: whether a gripper holds an object is settled
    by attempting it. Three conditions are required together, because each one is
    individually satisfiable with no grasp having occurred. The object **rose**
    with the tool, which alone passes when the gripper knocks the object onto a
    ledge. The object is still **held** near the tool point, which alone passes
    when the object was never lifted. And the object **tracked** the tool rather
    than being displaced incidentally, which alone passes when both stayed still.

    The rise is required as a fraction of the commanded lift rather than as the
    whole of it, because a compliant grasp loses some of the lift to settling and
    the object rolling in the jaws. The hold radius is sized for a large hand,
    where the object rests against a palm rather than at the point between two jaw
    faces.

    Args:
        before: Snapshot from :func:`read_grasp_snapshot` taken before the jaws
            closed.
        after: Snapshot taken after the lift completed.
        lift_height: Lift that was commanded, in metres.
        rise_fraction: Fraction of `lift_height` the object has to gain.
        grasp_radius: How far the object may sit from the tool point, in metres.
        slip_tolerance: How far the object's displacement may differ from the
            tool's, in metres.

    Returns:
        ``held``, true only when all three ``checks`` pass; the three checks by
        name; ``object_z_delta`` against ``required_rise``,
        ``tcp_object_distance`` against ``grasp_radius``, and ``slip_distance``
        against ``slip_tolerance``; the ``tcp_displacement`` and
        ``object_displacement`` they were computed from; and ``confirmation``,
        naming what a captured frame is still needed for.

    Raises:
        ValueError: If the two snapshots judge different objects, so the
            displacements are not comparable.

    Note:
        The predicate is geometric, so it cannot distinguish a grasp from an
        object wedged against the gripper housing. Both give a rise, a hold, and
        co-motion, and the geometry contains nothing that separates them.
        Confirm a passing verdict against a captured frame before recording data
        with the configuration, and log a disagreement between the two rather
        than overruling either. :func:`verify_grasp_async` narrows the blind spot
        without closing it, because the descent that wedges an object displaces
        it and its ``approach_clear`` gate reports that displacement.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import verify_grasp_held

        >>> verdict = verify_grasp_held(before, after)  # doctest: +NO_CHECK
        >>> verdict["checks"]  # doctest: +NO_CHECK
        {'rose': True, 'held': True, 'tracked': True}
    """
    if before["object_path"] != after["object_path"]:
        raise ValueError(
            f"The snapshots judge different objects, '{before['object_path']}' and '{after['object_path']}', so "
            "their displacements are not comparable"
        )

    tcp_before = np.asarray(before["tcp"], dtype=np.float64)
    tcp_after = np.asarray(after["tcp"], dtype=np.float64)
    object_before = np.asarray(before["object"], dtype=np.float64)
    object_after = np.asarray(after["object"], dtype=np.float64)

    tcp_displacement = tcp_after - tcp_before
    object_displacement = object_after - object_before
    object_z_delta = float(object_displacement[2])
    required_rise = float(rise_fraction) * float(lift_height)
    hold_distance = float(np.linalg.norm(object_after - tcp_after))
    slip_distance = float(np.linalg.norm(object_displacement - tcp_displacement))

    checks = {
        "rose": object_z_delta >= required_rise,
        "held": hold_distance <= float(grasp_radius),
        "tracked": slip_distance <= float(slip_tolerance),
    }
    findings = []
    if not checks["rose"]:
        findings.append(
            f"the object gained {object_z_delta * 1000.0:+.1f} mm against the {required_rise * 1000.0:.1f} mm "
            "required, so it did not come up with the tool"
        )
    if not checks["held"]:
        findings.append(
            f"the object finished {hold_distance * 1000.0:.1f} mm from the tool point against a "
            f"{float(grasp_radius) * 1000.0:.1f} mm radius, so it is not at the tool"
        )
    if not checks["tracked"]:
        findings.append(
            f"the object and the tool moved {slip_distance * 1000.0:.1f} mm apart against a "
            f"{float(slip_tolerance) * 1000.0:.1f} mm allowance, so the object was displaced rather than carried"
        )
    return {
        "object_path": before["object_path"],
        "side": after.get("side", before.get("side")),
        "before": before.get("label", ""),
        "after": after.get("label", ""),
        "checks": checks,
        "held": all(checks.values()),
        "object_z_delta": object_z_delta,
        "required_rise": required_rise,
        "lift_height": float(lift_height),
        "rise_fraction": float(rise_fraction),
        "tcp_object_distance": hold_distance,
        "grasp_radius": float(grasp_radius),
        "slip_distance": slip_distance,
        "slip_tolerance": float(slip_tolerance),
        "tcp_displacement": tuple(float(value) for value in tcp_displacement),
        "object_displacement": tuple(float(value) for value in object_displacement),
        "findings": findings,
        "confirmation": (
            "geometry cannot separate a grasp from an object wedged against the gripper housing, so confirm this "
            "verdict against a captured frame before recording data with the configuration"
        ),
    }


def _projected_span(corners: Sequence[Sequence[float]], axis: Sequence[float]) -> tuple[float, float]:
    """Project a box's corners onto a direction and return the interval they cover.

    Args:
        corners: World corner positions.
        axis: Direction to project along.

    Returns:
        Lowest and highest projection.
    """
    projections = np.asarray(corners, dtype=np.float64) @ _unit(axis)
    return float(projections.min()), float(projections.max())


def _read_object_box(object_path: str) -> dict[str, Any]:
    """Measure a task object's world box, centred on the pose physics gives it.

    The extent comes from a composed-USD bounding box and the centre from the
    simulated rigid body, because a stage that does not write physics back to USD
    reports the pose the object was authored at for the whole run - which would
    leave every clearance measured against where the object used to be rather
    than where the jaws found it. Both centres are carried with the disagreement
    between them, so a stale read is visible instead of silently shifting every
    number read through it.

    Args:
        object_path: Prim path of the object being grasped.

    Returns:
        The box ``centre`` and ``half_extent``, its ``corners``, the
        ``read_path`` the centre came from, and the ``pose_disagreement`` between
        the simulated centre and the composed-USD one.
    """
    aabb = np.asarray(
        bounds_utils.compute_aabb(object_path, bbox_cache=bounds_utils.create_bbox_cache(), space="world"),
        dtype=np.float64,
    )
    authored_centre = (aabb[:3] + aabb[3:]) / 2.0
    half_extent = np.abs(aabb[3:] - aabb[:3]) / 2.0
    simulated = _read_simulated_position(object_path)
    centre = authored_centre if simulated is None else simulated
    return {
        "centre": centre,
        "half_extent": half_extent,
        "corners": _aabb_corners(np.concatenate((centre - half_extent, centre + half_extent))),
        "read_path": "composed USD" if simulated is None else "simulated rigid body",
        "pose_disagreement": None if simulated is None else float(np.linalg.norm(simulated - authored_centre)),
    }


def _measure_jaw_engagement(
    geometry: Mapping[str, Any], box: Mapping[str, Any], axis: Sequence[float]
) -> dict[str, Any]:
    r"""Measure the object against the jaws at the pose the close finished in.

    Two different questions come out of the same geometry. Whether the object is
    between the jaws at all is an overlap test between the object's box and the
    box the jaw pair encloses, and it is robust, because it asks nothing about
    the faces. How far each jaw face stopped from the object's facing surface is
    read from the same bounding boxes and is not robust\\: a jaw bracket that
    crosses the centre line puts a jaw's box where the object is while its faces
    are nowhere near it, which is the reason ``jaw_closure`` reads its gaps off
    the faces rather than off the boxes. The clearance is therefore reported as
    evidence and the verdict is read from the travel instead.

    The clearance is taken per jaw, because a pinch needs both faces on the
    object\\: an object pushed against one jaw leaves that one at zero and the
    other whole millimetres away, which is a push rather than a grasp.

    Args:
        geometry: Jaw geometry from :func:`_jaw_geometry` at the stall pose.
        box: Object box from :func:`_read_object_box`.
        axis: World direction the jaws close along.

    Returns:
        The ``object_width`` and ``object_half_width`` along the jaw axis, the
        ``jaw_clearances`` per jaw of the widest pair with the ``worst_clearance``
        and ``closest_clearance`` among them, whether the object sits
        ``object_between_jaws`` at all with the ``object_overlap`` per world axis
        behind that, and whether its ``object_centre_between_jaws`` as evidence
        about where on the object the grasp was taken.
    """
    direction = _unit(axis)
    object_lower, object_upper = _projected_span(box["corners"], direction)
    object_centre = (object_lower + object_upper) / 2.0

    clearances: list[float] = []
    for index in geometry["pair"]:
        lower, upper = _projected_span(_aabb_corners(geometry["aabbs"][index]), direction)
        # A jaw closes onto the object from whichever side of it the jaw sits on,
        # so its clearance is the distance from its own facing surface to the
        # object's - negative once the two overlap along the axis.
        if (lower + upper) / 2.0 <= object_centre:
            clearances.append(float(object_lower - upper))
        else:
            clearances.append(float(lower - object_upper))

    # Whether the object is between the jaws at all is a separate question from
    # how far they stopped from it, and it is the one that separates a gripper
    # that closed beside the object from one that closed onto it. The jaw pair's
    # own bounding box is the space they enclose, and what a grasp needs is that
    # the object reach into that space - not that its centre sit inside it.
    #
    # The difference is the whole test on any object taller than the jaws. A grasp
    # is routinely taken deliberately off-centre, which is what grasp_height_offset
    # exists for, and 40 mm up a 150 mm post puts its centre well outside a 42 mm
    # jaw pair while the jaws are squarely on it. Testing the centre reported those
    # grasps as having missed regardless of what the jaws did, which took the
    # travel discriminator out of the verdict entirely. The centre test is kept as
    # evidence about where on the object the grasp was taken, and never as a
    # verdict.
    pair_boxes = [np.asarray(geometry["aabbs"][index], dtype=np.float64) for index in geometry["pair"]]
    lower_corner = np.min([box_values[:3] for box_values in pair_boxes], axis=0)
    upper_corner = np.max([box_values[3:] for box_values in pair_boxes], axis=0)
    centre = np.asarray(box["centre"], dtype=np.float64)
    half_extent = np.asarray(box["half_extent"], dtype=np.float64)
    overlap = np.minimum(upper_corner, centre + half_extent) - np.maximum(lower_corner, centre - half_extent)
    between = bool(np.all(overlap >= 0.0))

    return {
        "object_width": float(object_upper - object_lower),
        "object_half_width": float((object_upper - object_lower) / 2.0),
        "jaw_clearances": tuple(clearances),
        "worst_clearance": max(clearances),
        "closest_clearance": min(clearances),
        "object_between_jaws": between,
        "object_overlap": tuple(float(value) for value in overlap),
        "object_centre_between_jaws": bool(np.all(centre >= lower_corner) and np.all(centre <= upper_corner)),
        "jaw_pair_span": (tuple(float(value) for value in lower_corner), tuple(float(value) for value in upper_corner)),
    }


def _expected_close_travel(measured: Mapping[str, Any], object_width: float) -> dict[str, Any]:
    r"""Derive the travel an object of a given width should stop the jaws at.

    The jaws go from admitting their open opening to admitting their closed one
    over their free travel, so the travel that brings their faces onto an object
    is where that opening equals the object's width. Reading it this way rather
    than from the jaw bounding boxes at the stall pose is what keeps the
    prediction available on every gripper\\: a jaw bracket that crosses the centre
    line leaves no clear gap measurable from the boxes at all, and the Schunk
    EGU-50 is in that class and grasps perfectly well.

    Where no gap is measurable the stroke is the only available bound on what
    fits, which is the same fallback :func:`_classify_opening` makes, and the
    basis is reported so a prediction is never read as though it came from the
    faces when it did not.

    Two of the object's widths are outside the map rather than inside it, and
    both are facts about the pairing rather than about either part. An object
    wider than the open opening was never between the jaws. An object narrower
    than the closed opening cannot be reached however far the jaws travel, which
    is what an anthropomorphic hand whose curled fingers still leave a wide gap
    does to a small object.

    Args:
        measured: One side's report from
            :func:`measure_floating_gripper_frames_async`.
        object_width: Object's width along the jaw axis, in stage linear units.

    Returns:
        The ``expected_travel`` and the ``basis`` it was derived on, the
        ``open_admitted`` and ``closed_admitted`` openings it interpolates
        between, and whether the object is ``wider_than_opening`` or
        ``narrower_than_closed``.
    """
    if measured["gap_measurable"]:
        open_admitted = float(measured["open_gap"])
        closed_admitted = float(measured["closed_gap"])
        basis = "the clear gap between the jaw faces, open against closed"
    else:
        # The jaws meet at a common point by the stroke's own account, so the
        # closed opening is zero and the stroke is the open one.
        open_admitted = float(measured["graspable_width"])
        closed_admitted = 0.0
        basis = "the jaw stroke, since no clear gap is measurable between the jaws at all"

    span = open_admitted - closed_admitted
    expected = (
        float(measured["stroke"]) * (open_admitted - float(object_width)) / span if span > 1e-12 else float("nan")
    )
    return {
        "expected_travel": expected,
        "basis": basis,
        "open_admitted": open_admitted,
        "closed_admitted": closed_admitted,
        "wider_than_opening": float(object_width) > open_admitted,
        "narrower_than_closed": float(object_width) < closed_admitted,
    }


def _classify_close(
    *,
    free_travel: float,
    achieved_travel: float,
    expected: Mapping[str, Any],
    engagement: Mapping[str, Any],
    object_width: float,
    jaw_travel_regime: str,
    jaws_overtravel: bool,
    full_travel_fraction: float,
    engagement_margin: float,
) -> dict[str, Any]:
    r"""Decide which of three things a commanded close did, and name the sub-reason.

    Two numbers settle it, each obtained independently of the other. The travel
    the close achieved with the object between the jaws is compared against the
    free travel the Measure stage recorded with nothing in the way, which says
    whether anything stopped the jaws at all. It is then compared against the
    travel the object's own width predicts, which says whether the thing that
    stopped them was the object.

    A close that runs its whole free travel is the failure and not the success,
    which is why this is three-way\\: on a grasp that works the jaws stall,
    because the object is what stops them. A close that stalls before reaching
    the object is a third outcome again, and it is a drive with too little
    authority or a body in the way rather than a geometry fault.

    The sub-reasons are tried in a fixed order, and the order is which
    observation explains the others. An object wider than the opening is not
    between the jaws either, so naming the width first keeps the report from
    saying the jaws missed an object they could never have admitted.

    Only one sub-reason is read from where the object sits rather than from what
    the close did, and it asks whether the object reaches into the space the jaws
    enclose - not whether its centre sits there. Those are the same question only
    on an object no taller than the jaws. Asked the second way, every grasp taken
    deliberately up the side of a tall object reported that the jaws had missed,
    whatever they did, and the three-way discriminator above never ran.

    Args:
        free_travel: Jaw travel with nothing between the jaws, from the Measure
            stage, in stage linear units.
        achieved_travel: Jaw travel this close achieved with the object present,
            measured the same way.
        expected: Prediction from :func:`_expected_close_travel`.
        engagement: Readings from :func:`_measure_jaw_engagement`.
        object_width: Object's width along the jaw axis.
        jaw_travel_regime: How the jaws travel relative to the approach axis, as
            the Measure stage classified it. A widest pair that does not oppose
            across the object is a hand curling its fingers rather than a jaw
            pair closing on it.
        jaws_overtravel: Whether the jaws travel further than the gap they leave,
            so they pass each other rather than meeting.
        full_travel_fraction: Fraction of the free travel a close may leave
            unused and still count as having run all of it.
        engagement_margin: How far the achieved travel may sit from the predicted
            one, as a fraction of the free travel.

    Returns:
        The ``verdict`` as one of :data:`CLOSE_ENGAGEMENT_VERDICTS`, the
        ``reason`` naming the sub-case, and a ``finding`` carrying the numbers
        behind it.
    """
    travel = float(achieved_travel)
    free = float(free_travel)
    predicted = float(expected["expected_travel"])
    unused = free - travel
    allowance = abs(free) * float(engagement_margin)
    ran_full = unused <= abs(free) * float(full_travel_fraction)
    stalled_on_object = math.isfinite(predicted) and abs(travel - predicted) <= allowance
    ran = f"the close ran {travel * 1000.0:.1f} mm of its {free * 1000.0:.1f} mm of free travel"
    against = (
        f"where the object's {float(object_width) * 1000.0:.1f} mm puts the jaws onto it at "
        f"{predicted * 1000.0:.1f} mm"
    )

    # The two widths outside the map come first, because they are facts about the
    # pairing rather than about what this close did, and they explain whatever the
    # travel shows. An object the open jaws never admitted is also not between
    # them and stops them nowhere, so a travel-first ladder would report the
    # consequence instead of the cause.
    if expected["wider_than_opening"]:
        return {
            "verdict": "never_engaged",
            "reason": "object_wider_than_opening",
            "finding": (
                f"the jaws admit {float(expected['open_admitted']) * 1000.0:.1f} mm and the object is "
                f"{float(object_width) * 1000.0:.1f} mm across, so it was never between them and {ran} against "
                "nothing. Size the object to the opening, or bolt finger geometry onto jaw bodies that ship bare"
            ),
        }
    if expected["narrower_than_closed"]:
        return {
            "verdict": "never_engaged",
            "reason": "object_out_of_reach",
            "finding": (
                f"the jaws still admit {float(expected['closed_admitted']) * 1000.0:.1f} mm once fully closed and "
                f"the object is {float(object_width) * 1000.0:.1f} mm across, so no close could reach it and {ran} "
                "without the jaws ever coming near it. Use a wider object, or a gripper whose closed opening is "
                "narrower than this one"
            ),
        }

    if not ran_full and stalled_on_object:
        return {"verdict": "engaged", "reason": "stalled_on_object", "finding": None}
    if not ran_full and math.isfinite(predicted) and travel < predicted - allowance:
        return {
            "verdict": "stalled_short",
            "reason": "stalled_clear_of_object",
            "finding": (
                f"the close stopped {travel * 1000.0:.1f} mm into its {free * 1000.0:.1f} mm of free travel, where "
                f"the object's {float(object_width) * 1000.0:.1f} mm puts the jaws onto it at "
                f"{predicted * 1000.0:.1f} mm, so it stalled {(predicted - travel) * 1000.0:.1f} mm short of the "
                f"object with {unused * 1000.0:.1f} mm of travel unused. Either the drives carry too little "
                "authority to close that gap, or a body in the way stopped them. Read the drive stiffness on the "
                "joints the grasp joint map names against a gripper that does grasp, and check the closed jaw path "
                "for an obstruction"
            ),
        }

    if not engagement["object_between_jaws"]:
        return {
            "verdict": "never_engaged",
            "reason": "jaws_missed",
            "finding": (
                f"no part of the object finished inside the box the jaw pair encloses, so {ran} beside the object "
                f"rather than onto it, {against}. This is where the approach put the tool rather than what the "
                "jaws did: check the tool centre point against where the jaws meet, and the roll about the "
                "approach axis"
            ),
        }
    if jaw_travel_regime != "parallel_jaw":
        return {
            "verdict": "never_engaged",
            "reason": "fingers_close_past_object",
            "finding": (
                f"the widest finger pair does not oppose across the object - jaw travel reads "
                f"'{jaw_travel_regime}' against the approach axis - so {ran} with the fingers curling through the "
                f"space beside it, {against}. An opening of "
                f"{float(expected['open_admitted']) * 1000.0:.1f} mm around a "
                f"{float(object_width) * 1000.0:.1f} mm object leaves them closing in mostly empty space. This is "
                "the approach strategy rather than the frames: an open hand splayed wider than the gap it closes "
                "to needs a preshape, or an object sized to the pads that do oppose"
            ),
        }
    if jaws_overtravel:
        return {
            "verdict": "never_engaged",
            "reason": "jaws_interleave",
            "finding": (
                f"{ran}, {against}, and the jaws travel further than the "
                f"{float(expected['open_admitted']) * 1000.0:.1f} mm they leave between their faces, so they pass "
                "each other rather than meeting at a common point. There is no opposing pad pair for the object to "
                "sit between, so it is passed rather than pinched. Bolt opposing finger geometry onto the jaw "
                "bodies; no definition change corrects it"
            ),
        }
    return {
        "verdict": "never_engaged",
        "reason": "closed_past_object",
        "finding": (
            f"{ran}, {against}, so nothing stopped the jaws where the object is and it was not pinched however "
            "close the two finished. Confirm the colliders on the jaw bodies and on the object against a captured "
            "frame, and check whether the object was still where it was placed when the jaws closed - "
            "approach_clear reports that"
        ),
    }


def _gate_approach_clear(readings: Mapping[str, Any], tolerance: float, probe_tolerance: float) -> dict[str, Any]:
    """Check that descending to the grasp pose with the jaws open left the object where it was.

    This is the one check that isolates the approach from the grasp. An object
    the gripper body pushed on the way down is already somewhere other than where
    the jaws will close, so every later reading describes a different experiment
    from the one that was set up - and a lift judged after a collided descent is
    indistinguishable from one judged after a clean descent once the object has
    moved.

    What the object did is compared against what it does while nothing is
    happening. The drift a resting body shows over the same frame count is
    measured immediately beforehand, so the noise the verdict is read against is
    a measurement rather than a constant, and the constant is only a floor under
    it.

    The descent itself is cross-checked against what was commanded, because a
    still object is evidence of nothing when the tool never arrived. That failure
    is reported as its own finding rather than as a clean approach.
    """
    displacement = float(np.linalg.norm(np.asarray(readings["object_displacement"], dtype=np.float64)))
    rest_drift = float(readings["object_rest_drift"])
    commanded = np.asarray(readings["commanded_descent"], dtype=np.float64)
    measured = np.asarray(readings["tool_displacement"], dtype=np.float64)
    descent_disagreement = float(np.linalg.norm(measured - commanded))

    # A non-finite reading has to be tested for rather than compared: it loses
    # every comparison it takes part in, so an object on a diverged articulation
    # would report a displacement of zero and read as a clean approach.
    diverged = _is_diverged(displacement, rest_drift, descent_disagreement)
    allowance = float(tolerance) + (0.0 if diverged else rest_drift)
    descended = bool(readings["reached"]) and not diverged and descent_disagreement <= float(probe_tolerance)
    clear = not diverged and displacement <= allowance

    finding = None
    if diverged:
        finding = _DIVERGENCE_FINDING
    elif not descended:
        finding = (
            f"the tool point finished {descent_disagreement * 1000.0:.1f} mm from the descent it was commanded, "
            f"against a {float(probe_tolerance) * 1000.0:.1f} mm allowance, so the approach this gate judges did "
            "not happen and an object that has not moved is no evidence that it is clear. Fix the tracking first: "
            "the lateral_axes gate is what reports whether a commanded translation reaches the tool"
        )
    elif not clear:
        finding = (
            f"the object moved {displacement * 1000.0:.1f} mm while the gripper descended onto it with its jaws "
            f"open, against the {allowance * 1000.0:.1f} mm allowed - {float(tolerance) * 1000.0:.1f} mm plus the "
            f"{rest_drift * 1000.0:.1f} mm it drifted at rest over the same {int(readings['rest_frames'])} frames. "
            "The approach collided with the object rather than clearing it, so the jaws close on an object that is "
            "no longer where it was placed. A tool centre point authored too shallow puts the gripper body onto "
            "the object before the jaws reach it, so check tcp.translation against the jaw depth span the "
            "tool_frame gate reports, then the approach axis, then whether the gripper body is wider than the "
            "space it descends into"
        )
    return {
        "checked": True,
        "object_displacement": tuple(float(value) for value in readings["object_displacement"]),
        "object_displacement_distance": displacement,
        "object_rest_drift": rest_drift,
        "rest_frames": int(readings["rest_frames"]),
        "displacement_allowance": allowance,
        "displacement_excess": displacement - allowance,
        "tolerance": float(tolerance),
        "commanded_descent": tuple(float(value) for value in commanded),
        "tool_displacement": tuple(float(value) for value in measured),
        "descent_disagreement": descent_disagreement,
        "descent_tolerance": float(probe_tolerance),
        "descended": descended,
        "object_read_path": readings["object_read_path"],
        "object_pose_disagreement": readings["object_pose_disagreement"],
        "diverged": diverged,
        "finding": finding,
        "passed": descended and clear,
    }


def _gate_close_engages(
    readings: Mapping[str, Any],
    *,
    full_travel_fraction: float = _DEFAULT_FULL_TRAVEL_FRACTION,
    engagement_margin: float = _DEFAULT_ENGAGEMENT_MARGIN,
) -> dict[str, Any]:
    """Check that the close stalled on the object, and report which of three things it did.

    The verdict is three-way rather than a pass or a fail, because the two
    failures either side of a working close are not the same problem and the
    successful case looks like one of them from the joint positions alone. Jaws
    that stop at the object's surface have engaged it. Jaws that stop well short
    of it with travel unused have been stopped by something else. Jaws that run
    the whole travel they have when nothing is in the way were never stopped at
    all, and that is a failed grasp however complete the close looks.

    Both quantities the verdict rests on are obtained twice over. The travel is
    measured with the object present here and without it at the Measure stage, by
    the same method in the same units, so the difference between them is what the
    object took away. The travel is then compared against the one the object's
    width predicts through the gripper's own measured opening, which is derived
    rather than measured and is what says the thing that stopped the jaws was the
    object rather than their own limit.

    The jaws are also settled to rest before the travel is read, because a drive
    that is soft relative to its stroke is still travelling when a frame count
    elapses. Reading it then understates the travel, which is the one reading
    that would turn a close that ran its whole travel into one that appears to
    have stalled on something.
    """
    free_travel = float(readings["free_travel"])
    achieved = float(readings["achieved_travel"])
    engagement = readings["engagement"]
    measured = readings["measured"]
    object_width = float(engagement["object_width"])

    if _is_diverged(free_travel, achieved, object_width, *engagement["jaw_clearances"]):
        return {
            "checked": True,
            "verdict": None,
            "reason": "unreadable",
            "free_travel": free_travel,
            "achieved_travel": achieved,
            "object_width": object_width,
            "diverged": True,
            "finding": _DIVERGENCE_FINDING,
            "passed": False,
        }

    expected = _expected_close_travel(measured, object_width)
    classification = _classify_close(
        free_travel=free_travel,
        achieved_travel=achieved,
        expected=expected,
        engagement=engagement,
        object_width=object_width,
        jaw_travel_regime=str(measured["jaw_travel_regime"]),
        jaws_overtravel=bool(measured["jaws_overtravel"]),
        full_travel_fraction=full_travel_fraction,
        engagement_margin=engagement_margin,
    )
    finding = classification["finding"]
    if not readings["settled"]:
        finding = (
            f"the jaws were still moving after {int(readings['frames_to_rest'])} frames, so the "
            f"{achieved * 1000.0:.1f} mm of travel this verdict reads is a point on the way rather than the pose "
            "they stalled in, and a travel read in transit understates itself. Raise the drive stiffness, or give "
            f"the settle a longer limit. {finding or 'The verdict above is what that reading classified as.'}"
        )
    return {
        "checked": True,
        "verdict": classification["verdict"],
        "reason": classification["reason"],
        "free_travel": free_travel,
        "achieved_travel": achieved,
        "expected_travel": float(expected["expected_travel"]),
        "travel_disagreement": achieved - float(expected["expected_travel"]),
        "expected_travel_basis": expected["basis"],
        "travel_unused": free_travel - achieved,
        "travel_fraction": achieved / free_travel if abs(free_travel) > 1e-12 else float("nan"),
        "full_travel_fraction": float(full_travel_fraction),
        "engagement_margin": float(engagement_margin),
        "engagement_allowance": abs(free_travel) * float(engagement_margin),
        "open_travel_disagreement": float(readings["open_travel_disagreement"]),
        "object_width": object_width,
        "object_half_width": float(engagement["object_half_width"]),
        "open_admitted": float(expected["open_admitted"]),
        "closed_admitted": float(expected["closed_admitted"]),
        "object_between_jaws": bool(engagement["object_between_jaws"]),
        # Reported rather than read as a verdict. A grasp taken deliberately up
        # the side of a tall object leaves its centre outside the jaws while the
        # jaws are squarely on it, which is normal and is what
        # grasp_height_offset is for.
        "object_centre_between_jaws": bool(engagement.get("object_centre_between_jaws", True)),
        # Reported as evidence rather than read as the verdict. A jaw bracket
        # that crosses the centre line puts a jaw's bounding box where the object
        # is while its faces are nowhere near it, which is the same reason
        # jaw_closure refuses to judge by the closed jaw boxes.
        "jaw_clearances": tuple(float(value) for value in engagement["jaw_clearances"]),
        "worst_clearance": float(engagement["worst_clearance"]),
        "gap_measurable": bool(measured["gap_measurable"]),
        "jaws_overtravel": bool(measured["jaws_overtravel"]),
        "jaw_travel_regime": str(measured["jaw_travel_regime"]),
        "jaw_axis": tuple(float(value) for value in readings["jaw_axis"]),
        "jaw_axis_source": readings["jaw_axis_source"],
        "jaw_axis_disagreement_degrees": float(readings["jaw_axis_disagreement_degrees"]),
        "settled": bool(readings["settled"]),
        "frames_to_rest": int(readings["frames_to_rest"]),
        "diverged": False,
        "finding": finding,
        "passed": classification["verdict"] == "engaged" and bool(readings["settled"]),
    }


def _gate_lift_holds(verdict: Mapping[str, Any], lift_height: float, probe_tolerance: float) -> dict[str, Any]:
    r"""Check that the lift carried the object, from the three-part geometric predicate.

    The predicate itself is :func:`verify_grasp_held` and is left exactly as it
    is, because it is the part of the Prove stage that every validated gripper
    was judged with. What this adds is the one cross-check the predicate cannot
    make from two snapshots of the object\\: whether the tool performed the lift
    it was commanded. An object that did not rise is only evidence about the
    grasp once the tool that was supposed to carry it did rise.

    The predicate's documented blind spot is carried forward rather than glossed.
    Geometry cannot separate a grasp from an object wedged against the gripper
    housing, and both give a rise, a hold, and co-motion. ``approach_clear`` is
    what detects the descent that wedges an object in the first place, so read
    the two gates together\\: a lift that holds behind an approach that collided
    is the shape a wedge takes.
    """
    tool_rise = float(verdict["tcp_displacement"][2])
    lift_disagreement = abs(tool_rise - float(lift_height))
    diverged = _is_diverged(tool_rise, verdict["object_z_delta"], verdict["tcp_object_distance"])
    lifted = not diverged and lift_disagreement <= float(probe_tolerance)

    findings = [] if diverged else list(verdict["findings"])
    if diverged:
        findings.append(_DIVERGENCE_FINDING)
    elif not lifted:
        findings.insert(
            0,
            f"the tool rose {tool_rise * 1000.0:+.1f} mm against the {float(lift_height) * 1000.0:.1f} mm "
            f"commanded, against a {float(probe_tolerance) * 1000.0:.1f} mm allowance, so the lift this gate "
            "judges did not happen and the object staying put is no evidence about the grasp",
        )
    return {
        "checked": True,
        "predicate_held": bool(verdict["held"]),
        "checks": dict(verdict["checks"]),
        "object_z_delta": float(verdict["object_z_delta"]),
        "required_rise": float(verdict["required_rise"]),
        "rise_shortfall": float(verdict["required_rise"]) - float(verdict["object_z_delta"]),
        "tcp_object_distance": float(verdict["tcp_object_distance"]),
        "grasp_radius": float(verdict["grasp_radius"]),
        "slip_distance": float(verdict["slip_distance"]),
        "slip_tolerance": float(verdict["slip_tolerance"]),
        "tool_rise": tool_rise,
        "commanded_lift": float(lift_height),
        "lift_disagreement": lift_disagreement,
        "lift_tolerance": float(probe_tolerance),
        "lifted": lifted,
        "diverged": diverged,
        "findings": findings,
        "finding": findings[0] if findings else None,
        "confirmation": verdict["confirmation"],
        "passed": bool(verdict["held"]) and lifted,
    }


async def _translate_tool_async(
    context: Mapping[str, Any],
    side: str,
    translation: np.ndarray,
    *,
    tolerance: float,
    settle_steps: int,
) -> dict[str, Any]:
    r"""Translate one side's tool point by a world vector, leaving its orientation alone.

    The root joint welds the tool frame to the floating root, so translating the
    root by a vector translates the tool point by the same vector. Commanding the
    translation relative to the pose the rig is already at is what keeps the
    Prove stage from inventing an approach\\: the caller decides where the tool
    stands off, and each gate moves it from there.

    Args:
        context: Context from
            :func:`~isaacsim.replicator.teleop.setup_floating_gripper_controllers_async`.
        side: Controller side to move.
        translation: World vector the tool point should travel.
        tolerance: Position accuracy the move is gated on.
        settle_steps: Frames the final target is held for.

    Returns:
        The move report, with ``reached`` false when no target could be read.
    """
    target = _commanded_target_pose(context, side)
    if target is None:
        return {"reached": False}
    position, orientation = target
    return await _command_target_async(
        context,
        side,
        position + np.asarray(translation, dtype=np.float64),
        orientation,
        tolerance=tolerance,
        settle_steps=settle_steps,
    )


async def verify_grasp_async(
    context: Mapping[str, Any],
    object_path: str,
    *,
    side: str | None = None,
    measured: Mapping[str, Mapping[str, Any]] | None = None,
    grasp_position: Sequence[float] | None = None,
    lift_height: float = _DEFAULT_LIFT_HEIGHT,
    settle_steps: int = 60,
    settle_limit: int = _DEFAULT_SETTLE_LIMIT,
    rest_tolerance: float = _DEFAULT_REST_TOLERANCE,
    approach_tolerance: float = _DEFAULT_APPROACH_DISPLACEMENT_TOLERANCE,
    full_travel_fraction: float = _DEFAULT_FULL_TRAVEL_FRACTION,
    engagement_margin: float = _DEFAULT_ENGAGEMENT_MARGIN,
    probe_tolerance: float = _DEFAULT_PROBE_TOLERANCE,
    rise_fraction: float = _DEFAULT_RISE_FRACTION,
    grasp_radius: float = _DEFAULT_GRASP_RADIUS,
    slip_tolerance: float = _DEFAULT_SLIP_TOLERANCE,
) -> dict[str, Any]:
    """Run the Prove-stage grasp gates against one object and report every result.

    This is the Prove stage, and it splits what used to be one verdict into the
    three causes a failed grasp has. A gripper that collided with the object on
    the way down, one that did not close all the way, and one that closed through
    where the object was all lift nothing, and nothing in a lift verdict
    separates them. The gates run in :data:`GRASP_GATES` order, which is most
    upstream first, and a failure at one is only interpretable when the earlier
    ones passed: a close judged against an object the descent already moved is
    judged against a different experiment from the one that was set up.

    Every gate reports a measurement beside an independently obtained value for
    the same quantity and the disagreement between them, never a bare verdict.
    ``approach_clear`` compares what the object did during the descent against
    what it does at rest over the same frames, and the descent against what was
    commanded. ``close_engages`` compares the travel achieved with the object
    present against the free travel the Measure stage recorded without it, and
    against the travel the object's own width predicts through the gripper's
    measured opening. ``lift_holds`` compares the object's rise against the
    fraction of the commanded lift required, and the tool's own rise against that
    lift.

    The rig is left where the lift finished rather than returned to where it
    began, because re-opening the jaws would drop an object that is being held
    and destroy the evidence a captured frame confirms the verdict against.

    Args:
        context: Context returned by
            :func:`~isaacsim.replicator.teleop.setup_floating_gripper_controllers_async`,
            with the tool already standing off above the object. The approach
            these gates judge is the final descent, because that is the motion
            that collides.
        object_path: Prim path of the object to grasp.
        side: Controller side to judge. Defaults to the context's first active
            side.
        measured: Report from :func:`measure_floating_gripper_frames_async`,
            whose free jaw travel ``close_engages`` reads. Pass None to have one
            taken here, which commands the jaws closed at the pose the tool
            currently stands at, so it has to be clear of the object.
        grasp_position: World position to put the tool point at before closing.
            Defaults to the object's measured box centre.
        lift_height: Lift commanded after the close, in metres.
        settle_steps: Frames each commanded motion and each grasp command is held
            for, and the count the object's rest drift is measured over.
        settle_limit: Frames the jaws are given to come to rest before the close
            is reported as still moving rather than read anyway. A soft drive
            reads a shorter stroke while it is still travelling, which understates
            the travel the verdict is read from.
        rest_tolerance: Per-sample DOF change below which the jaws count as at
            rest.
        approach_tolerance: How far the object may move during the descent, on
            top of the drift it shows at rest.
        full_travel_fraction: Fraction of the free travel a close may leave
            unused and still count as having run all of it.
        engagement_margin: How far the travel a close achieved may sit from the
            travel the object's width predicts and still count as having stalled
            on the object, as a fraction of the free travel.
        probe_tolerance: How far the tool point may finish from a commanded
            descent or lift.
        rise_fraction: Fraction of `lift_height` the object has to gain.
        grasp_radius: How far the object may sit from the tool point.
        slip_tolerance: How far the object's displacement may differ from the
            tool's.

    Returns:
        ``passed`` for the grasp as a whole, ``failed_gates`` in
        :data:`GRASP_GATES` order, ``findings`` naming the real problem behind
        each failure, ``verdict`` as the ``close_engages`` outcome, ``snapshots``
        bracketing the lift, and a ``gates`` mapping with the numbers behind every
        result.

    Raises:
        RuntimeError: If the timeline is not playing, since every gate observes
            simulated bodies, if the object cannot be read as a simulated rigid
            body, or if the side exposes no jaw pair.

    Example:

    .. code-block:: python

        >>> import asyncio
        >>> from isaacsim.replicator.teleop import GRASP_GATES, verify_grasp_async

        >>> report = asyncio.ensure_future(
        ...     verify_grasp_async(context, "/World/Objects/BluePost")
        ... )  # doctest: +NO_CHECK
        >>> report["failed_gates"], report["gates"]["close_engages"]["reason"]  # doctest: +NO_CHECK
        (['close_engages', 'lift_holds'], 'jaws_interleave')
    """
    if not app_utils.is_playing():
        raise RuntimeError("Grasp verification observes simulated bodies, so the timeline has to be playing")
    if _read_simulated_position(object_path) is None:
        raise RuntimeError(
            f"'{object_path}' could not be read as a simulated rigid body. A grasp is judged from the pose physics "
            "gives the object, so an object with no UsdPhysics.RigidBodyAPI cannot be approached, closed on, or "
            "lifted."
        )

    resolved_side = side if side is not None else context["active_sides"][0]
    if measured is None:
        measured = await measure_floating_gripper_frames_async(context, settle_steps=int(settle_steps))
    side_measured = measured[resolved_side]

    paths = context["paths"][resolved_side]
    articulation = _gripper_articulation(paths)
    jaw_paths = list(side_measured["jaw_paths"])

    # The jaws are opened and settled to rest first, so the travel this stage
    # measures starts from the same pose the free travel it is compared against
    # was measured from.
    await set_floating_gripper_grasp_async(context, False, settle_steps=int(settle_steps))
    if articulation is not None:
        await _settle_dofs_async(articulation, settle_limit, rest_tolerance)
    opened = _jaw_geometry(jaw_paths)

    # What the object does while nothing is happening, over the same frame count
    # the descent is settled for, so the noise the approach verdict is read
    # against is measured rather than assumed.
    rest_before = _read_simulated_position(object_path)
    await app_utils.update_app_async(steps=int(settle_steps))
    rest_after = _read_simulated_position(object_path)
    rest_drift = (
        float("nan")
        if rest_before is None or rest_after is None
        else float(np.linalg.norm(np.asarray(rest_after) - np.asarray(rest_before)))
    )

    box_before = _read_object_box(object_path)
    target_position = (
        np.asarray(box_before["centre"], dtype=np.float64)
        if grasp_position is None
        else np.asarray(grasp_position, dtype=np.float64)
    )
    tool_before, _ = _read_world_pose(paths["tcp"])
    commanded_descent = target_position - tool_before
    descent = await _translate_tool_async(
        context,
        resolved_side,
        commanded_descent,
        tolerance=probe_tolerance,
        settle_steps=int(settle_steps),
    )
    tool_after, _ = _read_world_pose(paths["tcp"])
    box_descended = _read_object_box(object_path)

    approach = _gate_approach_clear(
        {
            "object_displacement": np.asarray(box_descended["centre"]) - np.asarray(box_before["centre"]),
            "object_rest_drift": rest_drift,
            "rest_frames": int(settle_steps),
            "commanded_descent": commanded_descent,
            "tool_displacement": tool_after - tool_before,
            "reached": bool(descent.get("reached")),
            "object_read_path": box_descended["read_path"],
            "object_pose_disagreement": box_descended["pose_disagreement"],
        },
        approach_tolerance,
        probe_tolerance,
    )

    before = read_grasp_snapshot(context, object_path, side=resolved_side, label="before_grasp")
    await set_floating_gripper_grasp_async(context, True, settle_steps=int(settle_steps))
    settled, frames_to_rest = True, 0
    if articulation is not None:
        _, frames_to_rest, settled = await _settle_dofs_async(articulation, settle_limit, rest_tolerance)
    closed = _jaw_geometry(jaw_paths)

    achieved_travel = float(opened["separation"] - closed["separation"])
    # The travel direction the jaws actually took is the axis every clearance is
    # projected onto, because a rig reoriented since the Measure stage carries its
    # jaw axis into a different world direction. A close that moved nothing
    # leaves that difference as noise, so the measured axis is used instead and
    # the report says which it was.
    if abs(achieved_travel) > _DEFAULT_JAW_MOTION:
        jaw_axis = _kinematic_jaw_axis(opened, closed)
        jaw_axis_source = "jaw travel during this close"
    else:
        jaw_axis = np.asarray(side_measured["jaw_axis"], dtype=np.float64)
        jaw_axis_source = "the measurement pass, since this close moved the jaws by nothing"

    engage = _gate_close_engages(
        {
            "free_travel": float(side_measured["stroke"]),
            "achieved_travel": achieved_travel,
            "open_travel_disagreement": abs(float(opened["separation"]) - float(side_measured["open_separation"])),
            "engagement": _measure_jaw_engagement(closed, _read_object_box(object_path), jaw_axis),
            "measured": side_measured,
            "jaw_axis": jaw_axis,
            "jaw_axis_source": jaw_axis_source,
            "jaw_axis_disagreement_degrees": _angle_between_degrees(jaw_axis, side_measured["jaw_axis"]),
            "settled": settled,
            "frames_to_rest": frames_to_rest,
        },
        full_travel_fraction=full_travel_fraction,
        engagement_margin=engagement_margin,
    )

    await _translate_tool_async(
        context,
        resolved_side,
        np.asarray(_WORLD_UP, dtype=np.float64) * float(lift_height),
        tolerance=probe_tolerance,
        settle_steps=int(settle_steps),
    )
    after = read_grasp_snapshot(context, object_path, side=resolved_side, label="after_lift")
    lift = _gate_lift_holds(
        verify_grasp_held(
            before,
            after,
            lift_height=lift_height,
            rise_fraction=rise_fraction,
            grasp_radius=grasp_radius,
            slip_tolerance=slip_tolerance,
        ),
        lift_height,
        probe_tolerance,
    )

    gates = {"approach_clear": approach, "close_engages": engage, "lift_holds": lift}
    failed = [name for name in GRASP_GATES if not gates[name]["passed"]]
    findings = []
    for name in failed:
        gate = gates[name]
        findings += [f"{name}: {finding}" for finding in gate.get("findings", ())]
        if gate.get("finding") and gate["finding"] not in gate.get("findings", ()):
            findings.append(f"{name}: {gate['finding']}")
    return {
        "gripper": context["assignments"][resolved_side],
        "object_path": str(object_path),
        "side": resolved_side,
        "passed": not failed,
        "verdict": engage["verdict"],
        "failed_gates": failed,
        "findings": findings,
        "snapshots": {"before": before, "after": after},
        "measured": side_measured,
        "gates": gates,
    }
