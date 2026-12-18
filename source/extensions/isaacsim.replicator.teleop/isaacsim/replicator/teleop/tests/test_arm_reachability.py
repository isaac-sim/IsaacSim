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

"""Tests for the arm reachability taxonomy and the workspace envelope behind it.

The property these tests exist to hold is that an unreachable target and an arm
that failed to track are told apart. An out-of-reach target is a task-authoring
error - the object should be re-placed, not the arm blamed - and it also leaves
the arm stretched out against a joint limit, so a classifier that tested the
posture first would report every such task as a broken arm.

The verdict is a pure function of the evidence gathered after settling, so the
classification tests need no stage and pin the priority order directly. The
articulation tests then produce each verdict for real on a procedural arm whose
geometry, joint axes, and joint limits are all authored by the test, which is
what makes a degenerate posture and a pinned joint deterministic rather than
incidental.
"""

from __future__ import annotations

import math
from typing import Any
from unittest.mock import patch

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
import omni.kit.test
import omni.replicator.core
import omni.timeline
import omni.usd
from isaacsim.core.experimental.prims import XformPrim
from isaacsim.replicator.teleop import (
    ARM_MOVE_STATUSES,
    is_position_in_workspace,
    measure_arm_manipulability,
    measure_arm_workspace,
    measure_envelope_base_drift,
    move_arms_to_targets_async,
    register_arm_spec,
    setup_arm_controllers_async,
    stop_arm_controllers,
    unregister_arm_spec,
    workspace_anchor_position,
)
from isaacsim.replicator.teleop.arm_workspace import (
    _classify_position,
    _fit_inner_box,
    _joint_sampling_range,
    _read_base_frame,
)
from isaacsim.replicator.teleop.scripted_arm import (
    _apply_home_joint_positions,
    _classify_arm_move,
    _read_end_effector_poses,
    _residual_trend,
    _test_target_against_envelope,
)
from pxr import Gf, UsdGeom, UsdPhysics

ARM_NAME = "test_reach_arm"
ROBOT_PATH = "/World/Robot"
BASE_PATH = f"{ROBOT_PATH}/base_link"
ANCHOR_PATH = f"{ROBOT_PATH}/root_joint"
CHAIN_JOINTS = ("joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6")
EE_LINK = f"link_{len(CHAIN_JOINTS)}"

# Each link sits one segment further out along +X and every joint is authored at
# the midpoint between the two bodies it relates, so a straight arm puts its end
# effector exactly `len(CHAIN_JOINTS) * SEGMENT` from the base and the envelope
# has a closed-form answer to check against.
SEGMENT = 0.15
STRAIGHT_REACH = len(CHAIN_JOINTS) * SEGMENT

# Six joints, because a shorter chain cannot serve a six-degree-of-freedom pose
# target at all: a differential solver settles on a least-squares compromise
# between position and orientation, and the position residual it leaves does not
# shrink with more settle frames. That reads as a tracking failure when it is a
# property of the arm, and it would make `tracked` unreachable on this fixture.
DISTINCT_AXES = ("Z", "Y", "Y", "Z", "Y", "Z")
PARALLEL_AXES = ("Z",) * len(CHAIN_JOINTS)

# Position-drive gains for the authored joints, near critical damping for the
# chain's effective inertia. A heavily overdamped drive follows a target so
# slowly that IK looks like it is failing when it is only being waited on.
DRIVE_STIFFNESS = 1.0e5
DRIVE_DAMPING = 6.0e2
DRIVE_MAX_FORCE = 1.0e6

# Wide enough not to constrain any move these tests make, and finite so a drive
# target stays inside the one turn either way that PhysX accepts.
DEFAULT_JOINT_LIMIT_DEGREES = (-170.0, 170.0)

# Radians. Folds the arm off its fully extended zero pose, so an anchor placed a
# fraction of the reach away from the tool lands inside the workspace. Every joint
# is named, so returning to this posture puts the whole arm back rather than the
# three joints that happen to be bent.
FOLDED_HOME = {
    "joint_1": 0.0,
    "joint_2": -0.6,
    "joint_3": 1.2,
    "joint_4": 0.0,
    "joint_5": 0.5,
    "joint_6": 0.0,
}

# The tracking tests still leave orientation loose, because the point under test
# is where the arm can be positioned. The limit test does the opposite, since a
# wrist that cannot turn is exactly what it is about.
LOOSE_ORIENTATION = math.radians(30.0)


def _make_arm_spec(**overrides: Any) -> dict[str, Any]:
    """Build an arm definition for the procedural articulation.

    Args:
        **overrides: Top-level fields replacing the defaults.

    Returns:
        Arm definition mapping.
    """
    spec: dict[str, Any] = {
        "name": ARM_NAME,
        "asset_path": "/Isaac/Robots/UniversalRobots/ur3e/ur3e.usd",
        "root_xform_name": "test_reach_root_xform",
        "arm_prim_name": "test_reach_arm",
        "end_effector": {
            "link_name": EE_LINK,
            "rotation_offset_degrees": [0.0, 0.0, 0.0],
            "chain_joints": list(CHAIN_JOINTS),
        },
        # A folded starting posture, for the same reason both shipped arms declare
        # one: at the authored zero this arm is laid out straight at its maximum
        # reach, where every anchor around it lands outside the workspace.
        "home_joint_positions": dict(FOLDED_HOME),
        "ik": {"solver": "position-based", "settle_steps": 120},
    }
    spec.update(overrides)
    return spec


def _build_arm(
    *,
    axes: tuple[str, ...] = DISTINCT_AXES,
    limits_degrees: dict[str, tuple[float, float]] | None = None,
) -> str:
    """Author a six-joint arm with explicit joint frames, axes, and limits.

    Args:
        axes: Rotation axis token per chain joint.
        limits_degrees: Lower and upper limit per joint name. A joint with no
            entry is authored without limits and is free to turn.

    Returns:
        Prim path of the articulation root.
    """
    stage = stage_utils.get_current_stage()
    UsdPhysics.Scene(stage_utils.define_prim("/World/PhysicsScene", "PhysicsScene")).CreateGravityMagnitudeAttr(0.0)
    stage_utils.define_prim(ROBOT_PATH, "Xform")

    base = UsdGeom.Cube.Define(stage, BASE_PATH)
    base.CreateSizeAttr(0.1)
    UsdPhysics.RigidBodyAPI.Apply(base.GetPrim())
    UsdPhysics.MassAPI.Apply(base.GetPrim()).CreateMassAttr(5.0)

    previous = base.GetPath()
    for index, name in enumerate(CHAIN_JOINTS, start=1):
        link = UsdGeom.Cube.Define(stage, f"{ROBOT_PATH}/link_{index}")
        link.CreateSizeAttr(0.1)
        link.AddTranslateOp().Set(Gf.Vec3d(SEGMENT * index, 0.0, 0.0))
        UsdPhysics.RigidBodyAPI.Apply(link.GetPrim())
        UsdPhysics.MassAPI.Apply(link.GetPrim()).CreateMassAttr(1.0)

        joint = UsdPhysics.RevoluteJoint.Define(stage, f"{ROBOT_PATH}/{name}")
        joint.CreateBody0Rel().SetTargets([previous])
        joint.CreateBody1Rel().SetTargets([link.GetPath()])
        joint.CreateAxisAttr(axes[index - 1])
        # Both frames have to place the joint at the same point, or PhysX anchors
        # every link on the base and the arm has no extent at all.
        joint.CreateLocalPos0Attr(Gf.Vec3f(SEGMENT * 0.5, 0.0, 0.0))
        joint.CreateLocalPos1Attr(Gf.Vec3f(-SEGMENT * 0.5, 0.0, 0.0))
        # Every joint carries a finite limit, including the ones a test does not
        # narrow. PhysX refuses a drive target outside one turn either way, and
        # an unlimited joint driven by IK near a degenerate posture winds past
        # that and errors every frame.
        lower, upper = (limits_degrees or {}).get(name, DEFAULT_JOINT_LIMIT_DEGREES)
        joint.CreateLowerLimitAttr(float(lower))
        joint.CreateUpperLimitAttr(float(upper))
        # A joint with no drive ignores a position target, so IK would command
        # this arm every frame and nothing would move.
        drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(DRIVE_STIFFNESS)
        drive.CreateDampingAttr(DRIVE_DAMPING)
        drive.CreateMaxForceAttr(DRIVE_MAX_FORCE)
        previous = link.GetPath()

    anchor = UsdPhysics.FixedJoint.Define(stage, ANCHOR_PATH)
    anchor.CreateBody1Rel().SetTargets([base.GetPath()])
    UsdPhysics.ArticulationRootAPI.Apply(anchor.GetPrim())
    return ANCHOR_PATH


def _shell_occupancy(shape: int, cell_size: float, inner: float, outer: float) -> tuple[np.ndarray, np.ndarray]:
    """Build an occupancy grid shaped like a hollow spherical shell.

    An arm's reachable set is a shell, not a ball, which is the shape that makes
    "fit a box to it" a question rather than a formality.

    Args:
        shape: Cells per axis.
        cell_size: Cell edge length.
        inner: Inner shell radius.
        outer: Outer shell radius.

    Returns:
        Grid origin and the boolean occupancy array.
    """
    origin = np.full(3, -0.5 * shape * cell_size, dtype=np.float64)
    axis = origin[0] + (np.arange(shape) + 0.5) * cell_size
    grid = np.stack(np.meshgrid(axis, axis, axis, indexing="ij"), axis=-1)
    radius = np.linalg.norm(grid, axis=-1)
    return origin, (radius >= inner) & (radius <= outer)


class TestArmMoveClassification(omni.kit.test.AsyncTestCase):
    """Characterize the verdict a move report reaches from its own evidence."""

    def _classify(self, **overrides: Any) -> str:
        """Classify a move from healthy evidence with the named fields replaced."""
        evidence: dict[str, Any] = {
            "tracked": False,
            "envelope_check": {"inside": True, "reason": None},
            "min_singular_value": 0.12,
            "singular_value_floor": 1e-3,
            "joints_at_limit": [],
        }
        evidence.update(overrides)
        return _classify_arm_move(**evidence)

    async def test_status_set_runs_from_the_targets_fault_to_the_arms(self) -> None:
        """The verdict order names the owner furthest upstream of the problem."""
        self.assertEqual(ARM_MOVE_STATUSES, ("tracked", "unreachable", "singular", "limited", "untracked"))

    async def test_arrival_outranks_every_other_signal(self) -> None:
        """An arm inside both tolerances tracked, whatever its posture looks like."""
        self.assertEqual(
            self._classify(
                tracked=True,
                envelope_check={"inside": False, "reason": "beyond the measured reach"},
                min_singular_value=0.0,
                joints_at_limit=[{"joint": "joint_1"}],
            ),
            "tracked",
        )

    async def test_unreachable_outranks_the_posture_it_forces(self) -> None:
        """A target outside the envelope is the task's fault, not the arm's."""
        # An out-of-reach target leaves the arm stretched out, which is both a
        # badly conditioned posture and a joint against its limit. Reporting
        # either of those would blame the arm for where the object was placed.
        self.assertEqual(
            self._classify(
                envelope_check={"inside": False, "reason": "beyond the measured reach"},
                min_singular_value=0.0,
                joints_at_limit=[{"joint": "joint_1", "position": 3.14, "lower": -3.14, "upper": 3.14}],
            ),
            "unreachable",
        )

    async def test_degenerate_posture_outranks_a_joint_limit(self) -> None:
        """A degenerate Jacobian invalidates the step a limit only constrains."""
        self.assertEqual(
            self._classify(min_singular_value=0.0, joints_at_limit=[{"joint": "joint_3"}]),
            "singular",
        )

    async def test_joint_against_its_limit_reports_limited(self) -> None:
        """A reachable target missed with a pinned joint is the posture's fault."""
        self.assertEqual(self._classify(joints_at_limit=[{"joint": "joint_3"}]), "limited")

    async def test_no_named_cause_reports_untracked(self) -> None:
        """A reachable target, a healthy posture, and a miss leaves tracking."""
        self.assertEqual(self._classify(), "untracked")

    async def test_an_unmeasured_envelope_cannot_report_unreachable(self) -> None:
        """Without an envelope the verdict falls through instead of guessing."""
        self.assertEqual(self._classify(envelope_check=None), "untracked")

    async def test_an_envelope_that_cannot_answer_is_not_an_answer_of_outside(self) -> None:
        """A suppressed reach test falls through rather than blaming the task.

        An envelope is anchored to the base pose it was measured at, so a
        repositioned arm has one that answers about somewhere it no longer is.
        The reach test then reports ``inside`` as None, which is a refusal to
        judge and has to be told apart from a target that is genuinely out of
        reach.
        """
        self.assertEqual(
            self._classify(envelope_check={"inside": None, "reason": "the arm base has moved"}),
            "untracked",
        )

    async def test_an_unreadable_jacobian_cannot_report_singular(self) -> None:
        """A manipulability that could not be measured is not a measurement of zero."""
        self.assertEqual(self._classify(min_singular_value=float("nan")), "untracked")

    async def test_singular_floor_is_a_threshold_not_a_zero_test(self) -> None:
        """A posture just inside the floor is degenerate; just outside it is not."""
        self.assertEqual(self._classify(min_singular_value=9e-4), "singular")
        self.assertEqual(self._classify(min_singular_value=1.1e-3), "untracked")


class TestHeldResidualTrend(omni.kit.test.AsyncTestCase):
    """Characterize the held-residual reading that separates lag from a stop."""

    async def test_a_falling_residual_reads_as_still_converging(self) -> None:
        """An arm behind its target is told apart from one that stopped short."""
        self.assertEqual(_residual_trend([0.0435, 0.0210, 0.0090, 0.0021], 60), "decaying")

    async def test_a_flat_residual_reads_as_stopped_short(self) -> None:
        """A residual that does not fall means more settling will not help."""
        self.assertEqual(_residual_trend([0.4100, 0.4098, 0.4099, 0.4100], 60), "plateaued")

    async def test_a_single_sample_is_not_a_trend(self) -> None:
        """Holding for no frames measures no trend rather than a flat one."""
        self.assertEqual(_residual_trend([0.01], 60), "unknown")
        self.assertEqual(_residual_trend([], 60), "unknown")

    async def test_a_short_hold_reports_no_trend_rather_than_a_wrong_one(self) -> None:
        """Over a handful of frames an arm mid-swing can rise while converging."""
        # Measured on the UR3e over a four-frame hold, on a move that reached
        # 1.1 mm once it was given the frames to settle.
        rising = [0.09795, 0.09996, 0.10246, 0.10412, 0.10497]
        self.assertEqual(_residual_trend(rising, 4), "unknown")
        self.assertEqual(_residual_trend(rising, 60), "plateaued")


class TestJointSamplingRange(omni.kit.test.AsyncTestCase):
    """Characterize the range one chain joint is sampled over."""

    @staticmethod
    def _revolute(lower: float, upper: float) -> tuple[float, float]:
        """Sample range of a revolute joint supplied with `lower` and `upper`."""
        return _joint_sampling_range(None, "joint", False, {"joint": (lower, upper)})

    async def test_a_range_within_one_turn_is_kept_wherever_it_sits(self) -> None:
        """An offset range is sampled as authored, not cut back to one centred on zero."""
        for lower, upper in ((-1.0, 1.0), (0.0, 2.0 * math.pi), (0.5 * math.pi, 1.5 * math.pi), (3.5, 4.0)):
            self.assertEqual(self._revolute(lower, upper), (lower, upper))

    async def test_a_range_wider_than_one_turn_is_shortened_to_one_turn(self) -> None:
        """A wider range repeats positions, so one turn from its lower limit covers it."""
        lower, upper = self._revolute(-2.0 * math.pi, 2.0 * math.pi)
        self.assertEqual(lower, -2.0 * math.pi)
        self.assertAlmostEqual(upper, 0.0)
        lower, upper = self._revolute(1.0, 10.0)
        self.assertEqual(lower, 1.0)
        self.assertAlmostEqual(upper, 1.0 + 2.0 * math.pi)

    async def test_an_unusable_range_marks_a_free_or_held_joint(self) -> None:
        """An inverted range frees a revolute joint and holds a prismatic one."""
        self.assertEqual(self._revolute(1.0, -1.0), (-math.pi, math.pi))
        self.assertEqual(_joint_sampling_range(None, "joint", True, {"joint": (1.0, -1.0)}), (0.0, 0.0))

    async def test_a_prismatic_range_is_never_shortened(self) -> None:
        """Travel does not repeat, so a long slide is sampled end to end."""
        self.assertEqual(_joint_sampling_range(None, "joint", True, {"joint": (-5.0, 5.0)}), (-5.0, 5.0))


class TestWorkspaceEnvelopeGeometry(omni.kit.test.AsyncTestCase):
    """Characterize the envelope summary independently of any articulation."""

    async def test_inner_box_is_grown_clear_of_the_void_around_the_base(self) -> None:
        """The fitted box holds only reachable cells, not the hole in the middle."""
        cell_size = 0.05
        origin, occupancy = _shell_occupancy(shape=32, cell_size=cell_size, inner=0.20, outer=0.75)
        box = _fit_inner_box(occupancy)
        self.assertIsNotNone(box, "A shell thick enough to erode has an interior to grow a box from")

        lower = origin + (box[0] + 0.5) * cell_size
        upper = origin + (box[1] + 0.5) * cell_size
        self.assertTrue((lower <= upper).all())
        # The shell's void is centred on the origin. A box grown from the centroid
        # of the samples would straddle it, so this is the check that the seed is
        # the deepest interior cell rather than the middle.
        self.assertFalse(
            bool(((lower <= 0.0) & (upper >= 0.0)).all()),
            f"The fitted box {lower} to {upper} contains the unreachable void at the shell's centre",
        )
        for corner in ((lower[0], lower[1], lower[2]), (upper[0], upper[1], upper[2])):
            radius = float(np.linalg.norm(corner))
            self.assertGreaterEqual(radius, 0.20 - cell_size)
            self.assertLessEqual(radius, 0.75 + cell_size)

    async def test_a_grid_with_no_interior_yields_no_box(self) -> None:
        """A shell one cell thick has nothing to inscribe, and says so."""
        _, occupancy = _shell_occupancy(shape=24, cell_size=0.05, inner=0.40, outer=0.42)
        self.assertIsNone(_fit_inner_box(occupancy))

    async def test_shell_test_names_which_bound_a_target_missed(self) -> None:
        """A refused position reports the distance and the bound behind the refusal."""
        envelope = {
            "side": "right",
            "base_position": (0.0, 0.0, 0.0),
            "base_rotation": ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
            "reach_min": 0.12,
            "reach_max": 0.52,
            "reach_margin": 0.01,
            "void_test_available": False,
            "inner_box": {"min": (0.2, -0.2, 0.1), "max": (0.4, 0.2, 0.4)},
        }
        beyond = _classify_position(envelope, (0.599, 0.0, 0.0))
        self.assertFalse(beyond["inside"])
        self.assertEqual(beyond["reason"], "beyond the measured reach")
        self.assertAlmostEqual(beyond["base_distance"], 0.599, places=6)

        too_close = _classify_position(envelope, (0.05, 0.0, 0.0))
        self.assertFalse(too_close["inside"])
        self.assertEqual(too_close["reason"], "inside the unreachable region around the base")

        self.assertTrue(is_position_in_workspace(envelope, (0.3, 0.0, 0.2)))
        # The margin is the only reason a target just past the measured bound is
        # accepted, so it has to be applied rather than merely reported.
        self.assertTrue(is_position_in_workspace(envelope, (0.5240, 0.0, 0.0)))

    async def test_a_sparse_grid_declines_the_void_test(self) -> None:
        """An empty patch only refuses a target when the grid is dense enough."""
        _, occupancy = _shell_occupancy(shape=16, cell_size=0.1, inner=0.30, outer=0.70)
        envelope = {
            "side": "right",
            "base_position": (0.0, 0.0, 0.0),
            "base_rotation": ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
            "reach_min": 0.0,
            "reach_max": 1.0,
            "reach_margin": 0.0,
            "cell_size": 0.1,
            "grid_origin": tuple(np.full(3, -0.8)),
            "occupancy": occupancy,
            "void_test_available": True,
        }
        gap = _classify_position(envelope, (0.0, 0.0, 0.0))
        self.assertFalse(gap["inside"])
        self.assertEqual(gap["reason"], "in a gap in the measured reachable region")
        self.assertTrue(gap["void_tested"])

        self.assertTrue(_classify_position({**envelope, "void_test_available": False}, (0.0, 0.0, 0.0))["inside"])

    async def test_a_fractional_anchor_is_measured_reach_from_the_measured_posture(self) -> None:
        """An anchor carries no arm coordinates, only fractions of measured reach."""
        envelope = {
            "side": "right",
            "reach_max": 0.5,
            "measured_at": {"position": (0.30, 0.13, 0.30), "orientation": (1.0, 0.0, 0.0, 0.0)},
        }
        self.assertEqual(workspace_anchor_position(envelope, (0.0, 0.0, 0.0)), (0.30, 0.13, 0.30))
        self.assertEqual(workspace_anchor_position(envelope, (0.2, 0.0, -0.1)), (0.40, 0.13, 0.25))

        # The same fractions resolve differently for an arm of a different size
        # and a different declared posture, which is the whole point of them.
        larger = {
            "side": "right",
            "reach_max": 1.19,
            "measured_at": {"position": (0.31, 0.0, 0.59), "orientation": (0.707, 0.0, 0.0, 0.707)},
        }
        self.assertNotEqual(
            workspace_anchor_position(envelope, (0.2, 0.0, -0.1)),
            workspace_anchor_position(larger, (0.2, 0.0, -0.1)),
        )
        # Fractions large enough to leave the workspace stay legal, because that
        # is how a task authors a deliberately out-of-reach waypoint.
        self.assertAlmostEqual(workspace_anchor_position(envelope, (4.0, 0.0, 0.0))[0], 2.3, places=6)

    async def test_an_envelope_without_a_measured_posture_refuses_an_anchor(self) -> None:
        """A fractional anchor with no origin to resolve against fails by name."""
        with self.assertRaises(ValueError) as caught:
            workspace_anchor_position({"side": "right", "reach_max": 0.5}, (0.2, 0.0, 0.0))
        self.assertIn("right", str(caught.exception))


class TestEnvelopeBaseDrift(omni.kit.test.AsyncTestCase):
    """Characterize the reading that tells a moved arm from a stale envelope."""

    async def test_an_arm_at_the_pose_it_was_measured_at_has_not_drifted(self) -> None:
        """The reading is zero exactly where the measurement was taken."""
        envelope = {"base_position": (0.25, -0.5, 0.4)}
        self.assertAlmostEqual(measure_envelope_base_drift(envelope, (0.25, -0.5, 0.4)), 0.0, places=12)

    async def test_the_reading_is_the_distance_the_base_has_travelled(self) -> None:
        """Nothing about an envelope shows it went stale, so the distance is the signal."""
        envelope = {"base_position": (0.0, 0.0, 0.4)}
        self.assertAlmostEqual(measure_envelope_base_drift(envelope, (0.3, 0.4, 0.4)), 0.5, places=9)

    async def test_rotation_in_place_invalidates_the_workspace(self) -> None:
        """A rotated base must not classify targets using its previous world frame."""
        envelope = {"base_position": (0.0, 0.0, 0.0), "base_rotation": np.eye(3)}
        rotated = np.asarray([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
        with patch("isaacsim.replicator.teleop.scripted_arm._read_base_frame", return_value=(np.zeros(3), rotated)):
            verdict = _test_target_against_envelope({"robots": {"right": object()}}, "right", envelope, (1, 0, 0), 1e-3)
        self.assertIsNone(verdict["inside"])
        self.assertEqual(verdict["base_drift"], 0.0)
        self.assertAlmostEqual(verdict["base_rotation_drift"], math.pi / 2)

    async def test_an_unreadable_base_does_not_reuse_the_workspace(self) -> None:
        """Missing simulation evidence leaves reachability unknown."""
        with patch("isaacsim.replicator.teleop.scripted_arm._read_base_frame", side_effect=RuntimeError("unavailable")):
            verdict = _test_target_against_envelope(
                {"robots": {"right": object()}}, "right", {"base_position": (0, 0, 0)}, (1, 0, 0), 1e-3
            )
        self.assertIsNone(verdict["inside"])


class TestArmReachabilityOnProceduralArm(omni.kit.test.AsyncTestCase):
    """Produce each verdict on an arm whose geometry the test authors."""

    async def setUp(self) -> None:
        """Create an empty stage with capture-on-play disabled."""
        await app_utils.update_app_async()
        omni.replicator.core.orchestrator.set_capture_on_play(False)
        await stage_utils.create_new_stage_async()
        stage_utils.define_prim("/World", "Xform")
        await app_utils.update_app_async()

    async def tearDown(self) -> None:
        """Stop the timeline, drain Replicator, and release the stage."""
        unregister_arm_spec()
        omni.timeline.get_timeline_interface().stop()
        await app_utils.update_app_async()
        await omni.replicator.core.orchestrator.wait_until_complete_async()
        if stage_utils.is_stage_set() or omni.usd.get_context().get_stage() is not None:
            stage_utils.close_stage()
            await app_utils.update_app_async()

    async def _configure(self, *, spec_overrides: dict[str, Any] | None = None, **build: Any) -> dict[str, Any]:
        """Author the arm, register its definition, and configure IK against it."""
        root_path = _build_arm(**build)
        register_arm_spec(_make_arm_spec(**(spec_overrides or {})))
        self._home = _make_arm_spec(**(spec_overrides or {})).get("home_joint_positions") or {}
        await app_utils.update_app_async(steps=3)
        return await setup_arm_controllers_async({"right": ARM_NAME}, {"right": {"arm": root_path}})

    async def _return_home(self, context: dict[str, Any]) -> None:
        """Put the arm back where it started, so each case is judged from one posture.

        A move that missed leaves the arm wherever it stopped, which for an
        out-of-reach target is stretched out and degenerate. Judging the next case
        from there measures the previous one.
        """
        if not self._home:
            return
        _apply_home_joint_positions(context["validation"]["right"].articulation_path, self._home)
        await app_utils.update_app_async(steps=30)

    async def test_repositioning_the_arm_invalidates_its_envelope(self) -> None:
        """Moving the base makes the envelope describe somewhere the arm has left.

        This is the whole reason a mobile base needs handling in the arm layer.
        Every number in an envelope is anchored to the base pose it was measured
        at, and they all stay self-consistent afterwards, so a stale envelope
        answers confidently about the wrong place. Left alone it produces exactly
        the conflation the taxonomy exists to prevent: a target the arm can no
        longer reach comes back as a posture failure.
        """
        context = await self._configure()
        try:
            envelope = context["workspace"]["right"]
            start = _read_end_effector_poses(context)["right"]
            # A pose the arm holds comfortably here, so any later verdict is
            # about where the arm is standing rather than about the target.
            target = (tuple(float(value) for value in start[0]), start[1])
            here = await move_arms_to_targets_async(context, {"right": target})
            self.assertEqual(here["status"], "tracked", here)
            self.assertTrue(here["arms"]["right"]["diagnostics"]["envelope"]["inside"])
            self.assertAlmostEqual(here["arms"]["right"]["diagnostics"]["base_moved_since_measured"], 0.0, places=6)

            # Carry the whole arm away from the target by more than its reach.
            shift = 3.0 * STRAIGHT_REACH
            XformPrim(ROBOT_PATH, reset_xform_op_properties=True).set_world_poses(
                positions=np.asarray([[shift, 0.0, 0.0]], dtype=np.float64)
            )
            await app_utils.update_app_async(steps=30)
            await self._return_home(context)

            base_position, _rotation = _read_base_frame(context["robots"]["right"])
            self.assertAlmostEqual(measure_envelope_base_drift(envelope, base_position), shift, delta=1e-3)

            stale = await move_arms_to_targets_async(context, {"right": target})
            stale_envelope = stale["arms"]["right"]["diagnostics"]["envelope"]
            self.assertIsNone(stale_envelope["inside"], stale_envelope)
            self.assertIn("moved", stale_envelope["reason"])
            self.assertAlmostEqual(
                stale["arms"]["right"]["diagnostics"]["base_moved_since_measured"], shift, delta=1e-3
            )
            self.assertNotEqual(stale["status"], "tracked")

            # Re-measuring is the fix, and it restores the verdict the target
            # actually earns rather than correcting the old reading.
            await self._return_home(context)
            context["workspace"]["right"] = measure_arm_workspace(context)["right"]
            fresh = await move_arms_to_targets_async(context, {"right": target})
            self.assertEqual(fresh["status"], "unreachable", fresh)
            self.assertFalse(fresh["arms"]["right"]["diagnostics"]["envelope"]["inside"])
        finally:
            stop_arm_controllers(context)

    async def test_authored_chain_agrees_with_the_simulated_end_effector(self) -> None:
        """The envelope's forward kinematics describe the arm that is simulated."""
        context = await self._configure()
        try:
            envelope = context["workspace"]["right"]
            self.assertEqual(context["workspace_issues"], {})
            # Everything downstream rests on this: an envelope measured from a
            # chain that disagrees with the simulation describes a different arm.
            self.assertLess(envelope["fk_residual"], 1e-4, f"Chain disagrees with the simulation: {envelope}")
            self.assertEqual(envelope["dof_names"], list(CHAIN_JOINTS))
        finally:
            stop_arm_controllers(context)

    async def test_measured_reach_matches_the_authored_link_lengths(self) -> None:
        """The furthest reach is the arm laid out straight, which sampling alone misses."""
        context = await self._configure()
        try:
            envelope = measure_arm_workspace(context, samples=4000)["right"]
            # Random sampling never lands on a straight arm, so this is the check
            # that the radial bound is refined rather than merely sampled.
            self.assertAlmostEqual(envelope["reach_max"], STRAIGHT_REACH, delta=1e-3)
            self.assertLess(envelope["reach_min"], envelope["reach_max"])
            self.assertGreater(envelope["occupied_cells"], 0)
            self.assertEqual(envelope["orientation"]["mode"], "any")
        finally:
            stop_arm_controllers(context)

    async def test_unreachable_and_untracked_are_told_apart(self) -> None:
        """The pair that matters: same arm, two misses, two different owners."""
        context = await self._configure()
        try:
            start = _read_end_effector_poses(context)["right"]
            reach_max = context["workspace"]["right"]["reach_max"]

            beyond = ((2.0 * STRAIGHT_REACH, 0.0, 0.0), start[1])
            outside = await move_arms_to_targets_async(
                context,
                {"right": beyond},
                sample_count=10,
                max_steps_per_target=5,
                settle_steps=10,
                orientation_tolerance=LOOSE_ORIENTATION,
            )
            self.assertEqual(outside["status"], "unreachable", f"Out-of-reach target misreported: {outside}")
            evidence = outside["arms"]["right"]["diagnostics"]
            self.assertFalse(evidence["envelope"]["inside"])
            self.assertGreater(evidence["envelope"]["base_distance"], reach_max)

            # The same reachable target, once with barely a frame to move in and
            # once with the frames to settle. Both miss the tolerance for a
            # reason that has nothing to do with reach, and the report has to say
            # so differently from the target above.
            nearby = (tuple(np.asarray(start[0]) + np.array([0.0, 0.09, 0.0])), start[1])
            await self._return_home(context)
            starved = await move_arms_to_targets_async(
                context,
                {"right": nearby},
                sample_count=2,
                max_steps_per_target=1,
                settle_steps=1,
                orientation_tolerance=LOOSE_ORIENTATION,
            )
            self.assertEqual(starved["status"], "untracked", f"Starved move misreported: {starved}")
            self.assertTrue(starved["arms"]["right"]["diagnostics"]["envelope"]["inside"])
            # A hold this short does not show a direction, and says so rather
            # than reporting one it cannot support.
            self.assertEqual(starved["arms"]["right"]["diagnostics"]["residual_trend"], "unknown")

            await self._return_home(context)
            settled = await move_arms_to_targets_async(
                context,
                {"right": nearby},
                orientation_tolerance=LOOSE_ORIENTATION,
            )
            self.assertEqual(settled["status"], "tracked", f"Reachable target did not track: {settled}")
            self.assertLess(settled["position_error"], 0.01)
        finally:
            stop_arm_controllers(context)

    async def test_a_degenerate_posture_reports_singular(self) -> None:
        """A chain laid out straight about one axis is rank deficient, and named so."""
        # Sharing one rotation axis is not by itself degenerate: folded, the three
        # joint centres are off the line to the end effector and the Jacobian has
        # full rank. Laid out straight they are collinear with it, every column's
        # linear part points the same way, and the rank collapses. So this fixture
        # is the straight posture of a single-axis chain, not merely a shared axis.
        # A degenerate configuration makes the pseudo-inverse enormous, so the
        # step is clamped - which is what `ik.max_joint_speed` is for and what a
        # definition for a real arm near a singularity would declare too.
        context = await self._configure(
            axes=PARALLEL_AXES,
            spec_overrides={
                "home_joint_positions": {"joint_1": 0.0},
                "ik": {"solver": "position-based", "settle_steps": 120, "max_joint_speed": 3.0},
            },
        )
        try:
            manipulability = measure_arm_manipulability(context)["right"]
            self.assertLess(manipulability, 1e-6, "A straight single-axis chain has a rank-deficient Jacobian")

            start = _read_end_effector_poses(context)["right"]
            # Radially inward, so the target is well inside the envelope and the
            # verdict has to come from the posture rather than from the reach.
            radial = np.asarray(start[0], dtype=np.float64)
            target = (tuple(radial * (1.0 - 0.05 / float(np.linalg.norm(radial)))), start[1])
            report = await move_arms_to_targets_async(
                context, {"right": target}, settle_steps=60, orientation_tolerance=LOOSE_ORIENTATION
            )
            self.assertEqual(report["status"], "singular", f"Degenerate posture misreported: {report}")
            diagnostics = report["arms"]["right"]["diagnostics"]
            self.assertTrue(diagnostics["envelope"]["inside"], diagnostics["envelope"])
            self.assertLess(diagnostics["min_singular_value"], diagnostics["singular_value_floor"])
        finally:
            stop_arm_controllers(context)

    async def test_a_wrist_that_cannot_turn_reports_limited(self) -> None:
        """An orientation blocked by a joint limit is the posture, not the target."""
        # Every joint but the base is authored a six-degree band, so the only
        # orientation change available is a turn about the base axis. Six free
        # joints would simply serve the commanded pose, which is why the limits
        # have to reach further than the wrist to make this deterministic.
        #
        # The bands sit around bent angles rather than around zero. Pinned at
        # zero the chain would lay out straight, its joint centres collinear with
        # the end effector, and the Jacobian would be rank deficient - which is a
        # degenerate posture and would be reported as one, ahead of the limit.
        limits = {
            "joint_2": (-40.0, -34.0),
            "joint_3": (60.0, 66.0),
            "joint_4": (-3.0, 3.0),
            "joint_5": (25.0, 31.0),
            "joint_6": (-3.0, 3.0),
        }
        home = {
            "joint_1": 0.0,
            "joint_2": math.radians(-37.0),
            "joint_3": math.radians(63.0),
            "joint_5": math.radians(28.0),
        }
        context = await self._configure(limits_degrees=limits, spec_overrides={"home_joint_positions": home})
        try:
            start = _read_end_effector_poses(context)["right"]
            # The position asked for is the one the end effector already holds, so
            # nothing about reach is in question. Only the orientation is, and the
            # two joints that could deliver it are authored three degrees wide.
            quarter = math.radians(60.0)
            rotated = (math.cos(quarter * 0.5), 0.0, math.sin(quarter * 0.5), 0.0)
            report = await move_arms_to_targets_async(
                context, {"right": (start[0], rotated)}, sample_count=20, settle_steps=40
            )
            self.assertEqual(report["status"], "limited", f"Blocked orientation misreported: {report}")
            diagnostics = report["arms"]["right"]["diagnostics"]
            self.assertTrue(diagnostics["envelope"]["inside"])
            self.assertGreater(diagnostics["min_singular_value"], diagnostics["singular_value_floor"])
            self.assertTrue(diagnostics["joints_at_limit"], "A blocked orientation has to name the pinned joint")
            for entry in diagnostics["joints_at_limit"]:
                self.assertIn(entry["joint"], limits)
        finally:
            stop_arm_controllers(context)

    async def test_the_backend_flag_stays_evidence_and_never_the_verdict(self) -> None:
        """An arm that did not move while its solver called the target reachable."""
        context = await self._configure()
        try:
            start = _read_end_effector_poses(context)["right"]
            report = await move_arms_to_targets_async(
                context,
                {"right": ((2.0 * STRAIGHT_REACH, 0.0, 0.0), start[1])},
                sample_count=10,
                max_steps_per_target=5,
                settle_steps=10,
                orientation_tolerance=LOOSE_ORIENTATION,
            )
            self.assertEqual(report["status"], "unreachable")
            diagnostics = report["arms"]["right"]["diagnostics"]
            self.assertIn("solver_reachable", diagnostics)
            self.assertIsInstance(diagnostics["solver_reachable"], bool)
            self.assertGreaterEqual(len(diagnostics["residual_trace"]), 2)
        finally:
            stop_arm_controllers(context)

    async def test_a_fractional_anchor_resolves_to_a_target_this_arm_tracks(self) -> None:
        """An anchor scaled by measured reach lands where the arm can be driven."""
        context = await self._configure()
        try:
            envelope = measure_arm_workspace(context, samples=8000)["right"]
            anchor = workspace_anchor_position(envelope, (0.0, 0.1, 0.0))
            self.assertTrue(is_position_in_workspace(envelope, anchor))

            start = _read_end_effector_poses(context)["right"]
            report = await move_arms_to_targets_async(
                context,
                {"right": (anchor, start[1])},
                envelopes={"right": envelope},
                orientation_tolerance=LOOSE_ORIENTATION,
            )
            self.assertEqual(report["status"], "tracked", f"A fractional anchor did not track: {report}")

            # Far enough past the reach that no posture gets there, which is how
            # a task states an out-of-reach waypoint on purpose.
            beyond = workspace_anchor_position(envelope, (4.0, 0.0, 0.0))
            self.assertFalse(is_position_in_workspace(envelope, beyond))
        finally:
            stop_arm_controllers(context)
