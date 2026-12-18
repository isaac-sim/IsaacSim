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

r"""Tests for the floating-gripper bring-up layer - derivation, classification, and persistence.

The derivation tests pin the frame maths against the offsets in the shipped and
validated definitions, which were derived and measured by hand, so a port that
changed a convention fails here rather than by pointing a gripper the wrong way.
Each shipped offset is reproduced from its asset-local approach axis and one roll,
and the emitted triple is recomposed through the helper the floating controller
itself uses, so the check is against the runtime rather than against the
decomposition's own convention.

The asset tests run against articulations authored here and exported to a USD
file, so the layout, the linear unit scale, and the mimic coupling are all
controlled. Two of them hold the property that makes the Inspect and Derive
stages usable at all\\: each composes the asset on a stage of its own and leaves
the open stage exactly as it found it.
"""

from __future__ import annotations

import math
import shutil
import tempfile
from pathlib import Path
from unittest.mock import MagicMock

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
import omni.kit.test
from isaacsim.replicator.teleop import (
    derive_floating_gripper_spec_async,
    get_floating_gripper_spec,
    get_supported_floating_grippers,
    inspect_gripper_asset_async,
    register_floating_gripper_spec,
    unregister_floating_gripper_spec,
    validate_floating_gripper_spec,
)
from isaacsim.replicator.teleop._bringup_utils import (
    _axis_angle_matrix,
    _clean_angle,
    _principal_axis,
    _rotation_offset_matrix,
)
from isaacsim.replicator.teleop._definitions import DefinitionDirectorySearchPath
from isaacsim.replicator.teleop.gripper_bringup import (
    _GAP_FROM_BOXES,
    _GAP_FROM_FACES,
    _classify_jaw_travel,
    _classify_opening,
    _derive_rotation_offset,
    _probe_face_gap,
    _roll_correction,
    _snap_axis,
)
from pxr import Gf, Sdf, UsdGeom, UsdPhysics

# Every asset-local approach axis a definition can have, by label.
PRINCIPAL_AXES = {
    "+X": (1.0, 0.0, 0.0),
    "-X": (-1.0, 0.0, 0.0),
    "+Y": (0.0, 1.0, 0.0),
    "-Y": (0.0, -1.0, 0.0),
    "+Z": (0.0, 0.0, 1.0),
    "-Z": (0.0, 0.0, -1.0),
}

# The offsets in the shipped and validated definitions, each with the asset-local
# approach axis it aligns and the roll about that axis it carries. Reproducing
# these is what says the derivation is sound rather than fitted: all five of the
# grippers that pass the shared test bed are here, plus the two Schunks whose
# rolls are not multiples of 90 and the Robotiq Hand-E, which derives cleanly and
# still grasps nothing.
KNOWN_ROTATION_OFFSETS = (
    ("xarm", "+Z", -90.0, (180.0, 0.0, 90.0)),
    ("dex3", "+X", -90.0, (-90.0, 0.0, 90.0)),
    ("schunk_egu50", "+Y", 90.0, (-90.0, 90.0, 0.0)),
    ("schunk_ezu35", "+Y", -60.0, (-90.0, -60.0, 0.0)),
    ("schunk_egk25", "+Y", -90.0, (-90.0, -90.0, 0.0)),
    ("robotiq_2f85", "+Z", -90.0, (180.0, 0.0, 90.0)),
    ("hand_e", "+Y", 90.0, (-90.0, 90.0, 0.0)),
)

# Target-local direction every rotation offset exists to place an approach axis on.
TARGET_APPROACH_AXIS = np.array([0.0, 0.0, -1.0])

# A derived offset is emitted to two decimal places, so a round trip through it
# is worth up to a hundredth of a degree. A decomposition that disagreed with the
# runtime's composition order would cost tens of degrees, which is what the bound
# has to exclude.
ROUNDING_RESIDUAL_BOUND_DEGREES = 0.02

# Procedural gripper: a parallel jaw whose two jaws slide apart along X and sit
# out along +Y from the base link, so its approach axis is base-link +Y.
GRIPPER_PRIM_NAME = "test_gripper"
GRIPPER_PATH = f"/{GRIPPER_PRIM_NAME}"
BASE_LINK_NAME = "base_link"
JAW_NAMES = ("left_jaw", "right_jaw")
DRIVE_JOINT_NAME = "left_slide"
MIMIC_JOINT_NAME = "right_slide"
JAW_STROKE = 0.02

# Jaw geometry in metres, and the same geometry authored in millimetres under a
# 0.001 scale. Both describe the same physical gripper, so the derived tool centre
# point is the same point expressed in each authoring's own units.
JAW_REACH = 0.1
JAW_SIZE = 0.04
TCP_FRACTION = 0.6
# Near and far extents of the jaws along the approach axis, in base-link units.
EXPECTED_TCP_DEPTH = (JAW_REACH - JAW_SIZE / 2.0) + JAW_SIZE * TCP_FRACTION
MILLIMETRE_SCALE = 0.001


def _author_procedural_gripper(
    *,
    root_joint: bool = True,
    rigid_bodies: bool = True,
    joints: bool = True,
    joint_limits: bool = True,
    mimic: bool = True,
    unit_scale: float = 1.0,
) -> None:
    """Author a parallel-jaw gripper on the current stage.

    Args:
        root_joint: Author the fixed joint directly under the asset root that the
            loader retargets onto the floating body.
        rigid_bodies: Apply ``UsdPhysics.RigidBodyAPI`` to the links. Without it
            the asset is a per-link visual mesh rather than an articulation.
        joints: Author the jaw joints.
        joint_limits: Author the jaw joints' limits. A joint without them has
            infinite limits, which no target range can be derived from.
        mimic: Apply ``PhysxSchema.PhysxMimicJointAPI`` to the second jaw joint,
            which is how every parallel gripper in the asset library couples its
            second jaw.
        unit_scale: Scale on the asset root, with the geometry authored in the
            reciprocal units, so a millimetre-authored articulation is reproduced.
    """
    from pxr import PhysxSchema

    stage = stage_utils.get_current_stage()
    unit = 1.0 / unit_scale
    root = UsdGeom.Xform.Define(stage, GRIPPER_PATH)
    if unit_scale != 1.0:
        root.AddScaleOp().Set(Gf.Vec3f(unit_scale, unit_scale, unit_scale))

    base = UsdGeom.Cube.Define(stage, f"{GRIPPER_PATH}/{BASE_LINK_NAME}")
    base.CreateSizeAttr(0.06 * unit)
    if rigid_bodies:
        UsdPhysics.RigidBodyAPI.Apply(base.GetPrim())

    for index, jaw_name in enumerate(JAW_NAMES):
        sign = 1.0 if index == 0 else -1.0
        jaw = UsdGeom.Cube.Define(stage, f"{GRIPPER_PATH}/{jaw_name}")
        jaw.CreateSizeAttr(JAW_SIZE * unit)
        jaw.AddTranslateOp().Set(Gf.Vec3d(sign * JAW_STROKE * unit, JAW_REACH * unit, 0.0))
        if rigid_bodies:
            UsdPhysics.RigidBodyAPI.Apply(jaw.GetPrim())
        if not joints:
            continue
        joint_name = DRIVE_JOINT_NAME if index == 0 else MIMIC_JOINT_NAME
        joint = UsdPhysics.PrismaticJoint.Define(stage, f"{GRIPPER_PATH}/{joint_name}")
        joint.CreateBody0Rel().SetTargets([base.GetPath()])
        joint.CreateBody1Rel().SetTargets([jaw.GetPath()])
        joint.CreateAxisAttr("X")
        if joint_limits:
            joint.CreateLowerLimitAttr(0.0)
            joint.CreateUpperLimitAttr(JAW_STROKE * unit)
        UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "linear")
        if mimic and index == 1:
            PhysxSchema.PhysxMimicJointAPI.Apply(joint.GetPrim(), UsdPhysics.Tokens.transX)

    if root_joint:
        fixed = UsdPhysics.FixedJoint.Define(stage, f"{GRIPPER_PATH}/root_joint")
        fixed.CreateBody1Rel().SetTargets([base.GetPath()])
        UsdPhysics.ArticulationRootAPI.Apply(fixed.GetPrim())
    stage.SetDefaultPrim(root.GetPrim())


class TestGripperFrameDerivation(omni.kit.test.AsyncTestCase):
    """Characterize the frame maths a derived definition is built from."""

    async def test_shipped_rotation_offsets_are_reproduced_from_an_axis_and_a_roll(self) -> None:
        """Every validated offset follows from its approach axis and one roll."""
        for name, axis_label, roll, expected in KNOWN_ROTATION_OFFSETS:
            derived = _derive_rotation_offset(PRINCIPAL_AXES[axis_label], roll)
            self.assertEqual(
                derived["rotation_offset_degrees"],
                expected,
                f"'{name}' approach {axis_label} at roll {roll:+g} derived "
                f"{derived['rotation_offset_degrees']} rather than the validated {expected}",
            )

    async def test_emitted_triple_reproduces_the_rotation_it_was_decomposed_from(self) -> None:
        """The Euler triple recomposes to the matrix it came from, through the runtime helper.

        A decomposition that does not match the composition order the floating
        controller uses would emit a triple that looks derived and points the
        gripper somewhere else, with nothing in the definition showing it. Such a
        mismatch costs tens of degrees, so the bound only has to exclude that: the
        triple is emitted to two decimal places, which is itself worth a residual
        of up to a hundredth of a degree, and the report carries the number so a
        caller sees what the rounding cost rather than being told it was free.
        """
        for axis_label, axis in PRINCIPAL_AXES.items():
            for roll in np.arange(-180.0, 180.0, 7.5):
                derived = _derive_rotation_offset(axis, float(roll))
                self.assertLess(
                    derived["round_trip_residual_degrees"],
                    ROUNDING_RESIDUAL_BOUND_DEGREES,
                    f"Approach {axis_label} at roll {roll:+g} does not recompose: {derived}",
                )
                self.assertLess(
                    derived["approach_alignment_error_degrees"],
                    ROUNDING_RESIDUAL_BOUND_DEGREES,
                    f"Approach {axis_label} at roll {roll:+g} is not placed on target-local -Z: {derived}",
                )

    async def test_a_quarter_turn_roll_recomposes_exactly(self) -> None:
        """The offsets the shipped definitions use carry no rounding error at all.

        Every validated offset is a multiple of 90 or is emitted exactly, so the
        rounding that costs a hundredth of a degree elsewhere costs nothing here.
        """
        for axis_label, axis in PRINCIPAL_AXES.items():
            for roll in (-180.0, -90.0, 0.0, 90.0, 180.0):
                derived = _derive_rotation_offset(axis, roll)
                self.assertLess(
                    derived["round_trip_residual_degrees"],
                    1e-9,
                    f"Approach {axis_label} at roll {roll:+g} does not recompose exactly: {derived}",
                )
                for term in derived["rotation_offset_degrees"]:
                    self.assertEqual(term, round(term / 90.0) * 90.0)

    async def test_offset_places_the_approach_axis_on_target_local_minus_z(self) -> None:
        """The derived offset maps the asset's approach axis onto the shared convention."""
        for axis_label, axis in PRINCIPAL_AXES.items():
            for roll in (-90.0, 0.0, 37.5, 90.0):
                offset = _rotation_offset_matrix(_derive_rotation_offset(axis, roll)["rotation_offset_degrees"])
                placed = offset @ np.asarray(axis, dtype=np.float64)
                np.testing.assert_allclose(
                    placed, TARGET_APPROACH_AXIS, atol=1e-9, err_msg=f"approach {axis_label} at roll {roll:+g}"
                )

    async def test_roll_enters_the_offset_linearly(self) -> None:
        """A roll turns the tool by exactly its own angle, whatever the approach axis.

        This is what makes one measured correction exact rather than the first step
        of an iteration, so it is worth holding directly.
        """
        for axis_label, axis in PRINCIPAL_AXES.items():
            axis_vector = np.asarray(axis, dtype=np.float64)
            perpendicular = np.cross(axis_vector, [1.0, 0.0, 0.0])
            if float(np.linalg.norm(perpendicular)) < 1e-9:
                perpendicular = np.cross(axis_vector, [0.0, 1.0, 0.0])
            perpendicular = perpendicular / float(np.linalg.norm(perpendicular))

            unrolled = _rotation_offset_matrix(_derive_rotation_offset(axis, 0.0)["rotation_offset_degrees"])
            for roll in (-90.0, -45.0, -10.0, 10.0, 45.0, 90.0):
                rolled = _rotation_offset_matrix(_derive_rotation_offset(axis, roll)["rotation_offset_degrees"])
                turned = math.degrees(
                    math.acos(np.clip(float(np.dot(unrolled @ perpendicular, rolled @ perpendicular)), -1.0, 1.0))
                )
                self.assertAlmostEqual(
                    turned, abs(roll), places=6, msg=f"Approach {axis_label} at roll {roll:+g} turned {turned:g} deg"
                )

    async def test_measured_roll_offset_is_exact_and_folded_onto_a_half_turn(self) -> None:
        """The reported roll offset recovers a known jaw rotation exactly."""
        approach = np.array([1.0, 0.0, 0.0])
        desired = np.array([0.0, 1.0, 0.0])
        for applied in (-88.0, -23.0, -1.0, 7.0, 61.0, 89.0):
            jaw = _axis_angle_matrix(approach, math.radians(applied)) @ desired
            measured = _roll_correction(approach, jaw, desired)
            self.assertAlmostEqual(measured, applied, places=6)
            self.assertGreater(measured, -90.0)
            self.assertLessEqual(measured, 90.0)

    async def test_roll_offset_is_sign_agnostic_about_which_jaw_is_first(self) -> None:
        """Reversing the jaw axis leaves the reported offset unchanged.

        Either jaw can be the first, so a parallel gripper's jaw axis has no
        inherent sign and an offset that flipped with it would be meaningless.
        """
        approach = np.array([0.0, 0.0, 1.0])
        desired = np.array([1.0, 0.0, 0.0])
        jaw = _axis_angle_matrix(approach, math.radians(31.0)) @ desired
        self.assertAlmostEqual(_roll_correction(approach, jaw, desired), _roll_correction(approach, -jaw, desired))

    async def test_desired_jaw_axis_along_the_approach_is_refused(self) -> None:
        """Jaws cannot close along the direction they point, so no offset is invented."""
        with self.assertRaises(ValueError) as caught:
            _roll_correction((0.0, 1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        self.assertIn("parallel to the measured approach axis", str(caught.exception))

    async def test_half_turn_is_emitted_the_way_the_shipped_definitions_write_it(self) -> None:
        """A half turn is canonicalized, so an equivalent value does not read as a different one."""
        self.assertEqual(_clean_angle(-180.0), 180.0)
        self.assertEqual(_clean_angle(-179.9), 180.0)
        self.assertEqual(_clean_angle(180.0), 180.0)
        self.assertEqual(_clean_angle(-90.0), -90.0)
        self.assertEqual(_clean_angle(-59.7), -59.7)

    async def test_axis_snapping_reports_the_deviation_it_hid(self) -> None:
        """A snapped axis carries how far the measurement was from the label."""
        axis, label, deviation, snapped = _snap_axis((0.02, 0.99, -0.01))
        self.assertTrue(snapped)
        self.assertEqual(label, "+Y")
        np.testing.assert_allclose(axis, (0.0, 1.0, 0.0))
        self.assertGreater(deviation, 0.0)
        self.assertLess(deviation, 12.0)

        # A direction tens of degrees off an axis is reported as measured, because
        # snapping it would replace the measurement with the label.
        axis, label, deviation, snapped = _snap_axis((0.6, 0.8, 0.0))
        self.assertFalse(snapped)
        self.assertEqual(label, "+Y")
        self.assertGreater(deviation, 30.0)
        np.testing.assert_allclose(axis, (0.6, 0.8, 0.0), atol=1e-9)

    async def test_principal_axis_labels_every_signed_axis(self) -> None:
        """Each signed principal axis is labelled as itself with no deviation."""
        for label, axis in PRINCIPAL_AXES.items():
            _, measured_label, deviation = _principal_axis(axis)
            self.assertEqual(measured_label, label)
            self.assertAlmostEqual(deviation, 0.0, places=9)


class TestJawTravelClassification(omni.kit.test.AsyncTestCase):
    """Characterize the two classifications a measurement reports rather than a boolean."""

    async def test_three_jaw_travel_regimes_are_separated(self) -> None:
        """One cut-off separates two cases where there are three, so the dot product decides.

        Clean parallel jaws, an ill-conditioned middle band that curling fingers
        fall into, and a hand whose widest body pair does not oppose at all are
        three outcomes, and a caller cannot tell which it got from a single
        boolean.
        """
        # Measured on validated grippers: the Robotiq Hand-E's jaws are exactly
        # perpendicular and the Robotiq 2F-85's are within a few hundredths.
        self.assertEqual(_classify_jaw_travel(0.0, 0.95), "parallel_jaw")
        self.assertEqual(_classify_jaw_travel(0.057, 0.95), "parallel_jaw")
        self.assertEqual(_classify_jaw_travel(-0.057, 0.95), "parallel_jaw")
        # Fingers that curl inward travel obliquely to the plane the roll is read
        # in, so the projection is defined and poorly conditioned.
        self.assertEqual(_classify_jaw_travel(0.4, 0.95), "ill_conditioned")
        self.assertEqual(_classify_jaw_travel(-0.9, 0.95), "ill_conditioned")
        # Travel along the approach axis: the widest pair is not an opposing pair.
        self.assertEqual(_classify_jaw_travel(0.99, 0.95), "not_parallel_jaw")
        self.assertEqual(_classify_jaw_travel(-1.0, 0.95), "not_parallel_jaw")

    async def test_a_usable_opening_is_sized_from_the_gap_and_not_the_stroke(self) -> None:
        """A test object is sized to the clear gap, which the stroke over-reports."""
        # The Robotiq 2F-85's measured opening: a 90.4 mm gap over a 41.8 mm stroke.
        opening = _classify_opening(0.0904, 0.0904 - 0.0418, 0.0418, 0.015, _GAP_FROM_FACES)
        self.assertTrue(opening["graspable"])
        self.assertTrue(opening["gap_measurable"])
        self.assertFalse(opening["jaws_overtravel"])
        self.assertAlmostEqual(opening["graspable_width"], 0.0904)
        self.assertEqual(opening["graspable_width_basis"], "clear gap probed between the open jaw faces")
        self.assertAlmostEqual(opening["suggested_object_width"], 0.068)
        self.assertIsNone(opening["graspable_finding"])

    async def test_the_basis_reported_is_the_method_the_gaps_came_from(self) -> None:
        """A width labelled as a face measurement while carrying a bounding-box one is the failure.

        The same two numbers mean different things depending on how they were
        read, so the classification names the method rather than the intent. The
        Robotiq Hand-E was diagnosed for months off box readings under a label
        claiming its faces.
        """
        from_faces = _classify_opening(0.0904, 0.0486, 0.0418, 0.015, _GAP_FROM_FACES)
        from_boxes = _classify_opening(0.0904, 0.0486, 0.0418, 0.015, _GAP_FROM_BOXES)
        self.assertIn("probed", from_faces["graspable_width_basis"])
        self.assertIn("bounding boxes", from_boxes["graspable_width_basis"])
        self.assertEqual(from_faces["graspable_width"], from_boxes["graspable_width"])

    async def test_jaws_that_pass_each_other_hold_nothing_however_wide_they_open(self) -> None:
        """Overtravel is reported independently of the minimum-width gate.

        Jaws that open to 32.6 mm clear any sensible minimum and still grasp
        nothing when they travel 48.8 mm and overlap once closed. Reading one
        gate for both limitations reports the wrong one.

        Those numbers are the Robotiq Hand-E's, read from its jaw bounding boxes,
        and they are kept here because the class they describe is real - not
        because that gripper is in it. Probed at the faces the same jaws leave
        100 mm open and 50 mm shut, and it grasps.
        """
        opening = _classify_opening(0.0326, 0.0326 - 0.0488, 0.0488, 0.015, _GAP_FROM_BOXES)
        self.assertTrue(opening["gap_measurable"])
        self.assertGreater(opening["graspable_width"], 0.015)
        self.assertTrue(opening["jaws_overtravel"])
        self.assertFalse(opening["graspable"])
        self.assertIsNone(opening["suggested_object_width"])
        self.assertAlmostEqual(opening["closed_overlap"], 0.0162, places=4)
        self.assertIn("pass each other", opening["graspable_finding"])
        self.assertIn("no customer fingers", opening["graspable_finding"])

    async def test_jaws_that_stop_short_of_each_other_carry_a_minimum_object_size(
        self,
    ) -> None:
        """A closed opening that stays open is a lower bound on what the gripper can hold.

        The Robotiq Hand-E's pads stop 50 mm apart, so an object narrower than
        that passes between them untouched however far the sliders travel. For
        jaws that meet the bound is zero, which is why nothing asked for it until
        an asset was measured at its faces.
        """
        opening = _classify_opening(0.100, 0.050, 0.0488, 0.015, _GAP_FROM_FACES)
        self.assertTrue(opening["graspable"])
        self.assertFalse(opening["jaws_overtravel"])
        self.assertAlmostEqual(opening["minimum_object_width"], 0.050, places=4)
        self.assertTrue(opening["has_minimum_object_size"])
        self.assertGreaterEqual(opening["suggested_object_width"], 0.050)
        # Jaws that meet carry no such bound, so it never had to be named before.
        meeting = _classify_opening(0.0889, -0.0166, 0.0460, 0.015, _GAP_FROM_FACES)
        self.assertAlmostEqual(meeting["minimum_object_width"], 0.0, places=6)
        self.assertFalse(meeting["has_minimum_object_size"])

    async def test_a_small_gripper_is_not_diagnosed_as_a_fingerless_one(self) -> None:
        """Jaws that meet and admit little are small, which is a different finding.

        The Ufactory Lite6 gripper admits 13 mm over an 8.9 mm stroke, so its jaws
        do meet and it is simply built for smaller parts than this test bed uses.
        Collapsing this with the fingerless case produced a wrong diagnosis once.
        """
        opening = _classify_opening(0.013, 0.013 - 0.0089, 0.0089, 0.015, _GAP_FROM_FACES)
        self.assertFalse(opening["graspable"])
        self.assertFalse(opening["jaws_overtravel"])
        self.assertIn("they do meet", opening["graspable_finding"])
        self.assertIn("small gripper", opening["graspable_finding"])
        self.assertNotIn("pass each other", opening["graspable_finding"])

    async def test_a_narrow_gripper_with_no_fingers_is_diagnosed_as_fingerless(self) -> None:
        """The Schunk EGK-25 admits 3.1 mm over a 39 mm stroke, so its jaws overtravel.

        It ships as bare base jaws with the customer-specific fingers absent, which
        is an asset limitation rather than a configuration error.
        """
        opening = _classify_opening(0.0031, 0.0031 - 0.039, 0.039, 0.015, _GAP_FROM_FACES)
        self.assertFalse(opening["graspable"])
        self.assertTrue(opening["jaws_overtravel"])
        self.assertAlmostEqual(opening["closed_overlap"], 0.0359, places=4)
        self.assertIn("pass each other", opening["graspable_finding"])
        self.assertNotIn("small gripper", opening["graspable_finding"])

    async def test_swinging_jaws_are_not_diagnosed_from_their_closed_bounding_boxes(self) -> None:
        """Jaws that swing overlap when closed while their fingers meet as intended.

        The xarm gripper's fingers ride on knuckles that cross the centre line, so
        its closed jaw boxes overlap by 16.6 mm over a 46.0 mm stroke while it
        grasps perfectly well. Reading the closed overlap as the signature of
        overtravel calls a validated gripper unusable.
        """
        opening = _classify_opening(0.0889, -0.0166, 0.0460, 0.015, _GAP_FROM_FACES)
        self.assertFalse(opening["jaws_overtravel"])
        self.assertTrue(opening["graspable"])
        self.assertGreater(opening["closed_overlap"], 0.01)
        self.assertAlmostEqual(opening["graspable_width"], 0.0889)

    async def test_a_three_jaw_gripper_is_not_diagnosed_as_fingerless(self) -> None:
        """The gap and the stroke are measured differently, so they only agree approximately.

        The three-jaw Schunk EZU-35 leaves 57.4 mm across its widest jaw pair over
        a 60.6 mm centroid stroke, a twentieth short, and passes the shared test
        bed. A fingerless gripper falls a third or more short, so the margin
        separates them.
        """
        opening = _classify_opening(0.0574, 0.0574 - 0.0606, 0.0606, 0.015, _GAP_FROM_FACES)
        self.assertFalse(opening["jaws_overtravel"])
        self.assertTrue(opening["graspable"])
        self.assertLess(opening["jaws_overtravel_floor"], 0.0574)

    async def test_an_unmeasurable_gap_falls_back_to_the_stroke_and_claims_nothing_more(self) -> None:
        """Bracket geometry crossing the centre line is not evidence of overtravel."""
        opening = _classify_opening(-0.004, -0.05, 0.046, 0.015)
        self.assertFalse(opening["gap_measurable"])
        self.assertFalse(opening["jaws_overtravel"])
        self.assertEqual(opening["graspable_width_basis"], "jaw stroke")
        self.assertAlmostEqual(opening["graspable_width"], 0.046)


class TestFloatingGripperSpecDerivation(omni.kit.test.AsyncTestCase):
    """Characterize deriving a definition from a USD asset."""

    async def setUp(self) -> None:
        """Export a procedural gripper asset, then open a clean stage."""
        self._directory = Path(tempfile.mkdtemp(prefix="teleop_derive_"))
        await app_utils.update_app_async()

    async def tearDown(self) -> None:
        """Drop registrations and the scratch directory."""
        unregister_floating_gripper_spec()
        shutil.rmtree(self._directory, ignore_errors=True)
        await app_utils.update_app_async()

    async def _export_asset(self, filename: str = "gripper.usda", **layout: object) -> str:
        """Author a procedural gripper on a scratch stage and export it to a USD file.

        Args:
            filename: File name inside this test's scratch directory.
            **layout: Arguments forwarded to :func:`_author_procedural_gripper`.

        Returns:
            Absolute path to the exported asset.
        """
        await stage_utils.create_new_stage_async(template="empty")
        _author_procedural_gripper(**layout)
        await app_utils.update_app_async()
        path = self._directory / filename
        stage_utils.get_current_stage().GetRootLayer().Export(str(path))
        # A layer open under this identifier would keep serving the previous
        # contents to the next reference.
        written = Sdf.Layer.Find(str(path))
        if written is not None:
            written.Reload(force=True)
        return str(path)

    async def test_derivation_leaves_the_open_stage_exactly_as_it_found_it(self) -> None:
        r"""The asset is composed on a stage of its own, so the caller's scene survives.

        This is the property that makes the derivation usable during a session at
        all\\: a bring-up pass that replaced the open stage would destroy the scene
        the gripper is being brought up for.
        """
        asset = await self._export_asset()
        await stage_utils.create_new_stage_async(template="empty")
        stage_utils.define_prim("/World", "Xform")
        stage_utils.define_prim("/World/Marker", "Xform")
        await app_utils.update_app_async()

        stage = stage_utils.get_current_stage()
        before = [str(prim.GetPath()) for prim in stage.Traverse()]
        identifier = stage.GetRootLayer().identifier

        report = await derive_floating_gripper_spec_async(asset, name="derived_gripper")

        self.assertEqual(report["blockers"], [])
        after_stage = stage_utils.get_current_stage()
        self.assertEqual(after_stage.GetRootLayer().identifier, identifier)
        self.assertEqual([str(prim.GetPath()) for prim in after_stage.Traverse()], before)
        self.assertTrue(after_stage.GetPrimAtPath("/World/Marker").IsValid())

    async def test_structural_fields_are_read_from_the_asset(self) -> None:
        """The root joint, base link, approach axis, and tool centre point come from the asset."""
        asset = await self._export_asset()
        report = await derive_floating_gripper_spec_async(asset, name="derived_gripper")

        self.assertEqual(report["blockers"], [])
        self.assertEqual(report["issues"], [])
        self.assertEqual(report["root_joint_name"], "root_joint")
        self.assertEqual(report["base_link_name"], BASE_LINK_NAME)
        self.assertEqual(sorted(report["movable_bodies"]), sorted(JAW_NAMES))
        self.assertEqual(report["approach_axis_label"], "+Y")
        np.testing.assert_allclose(report["approach_axis"], (0.0, 1.0, 0.0), atol=1e-9)
        self.assertAlmostEqual(report["tcp_translation"][1], EXPECTED_TCP_DEPTH, places=4)
        self.assertAlmostEqual(report["tcp_translation"][0], 0.0, places=9)
        self.assertAlmostEqual(report["linear_unit_scale"], 1.0, places=9)

        spec = report["spec"]
        self.assertEqual(spec["base_link_name"], BASE_LINK_NAME)
        self.assertEqual(spec["tcp"]["parent_link"], BASE_LINK_NAME)
        self.assertAlmostEqual(spec["tcp"]["linear_unit_scale"], 1.0, places=9)
        np.testing.assert_allclose(spec["floating_controller"]["approach_axis"], (0.0, 1.0, 0.0), atol=1e-9)

    async def test_a_millimetre_authored_link_yields_a_millimetre_scaled_tool_frame(self) -> None:
        """The tool centre point is emitted in the base link's own units, whatever they are.

        The loader authors ``tcp.translation`` as a local translation under the
        parent link, so it inherits that link's scale. The same physical gripper
        authored in millimetres therefore needs a thousand-fold larger number, and
        reading it as metres would put the tool frame inside the housing.
        """
        metres = await derive_floating_gripper_spec_async(await self._export_asset("metres.usda"), name="metre_gripper")
        millimetres = await derive_floating_gripper_spec_async(
            await self._export_asset("millimetres.usda", unit_scale=MILLIMETRE_SCALE), name="millimetre_gripper"
        )

        self.assertEqual(millimetres["blockers"], [])
        self.assertAlmostEqual(metres["linear_unit_scale"], 1.0, places=9)
        self.assertAlmostEqual(millimetres["linear_unit_scale"], MILLIMETRE_SCALE, places=9)
        self.assertEqual(millimetres["approach_axis_label"], "+Y")

        # Both describe the same physical point, so scaling by each link's own unit
        # scale brings the two into agreement.
        metre_point = np.asarray(metres["tcp_translation"]) * metres["linear_unit_scale"]
        millimetre_point = np.asarray(millimetres["tcp_translation"]) * millimetres["linear_unit_scale"]
        np.testing.assert_allclose(millimetre_point, metre_point, atol=1e-6)
        self.assertGreater(millimetres["tcp_translation"][1], 1.0)

    async def test_derived_spec_registers_and_loads_without_a_definition_file(self) -> None:
        """The result is a mapping the registry accepts, so no file has to be written."""
        asset = await self._export_asset()
        report = await derive_floating_gripper_spec_async(asset, name="derived_gripper")

        self.assertIsNone(report["definition_path"])
        # The grasp joint map is the one companion the loader reads from disk, so
        # one is written and the specification points at it.
        self.assertIsNotNone(report["grasp_config_path"])
        self.assertTrue(Path(report["grasp_config_path"]).is_file())

        self.assertEqual(validate_floating_gripper_spec(report["spec"]), [])
        self.assertEqual(register_floating_gripper_spec(report["spec"]), "derived_gripper")
        self.assertIn("derived_gripper", get_supported_floating_grippers())
        stored = get_floating_gripper_spec("derived_gripper")
        self.assertEqual(stored["base_link_name"], BASE_LINK_NAME)
        self.assertEqual(stored["gripper_prim_name"], "derived_gripper")
        self.assertEqual(stored["provenance"]["derived_by"], "derive_floating_gripper_spec_async")

    async def test_writing_a_definition_names_its_companions_relative_to_itself(self) -> None:
        """A written pair carries no machine-local path, so it can be moved together."""
        import yaml

        asset = await self._export_asset()
        definition_path = self._directory / "written.yaml"
        report = await derive_floating_gripper_spec_async(
            asset, name="derived_gripper", definition_path=definition_path
        )

        self.assertEqual(report["definition_path"], str(definition_path))
        with definition_path.open(encoding="utf-8") as file_obj:
            written = yaml.safe_load(file_obj)
        self.assertEqual(written["asset_path"], "gripper.usda")
        self.assertEqual(written["grasp_controller"]["config_path"], "derived_gripper_grasp.yaml")
        self.assertTrue((self._directory / "derived_gripper_grasp.yaml").is_file())

    async def test_mimic_joints_are_named_and_kept_out_of_the_grasp_map(self) -> None:
        """PhysX drives a mimic joint from its primary, so listing one fights the solver."""
        asset = await self._export_asset()
        report = await derive_floating_gripper_spec_async(asset, name="derived_gripper")

        self.assertEqual([joint["name"] for joint in report["mimic_joints"]], [MIMIC_JOINT_NAME])
        self.assertEqual([joint["name"] for joint in report["grasp_joints"]], [DRIVE_JOINT_NAME])
        self.assertEqual(report["grasp_joints"][0]["input_range"], [0.0, 1.0])
        # Input 0 is open and 1 is closed, and the wider authored limit is taken as
        # the open pose, which the measurement pass confirms.
        self.assertEqual(report["grasp_joints"][0]["target_range"], [JAW_STROKE, 0.0])

    async def test_inverting_the_grasp_swaps_the_target_range(self) -> None:
        """An asset whose wider limit is its closed pose is handled without editing the map."""
        asset = await self._export_asset()
        report = await derive_floating_gripper_spec_async(asset, name="derived_gripper", invert_grasp=True)
        self.assertEqual(report["grasp_joints"][0]["target_range"], [0.0, JAW_STROKE])

    async def test_a_measured_roll_folds_into_the_offset_without_touching_the_other_terms(self) -> None:
        """Closing the loop is one call with the measured roll, and the alignment survives it."""
        asset = await self._export_asset()
        unrolled = await derive_floating_gripper_spec_async(asset, name="derived_gripper")
        rolled = await derive_floating_gripper_spec_async(asset, name="derived_gripper", roll_degrees=90.0)

        self.assertEqual(unrolled["rotation_offset_degrees"], (-90.0, 0.0, 0.0))
        self.assertEqual(rolled["rotation_offset_degrees"], (-90.0, 90.0, 0.0))
        self.assertLess(rolled["approach_alignment_error_degrees"], 1e-6)

    async def test_an_asset_with_no_root_joint_reports_a_blocker_and_no_spec(self) -> None:
        """A finding about the asset is reported rather than raised."""
        asset = await self._export_asset(root_joint=False)
        report = await derive_floating_gripper_spec_async(asset, name="derived_gripper")

        self.assertIsNone(report["spec"])
        self.assertEqual(len(report["blockers"]), 1)
        self.assertIn("no UsdPhysics.FixedJoint sits directly under the asset root", report["blockers"][0])
        self.assertIn("repair_floating_gripper_asset", report["blockers"][0])
        # Every fact that could still be read is reported, so one pass names
        # everything about the asset rather than only the first thing wrong.
        self.assertEqual(sorted(report["rigid_bodies"]), sorted([BASE_LINK_NAME, *JAW_NAMES]))
        self.assertEqual([joint["name"] for joint in report["drive_joints"]], [DRIVE_JOINT_NAME])
        self.assertEqual([joint["name"] for joint in report["mimic_joints"]], [MIMIC_JOINT_NAME])
        self.assertEqual([joint["name"] for joint in report["grasp_joints"]], [DRIVE_JOINT_NAME])

    async def test_an_asset_with_no_bodies_or_joints_reports_every_blocker_in_one_pass(self) -> None:
        """Several findings are collected rather than stopping at the first."""
        asset = await self._export_asset(root_joint=False, rigid_bodies=False, joints=False)
        report = await derive_floating_gripper_spec_async(asset, name="derived_gripper")

        self.assertIsNone(report["spec"])
        self.assertEqual(len(report["blockers"]), 3)
        joined = "; ".join(report["blockers"])
        self.assertIn("no UsdPhysics.RigidBodyAPI", joined)
        self.assertIn("no revolute or prismatic joint", joined)
        self.assertIn("no UsdPhysics.FixedJoint sits directly under the asset root", joined)
        self.assertEqual(report["rigid_bodies"], [])
        self.assertEqual(report["joints"], [])
        self.assertEqual(report["articulation_roots"], [])

    async def test_a_gripper_with_no_movable_body_reports_a_blocker(self) -> None:
        """An approach axis needs something that moves to point at."""
        await stage_utils.create_new_stage_async(template="empty")
        stage = stage_utils.get_current_stage()
        root = UsdGeom.Xform.Define(stage, GRIPPER_PATH)
        base = UsdGeom.Cube.Define(stage, f"{GRIPPER_PATH}/{BASE_LINK_NAME}")
        base.CreateSizeAttr(0.06)
        UsdPhysics.RigidBodyAPI.Apply(base.GetPrim())
        joint = UsdPhysics.PrismaticJoint.Define(stage, f"{GRIPPER_PATH}/{DRIVE_JOINT_NAME}")
        joint.CreateBody0Rel().SetTargets([base.GetPath()])
        joint.CreateAxisAttr("X")
        joint.CreateLowerLimitAttr(0.0)
        joint.CreateUpperLimitAttr(JAW_STROKE)
        fixed = UsdPhysics.FixedJoint.Define(stage, f"{GRIPPER_PATH}/root_joint")
        fixed.CreateBody1Rel().SetTargets([base.GetPath()])
        stage.SetDefaultPrim(root.GetPrim())
        await app_utils.update_app_async()
        path = self._directory / "no_jaws.usda"
        stage.GetRootLayer().Export(str(path))

        report = await derive_floating_gripper_spec_async(str(path), name="derived_gripper")
        self.assertIsNone(report["spec"])
        self.assertEqual(len(report["blockers"]), 1)
        self.assertIn("only rigid body", report["blockers"][0])
        self.assertEqual(report["movable_bodies"], [])

    async def test_unbounded_joint_limits_report_a_blocker(self) -> None:
        """A joint map takes a normalized input onto a bounded range, so infinity is a finding."""
        asset = await self._export_asset(joint_limits=False)
        report = await derive_floating_gripper_spec_async(asset, name="derived_gripper")

        self.assertIsNone(report["spec"])
        self.assertTrue(any(DRIVE_JOINT_NAME in blocker for blocker in report["blockers"]))
        self.assertTrue(any("joint limits authored" in blocker for blocker in report["blockers"]))
        # The frame is still derivable, so it is still reported.
        self.assertEqual(report["approach_axis_label"], "+Y")
        self.assertEqual(report["base_link_name"], BASE_LINK_NAME)

    async def test_an_unresolvable_asset_path_raises_rather_than_reporting_a_blocker(self) -> None:
        """A path naming nothing is a caller error, not a finding about a gripper."""
        with self.assertRaises(ValueError):
            await derive_floating_gripper_spec_async("")
        with self.assertRaises(ValueError):
            await derive_floating_gripper_spec_async(str(self._directory / "absent.usda"), name="derived_gripper")

    async def test_gripper_name_defaults_to_the_asset_file_name(self) -> None:
        """A derived definition needs a name, and the asset supplies a usable default."""
        report = await derive_floating_gripper_spec_async(await self._export_asset("MyGripper.usda"))
        self.assertEqual(report["name"], "mygripper")
        self.assertEqual(report["spec"]["name"], "mygripper")
        self.assertEqual(report["spec"]["root_xform_name"], "mygripper_root_xform")
        self.assertEqual(report["spec"]["rigid_root_name"], "mygripper_rigid_root")


class TestGripperAssetInspection(omni.kit.test.AsyncTestCase):
    """Characterize the Inspect stage, which reports what an asset has before anything is loaded."""

    async def setUp(self) -> None:
        """Create a scratch directory for exported assets."""
        self._directory = Path(tempfile.mkdtemp(prefix="teleop_inspect_"))
        await app_utils.update_app_async()

    async def tearDown(self) -> None:
        """Drop the scratch directory."""
        shutil.rmtree(self._directory, ignore_errors=True)
        await app_utils.update_app_async()

    async def _export_asset(self, filename: str = "gripper.usda", **layout: object) -> str:
        """Author a procedural gripper on a scratch stage and export it to a USD file.

        Args:
            filename: File name inside this test's scratch directory.
            **layout: Arguments forwarded to :func:`_author_procedural_gripper`.

        Returns:
            Absolute path to the exported asset.
        """
        await stage_utils.create_new_stage_async(template="empty")
        _author_procedural_gripper(**layout)
        await app_utils.update_app_async()
        path = self._directory / filename
        stage_utils.get_current_stage().GetRootLayer().Export(str(path))
        written = Sdf.Layer.Find(str(path))
        if written is not None:
            written.Reload(force=True)
        return str(path)

    async def test_inspection_leaves_the_open_stage_exactly_as_it_found_it(self) -> None:
        """The asset is composed on a stage of its own, so the caller's scene survives.

        Inspect runs before anything is loaded and during a session alike, so a
        pass that replaced the open stage would destroy the scene the gripper is
        being brought up for.
        """
        asset = await self._export_asset()
        await stage_utils.create_new_stage_async(template="empty")
        stage_utils.define_prim("/World", "Xform")
        stage_utils.define_prim("/World/Marker", "Xform")
        await app_utils.update_app_async()

        stage = stage_utils.get_current_stage()
        before = [str(prim.GetPath()) for prim in stage.Traverse()]
        identifier = stage.GetRootLayer().identifier

        report = await inspect_gripper_asset_async(asset)

        self.assertTrue(report["attachable"])
        after_stage = stage_utils.get_current_stage()
        self.assertEqual(after_stage.GetRootLayer().identifier, identifier)
        self.assertEqual([str(prim.GetPath()) for prim in after_stage.Traverse()], before)
        self.assertTrue(after_stage.GetPrimAtPath("/World/Marker").IsValid())

    async def test_inspection_reports_what_a_floating_attach_needs(self) -> None:
        """The root joint, base link, drive and mimic joints with their limits, and the unit scale."""
        report = await inspect_gripper_asset_async(await self._export_asset())

        self.assertTrue(report["attachable"])
        self.assertTrue(report["configurable"])
        self.assertEqual(report["issues"], [])
        self.assertFalse(report["repair"]["needed"])
        self.assertEqual(report["root_joint_name"], "root_joint")
        self.assertEqual(report["base_link_name"], BASE_LINK_NAME)
        self.assertFalse(report["base_link_inferred"])
        self.assertEqual(sorted(report["movable_bodies"]), sorted(JAW_NAMES))
        self.assertAlmostEqual(report["linear_unit_scale"], 1.0, places=9)
        self.assertEqual(report["approach_axis_label"], "+Y")

        drive = report["drive_joints"][0]
        self.assertEqual(drive["name"], DRIVE_JOINT_NAME)
        self.assertEqual(drive["kind"], "linear")
        self.assertEqual(drive["unit"], "linear units")
        self.assertAlmostEqual(drive["upper_limit"], JAW_STROKE, places=9)
        self.assertTrue(drive["has_drive"])
        self.assertFalse(drive["is_mimic"])
        # PhysX drives a mimic joint from its primary, so a grasp map naming one
        # fights the solver. It is reported separately for exactly that reason.
        self.assertEqual([joint["name"] for joint in report["mimic_joints"]], [MIMIC_JOINT_NAME])

    async def test_a_missing_root_joint_is_reported_as_repairable_and_still_attachable(self) -> None:
        """An end effector built to bolt onto an arm omits the joint because the arm supplies it.

        The joint is an authoring convention, so the asset is completed rather
        than rejected, and the unit scale and the jaw geometry stay readable by
        inferring the housing.
        """
        report = await inspect_gripper_asset_async(await self._export_asset(root_joint=False))

        self.assertTrue(report["attachable"])
        self.assertTrue(report["configurable"])
        self.assertEqual(report["issues"], [])
        self.assertIsNone(report["root_joint_name"])
        self.assertTrue(report["repair"]["needed"])
        self.assertTrue(report["repair"]["root_joint"])
        self.assertTrue(any("FixedJoint" in action for action in report["repair"]["actions"]))
        # The base link is guessed from bulk so the readings below are available
        # before the repair, and the guess is flagged rather than presented as read.
        self.assertTrue(report["base_link_inferred"])
        self.assertEqual(report["base_link_name"], BASE_LINK_NAME)
        self.assertAlmostEqual(report["linear_unit_scale"], 1.0, places=9)

    async def test_a_visual_prop_fails_inspection_rather_than_a_later_stage(self) -> None:
        """Franka's ``panda_hand.usd`` is a per-link visual mesh, and this is where that shows.

        Inspect is free and the loop after it is not, so an asset with no rigid
        body and no joint has to be named here rather than after physics has been
        started for it.
        """
        report = await inspect_gripper_asset_async(
            await self._export_asset(root_joint=False, rigid_bodies=False, joints=False)
        )

        self.assertFalse(report["attachable"])
        self.assertFalse(report["configurable"])
        self.assertEqual(sorted(report["issue_kinds"]), ["no_joints", "no_rigid_bodies"])
        joined = "; ".join(report["issues"])
        self.assertIn("visual mesh rather than a simulable gripper", joined)
        self.assertIn("no revolute or prismatic joint", joined)
        self.assertEqual(report["rigid_bodies"], [])
        self.assertEqual(report["joints"], [])
        self.assertIsNone(report["base_link_name"])
        # No repair is offered for a prop, because no authoring convention turns
        # a visual mesh into an articulation.
        self.assertFalse(report["repair"]["needed"])

    async def test_a_millimetre_authored_asset_reports_its_own_scale(self) -> None:
        """The unit scale is the reading a caller needs before writing a ``tcp.translation``.

        The loader authors that value as a local translation under the parent link,
        so it inherits the link's scale, and reading a millimetre-authored asset as
        metres puts the tool frame inside the housing.
        """
        report = await inspect_gripper_asset_async(
            await self._export_asset("millimetres.usda", unit_scale=MILLIMETRE_SCALE)
        )

        self.assertTrue(report["attachable"])
        self.assertAlmostEqual(report["linear_unit_scale"], MILLIMETRE_SCALE, places=9)
        self.assertGreater(report["tcp_translation"][1], 1.0)
        # The same physical asset in metres reports a value a thousand times smaller.
        metres = await inspect_gripper_asset_async(await self._export_asset("metres.usda"))
        self.assertAlmostEqual(metres["linear_unit_scale"], 1.0, places=9)
        self.assertLess(metres["tcp_translation"][1], 1.0)

    async def test_inspection_agrees_with_the_derivation_on_every_shared_field(self) -> None:
        """Inspect and Derive read the same asset, so a disagreement is a factoring bug.

        The two stages share their survey, and the point of Inspect is that it
        costs nothing and tells a caller what Derive will find. A drift between
        them would make that promise false.
        """
        asset = await self._export_asset()
        inspected = await inspect_gripper_asset_async(asset)
        derived = await derive_floating_gripper_spec_async(asset, name="derived_gripper")

        for field in ("root_joint_name", "base_link_name", "approach_axis_label", "linear_unit_scale"):
            self.assertEqual(inspected[field], derived[field], f"'{field}' disagrees between Inspect and Derive")
        self.assertEqual(sorted(inspected["movable_bodies"]), sorted(derived["movable_bodies"]))
        self.assertEqual(
            [joint["name"] for joint in inspected["drive_joints"]],
            [joint["name"] for joint in derived["drive_joints"]],
        )

    async def test_unbounded_joint_limits_leave_an_asset_attachable_but_not_configurable(self) -> None:
        """A joint map takes a normalized input onto a bounded range, so infinity has none.

        This asset attaches perfectly well and no definition can be derived from
        it, which is why the two are reported apart. A vendor folder ships the
        bounded and the unbounded variant of the same gripper under near-identical
        names, so collapsing them would make the choice between them invisible.
        """
        report = await inspect_gripper_asset_async(await self._export_asset(joint_limits=False))

        self.assertTrue(report["attachable"])
        self.assertFalse(report["configurable"])
        self.assertEqual(report["issue_kinds"], ["unbounded_joint_limits"])
        self.assertTrue(any(DRIVE_JOINT_NAME in issue for issue in report["issues"]))
        self.assertEqual(report["grasp_joints"], [])
        # Everything that could still be read is reported, so one pass names the
        # whole asset rather than only the first thing wrong with it.
        self.assertEqual(report["base_link_name"], BASE_LINK_NAME)
        self.assertEqual(report["approach_axis_label"], "+Y")

    async def test_an_unresolvable_asset_path_raises_rather_than_reporting_an_issue(self) -> None:
        """A path naming nothing is a caller error, not a finding about a gripper."""
        with self.assertRaises(ValueError):
            await inspect_gripper_asset_async("")
        with self.assertRaises(ValueError):
            await inspect_gripper_asset_async(str(self._directory / "absent.usda"))


class TestDefinitionDirectoryPersistence(omni.kit.test.AsyncTestCase):
    """Characterize the record that makes a registered directory survive a restart."""

    async def setUp(self) -> None:
        """Create a scratch record and two definition directories."""
        self._directory = Path(tempfile.mkdtemp(prefix="teleop_dirs_"))
        self._store = self._directory / "definition_dirs.yaml"
        self._first = self._directory / "grippers_one"
        self._second = self._directory / "grippers_two"
        self._first.mkdir()
        self._second.mkdir()

    async def tearDown(self) -> None:
        """Remove the scratch directory."""
        shutil.rmtree(self._directory, ignore_errors=True)

    def _search_path(self, kind: str = "floating_grippers") -> DefinitionDirectorySearchPath:
        """Build a search path backed by this test's own record.

        A fresh instance reading the same record is what a later session sees, so
        constructing one is how the restart is exercised without restarting.
        """
        return DefinitionDirectorySearchPath(kind, store_path=self._store)

    async def test_a_registered_directory_is_restored_in_the_next_session(self) -> None:
        """A registered directory is recorded, so the next session searches it again."""
        first_session = self._search_path()
        first_session.add(self._first)
        self.assertEqual(first_session.paths(), (self._first.resolve(),))
        self.assertTrue(self._store.is_file())

        next_session = self._search_path()
        self.assertEqual(next_session.paths(), (self._first.resolve(),))

    async def test_registration_order_survives_the_record(self) -> None:
        """A later directory shadows an earlier one, so the order is part of the meaning."""
        session = self._search_path()
        session.add(self._first)
        session.add(self._second)
        self.assertEqual(self._search_path().paths(), (self._first.resolve(), self._second.resolve()))

    async def test_a_directory_registered_for_one_session_is_not_recorded(self) -> None:
        """A test's scratch directory must not change what the next session searches."""
        session = self._search_path()
        session.add(self._first, persist=False)
        self.assertEqual(session.paths(), (self._first.resolve(),))
        self.assertEqual(self._search_path().paths(), ())

    async def test_unregistering_stops_a_directory_returning(self) -> None:
        """Dropping a directory drops its record too, or unregistering would be a half measure."""
        session = self._search_path()
        session.add(self._first)
        session.add(self._second)

        session.discard(self._first)
        self.assertEqual(session.paths(), (self._second.resolve(),))
        self.assertEqual(self._search_path().paths(), (self._second.resolve(),))

        session.discard()
        self.assertEqual(session.paths(), ())
        self.assertEqual(self._search_path().paths(), ())

    async def test_kinds_keep_separate_records(self) -> None:
        """An arm directory is not searched for grippers, and the record keeps them apart."""
        grippers = self._search_path("floating_grippers")
        arms = self._search_path("arms")
        grippers.add(self._first)
        arms.add(self._second)

        self.assertEqual(self._search_path("floating_grippers").paths(), (self._first.resolve(),))
        self.assertEqual(self._search_path("arms").paths(), (self._second.resolve(),))
        # Clearing one kind leaves the others recorded.
        grippers.discard()
        self.assertEqual(self._search_path("arms").paths(), (self._second.resolve(),))

    async def test_a_recorded_directory_that_is_gone_is_dropped(self) -> None:
        """A deleted directory must not stop the extension loading."""
        session = self._search_path()
        session.add(self._first)
        shutil.rmtree(self._first)

        self.assertEqual(self._search_path().paths(), ())

    async def test_a_damaged_record_is_ignored_rather_than_raised(self) -> None:
        """An unreadable record is not worth failing a session over."""
        self._store.parent.mkdir(parents=True, exist_ok=True)
        self._store.write_text("this: [is not: valid yaml", encoding="utf-8")

        session = self._search_path()
        self.assertEqual(session.paths(), ())
        # It is still usable afterwards, so a damaged record is recoverable.
        session.add(self._first)
        self.assertEqual(self._search_path().paths(), (self._first.resolve(),))

    async def test_registering_a_path_that_is_not_a_directory_is_refused(self) -> None:
        """A definition directory that is not there is a caller error."""
        with self.assertRaises(NotADirectoryError):
            self._search_path().add(self._directory / "absent")


class TestUndefinedHandAxis(omni.kit.test.AsyncTestCase):
    """A nonmoving or invalid hand reports an unmeasurable gap without raycast errors."""

    async def test_undefined_hand_axis_does_not_issue_invalid_physics_queries(self) -> None:
        """Skip the physics query for a zero or nonfinite approach axis."""
        for axis in ((0, 0, 0), (float("nan"), 0, 0)):
            caster = MagicMock()
            result = _probe_face_gap({}, axis, cast=caster)
            self.assertFalse(result["measurable"])
            caster.assert_not_called()

    async def test_zero_direction_has_no_principal_axis(self) -> None:
        """Label a degenerate direction explicitly instead of silently calling it +X."""
        axis, label, deviation = _principal_axis((0.0, 0.0, 0.0))
        self.assertEqual(label, "?")
        self.assertTrue(np.isnan(deviation))
        np.testing.assert_array_equal(axis, (0.0, 0.0, 0.0))
