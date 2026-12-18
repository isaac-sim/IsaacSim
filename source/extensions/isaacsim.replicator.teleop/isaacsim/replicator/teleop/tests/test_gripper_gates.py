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

r"""Tests for the floating-gripper readiness gates and the grasp predicate.

The gates are pinned against numbers measured on real hardware rather than against
invented ones, because the failure worth guarding against is a gate that invents a
standard the working grippers do not meet. Every gripper that passes the shared
pick-and-place bed appears here with its own measured jaw geometry, and so does
every asset that fails, each asserting the gate it fails at and that its message
names the real problem.

The grasp predicate is pinned the same way\\: the three checks are individually
falsified with the values a real failure produced, because each one passes for the
wrong reasons on its own and a predicate reduced to any one of them would report a
grasp that did not happen.
"""

from __future__ import annotations

import numpy as np
import omni.kit.test
from isaacsim.replicator.teleop import GRIPPER_GATES, verify_grasp_held
from isaacsim.replicator.teleop.gripper_bringup import (
    _GAP_FROM_BOXES,
    _GAP_FROM_FACES,
    _box_clear_gap,
    _classify_attach_readiness,
    _classify_opening,
    _gate_approach_axis,
    _gate_jaw_closure,
    _gate_pose_feedback,
    _is_diverged,
    _probe_face_gap,
    _rotation_angle_degrees,
)

# Jaw geometry measured on a live session with the jaws at rest, in metres, as
# the open gap between the jaw faces, the closed gap, and the centroid stroke.
# Gap and stroke are measured differently - the gap from the jaw faces and the
# stroke from the centroids - so they agree only approximately even on jaws that
# do meet, and all three are carried rather than derived from each other. A
# negative gap is an overlap along the jaw axis, where no clear gap is measurable
# from bounding boxes at all and the stroke is the only available bound.
MEASURED_JAWS = {
    "xarm": (0.0889, -0.0166, 0.0460),
    "dex3": (0.0986, -0.0297, 0.0886),
    "schunk_egu50": (-0.0190, -0.0741, 0.0529),
    "schunk_ezu35": (0.0616, -0.0080, 0.0606),
    "robotiq_2f85": (0.0904, 0.0113, 0.0418),
    "hand_e": (0.0326, -0.0174, 0.0488),
    "schunk_egk25": (0.0031, -0.0459, 0.0394),
    # Measured at rest. The 13 mm this gripper is usually quoted at is a reading
    # taken while its jaws were still travelling, which understates both numbers.
    "lite6_gripper": (0.0178, -0.0000, 0.0178),
}

# The five grippers that pass the shared bed 14/14 at both grasp orientations.
# The closure gate must pass all of them or it is asserting a standard the
# working hardware fails.
BED_PASSING_GRIPPERS = ("xarm", "dex3", "schunk_egu50", "schunk_ezu35", "robotiq_2f85")

# Opening below which no object worth grasping fits between the jaws, matching
# the measurement pass's own default.
MINIMUM_GRASPABLE_WIDTH = 0.015

# Tool and object world positions measured on a live xArm lift that held, before
# and after, in metres. The object rose 0.2985 m against the 0.18 m required,
# finished 0.0355 m from the tool point, and tracked it to 0.0047 m. The
# arm-mounted leg of the same task measured 0.2983, 0.0398, and 0.0028, so the
# margins are the gripper's rather than one run's.
HELD_TCP_BEFORE = (0.5, 0.0, 0.11)
HELD_OBJECT_BEFORE = (0.5, 0.0, 0.075)
HELD_TCP_AFTER = (0.4948, -0.0023, 0.4087)
HELD_OBJECT_AFTER = (0.4977, 0.0012, 0.3735)

# The same lift with a Robotiq Hand-E, whose interleaving fingers eject the post
# instead of pinching it.
EJECTED_TCP_AFTER = (0.5, 0.0, 0.41)
EJECTED_OBJECT_AFTER = (0.5106, 0.0906, 0.02)


# The Robotiq Hand-E's own geometry, in metres, as the two readings that
# disagree by a factor of three on it. The pads stop 50 mm apart and open to
# 100 mm; the jaw bounding boxes report 32.6 mm open and a 17.4 mm overlap shut,
# because each finger's mounting bracket reaches to within 16.3 mm of the centre
# line at the open pose and 8.7 mm past it at the closed one.
HAND_E_PAD_FACE = {"open": 0.050, "closed": 0.025}
HAND_E_BRACKET_REACH = {"open": -0.0163, "closed": 0.0087}
HAND_E_PAD_HALF_BAND = 0.010
HAND_E_BOX_GAPS = {"open": 0.0326, "closed": -0.0174}
HAND_E_FACE_GAPS = {"open": 0.100, "closed": 0.050}
HAND_E_STROKE = 0.0488


def _ray_box_entry(
    origin: np.ndarray, direction: np.ndarray, distance: float, lower: np.ndarray, upper: np.ndarray
) -> float | None:
    """Return how far along a ray it enters an axis-aligned box, or None if it misses.

    Args:
        origin: World point the ray starts at.
        direction: Unit direction the ray travels.
        distance: How far the ray reaches.
        lower: Box's minimum corner.
        upper: Box's maximum corner.

    Returns:
        Distance along the ray to the entry face, or None.
    """
    near, far = 0.0, float(distance)
    for axis in range(3):
        if abs(direction[axis]) < 1.0e-12:
            if origin[axis] < lower[axis] or origin[axis] > upper[axis]:
                return None
            continue
        first = (lower[axis] - origin[axis]) / direction[axis]
        second = (upper[axis] - origin[axis]) / direction[axis]
        near, far = max(near, min(first, second)), min(far, max(first, second))
        if near > far:
            return None
    return near


def _bracketed_finger_pair(pose: str) -> tuple[dict, object]:
    """Build a Hand-E-shaped jaw pair and a ray caster that sees its colliders.

    Each finger is a pad plate that faces the other finger across a 20 mm band,
    plus a mounting bracket offset out of that band and reaching far past the pad
    towards the centre line. The two brackets are staggered so they pass each
    other, which is exactly what lets the bounding boxes overlap while the pads
    stay 50 mm apart.

    Args:
        pose: ``open`` or ``closed``.

    Returns:
        A jaw geometry mapping shaped like :func:`_jaw_geometry`'s, and a ray
        caster over the same geometry.
    """
    face, bracket = HAND_E_PAD_FACE[pose], HAND_E_BRACKET_REACH[pose]
    band, back, rail = HAND_E_PAD_HALF_BAND, 0.010, 0.020
    boxes = [
        # Left finger: pad on the band, bracket above it and wider than it.
        ("/Gripper/left_finger", "/Gripper/left_finger/pad", (-face - back, -band, -band), (-face, band, band)),
        (
            "/Gripper/left_finger",
            "/Gripper/left_finger/bracket",
            (-face - back, -rail, band + 0.002),
            (bracket, rail, 0.030),
        ),
        # Right finger: the mirror of it, with its bracket below the band so the
        # two brackets pass each other rather than colliding.
        ("/Gripper/right_finger", "/Gripper/right_finger/pad", (face, -band, -band), (face + back, band, band)),
        (
            "/Gripper/right_finger",
            "/Gripper/right_finger/bracket",
            (-bracket, -rail, -0.030),
            (face + back, rail, -band - 0.002),
        ),
    ]

    aabbs = []
    for body in ("/Gripper/left_finger", "/Gripper/right_finger"):
        corners = np.asarray(
            [corner for path, _collider, lower, upper in boxes if path == body for corner in (lower, upper)],
            dtype=np.float64,
        )
        aabbs.append(np.concatenate((corners.min(axis=0), corners.max(axis=0))))
    centres = [(aabb[:3] + aabb[3:]) / 2.0 for aabb in aabbs]

    def cast(origin: object, direction: object, distance: float) -> list[tuple[str, str, float]]:
        origin = np.asarray(origin, dtype=np.float64)
        direction = np.asarray(direction, dtype=np.float64)
        hits = []
        for body, collider, lower, upper in boxes:
            entry = _ray_box_entry(
                origin, direction, distance, np.asarray(lower, dtype=np.float64), np.asarray(upper, dtype=np.float64)
            )
            if entry is not None:
                hits.append((body, collider, float(entry)))
        return hits

    geometry = {
        "midpoint": np.mean(centres, axis=0),
        "separation": float(np.linalg.norm(centres[1] - centres[0])),
        "axis": np.array([1.0, 0.0, 0.0]),
        "centres": centres,
        "aabbs": aabbs,
        "paths": ["/Gripper/left_finger", "/Gripper/right_finger"],
        "pair": (0, 1),
    }
    return geometry, cast


def _measured_from_jaws(
    open_gap: float,
    closed_gap: float | None,
    stroke: float,
    gap_source: str = _GAP_FROM_FACES,
    **overrides: object,
) -> dict:
    """Build the measurement fields the closure and axis gates read.

    The opening classification is composed exactly as the measurement pass
    composes it, so the gate under test sees the same mapping a live run produces.

    Args:
        open_gap: Clear gap between the open jaw faces, in metres.
        closed_gap: Clear gap with the jaws closed, or None to take it from the
            other two.
        stroke: Jaw travel between the open and closed poses, in metres.
        gap_source: Where the two gaps were read from. The live measurement probes
            the faces, so that is what a gate under test is handed.
        **overrides: Fields to replace on the assembled mapping.

    Returns:
        A measurement mapping for one side.
    """
    if closed_gap is None:
        closed_gap = open_gap - stroke
    measured = {
        "open_gap": open_gap,
        "closed_gap": closed_gap,
        "stroke": stroke,
        "stroke_from_gaps": open_gap - closed_gap,
        "stroke_disagreement": abs((open_gap - closed_gap) - stroke),
        **_classify_opening(open_gap, closed_gap, stroke, MINIMUM_GRASPABLE_WIDTH, gap_source),
    }
    measured.update(overrides)
    return measured


def _snapshot(label: str, tcp: tuple, obj: tuple, object_path: str = "/World/Objects/BluePost") -> dict:
    """Build a grasp snapshot without a stage.

    Args:
        label: Moment the snapshot came from.
        tcp: Tool-point world position.
        obj: Object world position.
        object_path: Prim path the snapshot judges.

    Returns:
        A snapshot mapping.
    """
    return {
        "label": label,
        "object_path": object_path,
        "side": "right",
        "tcp": tuple(float(value) for value in tcp),
        "object": tuple(float(value) for value in obj),
        "tcp_object_distance": float(np.linalg.norm(np.asarray(obj) - np.asarray(tcp))),
    }


class TestGripperGateConstant(omni.kit.test.AsyncTestCase):
    """Characterize the gate tuple a caller renders a gate display from."""

    async def test_structural_gates_are_ordered_ahead_of_behavioral_ones(self) -> None:
        """A failure at one gate is only interpretable when the earlier ones passed.

        The order is which failure is most upstream, so a gripper whose definition
        does not resolve is never first reported as one whose jaws do not close.
        """
        order = {name: index for index, name in enumerate(GRIPPER_GATES)}
        for upstream, downstream in (
            ("definition", "attach_frames"),
            ("attach_frames", "pose_feedback"),
            # Every jaw measurement is read through the composed-USD pose, so
            # whether that pose is the simulated one comes before anything read
            # through it.
            ("pose_feedback", "unit_scale"),
            ("unit_scale", "tool_frame"),
            ("tool_frame", "orientation_tracks"),
            # The alignment half of the rotation offset is checked before the
            # roll half, because a wrong approach axis makes the lateral probes
            # meaningless while the reverse is not true.
            ("approach_axis", "lateral_axes"),
            ("lateral_axes", "jaws_actuate"),
            ("jaws_actuate", "jaw_closure"),
        ):
            self.assertLess(
                order[upstream],
                order[downstream],
                f"'{upstream}' must be checked before '{downstream}'",
            )


class TestJawFaceProbe(omni.kit.test.AsyncTestCase):
    """Characterize the measurement that reads an opening off the jaw faces rather than off their boxes.

    The fixture is the Robotiq Hand-E's own geometry, because it is the asset the
    two methods disagree on by a factor of three and the asset whose diagnosis
    that disagreement anchored for months. Each finger carries a mounting bracket
    reaching to within 16.3 mm of the centre line while its pad stops 50 mm away,
    so the boxes describe a jaw pair that overlaps when shut and the faces
    describe one that never comes nearer than 50 mm.
    """

    async def test_a_bracket_bearing_finger_pair_measures_its_gap_at_the_faces(
        self,
    ) -> None:
        """This is the defect, held open: the same jaws read 32.6 mm from boxes and 100 mm from faces.

        A bounding box spans a finger's bracket as readily as its pad, so a
        bracket that crosses towards the centre line reports an opening the pads
        never approach. Probing along the jaw axis and keeping only the lines
        where both jaws were found excludes the brackets, because two brackets
        that pass each other do so where the other jaw has nothing.
        """
        geometry, cast = _bracketed_finger_pair("open")
        boxes = _box_clear_gap(geometry, (1.0, 0.0, 0.0))
        probe = _probe_face_gap(geometry, (1.0, 0.0, 0.0), cast=cast)

        self.assertAlmostEqual(boxes, HAND_E_BOX_GAPS["open"], places=4)
        self.assertTrue(probe["measurable"], probe)
        self.assertAlmostEqual(probe["gap"], HAND_E_FACE_GAPS["open"], places=4)
        # The whole point of the fixture: the error is a factor, not a rounding.
        self.assertGreater(probe["gap"] / boxes, 3.0)

    async def test_the_overlap_the_boxes_report_shut_is_a_bracket_and_not_an_overlap(
        self,
    ) -> None:
        """The 17.4 mm closed overlap that anchored the diagnosis is 50 mm of clear space at the pads.

        An overlap read from boxes is the signature the closure gate uses for
        jaws that interleave, and these jaws do not interleave: their pads oppose
        each other across the band the probe finds them on.
        """
        geometry, cast = _bracketed_finger_pair("closed")
        boxes = _box_clear_gap(geometry, (1.0, 0.0, 0.0))
        probe = _probe_face_gap(geometry, (1.0, 0.0, 0.0), cast=cast)

        self.assertAlmostEqual(boxes, HAND_E_BOX_GAPS["closed"], places=4)
        self.assertLess(boxes, 0.0)
        self.assertAlmostEqual(probe["gap"], HAND_E_FACE_GAPS["closed"], places=4)
        self.assertGreater(probe["gap"], 0.0)

    async def test_a_probe_line_counts_only_where_both_jaws_have_a_surface(self) -> None:
        """A bracket opposite empty space bounds nothing, and that is what excludes it.

        The pads oppose over a 20 mm band of a jaw pair that is 60 mm deep in the
        same direction, so most of the section the two bodies span has material
        on one jaw only. Counting those lines would measure a bracket against
        nothing.
        """
        geometry, cast = _bracketed_finger_pair("open")
        probe = _probe_face_gap(geometry, (1.0, 0.0, 0.0), cast=cast)

        self.assertGreater(probe["opposed_lines"], 0)
        self.assertLess(probe["opposed_lines"], probe["probe_lines"])
        # Every opposed line is on the pads, so there is nothing to spread over,
        # and the band they cover is the pads' own.
        self.assertAlmostEqual(probe["widest_gap"], probe["gap"], places=6)
        self.assertLessEqual(probe["band"][0], 2.0 * HAND_E_PAD_HALF_BAND + 1.0e-9)
        self.assertLessEqual(probe["band"][1], 2.0 * HAND_E_PAD_HALF_BAND + 1.0e-9)

    async def test_jaws_that_share_no_cross_section_report_nothing_rather_than_a_number(
        self,
    ) -> None:
        """Two bodies that never face each other have no opening between them to measure.

        Reporting one anyway would be the same failure in the other direction: a
        number with no method behind it.
        """
        geometry, cast = _bracketed_finger_pair("open")
        # Slide one finger clear of the other along a perpendicular direction.
        geometry["aabbs"][1] = geometry["aabbs"][1] + np.array([0.0, 1.0, 0.0, 0.0, 1.0, 0.0])
        probe = _probe_face_gap(geometry, (1.0, 0.0, 0.0), cast=cast)

        self.assertFalse(probe["measurable"])
        self.assertIn("no point on", probe["reason"])

    async def test_the_opening_verdict_reverses_once_the_gap_comes_from_the_faces(
        self,
    ) -> None:
        """The boxes make this gripper unusable and the faces make it the sixth that passes.

        Read from the boxes it travels further than the gap it leaves, which is
        the interleaving diagnosis. Read from the faces it opens wider than it
        travels, holds a 55 mm post, and carries a minimum object size instead of
        a defect.
        """
        from_boxes = _classify_opening(
            HAND_E_BOX_GAPS["open"], HAND_E_BOX_GAPS["closed"], HAND_E_STROKE, MINIMUM_GRASPABLE_WIDTH, _GAP_FROM_BOXES
        )
        from_faces = _classify_opening(
            HAND_E_FACE_GAPS["open"],
            HAND_E_FACE_GAPS["closed"],
            HAND_E_STROKE,
            MINIMUM_GRASPABLE_WIDTH,
            _GAP_FROM_FACES,
        )

        self.assertTrue(from_boxes["jaws_overtravel"])
        self.assertFalse(from_boxes["graspable"])
        self.assertFalse(from_faces["jaws_overtravel"])
        self.assertTrue(from_faces["graspable"])
        self.assertAlmostEqual(from_faces["minimum_object_width"], 0.050, places=4)
        self.assertTrue(from_faces["has_minimum_object_size"])

    async def test_the_basis_names_the_method_that_produced_the_number(self) -> None:
        """A field labelled as a face measurement while carrying a box one is what this pins.

        The label is the part that made the wrong number hard to see, so the two
        sources read differently and neither claims the other's method.
        """
        from_boxes = _classify_opening(0.0326, -0.0174, 0.0488, MINIMUM_GRASPABLE_WIDTH, _GAP_FROM_BOXES)
        from_faces = _classify_opening(0.100, 0.050, 0.0488, MINIMUM_GRASPABLE_WIDTH, _GAP_FROM_FACES)

        self.assertIn("bounding boxes", from_boxes["graspable_width_basis"])
        self.assertNotIn("probed", from_boxes["graspable_width_basis"])
        self.assertIn("probed", from_faces["graspable_width_basis"])
        self.assertNotIn("bounding boxes", from_faces["graspable_width_basis"])
        self.assertNotEqual(from_boxes["graspable_width_basis"], from_faces["graspable_width_basis"])

    async def test_a_gripper_with_no_physics_scene_query_claims_no_probe(self) -> None:
        """With nothing to probe with there is no probed gap, and the caller falls back knowingly.

        A silent fallback to the boxes under a face label is the failure this
        whole class exists for, so the unavailable case is reported rather than
        filled in.
        """
        geometry, _cast = _bracketed_finger_pair("open")
        probe = _probe_face_gap(geometry, (1.0, 0.0, 0.0), cast=lambda *_arguments: [])

        self.assertFalse(probe["measurable"])
        self.assertIn("probe lines", probe["reason"])


class TestJawClosureGate(omni.kit.test.AsyncTestCase):
    """Characterize the gate that separates the two asset limitations from a small gripper."""

    async def test_every_gripper_that_passes_the_bed_passes_the_closure_gate(
        self,
    ) -> None:
        """The gate must not assert a standard the working hardware fails.

        All five of these pass the shared pick-and-place bed 14/14 at both grasp
        orientations, so a closure gate that rejects any of them is wrong about
        the gripper rather than the gripper being wrong.
        """
        for name in BED_PASSING_GRIPPERS:
            gate = _gate_jaw_closure(_measured_from_jaws(*MEASURED_JAWS[name]))
            self.assertTrue(
                gate["passed"],
                f"'{name}' passes the bed but failed the closure gate: {gate}",
            )
            self.assertFalse(gate["jaws_overtravel"], f"'{name}': {gate}")

    async def test_a_three_jaw_gripper_falling_short_of_its_stroke_still_passes(
        self,
    ) -> None:
        """The gap and the stroke are measured differently, so they agree only approximately.

        The three-jaw Schunk EZU-35 leaves 61.6 mm across its widest jaw pair over
        a 60.6 mm centroid stroke and grasps, and the jaw pair the widest-pair
        heuristic picks changes which of the two reads larger. A gate without a
        relative margin would read a shortfall like that as overtravel.
        """
        gate = _gate_jaw_closure(_measured_from_jaws(*MEASURED_JAWS["schunk_ezu35"]))
        self.assertTrue(gate["passed"])
        self.assertLess(gate["overtravel_floor"], gate["open_gap"])

    async def test_swinging_jaws_are_not_judged_by_their_closed_overlap(self) -> None:
        """Jaws that swing carry their knuckles across the centre line while their fingers meet.

        The xArm gripper's closed jaw boxes overlap by 16.6 mm over a 46.0 mm
        stroke while it grasps perfectly well, so reading the closed overlap as
        the signature of overtravel calls a validated gripper unusable.
        """
        gate = _gate_jaw_closure(_measured_from_jaws(*MEASURED_JAWS["xarm"]))
        self.assertTrue(gate["passed"])
        self.assertGreater(gate["closed_overlap"], 0.01)

    async def test_an_unmeasurable_gap_falls_back_to_the_stroke_and_still_passes(
        self,
    ) -> None:
        """A bracket crossing the centre line is not evidence of overtravel.

        The Schunk EGU-50 is in this class and passes the bed, so the gate reports
        that the stroke is the only available bound rather than failing on a gap
        it could not read.
        """
        gate = _gate_jaw_closure(_measured_from_jaws(*MEASURED_JAWS["schunk_egu50"]))
        self.assertTrue(gate["passed"])
        self.assertFalse(gate["gap_measurable"])
        self.assertEqual(gate["graspable_width_basis"], "jaw stroke")
        self.assertIn("only available bound", gate["finding"])

    async def test_interleaving_jaws_fail_and_the_message_names_the_overlap(
        self,
    ) -> None:
        """The Robotiq Hand-E opens wide enough for an object and still pinches nothing.

        Its clear gap of 32.6 mm is smaller than its 48.8 mm of jaw travel, so the
        two finger bodies overlap by 17.4 mm once closed and interleave rather
        than meeting at a common point. There is no opposing pad pair for an
        object to sit between, so an object placed between them is passed.
        """
        gate = _gate_jaw_closure(_measured_from_jaws(*MEASURED_JAWS["hand_e"]))
        self.assertFalse(gate["passed"])
        self.assertTrue(gate["jaws_overtravel"])
        # The gap clears any sensible minimum, which is what makes this a
        # different finding from an asset with no fingers at all.
        self.assertTrue(gate["fits_minimum_object"])
        self.assertAlmostEqual(gate["closed_overlap"], 0.0174, places=4)
        self.assertIn("interleave rather than meeting", gate["finding"])
        self.assertIn("passed rather than pinched", gate["finding"])
        self.assertIn("finger geometry", gate["finding"])
        self.assertNotIn("bare base jaws", gate["finding"])
        self.assertNotIn("small gripper", gate["finding"])

    async def test_bare_jaws_fail_with_a_message_that_reads_differently_from_interleaving_ones(
        self,
    ) -> None:
        """The Schunk EGK-25 and the Hand-E both overtravel and are not the same problem.

        The EGK-25 ships as bare base jaws with the customer-specific fingers
        absent, so it leaves 3.1 mm over 39 mm of travel - below the width any
        object needs, so nothing worth grasping fits between the faces at all.
        The Hand-E leaves a gap wide enough to admit an object and still passes
        it. Collapsing the two produced a wrong diagnosis once, so the messages
        are held apart here.
        """
        egk25 = _gate_jaw_closure(_measured_from_jaws(*MEASURED_JAWS["schunk_egk25"]))
        hand_e = _gate_jaw_closure(_measured_from_jaws(*MEASURED_JAWS["hand_e"]))

        self.assertFalse(egk25["passed"])
        self.assertTrue(egk25["jaws_overtravel"])
        self.assertFalse(egk25["fits_minimum_object"])
        self.assertIn("bare base jaws", egk25["finding"])
        self.assertIn("nothing worth grasping fits", egk25["finding"])
        self.assertNotIn("interleave", egk25["finding"])
        self.assertNotEqual(egk25["finding"], hand_e["finding"])

    async def test_a_small_gripper_is_not_reported_as_a_defect(self) -> None:
        """The Ufactory Lite6 gripper admits 17.8 mm at rest and its jaws meet exactly.

        Nothing about it is broken: it is a smaller gripper, and its closed gap of
        zero says its jaws meet at a common point. Failing it would make the gate
        a statement about the test object rather than about the gripper, and
        conflating it with the fingerless case was a real bug.
        """
        gate = _gate_jaw_closure(_measured_from_jaws(*MEASURED_JAWS["lite6_gripper"]))
        self.assertTrue(gate["passed"])
        self.assertFalse(gate["jaws_overtravel"])
        self.assertTrue(gate["fits_minimum_object"])
        self.assertIsNone(gate["finding"])
        self.assertAlmostEqual(gate["closed_overlap"], 0.0, places=4)

    async def test_jaws_that_meet_but_admit_little_are_reported_as_a_width(
        self,
    ) -> None:
        """A gripper too small for a given object is a fact about the object.

        Reading it as a defect is what produced a wrong diagnosis once, so the
        finding says the jaws do meet and names the remedy as choosing an object
        or a gripper rather than fixing an asset.
        """
        gate = _gate_jaw_closure(_measured_from_jaws(0.0090, 0.0000, 0.0090))
        self.assertTrue(gate["passed"])
        self.assertFalse(gate["jaws_overtravel"])
        self.assertFalse(gate["fits_minimum_object"])
        self.assertIn("they do meet", gate["finding"])
        self.assertIn("small gripper", gate["finding"])
        self.assertNotIn("interleave", gate["finding"])
        self.assertNotIn("bare base jaws", gate["finding"])

    async def test_the_gate_reports_both_strokes_it_compared(self) -> None:
        """Face intervals and centroids measure the same travel by different routes.

        They agree for jaws that translate rigidly and diverge for jaws that
        swing, so the xArm's faces read 105.5 mm of travel against 46.0 mm from
        its centroids. Carrying both is what lets a caller tell the two
        mechanisms apart instead of reading one number as the travel.
        """
        gate = _gate_jaw_closure(_measured_from_jaws(*MEASURED_JAWS["xarm"]))
        self.assertAlmostEqual(gate["stroke"], 0.0460, places=4)
        self.assertAlmostEqual(gate["stroke_from_gaps"], 0.1055, places=4)
        self.assertAlmostEqual(gate["stroke_disagreement"], 0.0595, places=4)
        # The two disagreeing is not a fault, so it does not change the verdict.
        self.assertTrue(gate["passed"])


class TestApproachAxisGate(omni.kit.test.AsyncTestCase):
    """Characterize the gate that separates a right definition from a self-consistent one."""

    async def test_a_multi_finger_hand_passes_while_its_axis_label_sits_wide_of_its_vector(
        self,
    ) -> None:
        """A label is an orientation and the vector is the measurement.

        The Unitree Dex3 reads its approach as +Y while sitting 14 degrees from
        it and its jaw axis as -Y while sitting 35 degrees from it, and it passes
        the shared bed. A gate tightened onto the label would reject it.
        """
        gate = _gate_approach_axis(
            {
                "approach_axis_declared": (1.0, 0.0, 0.0),
                "approach_axis_declared_source": "inferred from rotation_offset_degrees",
                "approach_axis": (0.0, 0.97, 0.24),
                "approach_axis_label": "+Y",
                "approach_axis_deviation_degrees": 14.0,
                "approach_axis_disagreement_degrees": 14.0,
                "jaw_axis_disagreement_degrees": 35.0,
                "approach_dot_jaw": -0.64,
                "jaw_travel_regime": "ill_conditioned",
            },
            45.0,
        )
        self.assertTrue(gate["passed"])
        self.assertEqual(gate["measured_label"], "+Y")
        self.assertAlmostEqual(gate["label_deviation_degrees"], 14.0)

    async def test_a_quarter_turn_in_the_offset_fails_the_gate(self) -> None:
        """The failures this gate exists for each cost a quarter or a half turn.

        A wrong approach axis, a wrong rotation offset, and a wrong base link each
        leave every other number in a report looking plausible, so the tolerance
        only has to separate that class from a hand's own centroid skew.
        """
        for disagreement in (90.0, 180.0):
            gate = _gate_approach_axis(
                {
                    "approach_axis_declared": (1.0, 0.0, 0.0),
                    "approach_axis_declared_source": "declared as floating_controller.approach_axis",
                    "approach_axis": (0.0, 1.0, 0.0),
                    "approach_axis_label": "+Y",
                    "approach_axis_deviation_degrees": 0.0,
                    "approach_axis_disagreement_degrees": disagreement,
                    "jaw_axis_disagreement_degrees": 0.0,
                    "approach_dot_jaw": 0.0,
                    "jaw_travel_regime": "parallel_jaw",
                },
                45.0,
            )
            self.assertFalse(gate["passed"], f"a {disagreement:g} degree disagreement must fail")


class TestPoseFeedbackGate(omni.kit.test.AsyncTestCase):
    """Characterize the gate that keeps a stale report from reading as a consistent one."""

    async def test_agreement_between_the_two_read_paths_passes(self) -> None:
        """Every jaw bounding box is read through composed USD, so it has to be the simulated pose."""
        gate = _gate_pose_feedback({"base_link_pose_disagreement": 1.0e-7}, 1.0e-3)
        self.assertTrue(gate["passed"])
        self.assertTrue(gate["checked"])

    async def test_a_body_the_simulation_moved_and_usd_did_not_fails(self) -> None:
        """A stale composed-USD pose leaves every number in a report self-consistent and wrong."""
        gate = _gate_pose_feedback({"base_link_pose_disagreement": 0.25}, 1.0e-3)
        self.assertFalse(gate["passed"])

    async def test_a_divergent_reading_fails_rather_than_passing_a_comparison(
        self,
    ) -> None:
        """A non-finite disagreement is not a small one, and a bare comparison would admit it.

        The Robotiq 2F-140 attaches and then leaves the metre scale, and the
        message has to name the cause rather than leaving a later gate to invent
        one from the noise that follows.
        """
        gate = _gate_pose_feedback({"base_link_pose_disagreement": float("nan")}, 1.0e-3)
        self.assertFalse(gate["passed"])
        self.assertTrue(gate["diverged"])
        self.assertIn("loop constraints", gate["finding"])
        self.assertIn("PhysxMimicJointAPI", gate["finding"])
        self.assertIn("physics-engine limitation", gate["finding"])

    async def test_a_body_with_no_simulated_read_claims_nothing(self) -> None:
        """With no second pose there is no disagreement, and inventing one would be a false pass."""
        gate = _gate_pose_feedback({"base_link_pose_disagreement": None}, 1.0e-3)
        self.assertFalse(gate["checked"])
        self.assertIn("no second pose", gate["reason"])


class TestDivergenceDetection(omni.kit.test.AsyncTestCase):
    """Characterize the test that separates an articulation that moved from one that left."""

    async def test_a_non_finite_reading_is_detected_rather_than_compared(self) -> None:
        """A NaN loses every comparison it takes part in, so it has to be tested for.

        Accumulating a running maximum over readings that include a NaN leaves a
        wrecked articulation reporting a drift of zero, which is how a diverged
        rig reads as a healthy one.
        """
        for value in (float("nan"), float("inf"), float("-inf")):
            self.assertTrue(_is_diverged(value), f"{value} must read as diverged")
        self.assertTrue(_is_diverged(0.0, float("nan")))
        self.assertTrue(_is_diverged(1.0e14))

    async def test_a_pose_anywhere_in_a_workspace_is_not_diverged(self) -> None:
        """The bound sits far above any pose a gripper is driven to, so it never fires on one."""
        for value in (0.0, 0.7, -1.5, 25.0):
            self.assertFalse(_is_diverged(value), f"{value} must not read as diverged")

    async def test_running_maximum_over_a_nan_is_the_trap_this_guards(self) -> None:
        """Python's ``max`` returns the accumulator when the candidate is NaN.

        This is the exact shape the guard exists for, and holding it here keeps a
        later refactor from reintroducing the comparison.
        """
        self.assertEqual(max(0.0, float("nan")), 0.0)
        self.assertTrue(_is_diverged(float("nan")))


class TestAttachReadinessClassification(omni.kit.test.AsyncTestCase):
    """Characterize the Inspect stage's split between a repairable gap and an asset limitation."""

    async def test_a_missing_root_joint_is_a_repair_and_not_an_issue(self) -> None:
        """An end effector built to bolt onto an arm omits the joint because the arm supplies it.

        Every Robotiq gripper in the library is in this class, and one of them now
        passes the shared bed, so reporting it as an asset limitation would refuse
        working hardware.
        """
        result = _classify_attach_readiness(
            [
                {
                    "kind": "no_root_joint",
                    "message": "no UsdPhysics.FixedJoint sits directly under the asset root",
                }
            ],
            {
                "root_joint_name": None,
                "articulation_roots": ["."],
                "drive_joints": [{"name": "finger_joint", "has_drive": True}],
            },
        )
        self.assertEqual(result["issues"], [])
        self.assertTrue(result["repair"]["needed"])
        self.assertTrue(result["repair"]["root_joint"])
        self.assertTrue(result["repair"]["articulation_root"])
        self.assertFalse(result["repair"]["drives"])
        self.assertEqual(len(result["repair"]["actions"]), 2)

    async def test_an_asset_already_carrying_the_convention_needs_no_repair(
        self,
    ) -> None:
        """A gripper that attaches as shipped puts its articulation root on its root joint."""
        result = _classify_attach_readiness(
            [],
            {
                "root_joint_name": "root_joint",
                "articulation_roots": ["root_joint"],
                "drive_joints": [{"name": "drive_joint", "has_drive": True}],
            },
        )
        self.assertFalse(result["repair"]["needed"])
        self.assertEqual(result["repair"]["actions"], [])
        self.assertEqual(result["issues"], [])

    async def test_an_articulation_root_on_the_wrong_prim_is_a_repair(self) -> None:
        """Leaving a root above the joint nests one articulation inside another.

        The result reports a plausible tracking error while nothing physically
        moves, which reads like bad gains rather than like a structural fault.
        """
        result = _classify_attach_readiness(
            [],
            {
                "root_joint_name": "root_joint",
                "articulation_roots": ["."],
                "drive_joints": [{"name": "drive_joint", "has_drive": True}],
            },
        )
        self.assertTrue(result["repair"]["articulation_root"])
        self.assertFalse(result["repair"]["root_joint"])
        self.assertIn("move the articulation root onto that joint", result["repair"]["actions"])

    async def test_an_asset_declaring_no_drive_at_all_is_a_repair(self) -> None:
        """A joint with no drive is invisible to the grasp controller, which then sees zero joints."""
        result = _classify_attach_readiness(
            [],
            {
                "root_joint_name": "root_joint",
                "articulation_roots": ["root_joint"],
                "drive_joints": [
                    {"name": "Slider_1", "has_drive": False},
                    {"name": "Slider_2", "has_drive": False},
                ],
            },
        )
        self.assertTrue(result["repair"]["drives"])

    async def test_an_asset_driving_one_joint_is_left_alone(self) -> None:
        """An asset that drives one joint has already said which joint actuates the rest.

        Adding drives to the others fights that mechanism - a mimic coupling or a
        closed linkage - instead of completing it.
        """
        result = _classify_attach_readiness(
            [],
            {
                "root_joint_name": "root_joint",
                "articulation_roots": ["root_joint"],
                "drive_joints": [
                    {"name": "finger_joint", "has_drive": True},
                    {"name": "knuckle", "has_drive": False},
                ],
            },
        )
        self.assertFalse(result["repair"]["drives"])

    async def test_a_visual_prop_is_an_issue_that_no_repair_addresses(self) -> None:
        """Franka's ``panda_hand.usd`` is a per-link visual mesh with no joints and no root.

        Reaching for it by name because it sounds like a gripper gets geometry
        rather than a gripper, and no schema this layer authors creates a joint.
        """
        result = _classify_attach_readiness(
            [
                {
                    "kind": "no_rigid_bodies",
                    "message": "the asset carries no UsdPhysics.RigidBodyAPI anywhere",
                },
                {
                    "kind": "no_joints",
                    "message": "the asset declares no revolute or prismatic joint",
                },
                {
                    "kind": "no_root_joint",
                    "message": "no UsdPhysics.FixedJoint sits directly under the asset root",
                },
            ],
            {"root_joint_name": None, "articulation_roots": [], "drive_joints": []},
        )
        self.assertEqual(len(result["issues"]), 2)
        self.assertEqual(result["issue_kinds"], ["no_joints", "no_rigid_bodies"])
        self.assertFalse(result["attachable"])
        self.assertNotIn("no_root_joint", result["issue_kinds"])
        # No fix is offered, because there is no authoring convention that turns
        # a visual mesh into an articulation, and offering one would send a
        # caller to repair a prop.
        self.assertFalse(result["repair"]["needed"])
        self.assertEqual(result["repair"]["actions"], [])

    async def test_unbounded_joint_limits_leave_the_asset_attachable(self) -> None:
        """A joint map takes a normalized input onto a bounded range, so an infinite limit has none.

        The asset still attaches, so the two outcomes are reported apart rather
        than collapsed into one verdict about whether it is usable.
        """
        result = _classify_attach_readiness(
            [
                {
                    "kind": "unbounded_joint_limits",
                    "message": "joint 'finger_joint' has limits [-inf, inf]",
                }
            ],
            {
                "root_joint_name": "root_joint",
                "articulation_roots": ["root_joint"],
                "drive_joints": [{"name": "finger_joint", "has_drive": True}],
            },
        )
        self.assertEqual(len(result["issues"]), 1)
        self.assertEqual(result["issue_kinds"], ["unbounded_joint_limits"])
        self.assertTrue(result["attachable"])


class TestGraspPredicate(omni.kit.test.AsyncTestCase):
    """Characterize the three-part geometric predicate the Prove stage judges a lift with."""

    async def test_a_measured_passing_grasp_is_held(self) -> None:
        """A live xArm lift satisfies all three checks with margin on each.

        Measured: the object rose 0.2985 m against 0.18 m required, finished
        0.0355 m from the tool point against a 0.08 m radius, and tracked it to
        0.0047 m against a 0.05 m allowance. Every margin is a factor of one and
        a half or better, which is what says the tolerances are not fitted to a
        single run.
        """
        verdict = verify_grasp_held(
            _snapshot("before_grasp", HELD_TCP_BEFORE, HELD_OBJECT_BEFORE),
            _snapshot("after_lift", HELD_TCP_AFTER, HELD_OBJECT_AFTER),
        )
        self.assertTrue(verdict["held"])
        self.assertEqual(verdict["checks"], {"rose": True, "held": True, "tracked": True})
        self.assertAlmostEqual(verdict["object_z_delta"], 0.2985, places=4)
        self.assertAlmostEqual(verdict["required_rise"], 0.18, places=6)
        self.assertAlmostEqual(verdict["tcp_object_distance"], 0.0355, places=4)
        self.assertAlmostEqual(verdict["slip_distance"], 0.0046, places=3)
        self.assertEqual(verdict["findings"], [])

    async def test_an_object_that_never_moved_fails_on_the_rise(self) -> None:
        """The Hand-E's 16 mm and 24 mm posts do not move at all while the tool lifts.

        The jaws complete their full travel and the object's height delta is zero,
        which is the signature of an object passed between interleaving fingers
        rather than pinched.
        """
        verdict = verify_grasp_held(
            _snapshot("before_grasp", (0.0, 0.0, 0.0), (0.0, 0.0, -0.02)),
            _snapshot("after_lift", (0.0, 0.0, 0.30), (0.0, 0.0, -0.02)),
        )
        self.assertFalse(verdict["held"])
        self.assertFalse(verdict["checks"]["rose"])
        self.assertAlmostEqual(verdict["object_z_delta"], 0.0, places=9)
        self.assertIn("did not come up with the tool", verdict["findings"][0])

    async def test_an_ejected_object_fails_all_three_checks(self) -> None:
        """A live Hand-E lift ejects the post rather than gripping it.

        Measured: the object finished 55 mm *below* where it started, 400 mm from
        the tool point, having moved 366 mm relative to it. A post between
        interleaving fingers is already interpenetrating when they close, so it
        leaves at speed. That is a different failure from an object that is never
        touched, and the predicate keeps them apart through which checks fail and
        by how much.
        """
        verdict = verify_grasp_held(
            _snapshot("before_grasp", HELD_TCP_BEFORE, HELD_OBJECT_BEFORE),
            _snapshot("after_lift", EJECTED_TCP_AFTER, EJECTED_OBJECT_AFTER),
        )
        self.assertFalse(verdict["held"])
        self.assertEqual(verdict["checks"], {"rose": False, "held": False, "tracked": False})
        self.assertAlmostEqual(verdict["object_z_delta"], -0.055, places=3)
        self.assertAlmostEqual(verdict["slip_distance"], 0.3665, places=3)
        self.assertEqual(len(verdict["findings"]), 3)

    async def test_rising_alone_does_not_pass(self) -> None:
        """An object knocked onto a ledge rises without having been grasped."""
        verdict = verify_grasp_held(
            _snapshot("before_grasp", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
            _snapshot("after_lift", (0.0, 0.0, 0.30), (0.5, 0.0, 0.30)),
        )
        self.assertTrue(verdict["checks"]["rose"])
        self.assertFalse(verdict["checks"]["held"])
        self.assertFalse(verdict["held"])

    async def test_proximity_alone_does_not_pass(self) -> None:
        """An object that was never lifted is still right next to the tool that descended onto it."""
        verdict = verify_grasp_held(
            _snapshot("before_grasp", (0.0, 0.0, 0.05), (0.0, 0.0, 0.0)),
            _snapshot("after_lift", (0.0, 0.0, 0.01), (0.0, 0.0, 0.0)),
        )
        self.assertTrue(verdict["checks"]["held"])
        self.assertFalse(verdict["checks"]["rose"])
        self.assertFalse(verdict["held"])

    async def test_co_motion_alone_does_not_pass(self) -> None:
        """Two bodies that both stayed still have moved together, and nothing was grasped."""
        verdict = verify_grasp_held(
            _snapshot("before_grasp", (0.0, 0.0, 0.0), (0.5, 0.0, 0.0)),
            _snapshot("after_lift", (0.0, 0.0, 0.0), (0.5, 0.0, 0.0)),
        )
        self.assertTrue(verdict["checks"]["tracked"])
        self.assertFalse(verdict["checks"]["rose"])
        self.assertFalse(verdict["checks"]["held"])
        self.assertFalse(verdict["held"])

    async def test_the_required_rise_scales_with_the_commanded_lift(self) -> None:
        """A verdict against a different lift has to move its own bar, not the measured one's."""
        before = _snapshot("before_grasp", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        after = _snapshot("after_lift", (0.0, 0.0, 0.10), (0.0, 0.0, 0.08))
        self.assertTrue(verify_grasp_held(before, after, lift_height=0.10)["checks"]["rose"])
        self.assertFalse(verify_grasp_held(before, after, lift_height=0.30)["checks"]["rose"])

    async def test_the_tolerances_are_the_validated_defaults(self) -> None:
        """These are the values every passing gripper on the shared bed was judged with.

        Pinning them keeps a later change to a default from silently re-scoring
        results already recorded against them.
        """
        verdict = verify_grasp_held(
            _snapshot("before_grasp", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
            _snapshot("after_lift", (0.0, 0.0, 0.30), (0.0, 0.0, 0.30)),
        )
        self.assertAlmostEqual(verdict["lift_height"], 0.30)
        self.assertAlmostEqual(verdict["rise_fraction"], 0.6)
        self.assertAlmostEqual(verdict["required_rise"], 0.18)
        self.assertAlmostEqual(verdict["grasp_radius"], 0.08)
        self.assertAlmostEqual(verdict["slip_tolerance"], 0.05)

    async def test_snapshots_of_different_objects_are_refused(self) -> None:
        """Differencing two objects' positions produces a displacement of nothing."""
        with self.assertRaises(ValueError) as caught:
            verify_grasp_held(
                _snapshot(
                    "before_grasp",
                    (0.0, 0.0, 0.0),
                    (0.0, 0.0, 0.0),
                    object_path="/World/A",
                ),
                _snapshot(
                    "after_lift",
                    (0.0, 0.0, 0.3),
                    (0.0, 0.0, 0.3),
                    object_path="/World/B",
                ),
            )
        self.assertIn("judge different objects", str(caught.exception))

    async def test_a_passing_verdict_still_asks_for_a_captured_frame(self) -> None:
        """The predicate is geometric, so an object wedged against the housing reads as a grasp.

        A wedged object rises, stays at the tool, and travels with it, and the
        geometry contains nothing that separates the two. The report says so on
        every verdict rather than only on a failing one.
        """
        verdict = verify_grasp_held(
            _snapshot("before_grasp", HELD_TCP_BEFORE, HELD_OBJECT_BEFORE),
            _snapshot("after_lift", HELD_TCP_AFTER, HELD_OBJECT_AFTER),
        )
        self.assertTrue(verdict["held"])
        self.assertIn("wedged against the gripper housing", verdict["confirmation"])
        self.assertIn("captured frame", verdict["confirmation"])


class TestRotationAngleHelper(omni.kit.test.AsyncTestCase):
    """Characterize the geodesic angle the orientation gate reports."""

    async def test_identical_rotations_disagree_by_nothing(self) -> None:
        """An orientation gate that reported an offset on a perfect match would fail every gripper."""
        rotation = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        self.assertAlmostEqual(_rotation_angle_degrees(rotation, rotation), 0.0, places=9)

    async def test_a_swapped_axis_reads_as_a_quarter_turn_and_an_inversion_as_a_half(
        self,
    ) -> None:
        """The gate names which offset term is wrong from the magnitude, so the bands have to be right."""
        identity = np.eye(3, dtype=np.float64)
        quarter = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        half = np.array([[-1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        self.assertAlmostEqual(_rotation_angle_degrees(identity, quarter), 90.0, places=6)
        self.assertAlmostEqual(_rotation_angle_degrees(identity, half), 180.0, places=6)
