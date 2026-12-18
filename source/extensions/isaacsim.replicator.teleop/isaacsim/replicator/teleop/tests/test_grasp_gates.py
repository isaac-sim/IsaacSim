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

r"""Tests for the Prove-stage grasp gates.

The three gates exist to separate three causes that one grasp verdict conflates\\:
an approach that collided with the object on the way down, a close that stalled
before reaching it, and a close that ran through where it was. So the tests are
built the same way the failures were found - each one pins a single claim against
numbers measured on real hardware, and the gripper that produced those numbers is
named beside them.

The five grippers that pass the shared pick-and-place bed appear here with their
own measured jaw geometry and their own measured lift, because a gate that
rejects working hardware is wrong about the gripper rather than the gripper being
wrong. The five that fail appear with the readings their failures produced, each
asserting which gate it lands on and which sub-reason that gate names.
"""

from __future__ import annotations

import numpy as np
import omni.kit.test
from isaacsim.replicator.teleop import CLOSE_ENGAGEMENT_VERDICTS, GRASP_GATES, gripper_bringup
from isaacsim.replicator.teleop.gripper_bringup import (
    _GAP_FROM_BOXES,
    _GAP_FROM_FACES,
    _classify_opening,
    _expected_close_travel,
    _gate_approach_clear,
    _gate_close_engages,
    _gate_lift_holds,
    _measure_jaw_engagement,
    verify_grasp_held,
)

# Jaw geometry measured on a live session with the jaws at rest and nothing
# between them, in metres, as the clear gap between the open jaw faces, the
# closed gap, and the centroid stroke. A negative gap is an overlap along the jaw
# axis, where no clear gap is measurable from the bounding boxes at all and the
# stroke is the only available bound on what fits.
MEASURED_JAWS = {
    "xarm": (0.0889, -0.0166, 0.0460),
    "dex3": (0.0986, -0.0297, 0.0886),
    "schunk_egu50": (-0.0190, -0.0741, 0.0529),
    "schunk_ezu35": (0.0616, -0.0080, 0.0606),
    "robotiq_2f85": (0.0904, 0.0113, 0.0418),
    "hand_e": (0.1000, 0.0500, 0.0488),
    "schunk_egk25": (0.0031, -0.0459, 0.0394),
    # Measured at rest. The 13 mm this gripper is usually quoted at is a reading
    # taken while its jaws were still travelling, which understates it.
    "lite6_gripper": (0.0178, -0.0000, 0.0178),
}

# The Hand-E's old bounding-box gaps are retained only for the regression that
# proves why the face probe is authoritative. Its finger brackets cross the jaw
# faces, so those boxes falsely describe interleaving jaws.
HAND_E_BOX_JAWS = (0.0326, -0.0175, 0.0488)

# How the Measure stage classifies each gripper's jaw travel against its approach
# axis. Three grippers here have a widest body pair that does not oppose cleanly
# across an object, and one of them grasps, so the regime separates a hand that
# curls its fingers from a jaw pair only once a close has already run its whole
# travel.
JAW_TRAVEL_REGIMES = {
    "dex3": "ill_conditioned",
    "inspire_rh56dfx": "ill_conditioned",
    "ability_hand": "ill_conditioned",
}

# Object rise measured on the live bed for each gripper that holds the post, in
# metres, against the 0.18 m a 0.30 m commanded lift requires. Every one clears
# it by a factor of one and a half or better, which is what says the bar is not
# fitted to a single run.
BED_PASSING_RISES = {
    "xarm": 0.2970,
    "dex3": 0.2988,
    "schunk_egu50": 0.2985,
    "schunk_ezu35": 0.2925,
    "robotiq_2f85": 0.2992,
}

# Post each gripper is run against on the shared bed, in metres. The bed's 40 mm
# default is sized to the openings that hold it; the Robotiq 2F-85 opens 41.8 mm
# against 2-3 mm of tool-point error, so 40 mm would leave under 2 mm of margin
# and 30 mm is the size it holds reliably.
BED_POST_WIDTH = 0.040
BED_POST_WIDTHS = {"robotiq_2f85": 0.030}

# Posts the failures are run against, sized to each gripper's own opening so the
# failure is the gripper's rather than an object that never fitted.
HAND_E_POST_WIDTH = 0.024
LITE6_POST_WIDTH = 0.010

# Post the Robotiq Hand-E holds on the shared bed. It is the one gripper with a
# minimum object size as well as a maximum - its pads stop 50 mm apart - so the
# bed's 40 mm default passes between them untouched.
HAND_E_BED_POST_WIDTH = 0.055


def _measured(
    name: str,
    *,
    overrides: dict | None = None,
    jaw_geometry: tuple[float, float, float] | None = None,
    gap_source: str = _GAP_FROM_FACES,
) -> dict:
    """Build the Measure-stage fields the close gate reads, for one gripper.

    The opening classification is composed exactly as the measurement pass
    composes it, so the gate under test sees the same mapping a live run
    produces.

    Args:
        name: Gripper whose measured jaw geometry to use.
        overrides: Fields to replace on the assembled mapping, for a gripper
            whose geometry is not in :data:`MEASURED_JAWS`.
        jaw_geometry: Explicit open gap, closed gap, and stroke for a historical
            measurement regression, instead of the current live measurement.
        gap_source: Method that produced the supplied jaw gaps.

    Returns:
        One side's measurement mapping.
    """
    open_gap, closed_gap, stroke = jaw_geometry or MEASURED_JAWS.get(name, (0.0, 0.0, 0.0))
    measured = {
        "open_gap": open_gap,
        "closed_gap": closed_gap,
        "stroke": stroke,
        "jaw_travel_regime": JAW_TRAVEL_REGIMES.get(name, "parallel_jaw"),
        **_classify_opening(open_gap, closed_gap, stroke, 0.015, gap_source),
    }
    measured.update(overrides or {})
    return measured


def _close_readings(
    measured: dict,
    achieved_travel: float,
    object_width: float,
    *,
    between: bool = True,
    clearances: tuple[float, ...] = (0.0, 0.0),
    settled: bool = True,
    engagement: dict | None = None,
) -> dict:
    """Build the readings one close produces, without a stage.

    Args:
        measured: Measurement mapping from :func:`_measured`.
        achieved_travel: Jaw travel the close achieved with the object present.
        object_width: Object's width along the jaw axis.
        between: Whether any of the object finished inside the box the jaw pair
            encloses.
        clearances: Per-jaw clearance to the object's facing surfaces, carried as
            evidence rather than read as the verdict.
        settled: Whether the jaws came to rest inside the settle limit.
        engagement: Engagement readings to use instead of the assembled ones, for
            a case measured from real geometry.

    Returns:
        A readings mapping for ``close_engages``.
    """
    return {
        "free_travel": measured["stroke"],
        "achieved_travel": achieved_travel,
        "open_travel_disagreement": 0.0,
        "measured": measured,
        "engagement": engagement
        or {
            "object_width": object_width,
            "object_half_width": object_width / 2.0,
            "jaw_clearances": clearances,
            "worst_clearance": max(clearances),
            "closest_clearance": min(clearances),
            "object_between_jaws": between,
            "object_centre_between_jaws": between,
        },
        "jaw_axis": (0.0, 1.0, 0.0),
        "jaw_axis_source": "jaw travel during this close",
        "jaw_axis_disagreement_degrees": 0.0,
        "settled": settled,
        "frames_to_rest": 120,
    }


def _approach_readings(
    object_displacement: tuple[float, float, float],
    *,
    rest_drift: float = 1.0e-5,
    commanded: tuple[float, float, float] = (0.0, 0.0, -0.26),
    tool_displacement: tuple[float, float, float] | None = None,
    reached: bool = True,
) -> dict:
    """Build the readings one descent produces, without a stage.

    Args:
        object_displacement: How far the object moved while the gripper descended.
        rest_drift: How far it drifted over the same frames with nothing moving.
        commanded: Descent the tool point was commanded.
        tool_displacement: Descent it achieved, defaulting to the commanded one.
        reached: Whether the move reported arriving.

    Returns:
        A readings mapping for ``approach_clear``.
    """
    return {
        "object_displacement": object_displacement,
        "object_rest_drift": rest_drift,
        "rest_frames": 60,
        "commanded_descent": commanded,
        "tool_displacement": commanded if tool_displacement is None else tool_displacement,
        "reached": reached,
        "object_read_path": "simulated rigid body",
        "object_pose_disagreement": 0.0,
    }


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


def _lift_gate(
    *,
    object_rise: float,
    tool_rise: float = 0.30,
    hold_distance: float = 0.035,
    lift_height: float = 0.30,
) -> dict:
    """Run the lift gate over one lift, composing the snapshots it judges.

    Args:
        object_rise: How far the object rose, in metres.
        tool_rise: How far the tool rose.
        hold_distance: Lateral offset the object finished at from the tool point,
            which sets both the hold distance and the slip.
        lift_height: Lift that was commanded.

    Returns:
        The ``lift_holds`` gate payload.
    """
    before = _snapshot("before_grasp", (0.5, 0.0, 0.11), (0.5, 0.0, 0.11))
    after = _snapshot(
        "after_lift",
        (0.5, 0.0, 0.11 + tool_rise),
        (0.5 + hold_distance, 0.0, 0.11 + object_rise),
    )
    return _gate_lift_holds(verify_grasp_held(before, after, lift_height=lift_height), lift_height, 0.02)


class TestGraspGateConstant(omni.kit.test.AsyncTestCase):
    """Characterize the Prove-stage gate tuple a caller renders a gate display from."""

    async def test_the_checks_are_ordered_most_upstream_first(self) -> None:
        """A failure at one check is only interpretable when the earlier ones passed.

        A close judged against an object the descent already moved is judged
        against a different experiment from the one that was set up, and a lift
        judged after a close that never engaged reports only that nothing came
        up.
        """
        self.assertEqual(GRASP_GATES, ("approach_clear", "close_engages", "lift_holds"))


class TestApproachClearGate(omni.kit.test.AsyncTestCase):
    """Characterize the check that separates the approach from the grasp."""

    async def test_a_descent_that_leaves_the_object_where_it_was_passes(self) -> None:
        """The five grippers that pass the bed descend onto the post without touching it."""
        gate = _gate_approach_clear(_approach_readings((0.0, 0.0, 0.0)), 2.0e-3, 0.02)
        self.assertTrue(gate["passed"])
        self.assertTrue(gate["descended"])
        self.assertIsNone(gate["finding"])

    async def test_the_allowance_is_the_objects_own_rest_drift_plus_a_floor(self) -> None:
        """The noise the verdict is read against is measured rather than assumed.

        A resting rigid body drifts by micrometres, so the constant is a floor
        under that reading rather than the whole allowance, and an object on a
        surface that lets it creep raises its own bar.
        """
        gate = _gate_approach_clear(_approach_readings((0.0, 0.0, 0.0018), rest_drift=4.0e-4), 2.0e-3, 0.02)
        self.assertAlmostEqual(gate["displacement_allowance"], 0.0024, places=6)
        self.assertAlmostEqual(gate["object_rest_drift"], 4.0e-4, places=6)
        self.assertTrue(gate["passed"])

    async def test_a_descent_that_moved_the_object_fails_and_names_the_tool_frame(
        self,
    ) -> None:
        """This is the Schunk EGK-25 against a 15 mm post, and it is why the check exists.

        The descent wedges the post against the gripper housing, which the
        geometric lift predicate then reports as ``HELD``: the post rises 288.9 mm
        with 5.6 mm of slip. Nothing downstream can separate that from a grasp,
        and the displacement during the descent can.
        """
        gate = _gate_approach_clear(_approach_readings((0.0092, 0.0031, -0.0004)), 2.0e-3, 0.02)
        self.assertFalse(gate["passed"])
        self.assertTrue(gate["descended"])
        self.assertAlmostEqual(gate["object_displacement_distance"], 0.0097, places=4)
        self.assertGreater(gate["displacement_excess"], 0.0)
        self.assertIn("collided with the object", gate["finding"])
        self.assertIn("tcp.translation", gate["finding"])
        self.assertIn("approach axis", gate["finding"])

    async def test_a_descent_that_never_happened_is_not_a_clear_approach(self) -> None:
        """A still object is evidence of nothing when the tool did not arrive.

        Reporting that as a clean approach would pass the check on a gripper that
        cannot track a commanded translation at all, and hand the close a rig
        standing somewhere else.
        """
        gate = _gate_approach_clear(
            _approach_readings((0.0, 0.0, 0.0), tool_displacement=(0.0, 0.0, -0.11), reached=False),
            2.0e-3,
            0.02,
        )
        self.assertFalse(gate["passed"])
        self.assertFalse(gate["descended"])
        self.assertAlmostEqual(gate["descent_disagreement"], 0.15, places=6)
        self.assertIn("did not happen", gate["finding"])
        self.assertIn("lateral_axes", gate["finding"])

    async def test_a_non_finite_reading_fails_rather_than_passing_a_comparison(
        self,
    ) -> None:
        """A diverged articulation would otherwise report a displacement of zero.

        ``max(0.0, nan)`` is ``0.0`` in CPython and every comparison a NaN takes
        part in is lost, so the reading has to be tested for. Two of the five
        known failures can drive an articulation non-finite.
        """
        gate = _gate_approach_clear(_approach_readings((float("nan"), 0.0, 0.0)), 2.0e-3, 0.02)
        self.assertFalse(gate["passed"])
        self.assertTrue(gate["diverged"])
        self.assertIn("loop constraints", gate["finding"])


class TestCloseEngagesDiscriminator(omni.kit.test.AsyncTestCase):
    """Characterize the three-way verdict, which is the part a pass-or-fail check cannot express."""

    async def test_a_close_that_stalls_where_the_object_is_reads_engaged(self) -> None:
        """On a grasp that works the close is meant to stall, because the object stops it.

        The Ufactory Lite6 gripper is the cleanest case measured: against a 10 mm
        post its close stops 4.1 mm per side into an 8.9 mm per-side stroke, which
        is 8.2 mm of the 17.8 mm the jaw centroids travel between them, where the
        post's width puts them at 7.8 mm. That is 0.4 mm of disagreement inside a
        3.6 mm allowance.
        """
        measured = _measured("lite6_gripper")
        gate = _gate_close_engages(_close_readings(measured, 0.0082, LITE6_POST_WIDTH))
        self.assertEqual(gate["verdict"], "engaged")
        self.assertEqual(gate["reason"], "stalled_on_object")
        self.assertTrue(gate["passed"])
        self.assertAlmostEqual(gate["expected_travel"], 0.0078, places=4)
        self.assertAlmostEqual(gate["travel_disagreement"], 0.0004, places=4)
        self.assertIsNone(gate["finding"])

    async def test_a_close_that_runs_its_full_travel_is_never_engaged_and_not_a_success(
        self,
    ) -> None:
        """This is the claim the whole three-way split exists for.

        A close that completes looks like the successful case from the joint
        positions alone - the Robotiq Hand-E moves its joints the full 0.0250 and
        the post does not move at all - and it is the failure. Reading a complete
        close as a successful one is what made five different failures report the
        same verdict.
        """
        measured = _measured("hand_e", jaw_geometry=HAND_E_BOX_JAWS, gap_source=_GAP_FROM_BOXES)
        gate = _gate_close_engages(_close_readings(measured, measured["stroke"], HAND_E_POST_WIDTH))
        self.assertEqual(gate["verdict"], "never_engaged")
        self.assertFalse(gate["passed"])
        self.assertAlmostEqual(gate["travel_unused"], 0.0, places=6)
        self.assertAlmostEqual(gate["travel_fraction"], 1.0, places=6)
        # The travel the post's width predicts is a fifth of what the close ran.
        self.assertAlmostEqual(gate["expected_travel"], 0.0084, places=4)
        self.assertGreater(gate["travel_disagreement"], gate["engagement_allowance"])

    async def test_a_close_that_stalls_short_of_the_object_is_its_own_verdict(
        self,
    ) -> None:
        """Insufficient drive authority and an obstruction are not a geometry fault.

        The jaws stopped with travel unused and the object untouched, which is a
        different remedy from either of the other two verdicts, so the finding
        names the drive stiffness and the jaw path rather than the asset's
        fingers.
        """
        measured = _measured("lite6_gripper")
        gate = _gate_close_engages(_close_readings(measured, 0.0020, LITE6_POST_WIDTH))
        self.assertEqual(gate["verdict"], "stalled_short")
        self.assertEqual(gate["reason"], "stalled_clear_of_object")
        self.assertFalse(gate["passed"])
        self.assertIn("short of the object", gate["finding"])
        self.assertIn("drive stiffness", gate["finding"])
        self.assertIn("obstruction", gate["finding"])

    async def test_only_two_of_the_three_measured_lite6_posts_land_on_its_opening(
        self,
    ) -> None:
        """Three stall points measured on one gripper cannot all be where the object puts the jaws.

        The Lite6 gripper's close was measured at 8.1, 4.1 and 2.5 mm per side
        against 6, 10 and 14 mm posts. Against its 17.8 mm opening the 10 and
        14 mm posts land inside the allowance, and the 6 mm post does not: a
        6 mm post cannot stop jaws that started 17.8 mm apart after 16.2 mm of
        closing, because that leaves 1.6 mm between their faces. The gate reports
        that reading as ``never_engaged`` rather than fitting a band around it,
        and ``approach_clear`` is what shows a post light enough to be pushed
        aside by a 0.0536 N/m drive.
        """
        measured = _measured("lite6_gripper")
        verdicts = {
            post: _gate_close_engages(_close_readings(measured, travel, post))["verdict"]
            for post, travel in ((0.006, 0.0162), (0.010, 0.0082), (0.014, 0.0050))
        }
        self.assertEqual(verdicts[0.010], "engaged")
        self.assertEqual(verdicts[0.014], "engaged")
        self.assertEqual(verdicts[0.006], "never_engaged")

    async def test_the_three_verdicts_are_reachable_from_one_grippers_travel_alone(
        self,
    ) -> None:
        """The discriminator is the travel, so one gripper produces all three outcomes.

        Holding them together on a single geometry is what shows the verdict is
        read from what the close did rather than from which gripper it was.
        """
        measured = _measured("lite6_gripper")
        verdicts = [
            _gate_close_engages(_close_readings(measured, travel, LITE6_POST_WIDTH))["verdict"]
            for travel in (0.0082, 0.0020, 0.0178)
        ]
        self.assertEqual(verdicts, ["engaged", "stalled_short", "never_engaged"])
        self.assertEqual(set(verdicts), set(CLOSE_ENGAGEMENT_VERDICTS))

    async def test_every_gripper_that_passes_the_bed_engages_the_bed_post(self) -> None:
        """The gate must not assert a standard the working hardware fails.

        All five pass the shared pick-and-place bed 14/14 at both grasp
        orientations, so a close verdict that rejects any of them is wrong about
        the gripper. The travel each one is given is the travel its own measured
        opening puts its own post at, which is what ``engaged`` means.
        """
        for name in BED_PASSING_RISES:
            post = BED_POST_WIDTHS.get(name, BED_POST_WIDTH)
            measured = _measured(name)
            expected = _expected_close_travel(measured, post)["expected_travel"]
            gate = _gate_close_engages(_close_readings(measured, expected, post))
            self.assertEqual(gate["verdict"], "engaged", f"'{name}': {gate}")
            self.assertTrue(gate["passed"], f"'{name}': {gate}")

    async def test_a_gripper_whose_widest_pair_does_not_oppose_still_engages(
        self,
    ) -> None:
        """The Unitree Dex3 reads ``ill_conditioned`` jaw travel and grasps the post cleanly.

        The travel regime only separates a hand curling its fingers from a jaw
        pair closing on an object once a close has already run its whole travel,
        so a gripper that stalls on the object never reaches that question.
        """
        measured = _measured("dex3")
        self.assertEqual(measured["jaw_travel_regime"], "ill_conditioned")
        expected = _expected_close_travel(measured, BED_POST_WIDTH)["expected_travel"]
        gate = _gate_close_engages(_close_readings(measured, expected, BED_POST_WIDTH))
        self.assertEqual(gate["verdict"], "engaged")
        self.assertTrue(gate["passed"])

    async def test_an_unmeasurable_gap_falls_back_to_the_stroke_and_still_engages(
        self,
    ) -> None:
        """The Schunk EGU-50's jaw brackets cross the centre line, and it passes the bed.

        No clear gap is measurable from its bounding boxes at all, so a prediction
        read off the jaw faces would have no basis and a clearance read from the
        boxes would put a jaw where the post is while its faces are nowhere near
        it. The stroke is the only available bound, which is the same fallback the
        opening classification makes.
        """
        measured = _measured("schunk_egu50")
        self.assertFalse(measured["gap_measurable"])
        expected = _expected_close_travel(measured, BED_POST_WIDTH)
        self.assertIn("no clear gap is measurable", expected["basis"])
        self.assertAlmostEqual(expected["expected_travel"], 0.0129, places=4)
        gate = _gate_close_engages(_close_readings(measured, expected["expected_travel"], BED_POST_WIDTH))
        self.assertEqual(gate["verdict"], "engaged")
        self.assertTrue(gate["passed"])

    async def test_jaws_still_in_transit_fail_even_when_the_travel_reads_engaged(
        self,
    ) -> None:
        """A travel read while the jaws are moving understates itself.

        The Lite6 gripper reads 12.5 mm of travel at 60 settle frames against
        17.8 mm at 240, so a close read too early can put a complete close inside
        the engaged band. The gate reports the reading and refuses the verdict.
        """
        measured = _measured("lite6_gripper")
        gate = _gate_close_engages(_close_readings(measured, 0.0082, LITE6_POST_WIDTH, settled=False))
        self.assertEqual(gate["verdict"], "engaged")
        self.assertFalse(gate["passed"])
        self.assertIn("still moving", gate["finding"])
        self.assertIn("understates itself", gate["finding"])

    async def test_a_non_finite_travel_fails_rather_than_being_classified(self) -> None:
        """A NaN travel would land in whichever band the comparison happens to lose."""
        measured = _measured("lite6_gripper")
        gate = _gate_close_engages(_close_readings(measured, float("nan"), LITE6_POST_WIDTH))
        self.assertIsNone(gate["verdict"])
        self.assertEqual(gate["reason"], "unreadable")
        self.assertFalse(gate["passed"])
        self.assertTrue(gate["diverged"])


class TestCloseEngagesSubReasons(omni.kit.test.AsyncTestCase):
    """Characterize the sub-reasons that separate the known failures inside one verdict."""

    async def test_an_object_wider_than_the_opening_is_named_before_anything_else(
        self,
    ) -> None:
        """The Schunk EGK-25 consumed its whole 39.4 mm of travel against a 40 mm post.

        It ships as bare Grundbacke base jaws with the customer-specific fingers
        absent, so it leaves 3.1 mm between its faces and the post was never
        between them. An object that was never admitted is also not between the
        jaws and does not stop them anywhere, so naming the width first keeps the
        report from describing consequences instead of the cause.
        """
        measured = _measured("schunk_egk25")
        gate = _gate_close_engages(
            _close_readings(measured, measured["stroke"], BED_POST_WIDTH, between=False, clearances=(0.0185, 0.0185))
        )
        self.assertEqual(gate["verdict"], "never_engaged")
        self.assertEqual(gate["reason"], "object_wider_than_opening")
        self.assertIn("never between them", gate["finding"])
        self.assertIn("ship bare", gate["finding"])
        self.assertNotIn("pass each other", gate["finding"])

    async def test_interleaving_jaws_read_differently_from_bare_ones(self) -> None:
        """The Robotiq Hand-E and the Schunk EGK-25 both run their whole travel and are not the same problem.

        The Hand-E leaves a 32.6 mm gap that admits the 24 mm post and still
        pinches nothing, because its two finger bodies travel 48.8 mm and overlap
        17.5 mm once shut: they interleave rather than meeting, so there is no
        opposing pad pair for the post to sit between. Its colliders are sound -
        sweeping the closed jaws sideways displaces the post 94.5 mm. Collapsing
        the two produced a wrong diagnosis once.
        """
        measured = _measured("hand_e", jaw_geometry=HAND_E_BOX_JAWS, gap_source=_GAP_FROM_BOXES)
        gate = _gate_close_engages(_close_readings(measured, measured["stroke"], HAND_E_POST_WIDTH))
        egk25 = _measured("schunk_egk25")
        bare = _gate_close_engages(
            _close_readings(egk25, egk25["stroke"], BED_POST_WIDTH, between=False, clearances=(0.0185, 0.0185))
        )

        self.assertEqual(gate["reason"], "jaws_interleave")
        self.assertTrue(gate["jaws_overtravel"])
        self.assertIn("pass each other", gate["finding"])
        self.assertIn("passed rather than pinched", gate["finding"])
        self.assertNotEqual(gate["reason"], bare["reason"])
        self.assertNotEqual(gate["finding"], bare["finding"])

    async def test_a_hand_whose_fingers_close_past_the_object_is_its_own_sub_reason(
        self,
    ) -> None:
        """The InspireRobots RH56DFX and the Psyonic ability_hand are the same failure.

        Both drive to the post exactly - the RH56DFX tracks +300.0 mm of lift with
        0.0 mm of lateral drift and all 12 DOFs finite - and then curl their
        fingers through a gap far wider than the object: 137 mm around a 40 mm
        post and 35 mm around a 30 mm one. Multi-finger is not the discriminator,
        because the Dex3 has three fingers and grasps; the widest pair not
        opposing across the object is.
        """
        for name, opening, post in (("inspire_rh56dfx", 0.1374, 0.040), ("ability_hand", 0.0350, 0.030)):
            measured = _measured(
                name,
                overrides={
                    "open_gap": opening,
                    "closed_gap": 0.0,
                    "stroke": opening,
                    **_classify_opening(opening, 0.0, opening, 0.015),
                },
            )
            gate = _gate_close_engages(_close_readings(measured, opening, post))
            self.assertEqual(gate["verdict"], "never_engaged", f"'{name}': {gate}")
            self.assertEqual(gate["reason"], "fingers_close_past_object", f"'{name}': {gate}")
            self.assertIn("curling through the space beside it", gate["finding"])
            self.assertIn("preshape", gate["finding"])

    async def test_an_object_beside_the_jaws_names_the_approach_rather_than_the_jaws(
        self,
    ) -> None:
        """Jaws that closed next to the object did what they were asked; the tool was in the wrong place."""
        measured = _measured("xarm")
        gate = _gate_close_engages(
            _close_readings(measured, measured["stroke"], BED_POST_WIDTH, between=False, clearances=(0.031, 0.048))
        )
        self.assertEqual(gate["reason"], "jaws_missed")
        self.assertIn("beside the object rather than onto it", gate["finding"])
        self.assertIn("roll about the approach axis", gate["finding"])

    async def test_an_object_narrower_than_the_closed_opening_cannot_be_reached(
        self,
    ) -> None:
        """The Robotiq 2F-85 still admits 11.3 mm shut, so a 6 mm object is out of its reach.

        This is a fact about the pairing rather than a defect in either part, so
        the remedy the finding names is a different object or a different gripper.
        """
        measured = _measured("robotiq_2f85")
        gate = _gate_close_engages(_close_readings(measured, measured["stroke"], 0.006))
        self.assertEqual(gate["verdict"], "never_engaged")
        self.assertEqual(gate["reason"], "object_out_of_reach")
        self.assertIn("once fully closed", gate["finding"])
        self.assertIn("ever coming near it", gate["finding"])


class TestCloseEngagesOffCentreGrasp(omni.kit.test.AsyncTestCase):
    """Characterize the containment pre-test, which used to answer for the travel discriminator.

    A grasp is routinely taken deliberately part-way up a tall object - that is
    what ``grasp_height_offset`` is for - and the jaws are then nowhere near the
    object's centre. Asking whether that centre sits inside the box the jaw pair
    encloses answers no on every such grasp, whatever the jaws did, and the
    three-way verdict below it never ran.
    """

    def _engagement(self, *, grasp_height: float, lateral_offset: float = 0.0) -> dict:
        """Measure a 150 mm post against a 42 mm jaw pair placed up its side.

        Args:
            grasp_height: Height above the post's centre the jaws closed at.
            lateral_offset: How far across the post the jaws sat, which is what
                separates a grasp taken off-centre from one that missed.

        Returns:
            The engagement readings for that pairing.
        """
        post_half_width, post_half_height = 0.0275, 0.075
        centre = np.array([0.5, 0.0, 0.075])
        half_extent = np.array([post_half_width, post_half_width, post_half_height])
        box = {
            "centre": centre,
            "half_extent": half_extent,
            "corners": gripper_bringup._aabb_corners(np.concatenate((centre - half_extent, centre + half_extent))),
        }
        jaw_lower, jaw_upper = centre[2] + grasp_height - 0.021, centre[2] + grasp_height + 0.021
        geometry = {
            "aabbs": [
                np.array([0.45, lateral_offset - 0.02, jaw_lower, 0.472, lateral_offset + 0.02, jaw_upper]),
                np.array([0.528, lateral_offset - 0.02, jaw_lower, 0.55, lateral_offset + 0.02, jaw_upper]),
            ],
            "pair": (0, 1),
        }
        return _measure_jaw_engagement(geometry, box, (1.0, 0.0, 0.0))

    async def test_a_grasp_taken_off_centre_reaches_the_travel_discriminator(
        self,
    ) -> None:
        """This is the defect, held open: 40 mm up a 150 mm post with 42 mm of jaw is a normal grasp.

        The post's centre is 40 mm below the jaws and the jaws are squarely on
        it, so the close is judged by what it did - and what it did was stall
        where the post's width puts it.
        """
        engagement = self._engagement(grasp_height=0.040)
        self.assertTrue(engagement["object_between_jaws"])
        self.assertFalse(engagement["object_centre_between_jaws"])

        measured = _measured("hand_e")
        expected = _expected_close_travel(measured, HAND_E_BED_POST_WIDTH)["expected_travel"]
        gate = _gate_close_engages(_close_readings(measured, expected, HAND_E_BED_POST_WIDTH, engagement=engagement))
        self.assertEqual(gate["verdict"], "engaged")
        self.assertEqual(gate["reason"], "stalled_on_object")
        self.assertTrue(gate["passed"])
        self.assertFalse(gate["object_centre_between_jaws"])

    async def test_an_off_centre_close_that_ran_through_names_its_own_cause(
        self,
    ) -> None:
        """A failing close taken off-centre has to report the failure it had, not the grasp height.

        Three of the four remaining failures reported ``jaws_missed`` against
        their own declared sub-reason for exactly this reason: the centre test
        short-circuited the ladder before the travel, the travel regime, or the
        jaw closure was consulted.
        """
        engagement = self._engagement(grasp_height=0.040)
        measured = _measured("hand_e")
        gate = _gate_close_engages(
            _close_readings(measured, measured["stroke"], HAND_E_BED_POST_WIDTH, engagement=engagement)
        )
        self.assertEqual(gate["verdict"], "never_engaged")
        self.assertNotEqual(gate["reason"], "jaws_missed")
        self.assertEqual(gate["reason"], "closed_past_object")

    async def test_jaws_that_really_did_close_beside_the_object_still_read_as_missed(
        self,
    ) -> None:
        """The discriminator this restores has to keep separating the case it was built for.

        Jaws that finished with no part of the object inside them closed next to
        it, and that is where the approach put the tool rather than anything the
        jaws did.
        """
        engagement = self._engagement(grasp_height=0.040, lateral_offset=0.12)
        self.assertFalse(engagement["object_between_jaws"])

        measured = _measured("hand_e")
        gate = _gate_close_engages(
            _close_readings(measured, measured["stroke"], HAND_E_BED_POST_WIDTH, engagement=engagement)
        )
        self.assertEqual(gate["reason"], "jaws_missed")
        self.assertIn("no part of the object", gate["finding"])
        self.assertIn("roll about the approach axis", gate["finding"])

    async def test_a_grasp_above_the_object_entirely_is_not_between_the_jaws(
        self,
    ) -> None:
        """Overlap is still a test: jaws closed above the post's top touch nothing."""
        engagement = self._engagement(grasp_height=0.120)
        self.assertFalse(engagement["object_between_jaws"])
        self.assertLess(min(engagement["object_overlap"]), 0.0)


class TestLiftHoldsGate(omni.kit.test.AsyncTestCase):
    """Characterize the check that keeps the proven three-part predicate and cross-checks the lift."""

    async def test_every_gripper_that_passes_the_bed_still_holds(self) -> None:
        """The five measured rises clear the 180.0 mm required by a factor of one and a half or better."""
        for name, rise in BED_PASSING_RISES.items():
            gate = _lift_gate(object_rise=rise)
            self.assertTrue(gate["passed"], f"'{name}' rose {rise} m and did not pass: {gate}")
            self.assertEqual(gate["checks"], {"rose": True, "held": True, "tracked": True})
            self.assertAlmostEqual(gate["required_rise"], 0.18, places=6)
            self.assertAlmostEqual(gate["object_z_delta"], rise, places=4)

    async def test_an_object_that_did_not_come_up_fails_while_the_tool_did_rise(
        self,
    ) -> None:
        """This is the Ufactory Lite6 gripper, and it is the only failure that reaches this check.

        Its close does stall on the post, so the two upstream checks pass. What it
        cannot do is hold it: the asset authors ``finger_joint1`` at a stiffness of
        0.0536 N/m against the Schunk EGU-50's 1000 N/m, which caps the pinch near
        half a milli-newton against a 0.49 N post. The post moves 0.0 mm while the
        tool rises 300 mm.
        """
        gate = _lift_gate(object_rise=0.0, hold_distance=0.0)
        self.assertFalse(gate["passed"])
        self.assertTrue(gate["lifted"])
        self.assertFalse(gate["checks"]["rose"])
        self.assertAlmostEqual(gate["tool_rise"], 0.30, places=6)
        self.assertAlmostEqual(gate["rise_shortfall"], 0.18, places=6)
        self.assertIn("did not come up with the tool", gate["findings"][0])

    async def test_a_lift_that_never_happened_is_not_evidence_about_the_grasp(
        self,
    ) -> None:
        """An object that stayed put under a tool that also stayed put says nothing.

        The predicate's ``tracked`` check passes for exactly that pair, which is
        why the commanded lift is cross-checked against the tool's own rise
        instead of being assumed.
        """
        gate = _lift_gate(object_rise=0.0, tool_rise=0.0, hold_distance=0.0)
        self.assertFalse(gate["passed"])
        self.assertFalse(gate["lifted"])
        self.assertAlmostEqual(gate["lift_disagreement"], 0.30, places=6)
        self.assertIn("lift this gate judges did not happen", gate["findings"][0])

    async def test_the_proven_predicate_is_used_unchanged(self) -> None:
        """The three-part geometric predicate is what every validated gripper was judged with.

        The gate adds a cross-check around it rather than replacing it, so the
        three checks and the tolerances behind them are the same values already
        recorded results were scored against.
        """
        gate = _lift_gate(object_rise=0.2970)
        self.assertEqual(sorted(gate["checks"]), ["held", "rose", "tracked"])
        self.assertAlmostEqual(gate["grasp_radius"], 0.08)
        self.assertAlmostEqual(gate["slip_tolerance"], 0.05)
        self.assertAlmostEqual(gate["commanded_lift"], 0.30)

    async def test_a_passing_lift_still_carries_the_wedge_blind_spot(self) -> None:
        """Geometry cannot separate a grasp from an object wedged against the housing.

        The Schunk EGK-25 reports ``HELD`` with a 15 mm post, rising 288.9 mm with
        5.6 mm of slip, because the descent wedges it. That verdict is honest
        about what it cannot see, and ``approach_clear`` is what detects the
        descent behind it, so the two are read together rather than one
        overruling the other.
        """
        gate = _lift_gate(object_rise=0.2889, hold_distance=0.0056)
        self.assertTrue(gate["passed"])
        self.assertIn("wedged against the gripper housing", gate["confirmation"])
        self.assertIn("captured frame", gate["confirmation"])

    async def test_a_non_finite_lift_fails_rather_than_passing_a_comparison(self) -> None:
        """An articulation that left the metre scale has no rise to compare."""
        before = _snapshot("before_grasp", (0.5, 0.0, 0.11), (0.5, 0.0, 0.11))
        after = _snapshot("after_lift", (float("nan"), 0.0, float("nan")), (0.5, 0.0, 0.41))
        gate = _gate_lift_holds(verify_grasp_held(before, after), 0.30, 0.02)
        self.assertFalse(gate["passed"])
        self.assertTrue(gate["diverged"])
        self.assertIn("loop constraints", gate["findings"][-1])
