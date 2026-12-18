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

r"""Tests for the arm readiness gates and the frame derivation behind them.

The gates are pinned against numbers measured on the two shipped arms rather than
against invented ones, because the failure worth guarding against is a gate that
asserts a standard the working hardware does not meet. Every gate that reads a
measurement is exercised through a synthesized measurement built from those
numbers, so the arithmetic is tested without a stage and the live tests are left
to cover what only a simulation can say.

The frame derivation is pinned the same way\\: a rotation offset is derived from a
tool axis and a roll, and the derivation has to reproduce both shipped arms
exactly, place any tool axis on target-local -Z, and invert - because a
derivation that only works on the axis the shipped arms happen to use is fitted
rather than derived.
"""

from __future__ import annotations

import math

import isaacsim.core.experimental.utils.transform as transform_utils
import numpy as np
import omni.kit.test
import warp as wp
from isaacsim.replicator.teleop import ARM_GATES
from isaacsim.replicator.teleop._bringup_utils import _clean_angle, _rotation_offset_matrix, _unit
from isaacsim.replicator.teleop.arm_bringup import (
    _derive_rotation_offset,
    _fold_roll_degrees,
    _gate_forward_kinematics,
    _gate_home_posture,
    _gate_target_tracks,
    _gate_tool_frame,
    _gate_workspace_envelope,
    _is_unbounded_limit,
    _orient_tool_axis_outward,
    _roll_from_offset,
    _rotation_angle_degrees,
)
from pxr import Gf, Usd, UsdGeom

# Both shipped arms resolve to this offset, and both reach along their
# end-effector link's own +Z. That is one measurement pattern rather than two
# independent ones, so the derivation is exercised over other axes as well.
SHIPPED_OFFSET = (180.0, 0.0, 90.0)
SHIPPED_TOOL_AXIS = (0.0, 0.0, 1.0)
SHIPPED_ROLL_DEGREES = -90.0

# Target-local directions the convention places a tool on.
TARGET_APPROACH = (0.0, 0.0, -1.0)

# Smallest singular value of the end-effector Jacobian measured on each shipped
# arm at its declared starting posture, and at the pose its asset ships in. The
# UR3e's authored default is exactly singular, which is what makes a declared
# starting posture load-bearing rather than a convenience.
UR3E_HOME_MANIPULABILITY = 0.12190
UR3E_AUTHORED_DEFAULT_MANIPULABILITY = 1.1632e-17
FRANKA_HOME_MANIPULABILITY = 0.22441

# Reach measured on the UR3e against the bound its own link lengths impose. The
# vendor quotes 0.52 m as a horizontal working radius; the envelope is the
# distance from the base link and the arm also reaches upward, so the two are
# not the same quantity.
UR3E_REACH_MAX = 0.74700
UR3E_CHAIN_LENGTH_BOUND = 0.82311

# Worst and best end-effector position error over a 0.100 m probe along each of
# the six signed world axes, in metres. A single published figure is one sample
# of this spread.
UR3E_WORST_TRACKING = 0.0018123
UR3E_BEST_TRACKING = 0.0001885

# What PhysX enforces for a joint with no limit. USD authors the same statement
# as an infinity, so a gate comparing the two as numbers reports an infinite
# disagreement on an arm whose joints simply do not stop.
FLOAT_CEILING = 3.4028234663852886e38


def _measured(**overrides: object) -> dict:
    """Build the measurement mapping the gates read, from the UR3e's numbers.

    Args:
        **overrides: Fields to replace on the assembled mapping.

    Returns:
        A measurement mapping for one side.
    """
    measured = {
        "tool_axis": list(SHIPPED_TOOL_AXIS),
        "tool_axis_label": "+Z",
        "tool_axis_deviation_degrees": 0.0,
        "simulated_tool_axis": list(SHIPPED_TOOL_AXIS),
        "tool_axis_disagreement_degrees": 6.83e-06,
        "rotation_offset_degrees": list(SHIPPED_OFFSET),
        "derived_rotation_offset_degrees": list(SHIPPED_OFFSET),
        "alignment_only_degrees": [180.0, 0.0, 180.0],
        "alignment_error_degrees": 0.0,
        "offset_disagreement_degrees": 0.0,
        "roll_term": "Z",
        "roll_degrees": None,
        "declared_roll_degrees": SHIPPED_ROLL_DEGREES,
        "roll_correction_degrees": None,
        "roll_source": "not derivable",
        "lateral_axis": None,
        "lateral_pair": None,
        "manipulability": UR3E_HOME_MANIPULABILITY,
        "chain_manipulability": 0.121644,
        "authored_default_manipulability": UR3E_AUTHORED_DEFAULT_MANIPULABILITY,
        "declared_home_joint_positions": {"shoulder_lift_joint": -1.5708},
        "conditioned_home": {
            "joint_positions": {"shoulder_lift_joint": -1.6965},
            "manipulability": 0.14468,
            "authored_default_manipulability": UR3E_AUTHORED_DEFAULT_MANIPULABILITY,
        },
        "envelope": {
            "reach_max": UR3E_REACH_MAX,
            "reach_min": 0.04497,
            "bounds": "refined",
            "sample_count": 4096,
            "elapsed_seconds": 0.0149,
            "fk_residual": 1.0994e-07,
            "dof_names": ["shoulder_pan_joint"],
        },
        "envelope_issue": None,
        "chain_joints": ["shoulder_pan_joint"],
        "fk_predicted_position": [0.29884, 0.13104, 0.30261],
        "fk_measured_position": [0.29884, 0.13104, 0.30261],
        "fk_residual": 1.0994e-07,
        "chain_length_bound": UR3E_CHAIN_LENGTH_BOUND,
        "base_drift": 0.0,
        "probes": [
            {
                "direction": [0.0, 0.0, 1.0],
                "status": "tracked",
                "commanded_distance": 0.1,
                "travelled_distance": 0.09917,
                "displacement_disagreement": 0.0010867,
                "position_error": 0.0010867,
                "orientation_error": 0.0057,
                "min_singular_value": 0.08286,
            }
        ],
        "probe_distance": 0.1,
        "probe_statuses": ["tracked"],
        "worst_position_error": UR3E_WORST_TRACKING,
        "best_position_error": UR3E_BEST_TRACKING,
        "worst_displacement_disagreement": UR3E_WORST_TRACKING,
    }
    measured.update(overrides)
    return measured


class TestArmGateConstant(omni.kit.test.AsyncTestCase):
    """Characterize the gate tuple a caller renders a gate display from."""

    async def test_structural_gates_are_ordered_ahead_of_behavioral_ones(self) -> None:
        """A failure at one gate is only interpretable when the earlier ones passed.

        The order is which failure is most upstream, so an arm whose definition
        does not resolve is never first reported as one that tracks poorly.
        """
        order = {name: index for index, name in enumerate(ARM_GATES)}
        for upstream, downstream in (
            ("definition", "fixed_base"),
            # A floating base indexes the Jacobian differently, so everything
            # read from it afterwards comes before nothing.
            ("fixed_base", "dof_partition"),
            ("dof_partition", "joint_limits"),
            # The envelope, the conditioned posture, and the tool axis are all
            # read off the authored chain, so whether that chain describes the
            # simulated arm comes before anything read through it.
            ("joint_limits", "forward_kinematics"),
            ("forward_kinematics", "tool_frame"),
            ("tool_frame", "home_posture"),
            ("home_posture", "workspace_envelope"),
            ("workspace_envelope", "target_tracks"),
            # Actuating a hand leaves the fingers wherever the last command put
            # them, so it is reported after everything that reads a posture.
            ("target_tracks", "hand_actuates"),
        ):
            self.assertLess(
                order[upstream],
                order[downstream],
                f"'{upstream}' has to be reported before '{downstream}'",
            )


class TestArmFrameDerivation(omni.kit.test.AsyncTestCase):
    """Characterize the rotation offset derived from a tool axis and a roll."""

    async def test_shipped_offsets_are_reproduced_from_a_tool_axis_and_a_roll(
        self,
    ) -> None:
        """Both shipped arms' offsets follow from their tool axis and a quarter-turn roll."""
        derived = _derive_rotation_offset(SHIPPED_TOOL_AXIS, SHIPPED_ROLL_DEGREES)
        self.assertEqual(tuple(derived["rotation_offset_degrees"]), SHIPPED_OFFSET)
        self.assertAlmostEqual(derived["round_trip_residual_degrees"], 0.0, places=6)
        self.assertAlmostEqual(derived["alignment_error_degrees"], 0.0, places=6)

    async def test_alignment_alone_differs_from_the_shipped_offset_by_exactly_the_roll(
        self,
    ) -> None:
        """The alignment is derivable and the roll is the whole of what is not."""
        alignment_only = _derive_rotation_offset(SHIPPED_TOOL_AXIS, 0.0)
        self.assertEqual(tuple(alignment_only["rotation_offset_degrees"]), (180.0, 0.0, 180.0))
        # A tool axis on the link's own Z puts the roll entirely in the third
        # term, which is why the two triples differ in that term alone.
        self.assertEqual(alignment_only["roll_term"], "Z")
        self.assertAlmostEqual(
            _roll_from_offset(SHIPPED_TOOL_AXIS, _rotation_offset_matrix(SHIPPED_OFFSET)),
            -90.0,
        )

    async def test_the_offset_places_any_tool_axis_on_target_local_minus_z(
        self,
    ) -> None:
        """The derivation is not fitted to the axis the shipped arms happen to use."""
        for axis in (
            (0.0, 0.0, 1.0),
            (0.0, 0.0, -1.0),
            (1.0, 0.0, 0.0),
            (0.0, -1.0, 0.0),
            (0.5773, 0.5773, 0.5773),
        ):
            for roll in (-90.0, 0.0, 37.5, 180.0):
                derived = _derive_rotation_offset(axis, roll)
                placed = _rotation_offset_matrix(derived["rotation_offset_degrees"]) @ _unit(axis)
                self.assertAlmostEqual(
                    float(np.dot(placed, TARGET_APPROACH)),
                    1.0,
                    places=4,
                    msg=f"axis {axis}, roll {roll}",
                )

    async def test_the_roll_never_disturbs_the_alignment(self) -> None:
        """A rotation fixes its own axis, which is why one correction is exact rather than iterated."""
        for roll in range(-180, 181, 15):
            derived = _derive_rotation_offset(SHIPPED_TOOL_AXIS, float(roll))
            self.assertLess(derived["alignment_error_degrees"], 1e-4, f"roll {roll}")

    async def test_the_roll_term_is_read_back_rather_than_assumed(self) -> None:
        """The roll occupies one Euler term only when the tool axis is the link's own Z.

        Both shipped arms are in that case, which is what makes the third term
        readable as the roll. An arm reaching along another axis spreads the roll
        over several terms, and the derivation reports no single term rather than
        naming one, because a caller told the wrong term would edit the alignment.
        """
        self.assertEqual(_derive_rotation_offset((0.0, 0.0, 1.0), 30.0)["roll_term"], "Z")
        self.assertEqual(_derive_rotation_offset((0.0, 0.0, -1.0), 30.0)["roll_term"], "Z")
        self.assertIsNone(_derive_rotation_offset((1.0, 0.0, 0.0), 30.0)["roll_term"])
        self.assertIsNone(_derive_rotation_offset((0.5773, 0.5773, 0.5773), 30.0)["roll_term"])

    async def test_reading_a_roll_back_out_of_an_offset_inverts_deriving_it(
        self,
    ) -> None:
        """A declared offset and a measured one are comparable term by term, not only as one angle."""
        for axis in ((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)):
            for roll in (-90.0, -45.0, -175.0, 0.0):
                offset = _rotation_offset_matrix(_derive_rotation_offset(axis, roll)["rotation_offset_degrees"])
                self.assertAlmostEqual(_roll_from_offset(axis, offset), _fold_roll_degrees(roll), places=3)

    async def test_a_roll_folds_onto_the_half_turn_a_lateral_axis_determines(
        self,
    ) -> None:
        """A jaw pair separates along a line, so a roll and the same roll a half turn away agree."""
        self.assertAlmostEqual(_fold_roll_degrees(90.0), -90.0)
        self.assertAlmostEqual(_fold_roll_degrees(-90.0), -90.0)
        self.assertAlmostEqual(_fold_roll_degrees(270.0), -90.0)
        self.assertAlmostEqual(_fold_roll_degrees(0.0), 0.0)
        self.assertAlmostEqual(_fold_roll_degrees(180.0), 0.0)

    async def test_a_half_turn_is_emitted_the_way_the_shipped_definitions_write_it(
        self,
    ) -> None:
        """A half turn is the same rotation either way round, and one spelling is the shipped one."""
        self.assertEqual(_clean_angle(-180.0), 180.0)
        self.assertEqual(_clean_angle(179.9999), 180.0)
        self.assertEqual(_clean_angle(-89.99999), -90.0)
        self.assertEqual(_clean_angle(37.126), 37.13)


class TestToolFrameGate(omni.kit.test.AsyncTestCase):
    """Characterize the gate comparing the declared rotation offset against the measured frame."""

    async def test_a_shipped_arm_passes(self) -> None:
        """Both shipped arms' declared offsets agree with the frames measured off them."""
        gate = _gate_tool_frame(_measured(), 1.0, 5.0)
        self.assertTrue(gate["passed"], gate)
        self.assertIsNone(gate["finding"])

    async def test_the_two_tool_axis_readings_are_both_reported(self) -> None:
        """A number that agrees with a second observation is evidence; a number alone is not."""
        gate = _gate_tool_frame(_measured(), 1.0, 5.0)
        self.assertEqual(gate["tool_axis"], list(SHIPPED_TOOL_AXIS))
        self.assertEqual(gate["simulated_tool_axis"], list(SHIPPED_TOOL_AXIS))
        self.assertLess(gate["tool_axis_disagreement_degrees"], 1e-4)

    async def test_axis_readings_that_disagree_fail_even_when_the_offset_looks_right(
        self,
    ) -> None:
        """A definition built on the wrong end-effector link shows up here and nowhere else."""
        gate = _gate_tool_frame(_measured(tool_axis_disagreement_degrees=31.7), 1.0, 5.0)
        self.assertFalse(gate["passed"])
        self.assertEqual(gate["tool_axis_disagreement_degrees"], 31.7)

    async def test_a_quarter_turn_in_a_derived_roll_fails_and_names_the_correction(
        self,
    ) -> None:
        """An arm whose own lateral axis contradicts the declared roll is turned about its approach axis."""
        gate = _gate_tool_frame(
            _measured(
                roll_degrees=0.0,
                roll_source="opposing distal body pair",
                roll_correction_degrees=90.0,
                offset_disagreement_degrees=90.0,
            ),
            1.0,
            5.0,
        )
        self.assertFalse(gate["passed"])
        self.assertIn("+90.00", gate["finding"])

    async def test_an_arm_whose_roll_is_a_convention_is_not_held_to_one(self) -> None:
        """An end-effector link carrying nothing off its tool axis says nothing about the roll.

        Failing such an arm would be asserting a standard the asset does not
        state, so only the alignment half is gated.
        """
        gate = _gate_tool_frame(
            _measured(roll_source="not derivable", offset_disagreement_degrees=90.0),
            1.0,
            5.0,
        )
        self.assertTrue(gate["passed"], gate)
        self.assertEqual(gate["roll_source"], "not derivable")

    async def test_a_misaligned_tool_axis_fails_whatever_the_roll_says(self) -> None:
        """The alignment is the half of the offset that is a fact about the arm."""
        gate = _gate_tool_frame(_measured(alignment_error_degrees=90.0), 1.0, 5.0)
        self.assertFalse(gate["passed"])


class TestHomePostureGate(omni.kit.test.AsyncTestCase):
    """Characterize the gate on the posture a differential solver starts from."""

    async def test_both_shipped_arms_declared_postures_pass(self) -> None:
        """The declared starting postures clear the floor on both shipped arms."""
        for value in (UR3E_HOME_MANIPULABILITY, FRANKA_HOME_MANIPULABILITY):
            gate = _gate_home_posture(_measured(manipulability=value, chain_manipulability=value), 1e-3, 0.05)
            self.assertTrue(gate["passed"], gate)
            self.assertGreater(gate["headroom_over_floor"], 0.0)

    async def test_the_authored_default_pose_fails_and_names_the_remedy(self) -> None:
        """One shipped arm's asset ships exactly singular, which is why a starting posture is required."""
        gate = _gate_home_posture(
            _measured(
                manipulability=UR3E_AUTHORED_DEFAULT_MANIPULABILITY,
                chain_manipulability=UR3E_AUTHORED_DEFAULT_MANIPULABILITY,
            ),
            1e-3,
            0.05,
        )
        self.assertFalse(gate["passed"])
        self.assertIn("home_joint_positions", gate["finding"])
        # The conditioned posture the measurement found is carried with the
        # failure, so the remedy is in the report rather than only named.
        self.assertGreater(gate["conditioned_manipulability"], gate["singular_value_floor"])

    async def test_the_two_readings_of_the_same_quantity_are_both_reported(
        self,
    ) -> None:
        """The articulation's Jacobian and the authored chain's are independent paths to one number."""
        gate = _gate_home_posture(_measured(), 1e-3, 0.05)
        self.assertAlmostEqual(gate["manipulability"], UR3E_HOME_MANIPULABILITY, places=5)
        self.assertAlmostEqual(gate["chain_manipulability"], 0.121644, places=6)
        self.assertLess(gate["relative_disagreement"], 0.05)

    async def test_readings_that_disagree_fail_even_when_both_clear_the_floor(
        self,
    ) -> None:
        """An authored chain that does not describe the simulated arm is wrong at this posture."""
        gate = _gate_home_posture(_measured(chain_manipulability=0.30), 1e-3, 0.05)
        self.assertFalse(gate["passed"])
        self.assertGreater(gate["relative_disagreement"], 0.05)

    async def test_a_non_finite_reading_fails_rather_than_passing_a_comparison(
        self,
    ) -> None:
        """A reading that is not a number loses every comparison it takes part in."""
        gate = _gate_home_posture(_measured(manipulability=float("nan")), 1e-3, 0.05)
        self.assertFalse(gate["passed"])


class TestWorkspaceEnvelopeGate(omni.kit.test.AsyncTestCase):
    """Characterize the gate on the measured reach and the envelope it came from."""

    async def test_the_measured_reach_sits_under_the_arms_own_link_lengths(
        self,
    ) -> None:
        """A chain laid out straight is the longest it can be, so the bound holds from above."""
        gate = _gate_workspace_envelope(_measured(), 1e-3)
        self.assertTrue(gate["passed"], gate)
        self.assertAlmostEqual(gate["reach_max"], UR3E_REACH_MAX, places=5)
        self.assertAlmostEqual(gate["chain_length_bound"], UR3E_CHAIN_LENGTH_BOUND, places=5)
        self.assertGreater(gate["reach_headroom"], 0.0)
        self.assertLess(gate["reach_fraction_of_bound"], 1.0)

    async def test_a_reach_beyond_the_bound_fails_as_impossible(self) -> None:
        """A reach exceeding the arm's own link lengths means the chain and the envelope differ."""
        gate = _gate_workspace_envelope(_measured(chain_length_bound=0.5), 1e-3)
        self.assertFalse(gate["passed"])
        self.assertLess(gate["reach_headroom"], 0.0)
        self.assertIn("exceeds", gate["finding"])

    async def test_a_repositioned_base_fails_because_the_envelope_describes_where_it_was(
        self,
    ) -> None:
        """Every reading in an envelope is anchored to the base pose it was taken at."""
        gate = _gate_workspace_envelope(_measured(base_drift=0.25), 1e-3)
        self.assertFalse(gate["passed"])
        self.assertEqual(gate["base_drift"], 0.25)

    async def test_an_unmeasurable_envelope_claims_nothing(self) -> None:
        """An arm whose envelope could not be taken is reported as unchecked rather than passing."""
        gate = _gate_workspace_envelope(_measured(envelope=None, envelope_issue="the chain disagrees"), 1e-3)
        self.assertFalse(gate["passed"])
        self.assertFalse(gate["checked"])
        self.assertEqual(gate["reason"], "the chain disagrees")


class TestForwardKinematicsGate(omni.kit.test.AsyncTestCase):
    """Characterize the gate comparing the authored chain against the simulated end effector."""

    async def test_a_shipped_arm_agrees_to_well_under_a_micrometre(self) -> None:
        """Everything read off the authored chain is only as good as this agreement."""
        gate = _gate_forward_kinematics(_measured(), 5e-3)
        self.assertTrue(gate["passed"], gate)
        self.assertLess(gate["residual"], 1e-6)

    async def test_both_positions_behind_the_residual_are_reported(self) -> None:
        """A residual alone cannot say which of the two readings moved."""
        gate = _gate_forward_kinematics(_measured(), 5e-3)
        self.assertEqual(len(gate["predicted_position"]), 3)
        self.assertEqual(len(gate["measured_position"]), 3)
        # The envelope measured the same quantity at its own time, so it is a
        # third reading rather than the same one reported twice.
        self.assertIsNotNone(gate["envelope_residual"])

    async def test_a_scaled_link_fails(self) -> None:
        """An authored chain that does not describe the simulated arm is self-consistent and wrong."""
        gate = _gate_forward_kinematics(_measured(fk_residual=0.42), 5e-3)
        self.assertFalse(gate["passed"])
        self.assertEqual(gate["residual"], 0.42)

    async def test_a_non_finite_residual_fails_rather_than_passing_a_comparison(
        self,
    ) -> None:
        """A diverged articulation has no pose, and a comparison against a nan would hide it."""
        self.assertFalse(_gate_forward_kinematics(_measured(fk_residual=float("nan")), 5e-3)["passed"])


class TestJointLimitBoundedness(omni.kit.test.AsyncTestCase):
    """Characterize how the joint-limit gate reads a joint that does not stop.

    A continuous joint carries an infinity in USD and PhysX's own float ceiling
    once loaded. Both say the joint is unbounded, so the gate has to read them as
    one statement rather than subtract them - one shipped arm has four such
    joints, and subtracting reports an infinite disagreement on hardware whose
    limits are authored correctly.
    """

    async def test_both_representations_of_unbounded_are_recognized(self) -> None:
        """USD's infinity and PhysX's float ceiling are the same statement."""
        for value in (math.inf, -math.inf, FLOAT_CEILING, -FLOAT_CEILING):
            self.assertTrue(_is_unbounded_limit(value), f"{value} states that a joint does not stop")

    async def test_a_real_bound_is_not_read_as_unbounded(self) -> None:
        """Every limit a joint actually stops at stays a number the gate compares."""
        for value in (0.0, 2.41, -2.66, 6.28, -720.0):
            self.assertFalse(_is_unbounded_limit(value), f"{value} names a bound")

    async def test_a_degrees_for_radians_error_stays_bounded_and_so_stays_visible(
        self,
    ) -> None:
        """The error this gate exists to catch is a factor of 57, which is nowhere near unbounded.

        Widening the gate to admit continuous joints would be worthless if it
        also admitted the unit error, so the two magnitudes are asserted apart.
        """
        radians_bound = 2.41
        degrees_bound = math.degrees(radians_bound)
        self.assertFalse(_is_unbounded_limit(radians_bound))
        self.assertFalse(_is_unbounded_limit(degrees_bound))
        self.assertGreater(abs(degrees_bound - radians_bound), 1.0)


class TestTargetTracksGate(omni.kit.test.AsyncTestCase):
    """Characterize the gate on whether the arm holds the poses it is commanded to."""

    async def test_a_shipped_arm_tracks_every_direction(self) -> None:
        """Both shipped arms track a 0.100 m move to under two millimetres in all six directions."""
        gate = _gate_target_tracks(_measured(), 0.01)
        self.assertTrue(gate["passed"], gate)
        self.assertEqual(gate["statuses"], ["tracked"])

    async def test_the_spread_over_directions_is_reported_rather_than_one_sample(
        self,
    ) -> None:
        """The six directions span a factor of two on one shipped arm and nearly ten on the other."""
        gate = _gate_target_tracks(_measured(), 0.01)
        self.assertAlmostEqual(gate["worst_position_error"], UR3E_WORST_TRACKING, places=6)
        self.assertAlmostEqual(gate["best_position_error"], UR3E_BEST_TRACKING, places=6)
        # These are the UR3e's own numbers, which span the wider of the two.
        self.assertGreater(gate["worst_position_error"], 9.0 * gate["best_position_error"])

    async def test_a_verdict_from_the_move_taxonomy_fails_the_gate_and_is_named(
        self,
    ) -> None:
        """A probe that left the workspace is a task-authoring error, and the gate says which."""
        gate = _gate_target_tracks(_measured(probe_statuses=["tracked", "unreachable"]), 0.01)
        self.assertFalse(gate["passed"])
        self.assertIn("unreachable", gate["finding"])

    async def test_tracking_short_of_the_tolerance_fails_even_when_the_verdict_is_tracked(
        self,
    ) -> None:
        """The verdict uses the move tolerance; this gate holds the arm to its own."""
        gate = _gate_target_tracks(_measured(worst_position_error=0.05), 0.01)
        self.assertFalse(gate["passed"])

    async def test_a_move_that_went_somewhere_else_is_distinguishable_from_one_that_fell_short(
        self,
    ) -> None:
        """Commanded and travelled displacement are compared as vectors, not as distances."""
        gate = _gate_target_tracks(_measured(), 0.01)
        probe = gate["probes"][0]
        self.assertAlmostEqual(probe["commanded_distance"], 0.1, places=6)
        self.assertIn("travelled_distance", probe)
        self.assertIn("displacement_disagreement", probe)

    async def test_no_probe_claims_nothing(self) -> None:
        """An arm that was never commanded is unchecked rather than passing."""
        gate = _gate_target_tracks(_measured(probes=[]), 0.01)
        self.assertFalse(gate["passed"])
        self.assertFalse(gate["checked"])


class TestGateEvidenceContract(omni.kit.test.AsyncTestCase):
    """Characterize the rule that makes the gates trustworthy."""

    async def test_every_measurement_reading_gate_reports_a_number_and_a_second_one(
        self,
    ) -> None:
        """A gate reporting one number cannot tell a right definition from a self-consistent one.

        Each gate that reads the measurement is required to carry a measured
        quantity, an independently obtained value for the same quantity, and the
        disagreement between them, so a caller can see why rather than only what.
        """
        pairs = {
            "tool_frame": (
                _gate_tool_frame(_measured(), 1.0, 5.0),
                ("tool_axis", "simulated_tool_axis", "tool_axis_disagreement_degrees"),
            ),
            "home_posture": (
                _gate_home_posture(_measured(), 1e-3, 0.05),
                ("manipulability", "chain_manipulability", "disagreement"),
            ),
            "workspace_envelope": (
                _gate_workspace_envelope(_measured(), 1e-3),
                ("reach_max", "chain_length_bound", "reach_headroom"),
            ),
            "target_tracks": (
                _gate_target_tracks(_measured(), 0.01),
                (
                    "probe_distance",
                    "worst_position_error",
                    "worst_displacement_disagreement",
                ),
            ),
            "forward_kinematics": (
                _gate_forward_kinematics(_measured(), 5e-3),
                ("predicted_position", "measured_position", "residual"),
            ),
        }
        for name, (gate, keys) in pairs.items():
            for key in keys:
                self.assertIn(key, gate, f"gate '{name}' does not report '{key}'")
            self.assertIsInstance(gate["passed"], bool)

    async def test_a_gate_verdict_is_never_the_only_thing_reported(self) -> None:
        """A bare boolean is what this layer exists not to produce."""
        for gate in (
            _gate_tool_frame(_measured(), 1.0, 5.0),
            _gate_home_posture(_measured(), 1e-3, 0.05),
            _gate_workspace_envelope(_measured(), 1e-3),
            _gate_forward_kinematics(_measured(), 5e-3),
            _gate_target_tracks(_measured(), 0.01),
        ):
            numeric = [
                key for key, value in gate.items() if isinstance(value, (int, float)) and not isinstance(value, bool)
            ]
            self.assertGreaterEqual(len(numeric), 3, gate)


class TestArmMeasurementArithmetic(omni.kit.test.AsyncTestCase):
    """Characterize the helpers the measurement pass reports its numbers through."""

    async def test_a_signed_roll_is_measured_about_the_axis_it_is_asked_about(
        self,
    ) -> None:
        """The sign is what decides whether a correction converges or doubles the error."""
        from isaacsim.replicator.teleop.arm_bringup import _signed_roll_degrees

        self.assertAlmostEqual(_signed_roll_degrees((1, 0, 0), (0, 1, 0), (0, 0, 1)), 90.0, places=6)
        self.assertAlmostEqual(_signed_roll_degrees((1, 0, 0), (0, 1, 0), (0, 0, -1)), -90.0, places=6)
        self.assertAlmostEqual(_signed_roll_degrees((1, 0, 0), (1, 0, 0), (0, 0, 1)), 0.0, places=6)

    async def test_a_franka_style_finger_pair_resolves_the_shipped_roll(self) -> None:
        """An opposing distal pair on the end-effector link's own lateral axis pins the roll.

        This is the whole of the evidence that the shipped quarter-turn roll is a
        measurement rather than a convention: the arm carrying a hand resolves it
        from the hand, and the arm ending in a bare flange cannot.
        """
        from isaacsim.replicator.teleop.arm_bringup import _signed_roll_degrees

        tool_axis = np.asarray(SHIPPED_TOOL_AXIS, dtype=np.float64)
        # The Franka's fingers separate along the palm's own -Y.
        finger_axis = np.asarray([0.0, -1.0, 0.0], dtype=np.float64)
        alignment = transform_utils.rotation_between_vectors(
            tool_axis, TARGET_APPROACH, dtype=wp.float64, device="cpu"
        ).numpy()
        roll = _fold_roll_degrees(_signed_roll_degrees(alignment @ finger_axis, (1.0, 0.0, 0.0), TARGET_APPROACH))
        self.assertAlmostEqual(roll, SHIPPED_ROLL_DEGREES, places=6)
        self.assertEqual(
            tuple(_derive_rotation_offset(tool_axis, roll)["rotation_offset_degrees"]),
            SHIPPED_OFFSET,
        )

    async def test_the_roll_a_finger_pair_resolves_does_not_depend_on_which_finger_is_first(
        self,
    ) -> None:
        """A jaw axis is a line, so reading the pair the other way round has to agree."""
        from isaacsim.replicator.teleop.arm_bringup import _signed_roll_degrees

        alignment = transform_utils.rotation_between_vectors(
            SHIPPED_TOOL_AXIS, TARGET_APPROACH, dtype=wp.float64, device="cpu"
        ).numpy()
        rolls = {
            _fold_roll_degrees(
                _signed_roll_degrees(
                    alignment @ np.asarray(axis, dtype=np.float64),
                    (1.0, 0.0, 0.0),
                    TARGET_APPROACH,
                )
            )
            for axis in ((0.0, -1.0, 0.0), (0.0, 1.0, 0.0))
        }
        self.assertEqual(len(rolls), 1, rolls)

    async def test_a_chain_length_bound_is_the_sum_of_the_steps_it_is_built_from(
        self,
    ) -> None:
        """The bound is geometry added up rather than a posture evaluated."""
        from isaacsim.replicator.teleop.arm_bringup import _chain_length_bound

        class _Chain:
            def step_offsets(self) -> list[float]:
                return [0.15, 0.24, 0.21, 0.11]

        self.assertAlmostEqual(_chain_length_bound(_Chain()), 0.71, places=9)
        self.assertGreater(_chain_length_bound(_Chain()), UR3E_REACH_MAX - UR3E_CHAIN_LENGTH_BOUND)

    async def test_the_target_approach_axis_is_openxr_forward(self) -> None:
        """Arm and gripper rotation offsets place the tool axis on OpenXR forward, -Z."""
        from isaacsim.replicator.teleop.coordinate_utils import OXR_FORWARD_AXIS

        self.assertEqual(OXR_FORWARD_AXIS, (0.0, 0.0, -1.0))


class TestArmToolAxisOrientation(omni.kit.test.AsyncTestCase):
    r"""Pin which end of the chain's last joint axis is read as pointing away from the arm.

    A revolute joint's axis is a line and both signs describe the same joint, so
    the axis alone cannot say which way is outward. Aligning the wrong end of it
    with target-local -Z costs a half turn in the alignment term, which bolts a
    gripper onto the flange facing backwards - and it is invisible to every
    orientation check, because the same offset defines the convention IK commands
    in and the mount alignment the stitch is built from.

    The evidence that settles it is a position rather than a rotation\\: an arm
    shipping a tool frame past its flange authors that frame outward. These build
    the two frames on a throwaway stage, because the reading is two link
    transforms and needs no articulation.
    """

    def _stage(self, offset: tuple[float, float, float], *, rotate_half_turn: bool = False) -> Usd.Stage:
        """Author a flange and a tool frame offset from it."""
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.Xform.Define(stage, "/Arm")
        UsdGeom.Xform.Define(stage, "/Arm/flange")
        frame = UsdGeom.Xform.Define(stage, "/Arm/tool_frame")
        frame.AddTranslateOp().Set(Gf.Vec3d(*offset))
        if rotate_half_turn:
            # The Gen3's own layout: the frame past the flange is turned a half
            # turn about an axis across the tool direction, which is what makes
            # the joint's axis read as one sign in the flange's frame and the
            # other in the tool frame's.
            frame.AddRotateXOp().Set(180.0)
        return stage

    async def test_a_tool_frame_authored_past_the_flange_orients_the_axis_outward(
        self,
    ) -> None:
        """The joint's own sign is reversed when it points back at the flange."""
        stage = self._stage((0.0, 0.0, 0.06))
        axis, evidence = _orient_tool_axis_outward(stage, "/Arm", "tool_frame", "flange", (0.0, 0.0, -1.0))

        np.testing.assert_allclose(axis, (0.0, 0.0, 1.0), atol=1e-9)
        self.assertTrue(evidence["tool_axis_flipped"])
        self.assertAlmostEqual(evidence["flange_offset_span"], 0.06, places=9)
        self.assertAlmostEqual(evidence["flange_offset_along_tool_axis"], -0.06, places=9)
        self.assertIn("mount link", evidence["tool_axis_orientation_source"])

    async def test_an_axis_already_pointing_outward_is_left_alone(self) -> None:
        """The reading confirms a sign as readily as it reverses one."""
        stage = self._stage((0.0, 0.0, 0.06))
        axis, evidence = _orient_tool_axis_outward(stage, "/Arm", "tool_frame", "flange", (0.0, 0.0, 1.0))

        np.testing.assert_allclose(axis, (0.0, 0.0, 1.0), atol=1e-9)
        self.assertFalse(evidence["tool_axis_flipped"])
        self.assertAlmostEqual(evidence["flange_offset_along_tool_axis"], 0.06, places=9)

    async def test_a_half_turn_between_the_two_frames_is_read_in_the_tool_frames_own_basis(
        self,
    ) -> None:
        """The offset is expressed where the axis is, so the Gen3's flip does not confuse the sign.

        The arm's two frames sit a half turn apart about an axis across the tool
        direction, so the same physical offset reads with opposite sign in the
        two. The axis is read in the end-effector link's frame, so the offset has
        to be as well or the comparison is between different bases.
        """
        stage = self._stage((0.0, 0.0, -0.0615), rotate_half_turn=True)
        axis, evidence = _orient_tool_axis_outward(stage, "/Arm", "tool_frame", "flange", (0.0, 0.0, -1.0))

        # The flange places the frame at its own -Z, which the half turn makes the
        # frame's own +Z, and that is the direction away from the arm.
        self.assertAlmostEqual(evidence["flange_offset_along_tool_axis"], -0.0615, places=6)
        np.testing.assert_allclose(axis, (0.0, 0.0, 1.0), atol=1e-6)
        self.assertTrue(evidence["tool_axis_flipped"])

    async def test_an_arm_mounting_on_the_link_ik_tracks_has_no_reading_to_take(
        self,
    ) -> None:
        """A bare flange authors no offset, so the joint's sign stands and the report says why."""
        stage = self._stage((0.0, 0.0, 0.06))
        for mount in ("tool_frame", None, ""):
            axis, evidence = _orient_tool_axis_outward(stage, "/Arm", "tool_frame", mount, (0.0, 0.0, -1.0))

            np.testing.assert_allclose(axis, (0.0, 0.0, -1.0), atol=1e-9, err_msg=f"mount={mount!r}")
            self.assertFalse(evidence["tool_axis_flipped"], mount)
            self.assertIsNone(evidence["flange_offset_span"], mount)
            self.assertIn("last movable joint", evidence["tool_axis_orientation_source"])

    async def test_a_frame_offset_sideways_is_reported_and_not_used(self) -> None:
        """An offset across the tool axis says where the frame is, not which way is out."""
        stage = self._stage((0.06, 0.0, 0.0))
        axis, evidence = _orient_tool_axis_outward(stage, "/Arm", "tool_frame", "flange", (0.0, 0.0, -1.0))

        np.testing.assert_allclose(axis, (0.0, 0.0, -1.0), atol=1e-9)
        self.assertFalse(evidence["tool_axis_flipped"])
        self.assertAlmostEqual(evidence["flange_offset_span"], 0.06, places=9)
        self.assertAlmostEqual(evidence["flange_offset_along_tool_axis"], 0.0, places=9)
        self.assertIn("last movable joint", evidence["tool_axis_orientation_source"])

    async def test_the_alignment_term_is_a_half_turn_apart_for_the_two_signs(
        self,
    ) -> None:
        """This is the cost of reading the sign wrong, which is what the evidence buys.

        Both offsets place *a* tool axis on target-local -Z, so neither is
        detectable by checking that the alignment closed. What separates them is
        that one places the end of the axis that points away from the arm.
        """
        outward = _derive_rotation_offset((0.0, 0.0, 1.0), -90.0)
        inward = _derive_rotation_offset((0.0, 0.0, -1.0), -90.0)

        self.assertLess(outward["alignment_error_degrees"], 1e-6)
        self.assertLess(inward["alignment_error_degrees"], 1e-6)
        self.assertEqual(tuple(outward["rotation_offset_degrees"]), SHIPPED_OFFSET)
        self.assertNotEqual(tuple(inward["rotation_offset_degrees"]), SHIPPED_OFFSET)
        self.assertAlmostEqual(
            _rotation_angle_degrees(
                _rotation_offset_matrix(outward["rotation_offset_degrees"]),
                _rotation_offset_matrix(inward["rotation_offset_degrees"]),
            ),
            180.0,
            places=6,
        )
