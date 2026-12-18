# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

r"""Tests for the IK panel's live arm verdict and the evidence beside it.

The property these tests exist to hold is that the panel reaches the same
conclusion a scripted move report would, and never presents the solver's own
reachability flag as a verdict. That legacy flag reports command validity,
which can be True while an arm remains far from its target.

The evidence used here was measured on a UR3e whose base sits at the origin and
whose envelope measures a maximum reach of 0.747 m\\: a target 0.599 m out along
``+X`` is position-reachable and misses as a pose, and a target 1.136 m out is
genuinely beyond the arm. Getting that pair the wrong way round would blame the
arm for a task-authoring error, so both are pinned as unit cases against the
numbers that were measured.
"""

from __future__ import annotations

import math
import os
import tempfile
from typing import Any
from unittest.mock import MagicMock, patch

import numpy as np
import omni.kit.test
import omni.ui as ui
from isaacsim.replicator.teleop import IKMethod, IKSolverType, IKValidationResult, RobotIKController
from isaacsim.replicator.teleop.arm_tracking import (
    _EVALUATION_STRIDE,
    _TREND_WINDOW_SAMPLES,
    _VERDICT_AGREEMENT_SAMPLES,
    ARM_STATUS_UNKNOWN,
    LIVE_ARM_STATUSES,
    ArmStatusReading,
    LiveArmDiagnostics,
    classify_live_arm,
    format_arm_diagnostics,
    format_arm_evidence,
)
from isaacsim.replicator.teleop.scripted_arm import _MIN_TREND_HOLD_STEPS, _classify_arm_move
from isaacsim.replicator.teleop.ui.ik_panel import _ARM_VERDICT_STYLES, IKPanel, _base_type_caveat
from isaacsim.replicator.teleop.ui.teleop_ui_extension import TeleopUIExtension
from isaacsim.replicator.teleop.ui.ui_helpers import VerdictRow, VerdictStyle
from isaacsim.test.utils import MenuUITestCase

WINDOW_TITLE = TeleopUIExtension.WINDOW_NAME
MENU_PATH = f"{TeleopUIExtension.MENU_GROUP}/{TeleopUIExtension.WINDOW_NAME}"

# Measured on the UR3e at its declared home with a target 0.599 m out along
# ``+X``. The target is inside the envelope, the posture is well conditioned, no
# joint is pinned, and the arm is a third of a metre short with a residual that
# is not falling - the definition of an arm that solved and did not arrive.
MEASURED_UNTRACKED: dict[str, Any] = {
    "solver_reachable": True,
    "position_error": 0.33299,
    "position_tolerance": 0.01,
    "orientation_error": math.radians(88.37),
    "orientation_tolerance": math.radians(5.0),
    "min_singular_value": 0.04822,
    "singular_value_floor": 1e-3,
    "joints_at_limit": [],
    "envelope": {
        "inside": True,
        "reason": None,
        "base_distance": 0.599,
        "reach_min": 0.03924,
        "reach_max": 0.74773,
    },
    "residual_trend": "plateaued",
    "residual_hold_steps": 48,
    "target_held": True,
    "self_collisions_enabled": False,
    "base_moved_since_measured": 0.0,
}

# The same arm and the same direction, 1.136 m out. Nothing about the posture is
# wrong; the target is simply past what the arm was measured to reach.
MEASURED_UNREACHABLE: dict[str, Any] = {
    **MEASURED_UNTRACKED,
    "solver_reachable": False,
    "position_error": 1.12355,
    "min_singular_value": 0.00330,
    "envelope": {
        "inside": False,
        "reason": "beyond the measured reach",
        "base_distance": 1.136,
        "reach_min": 0.03924,
        "reach_max": 0.74773,
    },
}

# Measured driving the same arm straight backwards through its shoulder, which
# lands it exactly on a singularity with the elbow against its limit. The
# degenerate Jacobian invalidates the differential step that a joint limit only
# constrains, so it has to be named ahead of the limit.
MEASURED_SINGULAR: dict[str, Any] = {
    **MEASURED_UNTRACKED,
    "solver_reachable": False,
    "position_error": 0.58400,
    "min_singular_value": 0.0,
    "joints_at_limit": [{"joint": "elbow_joint", "position": 3.14159, "lower": -3.14159, "upper": 3.14159}],
}

# Measured with the same target 0.599 m out but held at 45 degrees above the
# base plane, where the wrist runs out of travel before the pose is served.
MEASURED_LIMITED: dict[str, Any] = {
    **MEASURED_UNTRACKED,
    "position_error": 0.26074,
    "min_singular_value": 0.04705,
    "joints_at_limit": [{"joint": "wrist_1_joint", "position": -6.28319, "lower": -6.28319, "upper": 6.28319}],
}


class TestLiveArmClassification(omni.kit.test.AsyncTestCase):
    """Characterize the verdict the panel reaches from one instant's evidence."""

    async def test_the_panel_inherits_the_runtime_priority_order(self) -> None:
        """The live classifier is the runtime's classifier plus one gate."""
        cases = (MEASURED_UNTRACKED, MEASURED_UNREACHABLE, MEASURED_SINGULAR, MEASURED_LIMITED)
        for diagnostics in cases:
            evidence = _classification_arguments(diagnostics)
            runtime = _classify_arm_move(**evidence)
            live = classify_live_arm(**evidence, residual_trend=diagnostics["residual_trend"])
            self.assertEqual(live, runtime, f"The panel disagreed with the runtime on {diagnostics}")

    async def test_a_position_reachable_pose_failure_is_not_called_out_of_reach(self) -> None:
        """The pair that matters, first half: 0.599 m is the arm's problem to report."""
        self.assertEqual(_classify(MEASURED_UNTRACKED), "untracked")

    async def test_a_target_past_the_measured_reach_is_called_out_of_reach(self) -> None:
        """The pair that matters, second half: 1.136 m is the task's problem."""
        self.assertEqual(_classify(MEASURED_UNREACHABLE), "unreachable")

    async def test_a_degenerate_posture_outranks_the_joint_limit_it_sits_at(self) -> None:
        """A rank-deficient Jacobian invalidates the step a limit only constrains."""
        self.assertEqual(_classify(MEASURED_SINGULAR), "singular")

    async def test_a_joint_out_of_travel_is_named_as_the_limit_it_is(self) -> None:
        """A reachable target missed with a pinned joint is the posture's fault."""
        self.assertEqual(_classify(MEASURED_LIMITED), "limited")

    async def test_a_verdict_that_needs_time_reads_unknown_rather_than_untracked(self) -> None:
        """A residual with no direction cannot separate lag from a failure to arrive."""
        moving = {**MEASURED_UNTRACKED, "residual_trend": "unknown", "target_held": False}
        self.assertEqual(_classify(moving), ARM_STATUS_UNKNOWN)
        # A decaying residual is a direction, so it supports the verdict.
        self.assertEqual(_classify({**MEASURED_UNTRACKED, "residual_trend": "decaying"}), "untracked")

    async def test_only_untracked_is_gated_on_the_residual(self) -> None:
        """The three instantaneous verdicts need no hold and are not withheld."""
        for diagnostics, expected in (
            (MEASURED_UNREACHABLE, "unreachable"),
            (MEASURED_SINGULAR, "singular"),
            (MEASURED_LIMITED, "limited"),
            ({**MEASURED_UNTRACKED, "position_error": 0.001, "orientation_error": 0.0}, "tracked"),
        ):
            self.assertEqual(_classify({**diagnostics, "residual_trend": "unknown"}), expected)

    async def test_an_unmeasured_envelope_cannot_report_out_of_reach(self) -> None:
        """Without an envelope the verdict falls through instead of guessing."""
        self.assertEqual(_classify({**MEASURED_UNREACHABLE, "envelope": None}), "untracked")
        # A reach test that refused to answer is not an answer of outside, which
        # is the state a repositioned arm leaves its stale envelope in.
        suppressed = {**MEASURED_UNREACHABLE, "envelope": {"inside": None, "reason": "the arm base has moved"}}
        self.assertEqual(_classify(suppressed), "untracked")

    async def test_an_unreadable_jacobian_cannot_report_singular(self) -> None:
        """A manipulability that could not be measured is not a measurement of zero."""
        self.assertEqual(_classify({**MEASURED_SINGULAR, "min_singular_value": float("nan")}), "limited")

    async def test_the_live_trend_window_honours_the_runtime_floor(self) -> None:
        """The window the panel reads a residual over is long enough to read one."""
        # Below this many frames the runtime refuses to report a direction, so a
        # shorter live window would make `untracked` unreachable in the panel.
        span = _EVALUATION_STRIDE * (_TREND_WINDOW_SAMPLES - 1)
        self.assertGreaterEqual(
            span,
            _MIN_TREND_HOLD_STEPS,
            f"The live window spans {span} frames against the runtime's {_MIN_TREND_HOLD_STEPS}-frame floor",
        )


class TestSolverFlagStaysEvidence(omni.kit.test.AsyncTestCase):
    """Pin the defect this display replaced: the solver flag is not a verdict."""

    async def test_the_solver_flag_changes_neither_the_verdict_nor_the_evidence(self) -> None:
        """Flipping the backend's own flag must not move anything on the label."""
        for diagnostics in (MEASURED_UNTRACKED, MEASURED_UNREACHABLE, MEASURED_SINGULAR, MEASURED_LIMITED):
            for flag in (True, False):
                flipped = {**diagnostics, "solver_reachable": flag}
                self.assertEqual(_classify(flipped), _classify(diagnostics))
                self.assertEqual(
                    format_arm_evidence(_classify(flipped), flipped),
                    format_arm_evidence(_classify(diagnostics), diagnostics),
                )

    async def test_the_solver_flag_stays_visible_as_labelled_evidence(self) -> None:
        """Demoted, not hidden: a reader can still see what the backend reported."""
        tooltip = format_arm_diagnostics(MEASURED_UNTRACKED)
        self.assertIn("solver_reachable", tooltip)
        self.assertIn("evidence and not a verdict", tooltip)
        # Naming what the flag actually measures is what stops the next reader
        # from promoting it again.
        self.assertIn("command validity", tooltip)


class TestArmEvidenceLines(omni.kit.test.AsyncTestCase):
    """Characterize the one-line evidence that makes a verdict actionable."""

    async def test_out_of_reach_names_the_distance_against_the_bound_it_failed(self) -> None:
        """A user has to be able to move the target, not just be told it is wrong."""
        evidence = format_arm_evidence("unreachable", MEASURED_UNREACHABLE)
        self.assertIn("1.136", evidence)
        self.assertIn("0.748", evidence)
        self.assertIn("beyond the measured reach", evidence)
        self.assertIn("move the target", evidence)

    async def test_singular_names_the_measured_value_against_its_floor(self) -> None:
        """The number and the threshold, so the margin is visible."""
        evidence = format_arm_evidence("singular", MEASURED_SINGULAR)
        self.assertIn("0.00000", evidence)
        self.assertIn("0.00100", evidence)

    async def test_a_joint_limit_names_the_joint_and_the_bound_it_hit(self) -> None:
        """Which joint ran out of travel is the whole content of the verdict."""
        evidence = format_arm_evidence("limited", MEASURED_LIMITED)
        self.assertIn("wrist_1_joint", evidence)
        self.assertIn("-6.283", evidence)

    async def test_joint_limit_evidence_uses_the_nearest_bound_for_either_sign(self) -> None:
        """Joint ranges need not straddle zero; position sign does not identify the pinned bound."""
        for position, lower, upper, bound in ((1.001, 1.0, 3.0, 1.0), (-1.001, -3.0, -1.0, -1.0)):
            with self.subTest(position=position):
                evidence = format_arm_evidence(
                    "limited",
                    {"joints_at_limit": [{"joint": "elbow", "position": position, "lower": lower, "upper": upper}]},
                )
                self.assertIn(f"against its {bound:.3f} limit", evidence)

    async def test_not_arriving_names_the_residual_and_the_hold_it_was_read_over(self) -> None:
        """A trend read over one window is reported with that window."""
        evidence = format_arm_evidence("untracked", MEASURED_UNTRACKED)
        self.assertIn("0.333", evidence)
        self.assertIn("plateaued", evidence)
        self.assertIn("48 frames", evidence)
        # A plateaued residual will not improve with waiting, so the action named
        # is the frame rather than more patience.
        self.assertIn("rotation offset", evidence)

    async def test_a_verdict_reached_without_a_reach_test_says_so(self) -> None:
        """Any verdict is incomplete while `unreachable` cannot be reported at all."""
        blind = {**MEASURED_UNTRACKED, "envelope": {"inside": None, "reason": "not measured"}}
        self.assertIn("reach test unavailable", format_arm_evidence("untracked", blind))
        self.assertNotIn("reach test unavailable", format_arm_evidence("untracked", MEASURED_UNTRACKED))

    async def test_unknown_says_what_it_is_waiting_for(self) -> None:
        """A refusal has to name the action that turns it into a verdict."""
        moving = {**MEASURED_UNTRACKED, "unknown_reason": "tool 0.335 m from a moving target; hold the target still"}
        self.assertIn("hold the target still", format_arm_evidence(ARM_STATUS_UNKNOWN, moving))


class TestVerdictLatch(omni.kit.test.AsyncTestCase):
    """Characterize the throttle and the latch that keep the label readable."""

    def _diagnostics(self) -> LiveArmDiagnostics:
        """Build a sampler bound to a sentinel context so `sample` runs."""
        diagnostics = LiveArmDiagnostics(RobotIKController(), "right")
        diagnostics._context = {"active_sides": ("right",)}  # noqa: SLF001
        return diagnostics

    async def test_evaluation_is_throttled_to_the_stride(self) -> None:
        """A per-frame call must not cost a per-frame measurement."""
        diagnostics = self._diagnostics()
        reading = ArmStatusReading("tracked", "on target")
        with patch.object(LiveArmDiagnostics, "_evaluate", return_value=reading) as evaluate:
            for _frame in range(_EVALUATION_STRIDE * 3):
                diagnostics.sample((0.3, 0.0, 0.3), (0.0, 0.0, 0.0, 1.0))
        self.assertEqual(evaluate.call_count, 3)

    async def test_a_new_verdict_needs_several_evaluations_to_agree(self) -> None:
        """A solver crossing a tolerance repeatedly must not flicker the label."""
        diagnostics = self._diagnostics()
        readings = [ArmStatusReading("untracked", "short")] * (_VERDICT_AGREEMENT_SAMPLES - 1)
        with patch.object(LiveArmDiagnostics, "_evaluate", side_effect=readings) as evaluate:
            for _frame in range(_EVALUATION_STRIDE * (_VERDICT_AGREEMENT_SAMPLES - 1)):
                shown = diagnostics.sample((0.3, 0.0, 0.3), (0.0, 0.0, 0.0, 1.0))
        self.assertEqual(evaluate.call_count, _VERDICT_AGREEMENT_SAMPLES - 1)
        self.assertEqual(shown.status, ARM_STATUS_UNKNOWN, "A verdict short of agreement was displayed")

        with patch.object(LiveArmDiagnostics, "_evaluate", return_value=ArmStatusReading("untracked", "short")):
            for _frame in range(_EVALUATION_STRIDE):
                shown = diagnostics.sample((0.3, 0.0, 0.3), (0.0, 0.0, 0.0, 1.0))
        self.assertEqual(shown.status, "untracked")

    async def test_an_alternating_verdict_never_commits(self) -> None:
        """Two verdicts trading places leave the latch where it was."""
        diagnostics = self._diagnostics()
        alternating = [
            ArmStatusReading("untracked" if index % 2 else "limited", "")
            for index in range(_VERDICT_AGREEMENT_SAMPLES * 4)
        ]
        with patch.object(LiveArmDiagnostics, "_evaluate", side_effect=alternating):
            for _frame in range(_EVALUATION_STRIDE * len(alternating)):
                shown = diagnostics.sample((0.3, 0.0, 0.3), (0.0, 0.0, 0.0, 1.0))
        self.assertEqual(shown.status, ARM_STATUS_UNKNOWN)

    async def test_dropping_the_target_forgets_the_window(self) -> None:
        """A released controller must not leave a stale verdict on screen."""
        diagnostics = self._diagnostics()
        with patch.object(LiveArmDiagnostics, "_evaluate", return_value=ArmStatusReading("tracked", "on target")):
            for _frame in range(_EVALUATION_STRIDE * _VERDICT_AGREEMENT_SAMPLES):
                diagnostics.sample((0.3, 0.0, 0.3), (0.0, 0.0, 0.0, 1.0))
        self.assertEqual(diagnostics.sample(None, None).status, ARM_STATUS_UNKNOWN)

    async def test_rotating_a_target_in_place_is_not_a_held_tracking_failure(self) -> None:
        """Only a settled pose can support the stalled-target classification."""
        diagnostics = self._diagnostics()
        module = "isaacsim.replicator.teleop.arm_tracking"
        frames = _EVALUATION_STRIDE * (_TREND_WINDOW_SAMPLES + _VERDICT_AGREEMENT_SAMPLES)
        with (
            patch.object(
                LiveArmDiagnostics, "_read_end_effector_pose", return_value=(np.zeros(3), np.asarray([1, 0, 0, 0]))
            ),
            patch.object(LiveArmDiagnostics, "_ensure_envelope"),
            patch(f"{module}.measure_arm_manipulability", return_value={"right": 1.0}),
            patch(f"{module}._read_joints_at_limit", return_value=[]),
            patch(f"{module}._test_target_against_envelope", return_value={"inside": True}),
            patch(f"{module}._read_self_collisions_enabled", return_value=False),
        ):
            for frame in range(frames):
                # q and -q describe the same held orientation.
                sign = -1.0 if (frame // _EVALUATION_STRIDE) % 2 else 1.0
                reading = diagnostics.sample((0.3, 0.0, 0.0), (0.0, 0.0, 0.0, sign))
            self.assertEqual(reading.status, "untracked")
            diagnostics.reset()
            for frame in range(frames):
                half_angle = frame * 0.01
                reading = diagnostics.sample((0.3, 0.0, 0.0), (0.0, 0.0, math.sin(half_angle), math.cos(half_angle)))
            self.assertEqual(reading.status, ARM_STATUS_UNKNOWN)
            self.assertFalse(reading.diagnostics["target_held"])

    async def test_position_error_is_measured_against_the_offset_target(self) -> None:
        """Compare the link with the target the solver chases, including its position offset."""
        diagnostics = self._diagnostics()
        diagnostics._controller.set_target_position_offset("right", (0.1, 0.0, 0.0))  # noqa: SLF001
        # A quarter turn about Z carries the local X offset onto world Y.
        half = math.sqrt(0.5)
        module = "isaacsim.replicator.teleop.arm_tracking"
        with (
            patch.object(
                LiveArmDiagnostics,
                "_read_end_effector_pose",
                return_value=(np.asarray([0.3, 0.1, 0.0]), np.asarray([half, 0.0, 0.0, half])),
            ),
            patch.object(LiveArmDiagnostics, "_ensure_envelope"),
            patch(f"{module}.measure_arm_manipulability", return_value={"right": 1.0}),
            patch(f"{module}._read_joints_at_limit", return_value=[]),
            patch(f"{module}._test_target_against_envelope", return_value={"inside": True}),
            patch(f"{module}._read_self_collisions_enabled", return_value=False),
        ):
            reading = diagnostics._evaluate((0.3, 0.0, 0.0), (0.0, 0.0, half, half))  # noqa: SLF001
        self.assertAlmostEqual(reading.diagnostics["position_error"], 0.0, places=6)

    async def test_missing_target_does_not_recommit_unknown_every_frame(self) -> None:
        """Keep the display revision stable while no input target is available."""
        diagnostics = self._diagnostics()
        revision = diagnostics.revision
        for _frame in range(_EVALUATION_STRIDE * 2):
            diagnostics.sample(None, None)
        self.assertEqual(diagnostics.revision, revision)

    async def test_suspend_retains_workspace_for_compatible_attachment(self) -> None:
        """Reuse a workspace measurement after Stop and Play on the same arm."""
        diagnostics = LiveArmDiagnostics(RobotIKController(), "right")
        validation = IKValidationResult(
            valid=True,
            message="ready",
            articulation_path="/World/Robot",
            arm_dof_names=["joint"],
            arm_dof_indices=[0],
        )
        robot = MagicMock()
        robot.get_link_indices.return_value.numpy.return_value.item.return_value = 0
        robot.link_paths = [["/World/Robot/tool"]]

        def set_limits(lower: float, upper: float) -> None:
            bounds = []
            for value in (lower, upper):
                bound = MagicMock()
                bound.numpy.return_value = np.array([value])
                bounds.append(bound)
            robot.get_dof_limits.return_value = tuple(bounds)

        set_limits(-1.0, 1.0)
        workspace = {"reach_min": 0.1, "reach_max": 1.0}
        stage = MagicMock()
        stage.GetRootLayer.return_value.identifier = "anon:test-stage"
        with (
            patch("isaacsim.replicator.teleop.arm_tracking.stage_utils.get_current_stage", return_value=stage),
            patch("isaacsim.replicator.teleop.arm_tracking.Articulation", return_value=robot),
            patch("isaacsim.replicator.teleop.arm_tracking.RigidPrim"),
        ):
            self.assertTrue(diagnostics.attach(validation, "tool", (0.0, 0.0, 0.0)))
            diagnostics._workspace_cache = workspace  # noqa: SLF001
            diagnostics._workspace_cache_key = diagnostics._attachment_workspace_key  # noqa: SLF001
            diagnostics.suspend()
            self.assertTrue(diagnostics.attach(validation, "tool", (0.0, 0.0, 0.0)))
            self.assertIs(diagnostics.envelope, workspace)
            # An edited joint limit changes the reachable set, so the cached envelope is discarded.
            diagnostics.suspend()
            set_limits(-1.0, 2.0)
            self.assertTrue(diagnostics.attach(validation, "tool", (0.0, 0.0, 0.0)))
            self.assertIsNone(diagnostics.envelope)

    async def test_an_unattached_arm_is_never_classified(self) -> None:
        """Before Play there is no simulation to read, and no verdict to show."""
        diagnostics = LiveArmDiagnostics(RobotIKController(), "right")
        self.assertFalse(diagnostics.is_attached)
        self.assertIsNone(diagnostics.envelope)
        self.assertEqual(diagnostics.sample((0.3, 0.0, 0.3), None).status, ARM_STATUS_UNKNOWN)
        self.assertFalse(diagnostics.attach(IKValidationResult(valid=False, message="Set prim path first."), "", ()))


class TestVerdictRowContract(omni.kit.test.AsyncTestCase):
    """Characterize the widget that renders an ordered runtime constant."""

    async def test_a_runtime_name_with_no_style_fails_at_construction(self) -> None:
        """Extending a runtime constant has to fail loudly, not render blank."""
        with self.assertRaises(ValueError) as caught:
            VerdictRow(("tracked", "brand_new_verdict"), {"tracked": VerdictStyle("Tracking", 0)}, label="Arm:")
        self.assertIn("brand_new_verdict", str(caught.exception))

    async def test_a_verdict_outside_the_order_is_refused(self) -> None:
        """A name the row was not built for is an error rather than a blank label."""
        row = VerdictRow(LIVE_ARM_STATUSES, _ARM_VERDICT_STYLES, label="Arm:")
        with self.assertRaises(KeyError):
            row.show("not_a_verdict", "")


class TestFixedBaseCaveat(omni.kit.test.AsyncTestCase):
    """Characterize how the panel reports a check it has not been able to run."""

    async def test_an_unobservable_base_type_is_named_rather_than_implied(self) -> None:
        """A mobile manipulator validates cleanly while stopped and fails on Play."""
        stopped = IKValidationResult(valid=True, message="EE: wrist_3_link, DOFs: 6/6", is_fixed_base=None)
        self.assertIn("Play", _base_type_caveat(stopped))

    async def test_a_known_base_type_adds_nothing(self) -> None:
        """Once the layout is observable there is no pending check to mention."""
        playing = IKValidationResult(valid=True, message="EE: wrist_3_link, DOFs: 6/6", is_fixed_base=True)
        self.assertEqual(_base_type_caveat(playing), "")


class TestIKPanelVerdictWiring(MenuUITestCase):
    """Confirm the live window samples diagnostics only while they are displayed."""

    async def test_solver_tuning_rows_follow_effective_capabilities(self) -> None:
        """Only effective tuning appears, and stored values survive profile collection."""
        window = None
        with tempfile.TemporaryDirectory(prefix="teleop_ik_tuning_") as directory:
            try:
                await self.menu_click_with_retry(MENU_PATH, window_name=WINDOW_TITLE)
                window = ui.Workspace.get_window(WINDOW_TITLE)
                self.assertIsNotNone(window)
                window._last_profile_path = os.path.join(directory, "last_profile.yaml")
                await self.wait_n_frames(5)
                panel = window._ik_panel
                controller = panel._ik
                self.assertTrue(controller.set_solver_type("left", IKSolverType.POSITION_BASED)[0])
                controller.set_ik_method("left", IKMethod.SVD)
                panel._sync_side_controls("left")
                self.assertFalse(panel._get_field("left", "damping_row").visible)
                self.assertTrue(panel._get_field("left", "scale_row").visible)
                controller.set_ik_method("left", IKMethod.DAMPED_LEAST_SQUARES)
                panel._sync_side_controls("left")
                self.assertTrue(panel._get_field("left", "damping_row").visible)
                panel._get_field("left", "scale").model.set_value(0.25)
                panel._get_field("left", "damping").model.set_value(0.15)
                self.assertAlmostEqual(controller.get_scale("left"), 0.25)
                self.assertAlmostEqual(controller.get_damping("left"), 0.15)
                panel._apply_config_to_side(
                    "left", {"target_smoothing_time": 1.5, "max_joint_speed": 30.0, "pink_response_rate": 1500.0}
                )
                self.assertAlmostEqual(panel._get_field("left", "max_joint_speed").model.as_float, 30.0)
                self.assertGreater(panel._get_field("left", "target_smoothing_time").model.as_float, 1.0)
                self.assertGreater(panel._get_field("left", "pink_response_rate").model.as_float, 1000.0)
                panel._get_field("left", "target_smoothing_time").model.set_value(0.12)
                panel._get_field("left", "max_joint_speed").model.set_value(0.7)
                self.assertAlmostEqual(controller.get_target_smoothing_time("left"), 0.12)
                self.assertAlmostEqual(controller.get_max_joint_speed("left"), 0.7)
                profile = panel.collect_profile()
                self.assertAlmostEqual(profile.left.settings["target_smoothing_time"], 0.12)
                self.assertAlmostEqual(profile.left.settings["max_joint_speed"], 0.7)
                self.assertNotIn("vr_target_filter", profile.left.settings)
                self.assertNotIn("max_joint_step", profile.left.settings)
                self.assertAlmostEqual(profile.left.settings["scale"], 0.25)
                self.assertAlmostEqual(profile.left.settings["damping"], 0.15)
                self.assertTrue(controller.set_solver_type("left", IKSolverType.VELOCITY_BASED)[0])
                panel._sync_side_controls("left")
                self.assertFalse(panel._get_field("left", "scale_row").visible)
                self.assertTrue(controller.set_solver_type("left", IKSolverType.LEVENBERG_MARQUARDT)[0])
                panel._sync_side_controls("left")
                self.assertTrue(panel._get_field("left", "scale_row").visible)
                self.assertTrue(panel._get_field("left", "damping_row").visible)
            finally:
                if window is not None:
                    window.destroy()

    async def test_the_panel_observes_app_frames_only_while_an_arm_is_driven(self) -> None:
        """An idle panel must not pay for a per-frame observer."""
        window = None
        with tempfile.TemporaryDirectory(prefix="teleop_ui_verdict_") as tmp_dir:
            try:
                await self.menu_click_with_retry(MENU_PATH, window_name=WINDOW_TITLE)
                window = ui.Workspace.get_window(WINDOW_TITLE)
                self.assertIsNotNone(window)
                window._last_profile_path = os.path.join(tmp_dir, "last_profile.yaml")
                await self.wait_n_frames(5)

                panel: IKPanel = window._ik_panel
                window._select_view("controllers")
                self.assertIsNone(panel._update_sub)  # noqa: SLF001
                panel._on_panel_collapsed(False)  # noqa: SLF001
                with patch.object(RobotIKController, "is_running", return_value=True):
                    panel._is_playing = True  # noqa: SLF001
                    panel._sync_update_subscription()  # noqa: SLF001
                    self.assertIsNotNone(panel._update_sub)  # noqa: SLF001
                    diagnostics = panel._diagnostics["right"]
                    diagnostics._window.append(((0.0, 0.0, 0.0), 0.1))
                    window._select_view("session")
                    self.assertIsNone(panel._update_sub)
                    self.assertEqual(len(diagnostics._window), 0)
                    window._select_view("controllers")
                    self.assertIsNotNone(panel._update_sub)
                    panel._on_panel_collapsed(True)  # noqa: SLF001
                    self.assertIsNone(panel._update_sub)
                    panel._on_panel_collapsed(False)  # noqa: SLF001
                    self.assertIsNotNone(panel._update_sub)
                panel._is_playing = False  # noqa: SLF001
                panel._sync_update_subscription()  # noqa: SLF001
                self.assertIsNone(panel._update_sub)  # noqa: SLF001
            finally:
                if window is not None:
                    window._last_profile_path = os.path.join(tmp_dir, "last_profile.yaml")
                    window.destroy()


def _classification_arguments(diagnostics: dict[str, Any]) -> dict[str, Any]:
    """Pull the classifier's arguments out of an evidence mapping."""
    return {
        "tracked": (
            diagnostics["position_error"] <= diagnostics["position_tolerance"]
            and diagnostics["orientation_error"] <= diagnostics["orientation_tolerance"]
        ),
        "envelope_check": diagnostics["envelope"],
        "min_singular_value": diagnostics["min_singular_value"],
        "singular_value_floor": diagnostics["singular_value_floor"],
        "joints_at_limit": diagnostics["joints_at_limit"],
    }


def _classify(diagnostics: dict[str, Any]) -> str:
    """Classify one measured evidence mapping the way the panel does."""
    return classify_live_arm(**_classification_arguments(diagnostics), residual_trend=diagnostics["residual_trend"])
