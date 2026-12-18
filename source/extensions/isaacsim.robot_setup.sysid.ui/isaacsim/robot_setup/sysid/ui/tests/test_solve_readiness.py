# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Pure-state coverage for the readiness check on the Solve step."""

import omni.kit.test
from isaacsim.robot_setup.sysid.ui.check_suggestions import CheckSuggestion
from isaacsim.robot_setup.sysid.ui.solve_readiness import (
    FindingKind,
    ReadinessFinding,
    ReadinessReport,
    ReadinessState,
    ReadinessViewState,
    WorkflowStep,
    distinct_findings,
    findings_for_solve,
    format_finding_detail,
)


def _finding(key: str, kind: FindingKind) -> ReadinessFinding:
    return ReadinessFinding(key, kind, key.replace("_", " ").title(), f"{key} detail")


class ReadinessStateTests(omni.kit.test.AsyncTestCase):
    async def setUp(self) -> None:
        self.state = ReadinessState()

    async def test_unchecked_and_checking_states_are_explicit(self) -> None:
        self.assertEqual(self.state.view_state, ReadinessViewState.UNCHECKED)
        self.assertFalse(self.state.is_ready)

        self.state.set_checking(True)
        self.assertEqual(self.state.view_state, ReadinessViewState.CHECKING)
        self.assertFalse(self.state.is_ready)
        self.assertEqual(self.state.headline, "Checking the setup...")

    async def test_a_check_without_findings_is_ready(self) -> None:
        """Nothing to report is a result, not the absence of a check."""
        self.state.set_report(ReadinessReport(summary="2 training and 1 validation segments."))

        self.assertTrue(self.state.checked)
        self.assertEqual(self.state.view_state, ReadinessViewState.READY)
        self.assertEqual(self.state.headline, "The setup passed the check. 2 training and 1 validation segments.")

    async def test_blocking_findings_come_first_and_block(self) -> None:
        self.state.set_report(
            ReadinessReport(
                (
                    _finding("warning_a", FindingKind.ACTIONABLE_WARNING),
                    _finding("error_a", FindingKind.BLOCKING_ERROR),
                    _finding("warning_b", FindingKind.ACTIONABLE_WARNING),
                    _finding("error_b", FindingKind.BLOCKING_ERROR),
                )
            )
        )

        self.assertEqual(
            [finding.key for finding in self.state.findings],
            ["error_a", "error_b", "warning_a", "warning_b"],
        )
        self.assertEqual(self.state.view_state, ReadinessViewState.BLOCKED)
        self.assertFalse(self.state.is_ready)
        self.assertEqual(self.state.headline, "2 blocking findings must be resolved before solving.")

    async def test_warnings_alone_do_not_block(self) -> None:
        self.state.set_report(ReadinessReport((_finding("warning", FindingKind.ACTIONABLE_WARNING),)))

        self.assertEqual(self.state.view_state, ReadinessViewState.READY)
        self.assertTrue(self.state.is_ready)
        self.assertEqual(self.state.headline, "The setup passed the check with 1 warning.")

    async def test_a_running_check_names_its_stage(self) -> None:
        self.state.set_checking(True, "preflight")
        self.assertEqual(self.state.headline, "Checking the setup: preflight...")
        self.state.set_checking(True, "data and identifiability")
        self.assertEqual(self.state.headline, "Checking the setup: data and identifiability...")

        # The stage belongs to the check that ran it.
        self.state.set_checking(False, "preflight")
        self.state.set_checking(True)
        self.assertEqual(self.state.headline, "Checking the setup...")
        self.state.set_checking(True, "preflight")
        self.state.set_report(ReadinessReport())
        self.state.set_checking(True)
        self.assertEqual(self.state.headline, "Checking the setup...")

    async def test_a_finished_check_ends_the_checking_state(self) -> None:
        self.state.set_checking(True)
        self.state.set_report(ReadinessReport())

        self.assertEqual(self.state.view_state, ReadinessViewState.READY)

    async def test_clearing_forgets_the_check_and_says_why(self) -> None:
        self.state.set_report(ReadinessReport((_finding("error", FindingKind.BLOCKING_ERROR),), "summary"))

        self.state.clear("The setup changed.")

        self.assertFalse(self.state.checked)
        self.assertEqual(self.state.findings, ())
        self.assertEqual(self.state.view_state, ReadinessViewState.UNCHECKED)
        self.assertEqual(self.state.headline, "The setup changed.")

        self.state.clear()
        self.assertEqual(self.state.headline, "The setup has not been checked.")


class ReadinessFindingRoutingTests(omni.kit.test.AsyncTestCase):
    async def test_repeated_findings_are_kept_once(self) -> None:
        repeated = [
            ReadinessFinding(f"error_{index}", FindingKind.BLOCKING_ERROR, "Preflight", "Same text.")
            for index in range(3)
        ]
        warning = _finding("warning", FindingKind.ACTIONABLE_WARNING)

        kept = distinct_findings((*repeated, warning))

        self.assertEqual([finding.key for finding in kept], ["error_0", "warning"])

    async def test_solve_lists_blockers_its_own_warnings_and_fixes(self) -> None:
        """A warning an earlier step already showed is not repeated unless it can be fixed here."""
        fix = CheckSuggestion("feedforward", "Feedforward", "detail", "Apply", "gravity")
        findings = (
            ReadinessFinding("robot_error", FindingKind.BLOCKING_ERROR, "Robot", "d", step=WorkflowStep.ROBOT),
            ReadinessFinding("robot_warning", FindingKind.ACTIONABLE_WARNING, "Robot", "d", step=WorkflowStep.ROBOT),
            ReadinessFinding(
                "data_warning", FindingKind.ACTIONABLE_WARNING, "Data", "d", step=WorkflowStep.MOTION_DATA
            ),
            ReadinessFinding(
                "robot_fix", FindingKind.ACTIONABLE_WARNING, "Feedforward", "d", fix, step=WorkflowStep.ROBOT
            ),
            ReadinessFinding("solve_warning", FindingKind.ACTIONABLE_WARNING, "Solver", "d"),
        )

        listed = findings_for_solve(findings)

        self.assertEqual([finding.key for finding in listed], ["robot_error", "robot_fix", "solve_warning"])

    async def test_long_parameter_lists_become_a_grouped_report(self) -> None:
        detail = "Not identifiable: Joint - Friction, Mass (link_1), Mass (link_2), Inertia (link_1)"

        self.assertEqual(
            format_finding_detail(detail).splitlines(),
            [
                "Summary",
                "Not identifiable.",
                "",
                "Affected parameters (4)",
                "",
                "Joint parameters",
                "- Friction",
                "",
                "Link parameters",
                "- Mass",
                "  link_1, link_2",
                "- Inertia",
                "  link_1",
            ],
        )
        # Short details are shown as written.
        self.assertEqual(format_finding_detail(" Robot prim path is required. "), "Robot prim path is required.")
        self.assertEqual(format_finding_detail("Unsupported: a, b"), "Unsupported: a, b")
