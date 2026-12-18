# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Tests for the results page state and selection behavior."""

from types import SimpleNamespace

import omni.kit.app
import omni.kit.test
import omni.ui as ui

from ..design_tokens import BG_FIELD, PAGE_INSET, SPACE_INLINE, TEXT_MUTED, TEXT_SECONDARY, WINDOW_WIDTH
from ..results_page import (
    _VERDICT_COLORS,
    ParameterResult,
    ResultsOutcome,
    ResultsPage,
    ResultsPageState,
    ValidationEvidence,
    confidence_text,
    format_joint_error,
    joint_toggle_rows,
    toggle_row_width,
    toggle_width,
)
from ..results_validation import Channel, JointError, Verdict, build_validation_segments
from .test_results_validation import _validation_result


def _parameters() -> tuple[ParameterResult, ...]:
    return (
        ParameterResult("Stiffness", "1.0", "1.2", "+0.2", "High"),
        ParameterResult("Damping", "0.4", "0.3", "-0.1", "Medium"),
    )


class TestResultsPageState(omni.kit.test.AsyncTestCase):
    async def test_supported_outcomes_are_exact(self) -> None:
        self.assertEqual(
            tuple(ResultsOutcome),
            (
                ResultsOutcome.NO_RUN,
                ResultsOutcome.COMPLETE,
                ResultsOutcome.CANCELLED,
                ResultsOutcome.FAILED,
            ),
        )

    async def test_no_run_is_the_default_empty_state(self) -> None:
        state = ResultsPageState()

        self.assertEqual(state.outcome, ResultsOutcome.NO_RUN)
        self.assertIsNone(state.final_cost)
        self.assertEqual(tuple(state.validation_evidence), ())
        self.assertIsNone(state.selected())

    async def test_supplied_result_content_is_preserved(self) -> None:
        evidence = (ValidationEvidence("Validation", "Supplied evidence"),)
        state = ResultsPageState(
            outcome=ResultsOutcome.COMPLETE,
            final_cost="0.125",
            validation_evidence=evidence,
            parameters=_parameters(),
        )

        self.assertEqual(state.final_cost, "0.125")
        self.assertEqual(tuple(state.validation_evidence), evidence)
        self.assertEqual(state.selected(), _parameters()[0])

    async def test_selection_is_clamped_when_state_is_replaced(self) -> None:
        state = ResultsPageState(parameters=_parameters(), selected_parameter=8)

        self.assertEqual(state.selected(), _parameters()[1])
        self.assertEqual(state.selected_parameter, 1)


class TestResultsPageSelection(omni.kit.test.AsyncTestCase):
    async def test_selection_updates_state(self) -> None:
        state = ResultsPageState(parameters=_parameters())
        page = ResultsPage(state)

        page.select_parameter(1)

        self.assertEqual(state.selected_parameter, 1)

    async def test_selection_rejects_out_of_range_index(self) -> None:
        page = ResultsPage(ResultsPageState(parameters=_parameters()))

        with self.assertRaises(IndexError):
            page.select_parameter(2)

    async def test_validation_selection_stays_in_range_and_never_hides_every_joint(self) -> None:
        segments = build_validation_segments(_validation_result(), ["shoulder", "elbow"])
        state = ResultsPageState(validation=segments, selected_segment=7)
        self.assertEqual(state.segment().name, "holdout")
        self.assertIs(state.channel(), Channel.POSITION)
        page = ResultsPage(state)
        page.select_channel(Channel.VELOCITY)
        self.assertIs(state.channel(), Channel.VELOCITY)
        page.toggle_joint(0)
        self.assertEqual(state.charted_joints(), [1])
        page.toggle_joint(1)
        self.assertEqual(state.charted_joints(), [0, 1])
        with self.assertRaises(IndexError):
            page.select_segment(3)
        self.assertIsNone(ResultsPageState().segment())

    async def test_joint_error_cell_shows_before_after_and_change(self) -> None:
        self.assertEqual(format_joint_error(JointError(untuned=2.0, tuned=1.0)), "2 -> 1  (-50%)")
        self.assertEqual(format_joint_error(JointError(untuned=None, tuned=0.125)), "0.125")
        self.assertEqual(format_joint_error(None), "-")

    async def test_a_diverged_error_is_named_not_shown_as_a_number(self) -> None:
        self.assertEqual(format_joint_error(JointError(untuned=2.0, tuned=float("nan"))), "2 -> diverged")
        self.assertEqual(format_joint_error(JointError(untuned=float("inf"), tuned=1.0)), "diverged -> 1")


class ConfidenceTextTests(omni.kit.test.AsyncTestCase):
    async def test_a_solver_verdict_reads_as_a_value(self) -> None:
        self.assertEqual(confidence_text("unknown"), "Unknown")
        self.assertEqual(confidence_text("weakly_constrained"), "Weakly constrained")
        self.assertEqual(confidence_text("bound limited; at noise floor"), "Bound limited; at noise floor")

    async def test_the_verdict_keeps_its_meaning(self) -> None:
        """Only the presentation changes: an unknown confidence is never shown as anything else."""
        self.assertEqual(confidence_text("Not estimated"), "Not estimated")
        self.assertEqual(confidence_text(""), "Unknown")
        for verdict in ("unknown", "well constrained", "weakly constrained", "bound limited"):
            self.assertEqual(confidence_text(verdict).lower(), verdict)


def _texts(widget: ui.Widget, kind: type) -> list[str]:
    """Return the text of every widget of one kind under ``widget``, depth first."""
    texts = []
    for child in ui.Inspector.get_children(widget):
        if isinstance(child, kind):
            texts.append(child.text)
        texts.extend(_texts(child, kind))
    return texts


class ResultsPageWordingTests(omni.kit.test.AsyncTestCase):
    async def setUp(self) -> None:
        self._window = ui.Window("sysid_results_wording_test", width=900, height=600)

    async def tearDown(self) -> None:
        self._window.destroy()
        self._window = None

    async def _build(self, state: ResultsPageState) -> tuple[list[str], list[str]]:
        with self._window.frame:
            ResultsPage(state, on_export=lambda: None, on_export_run_spec=lambda: None).build()
        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()
        return _texts(self._window.frame, ui.Label), _texts(self._window.frame, ui.Button)

    async def test_value_labels_use_the_windows_title_case(self) -> None:
        state = ResultsPageState(
            outcome=ResultsOutcome.COMPLETE,
            final_cost="0.125",
            parameters=(ParameterResult("Friction scale (joint 1)", "1", "0.4", "-0.6", "unknown"),),
        )

        labels, buttons = await self._build(state)

        for label in ("Status", "Final Cost", "Initial Value", "Final Value", "Delta", "Confidence"):
            self.assertIn(label, labels)
        for label in ("Final cost", "Initial value", "Final value", "unknown"):
            self.assertNotIn(label, labels)
        # The backend's lowercase verdict is shown as a value, and still says the confidence is unknown.
        self.assertIn("Unknown", labels)
        self.assertEqual(buttons[-2:], ["Export Run Spec", "Export Report"])

    async def test_the_outcome_heading_is_not_repeated_as_a_row_label(self) -> None:
        labels, _buttons = await self._build(ResultsPageState(outcome=ResultsOutcome.CANCELLED))

        self.assertEqual(labels.count("Outcome"), 1)
        self.assertEqual(labels[labels.index("Outcome") + 1 :][:2], ["Status", "Cancelled"])


class ResultsPageColorTests(omni.kit.test.AsyncTestCase):
    async def test_design_tokens_stand_for_the_colors_they_replaced(self) -> None:
        """Results takes its table header and neutral verdict colors from the tokens, unchanged."""
        self.assertEqual(int(BG_FIELD), 0xFF202020)
        self.assertEqual(int(TEXT_MUTED), 0xFF8F8F8F)
        self.assertEqual(int(TEXT_SECONDARY), 0xFFC6C6C6)
        self.assertEqual(int(_VERDICT_COLORS[Verdict.UNCHANGED]), 0xFFC6C6C6)
        self.assertEqual(int(_VERDICT_COLORS[Verdict.NO_BASELINE]), 0xFFC6C6C6)


class JointToggleRowTests(omni.kit.test.AsyncTestCase):
    async def test_joint_toggles_wrap_instead_of_running_off_the_page(self) -> None:
        available = 944.0
        used = 217.0

        # The tutorial robot's seven joints stay on the row of the signal buttons.
        franka = [f"panda_joint{index}" for index in range(1, 8)]
        self.assertEqual(joint_toggle_rows(franka, used, available), [list(range(7))])

        joints = [f"left_arm_shoulder_joint_{index}" for index in range(14)]
        rows = joint_toggle_rows(joints, used, available)
        self.assertGreater(len(rows), 1)
        self.assertEqual([index for row in rows for index in row], list(range(14)))
        for row in rows:
            self.assertLessEqual(used + sum(toggle_width(joints[index]) + 8 for index in row), available)

        # A name wider than the row still gets a row of its own.
        self.assertEqual(joint_toggle_rows(["x" * 400, "y"], used, available), [[0], [1]])

    async def test_rows_fit_the_measured_width_and_the_default_width_until_it_is_known(self) -> None:
        default = WINDOW_WIDTH - 2 * PAGE_INSET - SPACE_INLINE
        # Before the first draw the page has no width, so the default window's is used.
        self.assertEqual(toggle_row_width(0.0), default)
        # At the default window size the measured page content gives the same row width.
        self.assertEqual(toggle_row_width(WINDOW_WIDTH - 2 * PAGE_INSET), default)
        self.assertEqual(toggle_row_width(600.0), 600.0 - SPACE_INLINE)

        joints = [f"left_arm_shoulder_joint_{index}" for index in range(14)]
        used = 217.0
        narrow = joint_toggle_rows(joints, used, toggle_row_width(600.0))
        wide = joint_toggle_rows(joints, used, toggle_row_width(1800.0))
        self.assertGreater(len(narrow), len(joint_toggle_rows(joints, used, default)))
        self.assertLess(len(wide), len(joint_toggle_rows(joints, used, default)))
        for row in narrow:
            self.assertLessEqual(used + sum(toggle_width(joints[index]) + 8 for index in row), 600.0 - SPACE_INLINE)

    async def test_a_resize_rebuilds_the_chart_only_when_the_rows_change(self) -> None:
        joints = [f"left_arm_shoulder_joint_{index}" for index in range(14)]
        segment = SimpleNamespace(joints=joints, channels=(Channel.POSITION, Channel.VELOCITY))
        page = ResultsPage(ResultsPageState(validation=(segment,)))
        rebuilds: list[float] = []

        def rebuild() -> None:
            """Record the rebuild and take the row split the chart would be built with."""
            rebuilds.append(frame.computed_width)
            page._toggle_rows = page._joint_toggle_layout(segment)[1]

        frame = SimpleNamespace(computed_width=0.0, rebuild=rebuild)
        page._chart_frame = frame
        # The first build happens before the page has a width and uses the default window's.
        page._toggle_rows = page._joint_toggle_layout(segment)[1]
        default_rows = page._toggle_rows

        # The first layout reports the default width: the same rows, so nothing is rebuilt.
        frame.computed_width = float(WINDOW_WIDTH - 2 * PAGE_INSET)
        page._on_chart_resized()
        self.assertEqual(rebuilds, [])

        # Narrowing the window far enough to move a toggle to another row rebuilds the chart once.
        frame.computed_width = 600.0
        page._on_chart_resized()
        self.assertEqual(rebuilds, [600.0])
        self.assertGreater(len(page._toggle_rows), len(default_rows))

        # Further pixels of the same drag that keep the split do not rebuild it again.
        for width in (599.0, 598.0, 597.0):
            frame.computed_width = width
            page._on_chart_resized()
        self.assertEqual(rebuilds, [600.0])

        # Widening it again unwraps the rows.
        frame.computed_width = 1800.0
        page._on_chart_resized()
        self.assertEqual(rebuilds, [600.0, 1800.0])
        self.assertLess(len(page._toggle_rows), len(default_rows))
