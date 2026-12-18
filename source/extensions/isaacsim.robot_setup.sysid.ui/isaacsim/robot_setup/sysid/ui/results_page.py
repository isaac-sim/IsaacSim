# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Results step: identified parameters, held-out validation, and report export."""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from enum import Enum

import omni.ui as ui

from .design_tokens import (
    BG_FIELD,
    BUTTON_STYLE,
    CONTROL_HEIGHT,
    LABEL_WIDTH,
    PAGE_INSET,
    SPACE_INLINE,
    SPACE_XXS,
    TEXT_MUTED,
    TEXT_SECONDARY,
    WINDOW_WIDTH,
)
from .joint_chart import JointGraphWidget
from .results_validation import Channel, JointError, ValidationSegment, Verdict, joint_color
from .ui_components import section_header, semantic_gap, style_with_standard_tooltip, styled_label

_JOINT_COLUMN_WIDTH = 200
# Width a row of toggles may fill at the window's default size, used until the page has been laid out.
_TOGGLE_ROW_WIDTH = WINDOW_WIDTH - 2 * PAGE_INSET - SPACE_INLINE
# The banner, table-row, and verdict colors below have no design token of the same value.
_BANNER_BACKGROUND = 0xFF1F1F1F
_TABLE_ROW_BACKGROUNDS = (0xFF2A2A2A, 0xFF262626)
_VERDICT_COLORS = {
    Verdict.IMPROVED: 0xFF4DB876,
    Verdict.MIXED: 0xFF3FB8E8,
    Verdict.WORSE: 0xFF5A5AE0,
    Verdict.UNCHANGED: TEXT_SECONDARY,
    Verdict.NO_BASELINE: TEXT_SECONDARY,
}


def format_joint_error(error: JointError | None) -> str:
    """Format a joint's held-out error as "untuned -> tuned (change)".

    Args:
        error: Error before and after identification, or ``None`` when the channel has no data.

    Returns:
        Table cell text.
    """
    if error is None or error.tuned is None:
        return "-"

    def text(value: float) -> str:
        """Format an error value, showing a value that is not finite as "diverged"."""
        return f"{value:.4g}" if math.isfinite(value) else "diverged"

    if error.untuned is None:
        return text(error.tuned)
    change = error.change
    suffix = (
        ""
        if change is None or not math.isfinite(change) or not math.isfinite(error.untuned)
        else f"  ({change * 100.0:+.0f}%)"
    )
    return f"{text(error.untuned)} -> {text(error.tuned)}{suffix}"


def confidence_text(confidence: str) -> str:
    """Present a confidence verdict as a value, keeping its wording.

    Args:
        confidence: Verdict as the solver reports it, such as ``weakly_constrained``.

    Returns:
        The verdict as words with a leading capital, or "Unknown" when there is none.
    """
    text = " ".join(str(confidence).replace("_", " ").split())
    return text[:1].upper() + text[1:] if text else "Unknown"


class ResultsOutcome(str, Enum):
    """Supported terminal result outcomes."""

    NO_RUN = "No run"
    COMPLETE = "Complete"
    CANCELLED = "Cancelled"
    FAILED = "Failed"


@dataclass(frozen=True)
class ValidationEvidence:
    """One supplied validation label and value."""

    label: str
    value: str


@dataclass(frozen=True)
class ParameterResult:
    """Supplied before/after values and confidence for one parameter."""

    name: str
    initial_value: str
    final_value: str
    delta: str
    confidence: str


@dataclass
class ResultsPageState:
    """Render-ready state for the results page."""

    outcome: ResultsOutcome = ResultsOutcome.NO_RUN
    final_cost: str | None = None
    validation_evidence: Sequence[ValidationEvidence] = field(default_factory=tuple)
    parameters: Sequence[ParameterResult] = field(default_factory=tuple)
    selected_parameter: int = 0
    validation: Sequence[ValidationSegment] = field(default_factory=tuple)
    selected_segment: int = 0
    selected_channel: Channel | None = None
    hidden_joints: set[int] = field(default_factory=set)

    def selected(self) -> ParameterResult | None:
        """Return the selected parameter while keeping selection in range."""
        if not self.parameters:
            self.selected_parameter = 0
            return None
        self.selected_parameter = min(max(self.selected_parameter, 0), len(self.parameters) - 1)
        return self.parameters[self.selected_parameter]

    def segment(self) -> ValidationSegment | None:
        """Return the selected validation segment while keeping selection in range."""
        if not self.validation:
            self.selected_segment = 0
            return None
        self.selected_segment = min(max(self.selected_segment, 0), len(self.validation) - 1)
        return self.validation[self.selected_segment]

    def channel(self) -> Channel | None:
        """Return the charted channel, falling back to the first one the segment recorded."""
        segment = self.segment()
        if segment is None:
            return None
        if self.selected_channel not in segment.channels:
            self.selected_channel = segment.channels[0]
        return self.selected_channel

    def charted_joints(self) -> list[int]:
        """Return the joints the chart shows; hiding every joint shows them all again."""
        segment = self.segment()
        if segment is None:
            return []
        shown = [index for index in range(len(segment.joints)) if index not in self.hidden_joints]
        if not shown:
            self.hidden_joints.clear()
            shown = list(range(len(segment.joints)))
        return shown


def toggle_width(text: str) -> float:
    """Estimate the width of a button that sizes itself to its label, from measured Kit buttons."""
    return 8.0 + 6.6 * len(text)


def toggle_row_width(content_width: float) -> float:
    """Return the width a row of toggles may fill; the default window's until the page has been laid out."""
    return content_width - SPACE_INLINE if content_width > 0 else _TOGGLE_ROW_WIDTH


def joint_toggle_rows(joints: Sequence[str], first_row_used: float, available: float) -> list[list[int]]:
    """Split the joint toggles into rows that fit the page, so no toggle is cut off.

    Args:
        joints: Joint names, in toggle order.
        first_row_used: Width the first row already spends on other controls.
        available: Width of a row.

    Returns:
        Joint indices of each row; every row has at least one joint.
    """
    rows: list[list[int]] = [[]]
    used = first_row_used
    for index, joint in enumerate(joints):
        width = toggle_width(joint) + SPACE_INLINE
        if rows[-1] and used + width > available:
            rows.append([])
            used = first_row_used
        rows[-1].append(index)
        used += width
    return rows


class ResultsPage:
    """Build the supported results states with stable parameter master-detail."""

    def __init__(
        self,
        state: ResultsPageState,
        *,
        on_export: Callable[[], None] | None = None,
        on_export_run_spec: Callable[[], None] | None = None,
    ) -> None:
        self.state = state
        self._on_export = on_export
        self._on_export_run_spec = on_export_run_spec
        self._parameter_frame: ui.Frame | None = None
        self._validation_frame: ui.Frame | None = None
        self._chart_frame: ui.Frame | None = None
        # Row split of the joint toggles as last built; the chart is rebuilt only when a resize changes it.
        self._toggle_rows: list[list[int]] = []

    def build(self) -> None:
        """Build the complete page body in the current Kit UI scope."""
        with ui.VStack(height=0, spacing=0):
            self._build_outcome()

            if self.state.final_cost is not None or self.state.validation_evidence:
                semantic_gap("section_to_section")
                self._build_evidence()

            if self.state.validation:
                semantic_gap("section_to_section")
                section_header("Validation", large=True, divider=False)
                semantic_gap("section_heading_to_child")
                self._validation_frame = ui.Frame(height=0)
                self._validation_frame.set_build_fn(self._build_validation)

            if self.state.parameters:
                semantic_gap("section_to_section")
                section_header("Parameter Changes", large=True, divider=False)
                semantic_gap("section_heading_to_child")
                self._parameter_frame = ui.Frame(height=0)
                self._parameter_frame.set_build_fn(self._build_parameter_master_detail)

            if self._on_export is not None or self._on_export_run_spec is not None:
                semantic_gap("control_to_control")
                self._build_actions()

    def select_parameter(self, index: int) -> None:
        """Select a parameter and rebuild only the adjacent master-detail region."""
        if not 0 <= index < len(self.state.parameters):
            raise IndexError("parameter selection is out of range")
        self.state.selected_parameter = index
        if self._parameter_frame is not None:
            self._parameter_frame.rebuild()

    def select_segment(self, index: int) -> None:
        """Show another validation segment's errors and charts."""
        if not 0 <= index < len(self.state.validation):
            raise IndexError("validation segment selection is out of range")
        self.state.selected_segment = index
        if self._validation_frame is not None:
            self._validation_frame.rebuild()

    def select_channel(self, channel: Channel) -> None:
        """Chart another signal, rebuilding only the chart region."""
        self.state.selected_channel = channel
        if self._chart_frame is not None:
            self._chart_frame.rebuild()

    def toggle_joint(self, index: int) -> None:
        """Show or hide one joint's traces in the chart."""
        if index in self.state.hidden_joints:
            self.state.hidden_joints.discard(index)
        else:
            self.state.hidden_joints.add(index)
        if self._chart_frame is not None:
            self._chart_frame.rebuild()

    def _build_validation(self) -> None:
        """Build the segment selector, verdict banner, error table, and chart frame for the selected segment."""
        segment = self.state.segment()
        if segment is None:
            return
        with ui.VStack(spacing=0):
            if len(self.state.validation) > 1:
                with ui.HStack(height=CONTROL_HEIGHT, spacing=SPACE_INLINE):
                    for index, candidate in enumerate(self.state.validation):
                        ui.Button(
                            candidate.name,
                            width=0,
                            height=CONTROL_HEIGHT,
                            checked=index == self.state.selected_segment,
                            clicked_fn=lambda selected_index=index: self.select_segment(selected_index),
                        )
                    ui.Spacer()
                semantic_gap("control_to_control")
            self._build_verdict_banner(segment)
            semantic_gap("control_to_control")
            self._build_error_table(segment)
            semantic_gap("subsection_to_subsection")
            self._chart_frame = ui.Frame(height=0)
            self._chart_frame.set_build_fn(self._build_chart)
            self._chart_frame.set_computed_content_size_changed_fn(self._on_chart_resized)

    @staticmethod
    def _build_verdict_banner(segment: ValidationSegment) -> None:
        """One-line verdict in the color of its outcome, as the Gain Tuner results open."""
        color = _VERDICT_COLORS[segment.verdict]
        with ui.ZStack(height=CONTROL_HEIGHT + 8):
            ui.Rectangle(
                style={
                    "background_color": _BANNER_BACKGROUND,
                    "border_color": color,
                    "border_width": 1,
                    "border_radius": 3,
                }
            )
            with ui.HStack(spacing=SPACE_INLINE):
                ui.Spacer(width=SPACE_INLINE)
                ui.Rectangle(width=4, style={"background_color": color})
                ui.Label(
                    f"{segment.name}: {segment.verdict_text()}",
                    alignment=ui.Alignment.LEFT_CENTER,
                    elided_text=True,
                    style={"color": color},
                )

    def _build_error_table(self, segment: ValidationSegment) -> None:
        """Per-joint held-out RMSE before and after identification, colored by the change."""
        with ui.VStack(spacing=0):
            with ui.ZStack(height=CONTROL_HEIGHT):
                ui.Rectangle(style={"background_color": BG_FIELD})
                with ui.HStack(spacing=0):
                    ui.Spacer(width=SPACE_INLINE)
                    ui.Label("Joint", width=_JOINT_COLUMN_WIDTH, style={"color": TEXT_MUTED})
                    for channel in segment.channels:
                        ui.Label(
                            f"{channel.value} RMSE ({segment.units[channel]})",
                            tooltip="Root-mean-square error against the recording on this held-out segment: "
                            "authored parameters, then identified parameters, then the relative change.",
                            style={"color": TEXT_MUTED},
                        )
            for row_index, row in enumerate(segment.rows):
                with ui.ZStack(height=CONTROL_HEIGHT):
                    ui.Rectangle(
                        style={"background_color": _TABLE_ROW_BACKGROUNDS[row_index % 2]},
                    )
                    with ui.HStack(spacing=0):
                        ui.Spacer(width=SPACE_INLINE)
                        with ui.HStack(width=_JOINT_COLUMN_WIDTH, spacing=6):
                            with ui.VStack(width=8):
                                ui.Spacer()
                                ui.Rectangle(
                                    width=8,
                                    height=8,
                                    style={"background_color": joint_color(row_index), "border_radius": 4},
                                )
                                ui.Spacer()
                            ui.Label(row.joint, elided_text=True)
                        for channel in segment.channels:
                            error = row.errors.get(channel)
                            ui.Label(
                                format_joint_error(error),
                                style={"color": _VERDICT_COLORS[error.verdict] if error else TEXT_MUTED},
                            )

    def _build_joint_toggles(self, segment: ValidationSegment, indices: Sequence[int], shown: Sequence[int]) -> None:
        """Build one row of joint toggles; a toggle is checked while its joint is charted."""
        for index in indices:
            ui.Button(
                segment.joints[index],
                width=0,
                height=CONTROL_HEIGHT,
                checked=index in shown,
                tooltip="Show or hide this joint in the chart.",
                clicked_fn=lambda joint_index=index: self.toggle_joint(joint_index),
            )

    def _joint_toggle_layout(self, segment: ValidationSegment) -> tuple[float, list[list[int]]]:
        """Return the width of the signal buttons and the joint toggle rows that fit the chart's current width."""
        channels_width = (
            sum(toggle_width(candidate.value) + SPACE_INLINE for candidate in segment.channels) + SPACE_INLINE * 3
        )
        # The width is 0 until the chart has been drawn once.
        content_width = float(getattr(self._chart_frame, "computed_width", 0) or 0)
        return channels_width, joint_toggle_rows(segment.joints, channels_width, toggle_row_width(content_width))

    def _on_chart_resized(self, *_args: object) -> None:
        """Wrap the joint toggles again when the window's width changes how they split into rows."""
        segment = self.state.segment()
        if segment is None or self._chart_frame is None:
            return
        if self._joint_toggle_layout(segment)[1] != self._toggle_rows:
            self._chart_frame.rebuild()

    def _build_chart(self) -> None:
        """Build the signal selector, joint toggles, and measured-versus-simulated chart for the selected segment."""
        segment = self.state.segment()
        channel = self.state.channel()
        if segment is None or channel is None:
            return
        shown = self.state.charted_joints()
        channels_width, rows = self._joint_toggle_layout(segment)
        self._toggle_rows = rows
        with ui.VStack(spacing=0):
            with ui.HStack(height=CONTROL_HEIGHT, spacing=SPACE_INLINE):
                for candidate in segment.channels:
                    ui.Button(
                        candidate.value,
                        width=0,
                        height=CONTROL_HEIGHT,
                        checked=candidate is channel,
                        clicked_fn=lambda selected=candidate: self.select_channel(selected),
                    )
                ui.Spacer(width=SPACE_INLINE * 2)
                self._build_joint_toggles(segment, rows[0], shown)
                ui.Spacer()
            for row in rows[1:]:
                # A robot with many joints continues below, under the first joint toggle.
                ui.Spacer(height=SPACE_XXS)
                with ui.HStack(height=CONTROL_HEIGHT, spacing=SPACE_INLINE):
                    ui.Spacer(width=channels_width - SPACE_INLINE)
                    self._build_joint_toggles(segment, row, shown)
                    ui.Spacer()
            semantic_gap("control_to_control")
            chart = segment.chart(channel, shown)
            if chart is None:
                ui.Label("This run recorded no data for the selected signal.", height=CONTROL_HEIGHT)
                return
            JointGraphWidget(
                x_data=list(chart.x_data),
                y_data=list(chart.y_data),
                data_colors=list(chart.colors),
                header_count=len(chart.legends),
                legends=list(chart.legends),
                y_unit=chart.unit,
                x_unit="s",
                series_labels=list(chart.series_labels),
                joint_labels=list(chart.joint_labels),
                reference_count=chart.reference_count,
            )

    def _build_outcome(self) -> None:
        """Build the Outcome section with the run status."""
        section_header("Outcome", large=True, divider=False)
        semantic_gap("section_heading_to_child")
        self._value_row("Status", self.state.outcome.value)

    def _build_evidence(self) -> None:
        """Build the Result section with the final cost, when known, and one row per validation evidence entry."""
        section_header("Result", large=True, divider=False)
        semantic_gap("section_heading_to_child")
        with ui.VStack(spacing=0):
            rendered_rows = 0
            if self.state.final_cost is not None:
                self._value_row("Final Cost", self.state.final_cost)
                rendered_rows += 1
            for evidence in self.state.validation_evidence:
                if rendered_rows:
                    semantic_gap("control_to_control")
                self._value_row(evidence.label, evidence.value)
                rendered_rows += 1

    def _build_parameter_master_detail(self) -> None:
        """Build the parameter list and the selected parameter's initial value, final value, delta, and confidence."""
        selected = self.state.selected()
        if selected is None:
            return

        with ui.HStack(spacing=SPACE_INLINE):
            with ui.VStack(width=LABEL_WIDTH, spacing=0):
                for index, parameter in enumerate(self.state.parameters):
                    if index:
                        semantic_gap("control_to_control")
                    ui.Button(
                        parameter.name,
                        height=CONTROL_HEIGHT,
                        checked=index == self.state.selected_parameter,
                        clicked_fn=lambda selected_index=index: self.select_parameter(selected_index),
                    )

            with ui.VStack(spacing=0):
                section_header(selected.name)
                semantic_gap("subsection_heading_to_content")
                with ui.VStack(spacing=0):
                    self._value_row("Initial Value", selected.initial_value)
                    semantic_gap("control_to_control")
                    self._value_row("Final Value", selected.final_value)
                    semantic_gap("control_to_control")
                    self._value_row("Delta", selected.delta)
                    semantic_gap("control_to_control")
                    self._value_row("Confidence", confidence_text(selected.confidence))

    def _build_actions(self) -> None:
        """Build the export buttons for the callbacks that were provided."""
        with ui.HStack(height=CONTROL_HEIGHT, spacing=SPACE_INLINE):
            ui.Spacer()
            if self._on_export_run_spec is not None:
                ui.Button(
                    "Export Run Spec",
                    width=128,
                    clicked_fn=self._on_export_run_spec,
                    tooltip="Write the run specification as JSON next to the run report.",
                    style=style_with_standard_tooltip("Button", BUTTON_STYLE),
                )
            if self._on_export is not None:
                ui.Button(
                    "Export Report",
                    width=128,
                    clicked_fn=self._on_export,
                    tooltip="Write the run report and validation plots next to the motion data, or to the home "
                    "folder for the bundled sample recording.",
                    style=style_with_standard_tooltip("Button", BUTTON_STYLE),
                )

    @staticmethod
    def _value_row(label: str, value: str) -> None:
        """Build a row with a label and its value."""
        with ui.HStack(height=CONTROL_HEIGHT, spacing=SPACE_INLINE):
            styled_label(
                label,
                "Body / Feature / Option / Value",
                width=LABEL_WIDTH,
            )
            ui.Label(value, width=0)
