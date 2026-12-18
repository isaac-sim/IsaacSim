# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""State and Kit composition for the readiness check shown on the Solve step.

The backend preflight and Check produce findings about the whole setup. Each finding
names the workflow step that owns it: the Robot, Parameters, and Motion Data steps report
their own findings when they are validated, and the Solve step lists what is left next to
the Start button.
"""

from __future__ import annotations

from collections.abc import Callable, Iterable
from dataclasses import dataclass
from enum import Enum, IntEnum

import omni.ui as ui

from .check_suggestions import CheckSuggestion
from .design_tokens import (
    BORDER,
    BUTTON_STYLE,
    CONTROL_HEIGHT,
    DESIGN,
    SPACE_INLINE,
    SPACE_SM,
    SPACE_XS,
    TEXT_ERROR,
    TEXT_FIELD,
    TEXT_MUTED,
    TEXT_SECONDARY,
    font_for_weight,
)
from .ui_components import semantic_gap

_KIND_WIDTH = 72
_REPORT_LINE_HEIGHT = 20
_UNCHECKED_MESSAGE = "The setup has not been checked."


class WorkflowStep(IntEnum):
    """Workflow steps, in tab order."""

    ROBOT = 0
    PARAMETERS = 1
    MOTION_DATA = 2
    SOLVE = 3
    RESULTS = 4


class FindingKind(Enum):
    """Finding groups, in display order."""

    BLOCKING_ERROR = "Blocking"
    ACTIONABLE_WARNING = "Warning"


class ReadinessViewState(Enum):
    """Readiness states derived from check progress and findings."""

    UNCHECKED = "unchecked"
    CHECKING = "checking"
    READY = "ready"
    BLOCKED = "blocked"


@dataclass(frozen=True)
class ReadinessFinding:
    """One preflight or Check finding.

    A finding that carries a ``suggestion`` offers it as a fix the user can apply.
    ``step`` is the workflow step where the setting it concerns is edited.
    """

    key: str
    kind: FindingKind
    title: str
    detail: str
    suggestion: CheckSuggestion | None = None
    step: WorkflowStep = WorkflowStep.SOLVE


@dataclass(frozen=True)
class ReadinessReport:
    """Result of one readiness check."""

    findings: tuple[ReadinessFinding, ...] = ()
    # What will be solved, shown when nothing blocks the solve.
    summary: str = ""


def format_finding_detail(detail: str) -> str:
    """Turn a backend comma list into a compact, copyable report.

    Args:
        detail: Finding text, which may end in a long comma-separated list of parameters.

    Returns:
        The text as given, or a grouped multi-line report when it lists three or more items.
    """
    summary, separator, remainder = detail.partition(":")
    items = [item.strip() for item in remainder.split(",") if item.strip()] if separator else []
    if len(items) < 3:
        return detail.strip()

    grouped: dict[str, list[str]] = {}
    ungrouped: list[str] = []
    for item in items:
        # "Mass (link_1)" names a parameter and, in a final parenthesis, the element it belongs to.
        head, opened, tail = item.rpartition("(")
        element = tail[:-1] if opened and tail.endswith(")") else ""
        parameter = head.rstrip()
        if not element.strip() or ")" in element or not parameter or parameter == head:
            ungrouped.append(item)
            continue
        grouped.setdefault(parameter.strip(), []).append(element.strip())

    lines = ["Summary", f"{summary.strip()}.", "", f"Affected parameters ({len(items)})"]
    if ungrouped:
        lines.extend(("", "Joint parameters"))
        lines.extend(f"- {item.removeprefix('Joint - ').strip()}" for item in ungrouped)
    if grouped:
        lines.extend(("", "Link parameters"))
        for parameter, elements in grouped.items():
            lines.append(f"- {parameter}")
            for start in range(0, len(elements), 6):
                lines.append(f"  {', '.join(elements[start:start + 6])}")
    return "\n".join(lines)


def distinct_findings(findings: Iterable[ReadinessFinding]) -> tuple[ReadinessFinding, ...]:
    """Drop findings that repeat an earlier one's text.

    The backend reports some problems once per joint with the same message.

    Args:
        findings: Findings in report order.

    Returns:
        The first finding of each distinct kind, title, and detail, in the order given.
    """
    seen: set[tuple[FindingKind, str, str]] = set()
    kept: list[ReadinessFinding] = []
    for finding in findings:
        identity = (finding.kind, finding.title, finding.detail)
        if identity not in seen:
            seen.add(identity)
            kept.append(finding)
    return tuple(kept)


def findings_for_solve(findings: Iterable[ReadinessFinding]) -> tuple[ReadinessFinding, ...]:
    """Return the findings the Solve step lists.

    Every blocker is listed wherever it comes from, because it stops the solve. A warning
    owned by an earlier step was already shown there, so it is repeated only when it
    carries a fix that can be applied here.

    Args:
        findings: Findings of one check.

    Returns:
        Blockers, Solve's own warnings, and warnings with a fix.
    """
    return tuple(
        finding
        for finding in findings
        if finding.kind is FindingKind.BLOCKING_ERROR
        or finding.step == WorkflowStep.SOLVE
        or finding.suggestion is not None
    )


class ReadinessState:
    """Pure state for the latest readiness check."""

    def __init__(self) -> None:
        self._checking = False
        self._checking_stage = ""
        self._checked = False
        self._findings: tuple[ReadinessFinding, ...] = ()
        self._summary = ""
        self._message = _UNCHECKED_MESSAGE

    @property
    def findings(self) -> tuple[ReadinessFinding, ...]:
        """Findings of the latest check."""
        return self._findings

    @property
    def checked(self) -> bool:
        """Whether a finished check describes the current setup."""
        return self._checked

    @property
    def view_state(self) -> ReadinessViewState:
        """Whether a check is running, none has completed, or the latest one found blockers or passed."""
        if self._checking:
            return ReadinessViewState.CHECKING
        if not self._checked:
            return ReadinessViewState.UNCHECKED
        if self.blocking_count:
            return ReadinessViewState.BLOCKED
        return ReadinessViewState.READY

    @property
    def is_ready(self) -> bool:
        """Whether the latest check completed without blocking errors."""
        return self.view_state is ReadinessViewState.READY

    @property
    def blocking_count(self) -> int:
        """Number of blocking errors among the findings."""
        return sum(finding.kind is FindingKind.BLOCKING_ERROR for finding in self._findings)

    @property
    def headline(self) -> str:
        """One sentence describing the current state."""
        state = self.view_state
        if state is ReadinessViewState.CHECKING:
            stage = f": {self._checking_stage}" if self._checking_stage else ""
            return f"Checking the setup{stage}..."
        if state is ReadinessViewState.UNCHECKED:
            return self._message
        if state is ReadinessViewState.BLOCKED:
            count = self.blocking_count
            return f"{count} blocking finding{'s' if count != 1 else ''} must be resolved before solving."
        warnings = len(self._findings)
        passed = "The setup passed the check"
        if warnings:
            passed += f" with {warnings} warning{'s' if warnings != 1 else ''}"
        return " ".join(part for part in (passed + ".", self._summary) if part)

    def set_checking(self, checking: bool, stage: str = "") -> None:
        """Record whether a check is running and, when it is, which stage of it runs next."""
        self._checking = bool(checking)
        self._checking_stage = str(stage) if self._checking else ""

    def set_report(self, report: ReadinessReport) -> None:
        """Record a finished check, blocking findings first and otherwise in the order given."""
        rank = {kind: index for index, kind in enumerate(FindingKind)}
        self._findings = tuple(sorted(report.findings, key=lambda finding: rank[finding.kind]))
        self._summary = report.summary
        self._checked = True
        self._checking = False
        self._checking_stage = ""

    def clear(self, message: str = "") -> None:
        """Forget the last check because the setup it describes has changed."""
        self._findings = ()
        self._summary = ""
        self._checked = False
        self._message = message or _UNCHECKED_MESSAGE


class ReadinessPanel:
    """Kit-native readiness section with its own frame, so a check never rebuilds the settings above it."""

    def __init__(
        self,
        *,
        state: ReadinessState | None = None,
        on_check: Callable[[], None] | None = None,
        on_apply_suggestion: Callable[[CheckSuggestion], None] | None = None,
    ) -> None:
        self.state = state or ReadinessState()
        self._on_check = on_check
        self._on_apply_suggestion = on_apply_suggestion
        self._interactive = True
        self._frame: ui.Frame | None = None

    def build(self) -> None:
        """Create the frame that shows the readiness state."""
        self._frame = ui.Frame(height=0, build_fn=self._build_contents)

    def destroy(self) -> None:
        """Release the panel's frame."""
        self._frame = None

    def refresh(self) -> None:
        """Redraw the section after its state changed."""
        if self._frame is not None:
            self._frame.rebuild()

    def set_interactive(self, interactive: bool) -> None:
        """Enable or disable the check and fix buttons; they are disabled while a solve runs."""
        if bool(interactive) == self._interactive:
            return
        self._interactive = bool(interactive)
        self.refresh()

    def set_report(self, report: ReadinessReport) -> None:
        """Show the result of a readiness check.

        Args:
            report: Report of the completed check.
        """
        self.state.set_report(report)
        self.refresh()

    def set_checking(self, checking: bool, stage: str = "") -> None:
        """Show that a check is running, naming the stage that is about to run."""
        self.state.set_checking(checking, stage)
        self.refresh()

    def clear(self, message: str = "") -> None:
        """Discard the latest check result and refresh the panel.

        Args:
            message: Text to show in place of the result.
        """
        self.state.clear(message)
        self.refresh()

    def apply_suggestion(self, suggestion: CheckSuggestion) -> None:
        """Hand a finding's suggested fix to the owner of the affected setting."""
        if self._on_apply_suggestion is not None:
            self._on_apply_suggestion(suggestion)

    def _build_contents(self) -> None:
        """Build the headline, one card per finding, and the check button unless a check is running."""
        view_state = self.state.view_state
        blocked = view_state is ReadinessViewState.BLOCKED
        with ui.VStack(height=0, spacing=0):
            ui.Label(
                self.state.headline,
                height=0,
                word_wrap=True,
                style=self._text_style(TEXT_ERROR if blocked else TEXT_FIELD),
            )
            for finding in self.state.findings:
                semantic_gap("control_to_control")
                self._build_finding(finding)
            if view_state is not ReadinessViewState.CHECKING and self._on_check is not None:
                semantic_gap("control_to_control")
                with ui.HStack(height=CONTROL_HEIGHT):
                    ui.Button(
                        "Check Again" if self.state.checked else "Check Setup",
                        width=128,
                        height=CONTROL_HEIGHT,
                        enabled=self._interactive,
                        clicked_fn=self._on_check,
                        style=BUTTON_STYLE,
                    )
                    ui.Spacer()

    def _build_finding(self, finding: ReadinessFinding) -> None:
        """Build a finding card with its kind, title, detail, and the button that applies its suggested fix, if any."""
        blocking = finding.kind is FindingKind.BLOCKING_ERROR
        with ui.ZStack(height=0):
            # Outlined, not filled: a button on the field color would lose its own background.
            ui.Rectangle(style={"background_color": 0x0, "border_color": BORDER, "border_width": 1, "border_radius": 4})
            with ui.HStack(height=0, spacing=0):
                ui.Spacer(width=SPACE_SM)
                with ui.VStack(height=0, spacing=0):
                    ui.Spacer(height=SPACE_XS)
                    with ui.HStack(height=0, spacing=SPACE_INLINE):
                        ui.Label(
                            finding.kind.value,
                            width=_KIND_WIDTH,
                            height=CONTROL_HEIGHT,
                            alignment=ui.Alignment.LEFT_CENTER,
                            style=self._text_style(TEXT_ERROR if blocking else TEXT_MUTED),
                        )
                        with ui.VStack(height=0, spacing=0):
                            self._copyable_field(
                                finding.title,
                                height=CONTROL_HEIGHT,
                                style=self._text_style(TEXT_SECONDARY),
                            )
                            detail = format_finding_detail(finding.detail)
                            if "\n" in detail:
                                # A report of many parameters is laid out in lines and can be copied.
                                self._copyable_field(
                                    detail,
                                    height=(detail.count("\n") + 1) * _REPORT_LINE_HEIGHT,
                                    multiline=True,
                                    style=self._text_style(TEXT_FIELD),
                                )
                            else:
                                ui.Label(
                                    detail,
                                    height=0,
                                    word_wrap=True,
                                    alignment=ui.Alignment.LEFT_TOP,
                                    style=self._text_style(TEXT_FIELD),
                                )
                            if finding.suggestion is not None and self._on_apply_suggestion is not None:
                                ui.Spacer(height=SPACE_XS)
                                with ui.HStack(height=CONTROL_HEIGHT):
                                    ui.Button(
                                        finding.suggestion.apply_label,
                                        width=0,
                                        height=CONTROL_HEIGHT,
                                        enabled=self._interactive,
                                        clicked_fn=lambda suggestion=finding.suggestion: self.apply_suggestion(
                                            suggestion
                                        ),
                                        style=BUTTON_STYLE,
                                    )
                                    ui.Spacer()
                    ui.Spacer(height=SPACE_XS)
                ui.Spacer(width=SPACE_SM)

    @staticmethod
    def _copyable_field(text: str, *, height: object, style: dict, multiline: bool = False) -> ui.StringField:
        """Render selectable read-only text without field chrome."""
        field_style = {
            state: {**style, "background_color": 0x00000000, "border_width": 0, "padding": 0}
            for state in ("", ":hovered", ":selected", ":focus")
        }
        field = ui.StringField(height=height, read_only=True, multiline=multiline, style=field_style)
        field.model.set_value(text)
        return field

    @staticmethod
    def _text_style(color: object) -> dict:
        """Return the body text style in the given color."""
        return {
            "color": color,
            "font_size": DESIGN.body_size,
            "font": font_for_weight(DESIGN.body_weight),
        }
