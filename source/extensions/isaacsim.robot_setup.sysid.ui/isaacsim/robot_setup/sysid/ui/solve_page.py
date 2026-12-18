# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Solve-page state and Kit UI for the System Identification workflow."""

from __future__ import annotations

from collections.abc import Callable, Sequence
from dataclasses import dataclass, replace
from enum import Enum

import numpy as np
import omni.ui as ui

from .design_tokens import (
    BUTTON_STYLE,
    CONTROL_HEIGHT,
    DESIGN,
    LABEL_WIDTH,
    SPACE_INLINE,
    TEXT_FIELD,
    TEXT_MUTED,
    font_for_weight,
)
from .joint_chart import JointGraphWidget
from .results_validation import joint_color
from .solve_readiness import ReadinessPanel
from .ui_components import section_header, semantic_gap, styled_label


class SolveStatus(Enum):
    """Supported solve lifecycle states."""

    READY = "ready"
    NOT_READY = "not_ready"
    RUNNING = "running"
    CANCELLING = "cancelling"
    COMPLETED = "completed"
    FAILED = "failed"
    CANCELLED = "cancelled"


@dataclass(frozen=True)
class SolveSnapshot:
    """Immutable state consumed by the solve-page view."""

    status: SolveStatus
    message: str
    progress: float | None = None
    iteration: int | None = None
    cost: float | None = None


# A setup change returns the controller to NOT_READY, so an ended solve still describes the checked setup.
_STARTABLE_STATUSES = frozenset({SolveStatus.READY, SolveStatus.COMPLETED, SolveStatus.FAILED, SolveStatus.CANCELLED})


class SolveController:
    """Own the solve lifecycle while delegating backend actions to callbacks."""

    def __init__(
        self,
        *,
        on_start: Callable[[], None],
        on_cancel: Callable[[], None],
        on_view_results: Callable[[], None],
        ready: bool = False,
        readiness_message: str = "The setup must pass the readiness check before solving.",
    ) -> None:
        self._on_start = on_start
        self._on_cancel = on_cancel
        self._on_view_results = on_view_results
        self._listeners: list[Callable[[SolveSnapshot], None]] = []
        self._cost_history: list[tuple[int, float]] = []
        self._snapshot = SolveSnapshot(
            SolveStatus.READY if ready else SolveStatus.NOT_READY,
            "Ready to solve." if ready else readiness_message,
        )

    @property
    def snapshot(self) -> SolveSnapshot:
        """Current solve state."""
        return self._snapshot

    @property
    def cost_history(self) -> tuple[tuple[int, float], ...]:
        """Iteration and cost of each optimizer iteration of the latest solve, in order."""
        return tuple(self._cost_history)

    def add_changed_fn(self, callback: Callable[[SolveSnapshot], None]) -> None:
        """Register a listener for solve state changes.

        Args:
            callback: Called with the new snapshot after each change.
        """
        self._listeners.append(callback)

    def remove_changed_fn(self, callback: Callable[[SolveSnapshot], None]) -> None:
        """Remove a state change listener; a listener that is not registered is ignored.

        Args:
            callback: Listener passed to ``add_changed_fn``.
        """
        if callback in self._listeners:
            self._listeners.remove(callback)

    def set_readiness(self, ready: bool, message: str = "") -> None:
        """Record whether the setup passed the readiness check.

        Ignored while a solve is running or cancelling. The iteration and cost of an earlier solve are cleared.

        Args:
            ready: Whether the solve may start.
            message: Text to show; a standard message for the state when empty.
        """
        if self._snapshot.status in (SolveStatus.RUNNING, SolveStatus.CANCELLING):
            return
        status = SolveStatus.READY if ready else SolveStatus.NOT_READY
        fallback = "Ready to solve." if ready else "The setup must pass the readiness check before solving."
        self._set_snapshot(status, message or fallback, keep_iteration=False)

    def can_start(self) -> bool:
        """Return whether a solve may start: the setup is ready, or a previous solve of it has ended."""
        return self._snapshot.status in _STARTABLE_STATUSES

    def start(self) -> bool:
        """Start a solve through the start callback.

        The cost history is cleared. An exception raised by the callback moves the solve to the failed state.

        Returns:
            True if the solve started, False if the current state does not allow a start or the callback raised.
        """
        if not self.can_start():
            return False
        self._cost_history.clear()
        self._set_snapshot(SolveStatus.RUNNING, "Starting solve.", 0.0, keep_iteration=False)
        try:
            self._on_start()
        except Exception as error:
            self.fail(str(error))
            return False
        return True

    def update_progress(self, progress: float, message: str) -> bool:
        """Report progress of the running solve.

        Args:
            progress: Completed fraction, clamped to the range 0 to 1.
            message: Text describing the current activity.

        Returns:
            True if the update was applied, False if no solve is running.
        """
        if self._snapshot.status is not SolveStatus.RUNNING:
            return False
        self._set_snapshot(SolveStatus.RUNNING, message, min(max(float(progress), 0.0), 1.0))
        return True

    def update_iteration(self, iteration: int, cost: float) -> bool:
        """Record the optimizer's latest iteration and cost; they stay visible after the solve ends."""
        if self._snapshot.status not in (SolveStatus.RUNNING, SolveStatus.CANCELLING):
            return False
        point = (int(iteration), float(cost))
        if self._cost_history and self._cost_history[-1][0] >= point[0]:
            # An optimizer may report an iteration again once it has a better cost for it.
            self._cost_history[-1] = point
        else:
            self._cost_history.append(point)
        self._snapshot = replace(self._snapshot, iteration=point[0], cost=point[1])
        self._notify()
        return True

    def request_cancel(self) -> bool:
        """Ask the running solve to stop through the cancel callback.

        An exception raised by the callback moves the solve to the failed state.

        Returns:
            True if cancellation was requested, False if no solve is running or the callback raised.
        """
        if self._snapshot.status is not SolveStatus.RUNNING:
            return False
        self._set_snapshot(
            SolveStatus.CANCELLING,
            "Cancelling solve.",
            self._snapshot.progress,
        )
        try:
            self._on_cancel()
        except Exception as error:
            self.fail(str(error))
            return False
        return True

    def complete(self, message: str = "Solve completed.") -> None:
        """Mark the solve as completed with full progress.

        Args:
            message: Text to show.
        """
        self._set_snapshot(SolveStatus.COMPLETED, message, 1.0)

    def fail(self, message: str) -> None:
        """Mark the solve as failed.

        Args:
            message: Reason to show.
        """
        self._set_snapshot(SolveStatus.FAILED, message)

    def mark_cancelled(self, message: str = "Solve cancelled.") -> None:
        """Mark the solve as cancelled.

        Args:
            message: Text to show.
        """
        self._set_snapshot(SolveStatus.CANCELLED, message)

    def view_results(self) -> bool:
        """Open the results of a completed solve through the view-results callback.

        Returns:
            True if the callback was called, False if the solve has not completed.
        """
        if self._snapshot.status is not SolveStatus.COMPLETED:
            return False
        self._on_view_results()
        return True

    def _set_snapshot(
        self,
        status: SolveStatus,
        message: str,
        progress: float | None = None,
        *,
        keep_iteration: bool = True,
    ) -> None:
        """Replace the snapshot and notify the listeners.

        Args:
            status: New lifecycle state.
            message: Text to show.
            progress: Completed fraction, or None when there is none to show.
            keep_iteration: Whether the previous iteration and cost carry over.
        """
        previous = self._snapshot
        self._snapshot = SolveSnapshot(
            status,
            str(message),
            progress,
            previous.iteration if keep_iteration else None,
            previous.cost if keep_iteration else None,
        )
        self._notify()

    def _notify(self) -> None:
        """Call every listener with the current snapshot."""
        for callback in tuple(self._listeners):
            callback(self._snapshot)


_START_LABELS = {
    SolveStatus.COMPLETED: "Solve Again",
    SolveStatus.FAILED: "Retry Solve",
    SolveStatus.CANCELLED: "Retry Solve",
}


def _cost_series(history: Sequence[tuple[int, float]]) -> tuple[list[np.ndarray], list[np.ndarray]]:
    """Return the iterations and costs of a solve as the one series the cost chart draws."""
    return (
        [np.asarray([iteration for iteration, _cost in history], dtype=float)],
        [np.asarray([cost for _iteration, cost in history], dtype=float)],
    )


class SolvePage:
    """Kit-native Solve page with one stable conditional-state region."""

    def __init__(
        self,
        controller: SolveController,
        *,
        build_settings: Callable[[], None] | None = None,
        build_viewport: Callable[[], None] | None = None,
        build_solver_settings: Callable[[], None] | None = None,
        readiness: ReadinessPanel | None = None,
    ) -> None:
        self._controller = controller
        self._build_settings = build_settings
        self._build_viewport = build_viewport
        self._build_solver_settings = build_solver_settings
        self._readiness = readiness
        self._chart_frame: ui.Frame | None = None
        self._chart: JointGraphWidget | None = None
        self._charted_points = 0
        self._state_frame: ui.Frame | None = None
        self._built_layout: tuple[SolveStatus, bool] | None = None
        self._message_label: ui.Label | None = None
        self._progress_bar: ui.ProgressBar | None = None
        self._iteration_label: ui.Label | None = None
        self._cost_label: ui.Label | None = None
        self._controller.add_changed_fn(self._on_state_changed)

    def build(self) -> None:
        """Build the Solve step.

        The page holds the optimization settings and viewport, the optional solver settings and readiness
        panel, and the solve progress with its cost chart.
        """
        with ui.VStack(spacing=0):
            with ui.HStack(height=365, spacing=DESIGN.section_column_gap):
                with ui.VStack(width=ui.Fraction(1), spacing=0):
                    section_header("Optimization", large=True, divider=False)
                    semantic_gap("section_heading_to_child")
                    if self._build_settings is not None:
                        self._build_settings()
                with ui.VStack(width=ui.Fraction(1), spacing=0):
                    if self._build_viewport is not None:
                        self._build_viewport()
            semantic_gap("section_to_section")
            if self._build_solver_settings is not None:
                self._build_solver_settings()
                semantic_gap("section_to_section")
            if self._readiness is not None:
                # Readiness sits directly above the Start button, so a blocker and its fix are next to it.
                section_header("Readiness", large=True, divider=False)
                semantic_gap("section_heading_to_child")
                self._readiness.set_interactive(self._is_idle(self._controller.snapshot))
                self._readiness.build()
                semantic_gap("section_to_section")
            section_header("Solve Progress", large=True, divider=False)
            semantic_gap("section_heading_to_child")
            self._state_frame = ui.Frame(height=0, build_fn=self._build_state_region)
            # The chart has its own frame, so a new point never rebuilds the Cancel button above it.
            # It is filled here rather than by a build function: an empty frame has no area, and one
            # that sits below the visible part of the page is never drawn, so its build function
            # would never run and the chart would never appear.
            self._chart_frame = ui.Frame(height=0)
            # The chart of the previous build went with its frame.
            self._chart = None
            self._refresh_cost_chart()

    def destroy(self) -> None:
        """Stop listening to the controller and release the readiness panel and frames."""
        self._controller.remove_changed_fn(self._on_state_changed)
        if self._readiness is not None:
            self._readiness.destroy()
        self._state_frame = None
        self._chart_frame = None
        self._built_layout = None

    @staticmethod
    def _layout(snapshot: SolveSnapshot) -> tuple[SolveStatus, bool]:
        """Identify which widgets a snapshot needs; values alone never change it."""
        return snapshot.status, snapshot.iteration is not None and snapshot.cost is not None

    @staticmethod
    def _is_idle(snapshot: SolveSnapshot) -> bool:
        """Return whether no solve is running or cancelling."""
        return snapshot.status not in (SolveStatus.RUNNING, SolveStatus.CANCELLING)

    def _on_state_changed(self, snapshot: SolveSnapshot) -> None:
        """Update the progress widgets in place, rebuilding the state region only when its layout changes."""
        if self._readiness is not None:
            # Checking or fixing the setup under a running solve would describe a different run.
            self._readiness.set_interactive(self._is_idle(snapshot))
        if self._chart_frame is not None and len(self._controller.cost_history) != self._charted_points:
            self._refresh_cost_chart()
        if self._state_frame is None:
            return
        if self._layout(snapshot) != self._built_layout:
            self._state_frame.rebuild()
            return
        # Progress arrives many times per second. Replacing the widgets for each update would
        # destroy the Cancel button between a press and its release, so update them in place.
        if self._message_label is not None:
            self._message_label.text = snapshot.message
        if self._progress_bar is not None:
            self._progress_bar.model.set_value(snapshot.progress or 0.0)
        if self._iteration_label is not None and snapshot.iteration is not None:
            self._iteration_label.text = str(snapshot.iteration)
        if self._cost_label is not None and snapshot.cost is not None:
            self._cost_label.text = f"{snapshot.cost:.6e}"

    def _refresh_cost_chart(self) -> None:
        """Update the cost chart with the cost history, building the chart when there is none to update."""
        frame = self._chart_frame
        if frame is None:
            return
        history = self._controller.cost_history
        if self._chart is not None and len(history) >= 2:
            # Updating in place keeps the zoom, the legend, and the readout the user set.
            self._chart.set_data(*_cost_series(history))
            self._charted_points = len(history)
            return
        frame.clear()
        with frame:
            self._build_cost_chart()

    def _build_cost_chart(self) -> None:
        """Chart the cost of every iteration so far, with the chart the Results step uses."""
        history = self._controller.cost_history
        self._charted_points = len(history)
        self._chart = None
        if len(history) < 2:
            # One point is not a trend; the Cost row above already shows it.
            return
        x_data, y_data = _cost_series(history)
        with ui.VStack(spacing=0):
            semantic_gap("subsection_to_subsection")
            section_header("Cost per Iteration")
            semantic_gap("subsection_heading_to_content")
            self._chart = JointGraphWidget(
                x_data=x_data,
                y_data=y_data,
                data_colors=[joint_color(0)],
                header_count=1,
                legends=["Cost"],
                y_unit="",
                x_unit="",
                series_labels=["Cost"],
                joint_labels=["Cost"],
                fit_height=True,
            )

    def _build_state_region(self) -> None:
        """Build the status message, progress bar, iteration and cost rows, and the buttons for the solve state."""
        snapshot = self._controller.snapshot
        self._built_layout = self._layout(snapshot)
        self._progress_bar = None
        self._iteration_label = None
        self._cost_label = None
        with ui.VStack(spacing=0):
            self._message_label = styled_label(
                snapshot.message,
                "Body / Feature / Option / Value",
                height=0,
                word_wrap=True,
                style={
                    "color": TEXT_MUTED if snapshot.status is SolveStatus.NOT_READY else TEXT_FIELD,
                    "font_size": DESIGN.body_size,
                    "font": font_for_weight(DESIGN.body_weight),
                },
            )

            if snapshot.status in (SolveStatus.RUNNING, SolveStatus.CANCELLING):
                semantic_gap("control_to_control")
                self._progress_bar = ui.ProgressBar(height=CONTROL_HEIGHT)
                self._progress_bar.model.set_value(snapshot.progress or 0.0)

            if snapshot.iteration is not None and snapshot.cost is not None:
                semantic_gap("control_to_control")
                self._iteration_label = self._value_row("Iteration", str(snapshot.iteration))
                semantic_gap("control_to_control")
                self._cost_label = self._value_row("Cost", f"{snapshot.cost:.6e}")

            semantic_gap("control_to_control")
            with ui.HStack(height=CONTROL_HEIGHT, spacing=SPACE_INLINE):
                if snapshot.status is SolveStatus.RUNNING:
                    ui.Button(
                        "Cancel",
                        width=128,
                        height=CONTROL_HEIGHT,
                        clicked_fn=self._controller.request_cancel,
                        style=BUTTON_STYLE,
                    )
                elif snapshot.status is SolveStatus.CANCELLING:
                    ui.Button(
                        "Cancelling...",
                        width=128,
                        height=CONTROL_HEIGHT,
                        enabled=False,
                        style=BUTTON_STYLE,
                    )
                else:
                    if snapshot.status is SolveStatus.COMPLETED:
                        ui.Button(
                            "View Results",
                            width=128,
                            height=CONTROL_HEIGHT,
                            clicked_fn=self._controller.view_results,
                            style=BUTTON_STYLE,
                        )
                    ui.Button(
                        _START_LABELS.get(snapshot.status, "Start Solve"),
                        width=128,
                        height=CONTROL_HEIGHT,
                        enabled=self._controller.can_start(),
                        clicked_fn=self._controller.start,
                        style=BUTTON_STYLE,
                    )
                ui.Spacer()

    @staticmethod
    def _value_row(label: str, value: str) -> ui.Label:
        """Build a labelled row and return the label that shows the value."""
        with ui.HStack(height=CONTROL_HEIGHT, spacing=SPACE_INLINE):
            styled_label(label, "Body / Feature / Option / Value", width=LABEL_WIDTH)
            # The value changes in place while the solve runs, so it takes the remaining width.
            return ui.Label(value)
