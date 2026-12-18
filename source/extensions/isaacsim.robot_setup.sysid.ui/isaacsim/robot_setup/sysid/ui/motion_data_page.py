# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Motion-data page state and Kit UI."""

from __future__ import annotations

import asyncio
import math
import os
import time
from collections.abc import Iterable
from dataclasses import dataclass, field, replace
from enum import Enum
from pathlib import Path
from typing import Callable

import numpy as np
import omni.kit.app
import omni.kit.window.popup_dialog
import omni.ui as ui
from isaacsim.gui.components.style import get_style as get_isaac_style
from isaacsim.robot_setup.sysid.ingest.trajectory_segments import (
    TelemetryChunkRunSpec,
)
from omni.kit.commands import Command, execute, register_all_commands_in_module
from omni.kit.window.filepicker import FilePickerDialog

from .backend_adapter import (
    COMMAND_ALIGNMENT_MAXIMUM,
    COMMAND_ALIGNMENT_MINIMUM,
)
from .design_tokens import (
    BG_FIELD,
    BG_HOVER,
    BORDER,
    BUTTON_STYLE,
    CONTROL_HEIGHT,
    DESIGN,
    DIVIDER,
    FIELD_STYLE,
    HELPER_TEXT_STYLE,
    LABEL_WIDTH,
    SPACE_INLINE,
    SPACE_XS,
    TEXT_FIELD,
    TEXT_MUTED,
    TEXT_PRIMARY,
    TEXT_SECONDARY,
    font_for_weight,
)
from .ui_components import (
    ComboProperty,
    StringProperty,
    centered_radio_button,
    section_header,
    semantic_gap,
    set_standard_tooltip,
    style_with_standard_tooltip,
    styled_label,
)


class TelemetrySource(str, Enum):
    """Telemetry file formats the Source Type control offers, valued by their display labels."""

    CSV = "CSV"
    ROS2_BAG = "ROS 2 bag"
    MCAP = "MCAP"
    LEROBOT = "LeRobot"


class ChunkSelection(str, Enum):
    """Whether segments come from automatic chunking or from explicit user edits."""

    AUTOMATIC = "Automatic"
    EXPLICIT = "Explicit"


class MotionDataStatus(str, Enum):
    """Readiness of the motion-data page, from no source selected to ready to solve."""

    EMPTY = "empty"
    LOADED = "loaded"
    INVALID = "invalid"
    READY = "ready"


SOURCE_OPTIONS = tuple(source.value for source in TelemetrySource)
_ICON_DIR = Path(__file__).resolve().parents[4] / "data" / "icons"
_OFFSET_PATTERN_PATH = _ICON_DIR / "offsetPattern.png"
_COMPLETED_CHECKMARK_PATH = _ICON_DIR / "Completed Checkmark.svg"
_FAILED_CHECKMARK_PATH = _ICON_DIR / "Failed.svg"


@dataclass(frozen=True)
class _MotionDataCheck:
    """Display text for one loaded-data check, covering its pass and failure labels, details, and fix hint."""

    key: str
    pass_label: str
    failure_label: str
    pass_detail: str
    failure_detail: str
    fix: str


@dataclass(frozen=True)
class MotionDataValidationResult:
    """One compact page-validation result derived from loaded-data checks."""

    key: str
    passed: bool
    label: str
    message: str


_MOTION_DATA_CHECKS = (
    _MotionDataCheck(
        "files",
        "Files loaded",
        "Files not loaded",
        "The motion data and segment files loaded successfully.",
        "One or more required motion-data files could not be loaded.",
        "Check the source paths and file formats, then select Load Data.",
    ),
    _MotionDataCheck(
        "timing",
        "Timing valid",
        "Timing invalid",
        "The timestamps are finite, ordered, and contain enough samples.",
        "The timestamps are missing, invalid, or not strictly increasing.",
        "Sort the recording by time, remove duplicate samples, and reload the data.",
    ),
    _MotionDataCheck(
        "signals",
        "Required signals available",
        "Required signals missing",
        "Position, velocity, and command signals are available.",
        "Position, velocity, or command data is missing or contains invalid values.",
        "Correct the channel mapping or source data, then reload the data.",
    ),
    _MotionDataCheck(
        "segments",
        "Segment definitions valid",
        "Segment definitions invalid",
        "All segments are within the recording and do not overlap.",
        "One or more segments are outside the recording or overlap another segment.",
        "Adjust the segment start and end times, then reload the data.",
    ),
    _MotionDataCheck(
        "optional-signals",
        "Optional signals valid",
        "Optional signals invalid",
        "Every available optional signal contains finite values.",
        "An optional signal contains NaN or infinite values.",
        "Correct or remove the invalid optional channel, then reload the data.",
    ),
    _MotionDataCheck(
        "sample-timing",
        "Sample timing stable",
        "Sample timing unstable",
        "The recording uses a consistent sample interval.",
        "The sample interval varies more than the recommended limit.",
        "Resample the recording to a consistent interval, then reload the data.",
    ),
    _MotionDataCheck(
        "joint-excitation",
        "Joint excitation sufficient",
        "Joint excitation insufficient",
        "Every joint has enough motion variation for identification.",
        "One or more joints have too little position or velocity variation.",
        "Record motion that moves the affected joints farther and at varied speeds.",
    ),
    _MotionDataCheck(
        "command-signal",
        "Command signal valid",
        "Command signal invalid",
        "The mapped command signal is distinct from measured joint position.",
        "The command signal matches measured position and may be mapped incorrectly.",
        "Map the recorded controller command or target signal, then reload the data.",
    ),
    _MotionDataCheck(
        "command-alignment",
        "Command alignment valid",
        "Command alignment invalid",
        "Command and measured response timing are aligned.",
        "The measured response is delayed relative to the command signal.",
        "Set Command Offset to compensate for the common delay, then reload the data.",
    ),
    _MotionDataCheck(
        "validation-holdout",
        "Validation holdout configured",
        "Validation holdout missing",
        "At least one segment is reserved for validation.",
        "No segment is reserved to validate the fitted result.",
        "Assign at least one representative segment to Validation.",
    ),
)


def motion_data_validation_results(
    state: MotionDataState,
) -> tuple[MotionDataValidationResult, ...]:
    """Return the real pass/fail checks already calculated for Motion Data."""
    passed_labels = set(state.checks)
    return tuple(
        MotionDataValidationResult(
            key=check.key,
            passed=check.pass_label in passed_labels,
            label=(check.pass_label if check.pass_label in passed_labels else check.failure_label),
            message=(check.pass_detail if check.pass_label in passed_labels else _failure_message(check, state)),
        )
        for check in _MOTION_DATA_CHECKS
    )


def _failure_message(check: _MotionDataCheck, state: MotionDataState) -> str:
    """Describe a failed check, with the measured delay and the offset that corrects it when known."""
    lag = state.detected_command_lag_seconds
    correction = state.suggested_command_alignment_seconds
    if check.key != "command-alignment" or lag is None or correction is None:
        return check.failure_detail
    # The delay is measured on the loaded, already shifted data, so the correction adds to the offset.
    offset = float(state.command_alignment_seconds) + float(correction)
    return f"The measured response trails the command by {lag:.3f} sec. Set Command Offset to {offset:.5f}."


def release_shared_samples(segments: list[TelemetryChunkRunSpec], times: np.ndarray) -> bool:
    """Start a segment after a sample it would share with an earlier segment of the other data use.

    Segments include the samples at both of their ends. Where a training and a validation segment
    meet on a sample, as after a split at a sample time, both would hold that sample and the
    holdout would no longer be unseen data. The sample stays with the earlier segment and the
    later one starts at the next sample.

    Args:
        segments: Segment definitions, edited in place.
        times: Sample times of the loaded recording, ascending.

    Returns:
        Whether any segment was moved.
    """
    times = np.asarray(times, dtype=np.float64).reshape(-1)
    if times.size < 2:
        return False
    tolerance = 4.0 * float(np.spacing(max(abs(times[0]), abs(times[-1]))))
    moved = False
    for index in sorted(range(len(segments)), key=lambda position: float(segments[position].start)):
        later = segments[index]
        for earlier in segments:
            if earlier is later or earlier.role == later.role or float(earlier.start) > float(later.start):
                continue
            end = float(earlier.end)
            shared = (times >= float(later.start) - tolerance) & (times <= end + tolerance)
            if not shared.any():
                continue
            following = times[times > end + tolerance]
            if following.size and float(later.end) - float(following[0]) >= SEGMENT_MINIMUM_SECONDS:
                later = replace(later, start=float(following[0]))
                segments[index] = later
                moved = True
    return moved


def segment_span(segments: Iterable[object]) -> tuple[float, float] | None:
    """Return the time span the segments cover, from the earliest start to the latest end.

    Args:
        segments: Segment definitions with ``start`` and ``end`` in recording time.

    Returns:
        Start and end time, or ``None`` when there is no segment with a positive duration.
    """
    bounds = [(float(segment.start), float(segment.end)) for segment in segments]
    bounds = [(start, end) for start, end in bounds if end > start]
    if not bounds:
        return None
    return min(start for start, _ in bounds), max(end for _, end in bounds)


_HOLDOUT_PASS_LABEL = "Validation holdout configured"
SEGMENT_MINIMUM_SECONDS = 0.1
_WEIGHT_MINIMUM = 0.01
_WEIGHT_MAXIMUM = 1.0
_SEGMENT_ROLE_COLORS = {
    "train": 0xFF6D887C,
    "validation": 0xFFC28D4A,
}
_OFFSET_COLOR = 0xFF45565D
_DATA_USE_WIDTH = 364
_DATA_USE_OPTIONS_WIDTH = 204
_WEIGHT_LABEL_WIDTH = 46
_WEIGHT_FIELD_WIDTH = 112
_SEGMENT_TIME_FIELD_WIDTH = 112
_RADIO_TO_LABEL_LAYOUT_GAP = 0
_OPTION_TO_RADIO_LAYOUT_GAP = 9
_DATA_USE_OPTIONS = (
    ("Validation", "validation", 60),
    ("Training", "train", 52),
)
_ACCORDION_STYLE = {
    "CollapsableFrame": {
        "background_color": 0x00000000,
        "secondary_color": 0x00000000,
        "border_width": 0,
        "padding": 0,
    },
    "CollapsableFrame:hovered": {
        "background_color": 0x00000000,
        "secondary_color": 0x00000000,
    },
    "CollapsableFrame:pressed": {
        "background_color": 0x00000000,
        "secondary_color": 0x00000000,
    },
}
_TIMELINE_HEIGHT = 116
_TIMELINE_INSET = 11
_TIMELINE_HORIZONTAL_INSET = 21
_TIMELINE_TICK_HEIGHT = 24
_TIMELINE_SEGMENT_GAP = 6
_TIMELINE_SEGMENT_HEIGHT = 64
_PLAYHEAD_WIDTH = 18
_PLAYHEAD_HALF_WIDTH = _PLAYHEAD_WIDTH / 2
_PLAYHEAD_OFFSET_Y = _TIMELINE_INSET + 14
_PLAYHEAD_HEIGHT = _TIMELINE_HEIGHT - _PLAYHEAD_OFFSET_Y - _TIMELINE_INSET
_PLAYHEAD_LINE_HEIGHT = _PLAYHEAD_HEIGHT - 8


def _darken_color(color: int, factor: float = 0.82) -> int:
    """Darken an OmniUI ABGR color while preserving its alpha channel."""
    red = round((color & 0xFF) * factor)
    green = round(((color >> 8) & 0xFF) * factor)
    blue = round(((color >> 16) & 0xFF) * factor)
    return (color & 0xFF000000) | (blue << 16) | (green << 8) | red


def _segment_surface_style(
    role: str,
    *,
    selected: bool = False,
    hovered: bool = False,
) -> dict[str, object]:
    """Return the shared visual properties for timeline segments and role swatches."""
    background = _darken_color(
        _SEGMENT_ROLE_COLORS.get(role, BG_FIELD),
        factor=0.90,
    )
    if selected:
        background = _darken_color(background, factor=0.94)
    if hovered:
        background = _darken_color(background, factor=0.88)
    return {
        "background_color": background,
        "border_color": 0xFFFFFFFF if selected else background,
        "border_width": 2 if selected else 0,
        "border_radius": 0,
        "padding": 0,
    }


def _offset_surface_style() -> dict[str, object]:
    """Return the shared visual properties for the timeline offset and its swatch."""
    return {
        "background_color": _OFFSET_COLOR,
        "border_width": 0,
        "border_radius": 0,
    }


@dataclass
class MotionDataState:
    """Motion-data page state shared by the UI and the load and solve steps.

    Holds the source selection, the command offset, the loaded time range, the segment list with its
    selection, the playback settings, and the results of the loaded-data checks.
    """

    source_type: TelemetrySource = TelemetrySource.CSV
    source_path: str = ""
    mapping_path: str = ""
    manifest_path: str = ""
    command_alignment_seconds: float = 0.0
    loaded_start_time: float = 0.0
    loaded_end_time: float = 0.0
    chunk_selection: ChunkSelection = ChunkSelection.AUTOMATIC
    train_fraction: float = 0.8
    minimum_chunk_seconds: float = 1.0
    validation_error: str = ""
    loaded: bool = False
    needs_reload: bool = False
    segments: list[TelemetryChunkRunSpec] = field(default_factory=list)
    selected_segments: set[int] = field(default_factory=set)
    play_position: float = 0.0
    loop_playback: bool = False
    playback_speed: float = 1.0
    segment_timeline_played: bool = False
    checks: tuple[str, ...] = ()
    detected_command_lag_samples: float | None = None
    detected_command_lag_seconds: float | None = None
    suggested_command_alignment_seconds: float | None = None

    @property
    def status(self) -> MotionDataStatus:
        """Get the page status derived from the source, load, and segment fields.

        Returns:
            ``INVALID`` when a validation error is set, ``EMPTY`` when no source path is set, ``READY`` when
            data is loaded with a positive time range, no reload is pending, and at least one segment exists,
            and ``LOADED`` otherwise.
        """
        if self.validation_error:
            return MotionDataStatus.INVALID
        if not self.source_path:
            return MotionDataStatus.EMPTY
        if not self.loaded or self.loaded_end_time <= self.loaded_start_time:
            return MotionDataStatus.LOADED
        if self.needs_reload:
            return MotionDataStatus.LOADED
        if not self.segments:
            return MotionDataStatus.LOADED
        return MotionDataStatus.READY

    @property
    def selected(self) -> list[TelemetryChunkRunSpec]:
        """Get the selected segments in timeline index order.

        Returns:
            Selected segment definitions, ignoring selection indices outside the segment list.
        """
        return [self.segments[index] for index in sorted(self.selected_segments) if 0 <= index < len(self.segments)]

    def select_segment(self, index: int, *, additive: bool = False) -> None:
        """Select a segment and move the play position to the start of the first selected segment.

        An out-of-range index is ignored.

        Args:
            index: Segment index.
            additive: Whether to toggle the segment in the current selection rather than replace the selection.
        """
        if not 0 <= index < len(self.segments):
            return
        if additive:
            if index in self.selected_segments:
                self.selected_segments.remove(index)
            else:
                self.selected_segments.add(index)
        else:
            self.selected_segments = {index}
        if self.selected_segments:
            first = min(self.selected_segments)
            self.play_position = float(self.segments[first].start)

    def mixed_value(self, name: str) -> tuple[object | None, bool]:
        """Read one attribute across the selected segments.

        Args:
            name: Segment attribute name.

        Returns:
            The first selected segment's value and whether any other selected segment differs from it, or
            ``(None, False)`` when nothing is selected.
        """
        values = [getattr(segment, name) for segment in self.selected]
        if not values:
            return None, False
        return values[0], any(value != values[0] for value in values[1:])

    def refresh_holdout_check(self) -> None:
        """Recompute the validation-holdout check from the current segment roles.

        The other checks describe the loaded recording; this one depends only on how the
        segments are used, so it follows segment edits without reloading the data.
        """
        if not self.loaded:
            return
        checks = [label for label in self.checks if label != _HOLDOUT_PASS_LABEL]
        if any(segment.role == "validation" for segment in self.segments):
            checks.append(_HOLDOUT_PASS_LABEL)
        self.checks = tuple(checks)

    def segment_bounds_limits(self, index: int) -> tuple[float, float]:
        """Return the earliest start and latest end a segment may take without overlapping its neighbors.

        Args:
            index: Segment index.

        Returns:
            Lower and upper time limits in recording time.
        """
        segment = self.segments[index]
        others = [other for position, other in enumerate(self.segments) if position != index]
        lower = max(
            [float(self.loaded_start_time)]
            + [float(other.end) for other in others if float(other.end) <= float(segment.start)]
        )
        upper = min(
            [float(self.loaded_end_time)]
            + [float(other.start) for other in others if float(other.start) >= float(segment.end)]
        )
        return lower, upper

    def set_segment_bounds(self, index: int, *, start: float | None = None, end: float | None = None) -> bool:
        """Move one edge of a segment, keeping it inside the recording and clear of its neighbors.

        Args:
            index: Segment index.
            start: New start in recording time, or ``None`` to keep it.
            end: New end in recording time, or ``None`` to keep it.

        Returns:
            Whether the segment changed.
        """
        if not 0 <= index < len(self.segments):
            return False
        segment = self.segments[index]
        lower, upper = self.segment_bounds_limits(index)
        new_start = float(segment.start) if start is None else float(start)
        new_end = float(segment.end) if end is None else float(end)
        if not (math.isfinite(new_start) and math.isfinite(new_end)):
            return False
        new_start = min(max(new_start, lower), upper)
        new_end = min(max(new_end, lower), upper)
        if new_end - new_start < SEGMENT_MINIMUM_SECONDS:
            return False
        if (new_start, new_end) == (float(segment.start), float(segment.end)):
            return False
        self.segments[index] = replace(segment, start=new_start, end=new_end)
        return True

    def split_segment(self, index: int, time: float) -> bool:
        """Split a segment in two, at ``time`` when it lies inside the segment and at the midpoint otherwise.

        Both halves keep the segment's data use, tag, and weight. The later half becomes the selection.

        Args:
            index: Segment index.
            time: Preferred split point in recording time.

        Returns:
            Whether the segment was split.
        """
        if not 0 <= index < len(self.segments):
            return False
        segment = self.segments[index]
        start, end = float(segment.start), float(segment.end)
        if end - start < 2.0 * SEGMENT_MINIMUM_SECONDS:
            return False
        split = float(time)
        if not start + SEGMENT_MINIMUM_SECONDS <= split <= end - SEGMENT_MINIMUM_SECONDS:
            split = 0.5 * (start + end)
        name = segment.display_name(index)
        self.segments[index : index + 1] = [
            replace(segment, name=f"{name} A", end=split),
            replace(segment, name=f"{name} B", start=split),
        ]
        self.selected_segments = {index + 1}
        self.play_position = split
        self.refresh_holdout_check()
        return True

    def remove_selected_segments(self) -> bool:
        """Remove the selected segments, always leaving at least one.

        Returns:
            Whether any segment was removed.
        """
        doomed = {index for index in self.selected_segments if 0 <= index < len(self.segments)}
        if not doomed or len(doomed) >= len(self.segments):
            return False
        self.segments[:] = [segment for index, segment in enumerate(self.segments) if index not in doomed]
        self.selected_segments = {min(min(doomed), len(self.segments) - 1)}
        self.refresh_holdout_check()
        return True


class RemoveMotionSegmentsCommand(Command):
    """Remove selected timeline segments through Kit's undo stack."""

    def __init__(
        self,
        state: MotionDataState,
        on_changed: Callable[[MotionDataState], None],
        rebuild: Callable[[], None],
    ) -> None:
        self._state = state
        self._on_changed = on_changed
        self._rebuild = rebuild
        self._segments = list(state.segments)
        self._selected_segments = set(state.selected_segments)
        self._checks = tuple(state.checks)
        self._play_position = float(state.play_position)
        self._chunk_selection = state.chunk_selection
        self._removed = False

    def do(self) -> bool:
        """Remove the selected segments, mark the segment list as explicit, and notify the page.

        Returns:
            Whether any segment was removed.
        """
        self._removed = self._state.remove_selected_segments()
        if self._removed:
            self._state.chunk_selection = ChunkSelection.EXPLICIT
            self._publish()
        return self._removed

    def undo(self) -> None:
        """Restore the segments, selection, checks, play position, and chunk selection captured at creation."""
        if not self._removed:
            return
        self._state.segments[:] = self._segments
        self._state.selected_segments = set(self._selected_segments)
        self._state.checks = self._checks
        self._state.play_position = self._play_position
        self._state.chunk_selection = self._chunk_selection
        self._publish()

    def _publish(self) -> None:
        """Report the changed state to its owner and rebuild the page."""
        self._on_changed(self._state)
        self._rebuild()


class MotionDataPage:
    """Build the motion-data controls from one externally owned state."""

    def __init__(
        self,
        state: MotionDataState,
        *,
        rebuild: Callable[[], None],
        on_changed: Callable[[MotionDataState], None] | None = None,
        on_load: Callable[[], None] | None = None,
        robot_preview_path: Callable[[], str | None] | None = None,
        on_match_viewport: Callable[[], None] | None = None,
        on_preview_time: Callable[[float], None] | None = None,
        defaults: MotionDataState | None = None,
    ) -> None:
        self.state = state
        # Source a new session starts from: what the Source controls compare with and reset to.
        self._defaults = defaults or MotionDataState()
        # Source controls of the last build, by the name of the state field each one edits.
        self._source_controls: dict[str, ComboProperty | StringProperty] = {}
        self._rebuild = rebuild
        self._on_changed = on_changed or (lambda _state: None)
        self._on_load = on_load
        self._robot_preview_path = robot_preview_path or (lambda: None)
        self._on_match_viewport = on_match_viewport
        self._on_preview_time = on_preview_time
        alignment = float(self.state.command_alignment_seconds)
        self.state.command_alignment_seconds = (
            min(
                max(alignment, COMMAND_ALIGNMENT_MINIMUM),
                COMMAND_ALIGNMENT_MAXIMUM,
            )
            if math.isfinite(alignment)
            else COMMAND_ALIGNMENT_MINIMUM
        )
        self._mixed_color = get_isaac_style()["Label::mixed_overlay"]["color"]
        self._file_picker: FilePickerDialog | None = None
        self._confirm_remove_dialog = None
        self._last_file_picker_directory: Path | None = None
        self._play_task: asyncio.Task | None = None
        self._play_position_model: object | None = None
        self._updating_play_position = False
        self._timeline_surface: ui.Widget | None = None
        self._playhead_placer: ui.Placer | None = None
        self._updating_playhead = False
        self._playhead_dragging = False
        self._offset_block: ui.Widget | None = None
        self._offset_label: ui.Label | None = None
        self._offset_tile_columns = 1
        self._timeline_tick_labels: list[ui.Label] = []
        self._timeline_summary_label: ui.Label | None = None
        self._segment_title_labels: dict[int, ui.Label] = {}
        self._segment_weight_labels: dict[int, ui.Label] = {}
        self._source_expanded = True

    def is_playing(self) -> bool:
        """Return whether timeline playback is running."""
        return self._play_task is not None and not self._play_task.done()

    def stop_playback(self) -> None:
        """Stop timeline playback, leaving the playhead where it is."""
        if self._play_task is not None:
            self._play_task.cancel()
            self._play_task = None

    def cleanup(self) -> None:
        """Stop timeline playback and close the file picker and the remove-confirmation dialog."""
        self.stop_playback()
        if self._file_picker is not None:
            self._file_picker.hide()
            self._file_picker = None
        if self._confirm_remove_dialog is not None:
            self._confirm_remove_dialog.hide()
            self._confirm_remove_dialog = None

    def build(self) -> None:
        """Build the source and robot viewport row followed by the segment timeline section.

        Call inside an open ``omni.ui`` container.
        """
        with ui.VStack(spacing=0):
            self._build_source()
            semantic_gap("viewport_to_following_section")
            self._build_timeline()

    def _build_source(self) -> None:
        """Build the collapsible Source controls beside the robot viewport preview."""
        with ui.HStack(height=365, spacing=DESIGN.section_column_gap):
            with ui.HStack(width=ui.Fraction(1), spacing=0):
                with ui.HStack(spacing=0):
                    with ui.VStack(spacing=0):
                        source_frame = ui.CollapsableFrame(
                            title="Source",
                            collapsed=not self._source_expanded,
                            height=0,
                            identifier="motion_data_source_accordion",
                            style=_ACCORDION_STYLE,
                            build_header_fn=self._build_source_accordion_header,
                            collapsed_changed_fn=self._on_source_collapsed,
                        )
                        with source_frame:
                            with ui.VStack(spacing=0):
                                semantic_gap("section_heading_to_child")
                                self._source_controls["source_type"] = ComboProperty(
                                    "Source Type",
                                    SOURCE_OPTIONS,
                                    SOURCE_OPTIONS.index(self.state.source_type.value),
                                    tooltip="Telemetry source type.",
                                    on_changed=self._set_source_type,
                                    identifier="motion_data_source_type",
                                    default_index=SOURCE_OPTIONS.index(self._defaults.source_type.value),
                                )
                                semantic_gap("control_to_control")
                                self._build_path_property(
                                    "Motion Data",
                                    "source_path",
                                    tooltip="Recorded motion data source.",
                                    extensions=self._source_extensions(),
                                )
                                semantic_gap("control_to_control")
                                self._build_path_property(
                                    "Motion Data Mapping",
                                    "mapping_path",
                                    tooltip="Optional JSON or YAML channel mapping.",
                                    extensions=(".json", ".yaml", ".yml"),
                                )
                                semantic_gap("control_to_control")
                                self._build_path_property(
                                    "Segment Definition",
                                    "manifest_path",
                                    tooltip="Run folder or manifest containing segment definitions.",
                                    extensions=(".json", ".yaml", ".yml"),
                                )
                                semantic_gap("control_to_control")
                                self._build_load_button_row()
                        ui.Spacer()
            with ui.HStack(width=ui.Fraction(1), spacing=0):
                with ui.VStack(spacing=0):
                    section_header("Robot Viewport", large=True, divider=False)
                    semantic_gap("section_heading_to_child")
                    with ui.ZStack(
                        height=327,
                        identifier="motion_data_robot_viewport",
                    ):
                        ui.Rectangle(style={"background_color": 0xFF1A1A1A, "border_radius": 3})
                        preview_path = self._robot_preview_path()
                        if preview_path:
                            ui.Image(
                                preview_path,
                                fill_policy=ui.FillPolicy.PRESERVE_ASPECT_FIT,
                            )
                        else:
                            styled_label(
                                "Robot preview becomes available after a robot is loaded.",
                                HELPER_TEXT_STYLE,
                                alignment=ui.Alignment.CENTER,
                                word_wrap=True,
                                style=self._text_style(TEXT_MUTED),
                            )
                        if self._on_match_viewport is not None:
                            with ui.VStack(spacing=0):
                                ui.Spacer(height=SPACE_XS)
                                with ui.HStack(height=22, spacing=SPACE_XS):
                                    ui.Spacer(width=SPACE_XS)
                                    ui.Button(
                                        "Match Viewport",
                                        width=125,
                                        height=22,
                                        clicked_fn=self._on_match_viewport,
                                    )
                                    ui.Spacer()
                                ui.Spacer()

    def _build_path_property(self, label: str, name: str, *, tooltip: str, extensions: tuple[str, ...]) -> None:
        """Build a file path field. The field clips a long path, so its tooltip shows all of it."""

        def changed(value: str) -> None:
            """Store the edited path and show it in full in the field's tooltip."""
            self._set(name, value)
            set_standard_tooltip(path_property.field, value)
            if not path_property.editing:
                # A reset, unlike typing, is a complete value: show the page without the data it unloaded.
                self._rebuild()

        path_property = StringProperty(
            label,
            getattr(self.state, name),
            tooltip=tooltip,
            on_changed=changed,
            on_pick=lambda: self._open_file_picker(name, f"Select {label}", extensions),
            picker_kind="file",
            default=getattr(self._defaults, name),
        )
        set_standard_tooltip(path_property.field, str(getattr(self.state, name)))
        self._source_controls[name] = path_property

    def _build_source_accordion_header(
        self,
        collapsed: bool,
        title: str,
    ) -> None:
        """Build the Source accordion header, which carries the load button while the section is collapsed."""
        with ui.HStack(height=26, spacing=0):
            ui.Spacer(width=4)
            with ui.VStack(width=10):
                ui.Spacer()
                triangle = ui.Triangle(
                    height=7 if collapsed else 5,
                    width=5 if collapsed else 7,
                    style={
                        "background_color": TEXT_MUTED,
                        "color": TEXT_MUTED,
                    },
                )
                triangle.alignment = ui.Alignment.RIGHT_CENTER if collapsed else ui.Alignment.CENTER_BOTTOM
                ui.Spacer()
            ui.Spacer(width=4)
            styled_label(
                title,
                "Section Heading",
                width=0,
                height=26,
                alignment=ui.Alignment.LEFT_CENTER,
                style={
                    "color": TEXT_PRIMARY,
                    "font_size": DESIGN.section_size,
                    "font": font_for_weight(DESIGN.section_weight),
                },
            )
            ui.Spacer()
            if collapsed:
                self._build_load_button()

    def _build_load_button_row(self) -> None:
        """Build the right-aligned load button row at the bottom of the Source controls."""
        with ui.HStack(height=CONTROL_HEIGHT):
            ui.Spacer()
            self._build_load_button()

    def _build_load_button(self) -> None:
        """Build the Load Data button, labeled Reload Data once data is loaded; skipped without a load callback."""
        if self._on_load is None:
            return
        ui.Button(
            "Reload Data" if self.state.loaded else "Load Data",
            width=144,
            height=CONTROL_HEIGHT,
            clicked_fn=self._on_load,
            style=BUTTON_STYLE,
            identifier="motion_data_load",
        )

    def _build_timeline(self) -> None:
        """Build the Segment Timeline section, using the disabled placeholder until data is loaded."""
        with ui.HStack(height=CONTROL_HEIGHT, spacing=SPACE_INLINE):
            section_header("Segment Timeline", large=True, divider=False)
            ui.Spacer()
            if self.state.loaded:
                self._timeline_summary_label = ui.Label(
                    self._timeline_summary(),
                    width=0,
                    alignment=ui.Alignment.RIGHT_CENTER,
                    style=self._text_style(TEXT_MUTED),
                )
        semantic_gap("section_heading_to_child")
        if not self.state.loaded:
            self._build_empty_timeline()
            return

        self._build_timeline_track()
        semantic_gap("control_to_control")
        self._build_playback_controls()
        semantic_gap("section_to_section")
        self._build_selected_segment()

    def _build_empty_timeline(self) -> None:
        """Build the placeholder timeline with disabled playback and segment controls, and the load error if any."""
        if self.state.validation_error:
            # The message names files and can be longer than the page is wide.
            error_label = ui.Label(
                self.state.validation_error,
                height=CONTROL_HEIGHT,
                alignment=ui.Alignment.LEFT_CENTER,
                elided_text=True,
                tooltip=self.state.validation_error,
                identifier="motion_data_load_error",
                style=style_with_standard_tooltip("Label", self._text_style(self._mixed_color)),
            )
            set_standard_tooltip(error_label, self.state.validation_error)
            semantic_gap("control_to_control")
        with ui.ZStack(height=_TIMELINE_HEIGHT):
            ui.Rectangle(
                style={
                    "background_color": BG_FIELD,
                    "border_color": BORDER,
                    "border_width": 1,
                    "border_radius": 2,
                }
            )
            with ui.VStack(spacing=0):
                ui.Spacer(height=_TIMELINE_INSET)
                with ui.HStack(height=_TIMELINE_TICK_HEIGHT, spacing=0):
                    self._build_timeline_ticks(tuple(str(tick) for tick in range(11)))
                ui.Spacer()
        semantic_gap("control_to_control")
        with ui.HStack(height=CONTROL_HEIGHT, spacing=SPACE_INLINE):
            self._build_command_offset()
            self._transport_button(
                "icoScissors.svg",
                "Split at playhead",
                lambda: None,
                enabled=False,
            )
            self._build_null_field(width=72)
            for icon, tooltip in (
                ("transportStart.svg", "Go to start"),
                ("transportPrevious.svg", "Previous segment boundary"),
                ("transportPlay.svg", "Play"),
                ("transportNext.svg", "Next segment boundary"),
                ("transportEnd.svg", "Go to end"),
                ("transportLoop.svg", "Loop"),
            ):
                self._transport_button(
                    icon,
                    tooltip,
                    lambda: None,
                    enabled=False,
                )
            self._build_playback_speed(enabled=False)
            ui.Spacer()
        semantic_gap("section_to_section")
        with ui.HStack(height=CONTROL_HEIGHT, spacing=SPACE_INLINE):
            section_header("Selected Motion Segment", large=True, divider=False)
            ui.Spacer()
            styled_label(
                "None Selected",
                "Body / Feature / Option / Value",
                width=0,
                alignment=ui.Alignment.RIGHT_CENTER,
                style=self._text_style(TEXT_MUTED),
            )
        semantic_gap("section_heading_to_child")
        with ui.VStack(spacing=0):
            self._build_disabled_string("Name")
            semantic_gap("control_to_control")
            self._build_disabled_string("Tag")
            semantic_gap("control_to_control")
            with ui.HStack(height=CONTROL_HEIGHT, spacing=SPACE_INLINE):
                self._build_disabled_data_use()
                ui.Spacer(width=SPACE_INLINE)
                self._build_disabled_string(
                    "Weight",
                    width=_WEIGHT_LABEL_WIDTH + SPACE_INLINE + _WEIGHT_FIELD_WIDTH,
                    label_width=_WEIGHT_LABEL_WIDTH,
                    field_width=_WEIGHT_FIELD_WIDTH,
                    label_to_field_gap=SPACE_INLINE,
                    value="--",
                )
                ui.Spacer()

    def _build_disabled_data_use(self) -> None:
        """Build the Data Use row with a blank swatch and disabled radio buttons."""
        with ui.HStack(width=_DATA_USE_WIDTH, height=CONTROL_HEIGHT, spacing=0):
            styled_label(
                "Data Use",
                "Body / Feature / Option / Value",
                width=LABEL_WIDTH,
                alignment=ui.Alignment.LEFT_CENTER,
                style=self._text_style(TEXT_MUTED),
            )
            with ui.HStack(
                width=_DATA_USE_OPTIONS_WIDTH,
                height=CONTROL_HEIGHT,
                spacing=0,
            ):
                self._build_data_use_swatch("", enabled=False)
                ui.Spacer(width=SPACE_INLINE)
                for index, (label, _role, label_width) in enumerate(_DATA_USE_OPTIONS):
                    centered_radio_button(
                        enabled=False,
                        style=self._radio_style(),
                    )
                    ui.Spacer(width=_RADIO_TO_LABEL_LAYOUT_GAP)
                    text = styled_label(
                        label,
                        "Body / Feature / Option / Value",
                        width=label_width,
                        alignment=ui.Alignment.LEFT_CENTER,
                        style={
                            **self._text_style(TEXT_MUTED),
                            "margin_width": 0,
                        },
                    )
                    text.enabled = False
                    if index == 0:
                        ui.Spacer(width=_OPTION_TO_RADIO_LAYOUT_GAP)

    def _build_disabled_string(
        self,
        label: str,
        *,
        width: object = ui.Fraction(1),
        label_width: object = LABEL_WIDTH,
        field_width: object = ui.Fraction(1),
        label_to_field_gap: int = 0,
        value: str = "",
    ) -> None:
        """Build a muted label with a disabled text field, or a ``--`` placeholder when ``value`` is ``--``."""
        with ui.HStack(width=width, height=CONTROL_HEIGHT, spacing=0):
            styled_label(
                label,
                "Body / Feature / Option / Value",
                width=label_width,
                alignment=ui.Alignment.LEFT_CENTER,
                style=self._text_style(TEXT_MUTED),
            )
            if label_to_field_gap:
                ui.Spacer(width=label_to_field_gap)
            if value == "--":
                self._build_null_field(width=field_width)
            else:
                field = ui.StringField(
                    width=field_width,
                    height=CONTROL_HEIGHT,
                    style=FIELD_STYLE,
                )
                field.model.set_value(value)
                field.enabled = False

    def _build_null_field(self, *, width: object) -> None:
        """Build a disabled field-shaped box that shows ``--``."""
        with ui.ZStack(width=width, height=CONTROL_HEIGHT):
            ui.Rectangle(
                style={
                    "background_color": FIELD_STYLE[":disabled"]["background_color"],
                    "border_radius": FIELD_STYLE[":disabled"]["border_radius"],
                }
            )
            ui.Label(
                "--",
                alignment=ui.Alignment.CENTER,
                style=self._text_style(TEXT_MUTED),
            )

    def _build_command_offset(self) -> None:
        """Build the Command Offset label, pattern swatch, and drag field; ending an edit reloads the data."""
        with ui.HStack(
            width=0,
            height=CONTROL_HEIGHT,
            spacing=0,
        ):
            styled_label(
                "Command Offset",
                "Body / Feature / Option / Value",
                width=0,
                alignment=ui.Alignment.LEFT_CENTER,
                style=self._text_style(TEXT_SECONDARY),
            )
            ui.Spacer(width=SPACE_INLINE)
            with ui.Frame(
                width=CONTROL_HEIGHT,
                height=CONTROL_HEIGHT,
                horizontal_clipping=True,
                vertical_clipping=True,
            ):
                self._build_offset_surface(tile_rows=1, tile_columns=1)
            ui.Spacer(width=SPACE_INLINE)
            field = ui.FloatDrag(
                width=90,
                height=CONTROL_HEIGHT,
                min=COMMAND_ALIGNMENT_MINIMUM,
                max=COMMAND_ALIGNMENT_MAXIMUM,
                step=0.01,
                style=FIELD_STYLE,
            )
            field.model.set_value(self.state.command_alignment_seconds)
            field.model.add_value_changed_fn(
                lambda model: self._set_command_offset(
                    model.get_value_as_float(),
                    model=model,
                )
            )
            field.model.add_end_edit_fn(lambda _model: self._reload_after_offset_edit())

    def _build_timeline_track(self) -> None:
        """Build the timeline track with tick labels, the offset block, segment tiles, and the draggable playhead."""
        self._timeline_surface = ui.ZStack(height=_TIMELINE_HEIGHT)
        self._timeline_tick_labels = []
        self._segment_title_labels = {}
        self._segment_weight_labels = {}
        with self._timeline_surface:
            ui.Rectangle(
                style={
                    "background_color": BG_FIELD,
                    "border_color": BORDER,
                    "border_width": 1,
                    "border_radius": 2,
                }
            )
            with ui.VStack(spacing=0):
                display_start, display_end = self._timeline_extent()
                values = self._timeline_tick_values(display_start, display_end)
                ui.Spacer(height=_TIMELINE_INSET)
                self._build_timeline_ticks(values, capture=True)
                ui.Spacer(height=_TIMELINE_SEGMENT_GAP)
                with ui.HStack(height=_TIMELINE_SEGMENT_HEIGHT, spacing=0):
                    ui.Spacer(width=_TIMELINE_HORIZONTAL_INSET)
                    with ui.HStack(width=ui.Fraction(1), spacing=1):
                        offset = self._timeline_offset()
                        cursor = display_start
                        self._build_offset_block(offset)
                        cursor += offset
                        for index, segment in enumerate(self.state.segments):
                            shifted_start = float(segment.start) + offset
                            shifted_end = float(segment.end) + offset
                            gap = max(shifted_start - cursor, 0.0)
                            if gap > 0.0:
                                ui.Spacer(width=ui.Fraction(gap))
                            self._build_segment(index, segment)
                            cursor = max(cursor, shifted_end)
                        trailing = max(
                            display_end - cursor,
                            0.0,
                        )
                        if trailing > 0.0:
                            ui.Spacer(width=ui.Fraction(trailing))
                    ui.Spacer(width=_TIMELINE_HORIZONTAL_INSET)
                ui.Spacer(height=_TIMELINE_INSET)
            self._playhead_placer = ui.Placer(
                offset_x=_TIMELINE_HORIZONTAL_INSET - _PLAYHEAD_HALF_WIDTH,
                offset_y=_PLAYHEAD_OFFSET_Y,
                draggable=True,
                drag_axis=ui.Axis.X,
            )
            with self._playhead_placer:
                with ui.ZStack(width=_PLAYHEAD_WIDTH, height=_PLAYHEAD_HEIGHT):
                    grabber = ui.InvisibleButton(
                        tooltip="Drag to scrub the timeline.",
                        opaque_for_mouse_events=True,
                    )
                    grabber.set_mouse_pressed_fn(
                        lambda x, _y, button, _modifier: (self._start_playhead_drag(float(x)) if button == 0 else None)
                    )
                    grabber.set_mouse_moved_fn(lambda x, _y, *_args: self._drag_playhead(float(x)))
                    grabber.set_mouse_released_fn(lambda *_args: self._stop_playhead_drag())
                    with ui.VStack(
                        width=_PLAYHEAD_WIDTH,
                        height=_PLAYHEAD_HEIGHT,
                        spacing=0,
                    ):
                        with ui.HStack(
                            width=_PLAYHEAD_WIDTH,
                            height=8,
                            spacing=0,
                        ):
                            ui.Spacer()
                            ui.Triangle(
                                width=10,
                                height=8,
                                alignment=ui.Alignment.CENTER_BOTTOM,
                                opaque_for_mouse_events=False,
                                style={"background_color": TEXT_FIELD},
                            )
                            ui.Spacer()
                        with ui.HStack(height=_PLAYHEAD_LINE_HEIGHT, spacing=0):
                            ui.Spacer()
                            ui.Rectangle(
                                width=2,
                                height=_PLAYHEAD_LINE_HEIGHT,
                                opaque_for_mouse_events=False,
                                style={"background_color": TEXT_FIELD},
                            )
                            ui.Spacer()
            self._playhead_placer.set_offset_x_changed_fn(lambda *_args: self._on_playhead_dragged())
            scrub_strip = ui.InvisibleButton(
                height=30,
                tooltip="Drag to scrub the timeline.",
                opaque_for_mouse_events=True,
            )
            set_standard_tooltip(scrub_strip, "Drag to scrub the timeline.")
            scrub_strip.set_mouse_pressed_fn(
                lambda x, _y, button, _modifier: (self._start_playhead_drag(float(x)) if button == 0 else None)
            )
            scrub_strip.set_mouse_moved_fn(lambda x, _y, *_args: self._drag_playhead(float(x)))
            scrub_strip.set_mouse_released_fn(lambda *_args: self._stop_playhead_drag())
        self._timeline_surface.set_computed_content_size_changed_fn(lambda *_args: self._update_playhead())
        self._update_playhead()

    def _build_offset_block(self, duration: float) -> None:
        """Build the patterned block that shows the command offset ahead of the segments, hidden at zero width.

        Args:
            duration: Offset length in seconds, used as the block's share of the timeline width.
        """
        self._offset_block = ui.Frame(
            width=ui.Fraction(duration),
            height=_TIMELINE_SEGMENT_HEIGHT,
            visible=duration > 0.0,
            horizontal_clipping=True,
            vertical_clipping=True,
        )
        with self._offset_block:
            self._offset_label = self._build_offset_surface(
                tile_rows=2,
                tile_columns=self._offset_tile_columns,
                label_text=f"Offset\n{duration:.2f} sec",
                label_visible=self._offset_label_visible(duration),
            )
        self._offset_block.set_computed_content_size_changed_fn(lambda *_args: self._sync_offset_tile_columns())

    @staticmethod
    def _build_offset_surface(
        *,
        tile_rows: int,
        tile_columns: int,
        label_text: str | None = None,
        label_visible: bool = True,
    ) -> ui.Label | None:
        """Build the shared offset fill and tiled pattern."""
        label: ui.Label | None = None
        with ui.ZStack(
            width=ui.Fraction(1),
            height=ui.Fraction(1),
            content_clipping=True,
        ):
            ui.Rectangle(style=_offset_surface_style())
            with ui.VStack(spacing=0):
                for _row in range(tile_rows):
                    with ui.HStack(
                        height=ui.Fraction(1),
                        spacing=0,
                    ):
                        for _column in range(tile_columns):
                            ui.Image(
                                str(_OFFSET_PATTERN_PATH),
                                width=ui.Fraction(1),
                                height=ui.Fraction(1),
                                fill_policy=ui.FillPolicy.STRETCH,
                                pixel_aligned=True,
                                opaque_for_mouse_events=False,
                            )
            if label_text is not None:
                label = ui.Label(
                    label_text,
                    visible=label_visible,
                    alignment=ui.Alignment.CENTER,
                    opaque_for_mouse_events=False,
                    style={
                        "color": TEXT_FIELD,
                        "font_size": max(10, DESIGN.body_size - 2),
                    },
                )
        return label

    def _sync_offset_tile_columns(self) -> None:
        """Rebuild the page when the offset block's width calls for a different number of pattern tiles."""
        if self._offset_block is None:
            return
        width = float(getattr(self._offset_block, "computed_width", 0) or 0)
        if width <= 0:
            return
        tile_columns = max(1, round(width / 32))
        if tile_columns == self._offset_tile_columns:
            return
        self._offset_tile_columns = tile_columns
        self._rebuild()

    def _build_segment(self, index: int, segment: TelemetryChunkRunSpec) -> None:
        """Build one clickable segment tile sized by its duration, with its name and, for training, its weight."""
        duration = max(float(segment.end) - float(segment.start), 0.001)
        selected = index in self.state.selected_segments
        title_size = max(10, DESIGN.body_size)
        metadata_size = max(10, title_size - 2)
        with ui.ZStack(
            width=ui.Fraction(duration),
            height=_TIMELINE_SEGMENT_HEIGHT,
        ):
            button = ui.Button(
                " ",
                style={
                    "": _segment_surface_style(
                        segment.role,
                        selected=selected,
                    ),
                    ":hovered": _segment_surface_style(
                        segment.role,
                        selected=selected,
                        hovered=True,
                    ),
                    "Button.Label": {"color": 0x00000000},
                },
                identifier=f"motion_segment_{index}",
            )
            button.set_mouse_pressed_fn(
                lambda _x, _y, mouse_button, modifier, selected_index=index: (
                    self._select_segment(
                        selected_index,
                        additive=bool(modifier & 2),
                    )
                    if mouse_button == 0
                    else None
                )
            )
            set_standard_tooltip(
                button,
                self._segment_tooltip(index, segment),
            )
            ui.Label(
                f"{duration:.2f} sec",
                height=18,
                alignment=ui.Alignment.RIGHT_TOP,
                elided_text=True,
                opaque_for_mouse_events=False,
                style={
                    "color": TEXT_SECONDARY,
                    "font_size": metadata_size,
                    "font": font_for_weight("Regular"),
                    "margin_width": 5,
                    "margin_height": 2,
                },
            )
            if segment.role == "train":
                with ui.VStack(height=64, spacing=0):
                    ui.Spacer(height=18)
                    title_label = ui.Label(
                        segment.display_name(index),
                        height=24,
                        alignment=ui.Alignment.CENTER,
                        elided_text=True,
                        opaque_for_mouse_events=False,
                        style={
                            "color": TEXT_FIELD,
                            "font_size": title_size,
                            "font": font_for_weight("Medium"),
                            "margin_width": 6,
                        },
                    )
                    weight_label = ui.Label(
                        self._segment_weight_text(segment.weight),
                        height=18,
                        alignment=ui.Alignment.CENTER,
                        elided_text=True,
                        opaque_for_mouse_events=False,
                        style={
                            "color": TEXT_SECONDARY,
                            "font_size": metadata_size,
                            "font": font_for_weight("Regular"),
                            "margin_width": 6,
                        },
                    )
                    ui.Spacer()
                self._segment_weight_labels[index] = weight_label
            else:
                title_label = ui.Label(
                    segment.display_name(index),
                    alignment=ui.Alignment.CENTER,
                    elided_text=True,
                    opaque_for_mouse_events=False,
                    style={
                        "color": TEXT_FIELD,
                        "font_size": title_size,
                        "font": font_for_weight("Medium"),
                        "margin_width": 6,
                    },
                )
            self._segment_title_labels[index] = title_label

    def _build_playback_controls(self) -> None:
        """Build the command offset, split, play position, transport, loop, and speed controls."""
        with ui.HStack(height=CONTROL_HEIGHT, spacing=SPACE_INLINE):
            self._build_command_offset()
            self._transport_button(
                "icoScissors.svg",
                "Split at playhead",
                self._split_selected_segment,
                enabled=len(self.state.selected_segments) == 1,
                identifier="motion_segment_split",
            )
            position = ui.FloatDrag(
                width=72,
                height=CONTROL_HEIGHT,
                min=0.0,
                max=max(
                    0.0,
                    self.state.loaded_end_time - self.state.loaded_start_time,
                ),
                step=0.01,
                style=FIELD_STYLE,
            )
            position.model.set_value(self._elapsed_play_position())
            self._play_position_model = position.model
            position.model.add_value_changed_fn(
                lambda model: self._on_play_position_changed(self.state.loaded_start_time + model.get_value_as_float())
            )
            playing = self._play_task is not None and not self._play_task.done()
            self._transport_button(
                "transportStart.svg",
                "Go to start",
                lambda: self._set_play_position(self.state.loaded_start_time),
            )
            self._transport_button(
                "transportPrevious.svg",
                "Previous segment boundary",
                lambda: self._set_play_position(self._previous_boundary()),
            )
            self._transport_button(
                "transportPause.svg" if playing else "transportPlay.svg",
                "Pause" if playing else "Play",
                self._toggle_playback,
            )
            self._transport_button(
                "transportNext.svg",
                "Next segment boundary",
                lambda: self._set_play_position(self._next_boundary()),
            )
            self._transport_button(
                "transportEnd.svg",
                "Go to end",
                lambda: self._set_play_position(self.state.loaded_end_time),
            )
            self._transport_button(
                "transportLoop.svg",
                "Loop",
                self._toggle_loop,
                active=self.state.loop_playback,
            )
            self._build_playback_speed(enabled=True)
            ui.Spacer()

    def _build_selected_segment(self) -> None:
        """Build the Selected Motion Segment editor, or a hint when no segment is selected."""
        with ui.HStack(height=CONTROL_HEIGHT, spacing=SPACE_INLINE):
            section_header("Selected Motion Segment", large=True, divider=False)
            ui.Spacer()
            ui.Label(
                f"{len(self.state.selected_segments)} Selected",
                width=0,
                alignment=ui.Alignment.RIGHT_CENTER,
                style=self._text_style(TEXT_MUTED),
            )
        semantic_gap("section_heading_to_child")
        if not self.state.selected:
            styled_label(
                "Select a segment in the timeline.",
                HELPER_TEXT_STYLE,
                height=CONTROL_HEIGHT,
                style=self._text_style(TEXT_MUTED),
            )
            return
        with ui.VStack(spacing=0):
            self._build_mixed_string("Name", "name", show_remove=True)
            semantic_gap("control_to_control")
            self._build_mixed_string("Tag", "excitation")
            semantic_gap("control_to_control")
            with ui.HStack(height=CONTROL_HEIGHT, spacing=SPACE_INLINE):
                self._build_data_use()
                ui.Spacer(width=SPACE_INLINE)
                self._build_mixed_float(
                    "Weight",
                    "weight",
                    width=_WEIGHT_LABEL_WIDTH + SPACE_INLINE + _WEIGHT_FIELD_WIDTH,
                    label_width=_WEIGHT_LABEL_WIDTH,
                    field_width=_WEIGHT_FIELD_WIDTH,
                    label_to_field_gap=SPACE_INLINE,
                    enabled=all(segment.role == "train" for segment in self.state.selected),
                )
                ui.Spacer()
            semantic_gap("control_to_control")
            self._build_segment_range()

    def _build_segment_range(self) -> None:
        """Start and end of the one selected segment, in the elapsed seconds the timeline shows."""
        single = len(self.state.selected_segments) == 1
        index = next(iter(self.state.selected_segments)) if single else -1
        origin = float(self.state.loaded_start_time)
        with ui.HStack(height=CONTROL_HEIGHT, spacing=0):
            for position, (label, name) in enumerate((("Start", "start"), ("End", "end"))):
                if position:
                    ui.Spacer(width=SPACE_INLINE * 2)
                styled_label(
                    label,
                    "Body / Feature / Option / Value",
                    width=LABEL_WIDTH if position == 0 else _WEIGHT_LABEL_WIDTH,
                    alignment=ui.Alignment.LEFT_CENTER,
                    style=self._text_style(TEXT_SECONDARY if single else TEXT_MUTED),
                )
                if position:
                    ui.Spacer(width=SPACE_INLINE)
                if not single:
                    self._build_null_field(width=_SEGMENT_TIME_FIELD_WIDTH)
                    continue
                lower, upper = self.state.segment_bounds_limits(index)
                field = ui.FloatDrag(
                    width=_SEGMENT_TIME_FIELD_WIDTH,
                    height=CONTROL_HEIGHT,
                    min=lower - origin,
                    max=upper - origin,
                    step=0.01,
                    identifier=f"motion_segment_{name}",
                    tooltip=(
                        f"Segment {name} in seconds from the start of the recording. "
                        "It cannot cross a neighboring segment."
                    ),
                    style=FIELD_STYLE,
                )
                field.model.set_value(float(getattr(self.state.segments[index], name)) - origin)
                field.model.add_end_edit_fn(
                    lambda model, edge=name, segment_index=index: self._commit_segment_bound(
                        segment_index, edge, model.get_value_as_float()
                    )
                )
            ui.Spacer(width=SPACE_INLINE)
            ui.Label("sec", width=0, style=self._text_style(TEXT_MUTED))
            ui.Spacer()

    def _commit_segment_bound(self, index: int, edge: str, elapsed: float) -> None:
        """Apply an edited segment start or end and publish the segment change.

        Args:
            index: Segment index.
            edge: Either ``start`` or ``end``.
            elapsed: New bound in seconds from the start of the recording.
        """
        value = float(self.state.loaded_start_time) + float(elapsed)
        self.state.set_segment_bounds(index, **{edge: value})
        self._segments_changed()

    def _split_selected_segment(self) -> None:
        """Split the single selected segment at the play position and publish the segment change."""
        if len(self.state.selected_segments) != 1:
            return
        if self.state.split_segment(next(iter(self.state.selected_segments)), self.state.play_position):
            self._segments_changed()

    def _confirm_remove_selected_segments(self) -> None:
        """Ask for confirmation before removing the selected segments; ignored when none or all are selected."""
        selected = self.state.selected
        if not selected or len(selected) >= len(self.state.segments):
            return
        count = len(selected)
        label = "segment" if count == 1 else "segments"

        def remove(dialog) -> None:
            """Close the dialog and run the undoable remove command."""
            dialog.hide()
            self._confirm_remove_dialog = None
            execute(
                "RemoveMotionSegmentsCommand",
                state=self.state,
                on_changed=self._on_changed,
                rebuild=self._rebuild,
            )

        def cancel(dialog) -> None:
            """Close the dialog without removing anything."""
            dialog.hide()
            self._confirm_remove_dialog = None

        self._confirm_remove_dialog = omni.kit.window.popup_dialog.MessageDialog(
            title=f"Remove {label}",
            message=(
                f"Remove the selected {label} from the timeline?\n\n" "You can restore this change with Edit > Undo."
            ),
            ok_label="Remove",
            cancel_label="Cancel",
            ok_handler=remove,
            cancel_handler=cancel,
        )
        self._confirm_remove_dialog.show()

    def _segments_changed(self) -> None:
        """Publish a change to the segment list; the timeline and the fields are rebuilt from it."""
        self.state.chunk_selection = ChunkSelection.EXPLICIT
        self._on_changed(self.state)
        self._rebuild()

    def _transport_button(
        self,
        icon_name: str,
        tooltip: str,
        clicked_fn: Callable[[], None],
        *,
        enabled: bool = True,
        active: bool = False,
        identifier: str | None = None,
    ) -> None:
        """Build an icon button for the playback row.

        Args:
            icon_name: Icon file name in the extension icon directory.
            tooltip: Tooltip text.
            clicked_fn: Callback run on click.
            enabled: Whether the button accepts clicks.
            active: Whether to draw the button with the highlighted background of an enabled toggle.
            identifier: Widget identifier, or ``None`` to leave it unset.
        """
        style = {selector: dict(values) for selector, values in BUTTON_STYLE.items()}
        if active:
            style[""]["background_color"] = BG_HOVER
        button_kwargs = {"identifier": identifier} if identifier is not None else {}
        button = ui.Button(
            "",
            width=32,
            height=CONTROL_HEIGHT,
            enabled=enabled,
            clicked_fn=clicked_fn,
            tooltip=tooltip,
            image_url=str(_ICON_DIR / icon_name),
            image_width=18,
            image_height=18,
            style=style_with_standard_tooltip("Button", style),
            **button_kwargs,
        )
        set_standard_tooltip(button, tooltip)

    def _build_playback_speed(self, *, enabled: bool) -> None:
        """Build the speed selector at the shared playback-control height."""
        speed_options = ("0.5x", "1x", "2x")
        speed = ui.ComboBox(
            (0.5, 1.0, 2.0).index(self.state.playback_speed),
            *speed_options,
            width=52,
            height=CONTROL_HEIGHT,
            style=FIELD_STYLE,
        )
        speed.enabled = enabled
        if enabled:
            speed.model.add_item_changed_fn(
                lambda model, _item: self._set_playback_speed((0.5, 1.0, 2.0)[int(model.get_item_value_model().as_int)])
            )

    def _build_data_use(self) -> None:
        """Build the Data Use swatch and Validation/Training radio buttons for the selected segments."""
        value, mixed = self.state.mixed_value("role")
        with ui.HStack(width=_DATA_USE_WIDTH, height=CONTROL_HEIGHT, spacing=0):
            styled_label(
                "Data Use",
                "Body / Feature / Option / Value",
                width=LABEL_WIDTH,
                alignment=ui.Alignment.LEFT_CENTER,
                style=self._text_style(TEXT_SECONDARY),
            )
            collection = ui.RadioCollection()
            with ui.HStack(
                width=_DATA_USE_OPTIONS_WIDTH,
                height=CONTROL_HEIGHT,
                spacing=0,
            ):
                self._build_data_use_swatch(
                    str(value or ""),
                    mixed=mixed,
                )
                ui.Spacer(width=SPACE_INLINE)
                for index, (label, role, label_width) in enumerate(_DATA_USE_OPTIONS):
                    centered_radio_button(
                        radio_collection=collection,
                        value=index,
                        style=self._radio_style(),
                    )
                    ui.Spacer(width=_RADIO_TO_LABEL_LAYOUT_GAP)
                    styled_label(
                        label,
                        "Body / Feature / Option / Value",
                        width=label_width,
                        alignment=ui.Alignment.LEFT_CENTER,
                        style={
                            **self._text_style(TEXT_FIELD),
                            "margin_width": 0,
                        },
                    )
                    if index == 0:
                        ui.Spacer(width=_OPTION_TO_RADIO_LAYOUT_GAP)
            collection.model.set_value(-1 if mixed else (0 if value == "validation" else 1))
            collection.model.add_value_changed_fn(
                lambda model: (
                    self._set_data_use("validation" if int(model.as_int) == 0 else "train")
                    if int(model.as_int) in (0, 1)
                    else None
                )
            )

    @staticmethod
    def _build_data_use_swatch(
        role: str,
        *,
        mixed: bool = False,
        enabled: bool = True,
    ) -> None:
        """Build the color swatch for a data use, split in two for a mixed selection and blank when disabled."""
        with ui.HStack(
            width=CONTROL_HEIGHT,
            height=CONTROL_HEIGHT,
            spacing=0,
        ):
            if mixed:
                for mixed_role in ("validation", "train"):
                    ui.Rectangle(
                        width=CONTROL_HEIGHT / 2,
                        height=CONTROL_HEIGHT,
                        style=_segment_surface_style(mixed_role),
                    )
            else:
                style = _segment_surface_style(role)
                if not enabled:
                    style = {
                        **style,
                        "background_color": BG_FIELD,
                        "border_color": BG_FIELD,
                        "border_width": 0,
                    }
                ui.Rectangle(
                    width=CONTROL_HEIGHT,
                    height=CONTROL_HEIGHT,
                    style=style,
                )

    def _build_mixed_string(
        self,
        label: str,
        name: str,
        *,
        show_remove: bool = False,
    ) -> None:
        """Build a text field that edits one attribute of every selected segment and shows Mixed when they differ.

        Args:
            label: Row label.
            name: Segment attribute the field edits.
            show_remove: Whether to add the remove-segment button after the field.
        """
        value, mixed = self.state.mixed_value(name)
        with ui.HStack(height=CONTROL_HEIGHT, spacing=0):
            styled_label(
                label,
                "Body / Feature / Option / Value",
                width=LABEL_WIDTH,
                alignment=ui.Alignment.LEFT_CENTER,
                style=self._text_style(TEXT_SECONDARY),
            )
            with ui.ZStack():
                field = ui.StringField(height=CONTROL_HEIGHT, style=FIELD_STYLE)
                field.model.set_value("" if mixed or value is None else str(value))
                if mixed:
                    ui.Label(
                        "Mixed",
                        alignment=ui.Alignment.LEFT_CENTER,
                        opaque_for_mouse_events=False,
                        style={
                            **self._text_style(self._mixed_color),
                            "margin_width": SPACE_XS,
                        },
                    )
            field.model.add_value_changed_fn(lambda model: self._set_selected(name, model.get_value_as_string()))
            if show_remove:
                ui.Spacer(width=SPACE_INLINE)
                removable = 0 < len(self.state.selected_segments) < len(self.state.segments)
                button = ui.Button(
                    "",
                    width=CONTROL_HEIGHT,
                    height=CONTROL_HEIGHT,
                    enabled=removable,
                    identifier="motion_segment_remove",
                    tooltip="Remove the selected segment. This action can be undone.",
                    clicked_fn=self._confirm_remove_selected_segments,
                    image_url=str(_ICON_DIR / "icoTrash.svg"),
                    image_width=18,
                    image_height=18,
                    style=style_with_standard_tooltip("Button", BUTTON_STYLE),
                )
                set_standard_tooltip(
                    button,
                    "Remove the selected segment. This action can be undone.",
                )

    def _build_mixed_float(
        self,
        label: str,
        name: str,
        *,
        width: object = ui.Fraction(1),
        label_width: object = LABEL_WIDTH,
        field_width: object = ui.Fraction(1),
        label_to_field_gap: int = 0,
        enabled: bool = True,
    ) -> None:
        """Build the weight drag field for the selected segments, or a ``--`` placeholder when disabled.

        Args:
            label: Row label.
            name: Segment attribute the field edits.
            width: Width of the whole row.
            label_width: Width of the label.
            field_width: Width of the field.
            label_to_field_gap: Space between the label and the field in pixels.
            enabled: Whether the value can be edited.
        """
        value, mixed = self.state.mixed_value(name)
        with ui.HStack(width=width, height=CONTROL_HEIGHT, spacing=0):
            styled_label(
                label,
                "Body / Feature / Option / Value",
                width=label_width,
                alignment=ui.Alignment.LEFT_CENTER,
                style=self._text_style(TEXT_SECONDARY if enabled else TEXT_MUTED),
            )
            if label_to_field_gap:
                ui.Spacer(width=label_to_field_gap)
            with ui.ZStack():
                if enabled:
                    field = ui.FloatDrag(
                        width=field_width,
                        height=CONTROL_HEIGHT,
                        min=_WEIGHT_MINIMUM,
                        max=_WEIGHT_MAXIMUM,
                        step=0.01,
                        style=FIELD_STYLE,
                    )
                    field.model.set_value(0.0 if mixed or value is None else float(value))
                else:
                    self._build_null_field(width=field_width)
                if mixed and enabled:
                    ui.Label(
                        "Mixed",
                        alignment=ui.Alignment.LEFT_CENTER,
                        opaque_for_mouse_events=False,
                        style={
                            **self._text_style(self._mixed_color),
                            "margin_width": SPACE_XS,
                        },
                    )
            if enabled:
                field.model.add_value_changed_fn(
                    lambda model: self._set_selected(
                        name,
                        model.get_value_as_float(),
                        model=model,
                    )
                )

    def _on_source_collapsed(self, collapsed: bool) -> None:
        """Record the Source accordion state and rebuild so the load button moves between header and body."""
        expanded = not bool(collapsed)
        if expanded == self._source_expanded:
            return
        self._source_expanded = expanded
        self._rebuild()

    def _build_timeline_ticks(
        self,
        values: tuple[str, ...],
        *,
        capture: bool = False,
    ) -> None:
        """Build the row of evenly spaced tick labels and marks above the timeline.

        Args:
            values: Tick label texts, left to right.
            capture: Whether to keep the labels so their text can be updated without a rebuild.
        """
        with ui.HStack(height=_TIMELINE_TICK_HEIGHT, spacing=0):
            for index, value in enumerate(values):
                edge_tick = index in (0, len(values) - 1)
                if edge_tick:
                    with ui.ZStack(
                        width=_TIMELINE_HORIZONTAL_INSET * 2,
                        height=_TIMELINE_TICK_HEIGHT,
                    ):
                        label = ui.Label(
                            value,
                            width=_TIMELINE_HORIZONTAL_INSET * 2,
                            height=14,
                            alignment=ui.Alignment.CENTER,
                            style=self._text_style(TEXT_MUTED),
                        )
                        with ui.Placer(
                            offset_x=_TIMELINE_HORIZONTAL_INSET,
                            offset_y=14,
                        ):
                            ui.Rectangle(
                                width=1,
                                height=10,
                                style={"background_color": DIVIDER},
                            )
                else:
                    with ui.VStack(
                        width=32,
                        height=_TIMELINE_TICK_HEIGHT,
                        spacing=0,
                    ):
                        label = ui.Label(
                            value,
                            height=14,
                            alignment=ui.Alignment.CENTER,
                            style=self._text_style(TEXT_MUTED),
                        )
                        with ui.HStack(height=10, spacing=0):
                            ui.Spacer()
                            ui.Rectangle(
                                width=1,
                                height=10,
                                style={"background_color": DIVIDER},
                            )
                            ui.Spacer()
                if capture:
                    self._timeline_tick_labels.append(label)
                if index < len(values) - 1:
                    ui.Spacer(width=ui.Fraction(1))

    def _select_segment(self, index: int, *, additive: bool) -> None:
        """Select a segment, rebuild the page, and preview the robot at the new play position."""
        self.state.select_segment(index, additive=additive)
        self._rebuild()
        if self._on_preview_time is not None:
            self._on_preview_time(self.state.play_position)

    def _set_selected(
        self,
        name: str,
        value: object,
        *,
        model: object | None = None,
    ) -> None:
        """Set one attribute on every selected segment and update the tile text without a rebuild.

        A weight that is not finite or lies outside the allowed range is rejected and the field is restored.

        Args:
            name: Segment attribute name.
            value: New value.
            model: Value model of the editing field, reset to the previous weight on a rejected edit.
        """
        if not self.state.selected_segments:
            return
        if name == "weight":
            numeric_value = float(value)
            if not math.isfinite(numeric_value) or numeric_value < _WEIGHT_MINIMUM or numeric_value > _WEIGHT_MAXIMUM:
                previous, mixed = self.state.mixed_value("weight")
                if model is not None and not mixed and previous is not None:
                    model.set_value(float(previous))
                else:
                    self._rebuild()
                return
            value = numeric_value
        for index in self.state.selected_segments:
            self.state.segments[index] = replace(
                self.state.segments[index],
                **{name: value},
            )
        self._refresh_segment_text()
        self._on_changed(self.state)

    @staticmethod
    def _segment_weight_text(weight: float) -> str:
        """Format a segment weight for a tile, such as ``Wt: .50``."""
        value = f"{float(weight):.2f}"
        if value.startswith("0."):
            value = value[1:]
        return f"Wt: {value}"

    @classmethod
    def _segment_tooltip(
        cls,
        index: int,
        segment: TelemetryChunkRunSpec,
    ) -> str:
        """Return the tile tooltip with the duration, the name, and, for a training segment, the weight."""
        duration = max(float(segment.end) - float(segment.start), 0.001)
        lines = [f"{duration:.2f} sec", segment.display_name(index)]
        if segment.role == "train":
            lines.append(cls._segment_weight_text(segment.weight))
        return "\n".join(lines)

    def _refresh_segment_text(self) -> None:
        """Update the name and weight labels on the built segment tiles from the current state."""
        for index, title_label in self._segment_title_labels.items():
            if index >= len(self.state.segments):
                continue
            segment = self.state.segments[index]
            title_label.text = segment.display_name(index)
            weight_label = self._segment_weight_labels.get(index)
            if weight_label is not None:
                weight_label.text = self._segment_weight_text(segment.weight)

    def _set_data_use(self, role: str) -> None:
        """Assign a data use to the selected segments, refresh the holdout check, and rebuild the page."""
        self._set_selected("role", role)
        self.state.chunk_selection = ChunkSelection.EXPLICIT
        self.state.refresh_holdout_check()
        self._on_changed(self.state)
        self._rebuild()

    def _set_play_position(self, value: float) -> None:
        """Move the play position, clamped to the loaded range, and update the field, playhead, and preview.

        Args:
            value: Play position in recording time. A non-finite value is rejected and the field is restored.
        """
        if not math.isfinite(float(value)):
            if self._play_position_model is not None:
                self._play_position_model.set_value(self._elapsed_play_position())
            return
        self.state.play_position = min(
            max(float(value), self.state.loaded_start_time),
            self.state.loaded_end_time,
        )
        if self._play_position_model is not None:
            self._updating_play_position = True
            self._play_position_model.set_value(self._elapsed_play_position())
            self._updating_play_position = False
        self._update_playhead()
        if self._on_preview_time is not None:
            self._on_preview_time(self.state.play_position)

    def _update_playhead(self) -> None:
        """Place the playhead on the timeline at the current play position."""
        if self._timeline_surface is None or self._playhead_placer is None:
            return
        width = float(getattr(self._timeline_surface, "computed_width", 0) or 0)
        display_start, display_end = self._timeline_extent()
        duration = display_end - display_start
        if width <= 0 or duration <= 0:
            return
        display_position = self.state.play_position + self._timeline_offset()
        fraction = max(
            0.0,
            min(
                1.0,
                (display_position - display_start) / duration,
            ),
        )
        self._updating_playhead = True
        self._playhead_placer.offset_x = (
            _TIMELINE_HORIZONTAL_INSET
            - _PLAYHEAD_HALF_WIDTH
            + fraction * max(1.0, width - 2 * _TIMELINE_HORIZONTAL_INSET)
        )
        self._updating_playhead = False

    def _on_playhead_dragged(self) -> None:
        """Convert a user drag of the playhead placer into a play position."""
        if self._updating_playhead or self._timeline_surface is None or self._playhead_placer is None:
            return
        width = float(getattr(self._timeline_surface, "computed_width", 0) or 0)
        travel = width - 2 * _TIMELINE_HORIZONTAL_INSET
        display_start, display_end = self._timeline_extent()
        duration = display_end - display_start
        if travel <= 0 or duration <= 0:
            return
        raw_offset = getattr(self._playhead_placer.offset_x, "value", None)
        offset = float(raw_offset if raw_offset is not None else self._playhead_placer.offset_x)
        fraction = max(
            0.0,
            min(
                1.0,
                (offset - (_TIMELINE_HORIZONTAL_INSET - _PLAYHEAD_HALF_WIDTH)) / travel,
            ),
        )
        self._set_play_position(display_start + fraction * duration - self._timeline_offset())

    def _start_playhead_drag(self, screen_x: float) -> None:
        """Begin scrubbing and move the play position to the pressed screen position."""
        self._playhead_dragging = True
        self._set_play_position_from_screen_x(screen_x)

    def _drag_playhead(self, screen_x: float) -> None:
        """Follow the pointer with the play position while a scrub is in progress."""
        if self._playhead_dragging:
            self._set_play_position_from_screen_x(screen_x)

    def _stop_playhead_drag(self) -> None:
        """End scrubbing."""
        self._playhead_dragging = False

    def _set_play_position_from_screen_x(self, screen_x: float) -> None:
        """Move the play position to the timeline time under a horizontal screen coordinate."""
        if self._timeline_surface is None:
            return
        width = float(getattr(self._timeline_surface, "computed_width", 0) or 0)
        display_start, display_end = self._timeline_extent()
        duration = display_end - display_start
        travel = width - 2 * _TIMELINE_HORIZONTAL_INSET
        if travel <= 0 or duration <= 0:
            return
        origin = float(self._timeline_surface.screen_position_x) + _TIMELINE_HORIZONTAL_INSET
        fraction = max(0.0, min(1.0, (screen_x - origin) / travel))
        self._set_play_position(display_start + fraction * duration - self._timeline_offset())

    def _set_playback_speed(self, speed: float) -> None:
        """Store the playback speed multiplier."""
        self.state.playback_speed = float(speed)

    def _toggle_loop(self) -> None:
        """Toggle looped playback and rebuild to update the loop button."""
        self.state.loop_playback = not self.state.loop_playback
        self._rebuild()

    def _on_play_position_changed(self, value: float) -> None:
        """Apply a play position typed or dragged in the field, ignoring updates the page made itself."""
        if not self._updating_play_position:
            self._set_play_position(value)

    def _elapsed_play_position(self) -> float:
        """Return the play position in seconds from the start of the loaded recording."""
        return max(
            0.0,
            float(self.state.play_position) - float(self.state.loaded_start_time),
        )

    def _toggle_playback(self) -> None:
        """Pause running playback, or start it, restarting from the beginning when the playhead is at the end."""
        if self._play_task is not None and not self._play_task.done():
            self._play_task.cancel()
            self._play_task = None
            self._rebuild()
            return
        if self.state.play_position >= self.state.loaded_end_time:
            self.state.play_position = self.state.loaded_start_time
        self._play_task = asyncio.ensure_future(self._play())
        self._rebuild()

    async def _play(self) -> None:
        """Advance the play position each app update at the playback speed until the end, or forever when looping."""
        last_time = time.perf_counter()
        try:
            while True:
                await omni.kit.app.get_app().next_update_async()
                now = time.perf_counter()
                elapsed = max(0.0, now - last_time)
                last_time = now
                self._set_play_position(
                    min(
                        self.state.loaded_end_time,
                        self.state.play_position + elapsed * self.state.playback_speed,
                    )
                )
                if self.state.play_position >= self.state.loaded_end_time:
                    self.state.segment_timeline_played = True
                    if self.state.loop_playback:
                        self._set_play_position(self.state.loaded_start_time)
                        self._rebuild()
                    else:
                        break
        except asyncio.CancelledError:
            pass
        finally:
            self._updating_play_position = False
            if self._play_task is asyncio.current_task():
                self._play_task = None
                self._rebuild()

    def _set_command_offset(
        self,
        value: float,
        *,
        model: object | None = None,
    ) -> None:
        """Store a command offset and update the timeline, restoring the field when the value is out of range.

        Args:
            value: Command offset in seconds.
            model: Value model of the editing field, reset to the stored offset on a rejected edit.
        """
        numeric_value = float(value)
        if (
            not math.isfinite(numeric_value)
            or numeric_value < COMMAND_ALIGNMENT_MINIMUM
            or numeric_value > COMMAND_ALIGNMENT_MAXIMUM
        ):
            if model is not None:
                model.set_value(self.state.command_alignment_seconds)
            return
        self._set("command_alignment_seconds", numeric_value)
        self._refresh_offset_visuals()

    def _reload_after_offset_edit(self) -> None:
        """Reload the data when it is loaded and a command offset edit is pending."""
        if self.state.loaded and self.state.needs_reload and self.state.source_path:
            self._on_load()

    def apply_command_alignment_delta(self, delta: float) -> float:
        """Add a measured correction to the command alignment and reload the telemetry.

        The lag is measured on the already-shifted loaded trajectory, so a suggested
        correction is relative to the current alignment.

        Args:
            delta: Correction in seconds.

        Returns:
            The resulting command alignment in seconds.
        """
        alignment = float(self.state.command_alignment_seconds) + float(delta)
        alignment = min(max(alignment, COMMAND_ALIGNMENT_MINIMUM), COMMAND_ALIGNMENT_MAXIMUM)
        self._set_command_offset(alignment)
        self._reload_after_offset_edit()
        return alignment

    def _refresh_offset_visuals(self) -> None:
        """Update the offset block, tick labels, summary, and playhead for the current command offset."""
        offset = self._timeline_offset()
        if self._offset_block is not None:
            self._offset_block.width = ui.Fraction(offset)
            self._offset_block.visible = offset > 0.0
        if self._offset_label is not None:
            self._offset_label.text = f"Offset\n{offset:.2f} sec"
            self._offset_label.visible = self._offset_label_visible(offset)
        display_start, display_end = self._timeline_extent()
        values = self._timeline_tick_values(display_start, display_end)
        for label, value in zip(self._timeline_tick_labels, values):
            label.text = value
        if self._timeline_summary_label is not None:
            self._timeline_summary_label.text = self._timeline_summary()
        self._update_playhead()

    def _previous_boundary(self) -> float:
        """Return the nearest segment start or end before the play position, or the start of the recording."""
        boundaries = sorted(
            {float(segment.start) for segment in self.state.segments if float(segment.start) < self.state.play_position}
            | {float(segment.end) for segment in self.state.segments if float(segment.end) < self.state.play_position}
        )
        return boundaries[-1] if boundaries else self.state.loaded_start_time

    def _next_boundary(self) -> float:
        """Return the nearest segment start or end after the play position, or the end of the recording."""
        boundaries = sorted(
            {float(segment.start) for segment in self.state.segments if float(segment.start) > self.state.play_position}
            | {float(segment.end) for segment in self.state.segments if float(segment.end) > self.state.play_position}
        )
        return boundaries[0] if boundaries else self.state.loaded_end_time

    def _timeline_summary(self) -> str:
        """Return the header text with the segment count, the offset, and the displayed time range."""
        offset = self._timeline_offset()
        duration = self.state.loaded_end_time - self.state.loaded_start_time + offset
        count = len(self.state.segments)
        segments = "1 Segment" if count == 1 else f"{count} Segments"
        return f"{segments} · Offset {offset:.2f} sec · 0.00 - {duration:.2f} sec"

    def _timeline_offset(self) -> float:
        """Return the command offset shown on the timeline in seconds; a negative offset is shown as zero."""
        return max(0.0, float(self.state.command_alignment_seconds))

    def _offset_label_visible(self, offset: float) -> bool:
        """Keep label content from imposing a false minimum offset-block width."""
        display_start, display_end = self._timeline_extent()
        span = max(display_end - display_start, 0.001)
        return offset > 0.0 and offset / span >= 0.08

    def _timeline_extent(self) -> tuple[float, float]:
        """Return the start and end of the displayed timeline, with the end extended by the offset."""
        offset = self._timeline_offset()
        return (
            float(self.state.loaded_start_time),
            float(self.state.loaded_end_time) + offset,
        )

    def _timeline_tick_values(
        self,
        display_start: float,
        display_end: float,
    ) -> tuple[str, ...]:
        """Format absolute recording timestamps as compact elapsed seconds."""
        return tuple(f"{(display_end - display_start) * tick / 10.0:.1f}" for tick in range(11))

    def _source_extensions(self) -> tuple[str, ...]:
        """Return the file extensions the picker accepts for the selected source type; empty for LeRobot."""
        if self.state.source_type is TelemetrySource.CSV:
            return (".csv",)
        if self.state.source_type is TelemetrySource.MCAP:
            return (".mcap",)
        if self.state.source_type is TelemetrySource.ROS2_BAG:
            return (".db3", ".mcap")
        return ()

    def _open_file_picker(
        self,
        state_name: str,
        title: str,
        extensions: tuple[str, ...],
    ) -> None:
        """Open a file picker that writes the chosen path to a state field.

        Args:
            state_name: Name of the state field that receives the path.
            title: Dialog title.
            extensions: Lowercase file extensions to list. With none, only folders are listed.
        """
        self.cleanup()

        def selected(filename: str, dirname: str) -> None:
            """Store the chosen path, remember its directory, close the picker, and rebuild the page."""
            path = Path(dirname)
            if path.is_dir():
                self._last_file_picker_directory = path
            if filename:
                path /= filename
            self._set(state_name, str(path))
            self.cleanup()
            self._rebuild()

        def canceled(_filename: str, _dirname: str) -> None:
            """Close the picker without changing the state."""
            self.cleanup()

        def accepts(item: object) -> bool:
            """Return whether the picker lists an item, which is any folder or a file with an accepted extension."""
            if not item or getattr(item, "is_folder", False):
                return True
            if not extensions:
                return False
            return str(getattr(item, "path", "")).lower().endswith(extensions)

        self._file_picker = FilePickerDialog(
            title,
            allow_multi_selection=False,
            apply_button_label="Select",
            click_apply_handler=selected,
            click_cancel_handler=canceled,
            item_filter_fn=accepts,
        )
        self._file_picker.show()
        initial_directory = self._file_picker_initial_directory(state_name)
        if initial_directory is not None:
            picker = self._file_picker
            directory = str(initial_directory)
            if not directory.endswith(os.sep):
                directory += os.sep

            async def navigate_to_initial_directory() -> None:
                """Open the initial directory on the next app update if this picker is still the current one."""
                await omni.kit.app.get_app().next_update_async()
                if picker is not self._file_picker:
                    return
                picker.set_current_directory(directory)
                picker.navigate_to(directory)
                picker.refresh_current_directory()

            asyncio.ensure_future(navigate_to_initial_directory())

    def _file_picker_initial_directory(self, state_name: str) -> Path | None:
        """Return the directory of the field's current path, else the last picked directory, else ``None``."""
        current_value = str(getattr(self.state, state_name, "") or "").strip()
        if current_value:
            current_path = Path(current_value).expanduser().resolve()
            candidate = current_path if current_path.is_dir() else current_path.parent
            if candidate.is_dir():
                return candidate
        if self._last_file_picker_directory is not None and self._last_file_picker_directory.is_dir():
            return self._last_file_picker_directory
        return None

    def _set(self, name: str, value: object) -> None:
        """Set a state field and notify the owner.

        A command offset change marks the data for reload. A path change unloads the data and clears the segments.
        """
        setattr(self.state, name, value)
        if name == "command_alignment_seconds":
            self.state.needs_reload = True
            self.state.validation_error = ""
        elif name in {"source_path", "mapping_path", "manifest_path"}:
            self.state.loaded = False
            self.state.needs_reload = False
            self.state.segments.clear()
            self.state.selected_segments.clear()
            self.state.validation_error = ""
        self._on_changed(self.state)

    def _set_source_type(self, value: str) -> None:
        """Switch the source type, clearing the mapping path and unloading the data, then rebuild the page."""
        source_type = TelemetrySource(value)
        if source_type is self.state.source_type:
            return
        self.state.source_type = source_type
        self.state.mapping_path = ""
        self.state.validation_error = ""
        self.state.loaded = False
        self.state.segments.clear()
        self.state.selected_segments.clear()
        self._on_changed(self.state)
        self._rebuild()

    @staticmethod
    def _text_style(color: object) -> dict:
        """Return the body text style in the given color."""
        return {
            "color": color,
            "font_size": DESIGN.body_size,
            "font": font_for_weight(DESIGN.body_weight),
        }

    @staticmethod
    def _radio_style() -> dict:
        """Return the transparent radio button style with the extension's on and off icons."""
        icon_dir = Path(__file__).resolve().parents[4] / "icons"
        return {
            "": {"background_color": 0x0, "padding": 0},
            ":checked": {"background_color": 0x0, "padding": 0},
            ":hovered": {"background_color": 0x0, "padding": 0},
            "RadioButton.Image": {"image_url": str(icon_dir / "radio_off.svg")},
            "RadioButton.Image:hovered": {"image_url": str(icon_dir / "radio_off.svg")},
            "RadioButton.Image:checked": {"image_url": str(icon_dir / "radio_on.svg")},
            "RadioButton.Image:disabled": {
                "image_url": str(icon_dir / "radio_off.svg"),
                "color": TEXT_MUTED,
            },
        }


register_all_commands_in_module(__name__)
