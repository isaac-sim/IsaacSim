# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Main record / replay panel for the standalone Episode Recorder window.

Teleop-agnostic: the panel discovers built-in recordable targets under a USD
root (articulations, rigid bodies, loose xforms), opens an
:class:`EpisodeRecorder` session, and drives recording / replay through the
Kit timeline. Extra channels (e.g. teleop controllers, head pose) are
contributed by other extensions via
:func:`isaacsim.replicator.episode_recorder.register_session_injector`.
"""

from __future__ import annotations

import os
import time
from collections.abc import Callable
from typing import Any

import carb
import carb.eventdispatcher
import carb.settings
import omni.kit.app
import omni.ui as ui
from isaacsim.gui.components.element_wrappers import Button, CheckBox, DropDown, StringField
from isaacsim.gui.components.ui_utils import get_style
from isaacsim.replicator.episode_recorder import EPISODE_BINDING_EVENT, Recordable, export_stage_snapshot

from ._session import CaptureTargets, RecorderSession, discover_targets
from .ui_helpers import (
    CLR_DIM,
    CLR_GREEN,
    CLR_RED,
    CLR_YELLOW,
    GLYPHS,
    INDENT,
    ROW_HEIGHT,
    ROW_SPACING,
    SECTION_SPACING,
    STATUS_HEIGHT,
    open_dir,
    set_status,
)

_SETTINGS_PREFIX = "/persistent/exts/isaacsim.replicator.episode_recorder.ui"

_DEFAULT_ROOT_PATH = "/World"
_DEFAULT_FILE_PREFIX = "episode"
_DEFAULT_OUTPUT_SUBDIR = "_episode_recorder"  # Created under cwd.
_DEFAULT_AUTO_START_ON_PLAY = True
_DEFAULT_REPLAY_SEEK_TIMELINE = True
_REPLAY_UI_UPDATE_INTERVAL = 0.1
_REPLAY_LOG_INTERVAL = 1.0

_TARGETS_FRAME_KEY = "targets"
_REPLAY_FRAME_KEY = "replay"

# Pose-batch backend ComboBox options. Keep the order: index 0 == default ("usd").
# ``"usdrt"`` / ``"fabric"`` require Fabric Scene Delegate; ``EpisodeRecorder`` /
# ``EpisodeReplayer`` already coerce them back to ``"usd"`` with a carb warning
# when FSD is disabled, so an "unsafe" selection here is never silently fatal.
_POSE_BACKEND_OPTIONS: tuple[str, ...] = ("usd", "usdrt", "fabric")
_DEFAULT_POSE_BACKEND_RECORD = "usd"
_DEFAULT_POSE_BACKEND_REPLAY = "usd"


def _read_track_status(track: Recordable) -> str:
    """Read a recordable's live status; a failing recordable must not stop the panel from refreshing."""
    try:
        return str(track.describe_recording_status() or "")
    except Exception as exc:
        carb.log_warn(f"[EpisodeRecorder][UI] {track.group} recording status failed: {exc}")
        return ""


class EpisodeRecorderPanel:
    """Standalone record / replay panel.

    Widgets present the window-scoped session owner's recording and replay state.
    Recorder events update controls whether they originate from UI buttons,
    timeline control, or external episode-command dispatch.
    """

    def __init__(self) -> None:
        self._settings = carb.settings.get_settings()
        self._settings.set_default_string(f"{_SETTINGS_PREFIX}/root_path", _DEFAULT_ROOT_PATH)
        self._settings.set_default_string(
            f"{_SETTINGS_PREFIX}/output_dir",
            os.path.join(os.getcwd(), _DEFAULT_OUTPUT_SUBDIR),
        )
        self._settings.set_default_string(f"{_SETTINGS_PREFIX}/file_prefix", _DEFAULT_FILE_PREFIX)
        self._settings.set_default_bool(f"{_SETTINGS_PREFIX}/auto_start_on_play", _DEFAULT_AUTO_START_ON_PLAY)
        self._settings.set_default_bool(f"{_SETTINGS_PREFIX}/replay_seek_timeline", _DEFAULT_REPLAY_SEEK_TIMELINE)
        self._settings.set_default_string(f"{_SETTINGS_PREFIX}/pose_backend_record", _DEFAULT_POSE_BACKEND_RECORD)
        self._settings.set_default_string(f"{_SETTINGS_PREFIX}/pose_backend_replay", _DEFAULT_POSE_BACKEND_REPLAY)

        self._collapsed: dict[str, bool] = {
            _TARGETS_FRAME_KEY: True,
            _REPLAY_FRAME_KEY: False,
        }

        self._setup_components: list[StringField] = []
        self._replay_file_component: StringField | None = None
        self._record_backend_dropdown: DropDown | None = None
        self._replay_backend_dropdown: DropDown | None = None
        self._replay_episode_dropdown: DropDown | None = None
        self._advanced_frame: ui.CollapsableFrame | None = None
        self._root_path_field: ui.StringField | None = None
        self._output_dir_field: ui.StringField | None = None
        self._file_prefix_field: ui.StringField | None = None
        self._auto_start_model: ui.SimpleBoolModel | None = None
        self._auto_start_check: ui.CheckBox | None = None
        self._export_snapshot_btn: ui.Button | None = None
        self._pose_backend_record_combo: ui.ComboBox | None = None
        self._pose_backend_replay_combo: ui.ComboBox | None = None

        self._targets_content: ui.Frame | None = None
        self._session_btn: ui.Button | None = None
        self._episode_btn: ui.Button | None = None
        self._discover_btn: ui.Button | None = None
        self._session_label: ui.Label | None = None
        self._status_label: ui.Label | None = None
        self._recording_state_label: ui.Label | None = None
        self._channels_content: ui.Frame | None = None
        self._channels_scroll: ui.ScrollingFrame | None = None
        self._track_status_labels: list[tuple[Recordable, ui.Label]] = []
        self._capture_summary_label: ui.Label | None = None
        self._recording_update_sub: Any = None
        self._last_recording_ui_update_time = 0.0
        self._recording_channel_count = 0
        self._recording_track_count = 0

        self._articulation_paths: dict[str, str] = {}
        self._rigid_body_paths: dict[str, str] = {}
        self._xform_paths: dict[str, str] = {}
        self._articulation_checks: dict[str, ui.SimpleBoolModel] = {}
        self._rigid_body_checks: dict[str, ui.SimpleBoolModel] = {}
        self._xform_checks: dict[str, ui.SimpleBoolModel] = {}

        self._destroyed: bool = False

        self._replay_file_field: ui.StringField | None = None
        self._replay_latest_btn: ui.Button | None = None
        self._replay_load_btn: ui.Button | None = None
        self._replay_episode_combo: ui.ComboBox | None = None
        self._replay_info_label: ui.Label | None = None
        self._replay_btn: ui.Button | None = None
        self._replay_pause_btn: ui.Button | None = None
        self._replay_prev_btn: ui.Button | None = None
        self._replay_next_btn: ui.Button | None = None
        self._replay_seek_timeline_model: ui.SimpleBoolModel | None = None
        self._replay_seek_timeline_check: ui.CheckBox | None = None
        self._replay_status_label: ui.Label | None = None
        self._replay_progress_label: ui.Label | None = None
        self._replay_warning_label: ui.Label | None = None
        self._replay_warning_row: ui.HStack | None = None
        self._last_replay_ui_update_time: float = 0.0
        self._last_replay_log_time: float = 0.0

        self._bindings: dict[str, dict] = {}
        self._binding_badge: ui.Label | None = None
        self._binding_event_sub = carb.eventdispatcher.get_eventdispatcher().observe_event(
            event_name=EPISODE_BINDING_EVENT,
            on_event=self._on_binding_event,
            observer_name="isaacsim.replicator.episode_recorder.ui._on_binding_event",
            order=0,
        )

        self._session = RecorderSession(
            on_change=self._on_session_changed,
            on_recording=self._on_recording_event,
            on_replay_started=self._on_replay_started,
            on_replay_stopped=self._on_replay_stopped,
            on_replay_error=self._on_replay_error,
            on_frame=self._on_replay_frame_applied,
        )

    # ------------------------------------------------------------------
    # Build
    # ------------------------------------------------------------------

    def build(self) -> None:
        """Build capture, setup, channel, replay, and advanced sections."""
        with ui.VStack(spacing=8, style=get_style()):
            with ui.CollapsableFrame("Recording", height=0, collapsed=False):
                with ui.VStack(spacing=SECTION_SPACING):
                    self._recording_state_label = ui.Label(
                        "No session", height=24, style={"color": CLR_DIM, "font_size": 16}
                    )
                    self._status_label = ui.Label(
                        "Choose targets and output below, then open a session.",
                        height=0,
                        style={"color": CLR_DIM},
                        word_wrap=True,
                    )
                    self._session_label = ui.Label("", height=0, style={"color": CLR_DIM}, word_wrap=True)
                    self._build_session_control_section()
                    auto_start = CheckBox(
                        "Start on Play",
                        default_value=self._load_bool("auto_start_on_play", _DEFAULT_AUTO_START_ON_PLAY),
                        tooltip="Automatically start an episode on timeline Play and end it on Stop.",
                    )
                    self._auto_start_check = auto_start.checkbox
                    self._auto_start_model = self._auto_start_check.model
                    self._auto_start_model.add_value_changed_fn(self._on_auto_start_changed)
            with ui.CollapsableFrame("Recording setup", height=0, collapsed=False):
                with ui.VStack(spacing=SECTION_SPACING):
                    self._build_targets_section()
                    self._build_session_options_section()
            self._build_recorded_channels_section()
            self._build_replay_section()
            self._advanced_frame = ui.CollapsableFrame("Advanced", height=0, collapsed=True)
            with self._advanced_frame:
                with ui.VStack(spacing=SECTION_SPACING):
                    self._build_record_pose_backend_row()
                    self._replay_backend_dropdown = DropDown(
                        "Replay backend",
                        tooltip="USD is recommended. Fabric-backed writes can lag for nested moving hierarchies. Applies on Load.",
                    )
                    self._replay_backend_dropdown.set_items(
                        list(_POSE_BACKEND_OPTIONS),
                        select_index=self._pose_backend_index(self._load_str("pose_backend_replay")),
                    )
                    self._replay_backend_dropdown.set_on_selection_fn(
                        lambda value: self._save_str("pose_backend_replay", value)
                    )
                    self._pose_backend_replay_combo = self._replay_backend_dropdown.combobox

        self._sync_controls()

    @staticmethod
    def _build_action(label: str, text: str, callback: Callable[[], None], tooltip: str = "") -> ui.Button:
        control = Button(label, text, tooltip=tooltip, on_click_fn=callback)
        # Preserve sentence-case action names while using Isaac Sim's button layout.
        control.button.text = text
        control.button.tooltip = tooltip
        return control.button

    def _build_setup_field(self, label: str, key: str, tooltip: str) -> ui.StringField:
        control = StringField(label, tooltip=tooltip, default_value=self._load_str(key))
        control.string_field.model.add_end_edit_fn(
            lambda model: self._save_str(key, model.get_value_as_string().strip())
        )
        self._setup_components.append(control)
        return control.string_field

    def _build_recorded_channels_section(self) -> None:
        with ui.CollapsableFrame("Recorded channels", height=0, collapsed=False, style=get_style()):
            with ui.VStack(spacing=ROW_SPACING):
                self._capture_summary_label = ui.Label(
                    "Open a session to review the channels being recorded.", height=0, word_wrap=True
                )
                self._channels_scroll = ui.ScrollingFrame(height=125, visible=False)
                with self._channels_scroll:
                    self._channels_content = ui.Frame()
        self._render_recorded_channels()

    def _render_recorded_channels(self) -> None:
        self._track_status_labels.clear()
        self._recording_channel_count = 0
        self._recording_track_count = 0
        if self._channels_content is None:
            return
        self._channels_content.clear()
        if self._channels_scroll is not None:
            self._channels_scroll.visible = self._session.recorder is not None
        if self._session.recorder is None:
            return
        with self._channels_content:
            with ui.VStack(spacing=ROW_SPACING):
                for track in self._session.recorder.recordables():
                    channels = track.describe_channels()
                    self._recording_track_count += 1
                    self._recording_channel_count += len(channels)
                    detail = "\n".join(
                        f"{name}" + (f" ({desc.space})" if desc.space else "") for name, desc in channels.items()
                    )
                    ui.Label(f"{track.group} - {len(channels)} channels", height=0, tooltip=detail)
                    status = _read_track_status(track)
                    if status:
                        label = ui.Label(status, height=0, word_wrap=True, style={"color": CLR_DIM})
                        self._track_status_labels.append((track, label))
        self._refresh_recorded_channels()

    def _refresh_recorded_channels(self) -> None:
        if self._session.recorder is None:
            if self._capture_summary_label is not None:
                self._capture_summary_label.text = "Open a session to review the channels being recorded."
            return
        if self._capture_summary_label is not None:
            state = "Recording" if self._session.recorder.is_recording else "Standby"
            self._capture_summary_label.text = (
                f"{state} | {self._recording_track_count} tracks, {self._recording_channel_count} channels | "
                f"{self._session.recorder.current_episode_frames} frames in current episode"
            )
        for track, label in self._track_status_labels:
            label.text = _read_track_status(track)

    def _on_recording_ui_update(self, _event: Any) -> None:
        now = time.monotonic()
        if now - self._last_recording_ui_update_time < 0.2:
            return
        self._last_recording_ui_update_time = now
        self._refresh_recorded_channels()

    def _build_targets_section(self) -> None:
        self._root_path_field = self._build_setup_field(
            "USD root", "root_path", "Prim path to scan for recordable targets"
        )
        self._discover_btn = self._build_action(
            "Targets",
            "Discover",
            self._on_discover_clicked,
            "Find articulations, rigid bodies, and Xforms below the USD root, then select targets to record.",
        )

        targets_frame = ui.CollapsableFrame(
            "Discovered Targets",
            height=0,
            collapsed=self._collapsed[_TARGETS_FRAME_KEY],
            style=get_style(),
        )
        with targets_frame:
            targets_frame.set_collapsed_changed_fn(lambda c, k=_TARGETS_FRAME_KEY: self._collapsed.__setitem__(k, c))
            with ui.ScrollingFrame(
                height=160,
                horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED,
                vertical_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED,
            ):
                self._targets_content = ui.Frame()
                with self._targets_content:
                    with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                        ui.Spacer(width=INDENT)
                        ui.Label(
                            "Click 'Discover' to list recordable prims under the root path.",
                            style={"color": CLR_DIM},
                        )

    def _build_session_options_section(self) -> None:
        self._output_dir_field = self._build_setup_field(
            "Output folder", "output_dir", "Directory where HDF5 recordings are written"
        )
        with ui.HStack(height=ROW_HEIGHT, spacing=ROW_SPACING):
            self._export_snapshot_btn = self._build_action(
                "Scene snapshot",
                "Export Scene",
                self._on_export_snapshot_clicked,
                "Export stage_snapshot.usd and its sidecar beside the recordings. Sessions automatically link this snapshot.",
            )
            ui.Button(
                GLYPHS["open_folder"],
                width=24,
                name="Button",
                style=get_style(),
                clicked_fn=lambda: open_dir(self._get_output_dir()),
                tooltip="Open the output folder",
            )
        self._file_prefix_field = self._build_setup_field(
            "File prefix", "file_prefix", "Prefix used when naming new session files"
        )

    def _build_record_pose_backend_row(self) -> None:
        self._record_backend_dropdown = DropDown(
            "Record backend",
            tooltip="USD is the default. USD-RT and Fabric require Fabric Scene Delegate; otherwise recording uses USD.",
        )
        self._record_backend_dropdown.set_items(
            list(_POSE_BACKEND_OPTIONS),
            select_index=self._pose_backend_index(self._load_str("pose_backend_record")),
        )
        self._record_backend_dropdown.set_on_selection_fn(lambda value: self._save_str("pose_backend_record", value))
        self._pose_backend_record_combo = self._record_backend_dropdown.combobox

    def _build_session_control_section(self) -> None:
        self._session_btn = self._build_action(
            "Session",
            "Open Session",
            self._on_session_toggle,
            "Open an HDF5 file for one or more episodes. Close Session finishes and flushes the file.",
        )
        self._episode_btn = self._build_action(
            "Episode",
            "Start Recording",
            self._on_episode_toggle,
            "Start an episode; starts the timeline when needed. End Episode finishes capture and leaves the session open.",
        )
        self._episode_btn.enabled = False
        self._binding_badge = ui.Label(
            "",
            height=0,
            style={"color": CLR_GREEN},
            word_wrap=True,
            tooltip="External controls, such as VR controller buttons, connected to this recorder.",
        )
        self._refresh_binding_badge()

    def _build_replay_section(self) -> None:
        replay_frame = ui.CollapsableFrame(
            "Replay",
            height=0,
            collapsed=self._collapsed[_REPLAY_FRAME_KEY],
            style=get_style(),
        )
        with replay_frame:
            replay_frame.set_collapsed_changed_fn(lambda c, k=_REPLAY_FRAME_KEY: self._collapsed.__setitem__(k, c))
            with ui.VStack(spacing=SECTION_SPACING):
                self._replay_file_component = StringField("Session file", tooltip="HDF5 session to replay")
                self._replay_file_field = self._replay_file_component.string_field
                with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                    self._replay_latest_btn = self._build_action(
                        "Choose session",
                        "Latest",
                        self._on_replay_latest,
                        "Use the newest matching HDF5 session in the output folder.",
                    )
                self._replay_load_btn = self._build_action(
                    "Replay session", "Load", self._on_replay_load, "Load the file and list its episodes."
                )
                self._replay_episode_dropdown = DropDown("Episode", tooltip="Episode to replay", add_flourish=False)
                self._replay_episode_combo = self._replay_episode_dropdown.combobox
                self._replay_episode_dropdown.set_items([])
                self._replay_episode_dropdown.set_on_selection_fn(
                    lambda _value: self._update_replay_info_label(self._replay_episode_dropdown.get_selection_index())
                )
                self._replay_info_label = ui.Label("", height=0, style={"color": CLR_DIM})

                with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                    ui.Spacer(width=INDENT)
                    self._replay_btn = ui.Button(
                        f"{GLYPHS['timeline_play']}",
                        width=32,
                        name="Button",
                        style=get_style(),
                        clicked_fn=self._on_replay_toggle,
                        tooltip=(
                            "Start / stop replay of the selected episode. Each app tick applies\n"
                            "one recorded frame; if 'Seek timeline' is checked the Kit timeline\n"
                            "is seeked (not played) to that frame's recorded sim_time so stage\n"
                            "animations keep up without running physics. Pose writes go into an\n"
                            "anonymous sublayer that is dropped on stop, reverting the stage to\n"
                            "its pre-replay state."
                        ),
                        enabled=False,
                    )
                    self._replay_pause_btn = ui.Button(
                        f"{GLYPHS['timeline_pause']}",
                        width=32,
                        name="Button",
                        style=get_style(),
                        clicked_fn=self._on_replay_pause_toggle,
                        tooltip=(
                            "Pause or resume the running replay. The last applied frame stays on\n"
                            "the stage while paused; stopping still pops the anonymous sublayer."
                        ),
                        enabled=False,
                    )
                    self._replay_prev_btn = ui.Button(
                        f"{GLYPHS['timeline_prev']}",
                        width=32,
                        name="Button",
                        style=get_style(),
                        clicked_fn=lambda: self._on_replay_step(-1),
                        tooltip="Step one frame backward (pauses replay).",
                        enabled=False,
                    )
                    self._replay_next_btn = ui.Button(
                        f"{GLYPHS['timeline_next']}",
                        width=32,
                        name="Button",
                        style=get_style(),
                        clicked_fn=lambda: self._on_replay_step(1),
                        tooltip="Step one frame forward (pauses replay).",
                        enabled=False,
                    )

                seek_timeline = CheckBox(
                    "Seek timeline",
                    default_value=self._load_bool("replay_seek_timeline", _DEFAULT_REPLAY_SEEK_TIMELINE),
                    tooltip="Seek the timeline to recorded simulation time without running physics during replay.",
                )
                self._replay_seek_timeline_check = seek_timeline.checkbox
                self._replay_seek_timeline_model = self._replay_seek_timeline_check.model
                self._replay_seek_timeline_model.add_value_changed_fn(self._on_replay_seek_timeline_changed)

                with ui.HStack(spacing=ROW_SPACING, height=STATUS_HEIGHT):
                    ui.Spacer(width=INDENT)
                    self._replay_status_label = ui.Label("Idle", style={"color": CLR_DIM}, word_wrap=True)

                with ui.HStack(spacing=ROW_SPACING, height=STATUS_HEIGHT):
                    ui.Spacer(width=INDENT)
                    self._replay_progress_label = ui.Label("", style={"color": CLR_DIM}, word_wrap=True)

                with ui.HStack(spacing=ROW_SPACING, visible=False) as warning_row:
                    ui.Spacer(width=INDENT)
                    self._replay_warning_label = ui.Label(
                        "",
                        style={"color": CLR_RED, "font_size": 12},
                        word_wrap=True,
                    )
                self._replay_warning_row = warning_row

    # ------------------------------------------------------------------
    # Discovery
    # ------------------------------------------------------------------

    def _on_discover_clicked(self) -> None:
        root = self._get_root_path()
        try:
            targets = discover_targets(root)
        except Exception as exc:
            set_status(self._status_label, f"Discovery failed: {exc}", CLR_RED, emit_terminal=True)
            return
        arts, rigids, xforms = dict(targets.articulations), dict(targets.rigid_bodies), dict(targets.xforms)
        self._articulation_paths, self._rigid_body_paths, self._xform_paths = arts, rigids, xforms
        for paths, checks_name in (
            (arts, "_articulation_checks"),
            (rigids, "_rigid_body_checks"),
            (xforms, "_xform_checks"),
        ):
            previous = getattr(self, checks_name)
            setattr(
                self,
                checks_name,
                {
                    name: ui.SimpleBoolModel(previous[name].get_value_as_bool() if name in previous else True)
                    for name in paths
                },
            )
        self._render_discovered_targets()
        set_status(
            self._status_label,
            f"Discovered {len(arts)} articulation(s), {len(rigids)} rigid body(ies), {len(xforms)} xform(s) under '{root}'",
            CLR_GREEN,
            emit_terminal=True,
        )

    def _render_discovered_targets(self) -> None:
        if self._targets_content is None:
            return
        self._targets_content.clear()
        with self._targets_content:
            with ui.VStack(spacing=2):
                if not self._articulation_paths and not self._rigid_body_paths and not self._xform_paths:
                    with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                        ui.Spacer(width=INDENT)
                        ui.Label(
                            "(no recordable prims found - add RigidBodyAPI / ArticulationRootAPI)",
                            style={"color": CLR_DIM},
                        )
                    return
                if self._articulation_paths:
                    with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                        ui.Spacer(width=INDENT)
                        ui.Label("Articulations", style={"color": CLR_YELLOW})
                    for name, path in self._articulation_paths.items():
                        self._render_target_row(name, path, self._articulation_checks[name])
                if self._rigid_body_paths:
                    with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                        ui.Spacer(width=INDENT)
                        ui.Label("Rigid Bodies", style={"color": CLR_YELLOW})
                    for name, path in self._rigid_body_paths.items():
                        self._render_target_row(name, path, self._rigid_body_checks[name])
                if self._xform_paths:
                    with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                        ui.Spacer(width=INDENT)
                        ui.Label("Xforms", style={"color": CLR_YELLOW})
                    for name, path in self._xform_paths.items():
                        self._render_target_row(name, path, self._xform_checks[name])

    def _render_target_row(self, name: str, path: str, model: ui.SimpleBoolModel) -> None:
        with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
            ui.Spacer(width=INDENT * 2)
            ui.CheckBox(model=model, width=18)
            ui.Label(name, width=120)
            ui.Label(path, style={"color": CLR_DIM})

    # ------------------------------------------------------------------
    # Session control
    # ------------------------------------------------------------------

    def _on_session_toggle(self) -> None:
        if self._session.recorder is None:
            self._open_session()
        else:
            self._close_session()

    def _open_session(self) -> None:
        targets = CaptureTargets(self._selected("articulation"), self._selected("rigid_body"), self._selected("xform"))
        if targets.empty:
            set_status(
                self._status_label, "Nothing selected - click Discover and tick at least one target.", CLR_YELLOW
            )
            return
        try:
            hdf5_path = self._session.open_capture(
                self._get_output_dir(),
                file_prefix=self._get_file_prefix(),
                targets=targets,
                auto_start_on_play=self._get_auto_start_on_play(),
                pose_backend=self._get_pose_backend_record(),
            )
        except Exception as exc:
            # `open_capture` releases what it opened; an already-open session stays untouched.
            self._render_recorded_channels()
            set_status(self._status_label, f"open_session failed: {exc}", CLR_RED, emit_terminal=True)
            self._sync_controls()
            return
        self._render_recorded_channels()
        self._recording_update_sub = carb.eventdispatcher.get_eventdispatcher().observe_event(
            event_name=omni.kit.app.GLOBAL_EVENT_UPDATE,
            on_event=self._on_recording_ui_update,
            observer_name="isaacsim.replicator.episode_recorder.ui.input_status",
        )
        set_status(self._session_label, f"File: {hdf5_path}", CLR_DIM)
        set_status(
            self._status_label,
            f"Session open - {len(targets.articulations)} articulation(s), "
            f"{len(targets.rigid_bodies)} rigid body(ies), {len(targets.xforms)} xform(s)",
            CLR_YELLOW,
            emit_terminal=True,
        )
        self._sync_controls()

    def _selected(self, kind: str) -> dict[str, str]:
        paths = {
            "articulation": (self._articulation_paths, self._articulation_checks),
            "rigid_body": (self._rigid_body_paths, self._rigid_body_checks),
            "xform": (self._xform_paths, self._xform_checks),
        }[kind]
        path_map, check_map = paths
        return {
            name: path for name, path in path_map.items() if check_map.get(name) and check_map[name].get_value_as_bool()
        }

    def _close_session(self) -> None:
        if self._session.recorder is None:
            return
        episode_count = self._session.episode_count
        close_errors = self._close_recorder_silently()
        if close_errors:
            set_status(
                self._status_label,
                f"Session closed with warnings ({episode_count} episode(s)) - check terminal logs.",
                CLR_YELLOW,
                emit_terminal=True,
            )
        else:
            set_status(
                self._status_label,
                f"Session closed ({episode_count} episode(s))",
                CLR_GREEN,
                emit_terminal=True,
            )
        set_status(self._session_label, "", CLR_DIM)
        self._sync_controls()

    def _on_episode_toggle(self) -> None:
        try:
            waiting = self._session.toggle_episode(auto_start_on_play=self._get_auto_start_on_play())
        except Exception as exc:
            set_status(self._status_label, str(exc), CLR_YELLOW, emit_terminal=True)
            return
        if waiting:
            set_status(
                self._status_label,
                "Timeline playing - recording will start on the first physics step.",
                CLR_YELLOW,
                emit_terminal=True,
            )

    def _on_auto_start_changed(self, model: ui.SimpleBoolModel) -> None:
        value = bool(model.get_value_as_bool())
        self._save_bool("auto_start_on_play", value)
        self._session.set_auto_start(value)

    def _on_replay_seek_timeline_changed(self, model: ui.SimpleBoolModel) -> None:
        """Persist the Seek-timeline replay option; applies to the next Start Replay.

        Args:
            model: Checkbox model containing the new persisted state.
        """
        self._save_bool("replay_seek_timeline", bool(model.get_value_as_bool()))

    @staticmethod
    def _pose_backend_index(value: str) -> int:
        """Map a backend string to its ComboBox index.

        Args:
            value: Backend name to look up.

        Returns:
            ComboBox index for ``value``, or zero when it is unknown.
        """
        try:
            return _POSE_BACKEND_OPTIONS.index(value)
        except ValueError:
            return 0

    @staticmethod
    def _pose_backend_from_combo_model(model: ui.AbstractItemModel) -> str:
        """Read the active option from a backend ComboBox.

        Args:
            model: ComboBox model containing the active option index.

        Returns:
            Selected backend name, or the record default when the index is invalid.
        """
        idx = model.get_item_value_model().get_value_as_int()
        if 0 <= idx < len(_POSE_BACKEND_OPTIONS):
            return _POSE_BACKEND_OPTIONS[idx]
        return _DEFAULT_POSE_BACKEND_RECORD

    def _get_pose_backend_record(self) -> str:
        """Return the active record-side pose backend.

        Returns:
            Backend selected in the combo if built, otherwise the persisted setting.
        """
        if self._pose_backend_record_combo is not None:
            return self._pose_backend_from_combo_model(self._pose_backend_record_combo.model)
        return self._load_str("pose_backend_record") or _DEFAULT_POSE_BACKEND_RECORD

    def _get_pose_backend_replay(self) -> str:
        """Return the active replay-side pose backend.

        Returns:
            Backend selected in the combo if built, otherwise the persisted setting.
        """
        if self._pose_backend_replay_combo is not None:
            return self._pose_backend_from_combo_model(self._pose_backend_replay_combo.model)
        return self._load_str("pose_backend_replay") or _DEFAULT_POSE_BACKEND_REPLAY

    def _on_export_snapshot_clicked(self) -> None:
        """Export a scene-level USD + sidecar into the current output directory."""
        output_dir = self._get_output_dir()
        try:
            usd_path = export_stage_snapshot(output_dir)
        except Exception as exc:
            set_status(
                self._status_label,
                f"Export scene snapshot failed: {exc}",
                CLR_RED,
                emit_terminal=True,
            )
            return
        set_status(
            self._status_label,
            f"Scene snapshot: {os.path.basename(usd_path)} in {output_dir}",
            CLR_GREEN,
            emit_terminal=True,
        )

    # ------------------------------------------------------------------
    # Replay control
    # ------------------------------------------------------------------

    def _on_replay_latest(self) -> None:
        output_dir = self._get_output_dir()
        path = self._session.latest_recording(output_dir, self._get_file_prefix())
        if path is None:
            pattern = f"{self._get_file_prefix()}_*.hdf5"
            set_status(
                self._replay_status_label, f"No '{pattern}' files in {output_dir}", CLR_YELLOW, emit_terminal=True
            )
            return
        if self._replay_file_field is not None:
            self._replay_file_field.model.set_value(path)
        set_status(self._replay_status_label, f"Selected {os.path.basename(path)}", CLR_DIM)

    def _on_replay_load(self) -> None:
        self._close_replayer_silently()
        path = (
            self._replay_file_field.model.get_value_as_string().strip() if self._replay_file_field is not None else ""
        )
        if not path:
            set_status(self._replay_status_label, "Pick a file first.", CLR_YELLOW)
            return
        try:
            self._session.load_replay(path, pose_backend=self._get_pose_backend_replay())
        except Exception as exc:
            set_status(self._replay_status_label, str(exc), CLR_RED, emit_terminal=True)
            self._sync_controls()
            return
        self._populate_replay_episode_combo()
        self._sync_controls()
        set_status(
            self._replay_status_label,
            f"Loaded {os.path.basename(path)} ({len(self._session.replay_episodes)} episode(s))",
            CLR_GREEN,
            emit_terminal=True,
        )
        self._refresh_replay_stage_check()

    def _populate_replay_episode_combo(self) -> None:
        if self._replay_episode_combo is None or self._replay_episode_dropdown is None:
            return
        labels = [
            f"{name}  ({frames} frames)"
            for name, frames in zip(self._session.replay_episodes, self._session.replay_frame_counts)
        ]
        self._replay_episode_dropdown.set_items(labels, select_index=0)
        if self._session.replay_episodes:
            self._update_replay_info_label(0)

    def _update_replay_info_label(self, index: int) -> None:
        if self._replay_info_label is None or self._session.replayer is None:
            return
        if not (0 <= index < len(self._session.replay_episodes)):
            return
        try:
            metadata = self._session.replayer.episode_attrs(self._session.replay_episodes[index])
        except Exception:
            metadata = {}
        success = metadata.get("success", None)
        bits = [f"{self._session.replay_frame_counts[index]} frames"]
        if success is not None:
            bits.append(f"success={bool(success)}")
        self._replay_info_label.text = ", ".join(bits)

    def _on_replay_toggle(self) -> None:
        if self._session.replay_busy:
            self._stop_replay(reason="user")
        else:
            self._start_replay()

    def _on_replay_step(self, delta: int) -> None:
        """Step the active replay by the requested frame offset."""
        try:
            self._session.step_replay(delta)
        except Exception as exc:
            carb.log_warn(f"[EpisodeRecorderPanel] step frame failed: {exc}")

    def _on_replay_pause_toggle(self) -> None:
        """Toggle pause/resume on the active replay."""
        try:
            self._session.toggle_replay_pause()
        except Exception as exc:
            carb.log_warn(f"[EpisodeRecorderPanel] pause toggle failed: {exc}")

    def _start_replay(self) -> None:
        if self._replay_episode_combo is None:
            return
        index = self._replay_episode_combo.model.get_item_value_model().get_value_as_int()
        try:
            self._session.start_replay(index, seek_timeline=self._get_replay_seek_timeline())
        except Exception as exc:
            set_status(self._replay_status_label, str(exc), CLR_YELLOW)
            return
        name = self._session.replay_episodes[index]
        frames = self._session.replay_frame_counts[index]
        set_status(self._replay_status_label, f"Preparing replay (episode {name}, {frames} frames)...", CLR_YELLOW)

    def _on_replay_started(self) -> None:
        """Present replay attachment after the session owner finishes preparation."""
        episode = self._session.replay_active_episode
        replayer = self._session.replayer
        if episode is None or replayer is None:
            return
        self._last_replay_ui_update_time = self._last_replay_log_time = 0.0
        name, frames = self._session.replay_episodes[episode], self._session.replay_frame_counts[episode]
        carb.log_info(
            f"[EpisodeRecorder][UI] Replay: starting (episode {name}, {frames} frames, "
            f"file={os.path.basename(replayer.hdf5_path)})"
        )
        set_status(self._replay_status_label, f"Replaying {name} ({frames} frames)", CLR_GREEN)
        if self._replay_progress_label is not None:
            self._replay_progress_label.text = f"Frame 1 / {frames}"
        self._sync_controls()

    def _on_replay_error(self, message: str) -> None:
        """Present a failed asynchronous replay start."""
        set_status(self._replay_status_label, f"Replay start failed: {message}", CLR_RED, emit_terminal=True)
        self._sync_controls()

    def _on_replay_frame_applied(self, frame_index: int) -> None:
        """Update the in-UI frame indicator and terminal log for each applied frame.

        Args:
            frame_index: Zero-based replay frame index applied by the replayer.
        """
        if self._session.replay_active_episode is None:
            return
        total = (
            self._session.replay_frame_counts[self._session.replay_active_episode]
            if 0 <= self._session.replay_active_episode < len(self._session.replay_frame_counts)
            else 0
        )
        if self._replay_progress_label is not None:
            now = time.perf_counter()
            is_edge_frame = frame_index == 0 or (total > 0 and frame_index + 1 >= total)
            if is_edge_frame or now - self._last_replay_ui_update_time >= _REPLAY_UI_UPDATE_INTERVAL:
                self._replay_progress_label.text = f"Frame {frame_index + 1} / {total}"
                self._last_replay_ui_update_time = now
            if is_edge_frame or now - self._last_replay_log_time >= _REPLAY_LOG_INTERVAL:
                carb.log_info(f"[EpisodeRecorder][UI] Replay: frame {frame_index + 1}/{total}")
                self._last_replay_log_time = now

    def _stop_replay(self, *, reason: str = "user") -> None:
        self._session.stop_replay(reason=reason)

    def _on_replay_stopped(self, reason: str, was_attached: bool) -> None:
        """Present a completed stop while resource cleanup stays with the session owner."""
        self._last_replay_ui_update_time = self._last_replay_log_time = 0.0
        if was_attached:
            carb.log_info(f"[EpisodeRecorder][UI] Replay: stopped (reason={reason})")
            text, color = {
                "user": ("Replay stopped.", CLR_DIM),
                "finished": ("Replay finished.", CLR_GREEN),
                "stage_closed": ("Replay stopped (stage closed).", CLR_YELLOW),
            }.get(reason, ("Replay stopped.", CLR_DIM))
            set_status(self._replay_status_label, text, color, emit_terminal=reason != "user")
        else:
            set_status(self._replay_status_label, "Replay stopped.", CLR_DIM)
        if self._replay_progress_label is not None:
            self._replay_progress_label.text = ""
        self._sync_controls()

    def _close_replayer_silently(self) -> None:
        self._session.close_replay()
        self._last_replay_ui_update_time = self._last_replay_log_time = 0.0
        if self._replay_episode_dropdown is not None:
            self._replay_episode_dropdown.set_items([])
        if self._replay_info_label is not None:
            self._replay_info_label.text = ""
        if self._replay_progress_label is not None:
            self._replay_progress_label.text = ""
        self._clear_replay_warning()

    def _refresh_replay_stage_check(self) -> None:
        """Present the session owner's read-only check of recorded paths in the current stage."""
        warning = self._session.replay_stage_warning()
        if warning:
            self._set_replay_warning(warning)
        else:
            self._clear_replay_warning()

    def _set_replay_warning(self, message: str) -> None:
        if self._replay_warning_label is not None:
            self._replay_warning_label.text = message
        if self._replay_warning_row is not None:
            self._replay_warning_row.visible = True

    def _clear_replay_warning(self) -> None:
        if self._replay_warning_label is not None:
            self._replay_warning_label.text = ""
        if self._replay_warning_row is not None:
            self._replay_warning_row.visible = False

    # ------------------------------------------------------------------
    # Recorder SessionEvents observer
    # ------------------------------------------------------------------

    def _is_recording(self) -> bool:
        return self._session.recorder is not None and self._session.recorder.is_recording

    def _refresh_recording_state(self, started: bool) -> None:
        """Queue a recording-state event on the session owner's application loop."""
        self._session.notify_recording(started)

    def _on_recording_event(self, started: bool, previously_recording: bool) -> None:
        """Present an event already delivered on the owning application thread."""
        if self._destroyed:
            return
        if started:
            set_status(
                self._status_label, f"Recording episode #{self._session.episode_count}", CLR_GREEN, emit_terminal=True
            )
        elif previously_recording:
            set_status(
                self._status_label,
                f"Standby - {self._session.episode_count} episode(s) captured",
                CLR_YELLOW,
                emit_terminal=True,
            )
        self._sync_controls()

    def _on_session_changed(self) -> None:
        """Refresh widgets after a resource or preparation-state transition."""
        if not self._destroyed:
            self._sync_controls()

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def on_stage_closed(self) -> None:
        """Close the active recorder / replayer when the stage goes away."""
        was_recording = self._is_recording()
        active_hdf5_path = self._session.recorder.hdf5_path if self._session.recorder is not None else None
        was_replay_attached = self._session.replay_attached

        if self._session.replay_busy:
            self._stop_replay(reason="stage_closed")
        self._close_recorder_silently()
        self._close_replayer_silently()
        set_status(self._session_label, "", CLR_DIM)
        set_status(self._status_label, "Session closed (stage closed)", CLR_YELLOW)
        set_status(self._replay_status_label, "Replay released (stage closed)", CLR_YELLOW)
        self._sync_controls()

        if was_recording and active_hdf5_path:
            self._notify_stage_close(
                "Stage closed while recording was in progress.\n"
                f"Captured frames were flushed to:\n{active_hdf5_path}",
                duration=8.0,
            )
        elif was_replay_attached:
            self._notify_stage_close("Stage closed while replay was active. Replay was stopped.", duration=5.0)

    def _notify_stage_close(self, message: str, duration: float) -> None:
        """Log and surface a non-blocking notification for a session force-stopped by stage close.

        Args:
            message: Text to log and display.
            duration: Seconds the notification stays on screen.
        """
        carb.log_warn(f"[EpisodeRecorder][UI] {message}")
        try:
            from omni.kit.notification_manager import NotificationStatus, post_notification

            post_notification(message, status=NotificationStatus.WARNING, duration=duration)
        except Exception as exc:
            carb.log_warn(f"[EpisodeRecorder][UI] notification failed: {exc}")

    def destroy(self) -> None:
        """Release widgets and their session owner; safe to repeat."""
        if self._destroyed:
            return
        self._destroyed = True
        if self._recording_update_sub is not None:
            self._recording_update_sub.reset()
            self._recording_update_sub = None
        self._track_status_labels.clear()
        self._session.destroy()
        self._binding_event_sub = None
        self._bindings.clear()

    def _on_binding_event(self, event: Any) -> None:
        """Track external bindings advertised on :data:`EPISODE_BINDING_EVENT`.

        Bindings carrying a non-empty ``session_id`` are dropped when they target a
        different recorder than the one this panel currently owns; this prevents
        cross-talk between concurrent sessions sharing the same event bus. Events
        without a ``session_id`` (or with a falsy one) are treated as global
        advertisements and always counted.

        Args:
            event: Event-dispatcher object containing the binding payload.
        """
        try:
            payload = dict(event.payload) if hasattr(event, "payload") else {}
            action = payload.get("action")
            binding_id = payload.get("binding_id")
            if not binding_id:
                return
            event_session_id = payload.get("session_id")
            if event_session_id and not self._matches_active_session(event_session_id):
                return
            if action == "attach":
                self._bindings[binding_id] = payload
            elif action == "detach":
                self._bindings.pop(binding_id, None)
            else:
                return
            self._refresh_binding_badge()
        except Exception as exc:  # noqa: BLE001
            carb.log_warn(f"[EpisodeRecorder][UI] _on_binding_event failed: {exc}")

    def _matches_active_session(self, event_session_id: str) -> bool:
        """Return True when a binding event's ``session_id`` targets this panel's recorder.

        When no recorder is bound yet, scoped events cannot be addressed to this panel,
        so they are dropped. Once a recorder exists, scoped events must match its
        ``session_id`` exactly.

        Args:
            event_session_id: Session identifier carried by the binding event.

        Returns:
            True when the event targets the active recorder, False otherwise.
        """
        recorder = self._session.recorder
        if recorder is None:
            return False
        try:
            current_session_id = recorder.session_id
        except Exception:
            return False
        if not current_session_id:
            return False
        return str(event_session_id) == str(current_session_id)

    def _refresh_binding_badge(self) -> None:
        """Update the binding badge label based on currently advertised bindings."""
        if self._binding_badge is None:
            return
        if not self._bindings:
            self._binding_badge.text = ""
            self._binding_badge.tooltip = (
                "External inputs (e.g. VR controller buttons) currently wired to this recorder."
            )
            return

        labels: list[str] = []
        details: list[str] = []
        for payload in self._bindings.values():
            label = payload.get("label") or payload.get("binding_id") or "binding"
            command = payload.get("command") or "?"
            labels.append(str(label))
            details.append(f"{label} \u2192 {command}")

        if len(labels) == 1:
            self._binding_badge.text = f"\u25cf {labels[0]}"
        else:
            self._binding_badge.text = f"\u25cf {len(labels)} bindings"
        self._binding_badge.tooltip = "External inputs currently wired to this recorder:\n  " + "\n  ".join(details)

    def _close_recorder_silently(self) -> list[str]:
        if self._recording_update_sub is not None:
            self._recording_update_sub.reset()
            self._recording_update_sub = None
        self._track_status_labels.clear()
        errors = self._session.close_capture()
        self._render_recorded_channels()
        self._refresh_recorded_channels()
        return errors

    # ------------------------------------------------------------------
    # UI state
    # ------------------------------------------------------------------

    def _sync_controls(self) -> None:
        self._refresh_recorded_channels()
        session_open = self._session.recorder is not None
        recording = self._is_recording()
        if self._recording_state_label is not None:
            state, color = (
                ("Recording", CLR_GREEN)
                if recording
                else (("Standby", CLR_YELLOW) if session_open else ("No session", CLR_DIM))
            )
            self._recording_state_label.text = state
            self._recording_state_label.style = {"color": color, "font_size": 16}
        replay_loaded = self._session.replayer is not None
        replay_attached = self._session.replay_attached
        replay_busy = self._session.replay_busy

        if self._session_btn is not None:
            self._session_btn.text = "Close Session" if session_open else "Open Session"
            self._session_btn.enabled = not replay_busy

        if self._episode_btn is not None:
            self._episode_btn.text = "End Episode" if recording else "Start Recording"
            self._episode_btn.enabled = session_open and not replay_busy

        options_editable = not session_open and not replay_busy
        for component in self._setup_components:
            component.enabled = options_editable
        if self._record_backend_dropdown is not None:
            self._record_backend_dropdown.enabled = options_editable
        if self._replay_backend_dropdown is not None:
            self._replay_backend_dropdown.enabled = not replay_busy and not session_open
        if self._replay_file_component is not None:
            self._replay_file_component.enabled = not replay_busy and not session_open
        for widget in (
            self._root_path_field,
            self._output_dir_field,
            self._file_prefix_field,
            self._export_snapshot_btn,
            self._discover_btn,
        ):
            if widget is not None:
                widget.enabled = options_editable
        if self._auto_start_check is not None:
            self._auto_start_check.enabled = not replay_busy

        if self._replay_btn is not None:
            self._replay_btn.text = f"{GLYPHS['timeline_stop']}" if replay_busy else f"{GLYPHS['timeline_play']}"
            self._replay_btn.enabled = (replay_loaded and not session_open) or replay_busy
        if self._replay_pause_btn is not None:
            is_paused = bool(
                replay_attached and self._session.replayer is not None and self._session.replayer.is_paused
            )
            self._replay_pause_btn.text = f"{GLYPHS['timeline_play']}" if is_paused else f"{GLYPHS['timeline_pause']}"
            self._replay_pause_btn.enabled = replay_attached
        if self._replay_prev_btn is not None or self._replay_next_btn is not None:
            cur = (
                self._session.replayer.current_frame if (replay_attached and self._session.replayer is not None) else 0
            )
            total = (
                self._session.replayer.total_frames if (replay_attached and self._session.replayer is not None) else 0
            )
            if self._replay_prev_btn is not None:
                self._replay_prev_btn.enabled = replay_attached and cur > 0
            if self._replay_next_btn is not None:
                self._replay_next_btn.enabled = replay_attached and cur < max(0, total - 1)
        for widget in (self._replay_file_field, self._replay_latest_btn, self._replay_load_btn):
            if widget is not None:
                widget.enabled = not replay_busy and not session_open
        if self._replay_episode_combo is not None:
            self._replay_episode_combo.enabled = replay_loaded and not replay_busy
        if self._replay_seek_timeline_check is not None:
            self._replay_seek_timeline_check.enabled = not replay_busy

    # ------------------------------------------------------------------
    # Settings helpers
    # ------------------------------------------------------------------

    def _get_root_path(self) -> str:
        if self._root_path_field is None:
            return _DEFAULT_ROOT_PATH
        return self._root_path_field.model.get_value_as_string().strip() or _DEFAULT_ROOT_PATH

    def _get_output_dir(self) -> str:
        default = os.path.join(os.getcwd(), _DEFAULT_OUTPUT_SUBDIR)
        if self._output_dir_field is None:
            return default
        return self._output_dir_field.model.get_value_as_string().strip() or default

    def _get_file_prefix(self) -> str:
        if self._file_prefix_field is None:
            return _DEFAULT_FILE_PREFIX
        return self._file_prefix_field.model.get_value_as_string().strip() or _DEFAULT_FILE_PREFIX

    def _get_auto_start_on_play(self) -> bool:
        if self._auto_start_model is None:
            return self._load_bool("auto_start_on_play", _DEFAULT_AUTO_START_ON_PLAY)
        return bool(self._auto_start_model.get_value_as_bool())

    def _get_replay_seek_timeline(self) -> bool:
        if self._replay_seek_timeline_model is None:
            return self._load_bool("replay_seek_timeline", _DEFAULT_REPLAY_SEEK_TIMELINE)
        return bool(self._replay_seek_timeline_model.get_value_as_bool())

    def _load_str(self, key: str) -> str:
        return self._settings.get_as_string(f"{_SETTINGS_PREFIX}/{key}") or ""

    def _save_str(self, key: str, value: str) -> None:
        self._settings.set_string(f"{_SETTINGS_PREFIX}/{key}", value)

    def _load_bool(self, key: str, default: bool) -> bool:
        full_key = f"{_SETTINGS_PREFIX}/{key}"
        value = self._settings.get(full_key)
        if value is None:
            return default
        return bool(value)

    def _save_bool(self, key: str, value: bool) -> None:
        self._settings.set_bool(f"{_SETTINGS_PREFIX}/{key}", bool(value))
