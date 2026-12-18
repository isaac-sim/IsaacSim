# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Extension for generating mobility data using teleoperated robots in Omniverse."""

import asyncio
import glob
import os
import shutil
import tempfile
import weakref
from typing import Any, Final

import carb
import isaacsim.core.experimental.utils.app as app_utils

# import examples to register example robots / scenarios
import isaacsim.replicator.mobility_gen.examples  # noqa: F401
import numpy as np
import omni.ext
import omni.kit
import omni.kit.app
import omni.ui as ui
import omni.usd
from isaacsim.core.experimental.utils.stage import get_current_stage, open_stage_async
from isaacsim.core.rendering_manager import ViewportManager
from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager
from isaacsim.gui.components.menu import make_menu_item_description
from isaacsim.replicator.experimental.mobility_gen import (
    ROBOTS,
    SCENARIOS,
    GamepadDriver,
    KeyboardDriver,
    OccupancyMap,
    RecordingSession,
    collect_input,
    route_chase_through_ppisp,
)
from isaacsim.replicator.mobility_gen.examples import GamepadTeleoperationScenario, KeyboardTeleoperationScenario
from isaacsim.replicator.nurec_utils.rendering_setup import setup_for_rendering
from omni.kit.menu.utils import MenuItemDescription, add_menu_items, remove_menu_items
from omni.kit.notification_manager import NotificationStatus, post_notification
from omni.kit.widget.filebrowser import FileBrowserItem
from omni.kit.window.filepicker import FilePickerDialog

from .style import (
    BUILD_HEIGHT,
    BUILD_PROGRESS_HEIGHT,
    BUILD_STATUS_HEIGHT,
    CHECKBOX_SIZE,
    CONTROL_HEIGHT,
    EMPTY_STATE_BODY_WIDTH,
    EMPTY_STATE_TOP_SPACING,
    ICON_BUTTON_SIZE,
    LABEL_WIDTH,
    PROGRESS_HEIGHT,
    ROW_SPACING,
    SECTION_SPACING,
    TAB_HEIGHT,
    TAB_MARGIN,
    WINDOW_HEIGHT,
    WINDOW_PADDING,
    WINDOW_WIDTH,
    get_style,
)
from .ui_buttons import make_icon_button, make_labeled_icon_button
from .ui_layout import parameter_panel

if "MOBILITY_GEN_DATA" in os.environ:
    DATA_DIR = os.environ["MOBILITY_GEN_DATA"]
else:
    DATA_DIR = os.path.expanduser("~/MobilityGenData")

RECORDINGS_DIR = os.path.join(DATA_DIR, "recordings")
SCENARIOS_DIR = os.path.join(DATA_DIR, "scenarios")

EXTENSION_TITLE: Final[str] = "MobilityGen"

# Occupancy map generation lives in its own extension, which this one links out to.
_OCCUPANCY_MAP_UI_EXT_ID: Final[str] = "isaacsim.asset.gen.omap.ui"
_OCCUPANCY_MAP_WINDOW_TITLE: Final[str] = "Occupancy Map"

# Tabs of the control window, in the order they are laid out.
_TAB_SETUP: Final[int] = 0
_TAB_OCCUPANCY_MAP: Final[int] = 1
_TAB_RECORD: Final[int] = 2
_TAB_TITLES: Final[tuple[str, ...]] = ("Setup", "Occupancy Map", "Record")

# URL schemes that identify a stage or map that is not a local file path.
_URL_SCHEMES: Final[tuple[str, ...]] = ("omniverse:", "http:", "https:")

# Maps each scenario class to the set of input drivers it requires.
# Scenarios not listed here need no input devices.
_SCENARIO_DRIVERS: dict[type, set[type]] = {
    KeyboardTeleoperationScenario: {KeyboardDriver},
    GamepadTeleoperationScenario: {GamepadDriver},
}


def _is_url(path: str) -> bool:
    """Report whether a path is a URL rather than a local file path.

    Args:
        path: Path typed into a field or read back from a stage.

    Returns:
        True if the path carries a URL scheme.
    """
    return "://" in path or path.lower().startswith(_URL_SCHEMES)


class MobilityGenExtension(omni.ext.IExt):
    """Extension for generating mobility data using teleoperated robots in Omniverse.

    This extension provides a user interface for configuring and running mobility generation scenarios.
    Users can select robot types, scenario types, and occupancy maps to create teleoperated data collection
    sessions. The extension handles stage loading, robot spawning, camera setup, and data recording for
    machine learning training datasets.

    The extension creates a single window, shown when the extension is enabled and reopened
    from *Tools > Robotics > MobilityGen*, holding three tabs:

    - Setup: scenario configuration inputs and the Build button
    - Occupancy Map: occupancy map visualization with robot tracking
    - Record: recording status and playback controls

    Key features include:
    - Support for multiple robot types and scenario configurations
    - Real-time occupancy map visualization with robot tracking
    - Keyboard and gamepad input support for teleoperation
    - Automatic data recording with timestamped output files
    - Stage caching and management for consistent scenario replay
    - Physics-based simulation with configurable time steps
    """

    def on_startup(self, ext_id: str) -> None:
        """Initialize the MobilityGen extension.

        Args:
            ext_id: Extension identifier provided by Kit.
        """
        self._init_state()
        self._build_window()
        self._init_dialogs()
        self._select_tab(_TAB_SETUP)
        self._register_menu(ext_id)

    def _init_state(self) -> None:
        """Declare all instance state before anything that can raise.

        Keeping defaults here ensures on_shutdown() is always safe even if
        startup fails partway through.
        """
        # Build / recording orchestration (user-interface-free)
        self.session = RecordingSession()
        self._recordings_dir: str = RECORDINGS_DIR
        self._cached_stage_paths: set[str] = set()

        # Visualization state
        self._omap_update_counter: int = 0
        self._has_omap_image: bool = False
        self._omap_preview_path: str = ""
        self._omap_preview_image_data: list[int] | None = None
        self._omap_preview_image_size: list[int] | None = None

        # Stage the user picked, kept so a build does not latch onto its own stage cache
        self._source_stage_path: str = ""

        # Infrastructure — used by on_shutdown() to know what to clean up
        self._physics_callback_id: int | None = None
        self._keyboard_connected: bool = False
        self._gamepad_connected: bool = False
        self._menu_items: list[MenuItemDescription] = []
        self._build_task: asyncio.Task | None = None

        # Widgets built lazily by the tab build functions, and the file pickers they open.
        self._window: ui.Window | None = None
        self._tab_buttons: list[ui.Button] = []
        self._tab_frames: list[ui.Frame] = []
        self._omap_preview_frame: ui.Frame | None = None
        self._record_content_frame: ui.Frame | None = None
        self._omap_image_provider: ui.ByteImageProvider | None = None
        self._build_button: ui.Button | None = None
        self._build_progress_frame: ui.Frame | None = None
        self._build_progress_bar: ui.ZStack | None = None
        self._build_progress_fill: ui.Rectangle | None = None
        self._build_status_label: ui.Label | None = None
        self._reset_button: ui.InvisibleButton | None = None
        self._start_recording_button: ui.InvisibleButton | None = None
        self._stop_recording_button: ui.InvisibleButton | None = None
        self._recording_count_label: ui.Label | None = None
        self.robot_combo_box: ui.ComboBox | None = None
        self.scenario_combo_box: ui.ComboBox | None = None
        self._combo_callbacks_wired: bool = False
        self._stage_file_picker: FilePickerDialog | None = None
        self._omap_file_picker: FilePickerDialog | None = None
        self._output_dir_picker: FilePickerDialog | None = None
        self._omap_not_found_dialog: omni.kit.window.popup_dialog.MessageDialog | None = None

        # Models outlive the widgets bound to them, so a tab rebuild keeps its field values.
        self.scene_usd_field_string_model = ui.SimpleStringModel()
        self.omap_field_string_model = ui.SimpleStringModel()
        self._use_current_stage_model = ui.SimpleBoolModel(True)
        self._output_dir_model = ui.SimpleStringModel(self._recordings_dir)
        self._recording_count_model = ui.SimpleStringModel("0")
        self._recording_name_model = ui.SimpleStringModel("")
        self._recording_duration_model = ui.SimpleStringModel("0.00")

        self.scene_usd_field_string_model.add_value_changed_fn(self._on_settings_changed)
        self.omap_field_string_model.add_value_changed_fn(self._on_omap_path_changed)
        self._use_current_stage_model.add_value_changed_fn(self._on_use_current_stage_changed)
        self._output_dir_model.add_value_changed_fn(self._on_output_dir_changed)

    def _register_menu(self, ext_id: str) -> None:
        """Add the menu item that toggles the control window.

        Args:
            ext_id: Extension identifier provided by Kit.
        """
        menu_entry = [
            make_menu_item_description(ext_id, EXTENSION_TITLE, lambda a=weakref.proxy(self): a._menu_callback())
        ]
        self._menu_items = [MenuItemDescription(name="Robotics", sub_menu=menu_entry)]
        add_menu_items(self._menu_items, "Tools")

    def _menu_callback(self) -> None:
        """Toggle the visibility of the control window."""
        if self._window is not None:
            self._window.visible = not self._window.visible

    def _build_window(self) -> None:
        """Build the control window and its tab bar.

        The window is shown when the extension is enabled, and docked next to Property
        rather than left floating over the viewport. Closing it and reopening it from
        *Tools > Robotics > MobilityGen* keeps the same window. Each tab is a frame with a
        build function, so its widgets are created the first time the tab is shown.
        """
        self._omap_image_provider = ui.ByteImageProvider()
        self._window = ui.Window(EXTENSION_TITLE, width=WINDOW_WIDTH, height=WINDOW_HEIGHT)
        self._window.deferred_dock_in("Property", ui.DockPolicy.CURRENT_WINDOW_IS_ACTIVE)
        with self._window.frame:
            with ui.VStack(spacing=SECTION_SPACING, style=get_style()):
                ui.Spacer(height=WINDOW_PADDING)
                with ui.HStack(spacing=0):
                    ui.Spacer(width=WINDOW_PADDING)
                    with ui.VStack(spacing=SECTION_SPACING):
                        with ui.VStack(spacing=0, height=TAB_HEIGHT + 2 * TAB_MARGIN):
                            ui.Spacer(height=TAB_MARGIN)
                            with ui.HStack(spacing=ROW_SPACING, height=TAB_HEIGHT):
                                self._tab_buttons = [
                                    ui.Button(
                                        title,
                                        clicked_fn=lambda index=index: self._select_tab(index),
                                        style_type_name_override="tab",
                                    )
                                    for index, title in enumerate(_TAB_TITLES)
                                ]
                            ui.Spacer(height=TAB_MARGIN)
                        self._tab_frames = [ui.Frame(), ui.Frame(), ui.Frame()]
                        self._tab_frames[_TAB_SETUP].set_build_fn(self._build_setup_tab)
                        self._tab_frames[_TAB_OCCUPANCY_MAP].set_build_fn(self._build_occupancy_map_tab)
                        self._tab_frames[_TAB_RECORD].set_build_fn(self._build_record_tab)
                    ui.Spacer(width=WINDOW_PADDING)
                ui.Spacer(height=WINDOW_PADDING)

        self.update_recording_count()

    def _select_tab(self, tab_index: int) -> None:
        """Show one tab and hide the others.

        Args:
            tab_index: Index of the tab to show.
        """
        for index, button in enumerate(self._tab_buttons):
            button.selected = index == tab_index
        for index, frame in enumerate(self._tab_frames):
            frame.visible = index == tab_index

    def _build_setup_tab(self) -> None:
        """Build the scenario configuration inputs, the Build button, and build progress."""
        with ui.VStack(spacing=SECTION_SPACING):
            with parameter_panel():
                with ui.HStack(spacing=ROW_SPACING, height=CONTROL_HEIGHT):
                    ui.Label("Stage", width=LABEL_WIDTH, style_type_name_override="row_label")
                    with ui.HStack(width=0, height=CONTROL_HEIGHT, spacing=ROW_SPACING):
                        with ui.VStack(width=CHECKBOX_SIZE, height=CONTROL_HEIGHT, spacing=0):
                            ui.Spacer()
                            ui.CheckBox(model=self._use_current_stage_model, width=CHECKBOX_SIZE, height=CHECKBOX_SIZE)
                            ui.Spacer()
                        ui.Label(
                            "Use Current Stage",
                            width=0,
                            height=CONTROL_HEIGHT,
                            style_type_name_override="row_label",
                        )
                    ui.StringField(model=self.scene_usd_field_string_model, height=CONTROL_HEIGHT)
                    ui.Button("...", width=ICON_BUTTON_SIZE, height=ICON_BUTTON_SIZE, clicked_fn=self._browse_stage)

                with ui.HStack(spacing=ROW_SPACING, height=CONTROL_HEIGHT):
                    ui.Label("Occupancy Map", width=LABEL_WIDTH, style_type_name_override="row_label")
                    make_icon_button(
                        "open_external.svg",
                        self._open_occupancy_map_ui,
                        size=ICON_BUTTON_SIZE,
                        icon_size=ICON_BUTTON_SIZE - 4,
                        name="open_occupancy_map",
                    )
                    ui.StringField(model=self.omap_field_string_model, height=CONTROL_HEIGHT)
                    ui.Button("...", width=ICON_BUTTON_SIZE, height=ICON_BUTTON_SIZE, clicked_fn=self._browse_omap)

                with ui.HStack(spacing=ROW_SPACING, height=CONTROL_HEIGHT):
                    ui.Label("Robot Type", width=LABEL_WIDTH, style_type_name_override="row_label")
                    self.robot_combo_box = ui.ComboBox(0, *ROBOTS.names(), height=ui.Pixel(CONTROL_HEIGHT))

                with ui.HStack(spacing=ROW_SPACING, height=CONTROL_HEIGHT):
                    ui.Label("Scenario Type", width=LABEL_WIDTH, style_type_name_override="row_label")
                    self.scenario_combo_box = ui.ComboBox(0, *SCENARIOS.names(), height=ui.Pixel(CONTROL_HEIGHT))

                self._build_button = ui.Button(
                    "Build",
                    height=BUILD_HEIGHT,
                    clicked_fn=self.build_scenario,
                    style_type_name_override="build",
                )
                self._build_progress_frame = ui.Frame(height=ui.Pixel(BUILD_PROGRESS_HEIGHT), visible=False)
                with self._build_progress_frame:
                    with ui.VStack(spacing=SECTION_SPACING):
                        self._build_status_label = ui.Label(
                            "", height=BUILD_STATUS_HEIGHT, style_type_name_override="build_status"
                        )
                        # omni.ui.ProgressBar paints its raw fraction next to the bar, so the
                        # fill is drawn directly instead.
                        self._build_progress_bar = ui.ZStack(height=PROGRESS_HEIGHT)
                        with self._build_progress_bar:
                            ui.Rectangle(style_type_name_override="build_progress_track")
                            with ui.HStack(spacing=0):
                                self._build_progress_fill = ui.Rectangle(
                                    width=ui.Percent(0),
                                    style_type_name_override="build_progress_fill",
                                )
                                ui.Spacer()
            ui.Spacer()

        self._wire_combo_box_callbacks()
        if self._use_current_stage_model.get_value_as_bool():
            self._use_current_stage(quiet=True)

    def _wire_combo_box_callbacks(self) -> None:
        """Re-enable the Build button whenever a combo box selection changes.

        The combo boxes are created by the Setup tab build function rather than by
        ``_init_state()``, so their models cannot be subscribed to any earlier.
        """
        if self._combo_callbacks_wired:
            return
        self.robot_combo_box.model.get_item_value_model().add_value_changed_fn(self._on_settings_changed)
        self.scenario_combo_box.model.get_item_value_model().add_value_changed_fn(self._on_settings_changed)
        self._combo_callbacks_wired = True

    def _on_settings_changed(self, _model: Any = None) -> None:
        """Re-enable the Build button, and drop the result of the previous build.

        Args:
            _model: Model that changed, passed by omni.ui.
        """
        if self._build_task is not None and not self._build_task.done():
            return
        if self._build_button is not None:
            self._build_button.enabled = True
        if self._build_progress_frame is not None:
            self._build_progress_frame.visible = False

    def _on_omap_path_changed(self, _model: Any = None) -> None:
        """Re-enable the Build button and preview the occupancy map that was entered.

        Args:
            _model: Model that changed, passed by omni.ui.
        """
        self._on_settings_changed()
        self._load_occupancy_map_preview(self.omap_field_string_model.as_string)

    def _on_output_dir_changed(self, _model: Any = None) -> None:
        """Point recording output at the directory that was entered.

        Args:
            _model: Model that changed, passed by omni.ui.
        """
        path = self._output_dir_model.as_string.strip()
        if path:
            self._recordings_dir = os.path.normpath(os.path.expanduser(path))
            # build() copies the directory into the session, so a session built before this
            # edit would keep recording to the old one.
            self.session.recordings_dir = self._recordings_dir
        self.update_recording_count()

    def _build_occupancy_map_tab(self) -> None:
        """Build the occupancy map visualization and the link to the generation tool."""
        with ui.VStack(spacing=SECTION_SPACING):
            self._omap_preview_frame = ui.Frame()
            self._omap_preview_frame.set_build_fn(self._build_omap_preview)
            ui.Button(
                "Open Occupancy Map Generation",
                height=BUILD_HEIGHT,
                clicked_fn=self._open_occupancy_map_ui,
                style_type_name_override="build",
            )

    def _build_omap_preview(self) -> None:
        """Build the occupancy map visualization, or a placeholder when there is none."""
        if self._has_omap_image:
            with ui.ZStack(height=ui.Fraction(1)):
                ui.Rectangle(style_type_name_override="omap_preview")
                ui.ImageWithProvider(
                    self._omap_image_provider,
                    fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT,
                    alignment=ui.Alignment.CENTER,
                )
        else:
            self._build_empty_state(
                "No Occupancy Map Loaded",
                "Create an occupancy map with the Occupancy Map Generation tool, or select a "
                "generated map.yaml file on the Setup tab.",
            )

    def _build_record_tab(self) -> None:
        """Build the record tab, whose content depends on whether a scenario exists."""
        self._record_content_frame = ui.Frame()
        self._record_content_frame.set_build_fn(self._build_record_content)

    def _build_record_content(self) -> None:
        """Build the recording status rows and controls, or a placeholder before a build."""
        if self.session.scenario is None:
            self._recording_count_label = None
            self._start_recording_button = None
            self._stop_recording_button = None
            self._reset_button = None
            self._build_empty_state(
                "Build MobilityGen Scene",
                "Build a MobilityGen scene in the Setup tab before you can start recording the robot movement.",
            )
            return

        with ui.VStack(spacing=SECTION_SPACING):
            with parameter_panel():
                with ui.HStack(spacing=ROW_SPACING, height=CONTROL_HEIGHT):
                    ui.Label("Number of Recordings", width=LABEL_WIDTH, style_type_name_override="row_label")
                    self._recording_count_label = ui.Label(
                        self._recording_count_model.as_string, style_type_name_override="value"
                    )

                with ui.HStack(spacing=ROW_SPACING, height=CONTROL_HEIGHT):
                    ui.Label("Output Directory", width=LABEL_WIDTH, style_type_name_override="row_label")
                    ui.StringField(model=self._output_dir_model, height=CONTROL_HEIGHT)
                    ui.Button(
                        "...",
                        width=ICON_BUTTON_SIZE,
                        height=ICON_BUTTON_SIZE,
                        clicked_fn=self._browse_output_directory,
                    )

                with ui.HStack(spacing=ROW_SPACING, height=CONTROL_HEIGHT):
                    ui.Label("Current Recording Name", width=LABEL_WIDTH, style_type_name_override="row_label")
                    ui.StringField(model=self._recording_name_model, height=CONTROL_HEIGHT, enabled=False)

                with ui.HStack(spacing=ROW_SPACING, height=CONTROL_HEIGHT):
                    ui.Label("Recording Duration", width=LABEL_WIDTH, style_type_name_override="row_label")
                    ui.StringField(model=self._recording_duration_model, height=CONTROL_HEIGHT, enabled=False)

                with ui.HStack(spacing=SECTION_SPACING, height=BUILD_HEIGHT):
                    self._start_recording_button = make_labeled_icon_button(
                        "Record", "record.svg", self.enable_recording, name="start_recording"
                    )
                    self._stop_recording_button = make_labeled_icon_button(
                        "Stop Recording", "stop.svg", self.disable_recording, name="stop_recording"
                    )
                    self._reset_button = make_icon_button("refresh.svg", self.reset, name="reset_scenario")
            ui.Spacer()

        self._refresh_recording_controls()
        self.update_recording_count()

    def _build_empty_state(self, title: str, body: str) -> None:
        """Build the placeholder shown by a tab that has nothing to display yet.

        Args:
            title: Headline of the placeholder.
            body: Sentence telling the user what to do to fill the tab.
        """
        with ui.VStack(spacing=ROW_SPACING):
            ui.Spacer(height=EMPTY_STATE_TOP_SPACING)
            ui.Label(title, height=0, style_type_name_override="empty_state_title")
            with ui.HStack(height=0):
                ui.Spacer()
                ui.Label(
                    body,
                    width=EMPTY_STATE_BODY_WIDTH,
                    word_wrap=True,
                    style_type_name_override="empty_state_body",
                )
                ui.Spacer()
            ui.Spacer()

    def _open_occupancy_map_ui(self) -> None:
        """Show the Occupancy Map Generation window, enabling its extension if needed."""
        try:
            ext_manager = omni.kit.app.get_app().get_extension_manager()
            if not ext_manager.is_extension_enabled(_OCCUPANCY_MAP_UI_EXT_ID):
                ext_manager.set_extension_enabled_immediate(_OCCUPANCY_MAP_UI_EXT_ID, True)
            ui.Workspace.show_window(_OCCUPANCY_MAP_WINDOW_TITLE, True)
            window = ui.Workspace.get_window(_OCCUPANCY_MAP_WINDOW_TITLE)
        except Exception as e:
            carb.log_error(f"MobilityGen: failed to open the Occupancy Map window — {e}")
            window = None

        if window is None:
            post_notification(
                f"Could not open the Occupancy Map window. Enable the {_OCCUPANCY_MAP_UI_EXT_ID} extension.",
                status=NotificationStatus.WARNING,
            )
            return
        window.visible = True
        window.focus()

    def _normalize_path(self, path: str) -> str:
        """Normalize a stage path, leaving URL schemes intact.

        Args:
            path: Path typed into the stage field, or read back from the open stage.

        Returns:
            The normalized path, or an empty string if nothing was entered.
        """
        path = (path or "").strip()
        if not path:
            return ""
        if _is_url(path):
            return path.replace("\\", "/")
        return os.path.normpath(os.path.expanduser(path))

    def _is_stage_cache_path(self, path: str) -> bool:
        """Report whether a path is a temporary stage copy that a build of this session made.

        Only the copies :meth:`_cache_stage` created count. A stage the user keeps under the
        system temp directory is theirs to build from.

        Args:
            path: Normalized stage path.

        Returns:
            True if the path is one of this session's stage caches.
        """
        if not path or _is_url(path):
            return False
        return os.path.normcase(path) in self._cached_stage_paths

    def _stage_path_exists(self, path: str) -> bool:
        """Report whether a stage path can be opened.

        URLs are accepted without a check, because resolving one means fetching it.

        Args:
            path: Normalized stage path.

        Returns:
            True if the path is a URL or an existing file.
        """
        if not path:
            return False
        return _is_url(path) or os.path.isfile(path)

    def _remember_stage_path(self, path: str) -> None:
        """Remember a stage the user chose, so a later build can fall back to it.

        Args:
            path: Normalized stage path.
        """
        if path and not self._is_stage_cache_path(path):
            self._source_stage_path = path

    def _on_use_current_stage_changed(self, model: ui.SimpleBoolModel) -> None:
        """Fill the stage field from the open stage when the checkbox is ticked.

        Args:
            model: The checkbox model.
        """
        if model.get_value_as_bool():
            self._use_current_stage()

    def _use_current_stage(self, *, quiet: bool = False) -> None:
        """Set the stage field to the path of the stage that is currently open.

        Args:
            quiet: Suppress the notifications explaining why the stage cannot be used.
                Set while building the tab, where the user did not ask for anything yet.
        """
        stage = omni.usd.get_context().get_stage()
        root_layer = stage.GetRootLayer() if stage is not None else None
        real_path = self._normalize_path(root_layer.realPath if root_layer is not None else "")
        if not real_path:
            if not quiet:
                post_notification(
                    "The current stage has not been saved. Save it, or select a stage file.",
                    status=NotificationStatus.WARNING,
                )
            return

        if self._is_stage_cache_path(real_path):
            # A build leaves its own stage cache open. Keep pointing at the original stage.
            fallback = self._source_stage_path
            if self._stage_path_exists(fallback):
                self._set_stage_path(fallback)
            elif not quiet:
                post_notification(
                    "The current stage is a MobilityGen stage cache. Select the original stage file.",
                    status=NotificationStatus.WARNING,
                )
            return

        self._set_stage_path(real_path)

    def _set_stage_path(self, path: str) -> None:
        """Show a stage path in the field, remember it, and re-enable the Build button.

        Args:
            path: Normalized stage path.
        """
        self.scene_usd_field_string_model.set_value(path)
        self._remember_stage_path(path)
        self._on_settings_changed()

    def _reconnect_input_drivers(self, scenario_type: type) -> None:
        """Disconnect all input drivers, then connect only what this scenario needs.

        Args:
            scenario_type: The scenario class about to be built.
        """
        if self._keyboard_connected:
            self._keyboard_connected = False
            KeyboardDriver.disconnect()
        if self._gamepad_connected:
            self._gamepad_connected = False
            GamepadDriver.disconnect()

        for driver_cls in _SCENARIO_DRIVERS.get(scenario_type, set()):
            driver_cls.connect()
            if driver_cls is KeyboardDriver:
                self._keyboard_connected = True
            elif driver_cls is GamepadDriver:
                self._gamepad_connected = True

    def _init_dialogs(self) -> None:
        """Create reusable error dialogs for occupancy map path validation."""
        self._omap_not_found_dialog = omni.kit.window.popup_dialog.MessageDialog(
            message="Occupancy map does not exist.  Please enter a file path that exists.",
            disable_cancel_button=True,
            title="Invalid occupancy map.",
            ok_handler=lambda dialog: dialog.hide(),
        )

    def _browse_stage(self) -> None:
        """Open a file picker dialog to select the stage USD or USDZ file."""

        def _filter_usd(item: FileBrowserItem) -> bool:
            if not item or item.is_folder:
                return True
            return os.path.splitext(item.path)[1].lower() in (".usd", ".usda", ".usdc", ".usdz")

        self._use_current_stage_model.set_value(False)
        self._stage_file_picker = None
        self._stage_file_picker = FilePickerDialog(
            "Select Stage",
            allow_multi_selection=False,
            apply_button_label="Select",
            click_apply_handler=lambda filename, dirname: self._on_stage_file_selected(filename, dirname),
            click_cancel_handler=lambda _filename, _dirname: self._stage_file_picker.hide(),
            item_filter_fn=_filter_usd,
            item_filter_options=[".usd Files (*.usd, *.usda, *.usdc, *.usdz)"],
        )

    def _on_stage_file_selected(self, filename: str, dirname: str) -> None:
        """Set the stage field to the selected file path and close the picker.

        Args:
            filename: Name of the selected stage file.
            dirname: Directory containing the selected stage file.
        """
        self._set_stage_path(self._normalize_path(os.path.join(dirname, filename)))
        self._stage_file_picker.hide()

    def _browse_omap(self) -> None:
        """Open a file picker dialog to select the occupancy map YAML file."""

        def _filter_yaml(item: FileBrowserItem) -> bool:
            if not item or item.is_folder:
                return True
            return os.path.splitext(item.path)[1].lower() in (".yaml", ".yml")

        self._omap_file_picker = None
        self._omap_file_picker = FilePickerDialog(
            "Select Occupancy Map",
            allow_multi_selection=False,
            apply_button_label="Select",
            click_apply_handler=lambda filename, dirname: self._on_omap_file_selected(filename, dirname),
            click_cancel_handler=lambda _filename, _dirname: self._omap_file_picker.hide(),
            item_filter_fn=_filter_yaml,
            item_filter_options=[".yaml Files (*.yaml, *.yml)"],
        )

    def _on_omap_file_selected(self, filename: str, dirname: str) -> None:
        """Set the occupancy map field to the selected file path and close the picker.

        Args:
            filename: Name of the selected occupancy map file.
            dirname: Directory containing the selected occupancy map file.
        """
        self.omap_field_string_model.set_value(os.path.join(dirname, filename))
        self._omap_file_picker.hide()

    def _browse_output_directory(self) -> None:
        """Open a file picker dialog to select the directory recordings are written to."""

        def _filter_dirs(item: FileBrowserItem) -> bool:
            return bool(item and item.is_folder)

        self._output_dir_picker = None
        self._output_dir_picker = FilePickerDialog(
            "Select Output Directory",
            allow_multi_selection=False,
            apply_button_label="Select",
            click_apply_handler=lambda filename, dirname: self._on_output_dir_selected(filename, dirname),
            click_cancel_handler=lambda _filename, _dirname: self._output_dir_picker.hide(),
            item_filter_fn=_filter_dirs,
        )

    def _on_output_dir_selected(self, filename: str, dirname: str) -> None:
        """Set the output directory field to the selected directory and close the picker.

        Args:
            filename: Name of the selected directory, empty when only a directory was opened.
            dirname: Directory the picker is showing.
        """
        selected = os.path.join(dirname, filename) if filename else dirname
        if os.path.isdir(selected):
            self._output_dir_model.set_value(os.path.normpath(selected))
        else:
            post_notification("Please select a directory.", status=NotificationStatus.WARNING)
        self._output_dir_picker.hide()

    def _load_occupancy_map_preview(self, yaml_path: str) -> None:
        """Load the occupancy map at a path so it can be previewed before a build.

        A path is only read once, because the field reports a change per keystroke.

        Args:
            yaml_path: Path to a ROS occupancy map YAML file.
        """
        yaml_path = self._normalize_path(yaml_path)
        if yaml_path == self._omap_preview_path:
            return
        self._omap_preview_path = yaml_path
        self._omap_preview_image_data = None
        self._omap_preview_image_size = None

        if yaml_path and (_is_url(yaml_path) or os.path.isfile(yaml_path)):
            try:
                image = OccupancyMap.from_ros_yaml(yaml_path).ros_image().convert("RGBA")
                self._omap_preview_image_data = list(image.tobytes())
                self._omap_preview_image_size = [image.width, image.height]
            except Exception as e:
                # A half-typed path is not an error worth warning about.
                carb.log_info(f"MobilityGen: could not preview occupancy map {yaml_path} — {e}")
        self.draw_visualization_image()

    def draw_visualization_image(self) -> None:
        """Update the occupancy map visualization image.

        A built scenario draws the robot on the map, so its visualization wins over the
        preview of the map file that is currently selected.
        """
        if self._omap_image_provider is None:
            self._has_omap_image = False
        elif self.session.scenario is not None:
            image = self.session.scenario.get_visualization_image().copy().convert("RGBA")
            data = np.frombuffer(image.tobytes(), dtype=np.uint8)
            self._omap_image_provider.set_data_array(data, [image.width, image.height], strict=True)
            self._has_omap_image = True
        elif self._omap_preview_image_data is not None:
            self._omap_image_provider.set_bytes_data(self._omap_preview_image_data, self._omap_preview_image_size)
            self._has_omap_image = True
        else:
            self._has_omap_image = False
        if self._omap_preview_frame is not None:
            self._omap_preview_frame.rebuild()

    def update_recording_count(self) -> None:
        """Update the recording count display.

        Counts the number of existing recordings in the recordings directory and updates the UI label.
        """
        num_recordings = len(glob.glob(os.path.join(self._recordings_dir, "*")))
        self._recording_count_model.set_value(str(num_recordings))
        if self._recording_count_label is not None:
            self._recording_count_label.text = self._recording_count_model.as_string

    def on_shutdown(self) -> None:
        """Clean up resources when the extension shuts down.

        Removes the menu item, disconnects input drivers, removes physics callbacks, and
        cleans up the cached stage temp directory. Safe to call even if on_startup()
        failed partway through.
        """
        if self._menu_items:
            remove_menu_items(self._menu_items, "Tools")
            self._menu_items = []
        if self._build_task is not None:
            self._build_task.cancel()
            self._build_task = None
        # Drop the widget references first, so tearing the scenario down does not rebuild
        # frames that Kit is destroying.
        self._release_widgets()
        if self._keyboard_connected:
            KeyboardDriver.disconnect()
        if self._gamepad_connected:
            GamepadDriver.disconnect()
        self._deregister_physics_callback()
        self.clear_scenario()

    def _release_widgets(self) -> None:
        """Drop every reference this extension holds to a widget of the control window."""
        for picker in (self._stage_file_picker, self._omap_file_picker, self._output_dir_picker):
            if picker is not None:
                try:
                    picker.hide()
                except Exception as e:  # a picker Kit already tore down must not block shutdown
                    carb.log_info(f"MobilityGen: could not hide a file picker on shutdown — {e}")
        self._stage_file_picker = None
        self._omap_file_picker = None
        self._output_dir_picker = None
        self._window = None
        self._tab_buttons = []
        self._tab_frames = []
        self._omap_preview_frame = None
        self._record_content_frame = None
        self._omap_image_provider = None
        self._build_button = None
        self._build_progress_frame = None
        self._build_progress_bar = None
        self._build_progress_fill = None
        self._build_status_label = None
        self._reset_button = None
        self._start_recording_button = None
        self._stop_recording_button = None
        self._recording_count_label = None
        self.robot_combo_box = None
        self.scenario_combo_box = None

    def _deregister_physics_callback(self) -> None:
        """Deregister the physics step callback if one is currently registered."""
        if self._physics_callback_id is not None:
            SimulationManager.deregister_callback(self._physics_callback_id)
            self._physics_callback_id = None

    def _on_recording_started(self) -> None:
        """Refresh the recording name/duration labels and count for a new recording."""
        recording_name = os.path.basename(self.session.recording_path) if self.session.recording_path else ""
        self._recording_name_model.set_value(recording_name)
        self._recording_duration_model.set_value(f"{self.session.recording_time:.2f}")
        self.update_recording_count()

    def clear_recording(self) -> None:
        """Clear the current recording session.

        Closes the writer and clears recording display labels.
        """
        self.session.clear_recording()
        self._recording_name_model.set_value("")
        self._recording_duration_model.set_value("0.00")

    def _refresh_recording_controls(self) -> None:
        """Enable the recording controls that the current session state allows."""
        has_scenario = self.session.scenario is not None
        is_recording = self.session.recording_enabled
        if self._reset_button is not None:
            self._reset_button.enabled = has_scenario and not is_recording
        if self._start_recording_button is not None:
            self._start_recording_button.enabled = has_scenario and not is_recording
        if self._stop_recording_button is not None:
            self._stop_recording_button.enabled = has_scenario and is_recording

    def _rebuild_record_tab(self) -> None:
        """Rebuild the record tab, which swaps between its placeholder and its controls."""
        if self._record_content_frame is not None:
            self._record_content_frame.rebuild()

    def clear_scenario(self) -> None:
        """Clear the current scenario.

        Drops the scenario instance and cleans up the cached stage temp directory.
        """
        self.session.clear()
        self._omap_update_counter = 0
        self._refresh_recording_controls()
        self._rebuild_record_tab()
        self.draw_visualization_image()

    def enable_recording(self) -> None:
        """Enable data recording for the current scenario.

        Starts a new recording session if a scenario is active and recording is not already enabled.
        """
        if not self.session.recording_enabled:
            self.session.enable_recording()
            self._on_recording_started()
            self._refresh_recording_controls()

    def disable_recording(self) -> None:
        """Disable data recording and clear the current recording session."""
        self.session.disable_recording()
        self._recording_name_model.set_value("")
        self._recording_duration_model.set_value("0.00")
        self._refresh_recording_controls()

    def reset(self) -> None:
        """Reset the scenario to its initial state.

        Resets the scenario and starts a new recording if recording is enabled.
        """
        self.session.reset()
        if self.session.recording_enabled:
            self._on_recording_started()
        self.draw_visualization_image()

    def on_physics(self, step_size: int, _context: Any = None) -> None:
        """Physics step callback that advances the scenario and handles recording.

        Args:
            step_size: The physics step size in simulation time units.
            _context: Optional simulation context passed by the simulation manager.
        """
        if self.session.scenario is None:
            return

        is_alive = self.session.step(step_size)

        if not is_alive:
            # The session restarted the recording on reset; refresh the labels.
            if self.session.recording_enabled:
                self._on_recording_started()
            self.draw_visualization_image()

        if self.session.writer is not None and self.session.step_count % 15 == 0:
            self._recording_duration_model.set_value(f"{self.session.recording_time:.2f}")

        self._omap_update_counter += 1
        if self._omap_update_counter >= 15:
            self._omap_update_counter = 0
            self.draw_visualization_image()

    def build_scenario(self) -> None:
        """Build and initialize a new mobility generation scenario based on UI parameters."""
        if self._build_task is not None and not self._build_task.done():
            return
        if self._build_button is not None:
            self._build_button.enabled = False
        self._build_task = asyncio.ensure_future(self._run_build_scenario())

    async def _run_build_scenario(self) -> None:
        """Run a scenario build, reporting its progress and its outcome."""
        succeeded = False
        try:
            await self._set_build_progress(0.05, "Preparing build...")
            succeeded = await self._build_scenario_async()
        except asyncio.CancelledError:
            raise
        except Exception as e:
            carb.log_error(f"MobilityGen: unexpected build failure — {e}")
            post_notification(f"Build failed: {e}", status=NotificationStatus.WARNING)
            self._enable_build_button()
        finally:
            self._finish_build_progress(succeeded)
            self._build_task = None

    async def _set_build_progress(self, value: float, status: str) -> None:
        """Show a build step, then give Kit a frame to paint it before the step runs.

        Args:
            value: Fraction of the build that is done, in [0, 1].
            status: Sentence naming the step that is about to run.
        """
        if self._build_progress_frame is not None:
            self._build_progress_frame.visible = True
        if self._build_progress_bar is not None:
            self._build_progress_bar.visible = True
        self._set_progress_fraction(value)
        if self._build_status_label is not None:
            self._build_status_label.text = status
        await app_utils.update_app_async()

    def _finish_build_progress(self, succeeded: bool) -> None:
        """Report the outcome of a build and hide the progress bar.

        Args:
            succeeded: Whether the build ran to completion.
        """
        if self._build_status_label is not None:
            self._build_status_label.text = "Build complete." if succeeded else "Build failed."
        if succeeded:
            self._set_progress_fraction(1.0)
        if self._build_progress_bar is not None:
            self._build_progress_bar.visible = False

    def _set_progress_fraction(self, value: float) -> None:
        """Resize the progress fill to a fraction of the bar.

        Args:
            value: Fraction of the build that is done, clamped to [0, 1].
        """
        if self._build_progress_fill is not None:
            self._build_progress_fill.width = ui.Percent(max(0.0, min(1.0, value)) * 100.0)

    def _enable_build_button(self) -> None:
        """Re-enable the Build button so a failed build can be corrected and retried."""
        if self._build_button is not None:
            self._build_button.enabled = True

    def _resolve_stage_path(self) -> str:
        """Resolve the stage to build from, from the checkbox, the field, and the last pick.

        Returns:
            The normalized stage path, or an empty string if none was entered.
        """
        if self._use_current_stage_model.get_value_as_bool():
            self._use_current_stage(quiet=True)
        stage_path = self._normalize_path(self.scene_usd_field_string_model.as_string)
        if self._is_stage_cache_path(stage_path):
            # Rebuilding after a build: the field holds the stage cache of the previous one.
            stage_path = self._source_stage_path
        self.scene_usd_field_string_model.set_value(stage_path)
        self._remember_stage_path(stage_path)
        return stage_path

    async def _build_scenario_async(self) -> bool:
        """Orchestrate the full scenario build lifecycle asynchronously.

        Sequence: teardown any active scenario → wait for stage to be closeable →
        clear recording/scenario state → resolve UI selections → connect input drivers →
        load and cache the stage → set up simulation and spawn the robot → start physics →
        register the physics step callback → enable scenario controls.

        Re-enables the Build button and returns early on any failure.

        Returns:
            True if the scenario was built and the simulation started.
        """
        # Teardown previous scenario before touching the stage
        self._deregister_physics_callback()
        if app_utils.is_playing():
            app_utils.stop()
            await app_utils.update_app_async()

        # Wait until Kit considers the stage safe to close.
        # initialize_physics() bumps the stage ref count to 2; open_stage_async
        # expects 1.  can_close_stage() returns True once the count drops back.
        while not omni.usd.get_context().can_close_stage():
            await app_utils.update_app_async()

        self.clear_recording()
        self.clear_scenario()
        self.disable_recording()

        # Resolve types from UI
        scenario_type = SCENARIOS.get_index(self.scenario_combo_box.model.get_item_value_model().get_value_as_int())
        robot_type = ROBOTS.get_index(self.robot_combo_box.model.get_item_value_model().get_value_as_int())

        scene_usd_str = self._resolve_stage_path()
        if not scene_usd_str:
            post_notification(
                "No stage selected. Enter a stage path, or tick Use Current Stage once the open "
                "stage has been saved.",
                status=NotificationStatus.WARNING,
            )
            self._enable_build_button()
            return False
        if not self._stage_path_exists(scene_usd_str):
            post_notification(f"Stage file not found: {scene_usd_str}", status=NotificationStatus.WARNING)
            self._enable_build_button()
            return False

        await self._set_build_progress(0.15, "Connecting input controls...")
        try:
            self._reconnect_input_drivers(scenario_type)
        except Exception as e:
            carb.log_error(f"MobilityGen: failed to connect input drivers — {e}")
            self._enable_build_button()
            return False

        omap_path = os.path.expanduser(self.omap_field_string_model.as_string.strip())
        if not omap_path:
            post_notification(
                "No occupancy map selected. Select the generated map.yaml file.",
                status=NotificationStatus.WARNING,
            )
            self._enable_build_button()
            return False

        await self._set_build_progress(0.25, "Loading occupancy map...")
        try:
            occupancy_map = OccupancyMap.from_ros_yaml(omap_path)
        except FileNotFoundError:
            carb.log_error(f"MobilityGen: occupancy map not found: {omap_path}")
            self._omap_not_found_dialog.show()
            self._enable_build_button()
            return False
        except Exception as e:
            carb.log_error(f"MobilityGen: failed to load occupancy map — {e}")
            post_notification(
                f"Failed to load the occupancy map. Check that map.png sits beside map.yaml. ({e})",
                status=NotificationStatus.WARNING,
            )
            self._enable_build_button()
            return False

        await self._set_build_progress(0.40, "Caching and opening the stage...")
        try:
            cached_stage_path = await self._cache_stage(scene_usd_str)
        except Exception as e:
            carb.log_error(f"MobilityGen: failed to cache stage — {e}")
            post_notification(f"Failed to open the stage {scene_usd_str}. ({e})", status=NotificationStatus.WARNING)
            self._enable_build_button()
            return False

        # NuRec: apply the render carb overrides for the loaded stage. Abort the build (rather than
        # render a black scene) if a launch prerequisite is unmet (e.g. omni.rtx.spg not enabled).
        await self._set_build_progress(0.60, "Configuring rendering...")
        stage = get_current_stage()
        success, nurec, spg, problems = setup_for_rendering(stage)
        carb.log_warn(f"[nurec] teleop render setup: nurec={nurec} spg={spg} success={success} (stage={scene_usd_str})")
        if not success:
            post_notification("NuRec scene cannot render. " + " ".join(problems), status=NotificationStatus.WARNING)
            self._enable_build_button()
            return False

        await self._set_build_progress(0.72, "Building the robot and scenario...")
        try:
            self.session.build(
                robot_type,
                scenario_type,
                occupancy_map,
                scene_usd=scene_usd_str,
                cached_stage_path=cached_stage_path,
                recordings_dir=self._recordings_dir,
                add_ground_plane=True,
                build_chase_camera=True,
            )
            if ViewportManager.get_viewport_api() is not None and self.session.chase_camera_path is not None:
                # For an SPG scene, render the chase view through the export's authored PPISP graph;
                # otherwise point the viewport straight at the chase camera.
                if not (spg and route_chase_through_ppisp(stage, self.session.chase_camera_path)):
                    ViewportManager.set_camera(self.session.chase_camera_path)
        except Exception as e:
            carb.log_error(f"MobilityGen: failed to set up scenario — {e}")
            post_notification(f"Failed to build the robot and scenario: {e}", status=NotificationStatus.WARNING)
            self._enable_build_button()
            return False

        self.draw_visualization_image()

        await self._set_build_progress(0.90, "Starting the simulation...")
        try:
            app_utils.play()
            await app_utils.update_app_async()
            self.session.initialize()
        except Exception as e:
            carb.log_error(f"MobilityGen: failed to start simulation — {e}")
            app_utils.stop()
            self._enable_build_button()
            return False

        self._deregister_physics_callback()
        self._physics_callback_id = SimulationManager.register_callback(
            self.on_physics, event=SimulationEvent.PHYSICS_POST_STEP
        )

        self._rebuild_record_tab()
        self._refresh_recording_controls()
        self.reset()
        return True

    async def _cache_stage(self, scene_usd_str: str) -> str:
        """Copy the input scene into a temporary folder and open it from there.

        The scene and the files it needs are copied first (see
        :func:`collect_input`), then the stage is opened from the copy.

        Args:
            scene_usd_str: Path to the input scene USD file.

        Returns:
            Path to the copied stage.
        """
        tmp_dir = tempfile.mkdtemp()
        try:
            cached_path = await collect_input(scene_usd_str, tmp_dir)
            await open_stage_async(cached_path)
        except Exception:
            shutil.rmtree(tmp_dir, ignore_errors=True)
            raise

        self._cached_stage_paths.add(os.path.normcase(os.path.normpath(cached_path)))
        return cached_path
