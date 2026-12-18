# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Workflow shell of the System Identification window.

Owns the five steps (Robot, Parameters, Motion Data, Solve, Results), which of the first three
are validated, the loaded recording, and the solve. The pages draw themselves; this module
builds the frame around them and carries state from one step to the next.
"""

from __future__ import annotations

import asyncio
import math
import tempfile
import time
from collections.abc import Callable
from dataclasses import dataclass, replace
from pathlib import Path

import carb
import numpy as np
import omni.kit.actions.core
import omni.kit.app
import omni.timeline
import omni.ui as ui
import omni.usd
from isaacsim.gui.components.style import get_style as get_isaac_style
from isaacsim.robot_setup.sysid.calibration.telemetry_quality import build_telemetry_quality_report
from isaacsim.robot_setup.sysid.host.preset_loader import (
    list_builtin_parameter_presets,
    load_builtin_parameter_preset,
)
from isaacsim.robot_setup.sysid.host.recipes import recipe_parameter_type_values
from isaacsim.robot_setup.sysid.host.training_logs import (
    attach_companion_training_details,
    phase_chunks_from_metadata,
)
from isaacsim.robot_setup.sysid.ingest import load_trajectory
from isaacsim.robot_setup.sysid.ingest.trajectory_segments import resolve_chunk_specs
from isaacsim.robot_setup.sysid.run_spec import SysIdRunSpec
from isaacsim.robot_setup.sysid.usd.articulation_utils import (
    collect_robot_link_and_joint_paths,
    discover_robot_prim_paths,
)
from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
from pxr import UsdPhysics

from .backend_adapter import (
    EFFORT_CLAMP_OPTIONS,
    ENGINE_OPTIONS,
    FEATHERSTONE_SUBSTEPS_MAXIMUM,
    FEATHERSTONE_SUBSTEPS_MINIMUM,
    FEEDFORWARD_OPTIONS,
    MAX_ITERATIONS_MAXIMUM,
    MAX_ITERATIONS_MINIMUM,
    MAX_ROLLOUT_STEPS_MAXIMUM,
    MAX_ROLLOUT_STEPS_MINIMUM,
    OPTIMIZER_OPTIONS,
    SAMPLING_MODE_OPTIONS,
    SOLVER_SETTING_LIMITS,
    SysIdBackendAdapter,
    feedforward_label_for_value,
)
from .check_suggestions import (
    SUGGESTION_KIND_COMMAND_ALIGNMENT,
    SUGGESTION_KIND_FEEDFORWARD,
    CheckSuggestion,
)
from .design_tokens import (
    BG_APP,
    BG_DISABLED,
    BG_FIELD,
    BG_FOOTER,
    BUTTON_STYLE,
    CONTROL_HEIGHT,
    DESIGN,
    FOOTER_BORDER,
    HELPER_TEXT_STYLE,
    PAGE_INSET,
    SPACE_INLINE,
    SPACE_LG,
    SPACE_XS,
    TEXT_ERROR,
    TEXT_MUTED,
    TEXT_SECONDARY,
    TEXT_SUCCESS,
    font_for_weight,
)
from .motion_data_page import (
    ChunkSelection,
    MotionDataPage,
    MotionDataState,
    TelemetrySource,
    motion_data_validation_results,
    release_shared_samples,
    segment_span,
)
from .parameter_state import ElementKind
from .parameters_page import ParametersPage
from .results_page import ResultsOutcome, ResultsPage, ResultsPageState
from .results_validation import build_validation_segments
from .settings import CarbOptimizerSettingsStore
from .solve_page import SolveController, SolvePage, SolveStatus
from .solve_readiness import (
    FindingKind,
    ReadinessFinding,
    ReadinessPanel,
    ReadinessReport,
    WorkflowStep,
    findings_for_solve,
)
from .solve_runner import (
    SolveRunner,
    StagesAbandonedError,
    default_report_path,
    default_run_spec_path,
    export_run_spec,
    readiness_stages,
    requires_playing_timeline,
    results_state,
    run_stages,
)
from .telemetry_preview import clear_gt_preview, preview_gt_link_positions
from .ui_components import (
    CheckProperty,
    ComboProperty,
    FloatProperty,
    IntProperty,
    RadioGroup,
    RadioProperty,
    StepTab,
    StringProperty,
    section_header,
    semantic_gap,
    styled_label,
)

_ICON_DIR = Path(__file__).resolve().parents[4] / "data" / "icons"
_SAMPLE_MOTION_DIR = Path(__file__).resolve().parents[4] / "data" / "sample_motion_data"
_COMPLETED_CHECKMARK_PATH = _ICON_DIR / "Completed Checkmark.svg"
_FAILED_CHECKMARK_PATH = _ICON_DIR / "Failed.svg"
_VALIDATION_MINIMUM_ROWS = 3
_VALIDATION_RESIZE_HANDLE_HEIGHT = 6
_FOOTER_VERTICAL_INSET = 16
_FOOTER_HEIGHT = CONTROL_HEIGHT + _FOOTER_VERTICAL_INSET * 2
# Fastest rate at which timeline playback re-poses the viewport preview.
_MOTION_PREVIEW_INTERVAL = 1.0 / 30.0
_VALIDATION_CONTENT_OPTICAL_OFFSET = 3
_STEPS = (
    ("1. Robot", "workflowRobot.svg"),
    ("2. Parameters", "workflowParameters.svg"),
    ("3. Motion Data", "workflowMotionData.svg"),
    ("4. Solve", "workflowSolve.svg"),
    ("5. Results", "workflowResults.svg"),
)
# Row a setup step's validation report shows when the backend has no blocker for that step.
_BACKEND_PASS_ROWS = {
    WorkflowStep.ROBOT: ("Solver support", "The solver supports the robot and simulation settings."),
    WorkflowStep.PARAMETERS: (
        "Parameter compatibility",
        "The simulation engine and controller support every included parameter.",
    ),
    WorkflowStep.MOTION_DATA: (
        "Data and identifiability",
        "The included parameters can be identified from the training segments.",
    ),
}
# Shown until the validation reaches its first backend stage, which is then named instead.
_VALIDATING_MESSAGE = "Validating the setup..."
# Frames a rebuilt page is given to lay out before its scroll position is left where it is.
_SCROLL_RESTORE_FRAMES = 10
_SOLVE_STEP = int(WorkflowStep.SOLVE)
_RESULTS_STEP = int(WorkflowStep.RESULTS)
# Quiet time after a setting edit on the Solve step before the setup is checked again.
_READINESS_DEBOUNCE_SECONDS = 0.5
# Quiet time after a Robot step edit that changes the picture before the preview is captured again.
_VIEWPORT_REFRESH_DEBOUNCE_SECONDS = 0.3
# Frames the "Starting solve" state is given to draw before the first stage of preparation blocks the UI thread.
_SOLVE_START_FRAMES = 3


def _stage_event_types(*names: str) -> frozenset[int]:
    """Return the values of the named stage events that this Kit version defines."""
    return frozenset(
        int(getattr(omni.usd.StageEventType, name)) for name in names if hasattr(omni.usd.StageEventType, name)
    )


# Kit reports File > Save As as SAVING, CLOSING, CLOSED, OPENING, OPENED, SAVED: it opens the file it
# wrote. A stage that closes or opens outside a save is a different stage.
_STAGE_REPLACED_EVENTS = _stage_event_types("OPENED", "CLOSING")
_STAGE_OPENED_EVENTS = _stage_event_types("OPENED")
_STAGE_SAVE_STARTED_EVENTS = _stage_event_types("SAVING")
_STAGE_SAVE_ENDED_EVENTS = _stage_event_types("SAVED", "SAVE_FAILED")
_TELEMETRY_SOURCE_VALUES = {
    "csv": TelemetrySource.CSV,
    "ros2_bag": TelemetrySource.ROS2_BAG,
    "mcap": TelemetrySource.MCAP,
    "lerobot": TelemetrySource.LEROBOT,
}
_TELEMETRY_SOURCE_KEYS = {source: key for key, source in _TELEMETRY_SOURCE_VALUES.items()}


# Settings the Solve step lists for each optimizer: run-spec field, label, and tooltip.
_OPTIMIZER_SETTINGS: dict[str, tuple[tuple[str, str, str], ...]] = {
    "Levenberg-Marquardt": (
        ("damping_initial", "Initial Damping", "Starting damping factor (lambda); larger values take smaller steps."),
        ("epsilon", "Finite Difference Step", "Parameter perturbation used to estimate each Jacobian column."),
    ),
    "CMA-ES": (
        ("cma_sigma", "Initial Step Size", "Starting search spread (sigma) in the normalized parameter space."),
        (
            "cma_batch_size",
            "Batch Size",
            "Candidates evaluated per rollout batch; 0 evaluates the whole population together.",
        ),
        ("cma_seed", "Seed", "Random seed; the same seed reproduces the same candidate populations."),
    ),
    "Bayesian": (
        ("bo_initial_samples", "Initial Samples", "Random evaluations before the model guides the search."),
        ("bo_candidate_count", "Acquisition Candidates", "Query points scored before choosing rollout candidates."),
        ("bo_batch_size", "Batch Size", "Rollout candidates evaluated together when parallel clones are available."),
        ("bo_seed", "Seed", "Random seed; the same seed reproduces the same candidates."),
    ),
    "Gradient Descent (Adam)": (
        ("gd_learning_rate", "Learning Rate", "Adam learning rate on differentiable engines."),
        ("gd_num_restarts", "Restarts", "Random starting points optimized in parallel."),
        ("gd_seed", "Seed", "Random seed; the same seed reproduces the same restarts."),
    ),
}


# Steps that show the Robot Viewport, so the steps that can capture its preview.
_ROBOT_VIEWPORT_STEPS = (WorkflowStep.ROBOT, WorkflowStep.MOTION_DATA, WorkflowStep.SOLVE)

# Residual channel field, label, and tooltip, in the order the Results step lists the channels.
_RESIDUAL_WEIGHTS: tuple[tuple[str, str, str], ...] = (
    ("position_weight", "Position", "Weight of joint position error in the cost; 0 leaves it out."),
    ("velocity_weight", "Velocity", "Weight of joint velocity error in the cost; 0 leaves it out."),
    (
        "torque_weight",
        "Effort",
        "Weight of joint effort error in the cost; 0 leaves it out. The recording must carry effort.",
    ),
)


def _normalized_isaac_style() -> dict:
    """Return the shared Isaac style with Kit's native tooltip unchanged."""
    style = dict(get_isaac_style())
    for key in tuple(style):
        if "Tooltip" in key:
            style.pop(key, None)
    style["Tooltip"] = dict(ui.Style.get_instance().default["Tooltip"])
    return style


@dataclass(frozen=True)
class ValidationResult:
    """One page-level validation metric and its user-facing result."""

    key: str
    passed: bool
    label: str
    message: str


class UIBuilder:
    """Compose the clean shell and bind it to the backend adapter."""

    def __init__(self, spec: SysIdRunSpec | None = None) -> None:
        self.adapter = SysIdBackendAdapter(
            spec or self._fresh_run_spec(),
            defaults=self._fresh_run_spec(),
            on_changed=self._on_spec_changed,
        )
        # Read-only view of the values a control's state tile compares with and resets to.
        self._defaults = SysIdBackendAdapter(self.adapter.defaults)
        self._optimizer_settings = CarbOptimizerSettingsStore()
        if spec is None:
            # A fresh session starts from the optimizer the user last chose.
            try:
                self.adapter.set_optimizer_config(self._optimizer_settings.load())
            except Exception as error:  # noqa: BLE001
                carb.log_warn(f"SysID: could not load the saved optimizer settings: {error}")
        # A finished solve's results stay open until the next solve starts or the stage changes.
        self._results_available = False
        self._stage_changed_during_solve = False
        self._setup_changed_during_solve = False
        # Between SAVING and SAVED the stage that closes and opens is the one being saved under a new name.
        self._stage_save_in_progress = False
        self._save_as_reopening = False
        self._robot_before_save_as: tuple | None = None
        # Source of the recording the segments were made for; edits to them survive a reload of it.
        self._segments_source = self._motion_source_signature()
        self._motion_reload_after_solve = False
        self._paused_viewport_state: tuple[object, bool] | None = None
        self._updating_solve_settings = False
        self._controls: list[object] = []
        self._robot_path: StringProperty | None = None
        self._source_env_path: StringProperty | None = None
        self._env_paths_root: StringProperty | None = None
        self._device: RadioProperty | None = None
        self._cuda_capture: CheckProperty | None = None
        self._rebuild_fn: Callable[[], None] | None = None
        self._rebuild_task = None
        self._viewport_refresh_task = None
        self._robot_preview_path: Path | None = None
        self._robot_preview_slot = 0
        self._robot_preview_image: ui.Image | None = None
        self._preview_signature_shown = self._preview_signature()
        # Outcome of the last export, shown in the footer: the text and whether it is an error.
        self._footer_status: tuple[str, bool] = ("", False)
        self._footer_status_label: ui.Label | None = None
        self._stage_target_control: StringProperty | None = None
        self._stage_target_name = "Prim"
        self._validate_button: ui.Button | None = None
        self._next_button: ui.Button | None = None
        self._tab_collection: ui.RadioCollection | None = None
        self._workflow_preset_menu: ui.Menu | None = None
        self._workflow_preset: str | None = None
        self._page_scroller: ui.ScrollingFrame | None = None
        self._page_scroll_y = {step: 0.0 for step in range(len(_STEPS))}
        self._active_step = 0
        self._validated_steps: set[int] = set()
        self._validation_reports: dict[int, tuple[ValidationResult, ...]] = {}
        self._validation_report_heights: dict[int, int] = {}
        self._parameters_page = ParametersPage(
            self.adapter,
            request_rebuild=self._request_rebuild,
            trajectory=lambda: self._trajectory,
        )
        telemetry = self.adapter.spec.telemetry
        if not telemetry.source_path:
            # A restored session without a recording starts from the sample, as a new one does.
            self._use_sample_motion_data(telemetry)
        self._motion_data_state = MotionDataState(
            source_type=_TELEMETRY_SOURCE_VALUES.get(telemetry.source_type, TelemetrySource.CSV),
            source_path=telemetry.source_path,
            mapping_path=telemetry.mapping_path,
            manifest_path=telemetry.chunk_manifest_path,
            command_alignment_seconds=telemetry.command_alignment_seconds,
            loaded_start_time=telemetry.time_window.start,
            loaded_end_time=telemetry.time_window.end,
            chunk_selection=(
                ChunkSelection.EXPLICIT
                if telemetry.chunk_manifest_path or telemetry.chunks
                else ChunkSelection.AUTOMATIC
            ),
            train_fraction=telemetry.auto_split_train_fraction,
            minimum_chunk_seconds=telemetry.auto_split_min_chunk_seconds,
            segments=list(telemetry.chunks),
            selected_segments={0} if telemetry.chunks else set(),
        )
        self._motion_data_page = MotionDataPage(
            self._motion_data_state,
            rebuild=self._request_rebuild,
            on_changed=self._on_motion_data_changed,
            on_load=self._on_load_motion_data,
            robot_preview_path=lambda: (
                str(self._robot_preview_path) if self._robot_preview_path is not None else None
            ),
            on_match_viewport=self._match_robot_viewport,
            on_preview_time=self._preview_motion_at,
            defaults=self._default_motion_data_source(),
        )
        self._motion_preview_active = False
        self._motion_preview_time = 0.0
        self._motion_preview_warning = ""
        self._trajectory = None
        self._trimmed_trajectory: tuple[object, tuple[float, float], object] | None = None
        self._motion_load_task = None
        self._motion_reload_requested = False
        self._readiness_task = None
        self._readiness_due = 0.0
        # Counts the changes to what a readiness check reads, so a check that draws between its
        # stages can tell that its findings would describe a setup that is gone.
        self._setup_revision = 0
        self._validation_task = None
        self._validating_step: int | None = None
        # Stage of the backend check the running validation is about to run, once it has reached one.
        self._validating_stage = ""
        self._validation_pending_label: ui.Label | None = None
        self._scroll_to_restore: float | None = None
        self._scroll_restore_task = None
        self._readiness = ReadinessPanel(
            on_check=self._schedule_readiness_check,
            on_apply_suggestion=self._apply_check_suggestion,
        )
        self._solve_controller = SolveController(
            on_start=self._start_solve,
            on_cancel=self._cancel_solve,
            on_view_results=lambda: self._activate_step(_RESULTS_STEP),
        )
        self._solve_page = SolvePage(
            self._solve_controller,
            build_settings=self._build_solve_settings,
            build_viewport=self._build_robot_viewport,
            build_solver_settings=self._build_solver_settings,
            readiness=self._readiness,
        )
        self._solve_runner = SolveRunner()
        self._solve_task: asyncio.Future | None = None
        self._results_page = self._make_results_page(ResultsPageState())
        self._stage_picker = None
        self._stage_event_sub = (
            omni.usd.get_context()
            .get_stage_event_stream()
            .create_subscription_to_pop(
                self._on_stage_event,
                name="sysid_ui_robot_synoptic",
            )
        )

    @staticmethod
    def _fresh_run_spec() -> SysIdRunSpec:
        """Return the run specification a new session starts from, which is also what controls reset to."""
        spec = SysIdRunSpec()
        # The window opens on Render Preview.
        spec.simulation.offline_stepping = False
        UIBuilder._use_sample_motion_data(spec.telemetry)
        return spec

    @staticmethod
    def _use_sample_motion_data(telemetry: object) -> None:
        """Point a run specification's telemetry at the bundled sample recording, when it is installed."""
        if (_SAMPLE_MOTION_DIR / "telemetry.csv").is_file():
            telemetry.source_path = str(_SAMPLE_MOTION_DIR / "telemetry.csv")
            telemetry.chunk_manifest_path = str(_SAMPLE_MOTION_DIR)

    def _default_motion_data_source(self) -> MotionDataState:
        """Return the source the Motion Data controls reset to: the one a new session starts from."""
        telemetry = self._defaults.spec.telemetry
        return MotionDataState(
            source_type=_TELEMETRY_SOURCE_VALUES.get(telemetry.source_type, TelemetrySource.CSV),
            source_path=telemetry.source_path,
            mapping_path=telemetry.mapping_path,
            manifest_path=telemetry.chunk_manifest_path,
        )

    def set_rebuild_fn(self, rebuild_fn: Callable[[], None]) -> None:
        """Set the callback that rebuilds the window contents.

        Args:
            rebuild_fn: Called with no arguments, one frame after a rebuild is requested.
        """
        self._rebuild_fn = rebuild_fn

    def parameter_edits(self) -> dict:
        """Return the Parameters step's edits for :meth:`restore_progress`."""
        return self._parameters_page.state.to_dict()

    def restore_progress(self, active_step: int, parameter_edits: object = None) -> None:
        """Restore a previously reached step without bypassing validation gates.

        The run specification does not hold the Parameters step's edits. Without them that step
        opens on its defaults, so it and the steps after it have to be validated again.

        The restored steps unlock the steps after them, but their validation reports are not
        restored. A restored step is validated again when it is shown, and is shown as validated
        only once that report exists.

        Args:
            active_step: Step that was open.
            parameter_edits: Edits from :meth:`parameter_edits`, when they were saved.
        """
        bounded_step = min(max(int(active_step), 0), len(_STEPS) - 1)
        if not self._parameters_page.state.restore(parameter_edits):
            bounded_step = min(bounded_step, WorkflowStep.PARAMETERS)
        self._validated_steps.update(range(min(bounded_step, 3)))
        self._active_step = bounded_step

    def build_ui(self) -> None:
        """Build the window contents for the active workflow step.

        Detects an unambiguous robot on the stage, moves the active step back when its prerequisites no
        longer hold, and then builds the header, the step tabs, the page of the active step, and the
        footer. Call inside the frame that hosts the window contents.
        """
        self._auto_detect_robot_path()
        self._enforce_workflow_prerequisites()
        self._validate_step_without_report()
        self._controls.clear()
        self._robot_preview_image = None
        self._footer_status_label = None
        if self._active_step != 1:
            self._parameters_page.cleanup()
        with ui.ZStack(style=_normalized_isaac_style()):
            ui.Rectangle(style={"background_color": BG_APP})
            with ui.VStack(spacing=0):
                self._build_global_header()
                self._build_tabs()
                self._page_scroller = ui.ScrollingFrame(
                    scroll_y=self._page_scroll_y[self._active_step],
                    scroll_y_changed_fn=lambda value, step=self._active_step: self._page_scroll_y.__setitem__(
                        step, float(value)
                    ),
                    horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF,
                    vertical_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED,
                    style={
                        "ScrollingFrame": {"background_color": BG_APP},
                        "Tooltip": dict(ui.Style.get_instance().default["Tooltip"]),
                    },
                )
                with self._page_scroller:
                    with ui.VStack(spacing=0):
                        with ui.HStack(spacing=0):
                            ui.Spacer(width=PAGE_INSET)
                            with ui.VStack(spacing=0):
                                semantic_gap("tabs_to_page_heading")
                                if self._active_step == 0:
                                    self._build_robot_source()
                                    semantic_gap("viewport_to_following_section")
                                    self._build_engine_settings()
                                elif self._active_step == 1:
                                    self._parameters_page.build()
                                elif self._active_step == 2:
                                    self._motion_data_page.build()
                                elif self._active_step == _SOLVE_STEP:
                                    self._ensure_readiness_checked()
                                    self._solve_page.build()
                                else:
                                    self._results_page.build()
                                if self._active_step < 3:
                                    semantic_gap("section_to_section")
                                    self._build_validation_report()
                            ui.Spacer(width=PAGE_INSET)
                ui.Spacer(height=_FOOTER_HEIGHT)
            # Keep the action row in its own window-width layer. Wide content
            # above can overflow when the floating window narrows, but it must
            # never push the primary action beyond the visible right edge.
            with ui.VStack(spacing=0):
                ui.Spacer(height=ui.Fraction(1))
                self._build_footer()
        self._refresh_next_state()
        if self._scroll_to_restore is not None:
            if self._scroll_restore_task is not None:
                self._scroll_restore_task.cancel()
            self._scroll_restore_task = asyncio.ensure_future(self._restore_scroll(self._scroll_to_restore))
            if self._validating_step is None:
                self._scroll_to_restore = None
        # A window that opens on Motion Data or Solve has no preview yet; the Robot step is not visited first.
        if (
            self._active_step in _ROBOT_VIEWPORT_STEPS
            and self._robot_preview_path is None
            and self._viewport_refresh_task is None
            and self._robot_is_valid()
        ):
            self._schedule_viewport_refresh()

    async def _restore_scroll(self, scroll_y: float) -> None:
        """Put a rebuilt page back where it was scrolled, once its content has a height."""
        app = omni.kit.app.get_app()
        try:
            # The rebuilt content takes a few frames to lay out; until then it cannot scroll that far.
            for _ in range(_SCROLL_RESTORE_FRAMES):
                await app.next_update_async()
                scroller = self._page_scroller
                if scroller is None:
                    return
                scroller.scroll_y = min(scroll_y, scroller.scroll_y_max)
                if scroller.scroll_y_max >= scroll_y:
                    return
        finally:
            self._scroll_restore_task = None

    def cleanup(self) -> None:
        """Release the widgets, cancel pending tasks and a running solve, and drop the stage subscription.

        Also restores viewport rendering paused for a solve and removes the recording preview.
        """
        self._parameters_page.cleanup()
        self._motion_data_page.cleanup()
        self._solve_page.destroy()
        self._controls.clear()
        self._robot_path = None
        self._source_env_path = None
        self._env_paths_root = None
        self._device = None
        self._cuda_capture = None
        self._validate_button = None
        self._next_button = None
        self._robot_preview_image = None
        self._footer_status_label = None
        self._tab_collection = None
        self._workflow_preset_menu = None
        self._stage_picker = None
        self._stage_target_control = None
        if self._rebuild_task is not None:
            self._rebuild_task.cancel()
            self._rebuild_task = None
        if self._viewport_refresh_task is not None:
            self._viewport_refresh_task.cancel()
            self._viewport_refresh_task = None
        if self._motion_load_task is not None:
            self._motion_load_task.cancel()
            self._motion_load_task = None
        if self._readiness_task is not None:
            self._readiness_task.cancel()
            self._readiness_task = None
        if self._validation_task is not None:
            self._validation_task.cancel()
            self._validation_task = None
        if self._scroll_restore_task is not None:
            self._scroll_restore_task.cancel()
            self._scroll_restore_task = None
        if self._solve_task is not None:
            self._solve_runner.cancel()
            self._solve_task.cancel()
            self._solve_task = None
        self._restore_viewport_rendering()
        self._clear_motion_preview()
        self._stage_event_sub = None
        self._rebuild_fn = None

    def _build_global_header(self) -> None:
        """Build the window title row with the options button that opens the workflow preset menu."""
        title_row_height = 30
        header_height = DESIGN.window_top_to_title + title_row_height + DESIGN.title_to_tabs
        with ui.VStack(height=header_height, spacing=0):
            semantic_gap("window_top_to_title")
            with ui.HStack(height=title_row_height, spacing=SPACE_XS):
                ui.Spacer(width=PAGE_INSET)
                styled_label(
                    "System Identification",
                    "Window Title",
                    width=0,
                    height=title_row_height,
                    alignment=ui.Alignment.LEFT_CENTER,
                    style={
                        "color": TEXT_SECONDARY,
                        "font_size": DESIGN.app_title_size,
                        "font": font_for_weight(DESIGN.app_title_weight),
                    },
                )
                ui.Spacer(width=ui.Fraction(1))
                with ui.VStack(width=24, height=title_row_height, spacing=0):
                    ui.Spacer(height=ui.Fraction(1))
                    ui.Image(
                        str(_ICON_DIR / "moreOptions.svg"),
                        width=24,
                        height=24,
                        tooltip="Options",
                        mouse_pressed_fn=lambda _x, _y, button, _modifier: self._open_workflow_preset_menu(button),
                    )
                    ui.Spacer(height=ui.Fraction(1))
                ui.Spacer(width=PAGE_INSET)
            semantic_gap("title_to_tabs")

    def _build_tabs(self) -> None:
        """Build the step tabs; a tab is enabled only when its step is unlocked."""
        with ui.HStack(height=68, spacing=0):
            ui.Spacer(width=PAGE_INSET)
            self._tab_collection = ui.RadioCollection()
            for index, (label, icon_name) in enumerate(_STEPS):
                with ui.VStack(width=ui.Fraction(1), height=68, spacing=0):
                    ui.Spacer(height=ui.Fraction(1))
                    StepTab(
                        label,
                        icon_path=str(_ICON_DIR / icon_name),
                        selected=index == self._active_step,
                        enabled=self._step_is_unlocked(index),
                        width=ui.Fraction(1),
                        collection=self._tab_collection,
                        value=index,
                    )
                    ui.Spacer(height=ui.Fraction(1))
            ui.Spacer(width=PAGE_INSET)
        self._tab_collection.model.set_value(self._active_step)
        self._tab_collection.model.add_value_changed_fn(lambda model: self._on_tab_clicked(int(model.as_int)))

    def _build_robot_source(self) -> None:
        """Build the Robot step's robot path, viewport mode, and engine controls beside the Robot Viewport."""
        default_simulation = self._defaults.spec.simulation
        with ui.HStack(height=365, spacing=DESIGN.section_column_gap):
            with ui.HStack(width=ui.Fraction(1), spacing=0):
                with ui.HStack(spacing=0):
                    with ui.VStack(spacing=0):
                        section_header("Robot Source", large=True, divider=False)
                        semantic_gap("section_heading_to_child")
                        self._robot_path = StringProperty(
                            "Robot Prim Path",
                            self.adapter.spec.simulation.robot_prim_path,
                            tooltip="USD path to the robot articulation.",
                            on_changed=self._set_robot_prim_path,
                            # An incomplete path is not judged while it is typed, so judge it here.
                            on_end_edit=self._set_robot_prim_path,
                            on_pick=lambda: self._open_stage_picker(self._robot_path, "Robot"),
                            default=self._default_robot_path(),
                        )
                        self._controls.append(self._robot_path)
                        semantic_gap("section_to_section")
                        section_header("Simulation", large=True, divider=False)
                        semantic_gap("section_heading_to_child")
                        section_header("Processing")
                        semantic_gap("subsection_heading_to_content")
                        self._controls.append(
                            RadioProperty(
                                "Viewport Mode",
                                ("Render Preview (Slower)", "Disable Preview Rendering (Faster)"),
                                (1 if self.adapter.spec.simulation.offline_stepping else 0),
                                tooltip="Skip full rendering during optimization or retain live updates.",
                                on_changed=lambda index: self.adapter.set_offline_stepping(index == 1),
                                default_index=1 if default_simulation.offline_stepping else 0,
                            )
                        )
                        semantic_gap("subsection_to_subsection")
                        section_header("Engine Selection")
                        semantic_gap("subsection_heading_to_content")
                        engine_index = ENGINE_OPTIONS.index(self.adapter.engine_label())
                        self._controls.append(
                            ComboProperty(
                                "Simulation Engine",
                                ENGINE_OPTIONS,
                                engine_index,
                                tooltip="Physics runtime used for rollout simulation.",
                                on_changed=self._on_engine_changed,
                                identifier="sysid_ui_engine",
                                default_index=ENGINE_OPTIONS.index(self._defaults.engine_label()),
                            )
                        )
                        ui.Spacer(height=ui.Fraction(1))
                        ui.Spacer(height=8)
            with ui.HStack(width=ui.Fraction(1), spacing=0):
                with ui.VStack(spacing=0):
                    self._build_robot_viewport()

    def _build_robot_viewport(self) -> None:
        """Build the shared robot preview used by Robot and Solve."""
        section_header("Robot Viewport", large=True, divider=False)
        semantic_gap("section_heading_to_child")
        with ui.ZStack(height=327):
            ui.Rectangle(style={"background_color": 0xFF1A1A1A, "border_radius": 3})
            if self._robot_preview_path is not None:
                # A new capture replaces the picture in this widget; the window is not rebuilt for it.
                self._robot_preview_image = ui.Image(
                    str(self._robot_preview_path),
                    fill_policy=ui.FillPolicy.PRESERVE_ASPECT_FIT,
                )
            else:
                styled_label(
                    "Loading robot viewport...",
                    HELPER_TEXT_STYLE,
                    alignment=ui.Alignment.CENTER,
                    style={"color": TEXT_SECONDARY},
                )
            with ui.VStack(spacing=0):
                ui.Spacer(height=8)
                with ui.HStack(height=22, spacing=8):
                    ui.Spacer(width=8)
                    ui.Button(
                        "Match Viewport",
                        width=125,
                        height=22,
                        tooltip="Use the active viewport camera angle.",
                        clicked_fn=self._match_robot_viewport,
                    )
                    ui.Spacer(width=ui.Fraction(1))
                ui.Spacer(height=ui.Fraction(1))

    def _build_engine_settings(self) -> None:
        """Build the Robot step's settings section for the selected simulation engine."""
        default_simulation = self._defaults.spec.simulation
        is_physx = self.adapter.engine_label() == ENGINE_OPTIONS[0]
        is_featherstone = self.adapter.engine_label() == ENGINE_OPTIONS[2]
        settings_height = 400 if is_physx else (340 if is_featherstone else 280)
        with ui.HStack(height=settings_height, spacing=0):
            with ui.HStack(spacing=0):
                with ui.VStack(spacing=0):
                    section_header(
                        f"{self.adapter.engine_label()} Settings",
                        large=True,
                        divider=False,
                    )
                    semantic_gap("section_heading_to_child")
                    section_header("Controller")
                    semantic_gap("subsection_heading_to_content")
                    if is_physx:
                        self._controls.append(
                            RadioProperty(
                                "Control Method",
                                (
                                    "Existing Robot Drives",
                                    "Explicit Newton Proportional-Derivative (PD) Actuators",
                                ),
                                (1 if self.adapter.spec.simulation.actuator_runtime == "newton_explicit" else 0),
                                tooltip=(
                                    "Use the drives authored on the robot, or use Newton to "
                                    "calculate and apply proportional–derivative effort explicitly."
                                ),
                                on_changed=lambda index: self.adapter.set_explicit_joint_control(index == 1),
                                default_index=1 if default_simulation.actuator_runtime == "newton_explicit" else 0,
                            )
                        )
                        semantic_gap("subsection_to_subsection")
                        section_header("Execution")
                        semantic_gap("subsection_heading_to_content")
                        test_execution_index = 0 if self.adapter.spec.simulation.parallel_clones else 1
                        self._controls.append(
                            RadioProperty(
                                "Test Execution",
                                ("Simultaneously", "One at a Time"),
                                test_execution_index,
                                tooltip=("Run candidate environments in parallel or sequentially."),
                                on_changed=lambda index: self.adapter.set_parallel_rollouts(index == 0),
                                default_index=0 if default_simulation.parallel_clones else 1,
                            )
                        )
                        semantic_gap("subsection_to_subsection")
                        section_header("Environment")
                        semantic_gap("subsection_heading_to_content")
                        self._source_env_path = StringProperty(
                            "Source",
                            self.adapter.spec.simulation.source_env_path,
                            tooltip="Environment prim cloned for parallel System Identification.",
                            on_changed=self.adapter.set_source_env_path,
                            on_pick=lambda: self._open_stage_picker(self._source_env_path, "Source Environment"),
                            # Selecting a robot makes it the source environment, so that is what Source resets to.
                            default=self.adapter.spec.simulation.robot_prim_path,
                        )
                        self._controls.append(self._source_env_path)
                        semantic_gap("control_to_control")
                        self._env_paths_root = StringProperty(
                            "Clone Path Prefix",
                            self.adapter.spec.simulation.env_paths_root,
                            tooltip=(
                                "Path prefix used to generate clone names such as env_0 and env_1. "
                                "The prefix itself is not expected to be a stage prim."
                            ),
                            on_changed=self.adapter.set_env_paths_root,
                            default=default_simulation.env_paths_root,
                        )
                        self._controls.append(self._env_paths_root)
                        semantic_gap("subsection_to_subsection")
                        section_header("Cloning")
                        semantic_gap("subsection_heading_to_content")
                        with ui.HStack(
                            height=66 + DESIGN.group_label_to_options,
                            spacing=SPACE_LG,
                        ):
                            clone_placement = RadioGroup(
                                "Placement",
                                ("At the Same Position", "Grid Spacing"),
                                0 if self.adapter.spec.simulation.co_locate_clones else 1,
                                tooltip="Overlap clones or arrange them on a visible grid.",
                                width=ui.Fraction(1),
                                on_changed=lambda index: self.adapter.set_clone_layout(co_located=index == 0),
                                detail_index=1,
                                detail_default=self.adapter.spec.simulation.clone_spacing,
                                detail_unit="m",
                                on_detail_changed=lambda value: self.adapter.set_clone_layout(
                                    co_located=False,
                                    spacing=value,
                                ),
                                default_index=0 if default_simulation.co_locate_clones else 1,
                            )
                            clone_method = RadioGroup(
                                "Creation Method",
                                ("Standard USD", "Fabric"),
                                1 if self.adapter.spec.simulation.fabric_clones else 0,
                                tooltip="Choose standard USD or Fabric clone authoring.",
                                width=ui.Fraction(1),
                                on_changed=lambda index: self.adapter.set_fabric_clones(index == 1),
                                default_index=1 if default_simulation.fabric_clones else 0,
                            )
                        self._controls.extend((clone_placement, clone_method))
                    else:
                        if not is_featherstone:
                            controller_index = (
                                1 if self.adapter.spec.simulation.newton.controller.lower() == "pid" else 0
                            )
                            controller_values = (
                                "Proportional-Derivative (PD)",
                                "Proportional-Integral-Derivative (PID)",
                            )
                            self._controls.append(
                                RadioProperty(
                                    "Control Algorithm",
                                    controller_values,
                                    controller_index,
                                    tooltip=(
                                        "PD reacts to position and velocity error. PID also "
                                        "accumulates persistent error over time."
                                    ),
                                    on_changed=lambda index: self.adapter.set_controller(("PD", "PID")[index]),
                                    default_index=1 if default_simulation.newton.controller.lower() == "pid" else 0,
                                )
                            )
                            semantic_gap("control_to_control")
                        feedforward_index = FEEDFORWARD_OPTIONS.index(self.adapter.feedforward_label())
                        self._controls.append(
                            ComboProperty(
                                "Feedforward",
                                FEEDFORWARD_OPTIONS,
                                feedforward_index,
                                tooltip=("Nominal-model feedforward applied during Newton rollouts."),
                                on_changed=self.adapter.set_feedforward_label,
                                default_index=FEEDFORWARD_OPTIONS.index(self._defaults.feedforward_label()),
                            )
                        )
                        semantic_gap("control_to_control")
                        if is_featherstone:
                            self._controls.append(
                                CheckProperty(
                                    "Maximum Effort Clamp",
                                    self.adapter.effort_clamp_label() == "Max Effort",
                                    tooltip=(
                                        "Limit applied effort to the robot's authored maximum. "
                                        "Clear to run without effort clamping."
                                    ),
                                    on_changed=lambda enabled: self.adapter.set_effort_clamp_label(
                                        "Max Effort" if enabled else "None"
                                    ),
                                    default=self._defaults.effort_clamp_label() == "Max Effort",
                                )
                            )
                        else:
                            effort_index = EFFORT_CLAMP_OPTIONS.index(self.adapter.effort_clamp_label())
                            self._controls.append(
                                ComboProperty(
                                    "Effort Clamp",
                                    EFFORT_CLAMP_OPTIONS,
                                    effort_index,
                                    tooltip="Actuator effort-limiting policy for Newton rollouts.",
                                    on_changed=self.adapter.set_effort_clamp_label,
                                    default_index=EFFORT_CLAMP_OPTIONS.index(self._defaults.effort_clamp_label()),
                                )
                            )
                        semantic_gap("subsection_to_subsection")
                        section_header("Compute")
                        semantic_gap("subsection_heading_to_content")
                        device_index = 1 if self.adapter.spec.simulation.newton.device.lower() == "cuda" else 0
                        self._device = RadioProperty(
                            "Device",
                            ("CPU", "GPU"),
                            device_index,
                            tooltip="Compute device used by Newton rollouts.",
                            on_changed=self._on_device_changed,
                            default_index=1 if default_simulation.newton.device.lower() == "cuda" else 0,
                        )
                        self._controls.append(self._device)
                        semantic_gap("control_to_control")
                        self._cuda_capture = CheckProperty(
                            "CUDA Graph Capture",
                            self.adapter.spec.simulation.newton.cuda_graph_capture,
                            tooltip=(
                                "Capture compatible CUDA rollout work for faster replay. " "Available only on GPU."
                            ),
                            on_changed=self.adapter.set_cuda_graph_capture,
                            nested=True,
                            default=default_simulation.newton.cuda_graph_capture,
                        )
                        self._controls.append(self._cuda_capture)
                        self._refresh_cuda_state()
                        if is_featherstone:
                            semantic_gap("control_to_control")
                            self._controls.append(
                                IntProperty(
                                    "Featherstone Substeps",
                                    self.adapter.spec.simulation.newton.featherstone_substeps,
                                    minimum=FEATHERSTONE_SUBSTEPS_MINIMUM,
                                    maximum=FEATHERSTONE_SUBSTEPS_MAXIMUM,
                                    tooltip="Symplectic-Euler substeps per command sample.",
                                    on_changed=self.adapter.set_featherstone_substeps,
                                    default=default_simulation.newton.featherstone_substeps,
                                )
                            )

    def _build_footer(self) -> None:
        """Build the footer row with the Back button, the status line, and the Next button."""
        with ui.ZStack(height=_FOOTER_HEIGHT):
            ui.Rectangle(style={"background_color": BG_FOOTER})
            with ui.VStack(height=_FOOTER_HEIGHT, spacing=0):
                ui.Line(height=1, style={"color": FOOTER_BORDER})
                ui.Spacer()
            with ui.VStack(height=_FOOTER_HEIGHT, spacing=0):
                ui.Spacer(height=_FOOTER_VERTICAL_INSET)
                with ui.HStack(height=CONTROL_HEIGHT, spacing=0):
                    ui.Spacer(width=PAGE_INSET)
                    ui.Button(
                        "Back",
                        width=85,
                        height=CONTROL_HEIGHT,
                        visible=self._active_step > 0,
                        clicked_fn=self._on_back_clicked,
                        style=BUTTON_STYLE,
                    )
                    ui.Spacer(width=SPACE_INLINE)
                    # Empty until an export reports where it wrote, so the footer looks as designed.
                    message, is_error = self._footer_status
                    self._footer_status_label = ui.Label(
                        message,
                        width=ui.Fraction(1),
                        height=CONTROL_HEIGHT,
                        alignment=ui.Alignment.LEFT_CENTER,
                        elided_text=True,
                        tooltip=message,
                        style=self._footer_status_style(is_error),
                    )
                    ui.Spacer(width=SPACE_INLINE)
                    self._next_button = ui.Button(
                        "Next",
                        width=85,
                        height=CONTROL_HEIGHT,
                        visible=self._active_step < len(_STEPS) - 1,
                        enabled=(self._step_shows_validated(self._active_step) if self._active_step < 3 else False),
                        clicked_fn=self._on_next_clicked,
                        style=BUTTON_STYLE,
                    )
                    ui.Spacer(width=PAGE_INSET)
                ui.Spacer(height=_FOOTER_VERTICAL_INSET)

    @staticmethod
    def _footer_status_style(is_error: bool) -> dict:
        """Return the text style of the footer status line for a result or an error."""
        return {
            "color": TEXT_ERROR if is_error else TEXT_SECONDARY,
            "font_size": DESIGN.body_size,
            "font": font_for_weight(DESIGN.body_weight),
        }

    def _set_footer_status(self, message: str, *, is_error: bool = False) -> None:
        """Show the outcome of an action in the footer; an empty message clears it."""
        self._footer_status = (message, is_error)
        label = self._footer_status_label
        if label is not None:
            label.text = message
            label.set_tooltip(message)
            label.style = self._footer_status_style(is_error)

    def _build_validated_button(self) -> None:
        """Build the non-interactive "Validated" badge shown in place of the Validate button."""
        self._validate_button = None
        with ui.ZStack(width=140, height=CONTROL_HEIGHT):
            ui.Rectangle(
                style={
                    "background_color": BG_DISABLED,
                    "border_radius": 2,
                }
            )
            with ui.HStack(height=CONTROL_HEIGHT, spacing=0):
                ui.Spacer(width=ui.Fraction(1))
                with ui.VStack(width=18, height=CONTROL_HEIGHT, spacing=0):
                    ui.Spacer(height=(CONTROL_HEIGHT - 18) // 2)
                    ui.Image(
                        str(_COMPLETED_CHECKMARK_PATH),
                        width=18,
                        height=18,
                        fill_policy=ui.FillPolicy.PRESERVE_ASPECT_FIT,
                        alignment=ui.Alignment.CENTER,
                    )
                    ui.Spacer(height=(CONTROL_HEIGHT - 18) // 2)
                ui.Spacer(width=12)
                ui.Label(
                    "Validated",
                    width=82,
                    height=CONTROL_HEIGHT,
                    alignment=ui.Alignment.LEFT_CENTER,
                    style={
                        "color": TEXT_SUCCESS,
                        "font_size": 18,
                        "font": font_for_weight("Medium"),
                    },
                )
                ui.Spacer(width=ui.Fraction(1))

    def _open_stage_picker(
        self,
        target_control: StringProperty | None,
        target_name: str,
    ) -> None:
        """Open a modal stage prim picker on the next frame and write the chosen path to a control.

        Args:
            target_control: Field that receives the selected prim path.
            target_name: Name shown for the kind of prim; "Robot" limits the choice to robot articulation roots.
        """
        stage = omni.usd.get_context().get_stage()
        if stage is None or target_control is None:
            carb.log_warn("SysID: open a USD stage before selecting a prim.")
            return
        from omni.kit.property.usd.relationship import RelationshipTargetPicker

        self._stage_target_control = target_control
        self._stage_target_name = target_name

        async def open_next_frame() -> None:
            """Create and show the picker after one application update."""
            await omni.kit.app.get_app().next_update_async()
            self._stage_picker = RelationshipTargetPicker(
                stage,
                [],
                (
                    (lambda prim: self._is_valid_robot_prim_path(str(prim.GetPath())))
                    if self._stage_target_name == "Robot"
                    else None
                ),
                {
                    "target_name": self._stage_target_name,
                    "target_plural_name": f"{self._stage_target_name}s",
                    "modal_window": True,
                },
            )
            self._stage_picker.show(1, on_targets_selected=self._on_stage_target_selected)

        asyncio.ensure_future(open_next_frame())

    def _on_stage_target_selected(self, selected_paths: list) -> None:
        """Write the first picked prim path to the target control; a robot pick must be a valid robot."""
        self._stage_picker = None
        if selected_paths and self._stage_target_control is not None:
            selected_path = str(selected_paths[0])
            if self._stage_target_name != "Robot" or self._is_valid_robot_prim_path(selected_path):
                self._stage_target_control.set_value(selected_path)
        self._stage_target_control = None

    def _set_robot_prim_path(self, path: str) -> None:
        """Store a valid robot path; warn about an invalid one and rebuild, unless it is still being typed."""
        if self._is_valid_robot_prim_path(path):
            self.adapter.set_robot_prim_path(path)
            return
        if self._robot_path is not None and self._robot_path.editing:
            # A path being typed is incomplete; it is judged when the edit ends.
            return
        carb.log_warn(f"SysID: {path!r} is not a valid robot articulation root.")
        self._request_rebuild()

    def _default_robot_path(self) -> str:
        """Return the robot the path field resets to.

        The default path when the stage has a robot there, else the stage's only robot. A stage
        with several robots has no default, so the selected robot is never shown as changed.
        """
        default = self._defaults.spec.simulation.robot_prim_path
        if self._is_valid_robot_prim_path(default):
            return default
        stage = omni.usd.get_context().get_stage()
        candidates = discover_robot_prim_paths(stage) if stage else []
        return candidates[0] if len(candidates) == 1 else self.adapter.spec.simulation.robot_prim_path

    @staticmethod
    def _is_valid_robot_prim_path(path: str) -> bool:
        """Return whether the path is one of the robot articulation roots found on the open stage."""
        stage = omni.usd.get_context().get_stage()
        return bool(stage and path and str(path) in discover_robot_prim_paths(stage))

    def _on_device_changed(self, index: int) -> None:
        """Select the CPU or, for index 1, the GPU as the compute device and update the CUDA option."""
        self.adapter.set_device(use_gpu=index == 1)
        self._refresh_cuda_state()

    def _on_engine_changed(self, label: str) -> None:
        """Store the selected simulation engine and rebuild the window for its settings."""
        self.adapter.set_engine_label(label)
        if self._rebuild_task is not None:
            self._rebuild_task.cancel()
        self._rebuild_task = asyncio.ensure_future(self._rebuild_after_frame())

    async def _rebuild_after_frame(self) -> None:
        """Call the rebuild callback after one application update."""
        await omni.kit.app.get_app().next_update_async()
        if self._rebuild_fn is not None:
            self._rebuild_fn()
        self._rebuild_task = None

    def _refresh_cuda_state(self) -> None:
        """Enable the CUDA Graph Capture option only while the GPU device is selected."""
        if self._device is not None and self._cuda_capture is not None:
            self._cuda_capture.set_enabled(self._device.index == 1)

    def _apply_workflow_preset(self, name: str | None) -> None:
        """Apply a built-in recipe's settings and parameter selection, or keep the current ones."""
        if name is None:
            self._workflow_preset = None
            return
        try:
            preset = load_builtin_parameter_preset(name)
            notes = self.adapter.apply_preset(preset)
            self._parameters_page.select_parameter_types(recipe_parameter_type_values(preset))
        except Exception as error:  # noqa: BLE001
            carb.log_warn(f"SysID: could not apply workflow preset {name!r}: {error}")
            return
        self._workflow_preset = name
        # A recipe changes the engine and the parameter selection, so every setup step is validated again.
        self._invalidate_validation_from(0)
        if not self._step_is_unlocked(self._active_step):
            # Leaving Motion Data this way also ends its viewport preview.
            self._activate_step(0)
        self._save_optimizer_settings()
        for note in notes:
            carb.log_info(f"SysID preset {name}: {note}")
        self._request_rebuild()

    def _build_solve_settings(self) -> None:
        """Build the optimizer and output controls shown above the solve status."""
        outputs = self.adapter.spec.outputs
        defaults = self._defaults.spec
        self._controls.append(
            ComboProperty(
                "Optimizer",
                OPTIMIZER_OPTIONS,
                OPTIMIZER_OPTIONS.index(self.adapter.optimizer_label()),
                tooltip=(
                    "Auto picks the recommended optimizer: gradient descent on differentiable engines, "
                    "CMA-ES for contact-heavy or high-dimensional problems, Levenberg-Marquardt otherwise."
                ),
                on_changed=self._on_optimizer_changed,
                default_index=OPTIMIZER_OPTIONS.index(self._defaults.optimizer_label()),
            )
        )
        semantic_gap("control_to_control")
        self._controls.append(
            IntProperty(
                "Max Iterations",
                self.adapter.spec.solver.max_iterations,
                minimum=MAX_ITERATIONS_MINIMUM,
                maximum=MAX_ITERATIONS_MAXIMUM,
                tooltip="Maximum optimizer iterations.",
                on_changed=lambda value: self._set_solve_setting(
                    self.adapter.set_max_iterations,
                    value,
                ),
                default=defaults.solver.max_iterations,
            )
        )
        semantic_gap("control_to_control")
        self._controls.append(
            IntProperty(
                "Max Rollout Steps",
                self.adapter.spec.solver.max_rollout_steps,
                minimum=MAX_ROLLOUT_STEPS_MINIMUM,
                maximum=MAX_ROLLOUT_STEPS_MAXIMUM,
                tooltip=(
                    "Cap on physics steps per rollout, which also limits the residual length. "
                    "Use this to bound solve work for long recordings."
                ),
                on_changed=lambda value: self._set_solve_setting(
                    self.adapter.set_max_rollout_steps,
                    value,
                ),
                default=defaults.solver.max_rollout_steps,
            )
        )
        semantic_gap("section_to_section")
        section_header("Outputs", large=True, divider=False)
        semantic_gap("section_heading_to_child")
        for index, (label, name, tooltip, setter) in enumerate(
            (
                (
                    "Apply Optimized Parameters to USD",
                    "apply_parameters_to_usd",
                    "Author the identified values as instance-local overrides in the open stage; "
                    "save the stage to keep them.",
                    self.adapter.set_apply_parameters_to_usd,
                ),
                (
                    "Write USD Provenance",
                    "write_usd_provenance",
                    "Store isaac:sysid:* attributes on the articulation root when the solve completes.",
                    self.adapter.set_write_usd_provenance,
                ),
                (
                    "Export Provenance JSON Sidecar",
                    "export_provenance_sidecar",
                    "Write a JSON file with the full optimization provenance next to the run report, unless the "
                    "run specification names another path. The folder must be writable.",
                    self.adapter.set_export_provenance_sidecar,
                ),
                (
                    "Estimate Parameter Confidence",
                    "compute_parameter_confidence",
                    "Run extra rollouts after the solve to report how well each parameter is constrained.",
                    self.adapter.set_compute_parameter_confidence,
                ),
            )
        ):
            if index:
                semantic_gap("control_to_control")
            self._controls.append(
                CheckProperty(
                    label,
                    getattr(outputs, name),
                    tooltip=tooltip,
                    on_changed=lambda enabled, apply=setter: self._set_solve_setting(
                        apply,
                        enabled,
                    ),
                    label_width=240,
                    default=getattr(defaults.outputs, name),
                )
            )

    def _build_solver_settings(self) -> None:
        """Build the chosen optimizer's settings, the sampling policy, and the residual weights.

        The section follows the engine settings on the Robot step: one subsection per group, in two columns.
        """
        optimizer = self.adapter.optimizer_label()
        fields = _OPTIMIZER_SETTINGS.get(optimizer, ())
        section_header("Solver Settings", large=True, divider=False)
        semantic_gap("section_heading_to_child")
        with ui.HStack(height=0, spacing=DESIGN.section_column_gap):
            with ui.VStack(width=ui.Fraction(1), height=0, spacing=0):
                section_header(optimizer)
                semantic_gap("subsection_heading_to_content")
                if not fields:
                    styled_label(
                        "Auto chooses the optimizer when the solve starts. Select an optimizer to edit its settings.",
                        HELPER_TEXT_STYLE,
                        height=0,
                        word_wrap=True,
                        style={"color": TEXT_MUTED},
                    )
                for index, (name, label, tooltip) in enumerate(fields):
                    if index:
                        semantic_gap("control_to_control")
                    value_type, minimum, maximum = SOLVER_SETTING_LIMITS[name]
                    apply = lambda value, name=name: self._set_optimizer_setting(name, value)  # noqa: E731
                    if value_type is int:
                        control = IntProperty(
                            label,
                            self.adapter.solver_setting(name),
                            minimum=int(minimum),
                            maximum=int(maximum),
                            tooltip=tooltip,
                            on_changed=apply,
                            default=self._defaults.solver_setting(name),
                        )
                    else:
                        control = FloatProperty(
                            label,
                            self.adapter.solver_setting(name),
                            tooltip=tooltip,
                            on_changed=apply,
                            default=self._defaults.solver_setting(name),
                        )
                    self._controls.append(control)
            with ui.VStack(width=ui.Fraction(1), height=0, spacing=0):
                section_header("Sampling")
                semantic_gap("subsection_heading_to_content")
                self._controls.append(
                    ComboProperty(
                        "Resampling",
                        SAMPLING_MODE_OPTIONS,
                        SAMPLING_MODE_OPTIONS.index(self.adapter.sampling_mode_label()),
                        tooltip=(
                            "Resample low-rate or irregular telemetry onto a uniform grid before rollout. "
                            "Auto resamples only when the recording needs it. Changing it checks the setup again."
                        ),
                        on_changed=self.adapter.set_sampling_mode_label,
                        default_index=SAMPLING_MODE_OPTIONS.index(self._defaults.sampling_mode_label()),
                    )
                )
                semantic_gap("subsection_to_subsection")
                section_header("Residual Weights")
                semantic_gap("subsection_heading_to_content")
                for index, (name, label, tooltip) in enumerate(_RESIDUAL_WEIGHTS):
                    if index:
                        semantic_gap("control_to_control")
                    self._controls.append(
                        FloatProperty(
                            label,
                            self.adapter.residual_weight(name),
                            tooltip=tooltip,
                            on_changed=lambda value, name=name: self._set_solve_setting(
                                lambda weight: self.adapter.set_residual_weight(name, weight), value
                            ),
                            default=self._defaults.residual_weight(name),
                        )
                    )

    def _set_optimizer_setting(self, name: str, value: float) -> None:
        """Set one setting of the chosen optimizer and save the optimizer settings.

        Args:
            name: Name of the solver setting.
            value: New value of the setting.
        """
        self._set_solve_setting(lambda new_value: self.adapter.set_solver_setting(name, new_value), value)
        self._save_optimizer_settings()

    def _on_optimizer_changed(self, label: str) -> None:
        """Select an optimizer by its label, save the optimizer settings, and rebuild the window."""
        self._set_solve_setting(self.adapter.set_optimizer_label, label)
        self._save_optimizer_settings()
        # The Solver Settings section lists the chosen optimizer's settings.
        self._request_rebuild()

    def _set_solve_setting(self, setter: Callable[[object], None], value: object) -> None:
        """Update an execution/output option without invalidating reviewed inputs."""
        self._updating_solve_settings = True
        try:
            setter(value)
        finally:
            self._updating_solve_settings = False

    def _save_optimizer_settings(self) -> None:
        """Save the optimizer configuration to the persistent settings; a failure is logged as a warning."""
        try:
            self._optimizer_settings.save(self.adapter.optimizer_config())
        except Exception as error:  # noqa: BLE001
            carb.log_warn(f"SysID: could not save the optimizer settings: {error}")

    def _open_workflow_preset_menu(self, button: int) -> None:
        """Show the built-in workflow presets in one compact Kit menu."""
        if button != 0:
            return
        try:
            names = list_builtin_parameter_presets()
        except Exception as error:  # noqa: BLE001
            carb.log_warn(f"SysID: could not list workflow presets: {error}")
            names = []
        self._workflow_preset_menu = ui.Menu("Workflow Presets")
        with self._workflow_preset_menu:
            ui.MenuItem("WORKFLOW PRESET", enabled=False)
            for name in (None, *names):
                ui.MenuItem(
                    "None" if name is None else name,
                    checkable=True,
                    checked=name == self._workflow_preset,
                    triggered_fn=lambda preset=name: self._apply_workflow_preset(preset),
                )
            ui.Separator()
            ui.MenuItem("Export Run Spec", triggered_fn=self._export_current_run_spec)
        self._workflow_preset_menu.show()

    def _on_motion_data_changed(self, state: MotionDataState) -> None:
        """Copy the Motion Data step's source, time window, split settings, and segments into the run specification."""
        if self._trajectory is not None and release_shared_samples(state.segments, self._trajectory.times):
            # A segment start moved by one sample; show it.
            self._request_rebuild()
        # The run uses the part of the recording the segments span; the rest is not analyzed.
        window = segment_span(state.segments) or (state.loaded_start_time, state.loaded_end_time)
        self.adapter.set_telemetry_config(
            source_type=_TELEMETRY_SOURCE_KEYS[state.source_type],
            source_path=state.source_path,
            mapping_path=state.mapping_path,
            chunk_manifest_path=state.manifest_path,
            command_alignment_seconds=state.command_alignment_seconds,
            start_time=window[0],
            end_time=window[1],
            auto_split=state.chunk_selection is ChunkSelection.AUTOMATIC,
            train_fraction=state.train_fraction,
            minimum_chunk_seconds=state.minimum_chunk_seconds,
        )
        self.adapter.set_telemetry_chunks(state.segments)
        self._refresh_next_state()

    def _on_load_motion_data(self) -> None:
        """Start loading the recording, clearing the preview and what the previous recording validated.

        A load requested during a solve or during another load runs when that one has ended.
        """
        if not self._solve_is_idle():
            # The solve is rolling out the loaded recording; load again when it has ended.
            self._motion_reload_after_solve = True
            return
        if self._motion_load_task is not None:
            # The running load read the settings as they were; load again when it finishes.
            self._motion_reload_requested = True
            return
        self._clear_motion_preview()
        self._invalidate_readiness("The motion data changed.")
        if self._active_step <= WorkflowStep.MOTION_DATA:
            # From Solve, the readiness check covers the reloaded data instead.
            self._invalidate_validation_from(WorkflowStep.MOTION_DATA)
        self._motion_data_state.validation_error = ""
        self._motion_data_state.loaded = False
        self._motion_data_state.segment_timeline_played = False
        self._motion_load_task = asyncio.ensure_future(self._load_motion_data())
        self._request_rebuild()

    def _preview_motion_at(self, sample_time: float) -> None:
        """Pose a transient copy of the robot in the viewport at a time in the recording.

        The copy lives on the session layer and the robot is hidden while it shows, so
        scrubbing or playing the timeline never edits the asset.
        """
        if self._trajectory is None or self._active_step != 2:
            return
        if not self._solve_is_idle():
            # The preview hides the robot the solve is rolling out.
            return
        now = time.perf_counter()
        # Playback asks every frame; authoring the pose that often would stall the application.
        if self._motion_data_page.is_playing() and now - self._motion_preview_time < _MOTION_PREVIEW_INTERVAL:
            return
        self._motion_preview_time = now
        try:
            result = preview_gt_link_positions(
                omni.usd.get_context().get_stage(),
                self._trajectory,
                float(sample_time),
                robot_path=self.adapter.spec.simulation.robot_prim_path,
                hide_source_prim=True,
            )
        except Exception as error:  # noqa: BLE001
            result = None
            message = f"could not preview the recording in the viewport: {error}"
        else:
            message = "" if result.previewed else result.message
        self._motion_preview_active = result is not None and result.previewed
        if message and message != self._motion_preview_warning:
            carb.log_warn(f"SysID: {message}")
        self._motion_preview_warning = message

    def on_window_hidden(self) -> None:
        """End the recording preview when the window closes, so the robot is not left hidden."""
        self._clear_motion_preview()

    def _clear_motion_preview(self) -> None:
        """Stop playback, remove the posed copy, and show the robot again."""
        self._motion_data_page.stop_playback()
        if not self._motion_preview_active:
            return
        self._motion_preview_active = False
        try:
            clear_gt_preview(omni.usd.get_context().get_stage())
        except Exception as error:  # noqa: BLE001
            carb.log_warn(f"SysID: could not clear the recording preview: {error}")

    def _motion_source_signature(self) -> tuple[str, str, str, str]:
        """Return the telemetry source type, source path, mapping path, and manifest path that identify a recording."""
        telemetry = self.adapter.spec.telemetry
        return (
            telemetry.source_type,
            telemetry.source_path,
            telemetry.mapping_path,
            telemetry.chunk_manifest_path,
        )

    async def _load_motion_data(self) -> None:
        """Load the recording off the UI thread and fill the Motion Data state with its time range and segments.

        A result for a source that changed while loading is dropped. A failure is stored as the step's
        validation error and invalidates the validation from Motion Data on.
        """
        source = self._motion_source_signature()
        alignment = self.adapter.spec.telemetry.command_alignment_seconds
        try:
            config = self.adapter.spec.telemetry.to_load_config()
            loop = asyncio.get_running_loop()
            trajectory = await loop.run_in_executor(None, load_trajectory, config)
            manifest_path = self.adapter.spec.telemetry.chunk_manifest_path
            if manifest_path:
                trajectory = await loop.run_in_executor(
                    None,
                    attach_companion_training_details,
                    trajectory,
                    manifest_path,
                )
            if source != self._motion_source_signature():
                # The source changed while loading; this result belongs to the previous one.
                return
            self._trajectory = trajectory
            self._motion_data_state.loaded_start_time = float(trajectory.times[0])
            self._motion_data_state.loaded_end_time = float(trajectory.times[-1])
            # Segments made for this source, including a restored session's, are the user's edits.
            # Another source starts from the phases its recording carries.
            own_chunks = list(self.adapter.spec.telemetry.chunks) if self._segments_source == source else []
            chunks = resolve_chunk_specs(
                trajectory,
                own_chunks or phase_chunks_from_metadata(trajectory),
                auto_split=self.adapter.spec.telemetry.auto_split,
                train_fraction=self.adapter.spec.telemetry.auto_split_train_fraction,
                min_chunk_seconds=self.adapter.spec.telemetry.auto_split_min_chunk_seconds,
                window=(
                    self._motion_data_state.loaded_start_time,
                    self._motion_data_state.loaded_end_time,
                ),
            )
            self._motion_data_state.segments = chunks
            self._motion_data_state.selected_segments = {0} if chunks else set()
            self._motion_data_state.play_position = self._motion_data_state.loaded_start_time
            self._motion_data_state.loaded = True
            self._motion_data_state.needs_reload = self._motion_reload_requested
            self._update_motion_quality()
            self._on_motion_data_changed(self._motion_data_state)
            self._segments_source = source
        except Exception as error:  # noqa: BLE001
            self._trajectory = None
            self._motion_data_state.loaded = False
            self._motion_data_state.validation_error = str(error)
            # Whatever was validated before is gone.
            self._invalidate_validation_from(WorkflowStep.MOTION_DATA)
        finally:
            self._motion_load_task = None
            # Joint indices follow the loaded telemetry's joint order.
            self._parameters_page.refresh_inventory()
            # The load read the settings as they were when it started. Load again when Load was
            # pressed meanwhile, or when the command offset moved under an unchanged source.
            realigned = (
                source == self._motion_source_signature()
                and alignment != self.adapter.spec.telemetry.command_alignment_seconds
            )
            if self._motion_reload_requested or realigned:
                self._motion_reload_requested = False
                self._on_load_motion_data()
            self._request_rebuild()

    def _solve_is_idle(self) -> bool:
        """Return whether no solve is running or being cancelled."""
        return self._solve_controller.snapshot.status not in (SolveStatus.RUNNING, SolveStatus.CANCELLING)

    def _ensure_readiness_checked(self) -> None:
        """Check the setup when the Solve step is shown without a check that describes it."""
        if self._readiness.state.checked or self._readiness_task is not None:
            return
        if self._motion_load_task is not None:
            # The step is rebuilt when the load finishes, which checks the loaded data.
            return
        self._schedule_readiness_check()

    def _schedule_readiness_check(self, delay: float = 0.0) -> None:
        """Check the setup after ``delay`` seconds; a later request moves a pending check."""
        if not self._solve_is_idle():
            return
        self._readiness_due = time.monotonic() + delay
        if self._readiness_task is not None:
            return
        self._readiness.set_checking(True)
        self._readiness_task = asyncio.ensure_future(self._check_readiness_when_due())

    async def _check_readiness_when_due(self) -> None:
        """Run the readiness check once its due time has passed, starting over when the setup changes meanwhile."""
        try:
            # Each stage of the check blocks the UI thread, so let the "checking" message draw first.
            app = omni.kit.app.get_app()
            for _ in range(3):
                await app.next_update_async()
            while True:
                while time.monotonic() < self._readiness_due:
                    await app.next_update_async()
                try:
                    await self._check_readiness()
                except StagesAbandonedError:
                    # The setup changed, or a solve started, while the window was drawing between two
                    # stages. The Solve step is checked from the start; elsewhere it is checked when shown.
                    if self._solve_is_idle() and self._active_step == _SOLVE_STEP:
                        self._readiness.set_checking(True)
                        continue
                break
        finally:
            self._readiness_task = None
            self._readiness.set_checking(False)
            self._refresh_next_state()

    def _invalidate_readiness(self, message: str) -> None:
        """Forget the last readiness check; the Solve step checks again when it is next shown."""
        self._setup_revision += 1
        if not self._solve_is_idle():
            return
        self._readiness.clear(message)
        self._solve_controller.set_readiness(False)

    async def _check_readiness(self) -> None:
        """Check the setup and show the findings, drawing the window between the stages of the check.

        Raises:
            StagesAbandonedError: The setup changed or a solve started before the check finished.
        """
        if not self._solve_is_idle():
            return
        if self._motion_load_task is not None:
            self._readiness.clear("Motion data is still loading; the setup is checked when it finishes.")
            return
        blockers: list[ReadinessFinding] = []
        if not self._robot_is_valid():
            blockers.append(
                ReadinessFinding(
                    "robot",
                    FindingKind.BLOCKING_ERROR,
                    "Robot source",
                    "Select a valid robot articulation in the Robot step.",
                    step=WorkflowStep.ROBOT,
                )
            )
        if not self.adapter.spec.parameters.selected:
            blockers.append(
                ReadinessFinding(
                    "parameters",
                    FindingKind.BLOCKING_ERROR,
                    "Parameters",
                    "Select at least one parameter to identify.",
                    step=WorkflowStep.PARAMETERS,
                )
            )
        if self._trajectory is None:
            blockers.append(
                ReadinessFinding(
                    "motion_data",
                    FindingKind.BLOCKING_ERROR,
                    "Motion data",
                    "Load a valid trajectory in the Motion Data step.",
                    step=WorkflowStep.MOTION_DATA,
                )
            )
        if blockers:
            report = ReadinessReport(tuple(blockers))
        else:
            report = await self._staged_backend_readiness(
                WorkflowStep.SOLVE, lambda stage: self._readiness.set_checking(True, stage)
            )
        findings = report.findings
        if self.adapter.solve_is_headless_only():
            # The setup is still checked, so the exported run specification is one that can be solved.
            findings = (self._headless_only_finding(), *findings)
        # Earlier steps report their own findings when validated; Solve lists what still concerns it.
        self._readiness.set_report(ReadinessReport(findings_for_solve(findings), report.summary))
        if not self._readiness.state.is_ready:
            self._solve_controller.set_readiness(False, "Resolve the blocking findings above before solving.")
        elif self._solve_controller.snapshot.status is SolveStatus.NOT_READY:
            # An ended solve of this setup stays startable and keeps its outcome on screen.
            self._solve_controller.set_readiness(True)

    def _headless_only_finding(self) -> ReadinessFinding:
        """Return the blocker for an engine the window can configure and export but not solve."""
        return ReadinessFinding(
            "headless_only_engine",
            FindingKind.BLOCKING_ERROR,
            "Simulation engine",
            f"{self.adapter.engine_label()} can only be solved headlessly. Choose Export Run Spec from the "
            "Options menu and run the exported run specification with headless_sysid_solve.py, or select "
            "another simulation engine in the Robot step.",
            step=WorkflowStep.SOLVE,
        )

    def _readiness_inputs(self) -> dict:
        """Return the setup a backend readiness check reads, as it is now."""
        return {
            "spec": self.adapter.spec,
            "stage": omni.usd.get_context().get_stage(),
            "trajectory": self._analysis_trajectory(),
            # Starting the solve starts the application timeline when the engine needs it playing.
            "timeline_playing": self._is_timeline_playing() or requires_playing_timeline(self.adapter.spec),
        }

    @staticmethod
    def _check_failed_report(error: Exception, step: WorkflowStep) -> ReadinessReport:
        """Return the blocker for a backend check that raised instead of reporting."""
        carb.log_warn(f"SysID check failed: {error}")
        return ReadinessReport(
            (
                ReadinessFinding(
                    "check_failed",
                    FindingKind.BLOCKING_ERROR,
                    "Check",
                    f"Check failed: {error}",
                    step=step,
                ),
            )
        )

    async def _staged_backend_readiness(
        self, through_step: WorkflowStep, on_stage: Callable[[str], None]
    ) -> ReadinessReport:
        """Run the backend preflight and Check as far as ``through_step``, drawing each stage before it blocks.

        The stages run on the Kit main thread. The frames between them repaint the window, and
        they let the setup or the stage change or a solve start, each of which abandons the check.
        ``on_stage`` shows the name of the stage that is about to run.

        Raises:
            StagesAbandonedError: The setup or the stage changed, or a solve started, between two stages.
        """
        revision = self._setup_revision
        try:
            inputs = self._readiness_inputs()
            return await run_stages(
                readiness_stages(inputs.pop("spec"), **inputs, through_step=through_step),
                on_stage,
                lambda: self._solve_is_idle() and self._setup_revision == revision,
            )
        except StagesAbandonedError:
            raise
        except Exception as error:  # noqa: BLE001
            return self._check_failed_report(error, through_step)

    async def _backend_validation_results(self, step: WorkflowStep) -> tuple[ValidationResult, ...]:
        """Return the backend findings a setup step owns as rows of its validation report.

        A blocker is a failed row and a warning is a passed row that says what to look at,
        so a problem is reported on the step where it can be fixed.

        Raises:
            StagesAbandonedError: The setup or the stage changed, or a solve started, during the check.
        """
        report = await self._staged_backend_readiness(step, self._show_validation_stage)
        rows: list[ValidationResult] = []
        titles: set[str] = set()
        for finding in report.findings:
            if finding.step != step:
                continue
            if finding.suggestion is not None and finding.suggestion.kind == SUGGESTION_KIND_COMMAND_ALIGNMENT:
                # The Motion Data alignment check already reports this, with the offset to enter.
                continue
            blocking = finding.kind is FindingKind.BLOCKING_ERROR
            label = finding.title if blocking else f"{finding.title} (warning)"
            same = next((index for index, row in enumerate(rows) if row.label == label), None)
            if same is not None:
                # Findings about the same subject read as one row.
                rows[same] = replace(rows[same], message=f"{rows[same].message} {finding.detail}")
                continue
            rows.append(ValidationResult(f"backend_{finding.key}", not blocking, label, finding.detail))
            titles.add(finding.title)
        passed_label, passed_message = _BACKEND_PASS_ROWS[step]
        if all(row.passed for row in rows) and passed_label not in titles:
            # The Check vouches for the data only once it has run, which needs every earlier step to pass.
            # A warning about the same subject already is that row.
            if step is not WorkflowStep.MOTION_DATA or report.summary:
                rows.insert(0, ValidationResult("backend", True, passed_label, passed_message))
        return tuple(rows)

    def _apply_check_suggestion(self, suggestion: CheckSuggestion) -> None:
        """Apply a Check suggestion to the setting it concerns and check the setup again."""
        if suggestion.kind == SUGGESTION_KIND_FEEDFORWARD:
            self.adapter.set_feedforward_label(feedforward_label_for_value(str(suggestion.value)))
            message = f"Controller feedforward set to '{suggestion.value}'."
        elif suggestion.kind == SUGGESTION_KIND_COMMAND_ALIGNMENT:
            alignment = self._motion_data_page.apply_command_alignment_delta(float(suggestion.value))
            message = f"Command alignment set to {alignment:.4f} s; the motion data is reloading."
        else:
            carb.log_warn(f"SysID: unknown Check suggestion kind {suggestion.kind!r}.")
            return
        # The findings describe the setup before the fix, so the applied suggestion must not stay clickable.
        self._invalidate_readiness(message)
        self._schedule_readiness_check()
        self._refresh_next_state()

    @staticmethod
    def _is_timeline_playing() -> bool:
        """Return whether the application timeline is playing."""
        return bool(omni.timeline.get_timeline_interface().is_playing())

    def _analysis_trajectory(self):  # noqa: ANN202
        """Return the loaded recording trimmed to the span of its segments.

        Data quality, the Check, and the solve read only the part of the recording that is
        used, so idle stretches before and after the segments do not affect them. Viewport
        playback and the timeline keep the whole recording.
        """
        trajectory = self._trajectory
        span = segment_span(self._motion_data_state.segments) if trajectory is not None else None
        if span is None or (span[0] <= float(trajectory.times[0]) and span[1] >= float(trajectory.times[-1])):
            return trajectory
        cached = self._trimmed_trajectory
        if cached is not None and cached[0] is trajectory and cached[1] == span:
            return cached[2]
        try:
            # Keep the samples that bracket the span, so every segment still lies inside the trimmed recording.
            times = np.asarray(trajectory.times, dtype=np.float64)
            first = max(int(np.searchsorted(times, span[0], side="right")) - 1, 0)
            last = min(int(np.searchsorted(times, span[1], side="left")), times.shape[0] - 1)
            trimmed = trajectory.slice_time_window(float(times[first]), float(times[last]))
        except ValueError as error:
            carb.log_warn(f"SysID: could not trim the recording to its segments: {error}")
            return trajectory
        self._trimmed_trajectory = (trajectory, span, trimmed)
        return trimmed

    def _update_motion_quality(self) -> None:
        """Recompute the Motion Data checks and the command lag from the part of the recording in use."""
        state = self._motion_data_state
        trajectory = self._analysis_trajectory()
        if trajectory is None or not state.loaded:
            return
        quality = build_telemetry_quality_report(trajectory, list(state.segments))
        lag_report = quality.command_lag
        state.detected_command_lag_samples = lag_report.common_mode_lag_samples if lag_report is not None else None
        state.detected_command_lag_seconds = lag_report.common_mode_lag_seconds if lag_report is not None else None
        state.suggested_command_alignment_seconds = (
            lag_report.suggested_command_alignment_seconds if lag_report is not None else None
        )
        issue_codes = {issue.code for issue in quality.issues}
        checks = ["Files loaded"]
        if quality.finite.get("time", False) and "timestamp_order" not in issue_codes and quality.sample_count >= 2:
            checks.append("Timing valid")
        if all(quality.finite.get(channel, False) for channel in ("position", "velocity", "command")):
            checks.append("Required signals available")
        if "chunk_validation" not in issue_codes:
            checks.append("Segment definitions valid")
        if all(quality.finite.get(channel, False) for channel in ("torque", "end_effector_pose", "contact_force")):
            checks.append("Optional signals valid")
        if "timestamp_jitter" not in issue_codes:
            checks.append("Sample timing stable")
        if "weak_excitation" not in issue_codes:
            checks.append("Joint excitation sufficient")
        if "command_matches_position" not in issue_codes:
            checks.append("Command signal valid")
        if "command_lag_common_mode" not in issue_codes:
            checks.append("Command alignment valid")
        if "no_validation_holdout" not in issue_codes:
            checks.append("Validation holdout configured")
        state.checks = tuple(checks)
        state.validation_error = "; ".join(issue.message for issue in quality.issues if issue.severity == "error")

    def _start_solve(self) -> None:
        """Clear the previous results and start the solve as a background task.

        Raises:
            RuntimeError: If a solve is already running.
            ValueError: If no motion data is loaded, or the setup can only be solved headless.
        """
        if self._solve_task is not None and not self._solve_task.done():
            raise RuntimeError("A solve is already running.")
        if self._trajectory is None:
            raise ValueError("Load motion data before solving.")
        if self.adapter.solve_is_headless_only():
            raise ValueError(self._headless_only_finding().detail)
        self._clear_motion_preview()
        if requires_playing_timeline(self.adapter.spec) and not self._is_timeline_playing():
            omni.timeline.get_timeline_interface().play()
        self._set_results(ResultsPageState())
        self._set_footer_status("")
        if self._results_available:
            # The previous results are gone: lock the Results tab and the Next button again.
            self._results_available = False
            self._refresh_next_state()
            self._request_rebuild()
        self._solve_task = asyncio.ensure_future(self._run_solve())

    async def _run_solve(self) -> None:
        """Run the solve, publish its outcome to the Solve and Results steps, and apply changes deferred during it."""

        def on_progress(fraction: float, message: str) -> None:
            """Forward solve progress to the controller; a non-finite fraction keeps the previous progress."""
            previous = self._solve_controller.snapshot.progress
            progress = fraction if math.isfinite(fraction) else (previous or 0.0)
            self._solve_controller.update_progress(progress, message)

        try:
            # Each stage of preparing the solve blocks the UI thread, so let "Starting solve" and Cancel
            # draw first. The runner draws the name of each stage, and honours Cancel, between the stages.
            app = omni.kit.app.get_app()
            for _ in range(_SOLVE_START_FRAMES):
                await app.next_update_async()
            if self._solve_controller.snapshot.status is not SolveStatus.RUNNING:
                # Cancel was pressed before the runner started; the runner would not see that request.
                self._solve_controller.mark_cancelled()
                self._set_results(ResultsPageState(outcome=ResultsOutcome.CANCELLED))
                return
            self._pause_viewport_rendering()
            result = await self._solve_runner.run(
                self.adapter.spec,
                stage=omni.usd.get_context().get_stage(),
                trajectory=self._analysis_trajectory(),
                timeline_playing=self._is_timeline_playing(),
                on_progress=on_progress,
                on_iteration=self._solve_controller.update_iteration,
            )
        except asyncio.CancelledError:
            self._solve_controller.mark_cancelled()
            self._set_results(ResultsPageState(outcome=ResultsOutcome.CANCELLED))
            raise
        except Exception as error:  # noqa: BLE001
            carb.log_error(f"SysID solve failed: {error}")
            self._solve_controller.fail(f"Solve failed: {error}")
            self._set_results(ResultsPageState(outcome=ResultsOutcome.FAILED))
        else:
            if getattr(result, "cancelled", False):
                # The session stopped before writing anything; a cancel that came later changed nothing.
                outcome, message = ResultsOutcome.CANCELLED, "Solve cancelled; nothing was written to the stage."
            else:
                outcome, message = ResultsOutcome.COMPLETE, self._completion_message(result)
            state = results_state(outcome, prepared=self._solve_runner.last_prepared, result=result)
            state.validation = self._validation_segments(result)
            if state.validation:
                # Joints sit at very different angles, so charting them together flattens every
                # trace. Open on the first joint; the others are one click away.
                state.hidden_joints = set(range(1, len(state.validation[0].joints)))
            self._set_results(state)
            if outcome is ResultsOutcome.COMPLETE:
                self._results_available = True
                self._solve_controller.complete(message)
            else:
                self._solve_controller.mark_cancelled(message)
        finally:
            # A solve writes masses to the stage, which the Mass Distribution shows.
            self._parameters_page.invalidate_synoptic()
            self._restore_viewport_rendering()
            self._solve_task = None
            if self._stage_changed_during_solve:
                self._stage_changed_during_solve = False
                self._reset_for_changed_stage()
            if self._setup_changed_during_solve:
                self._setup_changed_during_solve = False
                # Forget the check, not the outcome of the solve that just ended.
                self._readiness.clear("The setup changed.")
            if self._motion_reload_after_solve:
                self._motion_reload_after_solve = False
                self._on_load_motion_data()
            self._refresh_next_state()
            self._request_rebuild()

    def _pause_viewport_rendering(self) -> None:
        """Stop viewport updates for the solve, unless the solve renders its rollouts as a preview."""
        if self._paused_viewport_state is not None or requires_playing_timeline(self.adapter.spec):
            return
        try:
            viewport = get_active_viewport()
            if viewport is None or not hasattr(viewport, "updates_enabled"):
                return
            previous = bool(viewport.updates_enabled)
            viewport.updates_enabled = False
            self._paused_viewport_state = (viewport, previous)
        except Exception as error:  # noqa: BLE001
            carb.log_warn(f"SysID: could not pause viewport rendering: {error}")

    def _restore_viewport_rendering(self) -> None:
        """Set viewport updates back to the state they had before the solve paused them."""
        if self._paused_viewport_state is None:
            return
        viewport, previous = self._paused_viewport_state
        self._paused_viewport_state = None
        try:
            viewport.updates_enabled = previous
        except Exception as error:  # noqa: BLE001
            carb.log_warn(f"SysID: could not restore viewport rendering: {error}")

    def _completion_message(self, result: object) -> str:
        """Word the completion status of a solve: its cost and whether the parameters were written to the stage."""
        parts = [f"Solve completed: cost {result.selected_status.cost:.6e}"]
        spec = self._solve_runner.last_spec
        if result.parameters_written:
            parts.append("parameters written to the stage; save the stage to keep them")
        elif spec is not None and spec.outputs.apply_parameters_to_usd:
            parts.append("the requested parameter write to the stage did not complete")
        return "; ".join(parts) + "."

    def _cancel_solve(self) -> None:
        """Ask the solve runner to cancel the running solve."""
        self._solve_runner.cancel()

    def _make_results_page(self, state: ResultsPageState) -> ResultsPage:
        """Create a Results page for a state, wired to the report and run specification exports."""
        return ResultsPage(
            state,
            on_export=self._export_report,
            on_export_run_spec=self._export_run_spec,
        )

    def _set_results(self, state: ResultsPageState) -> None:
        """Replace the Results page with one that shows the given state."""
        self._results_page = self._make_results_page(state)

    def _validation_segments(self, result: object) -> tuple:
        """Build the held-out error table and chart series of a finished solve."""
        try:
            joints = self._parameters_page.state.elements_for(ElementKind.JOINT)
            stage = omni.usd.get_context().get_stage()
            rotational = [
                not (stage is not None and stage.GetPrimAtPath(joint.path).IsA(UsdPhysics.PrismaticJoint))
                for joint in joints
            ]
            return build_validation_segments(result, [joint.name for joint in joints], rotational)
        except Exception as error:  # noqa: BLE001
            carb.log_warn(f"SysID: could not prepare the validation results: {error}")
            return ()

    def _export_report(self) -> None:
        """Write the run report of the last solve to its default path and show the outcome in the footer."""
        stage = omni.usd.get_context().get_stage()
        stage_path = stage.GetRootLayer().identifier if stage is not None else ""
        try:
            target = default_report_path(self.adapter.spec, stage_path)
            replaced = Path(target).expanduser().exists()
            path = self._solve_runner.export_report(target)
        except Exception as error:  # noqa: BLE001
            carb.log_error(f"SysID run report export failed: {error}")
            self._set_footer_status(f"Run report export failed: {error}", is_error=True)
            return
        carb.log_info(f"SysID run report written to {path}")
        self._set_footer_status(self._written_message("Run report", path, replaced))

    @staticmethod
    def _written_message(what: str, path: Path, replaced: bool) -> str:
        """Word the footer message for a file an export wrote."""
        return f"{what} written to {path}" + (" (replaced the existing file)" if replaced else "")

    def _export_current_run_spec(self) -> None:
        """Write the setup as it is now, for a run started outside the window."""
        self._export_run_spec(self.adapter.spec)

    def _export_run_spec(self, spec: SysIdRunSpec | None = None) -> None:
        """Write a run specification next to the report; by default the one the last solve ran."""
        spec = spec or self._solve_runner.last_spec or self.adapter.spec
        stage = omni.usd.get_context().get_stage()
        stage_path = stage.GetRootLayer().identifier if stage is not None else ""
        try:
            target = default_run_spec_path(spec, stage_path)
            replaced = Path(target).expanduser().exists()
            if not spec.stage.input_path and stage_path and not stage_path.startswith("anon:"):
                # A headless run opens the stage the run specification names.
                spec = SysIdRunSpec.from_dict(spec.to_dict())
                spec.stage.input_path = stage_path
            path = export_run_spec(spec, target)
        except Exception as error:  # noqa: BLE001
            carb.log_error(f"SysID run specification export failed: {error}")
            self._set_footer_status(f"Run specification export failed: {error}", is_error=True)
            return
        carb.log_info(f"SysID run specification written to {path}")
        self._set_footer_status(self._written_message("Run specification", path, replaced))

    def _on_spec_changed(self, _spec: object) -> None:
        """React to a run specification change: outdate the readiness check, the validation, and the robot preview.

        Changes made through the solve settings leave the validated setup steps as they are.
        """
        self._setup_revision += 1
        if self._solve_is_idle():
            if self._readiness.state.checked:
                # The findings describe the previous setup; it must be checked again before solving.
                self._invalidate_readiness("The setup changed.")
            if self._active_step == _SOLVE_STEP:
                self._schedule_readiness_check(_READINESS_DEBOUNCE_SECONDS)
        else:
            # The running solve keeps the setup it started with; the change is checked when it ends.
            self._setup_changed_during_solve = True
        if self._updating_solve_settings:
            # Execution and output options leave the validated setup steps as they are.
            self._refresh_next_state()
            return
        if self._active_step < 3:
            if self._invalidate_validation_from(self._active_step):
                self._request_rebuild()
        self._refresh_next_state()
        signature = self._preview_signature()
        if signature != self._preview_signature_shown:
            self._preview_signature_shown = signature
            if self._active_step == 0:
                self._schedule_viewport_refresh(_VIEWPORT_REFRESH_DEBOUNCE_SECONDS)

    def _preview_signature(self) -> tuple:
        """Return the settings that decide what the Robot Viewport shows: the robot, the engine, the clone layout."""
        simulation = self.adapter.spec.simulation
        return (
            simulation.robot_prim_path,
            simulation.engine,
            simulation.newton.solver,
            simulation.co_locate_clones,
            simulation.clone_spacing,
        )

    def _on_stage_event(self, event: object) -> None:
        """Track stage saves and reset the workflow when the stage is replaced.

        A Save As that reopens the same robot keeps the progress. A stage replaced during a solve
        cancels the solve, and the workflow is reset once the solve has ended.
        """
        event_type = int(getattr(event, "type", -1))
        if event_type in _STAGE_SAVE_STARTED_EVENTS:
            self._stage_save_in_progress = True
            self._save_as_reopening = False
            return
        if event_type in _STAGE_SAVE_ENDED_EVENTS:
            unfinished_reopen = self._save_as_reopening
            self._stage_save_in_progress = False
            self._save_as_reopening = False
            if unfinished_reopen:
                # The save closed the stage and did not open the saved file.
                self._reset_for_changed_stage()
                self._request_rebuild()
            return
        if event_type not in _STAGE_REPLACED_EVENTS:
            return
        # A readiness check that is drawing between two stages holds the stage that is going away.
        self._setup_revision += 1
        # The preview lives on the closing stage's session layer and goes with it.
        self._motion_data_page.stop_playback()
        self._motion_preview_active = False
        self._parameters_page.invalidate_synoptic()
        if self._stage_save_in_progress and self._solve_is_idle():
            # Save As opens the file it wrote: the same robot under a new stage name.
            if event_type not in _STAGE_OPENED_EVENTS:
                self._robot_before_save_as = self._robot_signature()
                self._save_as_reopening = True
                return
            self._save_as_reopening = False
            if self._robot_signature() != self._robot_before_save_as:
                self._reset_for_changed_stage()
        elif self._solve_is_idle():
            self._reset_for_changed_stage()
        else:
            # The solve identifies a robot on the stage that is going away. Stop it, and reset
            # the workflow once it has ended.
            self._stage_changed_during_solve = True
            self._solve_controller.request_cancel()
        if self._active_step == 0:
            self._schedule_viewport_refresh()
        self._request_rebuild()

    def _robot_signature(self) -> tuple | None:
        """Return the selected robot's path, links, and joints, or ``None`` when the stage has no such robot."""
        if not self._robot_is_valid():
            return None
        path = self.adapter.spec.simulation.robot_prim_path
        try:
            links, joints = collect_robot_link_and_joint_paths(omni.usd.get_context().get_stage(), path)
        except (TypeError, ValueError):
            return None
        return path, tuple(str(link) for link in links), tuple(str(joint) for joint in joints)

    def _reset_for_changed_stage(self) -> None:
        """Return to the Robot step: what was validated and solved describes the previous stage."""
        self._results_available = False
        self._set_results(ResultsPageState())
        # An export message names a file of the previous stage.
        self._set_footer_status("")
        self._invalidate_validation_from(WorkflowStep.ROBOT)
        self._invalidate_readiness("The stage changed.")
        self._activate_step(WorkflowStep.ROBOT)

    def _schedule_viewport_refresh(self, delay: float = 0.0) -> None:
        """Capture the preview again after ``delay`` seconds; a later request replaces a pending one."""
        if self._viewport_refresh_task is not None:
            self._viewport_refresh_task.cancel()
        self._viewport_refresh_task = asyncio.ensure_future(self._refresh_viewport_after_frame(delay))

    async def _refresh_viewport_after_frame(self, delay: float = 0.0) -> None:
        """Capture the robot preview after two application updates and at least ``delay`` seconds."""
        due = time.monotonic() + delay
        app = omni.kit.app.get_app()
        await app.next_update_async()
        await app.next_update_async()
        while time.monotonic() < due:
            await app.next_update_async()
        await self._capture_robot_viewport()
        self._viewport_refresh_task = None

    async def _capture_robot_viewport(self) -> None:
        """Capture the active viewport to a temporary image file and show it as the robot preview."""
        if self._active_step not in _ROBOT_VIEWPORT_STEPS:
            return
        stage = omni.usd.get_context().get_stage()
        path = self.adapter.spec.simulation.robot_prim_path
        if not stage or not path or not stage.GetPrimAtPath(path).IsValid():
            return
        viewport = get_active_viewport()
        if viewport is None:
            return
        self._robot_preview_slot = 1 - self._robot_preview_slot
        output_path = Path(tempfile.gettempdir()) / f"sysid_robot_viewport_{self._robot_preview_slot}.png"
        result = await capture_viewport_to_file(
            viewport,
            file_path=str(output_path),
            is_hdr=False,
        ).wait_for_result()
        if result:
            self._robot_preview_path = output_path
            image = self._robot_preview_image
            if image is not None:
                # The two capture files alternate, so the new path makes the widget load the new picture.
                image.source_url = str(output_path)
            else:
                # The page shows the placeholder, or draws the preview itself as Motion Data does.
                self._request_rebuild()

    def _match_robot_viewport(self) -> None:
        """Capture the robot preview again from the active viewport's current camera."""
        self._schedule_viewport_refresh()

    def _refresh_next_state(self) -> None:
        """Enable Next when the active step is validated or, on Solve, has results; update Validate to match."""
        if self._next_button is None:
            return
        if self._active_step < 3:
            valid = self._step_shows_validated(self._active_step)
            if self._validate_button is not None and not valid:
                self._validate_button.enabled = self._can_start_validation(self._active_step)
        elif self._active_step == _SOLVE_STEP:
            valid = self._results_available
        else:
            valid = False
        self._next_button.enabled = valid

    def _on_tab_clicked(self, step: int) -> None:
        """Open the clicked step when it is unlocked; otherwise put the tab selection back on the active step."""
        if self._step_is_unlocked(step):
            self._activate_step(step)
        elif self._tab_collection is not None:
            self._tab_collection.model.set_value(self._active_step)

    def _can_start_validation(self, step: int) -> bool:
        """Return whether a step can be validated now: no validation or solve is running and its inputs are present."""
        # Validation reads the stage, which a running solve is stepping.
        return self._validating_step is None and self._solve_is_idle() and self._can_run_validation(step)

    def _on_validate_clicked(self) -> None:
        """Start validating the active setup step and show that validation is running on the existing widgets."""
        step = self._active_step
        if step >= 3 or not self._can_start_validation(step):
            return
        if self._page_scroller is not None:
            # Validate sits below the report it fills in; rebuilding must not scroll both out of view.
            self._scroll_to_restore = float(self._page_scroller.scroll_y)
        # Every step runs the backend preflight, and Motion Data the Check; each of them blocks the UI
        # thread. Say that validation is running on the widgets already on screen; rebuilding the page
        # for it would flash and scroll. A running validation disables Validate until it has ended.
        self._validating_step = step
        self._validating_stage = ""
        if self._validate_button is not None:
            self._validate_button.text = "Validating..."
            self._validate_button.enabled = False
        if self._validation_pending_label is not None:
            self._validation_pending_label.text = _VALIDATING_MESSAGE
        self._validation_task = asyncio.ensure_future(self._validate_after_draw(step))

    def _show_validation_stage(self, stage: str) -> None:
        """Name the stage the running validation is about to run, on the widgets already on screen."""
        self._validating_stage = stage
        if self._validating_step == self._active_step and self._validation_pending_label is not None:
            self._validation_pending_label.text = self._validation_pending_message()

    async def _validate_after_draw(self, step: int) -> None:
        """Validate a step after the progress message has drawn, then rebuild the window.

        A validation that fails with an error invalidates the step. One abandoned because the setup
        changed shows no rows.
        """
        try:
            # Let the progress message draw first.
            app = omni.kit.app.get_app()
            for _ in range(3):
                await app.next_update_async()
            if self._active_step == step:
                if self._can_run_validation(step):
                    await self._run_validation(step)
                elif not self._validation_reports.get(step):
                    # A restored step that can no longer be validated is not validated.
                    self._invalidate_validation_from(step)
        except StagesAbandonedError:
            # The setup or the stage changed, or a solve started, while the window was drawing between
            # two stages. The rows would describe a setup that is gone, so none are shown; the change
            # itself has invalidated what it affects, and a restored step is validated again when shown.
            carb.log_info(f"SysID: validation of step {step} was abandoned because the setup changed.")
        except Exception as error:  # noqa: BLE001
            # Without a report the step would be validated again on every rebuild.
            carb.log_warn(f"SysID: validation failed: {error}")
            self._invalidate_validation_from(step)
        finally:
            self._validation_task = None
            self._validating_step = None
            self._validating_stage = ""
            self._request_rebuild()

    def _step_shows_validated(self, step: int) -> bool:
        """Return whether a step is validated and has the report that says why."""
        return step in self._validated_steps and bool(self._validation_reports.get(step))

    def _validate_step_without_report(self) -> None:
        """Validate the shown step again when it is validated without a report.

        A restored session marks the steps it had passed as validated so the later steps stay
        open, but it does not keep their reports. The step is shown as being validated until
        the report exists, and is no longer validated when it does not pass.
        """
        step = self._active_step
        if step >= 3 or step not in self._validated_steps or self._validation_reports.get(step):
            return
        if self._validation_task is not None or not self._solve_is_idle():
            return
        if step == WorkflowStep.MOTION_DATA and self._motion_load_task is not None:
            # The step is rebuilt when the load finishes.
            return
        self._validating_step = step
        self._validating_stage = ""
        self._validation_task = asyncio.ensure_future(self._validate_after_draw(step))

    async def _run_validation(self, step: int) -> None:
        """Validate a setup step and keep its report, drawing the window between the stages of the backend check.

        Raises:
            StagesAbandonedError: The setup or the stage changed, or a solve started, before the rows were complete.
        """
        results = await self._validation_results_for_step(step)
        self._validation_reports[step] = results
        self._validation_report_heights.pop(step, None)
        if results and all(result.passed for result in results):
            self._validated_steps.add(step)
        else:
            self._validated_steps.discard(step)

    def _on_next_clicked(self) -> None:
        """Open the next step when the Next button is enabled."""
        if self._next_button is not None and self._next_button.enabled:
            self._activate_step(self._active_step + 1)

    def _on_back_clicked(self) -> None:
        """Open the previous step."""
        if self._active_step > 0:
            self._activate_step(self._active_step - 1)

    def _activate_step(self, step: int) -> None:
        """Make an unlocked step the active one, clear the footer status, and rebuild the window."""
        bounded_step = min(max(int(step), 0), len(_STEPS) - 1)
        if not self._step_is_unlocked(bounded_step):
            return
        if bounded_step == self._active_step:
            return
        if self._active_step == 2:
            self._clear_motion_preview()
        self._active_step = bounded_step
        self._set_footer_status("")
        self._request_rebuild()

    def _step_is_unlocked(self, step: int) -> bool:
        """Return whether a step can be opened.

        Every setup step before it must be validated, and the Results step also needs the results of a solve.
        """
        bounded_step = min(max(int(step), 0), len(_STEPS) - 1)
        setup_validated = all(index in self._validated_steps for index in range(min(bounded_step, 3)))
        if not setup_validated:
            return False
        if bounded_step == _RESULTS_STEP:
            return self._results_available
        return True

    def _invalidate_validation_from(self, step: int) -> bool:
        """Drop the validated state and the reports of a setup step and the setup steps after it.

        Args:
            step: First step to invalidate; clamped to the setup steps.

        Returns:
            True if any validated state or report was dropped.
        """
        first = min(max(int(step), 0), 2)
        invalidated = any(index >= first for index in (self._validated_steps | set(self._validation_reports)))
        self._validated_steps.difference_update({index for index in self._validated_steps if index >= first})
        for index in tuple(self._validation_reports):
            if index >= first:
                self._validation_reports.pop(index, None)
                self._validation_report_heights.pop(index, None)
        return invalidated

    def _can_run_validation(self, step: int) -> bool:
        """Return whether a setup step has the inputs its validation needs.

        The Robot step needs a valid robot, Parameters at least one selected parameter, and Motion Data
        a loaded recording with a non-empty time range.
        """
        if step == 0:
            return self._robot_is_valid()
        if step == 1:
            return self._parameter_candidate_count() > 0
        if step == 2:
            return (
                self._motion_data_state.loaded
                and self._motion_data_state.loaded_end_time > self._motion_data_state.loaded_start_time
            )
        return False

    def _parameter_candidate_count(self) -> int:
        """Return the number of parameters selected for identification on the Parameters step."""
        return self._parameters_page.state.selected_parameter_count

    async def _validation_results_for_step(
        self,
        step: int,
    ) -> tuple[ValidationResult, ...]:
        """Return the rows of a setup step's validation report: the step's own checks, then the backend's.

        Raises:
            StagesAbandonedError: The setup or the stage changed, or a solve started, during the backend check.
        """
        if step == 0:
            stage = omni.usd.get_context().get_stage()
            robot_path = self.adapter.spec.simulation.robot_prim_path
            try:
                links, joints = collect_robot_link_and_joint_paths(stage, robot_path)
                # The inventory also lists the mass-carrying collision prims of each body.
                links = [link for link in links if stage.GetPrimAtPath(link).HasAPI(UsdPhysics.RigidBodyAPI)]
            except (TypeError, ValueError):
                links, joints = [], []
            engine_supported = self.adapter.engine_label() in ENGINE_OPTIONS
            return (
                ValidationResult(
                    "robot",
                    self._robot_is_valid(),
                    "Robot selected",
                    (
                        f"{robot_path} is a valid robot articulation."
                        if self._robot_is_valid()
                        else "Select a valid robot articulation."
                    ),
                ),
                ValidationResult(
                    "elements",
                    bool(joints),
                    "Robot elements",
                    (
                        f"Found {len(joints)} joints and {len(links)} links."
                        if joints
                        else "No supported joints were found below the robot."
                    ),
                ),
                ValidationResult(
                    "engine",
                    engine_supported,
                    "Simulation engine",
                    (
                        f"{self.adapter.engine_label()} is configured."
                        if engine_supported
                        else "Select a supported simulation engine."
                    ),
                ),
                *await self._backend_validation_results(WorkflowStep.ROBOT),
            )
        if step == 1:
            errors = self._parameters_page.state.validation_errors()
            candidate_count = self._parameter_candidate_count()
            selected_count = len(self.adapter.spec.parameters.selected)
            return (
                ValidationResult(
                    "inventory",
                    bool(self._parameters_page.state.elements),
                    "Robot elements",
                    (
                        f"Found {len(self._parameters_page.state.elements)} configurable elements."
                        if self._parameters_page.state.elements
                        else "No configurable robot elements are available."
                    ),
                ),
                ValidationResult(
                    "included",
                    candidate_count > 0,
                    "Parameters included",
                    (
                        f"{candidate_count} parameters are included."
                        if candidate_count > 0
                        else "Include at least one parameter."
                    ),
                ),
                ValidationResult(
                    "bounds",
                    not errors,
                    "Parameter bounds",
                    (
                        "Every included parameter has valid Initial, Min, and Max values."
                        if not errors
                        else f"Correct invalid bounds for {', '.join(errors[:3])}."
                    ),
                ),
                ValidationResult(
                    "contract",
                    selected_count == candidate_count and selected_count > 0,
                    "Solver parameters",
                    (
                        f"{selected_count} parameters are ready for the solver."
                        if selected_count == candidate_count and selected_count > 0
                        else "The solver parameter list does not match the included values."
                    ),
                ),
                *await self._backend_validation_results(WorkflowStep.PARAMETERS),
            )
        if step == 2:
            # The checks describe the part of the recording the segments span, which may have changed since loading.
            self._update_motion_quality()
            results = (
                *(
                    ValidationResult(
                        result.key,
                        result.passed,
                        result.label,
                        result.message,
                    )
                    for result in motion_data_validation_results(self._motion_data_state)
                ),
                *await self._backend_validation_results(WorkflowStep.MOTION_DATA),
            )
            return results
        return ()

    def _build_validation_report(self) -> None:
        """Build the active step's Validation Check section.

        The section has the pass and fail counts, the result rows or a pending message in a resizable
        list, and the Validate button or the "Validated" badge.
        """
        self._validation_pending_label = None
        results = self._validation_reports.get(self._active_step, ())
        has_results = bool(results)
        passed = sum(result.passed for result in results)
        failed = len(results) - passed
        with ui.HStack(height=CONTROL_HEIGHT, spacing=SPACE_INLINE // 2):
            styled_label(
                "Validation Check",
                "Subsection Heading",
                width=0,
                height=CONTROL_HEIGHT,
                alignment=ui.Alignment.LEFT_CENTER,
            )
            ui.Spacer(width=ui.Fraction(1))
            with ui.VStack(width=16, height=CONTROL_HEIGHT, spacing=0):
                ui.Spacer(height=(CONTROL_HEIGHT - 16) // 2)
                ui.Image(
                    str(_COMPLETED_CHECKMARK_PATH),
                    width=16,
                    height=16,
                    fill_policy=ui.FillPolicy.PRESERVE_ASPECT_FIT,
                    alignment=ui.Alignment.CENTER,
                )
                ui.Spacer(height=(CONTROL_HEIGHT - 16) // 2)
            styled_label(
                f"Pass {passed if has_results else '--'}",
                "Body / Feature / Option / Value",
                width=48,
                height=CONTROL_HEIGHT,
                alignment=ui.Alignment.LEFT_CENTER,
                style={
                    "color": TEXT_SECONDARY,
                    "font_size": DESIGN.body_size,
                    "font": font_for_weight(DESIGN.body_weight),
                },
            )
            with ui.VStack(width=16, height=CONTROL_HEIGHT, spacing=0):
                ui.Spacer(height=(CONTROL_HEIGHT - 16) // 2)
                ui.Image(
                    str(_FAILED_CHECKMARK_PATH),
                    width=16,
                    height=16,
                    fill_policy=ui.FillPolicy.PRESERVE_ASPECT_FIT,
                    alignment=ui.Alignment.CENTER,
                )
                ui.Spacer(height=(CONTROL_HEIGHT - 16) // 2)
            styled_label(
                f"Fail {failed if has_results else '--'}",
                "Body / Feature / Option / Value",
                width=40,
                height=CONTROL_HEIGHT,
                alignment=ui.Alignment.LEFT_CENTER,
                style={
                    "color": TEXT_SECONDARY,
                    "font_size": DESIGN.body_size,
                    "font": font_for_weight(DESIGN.body_weight),
                },
            )
        semantic_gap("subsection_heading_to_content")
        displayed_rows = max(len(results), _VALIDATION_MINIMUM_ROWS)
        minimum_height = min(
            displayed_rows,
            _VALIDATION_MINIMUM_ROWS,
        ) * CONTROL_HEIGHT + (DESIGN.compact_list_vertical_inset * 2)
        maximum_height = displayed_rows * CONTROL_HEIGHT + (DESIGN.compact_list_vertical_inset * 2)
        default_height = minimum_height
        report_height = min(
            maximum_height,
            max(
                minimum_height,
                self._validation_report_heights.get(
                    self._active_step,
                    default_height,
                ),
            ),
        )
        self._validation_report_heights[self._active_step] = report_height
        resizable = maximum_height > minimum_height
        content_top_inset = max(
            0,
            DESIGN.compact_list_vertical_inset - _VALIDATION_CONTENT_OPTICAL_OFFSET,
        )
        content_bottom_inset = DESIGN.compact_list_vertical_inset * 2 - content_top_inset
        container = ui.VStack(
            height=(report_height + _VALIDATION_RESIZE_HANDLE_HEIGHT if resizable else report_height),
            spacing=0,
        )
        with container:
            report_frame = ui.ScrollingFrame(
                height=report_height,
                horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF,
                vertical_scrollbar_policy=(
                    ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED
                    if report_height < maximum_height
                    else ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF
                ),
                style={"ScrollingFrame": {"background_color": BG_FIELD}},
            )
            with report_frame:
                with ui.VStack(spacing=0):
                    ui.Spacer(height=content_top_inset)
                    if results:
                        for index, result in enumerate(results, start=1):
                            self._build_validation_result_row(index, result)
                    else:
                        ui.Spacer(height=CONTROL_HEIGHT)
                        self._build_validation_pending_row()
                        ui.Spacer(height=CONTROL_HEIGHT)
                    ui.Spacer(height=content_bottom_inset)
            if resizable:
                self._build_validation_resize_handle(
                    container,
                    report_frame,
                    minimum_height,
                    maximum_height,
                )
        semantic_gap("control_to_control")
        with ui.HStack(height=CONTROL_HEIGHT, spacing=0):
            ui.Spacer(width=ui.Fraction(1))
            if self._step_shows_validated(self._active_step):
                self._build_validated_button()
            else:
                validate_style = {selector: dict(values) for selector, values in BUTTON_STYLE.items()}
                for selector in ("Button.Label", "Button.Label:disabled"):
                    validate_style[selector]["font_size"] = 18
                    validate_style[selector]["font"] = font_for_weight("Medium")
                self._validate_button = ui.Button(
                    "Validating..." if self._validating_step == self._active_step else "Validate",
                    width=140,
                    height=CONTROL_HEIGHT,
                    enabled=self._can_start_validation(self._active_step),
                    clicked_fn=self._on_validate_clicked,
                    style=validate_style,
                )
            ui.Spacer(width=ui.Fraction(1))

    def _build_validation_pending_row(self) -> None:
        """Build the row shown before a report exists, with a play icon while the timeline hint applies."""
        message = self._validation_pending_message()
        with ui.HStack(height=CONTROL_HEIGHT, spacing=0):
            ui.Spacer(width=DESIGN.compact_list_horizontal_inset)
            show_play = (
                self._active_step == 2
                and self._motion_data_state.loaded
                and self._motion_data_state.loaded_end_time > self._motion_data_state.loaded_start_time
                and not self._motion_data_state.segment_timeline_played
            )
            if show_play:
                ui.Spacer(width=ui.Fraction(1))
            if show_play:
                with ui.VStack(width=18, height=CONTROL_HEIGHT, spacing=0):
                    ui.Spacer(height=(CONTROL_HEIGHT - 18) // 2)
                    ui.Image(
                        str(_ICON_DIR / "transportPlay.svg"),
                        width=18,
                        height=18,
                        fill_policy=ui.FillPolicy.PRESERVE_ASPECT_FIT,
                        opaque_for_mouse_events=False,
                    )
                    ui.Spacer(height=(CONTROL_HEIGHT - 18) // 2)
                ui.Spacer(width=SPACE_INLINE)
            self._validation_pending_label = styled_label(
                message,
                HELPER_TEXT_STYLE,
                width=430 if show_play else ui.Fraction(1),
                height=CONTROL_HEIGHT,
                alignment=ui.Alignment.LEFT_CENTER,
                elided_text=True,
                tooltip=message,
                style={"color": TEXT_MUTED},
            )
            if show_play:
                ui.Spacer(width=ui.Fraction(1))
            ui.Spacer(width=DESIGN.compact_list_horizontal_inset)

    def _validation_pending_message(self) -> str:
        """Return the text shown before a report exists: progress, a prompt to validate, or what is missing."""
        if self._validating_step == self._active_step:
            return f"Validating: {self._validating_stage}..." if self._validating_stage else _VALIDATING_MESSAGE
        if (
            self._active_step == 2
            and self._can_run_validation(2)
            and not self._motion_data_state.segment_timeline_played
        ):
            # A hint, not a requirement: the checks do not depend on playback.
            return "Play the Segment Timeline to preview the motion, then select Validate."
        if self._can_run_validation(self._active_step):
            return "Ready to validate. Select Validate to run the checks."
        if self._active_step == 0:
            return "Select a valid robot articulation to enable validation."
        if self._active_step == 1:
            return "Include at least one supported parameter to enable validation."
        if not self._motion_data_state.loaded:
            return "Load motion data to enable validation."
        return "Load motion data with a valid time range to enable validation."

    def _build_validation_result_row(
        self,
        index: int,
        result: ValidationResult,
    ) -> None:
        """Build one numbered report row with a pass or fail icon, the check's label, and its message."""
        with ui.HStack(height=CONTROL_HEIGHT, spacing=SPACE_INLINE // 2):
            ui.Spacer(width=DESIGN.compact_list_horizontal_inset)
            styled_label(
                f"{index}.",
                "Body / Feature / Option / Value",
                width=20,
                height=CONTROL_HEIGHT,
                alignment=ui.Alignment.LEFT_CENTER,
                style={
                    "color": TEXT_MUTED,
                    "font_size": DESIGN.body_size,
                    "font": font_for_weight(DESIGN.body_weight),
                },
            )
            with ui.VStack(width=18, height=CONTROL_HEIGHT, spacing=0):
                ui.Spacer(height=(CONTROL_HEIGHT - 18) // 2)
                ui.Image(
                    str(_COMPLETED_CHECKMARK_PATH if result.passed else _FAILED_CHECKMARK_PATH),
                    width=18,
                    height=18,
                    fill_policy=ui.FillPolicy.PRESERVE_ASPECT_FIT,
                    alignment=ui.Alignment.CENTER,
                )
                ui.Spacer(height=(CONTROL_HEIGHT - 18) // 2)
            title = f"{result.label}:"
            text = f"{title} {result.message}"
            styled_label(
                title,
                "Subsection Heading",
                width=0,
                height=CONTROL_HEIGHT,
                alignment=ui.Alignment.LEFT_CENTER,
                tooltip=text,
                style={
                    "color": TEXT_SECONDARY,
                },
            )
            ui.Spacer(width=SPACE_INLINE // 2)
            styled_label(
                result.message,
                "Body / Feature / Option / Value",
                width=ui.Fraction(1),
                height=CONTROL_HEIGHT,
                alignment=ui.Alignment.LEFT_CENTER,
                elided_text=True,
                tooltip=text,
                style={"color": TEXT_SECONDARY},
            )
            ui.Spacer(width=DESIGN.compact_list_horizontal_inset)

    def _build_validation_resize_handle(
        self,
        container: ui.VStack,
        report_frame: ui.ScrollingFrame,
        minimum_height: int,
        maximum_height: int,
    ) -> None:
        """Build the drag handle that resizes the validation report between its minimum and maximum height.

        Args:
            container: Layout that holds the report and the handle; resized together with the report.
            report_frame: Scrolling frame of the report rows.
            minimum_height: Smallest report height in pixels.
            maximum_height: Report height in pixels that shows every row.
        """
        dragging = {"active": False}

        def resize(screen_y: float) -> None:
            """Set the report height from the pointer's screen position and remember it for the active step."""
            height = int(
                min(
                    maximum_height,
                    max(
                        minimum_height,
                        float(screen_y) - float(report_frame.screen_position_y),
                    ),
                )
            )
            report_frame.height = ui.Pixel(height)
            report_frame.vertical_scrollbar_policy = (
                ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF
                if height >= maximum_height
                else ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED
            )
            container.height = ui.Pixel(height + _VALIDATION_RESIZE_HANDLE_HEIGHT)
            self._validation_report_heights[self._active_step] = height

        def start_drag(_x: float, y: float, button: int, _modifier: object) -> None:
            """Begin resizing on a left button press."""
            if button == 0:
                dragging["active"] = True
                resize(y)

        def continue_drag(_x: float, y: float, *_args: object) -> None:
            """Resize to the pointer position while a drag is active."""
            if dragging["active"]:
                resize(y)

        def stop_drag(*_args: object) -> None:
            """End the drag."""
            dragging["active"] = False

        with ui.ZStack(height=_VALIDATION_RESIZE_HANDLE_HEIGHT):
            handle = ui.InvisibleButton(
                identifier=f"validation_resize_handle_{self._active_step}",
                tooltip="Drag to resize the validation results.",
                opaque_for_mouse_events=True,
            )
            handle.set_mouse_pressed_fn(start_drag)
            handle.set_mouse_moved_fn(continue_drag)
            handle.set_mouse_released_fn(stop_drag)
            with ui.HStack(height=_VALIDATION_RESIZE_HANDLE_HEIGHT, spacing=0):
                ui.Spacer(width=ui.Fraction(1))
                with ui.VStack(width=48, height=_VALIDATION_RESIZE_HANDLE_HEIGHT, spacing=0):
                    ui.Spacer(height=2)
                    ui.Rectangle(
                        height=2,
                        opaque_for_mouse_events=False,
                        style={"background_color": TEXT_MUTED, "border_radius": 1},
                    )
                    ui.Spacer(height=2)
                ui.Spacer(width=ui.Fraction(1))

    def _robot_is_valid(self) -> bool:
        """Return whether the run specification's robot path is a robot articulation root on the open stage."""
        path = self.adapter.spec.simulation.robot_prim_path
        return self._is_valid_robot_prim_path(path)

    def _enforce_workflow_prerequisites(self) -> None:
        """Keep restored or stale progress behind the same live workflow gates."""
        if self._save_as_reopening:
            # Save As has closed the stage and is opening the saved file; the robot is back when it has.
            return
        if not self._robot_is_valid():
            self._invalidate_validation_from(0)
            self._active_step = 0
            return
        if self._active_step >= 2 and self._parameter_candidate_count() <= 0:
            self._invalidate_validation_from(1)
            self._active_step = 1
            return
        # A reload started from Solve, such as an applied command offset, keeps the step open.
        if self._active_step >= _SOLVE_STEP and not self._motion_data_state.loaded and self._motion_load_task is None:
            self._invalidate_validation_from(2)
            self._active_step = 2
            return
        if self._active_step >= _RESULTS_STEP and not self._results_available:
            self._active_step = _SOLVE_STEP

    def _auto_detect_robot_path(self) -> None:
        """Populate one unambiguous loaded robot without overriding valid input."""
        stage = omni.usd.get_context().get_stage()
        current = self.adapter.spec.simulation.robot_prim_path
        candidates = discover_robot_prim_paths(stage) if stage else []
        if self._is_valid_robot_prim_path(current):
            if len(candidates) == 1 and current.startswith(candidates[0].rstrip("/") + "/"):
                self.adapter.set_robot_prim_path(candidates[0])
            return
        if len(candidates) == 1:
            self.adapter.set_robot_prim_path(candidates[0])

    def _request_rebuild(self) -> None:
        """Schedule a window rebuild for the next frame, replacing a pending one."""
        if self._rebuild_task is not None:
            self._rebuild_task.cancel()
        self._rebuild_task = asyncio.ensure_future(self._rebuild_after_frame())
