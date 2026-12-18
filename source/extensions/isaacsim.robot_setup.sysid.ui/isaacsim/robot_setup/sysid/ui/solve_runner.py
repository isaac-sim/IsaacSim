# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Connect the workflow steps to the SysID backend.

The pages stay presentation-only; this module turns the backend's preflight, Check,
run, and report APIs into the models they render: the findings each setup step reports
when it is validated, the readiness check on Solve, the solve itself, and the results.

The preflight, the segmentation, the Check, and the simulation setup read the USD stage, so
they run on the Kit main thread and each of them blocks it. They are written as stages: a
generator names a stage before it runs it, and :func:`run_stages` gives the window frames to
draw that name, and to deliver a Cancel press or a setup change, before the stage starts.
"""

from __future__ import annotations

import asyncio
from collections.abc import Callable, Generator, Sequence
from pathlib import Path
from typing import Any, TypeVar

import carb
import omni.kit.app
from isaacsim.robot_setup.sysid.contracts.actuator_compatibility import SIMULATION_ENGINE_ISAAC_SIM
from isaacsim.robot_setup.sysid.contracts.trajectory import TrajectoryDataset
from isaacsim.robot_setup.sysid.execution import run_sysid
from isaacsim.robot_setup.sysid.host.check_report import build_sysid_check_report
from isaacsim.robot_setup.sysid.host.controller import SysIdPreparedRun, SysIdRunController
from isaacsim.robot_setup.sysid.host.preflight import (
    PREFLIGHT_SECTION_OUTPUTS,
    PREFLIGHT_SECTION_PARAMETERS,
    PREFLIGHT_SECTION_RESIDUALS,
    PREFLIGHT_SECTION_ROBOT,
    PREFLIGHT_SECTION_SIMULATION,
    PREFLIGHT_SECTION_SOLVER,
    PREFLIGHT_SECTION_TELEMETRY,
    PREFLIGHT_SECTION_TIMELINE,
    preflight_sysid_run_spec,
)
from isaacsim.robot_setup.sysid.host.run_report import export_sysid_run_report
from isaacsim.robot_setup.sysid.host.session import SysIdRunResult
from isaacsim.robot_setup.sysid.ingest.trajectory_segments import ChunkValidationMetric
from isaacsim.robot_setup.sysid.run_spec import SysIdRunSpec
from isaacsim.robot_setup.sysid.run_spec_paths import default_run_output_path
from isaacsim.robot_setup.sysid.runtimes.kit_services import ensure_required_runtime_extensions_async
from isaacsim.robot_setup.sysid.schema_validation import validate_sysid_run_spec_payload

from .check_suggestions import SUGGESTION_KIND_FEEDFORWARD, extract_check_suggestions
from .results_page import ParameterResult, ResultsOutcome, ResultsPageState, ValidationEvidence, confidence_text
from .solve_readiness import FindingKind, ReadinessFinding, ReadinessReport, WorkflowStep, distinct_findings

ProgressCallback = Callable[[float, str], None]
_EXTENSION_ROOT = Path(__file__).resolve().parents[4]
IterationCallback = Callable[[int, float], None]
_Result = TypeVar("_Result")

# Stages of checking a setup and preparing its solve, as they are named in the window.
STAGE_PREFLIGHT = "preflight"
STAGE_SEGMENTS = "motion data segments"
STAGE_CHECK = "data and identifiability"
STAGE_SIMULATION = "simulation setup"
# Frames a stage name is given to draw before the stage blocks the UI thread.
STAGE_DRAW_FRAMES = 2


class StagesAbandonedError(Exception):
    """The result of a staged computation stopped being wanted while the window was drawing."""


async def run_stages(
    stages: Generator[str, None, _Result],
    on_stage: Callable[[str], None],
    wanted: Callable[[], bool] = lambda: True,
) -> _Result:
    """Run a staged computation on the Kit event loop, drawing each stage name before its stage blocks.

    Every stage still runs on the Kit main thread, which USD and physics require. The frames
    between two stages repaint the window and deliver input, so ``wanted`` is asked after them.

    Args:
        stages: Generator that yields the name of each stage before running it.
        on_stage: Shows the name of the stage that is about to run.
        wanted: Returns whether the result is still wanted.

    Returns:
        What the generator returns.

    Raises:
        StagesAbandonedError: ``wanted`` returned False; the stages after that did not run.
    """
    app = omni.kit.app.get_app()
    try:
        while True:
            try:
                name = next(stages)
            except StopIteration as finished:
                return finished.value
            on_stage(name)
            for _ in range(STAGE_DRAW_FRAMES):
                await app.next_update_async()
            if not wanted():
                raise StagesAbandonedError(f"Stopped before {name}.")
    finally:
        stages.close()


def requires_playing_timeline(spec: SysIdRunSpec) -> bool:
    """Return whether the selected engine rolls out on the PhysX timeline.

    Args:
        spec: Run specification being solved.

    Returns:
        True for Isaac Sim rollouts that are not stepped offline.
    """
    return spec.simulation.engine == SIMULATION_ENGINE_ISAAC_SIM and not spec.simulation.offline_stepping


# Workflow step that edits each part of the run specification, and the name a finding about it is shown under.
_SECTION_OWNERS = {
    PREFLIGHT_SECTION_ROBOT: (WorkflowStep.ROBOT, "Robot setup"),
    PREFLIGHT_SECTION_SIMULATION: (WorkflowStep.ROBOT, "Simulation settings"),
    PREFLIGHT_SECTION_PARAMETERS: (WorkflowStep.PARAMETERS, "Parameter compatibility"),
    PREFLIGHT_SECTION_TELEMETRY: (WorkflowStep.MOTION_DATA, "Motion data"),
    PREFLIGHT_SECTION_RESIDUALS: (WorkflowStep.MOTION_DATA, "Residual signals"),
    PREFLIGHT_SECTION_SOLVER: (WorkflowStep.SOLVE, "Solver settings"),
    PREFLIGHT_SECTION_OUTPUTS: (WorkflowStep.SOLVE, "Outputs"),
    PREFLIGHT_SECTION_TIMELINE: (WorkflowStep.SOLVE, "Timeline"),
}
_CHECK_TITLE = "Data and identifiability"


def readiness_stages(
    spec: SysIdRunSpec,
    *,
    stage: Any,
    trajectory: TrajectoryDataset | None,
    timeline_playing: bool,
    through_step: WorkflowStep = WorkflowStep.SOLVE,
) -> Generator[str, None, ReadinessReport]:
    """Run the backend preflight and Check in stages and express them as readiness findings.

    Preflight errors and Check blockers block the solve, matching the gate the run itself enforces.
    The Check reads the chunks the controller builds for the solve, segmented and resampled the
    same way, so readiness and the solve cannot disagree about the data.
    Each finding names the workflow step that owns it. A setup step validates the setup as far
    as itself: findings owned by later steps are left out, because those steps are not
    configured yet, and the Check runs once the motion data is part of what is validated.

    Args:
        spec: Run specification to check.
        stage: Open USD stage containing the robot.
        trajectory: Loaded telemetry, when there is any.
        timeline_playing: Whether the Kit timeline is playing.
        through_step: Last workflow step whose findings are reported.

    Yields:
        The name of each stage, before the stage runs.

    Returns:
        Findings and, when the Check found the setup solvable, what will be solved.
    """
    findings: list[ReadinessFinding] = []
    yield STAGE_PREFLIGHT
    preflight = preflight_sysid_run_spec(
        spec,
        stage=stage,
        trajectory=trajectory,
        timeline_playing=timeline_playing or not requires_playing_timeline(spec),
    )
    for index, issue in enumerate(preflight.issues):
        step, title = _SECTION_OWNERS.get(issue.section, (WorkflowStep.SOLVE, "Preflight"))
        if step > through_step:
            continue
        blocking = issue.severity == "error"
        findings.append(
            ReadinessFinding(
                f"preflight_{'error' if blocking else 'warning'}_{index}",
                FindingKind.BLOCKING_ERROR if blocking else FindingKind.ACTIONABLE_WARNING,
                title,
                issue.message,
                step=step,
            )
        )
    blocked = any(finding.kind is FindingKind.BLOCKING_ERROR for finding in findings)
    if blocked or trajectory is None or through_step < WorkflowStep.MOTION_DATA:
        return ReadinessReport(distinct_findings(findings))

    yield STAGE_SEGMENTS
    try:
        train_chunks, validation_chunks, _diagnostics = SysIdRunController(spec).build_rollout_chunks(stage, trajectory)
    except ValueError as error:
        # The solve would fail on the same segmentation or resampling error.
        findings.append(
            ReadinessFinding(
                "rollout_chunks_error",
                FindingKind.BLOCKING_ERROR,
                "Motion data",
                str(error),
                step=WorkflowStep.MOTION_DATA,
            )
        )
        return ReadinessReport(distinct_findings(findings))
    yield STAGE_CHECK
    report = build_sysid_check_report(
        spec,
        stage=stage,
        trajectory=trajectory,
        train_chunks=train_chunks,
        validation_chunks=validation_chunks,
    )
    decision = report.decision()
    for suggestion in extract_check_suggestions(report):
        findings.append(
            ReadinessFinding(
                f"suggestion_{suggestion.kind}",
                FindingKind.ACTIONABLE_WARNING,
                suggestion.title,
                suggestion.detail,
                suggestion=suggestion,
                # Feedforward is a controller setting on the Robot step; the alignment is on Motion Data.
                step=(
                    WorkflowStep.ROBOT if suggestion.kind == SUGGESTION_KIND_FEEDFORWARD else WorkflowStep.MOTION_DATA
                ),
            )
        )
    for index, reason in enumerate(decision.blockers):
        findings.append(
            ReadinessFinding(
                f"check_blocker_{index}",
                FindingKind.BLOCKING_ERROR,
                _CHECK_TITLE,
                reason,
                step=WorkflowStep.MOTION_DATA,
            )
        )
    for index, reason in enumerate(decision.warnings):
        findings.append(
            ReadinessFinding(
                f"check_warning_{index}",
                FindingKind.ACTIONABLE_WARNING,
                _CHECK_TITLE,
                reason,
                step=WorkflowStep.MOTION_DATA,
            )
        )
    summary = (
        f"{len(train_chunks)} training and {len(validation_chunks)} validation segment(s)."
        if decision.can_execute
        else ""
    )
    return ReadinessReport(distinct_findings(findings), summary)


def preparation_stages(
    spec: SysIdRunSpec,
    *,
    stage: Any,
    trajectory: TrajectoryDataset,
    timeline_playing: bool,
) -> Generator[str, None, SysIdPreparedRun]:
    """Prepare a solve in stages, running the controller's gates in its order.

    The preflight and the Check are built here, one stage each, and handed to the controller,
    which enforces them before it acquires the simulation: preflight errors, the segments, the
    Check decision, and only then the bridge. Nothing is written to the stage before the last
    stage has run.

    Args:
        spec: Run specification to solve.
        stage: Open USD stage containing the robot.
        trajectory: Loaded telemetry.
        timeline_playing: Whether the Kit timeline is playing.

    Yields:
        The name of each stage, before the stage runs.

    Returns:
        The prepared run.

    Raises:
        ValueError: Preflight reported an error, or the segments cannot be built or resampled.
        SysIdCheckBlockedError: The Check decision blocks the solve.
    """
    controller = SysIdRunController(spec)
    yield STAGE_PREFLIGHT
    preflight = controller.preflight(stage=stage, trajectory=trajectory, timeline_playing=timeline_playing)
    preflight.raise_for_errors()
    yield STAGE_SEGMENTS
    train_chunks, validation_chunks, _diagnostics = controller.build_rollout_chunks(stage, trajectory)
    yield STAGE_CHECK
    check_report = build_sysid_check_report(
        spec,
        stage=stage,
        trajectory=trajectory,
        train_chunks=train_chunks,
        validation_chunks=validation_chunks,
    )
    _log_check_summary(check_report)
    yield STAGE_SIMULATION
    # The controller segments and resamples again, to the same chunks, and keeps their diagnostics.
    return controller.prepare(
        stage,
        trajectory=trajectory,
        timeline_playing=timeline_playing,
        preflight=preflight,
        check_report=check_report,
    )


def _log_check_summary(report: Any) -> None:
    """Write the Check summary to the Kit log, as the controller does for a Check it builds."""
    for line in report.summary_lines():
        if "[warning]" in line or "[error]" in line:
            carb.log_warn(f"SysId check: {line}")
        else:
            carb.log_info(f"SysId check: {line}")


class SolveRunner:
    """Prepare and run one solve at a time, keeping the last run for Results and export."""

    def __init__(self) -> None:
        self._prepared: SysIdPreparedRun | None = None
        self._cancel_requested = False
        self.last_spec: SysIdRunSpec | None = None
        self.last_prepared: SysIdPreparedRun | None = None
        self.last_result: SysIdRunResult | None = None

    async def run(
        self,
        spec: SysIdRunSpec,
        *,
        stage: Any,
        trajectory: TrajectoryDataset,
        timeline_playing: bool,
        on_progress: ProgressCallback,
        on_iteration: IterationCallback,
    ) -> SysIdRunResult:
        """Prepare and execute a solve, writing the selected parameters as the spec requests.

        Args:
            spec: Run specification to solve; it is not modified.
            stage: Open USD stage containing the robot.
            trajectory: Loaded telemetry.
            timeline_playing: Whether the Kit timeline is playing.
            on_progress: Receives a completion fraction and a status message.
            on_iteration: Receives the iteration number and its cost after each optimizer iteration.

        Returns:
            The run result. When cancellation was requested after the last rollout, the result
            has ``cancelled`` set and nothing was written to the stage.

        Raises:
            asyncio.CancelledError: If cancellation was requested before the solve started,
                including between two stages of its preparation, or interrupted a rollout.
        """
        self._cancel_requested = False
        self.last_spec = SysIdRunSpec.from_dict(spec.to_dict())
        self.last_prepared = None
        self.last_result = None
        spec = self.last_spec
        if spec.outputs.export_provenance_sidecar and not spec.outputs.provenance_path:
            # The backend skips a sidecar that has no destination, so name the one next to the run report.
            root_layer = stage.GetRootLayer() if hasattr(stage, "GetRootLayer") else None
            stage_path = str(root_layer.identifier) if root_layer is not None else ""
            spec.outputs.provenance_path = str(default_provenance_path(spec, stage_path))

        on_progress(0.0, "Enabling runtime support.")
        await ensure_required_runtime_extensions_async(spec.simulation)
        if self._cancel_requested:
            # The session clears optimizer cancellation when it starts, so stop before preparing.
            raise asyncio.CancelledError("The solve was cancelled before it started.")

        # Preparation repeats the preflight and Check on the same chunks as the readiness check,
        # so a stale readiness check cannot start a blocked solve. Each stage blocks the UI thread,
        # so its name draws and a Cancel press arrives before it starts.
        try:
            prepared = await run_stages(
                preparation_stages(spec, stage=stage, trajectory=trajectory, timeline_playing=timeline_playing),
                lambda name: on_progress(0.0, f"Preparing the solve: {name}..."),
                lambda: not self._cancel_requested,
            )
        except StagesAbandonedError:
            # The simulation is acquired by the last stage, so nothing was prepared or written.
            raise asyncio.CancelledError("The solve was cancelled before it started.") from None
        self._prepared = prepared
        self.last_prepared = prepared

        def _iteration(status: Any) -> None:
            """Forward the iteration number and cost of an optimizer status to the caller."""
            on_iteration(int(status.iteration), float(status.cost))

        def _progress(label: str, fraction: float) -> None:
            """Forward backend progress to the caller, which takes the fraction before the label."""
            on_progress(fraction, label)

        try:
            result = await run_sysid(
                spec,
                on_iteration=_iteration,
                on_progress=_progress,
                prepared_run=prepared,
                instance_local_writeback=True,
            )
        finally:
            self._prepared = None
        self.last_result = result
        return result

    def cancel(self) -> None:
        """Ask the running optimizer to stop at its next iteration."""
        self._cancel_requested = True
        if self._prepared is not None:
            self._prepared.optimizer.request_cancel()

    def export_report(self, path: str | Path) -> Path:
        """Write the run report and validation plots for the last completed solve.

        Args:
            path: Report JSON path.

        Returns:
            The written report path.

        Raises:
            ValueError: If no solve has completed.
        """
        if self.last_spec is None or self.last_prepared is None or self.last_result is None:
            raise ValueError("Run a solve before exporting a report.")
        path = Path(path).expanduser()
        export_sysid_run_report(
            path,
            spec=self.last_spec,
            prepared=self.last_prepared,
            result=self.last_result,
            schema_issues=validate_sysid_run_spec_payload(self.last_spec.to_dict()),
            telemetry_quality=self.last_prepared.telemetry_quality,
            validation_artifact_dir=path.parent,
        )
        return path


def export_run_spec(spec: SysIdRunSpec, path: str | Path) -> Path:
    """Write a run specification as JSON, reusable with the headless solve tool.

    Args:
        spec: Run specification to write.
        path: Run-spec JSON path.

    Returns:
        The written run-spec path.
    """
    path = Path(path).expanduser()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(spec.to_json(), encoding="utf-8")
    return path


def _default_output_path(spec: SysIdRunSpec, stage_path: str, name: str) -> Path:
    """Return the default output path for a run file, redirected to the home folder when it is not a user location.

    The home folder is used when the default is a relative path or lies inside this extension.
    """
    path = default_run_output_path(spec, stage_path, name)
    if path.is_absolute() and _EXTENSION_ROOT not in path.resolve().parents:
        return path
    # The bundled sample recording lives inside the extension, and a setup without telemetry or a
    # saved stage has no folder of its own; neither is a place for a user's results.
    return Path.home() / path.name


def default_report_path(spec: SysIdRunSpec, stage_path: str = "") -> Path:
    """Place the run report beside the telemetry, or beside a file-backed stage when there is no telemetry.

    The report goes to the home folder instead when the telemetry is the bundled sample
    recording, which lives inside the extension, or when the run has neither a telemetry
    path nor a saved stage.

    Args:
        spec: Run specification whose telemetry source is used.
        stage_path: Root layer path of the open stage.

    Returns:
        Report JSON path.
    """
    return _default_output_path(spec, stage_path, "sysid_report.json")


def default_provenance_path(spec: SysIdRunSpec, stage_path: str = "") -> Path:
    """Place the provenance sidecar next to the run report.

    Args:
        spec: Run specification whose telemetry source is used.
        stage_path: Root layer path of the open stage.

    Returns:
        Provenance JSON path.
    """
    return _default_output_path(spec, stage_path, "sysid_provenance.json")


def default_run_spec_path(spec: SysIdRunSpec, stage_path: str = "") -> Path:
    """Place the exported run specification next to the run report.

    Args:
        spec: Run specification whose telemetry source is used.
        stage_path: Root layer path of the open stage.

    Returns:
        Run-spec JSON path.
    """
    return _default_output_path(spec, stage_path, "sysid_run_spec.json")


def _format_value(value: float) -> str:
    """Format a parameter value with five significant digits."""
    return f"{value:.5g}"


def _validation_evidence(
    metrics: Sequence[ChunkValidationMetric], validation_source: str
) -> tuple[ValidationEvidence, ...]:
    """Return the Results rows that name the validation source and each chunk's position and velocity RMSE."""
    if not metrics:
        return (ValidationEvidence("Validation", "No validation chunks were configured."),)
    rows = [
        ValidationEvidence(
            "Source",
            "Held-out validation" if validation_source == "configured_chunks" else "Training-data replay",
        )
    ]
    for metric in metrics:
        rows.append(
            ValidationEvidence(
                metric.name,
                f"Position RMSE {metric.position_rmse:.3e}, velocity RMSE {metric.velocity_rmse:.3e}",
            )
        )
    return tuple(rows)


def results_state(
    outcome: ResultsOutcome,
    *,
    prepared: SysIdPreparedRun | None = None,
    result: SysIdRunResult | None = None,
) -> ResultsPageState:
    """Build the Results page model from a finished solve.

    Args:
        outcome: How the solve ended.
        prepared: Prepared run, used for parameter names and authored values.
        result: Completed run result, when the solve completed.

    Returns:
        Results page state.
    """
    if result is None or prepared is None:
        return ResultsPageState(outcome=outcome)
    config = prepared.config
    final = result.selected_status
    authored = getattr(config, "theta_authored_initial", None)
    initial = (authored if authored is not None else config.theta_initial).detach().cpu().tolist()
    final_theta = [float(value) for value in final.theta]
    confidence = {
        int(entry.get("index", -1)): entry for entry in (result.parameter_confidence or {}).get("entries", []) or []
    }
    parameters = []
    for index, entry in enumerate(config.param_entries):
        try:
            name = entry.display_name(config.trajectory.num_joints)
        except Exception:  # noqa: BLE001
            name = str(entry.param_type)
        before, after = float(initial[index]), final_theta[index]
        row = confidence.get(index)
        verdict = confidence_text(row.get("verdict", "unknown")) if row else "Not estimated"
        if row and row.get("at_noise_floor"):
            verdict += "; at noise floor"
        parameters.append(
            ParameterResult(name, _format_value(before), _format_value(after), f"{after - before:+.3g}", verdict)
        )
    return ResultsPageState(
        outcome=outcome,
        final_cost=f"{final.cost:.6e}",
        validation_evidence=_validation_evidence(result.tuned_validation_metrics, result.validation_artifact_source),
        parameters=tuple(parameters),
    )
