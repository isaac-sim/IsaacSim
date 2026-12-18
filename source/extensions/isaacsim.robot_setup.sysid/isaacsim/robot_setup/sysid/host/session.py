# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Async optimization session: owns the run loop, USD writes, provenance, and bridge cleanup."""

from __future__ import annotations

import asyncio
from collections.abc import Callable
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import TYPE_CHECKING

import carb

from ..calibration.optimizers.optimizer_base import OptimizationIterationStatus, OptimizerConfig
from ..contracts.rollout_result import SysIdRolloutPlotData
from ..ingest.trajectory_segments import (
    DEFAULT_VALIDATION_ABSOLUTE_CHANGE_THRESHOLD,
    DEFAULT_VALIDATION_RELATIVE_CHANGE_THRESHOLD,
    ChunkValidationMetric,
    TelemetryChunkRunSpec,
    TrajectoryChunk,
    build_validation_comparison,
)
from .authoring import RunAuthoring, RunAuthoringOptions, RunAuthoringResult
from .check_report import SysIdCheckBlockedError
from .controller import SysIdPreparedRun

if TYPE_CHECKING:
    from ..calibration.rollout_evaluator import RolloutEvaluator

IterationCallback = Callable[[OptimizationIterationStatus], None]
ProgressCallback = Callable[[str, float], None]


class RunState(Enum):  # noqa: D101
    """Lifecycle state of a SysID run session."""

    IDLE = auto()
    RUNNING = auto()
    CANCELLED = auto()
    DONE = auto()
    ERROR = auto()


@dataclass
class SysIdRunResult:
    """Everything produced by one optimization session.

    ``untuned_*`` is the replay of the values authored at launch and ``tuned_*`` the
    replay of the selected candidate. A cancelled run returns its best candidate for
    display with ``cancelled`` set and nothing written.
    """

    final_status: OptimizationIterationStatus
    selected_status: OptimizationIterationStatus
    selected_status_source: str
    last_accepted_status: OptimizationIterationStatus | None = None
    untuned_validation_metrics: list[ChunkValidationMetric] = field(default_factory=list)
    untuned_validation_rollouts: list[SysIdRolloutPlotData] = field(default_factory=list)
    tuned_validation_metrics: list[ChunkValidationMetric] = field(default_factory=list)
    tuned_validation_rollouts: list[SysIdRolloutPlotData] = field(default_factory=list)
    validation_comparison: dict = field(default_factory=dict)
    validation_artifact_source: str = "configured_chunks"
    parameters_written: bool = False
    live_parameters_applied: bool = False
    provenance_path: str = ""
    #: A stop was requested before authoring, so no parameter or provenance was written.
    cancelled: bool = False
    validation_render_path: str = ""
    validation_render_skipped_reason: str = ""
    #: `ParameterConfidenceReport.to_dict()` payload (empty when estimation is off/skipped).
    parameter_confidence: dict = field(default_factory=dict)


class SysIdRunSession:
    """Executes a prepared SysID run asynchronously.

    The session owns:
    - the optimizer run loop
    - USD parameter write-back
    - validation chunk evaluation
    - provenance authoring
    - bridge cleanup

    A stop requested through :meth:`cancel` or the optimizer never reaches the stage:
    the run either raises ``asyncio.CancelledError`` or returns a result marked
    ``cancelled`` without authoring parameters or provenance.

    The caller supplies lightweight callbacks to push progress to the UI.

    Args:
        prepared_run: Constructor value for ``prepared_run``.
        apply_params_to_usd: Constructor value for ``apply_params_to_usd``.
        write_usd_provenance: Constructor value for ``write_usd_provenance``.
        export_provenance_sidecar: Constructor value for ``export_provenance_sidecar``.
        provenance_sidecar_path: Constructor value for ``provenance_sidecar_path``.
        remove_clones_after_run: Constructor value for ``remove_clones_after_run``.
        robot_path: Constructor value for ``robot_path``.
        validation_relative_change_threshold: Relative RMSE change required for a comparison verdict.
        validation_absolute_change_threshold: Absolute RMSE change required for a comparison verdict.
        compute_parameter_confidence: Constructor value for ``compute_parameter_confidence``.
        parameter_confidence_rollout_budget: Constructor value for ``parameter_confidence_rollout_budget``.
        instance_local_writeback: Author accepted parameters as overrides in the open stage root.
        ignore_check_blockers: Solve even when the prepared run's Check decision has blockers.
    """

    def __init__(
        self,
        prepared_run: SysIdPreparedRun,
        *,
        apply_params_to_usd: bool = True,
        write_usd_provenance: bool = True,
        export_provenance_sidecar: bool = False,
        provenance_sidecar_path: str = "",
        remove_clones_after_run: bool = True,
        robot_path: str = "",
        validation_relative_change_threshold: float = DEFAULT_VALIDATION_RELATIVE_CHANGE_THRESHOLD,
        validation_absolute_change_threshold: float = DEFAULT_VALIDATION_ABSOLUTE_CHANGE_THRESHOLD,
        compute_parameter_confidence: bool = True,
        parameter_confidence_rollout_budget: int = 2_000_000,
        instance_local_writeback: bool = False,
        ignore_check_blockers: bool = False,
    ) -> None:
        self._prepared = prepared_run
        self._ignore_check_blockers = bool(ignore_check_blockers)
        self._apply_params_to_usd = apply_params_to_usd
        self._write_usd_provenance = write_usd_provenance
        self._export_provenance_sidecar = export_provenance_sidecar
        self._provenance_sidecar_path = provenance_sidecar_path
        self._remove_clones = remove_clones_after_run
        self._robot_path = robot_path
        self._validation_relative_change_threshold = float(validation_relative_change_threshold)
        self._validation_absolute_change_threshold = float(validation_absolute_change_threshold)
        self._compute_parameter_confidence = bool(compute_parameter_confidence)
        self._parameter_confidence_budget = int(parameter_confidence_rollout_budget)
        self._instance_local_writeback = bool(instance_local_writeback)
        self._state = RunState.IDLE

    @property
    def state(self) -> RunState:  # noqa: D102
        return self._state

    def cancel(self) -> None:  # noqa: D102
        self._prepared.optimizer.request_cancel()

    def _enforce_check_decision(self) -> None:
        """Refuse to solve when the prepared Check decision has blockers, unless ignored.

        Prepared runs without a Check report are not gated.

        Raises:
            SysIdCheckBlockedError: The Check decision blocks execution and blockers are not ignored.
        """
        report = getattr(self._prepared, "check_report", None)
        if report is None:
            return
        decision = report.decision()
        for warning in decision.warnings:
            carb.log_warn(f"SysId check: {warning}")
        if decision.can_execute:
            return
        if self._ignore_check_blockers:
            carb.log_warn(
                "SysId: solving despite Check blockers because solver.ignore_check_blockers is set: "
                + "; ".join(decision.blockers)
            )
            return
        raise SysIdCheckBlockedError(decision)

    async def run_async(
        self,
        on_iteration: IterationCallback | None = None,
        on_progress: ProgressCallback | None = None,
    ) -> SysIdRunResult:
        """Run optimization and all post-opt steps. Returns when complete.

        Raises ``asyncio.CancelledError`` when a stop request interrupts a rollout,
        any other exception on failure. A stop requested after the last rollout
        returns the result with ``cancelled`` set and skips authoring. Bridge
        cleanup always runs in ``finally``.

        Args:
            on_iteration: Optional iteration callback.
            on_progress: Optional progress callback.

        Returns:
            Completed run result with selected parameters and validation artifacts.
        """
        if self._state != RunState.IDLE:
            raise RuntimeError("SysIdRunSession may only be used once.")

        self._state = RunState.RUNNING
        prepared = self._prepared
        config = prepared.config
        optimizer = prepared.optimizer
        last_accepted: OptimizationIterationStatus | None = None
        authoring = RunAuthoring(
            prepared,
            RunAuthoringOptions(
                apply_params_to_usd=self._apply_params_to_usd,
                write_usd_provenance=self._write_usd_provenance,
                export_provenance_sidecar=self._export_provenance_sidecar,
                provenance_sidecar_path=self._provenance_sidecar_path,
                robot_path=self._robot_path,
                instance_local_writeback=self._instance_local_writeback,
            ),
        )
        writeback_bridge: object | None = None
        authored_theta: object | None = None

        def track_iteration(status: OptimizationIterationStatus) -> None:
            """Remember the latest accepted iteration after the initial one and forward the status to the caller."""
            nonlocal last_accepted
            if status.accepted and int(status.iteration) > 0:
                last_accepted = status
            if on_iteration is not None:
                on_iteration(status)

        try:
            optimizer.reset_cancel()
            self._enforce_check_decision()
            # Replay and analysis reuse the optimizer's evaluator, runtime and caches.
            evaluator = optimizer.get_evaluator()
            validation_chunks = list(getattr(prepared, "validation_chunks", []) or [])
            validation_source = "configured_chunks"
            if not validation_chunks:
                # Without a holdout the comparison replays the training data and is labelled as such.
                validation_chunks = _training_replay_validation_chunks(prepared)
                if validation_chunks:
                    validation_source = "training_chunks_fallback"

            authored_theta = getattr(prepared, "theta_authored_initial", None)
            if authored_theta is None:
                authored_theta = getattr(config, "theta_authored_initial", None)
            if authored_theta is None:
                authored_theta = getattr(config, "theta_initial", None)
            final = await optimizer.run_async(
                config,
                on_iteration=track_iteration,
                on_progress=on_progress,
            )
            selected, selected_source = _select_status_for_outputs(config, final, last_accepted)

            # Gradient work is finished: drop the differentiable bridge's captured
            # CUDA graphs, tapes, and per-substep buffers before the forward-only
            # validation replay and confidence batch (which needs a fresh
            # multi-world context and otherwise OOMs on 16 GB cards).
            writeback_bridge = optimizer.get_bridge()
            release_fn = getattr(writeback_bridge, "release_rollout_memory", None)
            if callable(release_fn):
                try:
                    release_fn()
                except Exception as exc:
                    carb.log_warn(f"SysId: could not release solve rollout memory: {exc}")

            tuned_validation_metrics: list[ChunkValidationMetric] = []
            tuned_validation_rollouts: list[SysIdRolloutPlotData] = []
            untuned_validation_metrics: list[ChunkValidationMetric] = []
            untuned_validation_rollouts: list[SysIdRolloutPlotData] = []
            if validation_chunks and authored_theta is not None:
                (
                    untuned_validation_metrics,
                    untuned_validation_rollouts,
                    tuned_validation_metrics,
                    tuned_validation_rollouts,
                ) = await _evaluate_validation_pair(
                    evaluator,
                    config,
                    validation_chunks,
                    authored_theta,
                    selected.theta,
                    validation_source=validation_source,
                    on_progress=on_progress,
                )
            elif validation_chunks:
                tuned_validation_metrics, tuned_validation_rollouts = await _evaluate_tuned_validation(
                    evaluator,
                    config,
                    validation_chunks,
                    selected.theta,
                    validation_source=validation_source,
                    on_progress=on_progress,
                )
            validation_comparison = build_validation_comparison(
                untuned_validation_metrics,
                tuned_validation_metrics,
                relative_change_threshold=self._validation_relative_change_threshold,
                absolute_change_threshold=self._validation_absolute_change_threshold,
                source=validation_source,
                holdout=validation_source == "configured_chunks",
            )

            # Diagnostic only; failures degrade to an empty payload. Run this
            # before durable USD writes so cancellation cannot leave parameters
            # applied to a run that never completed.
            confidence_payload: dict = {}
            if self._compute_parameter_confidence and config.param_entries:
                confidence_chunks = validation_chunks or list(prepared.train_chunks)
                chunk_source = "validation_chunks" if validation_chunks else "train_chunks_fallback"
                try:
                    from ..calibration.analysis import build_parameter_confidence_report

                    confidence_report = await build_parameter_confidence_report(
                        evaluator,
                        config,
                        confidence_chunks,
                        [float(value) for value in selected.theta],
                        max_rollout_sample_budget=self._parameter_confidence_budget,
                        on_progress=on_progress,
                    )
                    confidence_report.chunk_source = chunk_source
                    confidence_payload = confidence_report.to_dict()
                    for line in confidence_report.summary_lines():
                        carb.log_info(f"SysId confidence: {line}")
                except Exception as exc:
                    carb.log_warn(f"SysId: parameter confidence estimation failed: {exc}")

            # Evaluated here, ahead of the durable write, so that refusing the
            # write on a regression only needs a run-spec flag at this point.
            # The verdict is advisory today and never blocks the write.
            regressed_channels = _validation_regression_channels(validation_comparison)
            if regressed_channels:
                carb.log_warn(
                    f"SysId: accepted parameters regress validation channel(s) {', '.join(regressed_channels)} "
                    "against the authored baseline; continuing because regression gating is advisory."
                )

            # A stop requested after the last rollout check still ends the run as cancelled:
            # the best candidate is returned for display, and nothing is written.
            cancelled = bool(evaluator.cancel_requested)
            if cancelled:
                carb.log_warn("SysId: run cancelled before authoring; parameters and provenance were not written.")
                authored = RunAuthoringResult(False, False, "")
            else:
                authored = authoring.author(
                    selected, writeback_bridge, authored_theta, tuned_validation_metrics, validation_comparison
                )

            self._state = RunState.CANCELLED if cancelled else RunState.DONE
            return SysIdRunResult(
                final_status=final,
                selected_status=selected,
                selected_status_source=selected_source,
                last_accepted_status=last_accepted,
                untuned_validation_metrics=untuned_validation_metrics,
                untuned_validation_rollouts=untuned_validation_rollouts,
                tuned_validation_metrics=tuned_validation_metrics,
                tuned_validation_rollouts=tuned_validation_rollouts,
                validation_comparison=validation_comparison,
                validation_artifact_source=validation_source,
                parameters_written=authored.parameters_written,
                live_parameters_applied=authored.live_parameters_applied,
                provenance_path=authored.provenance_path,
                parameter_confidence=confidence_payload,
                cancelled=cancelled,
            )

        except asyncio.CancelledError:
            authoring.rollback("cancellation")
            self._state = RunState.CANCELLED
            raise
        except Exception:
            authoring.rollback("failure")
            self._state = RunState.ERROR
            raise
        finally:
            try:
                await optimizer.cleanup_bridge_async(remove_clones=self._remove_clones)
            except Exception as exc:
                carb.log_warn(f"SysId: bridge cleanup failed: {exc}")


def _select_status_for_outputs(
    config: OptimizerConfig,
    final: OptimizationIterationStatus,
    last_accepted: OptimizationIterationStatus | None,
) -> tuple[OptimizationIterationStatus, str]:
    """Choose the optimizer status whose parameters are used for the run outputs.

    Returns:
        Tuple of (status, source). The source is "final_accepted" when the final status is an accepted update,
        "last_accepted" when an earlier accepted update is used, and "initial_fallback" otherwise.
    """
    if final.accepted and int(final.iteration) > 0:
        return final, "final_accepted"
    if last_accepted is not None:
        return last_accepted, "last_accepted"
    if final.theta:
        return final, "initial_fallback"
    theta = config.theta_initial.detach().cpu().tolist()
    return (
        OptimizationIterationStatus(
            iteration=0,
            cost=float(final.cost),
            damping=float(final.damping),
            accepted=False,
            theta=[float(value) for value in theta],
            rollout=final.rollout,
        ),
        "initial_fallback",
    )


def _training_replay_validation_chunks(prepared: SysIdPreparedRun) -> list[TrajectoryChunk]:
    """Return validation views of every training chunk, used when no holdout is configured.

    Args:
        prepared: Prepared run containing the resampled training chunks.

    Returns:
        Validation-role chunks covering all data used by the training objective.
    """
    train_chunks = list(getattr(prepared, "train_chunks", []) or [])
    validation_chunks: list[TrajectoryChunk] = []
    for index, chunk in enumerate(train_chunks):
        validation_chunks.append(
            TrajectoryChunk(
                spec=TelemetryChunkRunSpec(
                    name=f"Training replay: {chunk.spec.display_name(index)}",
                    role="validation",
                    excitation=chunk.spec.excitation,
                    start=float(chunk.spec.start),
                    end=float(chunk.spec.end),
                    weight=float(chunk.spec.weight),
                ),
                trajectory=chunk.trajectory,
                sample_count=int(chunk.sample_count),
                duration_seconds=float(chunk.duration_seconds),
            )
        )
    return validation_chunks


async def _evaluate_validation_pair(
    evaluator: RolloutEvaluator,
    config: OptimizerConfig,
    validation_chunks: list[TrajectoryChunk],
    authored_theta: object,
    tuned_theta: object,
    *,
    validation_source: str,
    on_progress: ProgressCallback | None,
) -> tuple[
    list[ChunkValidationMetric],
    list[SysIdRolloutPlotData],
    list[ChunkValidationMetric],
    list[SysIdRolloutPlotData],
]:
    """Evaluate authored and tuned parameters on one validation sequence.

    Args:
        evaluator: Rollout evaluator that owns the bridge.
        config: Optimizer configuration to evaluate.
        validation_chunks: Trajectory chunks replayed for validation.
        authored_theta: Parameters authored when the run started.
        tuned_theta: Accepted output parameters.
        validation_source: Source classification attached to validation artifacts.
        on_progress: Optional progress callback.

    Returns:
        Untuned metrics and rollouts followed by tuned metrics and rollouts.
    """
    if on_progress is not None:
        on_progress(f"Validating untuned and tuned parameters on {_validation_data_label(validation_source)}...", 0.0)

    def paired_progress(message: str, fraction: float) -> None:
        """Forward progress to ``on_progress`` with a "Paired validation" prefix."""
        if on_progress is not None:
            on_progress(f"Paired validation: {message}", fraction)

    grouped = await evaluator.evaluate_validation_parameter_sets_with_rollouts(
        config,
        validation_chunks,
        [authored_theta, tuned_theta],
        on_progress=paired_progress if on_progress is not None else None,
    )
    if len(grouped) != 2:
        raise RuntimeError(f"Paired validation returned {len(grouped)} parameter groups; expected 2.")
    untuned_replays, tuned_replays = grouped
    untuned_metrics = [replay.metric for replay in untuned_replays]
    untuned_rollouts = [replay.rollout for replay in untuned_replays if replay.rollout is not None]
    tuned_metrics = [replay.metric for replay in tuned_replays]
    tuned_rollouts = [replay.rollout for replay in tuned_replays if replay.rollout is not None]
    _annotate_validation_metrics(untuned_metrics, pass_name="untuned", validation_source=validation_source)
    _annotate_validation_metrics(tuned_metrics, pass_name="tuned", validation_source=validation_source)
    return untuned_metrics, untuned_rollouts, tuned_metrics, tuned_rollouts


async def _evaluate_tuned_validation(
    evaluator: RolloutEvaluator,
    config: OptimizerConfig,
    validation_chunks: list[TrajectoryChunk],
    theta: object,
    *,
    validation_source: str,
    on_progress: ProgressCallback | None,
) -> tuple[list[ChunkValidationMetric], list[SysIdRolloutPlotData]]:
    """Evaluate the tuned parameters alone, when there is no authored baseline to pair with.

    Args:
        evaluator: Rollout evaluator that owns the bridge.
        config: Optimizer configuration to evaluate.
        validation_chunks: Trajectory chunks replayed for validation.
        theta: Accepted output parameters.
        validation_source: Source classification attached to validation artifacts.
        on_progress: Optional progress callback.

    Returns:
        Validation metrics and rollout plot data produced by the pass.
    """
    if on_progress is not None:
        on_progress(f"Validating tuned parameters on {_validation_data_label(validation_source)}...", 0.0)

    def pass_progress(message: str, fraction: float) -> None:
        """Forward progress to ``on_progress`` with a "Tuned validation" prefix."""
        if on_progress is not None:
            on_progress(f"Tuned validation: {message}", fraction)

    replays = await evaluator.evaluate_validation_chunks_with_rollouts(
        config,
        validation_chunks,
        theta,
        on_progress=pass_progress if on_progress is not None else None,
    )
    metrics = [replay.metric for replay in replays]
    rollouts = [replay.rollout for replay in replays if replay.rollout is not None]
    _annotate_validation_metrics(metrics, pass_name="tuned", validation_source=validation_source)
    return metrics, rollouts


def _validation_data_label(validation_source: str) -> str:
    """Name the replayed data for progress messages."""
    return "holdout" if validation_source == "configured_chunks" else "training-data replay"


def _annotate_validation_metrics(
    metrics: list[ChunkValidationMetric],
    *,
    pass_name: str,
    validation_source: str,
) -> None:
    """Attach parameter-state and data-source metadata to validation metrics.

    Args:
        metrics: Validation metrics to annotate.
        pass_name: Name of the evaluated parameter state.
        validation_source: Source classification for the replayed chunks.
    """
    for metric in metrics:
        metric.extra["parameter_state"] = pass_name
        metric.extra["source"] = validation_source
        metric.extra["holdout"] = validation_source == "configured_chunks"


def _validation_regression_channels(comparison: dict) -> list[str]:
    """Return held-out channels whose RMSE regressed against the authored baseline.

    Args:
        comparison: Paired untuned-versus-tuned validation comparison.

    Returns:
        Sorted regressed channel names, empty when the comparison is unavailable
        or reports no regression.
    """
    if not comparison.get("available") or comparison.get("holdout") is False:
        return []
    overall = comparison.get("overall") or {}
    return sorted(
        name for name, payload in overall.items() if isinstance(payload, dict) and payload.get("status") == "regressed"
    )
