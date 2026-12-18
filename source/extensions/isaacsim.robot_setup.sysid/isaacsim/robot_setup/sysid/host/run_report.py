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

"""SysID run report JSON and validation plot artifacts."""

from __future__ import annotations

import json
import math
from collections.abc import Iterable
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

from ..calibration.telemetry_quality import TelemetryQualityReport, build_telemetry_quality_report
from ..calibration.validation_summary import validation_summary
from ..contracts.actuator_compatibility import is_actuator_delay_parameter
from ..contracts.schema_issues import SysIdSchemaIssue
from ..schema_validation import schema_issues_to_dicts, validate_sysid_run_spec_payload
from .tuning_assessment import build_tuning_assessment_report

SYSID_RUN_REPORT_SCHEMA_VERSION = 6


@dataclass
class SysIdRunReport:
    """Machine-readable report for one SysID solve."""

    report_schema_version: int
    run_spec: dict[str, Any]
    schema_issues: list[dict[str, Any]]
    telemetry_quality: dict[str, Any]
    backend: str
    simulation_engine: str
    newton_config: dict[str, Any] | None
    robot_prim_path: str
    train_chunks: list[dict[str, Any]]
    untuned_validation_metrics: list[dict[str, Any]]
    tuned_validation_metrics: list[dict[str, Any]]
    untuned_validation_summary: dict[str, Any]
    tuned_validation_summary: dict[str, Any]
    validation_comparison: dict[str, Any]
    validation_artifacts: dict[str, Any]
    resampling_diagnostics: list[dict[str, Any]]
    tuning_assessment: dict[str, Any]
    parameters: list[dict[str, Any]]
    command_alignment_seconds: float
    actuator_command_delay_seconds: dict[str, Any]
    parameters_written: bool
    provenance_path: str
    final_status: dict[str, Any] | None
    last_accepted_status: dict[str, Any] | None
    selected_status: dict[str, Any] | None
    parameter_confidence: dict[str, Any] = field(default_factory=dict)
    extra: dict[str, Any] = field(default_factory=dict)
    cancelled: bool = False

    def to_dict(self) -> dict[str, Any]:  # noqa: D102
        return asdict(self)


def export_sysid_run_report(
    path: str | Path,
    *,
    spec,  # noqa: ANN001
    prepared,  # noqa: ANN001
    result,  # noqa: ANN001
    schema_issues: Iterable[SysIdSchemaIssue | dict[str, Any]] | None = None,
    telemetry_quality: TelemetryQualityReport | None = None,
    validation_artifact_dir: str | Path | None = None,
    extra: dict[str, Any] | None = None,
) -> SysIdRunReport:
    """Write a JSON report and validation PNG artifacts for a completed run.

    Args:
        path: Value supplied for ``path``.
        spec: SysID run specification.
        prepared: Prepared SysID run state.
        result: SysID result being processed.
        schema_issues: Value supplied for ``schema_issues``.
        telemetry_quality: Value supplied for ``telemetry_quality``.
        validation_artifact_dir: Value supplied for ``validation_artifact_dir``.
        extra: Value supplied for ``extra``.

    Returns:
        Result produced by the operation.
    """  # noqa: DOC107
    report_path = Path(path).expanduser()
    report_path.parent.mkdir(parents=True, exist_ok=True)
    artifact_dir = Path(validation_artifact_dir).expanduser() if validation_artifact_dir else report_path.parent
    artifact_dir.mkdir(parents=True, exist_ok=True)
    artifacts = write_validation_artifacts(result, artifact_dir)
    report = build_sysid_run_report(
        spec=spec,
        prepared=prepared,
        result=result,
        schema_issues=schema_issues,
        telemetry_quality=telemetry_quality,
        validation_artifacts=artifacts,
        extra=extra,
    )
    report_path.write_text(json.dumps(report.to_dict(), indent=2), encoding="utf-8")
    return report


def build_sysid_run_report(  # noqa: D103
    *,
    spec,  # noqa: ANN001
    prepared,  # noqa: ANN001
    result,  # noqa: ANN001
    schema_issues: Iterable[SysIdSchemaIssue | dict[str, Any]] | None = None,
    telemetry_quality: TelemetryQualityReport | None = None,
    validation_artifacts: dict[str, Any] | None = None,
    extra: dict[str, Any] | None = None,
) -> SysIdRunReport:
    """Assemble the run report for a completed or cancelled SysID run.

    Args:
        spec: Run spec the run was started from.
        prepared: Prepared run with the chunks, optimizer configuration and bridge.
        result: Run result with the optimizer statuses and validation metrics.
        schema_issues: Schema issues to record. When None, the run spec payload is validated to produce them.
        telemetry_quality: Telemetry quality report. When None, it is built from the prepared run's raw trajectory
            and chunks.
        validation_artifacts: Paths and skip reasons of the validation artifacts.
        extra: Additional entries for the report's ``extra`` section.

    Returns:
        The run report.
    """
    spec_payload = spec.to_dict()
    issue_payload = _issue_payloads(schema_issues)
    if schema_issues is None:
        issue_payload = schema_issues_to_dicts(validate_sysid_run_spec_payload(spec_payload))
    if telemetry_quality is None:
        chunk_specs = [chunk.spec for chunk in list(prepared.train_chunks) + list(prepared.validation_chunks)]
        telemetry_quality = build_telemetry_quality_report(prepared.raw_trajectory, chunk_specs)
    tuning_assessment = build_tuning_assessment_report(
        spec,
        prepared,
        result,
        telemetry_quality=telemetry_quality,
    )
    report_extra = dict(extra or {})
    report_extra["writeback"] = {
        "live_parameters_applied": bool(getattr(result, "live_parameters_applied", False)),
    }
    actuator_metadata = getattr(getattr(prepared, "bridge", None), "actuator_metadata", None)
    if isinstance(actuator_metadata, dict) and actuator_metadata:
        report_extra["actuator"] = actuator_metadata
    delay_payload = _command_delay_payload(prepared, result)
    alignment = float(spec.telemetry.resolved_command_alignment_seconds())
    return SysIdRunReport(
        report_schema_version=SYSID_RUN_REPORT_SCHEMA_VERSION,
        run_spec=spec_payload,
        schema_issues=issue_payload,
        telemetry_quality=telemetry_quality.to_dict(),
        backend=getattr(prepared, "backend_label", ""),
        simulation_engine=str(getattr(prepared, "simulation_engine", getattr(spec.simulation, "engine", ""))),
        newton_config=getattr(prepared, "newton_config", None),
        robot_prim_path=spec.simulation.robot_prim_path,
        train_chunks=_chunk_payloads(getattr(prepared, "train_chunks", [])),
        untuned_validation_metrics=_metric_payloads(getattr(result, "untuned_validation_metrics", [])),
        tuned_validation_metrics=_metric_payloads(getattr(result, "tuned_validation_metrics", [])),
        untuned_validation_summary=validation_summary(getattr(result, "untuned_validation_metrics", [])),
        tuned_validation_summary=validation_summary(getattr(result, "tuned_validation_metrics", [])),
        validation_comparison=dict(getattr(result, "validation_comparison", {}) or {}),
        validation_artifacts=validation_artifacts or empty_validation_artifacts(result),
        resampling_diagnostics=_diagnostic_payloads(getattr(prepared, "resampling_diagnostics", []) or []),
        tuning_assessment=tuning_assessment.to_dict(),
        parameters=_parameter_rows(prepared, result),
        command_alignment_seconds=alignment,
        actuator_command_delay_seconds=delay_payload,
        parameters_written=bool(getattr(result, "parameters_written", False)),
        provenance_path=str(getattr(result, "provenance_path", "")),
        final_status=status_to_dict(getattr(result, "final_status", None)),
        last_accepted_status=status_to_dict(getattr(result, "last_accepted_status", None)),
        selected_status=status_to_dict(
            getattr(result, "selected_status", None),
            source=str(getattr(result, "selected_status_source", "")),
        ),
        parameter_confidence=dict(getattr(result, "parameter_confidence", {}) or {}),
        extra=report_extra,
        cancelled=bool(getattr(result, "cancelled", False)),
    )


def empty_validation_artifacts(result) -> dict[str, Any]:  # noqa: ANN001, D103
    """Build the validation artifact record with every plot path and skip reason empty.

    Args:
        result: Run result that provides the artifact source and the validation render path and skip reason.

    Returns:
        Dictionary with a "source" key and a path and skip-reason key for each validation artifact.
    """
    return {
        "source": getattr(result, "validation_artifact_source", "configured_chunks"),
        "joint_position_overlay_png": "",
        "joint_position_overlay_skipped_reason": "",
        "joint_velocity_overlay_png": "",
        "joint_velocity_overlay_skipped_reason": "",
        "joint_angle_delta_png": "",
        "joint_angle_delta_skipped_reason": "",
        "joint_effort_overlay_png": "",
        "joint_effort_overlay_skipped_reason": "",
        "rmse_bar_png": "",
        "rmse_bar_skipped_reason": "",
        "render_png": getattr(result, "validation_render_path", ""),
        "render_skipped_reason": getattr(result, "validation_render_skipped_reason", ""),
    }


def write_validation_artifacts(result, output_dir: str | Path) -> dict[str, Any]:  # noqa: ANN001, D103
    """Write the validation plots of a run result to a directory.

    Args:
        result: Run result with the tuned and untuned validation rollouts and metrics.
        output_dir: Directory for the PNG files. It is created when it does not exist.

    Returns:
        Artifact record in the layout of :func:`empty_validation_artifacts`. Each plot has either its file path or
        the reason it was skipped.
    """
    output = empty_validation_artifacts(result)
    output_dir = Path(output_dir).expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    rollouts = list(getattr(result, "tuned_validation_rollouts", []) or [])
    untuned_rollouts = list(getattr(result, "untuned_validation_rollouts", []) or [])
    output["source"] = getattr(result, "validation_artifact_source", "configured_chunks")
    path, skip = save_validation_series_overlay_png(
        rollouts,
        output_dir / "sysid_validation_joint_position_overlay.png",
        measured_attr="measured_positions",
        simulated_attr="simulated_positions",
        title="SysId validation joint positions",
        ylabel_prefix="q",
        untuned_rollouts=untuned_rollouts,
    )
    output["joint_position_overlay_png"] = path
    output["joint_position_overlay_skipped_reason"] = skip
    path, skip = save_validation_series_overlay_png(
        rollouts,
        output_dir / "sysid_validation_joint_velocity_overlay.png",
        measured_attr="measured_velocities",
        simulated_attr="simulated_velocities",
        title="SysId validation joint velocities",
        ylabel_prefix="dq",
        untuned_rollouts=untuned_rollouts,
    )
    output["joint_velocity_overlay_png"] = path
    output["joint_velocity_overlay_skipped_reason"] = skip
    path, skip = save_validation_joint_angle_delta_png(
        rollouts,
        output_dir / "sysid_validation_joint_angle_deltas.png",
    )
    output["joint_angle_delta_png"] = path
    output["joint_angle_delta_skipped_reason"] = skip
    path, skip = save_validation_series_overlay_png(
        rollouts,
        output_dir / "sysid_validation_joint_effort_overlay.png",
        measured_attr="measured_efforts",
        simulated_attr="simulated_efforts",
        title="SysId validation joint efforts",
        ylabel_prefix="tau",
        untuned_rollouts=untuned_rollouts,
    )
    output["joint_effort_overlay_png"] = path
    output["joint_effort_overlay_skipped_reason"] = skip
    path, skip = save_validation_rmse_bar_png(
        getattr(result, "tuned_validation_metrics", []),
        output_dir / "sysid_validation_rmse_by_channel.png",
        untuned_metrics=getattr(result, "untuned_validation_metrics", []),
    )
    output["rmse_bar_png"] = path
    output["rmse_bar_skipped_reason"] = skip
    return output


def save_validation_series_overlay_png(  # noqa: D103
    rollouts,  # noqa: ANN001
    path: Path,
    *,
    measured_attr: str,
    simulated_attr: str,
    title: str,
    ylabel_prefix: str,
    untuned_rollouts=None,  # noqa: ANN001
) -> tuple[str, str]:
    """Plot measured against simulated series for every validation rollout, one subplot per series.

    Args:
        rollouts: Tuned validation rollouts.
        path: Output PNG path.
        measured_attr: Rollout attribute that holds the measured series.
        simulated_attr: Rollout attribute that holds the simulated series.
        title: Figure title.
        ylabel_prefix: Prefix of each subplot's y-axis label, followed by the series index.
        untuned_rollouts: Optional untuned rollouts, matched to ``rollouts`` by position and drawn for comparison.

    Returns:
        Tuple of (written file path, skip reason). Exactly one of the two is an empty string.
    """
    rollouts = list(rollouts or [])
    untuned_rollouts = list(untuned_rollouts or [])
    if not rollouts:
        return "", "no validation rollout data available"
    num_series = 0
    for rollout in rollouts:
        measured = getattr(rollout, measured_attr, None) or []
        simulated = getattr(rollout, simulated_attr, None) or []
        num_series = max(num_series, min(len(measured), len(simulated)))
    if num_series < 1:
        return "", f"validation rollout has no {ylabel_prefix} series"
    plt, skip = _matplotlib_pyplot()
    if plt is None:
        return "", skip
    fig = None
    try:
        fig_height = max(3.0, min(18.0, 1.8 * num_series))
        fig, axes = plt.subplots(num_series, 1, sharex=False, figsize=(11.0, fig_height), squeeze=False)
        axes_flat = axes.reshape(-1)
        wrote_any = False
        for series_i in range(num_series):
            ax = axes_flat[series_i]
            for rollout_i, rollout in enumerate(rollouts):
                measured = getattr(rollout, measured_attr, None) or []
                simulated = getattr(rollout, simulated_attr, None) or []
                if series_i >= len(measured) or series_i >= len(simulated):
                    continue
                count = min(len(rollout.times), len(measured[series_i]), len(simulated[series_i]))
                if count < 2:
                    continue
                x_values, x_label = _x_values(rollout.times[:count])
                meas = [float(value) for value in measured[series_i][:count]]
                sim = [float(value) for value in simulated[series_i][:count]]
                if not _all_finite(meas) or not _all_finite(sim):
                    continue
                prefix = "validation" if len(rollouts) == 1 else f"validation {rollout_i + 1}"
                ax.plot(x_values, meas, linewidth=1.1, linestyle="--", label=f"{prefix} measured")
                if rollout_i < len(untuned_rollouts):
                    baseline = untuned_rollouts[rollout_i]
                    baseline_series = getattr(baseline, simulated_attr, None) or []
                    if series_i < len(baseline_series):
                        baseline_times = getattr(baseline, "times", []) or []
                        baseline_count = min(count, len(baseline_times), len(baseline_series[series_i]))
                        baseline_values = [float(value) for value in baseline_series[series_i][:baseline_count]]
                        if baseline_count >= 2 and _all_finite(baseline_values):
                            # The untuned pass can diverge onto its own timebase,
                            # so plot it against its own timestamps.
                            baseline_x, _ = _x_values(baseline_times[:baseline_count])
                            ax.plot(
                                baseline_x,
                                baseline_values,
                                linewidth=0.9,
                                alpha=0.85,
                                label=f"{prefix} untuned",
                            )
                tuned_label = f"{prefix} tuned" if untuned_rollouts else f"{prefix} simulated"
                ax.plot(x_values, sim, linewidth=1.0, label=tuned_label)
                wrote_any = True
            ax.set_ylabel(f"{ylabel_prefix}{series_i}")
            ax.grid(True, alpha=0.25)
        axes_flat[-1].set_xlabel(x_label if wrote_any else "sample index")
        axes_flat[0].set_title(title)
        if wrote_any:
            axes_flat[0].legend(loc="upper right", fontsize=8)
        else:
            return "", f"validation rollout data had no plottable finite {ylabel_prefix} series"
        fig.tight_layout()
        fig.savefig(path, dpi=140)
        return str(path), ""
    except Exception as exc:
        return "", f"failed to write {ylabel_prefix} overlay plot: {exc}"
    finally:
        if fig is not None:
            plt.close(fig)


def save_validation_joint_angle_delta_png(rollouts, path: Path) -> tuple[str, str]:  # noqa: ANN001, D103
    """Plot simulated minus measured joint position for every validation rollout, one subplot per joint.

    Args:
        rollouts: Validation rollouts.
        path: Output PNG path.

    Returns:
        Tuple of (written file path, skip reason). Exactly one of the two is an empty string.
    """
    rollouts = list(rollouts or [])
    if not rollouts:
        return "", "no validation rollout data available"
    num_joints = 0
    for rollout in rollouts:
        num_joints = max(num_joints, min(len(rollout.measured_positions), len(rollout.simulated_positions)))
    if num_joints < 1:
        return "", "validation rollout has no joint position series"
    plt, skip = _matplotlib_pyplot()
    if plt is None:
        return "", skip
    fig = None
    try:
        fig_height = max(3.0, min(18.0, 1.8 * num_joints))
        fig, axes = plt.subplots(num_joints, 1, sharex=False, figsize=(11.0, fig_height), squeeze=False)
        axes_flat = axes.reshape(-1)
        wrote_any = False
        for joint_i in range(num_joints):
            ax = axes_flat[joint_i]
            for rollout_i, rollout in enumerate(rollouts):
                if joint_i >= len(rollout.measured_positions) or joint_i >= len(rollout.simulated_positions):
                    continue
                measured = rollout.measured_positions[joint_i]
                simulated = rollout.simulated_positions[joint_i]
                count = min(len(rollout.times), len(measured), len(simulated))
                if count < 2:
                    continue
                x_values, x_label = _x_values(rollout.times[:count])
                deltas = [float(simulated[idx]) - float(measured[idx]) for idx in range(count)]
                if not _all_finite(deltas):
                    continue
                label = "validation" if len(rollouts) == 1 else f"validation {rollout_i + 1}"
                ax.plot(x_values, deltas, linewidth=1.0, label=label)
                wrote_any = True
            ax.set_ylabel(f"q{joint_i} delta")
            ax.grid(True, alpha=0.25)
        axes_flat[-1].set_xlabel(x_label if wrote_any else "sample index")
        axes_flat[0].set_title("SysId validation joint angle deltas (simulated - measured)")
        if wrote_any:
            axes_flat[0].legend(loc="upper right", fontsize=8)
        else:
            return "", "validation rollout data had no plottable finite joint deltas"
        fig.tight_layout()
        fig.savefig(path, dpi=140)
        return str(path), ""
    except Exception as exc:
        return "", f"failed to write joint angle delta plot: {exc}"
    finally:
        if fig is not None:
            plt.close(fig)


def save_validation_rmse_bar_png(  # noqa: D103
    metrics,  # noqa: ANN001
    path: Path,
    *,
    untuned_metrics=None,  # noqa: ANN001
) -> tuple[str, str]:
    """Plot the overall validation RMSE of each channel as a bar chart.

    Args:
        metrics: Tuned validation metrics.
        path: Output PNG path.
        untuned_metrics: Optional untuned validation metrics, drawn beside the tuned bars.

    Returns:
        Tuple of (written file path, skip reason). Exactly one of the two is an empty string.
    """
    metrics = list(metrics or [])
    if not metrics:
        return "", "no validation metrics available"
    summary = validation_summary(metrics).get("overall", {})
    untuned_summary = validation_summary(untuned_metrics).get("overall", {})
    names = []
    tuned_values = []
    untuned_values = []
    for key, label in (
        ("position_rmse", "position"),
        ("velocity_rmse", "velocity"),
        ("torque_rmse", "torque"),
        ("end_effector_pose_rmse", "ee pose"),
        ("contact_force_rmse", "contact"),
    ):
        value = summary.get(key)
        untuned_value = untuned_summary.get(key)
        if value is not None and math.isfinite(float(value)):
            names.append(label)
            tuned_values.append(float(value))
            untuned_values.append(
                float(untuned_value)
                if untuned_value is not None and math.isfinite(float(untuned_value))
                else float("nan")
            )
    if not tuned_values:
        return "", "validation metrics had no finite RMSE values"
    plt, skip = _matplotlib_pyplot()
    if plt is None:
        return "", skip
    fig = None
    try:
        fig, ax = plt.subplots(1, 1, figsize=(8.0, 4.0))
        x_values = list(range(len(names)))
        have_untuned = any(math.isfinite(value) for value in untuned_values)
        if have_untuned:
            width = 0.38
            ax.bar(
                [value - width / 2 for value in x_values],
                untuned_values,
                width=width,
                color="#A0A0A0",
                label="untuned",
            )
            ax.bar(
                [value + width / 2 for value in x_values],
                tuned_values,
                width=width,
                color="#4F83CC",
                label="tuned",
            )
            ax.set_xticks(x_values, names)
            ax.legend(loc="upper right")
        else:
            ax.bar(names, tuned_values, color="#4F83CC")
        ax.set_ylabel("RMSE")
        ax.set_title("SysId validation RMSE by channel (native channel units)")
        ax.grid(True, axis="y", alpha=0.25)
        fig.tight_layout()
        fig.savefig(path, dpi=140)
        return str(path), ""
    except Exception as exc:
        return "", f"failed to write RMSE bar plot: {exc}"
    finally:
        if fig is not None:
            plt.close(fig)


def _metric_payloads(metrics) -> list[dict[str, Any]]:  # noqa: ANN001
    """Convert metrics to dictionaries, skipping items that are neither dictionaries nor provide ``to_dict``."""
    payloads = []
    for metric in metrics or []:
        if hasattr(metric, "to_dict"):
            payloads.append(metric.to_dict())
        elif isinstance(metric, dict):
            payloads.append(dict(metric))
    return payloads


def _chunk_payloads(chunks) -> list[dict[str, Any]]:  # noqa: ANN001
    """Describe each chunk by display name, role, excitation, time range and sample count."""
    payloads = []
    for index, chunk in enumerate(chunks or []):
        spec = chunk.spec
        payloads.append(
            {
                "name": spec.display_name(index),
                "role": spec.role,
                "excitation": spec.excitation,
                "start": float(spec.start),
                "end": float(spec.end),
                "sample_count": int(chunk.sample_count),
            }
        )
    return payloads


def _parameter_rows(prepared, result) -> list[dict[str, Any]]:  # noqa: ANN001
    """List the initial value, final value and change of each optimized parameter, with confidence when available."""
    config = getattr(prepared, "config", None)
    selected = getattr(result, "selected_status", None)
    if config is None or selected is None:
        return []
    authored_initial = getattr(config, "theta_authored_initial", None)
    initial_tensor = authored_initial if authored_initial is not None else config.theta_initial
    initial = initial_tensor.detach().cpu().tolist()
    final = list(getattr(selected, "theta", []) or [])
    confidence_by_index = {
        int(entry.get("index", -1)): entry
        for entry in (getattr(result, "parameter_confidence", {}) or {}).get("entries", [])
        if isinstance(entry, dict)
    }
    rows = []
    for idx, entry in enumerate(config.param_entries):
        if idx >= len(initial) or idx >= len(final):
            continue
        try:
            name = entry.display_name(config.trajectory.num_joints)
        except Exception:
            name = str(entry.param_type)
        row = {
            "name": name,
            "param_type": entry.param_type.value if hasattr(entry.param_type, "value") else str(entry.param_type),
            "initial": float(initial[idx]),
            "final": float(final[idx]),
            "delta": float(final[idx]) - float(initial[idx]),
        }
        confidence = confidence_by_index.get(idx)
        if confidence is not None:
            row["confidence"] = {
                "verdict": confidence.get("verdict", ""),
                "ten_percent_range": confidence.get("ten_percent_range"),
                "step": confidence.get("step"),
                "at_noise_floor": bool(confidence.get("at_noise_floor", False)),
            }
        rows.append(row)
    return rows


def _command_delay_payload(prepared, result) -> dict[str, Any]:  # noqa: ANN001
    """Describe the identified actuator command delays, including their quantization to physics steps.

    Returns:
        Dictionary with the delay rows, the shared delay and the physics step, or an empty dictionary when the run
        has no delay parameter.
    """
    config = getattr(prepared, "config", None)
    selected = getattr(result, "selected_status", None)
    if config is None or selected is None:
        return {}
    rows = []
    actuator_metadata = getattr(getattr(prepared, "bridge", None), "actuator_metadata", {})
    physics_dt = None
    if isinstance(actuator_metadata, dict):
        candidate_dt = actuator_metadata.get("physics_dt")
        if candidate_dt is not None:
            try:
                physics_dt = float(candidate_dt)
            except (TypeError, ValueError):
                physics_dt = None
    for idx, entry in enumerate(getattr(config, "param_entries", []) or []):
        value = entry.param_type.value if hasattr(entry.param_type, "value") else str(entry.param_type)
        if not is_actuator_delay_parameter(value) or idx >= len(selected.theta):
            continue
        row = {
            "dof_index": int(getattr(entry, "dof_index", -1)),
            "seconds": float(selected.theta[idx]),
        }
        if physics_dt is not None and physics_dt > 0.0:
            steps = max(0, int(round(row["seconds"] / physics_dt)))
            row["applied_steps"] = steps
            row["effective_seconds"] = steps * physics_dt
        rows.append(row)
    if not rows:
        return {}
    shared = next((row["seconds"] for row in rows if row["dof_index"] < 0), None)
    return {
        "shared_seconds": shared,
        "rows": rows,
        "physics_dt": physics_dt,
        "note": "Physical actuator delay is quantized to physics steps and persisted only to explicit actuator schemas.",
    }


def status_to_dict(status, *, source: str = "") -> dict[str, Any] | None:  # noqa: ANN001
    """Convert one optimizer status to JSON-safe values.

    Args:
        status: Optimizer iteration status, or None when the run produced none.
        source: Optional label describing how the status was selected.

    Returns:
        JSON-compatible status, or None when ``status`` is None.
    """
    if status is None:
        return None
    payload = {
        "iteration": int(status.iteration),
        "cost": float(status.cost),
        "damping": float(status.damping),
        "accepted": bool(status.accepted),
        "theta": [float(value) for value in status.theta],
    }
    if source:
        payload["source"] = source
    return payload


def _issue_payloads(issues: Iterable[SysIdSchemaIssue | dict[str, Any]] | None) -> list[dict[str, Any]]:
    """Convert schema issues to dictionaries, skipping items that are neither dictionaries nor provide ``to_dict``."""
    payloads = []
    for issue in issues or []:
        if hasattr(issue, "to_dict"):
            payloads.append(issue.to_dict())
        elif isinstance(issue, dict):
            payloads.append(dict(issue))
    return payloads


def _diagnostic_payloads(diagnostics) -> list[dict[str, Any]]:  # noqa: ANN001
    """Convert diagnostics to dictionaries, skipping items that are neither dictionaries nor provide ``to_dict``."""
    payloads = []
    for diagnostic in diagnostics or []:
        if hasattr(diagnostic, "to_dict"):
            payloads.append(diagnostic.to_dict())
        elif isinstance(diagnostic, dict):
            payloads.append(dict(diagnostic))
    return payloads


def _matplotlib_pyplot():  # noqa: ANN202
    """Import pyplot with the Agg backend and return (pyplot, ""), or (None, reason) when matplotlib is unavailable."""
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except Exception as exc:
        return None, f"matplotlib unavailable: {exc}"
    return plt, ""


def _x_values(times) -> tuple[list[float], str]:  # noqa: ANN001
    """Return x-axis values and their label, using time from the first sample or the sample index for bad times."""
    values = [float(value) for value in times]
    if values and _all_finite(values):
        t0 = values[0]
        return [value - t0 for value in values], "time from chunk start (s)"
    return list(range(len(values))), "sample index"


def _all_finite(values) -> bool:  # noqa: ANN001
    """Check whether every value converts to a finite float."""
    return all(math.isfinite(float(value)) for value in values)
