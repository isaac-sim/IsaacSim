# SPDX-FileCopyrightText: Copyright (c) 2021-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Bounded, solver-independent controller comparisons with reproducible evidence.

A consumer supplies a context-managed trial factory using its controller's public
API. The factory initializes a fresh state and owns cleanup; this module owns
sample validation, gain readback, comparison metrics and artifact persistence.
"""

from __future__ import annotations

import csv
import json
import math
import time
from collections.abc import Callable, Mapping, Sequence
from contextlib import AbstractContextManager
from dataclasses import dataclass
from pathlib import Path
from typing import Protocol

__all__ = [
    "GainCandidate",
    "GainTrial",
    "JointSample",
    "compare_gains",
    "format_gain_report",
]


@dataclass(frozen=True)
class GainCandidate:
    """Named controller parameters, in units declared by the trial owner."""

    name: str
    #: Unique candidate identifier.
    parameters: Mapping[str, float]
    #: Finite parameter values passed to the owning controller.


@dataclass(frozen=True)
class JointSample:
    """Measurements after one physics advance, in the declared joint order."""

    time: float
    #: Elapsed physics time in seconds, excluding initialization.
    positions: Sequence[float]
    #: Measured joint positions in the trial's declared position units.
    velocities: Sequence[float]
    #: Measured joint velocities in position units per second.
    targets: Sequence[float]
    #: Requested position or velocity targets, according to comparison mode.
    efforts: Sequence[float] | None = None
    #: Commanded efforts when available, otherwise None.
    saturated: Sequence[bool] | None = None
    #: Per-joint clipping observations when available, otherwise None.


class GainTrial(Protocol):
    """Public adapter contract for an initialized, independently owned trial."""

    joint_names: Sequence[str]
    #: Selected joint names in the order used by all sample vectors.
    position_units: Sequence[str]
    #: Position units for each selected joint: "rad" or "m".
    initial_positions: Sequence[float]
    #: Selected joint positions before measurement, in declared position units.
    initial_velocities: Sequence[float]
    #: Selected joint velocities before measurement, in position units per second.
    metadata: Mapping[str, object]
    #: Owner-supplied provenance and lifecycle details saved with the trial report.

    def read_parameters(self) -> Mapping[str, float]:
        """Read active controller parameters through its public owner.

        Returns:
            Active parameter values in the controller's units.
        """
        ...

    def step(self) -> JointSample:
        """Advance physics exactly once.

        Returns:
            Measured post-step state.
        """
        ...


def _finite_vector(values: Sequence[float], count: int, label: str) -> list[float]:
    """Validate one vector and return plain finite numbers.

    Args:
        values: Values to validate.
        count: Expected joint count.
        label: Diagnostic field name.

    Returns:
        Validated floating-point values.

    Raises:
        ValueError: Shape or finite-value contract is violated.
    """
    result = [float(value) for value in values]
    if len(result) != count or not all(math.isfinite(value) for value in result):
        raise ValueError(f"Invalid {label}: expected {count} finite values")
    return result


def _readback(trial: GainTrial, candidate: GainCandidate) -> dict[str, float]:
    """Verify requested parameters against the active controller.

    Args:
        trial: Initialized public trial adapter.
        candidate: Requested parameter values.

    Returns:
        Observed parameters.

    Raises:
        ValueError: A requested parameter is absent, nonfinite or mismatched.
    """
    actual = dict(trial.read_parameters())
    for key, expected in candidate.parameters.items():
        value = float(actual[key]) if key in actual else math.nan
        if not math.isfinite(value) or not math.isclose(value, expected, rel_tol=1e-5, abs_tol=1e-8):
            raise ValueError(f"Parameter readback mismatch for {key}: {value} != {expected}")
    return actual


def compare_gains(
    candidates: Sequence[GainCandidate],
    trial_factory: Callable[[GainCandidate], AbstractContextManager[GainTrial]],
    output_dir: str | Path,
    *,
    steps: int,
    timestep: float,
    max_displacement: float,
    target_kind: str = "velocity",
    timeout_seconds: float = 300,
) -> dict:
    """Execute independent bounded trials and save raw samples and recomputed metrics.

    The factory must establish the candidate's parameters and fresh initial state
    before yielding its adapter. Its context manager must release controller,
    simulation and context resources in the owning runtime's order. Initialization
    never contributes a sample. Failed trials retain partial data and explicit errors;
    no winner is reported unless every trial succeeds with identical per-step target
    vectors in named-joint order. Persistence is not tested.

    Args:
        candidates: Uniquely named parameter sets.
        trial_factory: Context manager factory for the requested controller/solver.
        output_dir: Directory for samples.csv and metrics.json.
        steps: Number of measured physics advances per candidate.
        timestep: Expected interval in seconds.
        max_displacement: Maximum absolute excursion from each joint's initial position.
        target_kind: Either position or velocity, selecting the RMS tracking quantity.
        timeout_seconds: Wall-clock budget checked between steps; bound blocking calls externally.

    Returns:
        Report with per-trial outcomes and per-joint metrics recomputed from the CSV.

    Raises:
        ValueError: The experiment configuration is invalid.
        OSError: Output artifacts cannot be written or read.
        KeyboardInterrupt: Comparison was interrupted; partial measurements and cleanup status are saved.

    Example:
        Compare two velocity controllers using an application-owned trial factory:

        .. code-block:: python

            candidates = [GainCandidate("low", {"damping": 10.0}), GainCandidate("high", {"damping": 20.0})]
            # create_trial yields a GainTrial and owns simulator initialization and cleanup.
            report = compare_gains(candidates, create_trial, "comparison", steps=120,
                                   timestep=1 / 60, max_displacement=0.3)
            print(format_gain_report(report))
    """
    if (
        not candidates
        or steps < 1
        or target_kind not in {"position", "velocity"}
        or len({c.name for c in candidates}) != len(candidates)
        or not all(math.isfinite(v) and v > 0 for v in (timestep, max_displacement, timeout_seconds))
        or any(
            not c.name or not c.parameters or not all(math.isfinite(v) for v in c.parameters.values())
            for c in candidates
        )
    ):
        raise ValueError("Invalid bounded comparison configuration")
    output = Path(output_dir)
    output.mkdir(parents=True, exist_ok=True)
    report = {
        "target_kind": target_kind,
        "steps": steps,
        "timestep": timestep,
        "max_displacement": max_displacement,
        "persistence": "runtime_only_not_tested",
        "trials": [],
        "complete": False,
    }
    interrupted = None
    reference = None
    reference_targets = []
    deadline = time.monotonic() + timeout_seconds
    fields = [
        "trial",
        "step",
        "time",
        "joint",
        "target",
        "position",
        "velocity",
        "effort",
        "saturated",
    ]
    with (output / "samples.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for candidate_index, candidate in enumerate(candidates):
            record = {
                "trial": candidate.name,
                "parameters": dict(candidate.parameters),
                "cleanup_completed": False,
                "passed": False,
                "error": None,
            }
            report["trials"].append(record)
            entered = False
            try:
                if time.monotonic() >= deadline:
                    raise ValueError("Comparison wall-clock budget exhausted before initialization")
                with trial_factory(candidate) as trial:
                    entered = True
                    try:
                        names = list(trial.joint_names)
                        count = len(names)
                        if not count or len(set(names)) != count or len(trial.position_units) != count:
                            raise ValueError("Invalid named joint/unit mapping")
                        initial = _finite_vector(trial.initial_positions, count, "initial positions")
                        velocity = _finite_vector(trial.initial_velocities, count, "initial velocities")
                        identity = (
                            names,
                            list(trial.position_units),
                            initial,
                            velocity,
                        )
                        if reference is not None and identity != reference:
                            raise ValueError("Candidates must use identical named joints, units and initial state")
                        reference = identity
                        record.update(
                            joints=names,
                            position_units=list(trial.position_units),
                            initial_positions=initial,
                            initial_velocities=velocity,
                            metadata=dict(trial.metadata),
                        )
                        record["initial_parameters"] = _readback(trial, candidate)
                        previous = 0.0
                        for step in range(1, steps + 1):
                            if time.monotonic() >= deadline:
                                raise ValueError("Comparison wall-clock budget exhausted")
                            sample = trial.step()
                            if (
                                not math.isfinite(sample.time)
                                or sample.time <= previous
                                or not math.isclose(
                                    sample.time - previous,
                                    timestep,
                                    rel_tol=1e-6,
                                    abs_tol=1e-8,
                                )
                            ):
                                raise ValueError("Sample is not one completed physics timestep")
                            positions = _finite_vector(sample.positions, count, "positions")
                            velocities = _finite_vector(sample.velocities, count, "velocities")
                            targets = _finite_vector(sample.targets, count, "targets")
                            efforts = (
                                [None] * count
                                if sample.efforts is None
                                else _finite_vector(sample.efforts, count, "efforts")
                            )
                            saturated = [None] * count if sample.saturated is None else list(sample.saturated)
                            if len(saturated) != count:
                                raise ValueError("Invalid saturation observation shape")
                            for index, name in enumerate(names):
                                writer.writerow(
                                    dict(
                                        zip(
                                            fields,
                                            [
                                                candidate.name,
                                                step,
                                                sample.time,
                                                name,
                                                targets[index],
                                                positions[index],
                                                velocities[index],
                                                efforts[index],
                                                saturated[index],
                                            ],
                                            strict=True,
                                        )
                                    )
                                )
                            stream.flush()
                            if candidate_index == 0:
                                reference_targets.append(targets)
                            elif step > len(reference_targets) or targets != reference_targets[step - 1]:
                                raise ValueError("Candidates must use identical target trajectories at every step")
                            if any(abs(q - q0) > max_displacement for q, q0 in zip(positions, initial, strict=True)):
                                raise ValueError("Measured displacement exceeded the experiment bound")
                            previous = sample.time
                        record["final_parameters"] = _readback(trial, candidate)
                    except KeyboardInterrupt as error:
                        interrupted = error
                        record["error"] = "KeyboardInterrupt: comparison interrupted"
                    except Exception as error:
                        record["error"] = f"{type(error).__name__}: {error}"
                record["cleanup_completed"] = entered
                record["passed"] = record["error"] is None
            except KeyboardInterrupt as error:
                interrupted = error
                record["error"] = "KeyboardInterrupt: comparison interrupted during setup or cleanup"
            except Exception as error:
                record["error"] = f"{type(error).__name__}: {error}"
            (output / "metrics.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
            if interrupted is not None:
                break
    with (output / "samples.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    for record in report["trials"]:
        metrics = {}
        for index, name in enumerate(record.get("joints", [])):
            samples = [r for r in rows if r["trial"] == record["trial"] and r["joint"] == name]
            errors = [float(r[target_kind]) - float(r["target"]) for r in samples]
            metrics[name] = {
                "sample_count": len(samples),
                "saturation_count": (
                    sum(r["saturated"] == "True" for r in samples)
                    if samples and all(r["saturated"] in {"True", "False"} for r in samples)
                    else None
                ),
                "rms_error": (math.sqrt(sum(e * e for e in errors) / len(errors)) if errors else None),
                "max_displacement": max(
                    (abs(float(r["position"]) - record["initial_positions"][index]) for r in samples),
                    default=None,
                ),
            }
            if len(samples) != steps:
                record["passed"] = False
        record["metrics"] = metrics
    report["complete"] = (
        interrupted is None and len(report["trials"]) == len(candidates) and all(r["passed"] for r in report["trials"])
    )
    if report["complete"]:
        report["lowest_rms"] = {
            name: min(report["trials"], key=lambda r: r["metrics"][name]["rms_error"])["trial"] for name in reference[0]
        }
    (output / "metrics.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    if interrupted is not None:
        raise interrupted
    return report


def format_gain_report(report: Mapping[str, object]) -> str:
    """Format compact measured evidence for a terminal or experiment log.

    This summarizes the comparison result, not a separate simulation or persistence
    verification. Keep the CSV and full JSON as the source of numerical evidence.

    Args:
        report: Result returned by ``compare_gains``.

    Returns:
        One summary line per trial plus experiment bounds and persistence status.

    Example:
        Summarize an existing measured report without rerunning physics:

        .. code-block:: python

            import json
            from pathlib import Path

            report = json.loads(Path("comparison/metrics.json").read_text())
            print(format_gain_report(report))
    """
    lines = [
        json.dumps(
            {
                key: report[key]
                for key in (
                    "complete",
                    "steps",
                    "timestep",
                    "target_kind",
                    "max_displacement",
                    "persistence",
                )
            },
            separators=(",", ":"),
        )
    ]
    for trial in report["trials"]:
        fields = (
            "trial",
            "passed",
            "error",
            "position_units",
            "initial_parameters",
            "final_parameters",
            "cleanup_completed",
            "metrics",
        )
        lines.append(json.dumps({key: trial.get(key) for key in fields}, separators=(",", ":")))
    if report.get("complete"):
        lines.append(json.dumps({"lowest_rms": report["lowest_rms"]}, separators=(",", ":")))
    return "\n".join(lines)
