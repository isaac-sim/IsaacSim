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

"""Record post-benchmark validation and publish its status without affecting measured timing.

Validation starts after the benchmark recorders stop (``begin_validation``). A workload callback
records checks, scalar metrics, and artifacts; then the report is compared with the reference that
ships with the benchmark (``benchmarks/references``, found next to the running script) and written
to ``validation.json``.

A run is *canonical* when its arguments equal one of the profile's named ``variants`` (runner flags and
Kit ``--/`` settings aside). A canonical run must match the shipped reference of that variant; a missing
reference or a value outside its limit fails. References are versioned with the scripts: when a change
alters results on purpose, regenerate them and commit them with the change. Other arguments are custom
configurations: they run every execution check, report ``reference_status`` -1 ("configuration not
referenced"), and do not fail.

Statuses, the only values uploaded as KPIs (phase ``validation``):

- ``validation_execution_status``: 1 when every capture and structural check passed.
- ``reference_status``: 1 when the reference matched, 0 when it did not or is missing for a canonical
  run, -1 for a custom configuration.
- ``correctness_status``: 0 when anything failed, 1 when execution passed and the reference matched,
  -1 for a custom configuration.
- ``performance_valid``: 1 when nothing failed.
- ``canonical_configuration``: 1 when the arguments are a canonical variant, 0 otherwise.

Arrays and images are artifacts only.
"""

from __future__ import annotations

import json
import math
import os
import platform
import subprocess
import sys
import time
import uuid
from collections.abc import Callable
from pathlib import Path
from typing import Any

import numpy as np
from isaacsim.benchmark.services.validation_references import (
    CONTRACT_ID,
    compare_reference,
    describe_file,
    gpu_architecture,
    reference_name,
    render_sharing_part,
)

__all__ = [
    "OUTPUT_ENV",
    "DEFAULT_OUTPUT",
    "REFERENCE_DIRECTORY",
    "RUNNER_FLAGS",
    "REPORT_SCHEMA_VERSION",
    "STATUS_METRICS",
    "EXECUTION_SETTINGS",
    "parse_arguments",
    "match_variant",
    "find_reference_root",
    "compute_statuses",
    "ValidationReport",
    "read_gpu_inventory",
    "read_cpu_model",
    "collect_provenance",
    "run_validation",
    "require_validation_execution",
    "finish_validation",
    "stage_required_prims",
    "resolve_mdl_names",
    "collect_stage",
]

OUTPUT_ENV = "ISAAC_BENCHMARK_VALIDATION_OUTPUT"
"""Directory receiving ``<benchmark>/<run id>/validation.json``; defaults to ``DEFAULT_OUTPUT``."""
DEFAULT_OUTPUT = "_testoutput/benchmark_validation"
"""Validation output directory, relative to the working directory."""
REFERENCE_DIRECTORY = "references"
"""Directory of the references that ship with the benchmarks, beside the benchmark scripts."""
RUNNER_FLAGS = {
    "--allow-root": 0,
    "--backend-type": 1,
    "--delete-data-when-done": 0,
    "--ext-folder": 1,
    "--gpu-frametime": 0,
    "--keep-data": 0,
    "--no-window": 0,
    "--portable-root": 1,
    "--print-results": 0,
    "--reset-user": 0,
}
"""Arguments that do not change a benchmark's output, with their value counts; ignored when deciding
whether a run is canonical. Kit settings (``--/...``) are ignored as well."""
REPORT_SCHEMA_VERSION = 1
"""Schema of ``validation.json``."""
STATUS_METRICS = (
    "validation_execution_status",
    "correctness_status",
    "performance_valid",
    "reference_status",
    "canonical_configuration",
)
"""Report metrics uploaded as KPIs."""
EXECUTION_SETTINGS = (
    "/app/asyncRendering",
    "/app/asyncRenderingLowLatency",
    "/renderer/multiGpu/currentGpuCount",
    "/rtx/rendermode",
    "/rtx/hydra/supportMultiTickRate",
    "/renderer/raytracingMotion/enabled",
)
"""Execution settings recorded with every report; the GPU count groups calibration runs."""


def parse_arguments(arguments: list[str]) -> dict[str, tuple[str, ...]]:
    """Group command-line arguments by flag, dropping runner flags and Kit settings.

    Args:
        arguments: Command-line arguments without the script path.

    Returns:
        Values per flag.

    Example:

    .. code-block:: python

        >>> from isaacsim.benchmark.services import validation_report as validation
        >>>
        >>> validation.parse_arguments(["--num-frames", "10", "--no-window", "--/app/x=1"])
        {'--num-frames': ('10',)}
    """
    parsed: dict[str, list[str]] = {}
    flag, skip = None, 0
    for token in arguments:
        if skip:
            skip -= 1
            continue
        if token.startswith("--/"):
            flag = None
        elif token.startswith("--"):
            name = token.split("=", 1)[0]
            if name in RUNNER_FLAGS:
                flag, skip = None, RUNNER_FLAGS[name] if "=" not in token else 0
            else:
                flag = name
                parsed[flag] = [token.split("=", 1)[1]] if "=" in token else []
        elif flag is not None:
            parsed[flag].append(token)
    return {name: tuple(values) for name, values in parsed.items()}


def match_variant(arguments: list[str], variants: dict[str, str]) -> str | None:
    """Return the canonical variant a run's arguments select, or None for a custom configuration.

    Args:
        arguments: Command-line arguments of the run, without the script path.
        variants: The profile's variants, name to argument string.

    Returns:
        The name of the variant whose arguments equal the run's, apart from runner flags and Kit settings.

    Example:

    .. code-block:: python

        >>> from isaacsim.benchmark.services import validation_report as validation
        >>>
        >>> validation.match_variant(["--num-frames", "10", "--no-window"], {"default": "--num-frames 10"})
        'default'
    """
    import shlex

    observed = parse_arguments(arguments)
    for name, entry in sorted(variants.items()):
        if observed == parse_arguments(shlex.split(entry)):
            return name
    return None


def find_reference_root(script: Path | None = None) -> Path | None:
    """Find the references that ship with the benchmarks, next to the running benchmark script.

    Scripts in ``benchmarks/`` and its subdirectories (such as ``workflows/``) share
    ``benchmarks/references``. This works in the source tree and in packaged builds.

    Args:
        script: Benchmark script; defaults to ``sys.argv[0]``.

    Returns:
        The reference root, or None when no references ship with the script.

    Example:

    .. code-block:: python

        >>> from isaacsim.benchmark.services import validation_report as validation
        >>>
        >>> root = validation.find_reference_root()
    """
    if script is None:
        if not sys.argv or not sys.argv[0]:
            return None
        script = Path(sys.argv[0])
    directory = Path(script).resolve().parent
    for candidate in (directory, directory.parent):
        if (candidate / REFERENCE_DIRECTORY).is_dir():
            return candidate / REFERENCE_DIRECTORY
    return None


def compute_statuses(checks: list[dict], reference: dict, canonical: bool) -> dict:
    """Derive report statuses from structural checks and the reference comparison.

    Args:
        checks: Structural checks with ``status`` 1 (pass), 0 (fail), or -1 (incomplete).
        reference: Result of ``compare_reference`` (``status`` 1, 0, or -1).
        canonical: Whether the run's arguments are a canonical variant.

    Returns:
        The five status metrics plus check counts.

    Example:

    .. code-block:: python

        >>> from isaacsim.benchmark.services import validation_report as validation
        >>>
        >>> validation.compute_statuses([{"status": 1}], {"status": 1}, True)["correctness_status"]
        1
    """
    executed = int(bool(checks) and all(check["status"] == 1 for check in checks))
    failed = sum(check["status"] == 0 for check in checks)
    reference_status = reference["status"]
    failure = bool(failed) or reference_status == 0
    return {
        "validation_execution_status": executed,
        "reference_status": reference_status,
        "canonical_configuration": int(canonical),
        "correctness_status": 0 if failure else 1 if executed and reference_status == 1 else -1,
        "performance_valid": int(executed == 1 and not failure),
        "required_checks_failed": failed + (reference_status == 0),
        "required_checks_incomplete": sum(check["status"] == -1 for check in checks),
    }


def _scalar(value: Any) -> int | float | None:
    """Return a finite JSON scalar, or None for anything else."""
    if isinstance(value, np.generic):
        value = value.item()
    if isinstance(value, bool):
        return int(value)
    if isinstance(value, int) or (isinstance(value, float) and math.isfinite(value)):
        return value
    return None


class ValidationReport:
    """Checks, scalar metrics, and artifacts for one retained benchmark end state.

    Args:
        benchmark_name: Measured workload name, also the reference benchmark ID.
        configuration: Output-affecting workload arguments, recorded with the report.
        output_root: Directory receiving ``<benchmark_name>/<run id>/``.
        reference_root: Root of the references; None means no reference exists.
        variant: Reference name of the run's canonical variant (``reference_name``); None for a custom
            configuration.
        reference_error: Why the run's reference cannot be selected; the comparison then fails with it.

    Example:

    .. code-block:: python

        >>> from pathlib import Path
        >>> from isaacsim.benchmark.services.validation_report import ValidationReport
        >>>
        >>> report = ValidationReport("benchmark_example", {"num_frames": 10}, Path("/tmp/validation"))
        >>> report.check("robot_count", True)
    """

    def __init__(
        self,
        benchmark_name: str,
        configuration: dict,
        output_root: Path,
        *,
        reference_root: Path | None = None,
        variant: str | None = None,
        reference_error: str | None = None,
    ) -> None:
        self.benchmark_name = benchmark_name
        self.configuration = configuration
        self.run_id = uuid.uuid4().hex
        self.directory = Path(output_root) / benchmark_name / self.run_id
        self.directory.mkdir(parents=True, exist_ok=False)
        self.reference_root = reference_root
        self.variant = variant
        self.reference_error = reference_error
        self.checks: list[dict] = []
        self.metrics: dict[str, int | float] = {}
        self.artifacts: list[dict] = []
        self.details: dict[str, Any] = {}
        self.started = time.perf_counter()

    def check(self, name: str, passed: bool, reason: str = "") -> None:
        """Record a required check.

        Args:
            name: Stable check name.
            passed: Whether the check passed.
            reason: Diagnostic explanation, kept with the check.

        Example:

        .. code-block:: python

            report.check("robot_count", len(robots) == 2, "Expected two robots")
        """
        self.checks.append({"name": name, "status": 1 if passed else 0, "reason": "" if passed else reason})

    def incomplete(self, name: str, reason: str) -> None:
        """Record a required check that could not run, which fails execution.

        Args:
            name: Stable check name.
            reason: Why the check could not complete.

        Example:

        .. code-block:: python

            report.incomplete("all_products_captured", "No output before the deadline")
        """
        self.checks.append({"name": name, "status": -1, "reason": reason})

    def add_artifact(self, path: Path) -> None:
        """Record a completed file inside the report directory.

        Args:
            path: Completed artifact file.

        Example:

        .. code-block:: python

            path = report.directory / "camera.json"
            path.write_text("{}")
            report.add_artifact(path)
        """
        self.artifacts.append(describe_file(Path(path), self.directory))

    def save_array(self, name: str, values: Any) -> np.ndarray:
        """Save an array artifact without changing its dtype, shape, or values.

        Args:
            name: Artifact name without extension.
            values: Array-like values.

        Returns:
            The saved array.

        Example:

        .. code-block:: python

            report.save_array("robot_0_position_m", [0.0, 1.0, 0.0])
        """
        array = np.asarray(values)
        path = self.directory / f"{name}.npy"
        np.save(path, array, allow_pickle=False)
        self.add_artifact(path)
        return array

    def save_json(self, name: str, value: Any) -> Path:
        """Save a JSON artifact.

        Args:
            name: Artifact name without extension.
            value: JSON-serializable value.

        Returns:
            Path of the written file.

        Example:

        .. code-block:: python

            report.save_json("product_0_class_coverage", coverage)
        """
        path = self.directory / f"{name}.json"
        path.write_text(json.dumps(value, indent=2, sort_keys=True, allow_nan=False) + "\n")
        self.add_artifact(path)
        return path

    def finalize(self) -> dict:
        """Compare with the reference, compute statuses, and write ``validation.json``.

        Returns:
            The written report.

        Example:

        .. code-block:: python

            result = report.finalize()
            print(result["metrics"]["validation_execution_status"])
        """
        invalid = sorted(name for name, value in self.metrics.items() if _scalar(value) is None)
        self.metrics = {name: _scalar(value) for name, value in self.metrics.items() if name not in invalid}
        if invalid:
            # Report integrity: only finite scalars are serializable metrics.
            self.check("finite_metrics", False, f"Nonfinite or nonscalar metrics removed: {invalid}")
        structural = list(self.checks)
        report = {
            "schema_version": REPORT_SCHEMA_VERSION,
            "contract_id": CONTRACT_ID,
            "benchmark_id": self.benchmark_name,
            "run_id": self.run_id,
            "configuration": self.configuration,
            "details": self.details,
            "artifacts": self.artifacts,
            "metrics": self.metrics,
        }
        if self.reference_error:
            reference = {"status": 0, "reason": self.reference_error, "comparisons": [], "variant": self.variant}
        else:
            reference = compare_reference(report, self.directory, self.reference_root, name=self.variant)
        self.details["reference"] = {key: value for key, value in reference.items() if key != "comparisons"}
        self.metrics.update(compute_statuses(structural, reference, self.variant is not None))
        self.metrics["validation_elapsed_ms"] = (time.perf_counter() - self.started) * 1000.0
        report["checks"] = structural + reference["comparisons"]
        try:
            text = json.dumps(report, indent=2, allow_nan=False)
        except (TypeError, ValueError) as error:
            # Details must not cost the statuses: keep only their error.
            self.details.clear()
            self.details["serialization_error"] = f"{type(error).__name__}: {error}"
            self.metrics.update(validation_execution_status=0, correctness_status=0, performance_valid=0)
            text = json.dumps(report, indent=2, default=str)
        (self.directory / "validation.json").write_text(text + "\n")
        return report

    def publish(self, benchmark: Any, phase: str = "validation") -> dict:
        """Finalize the report, store its statuses as KPIs, and print a summary.

        Args:
            benchmark: Benchmark whose ``store_custom_measurement`` receives the statuses.
            phase: KPI phase of the statuses.

        Returns:
            The written report.

        Example:

        .. code-block:: python

            result = report.publish(benchmark)
        """
        from isaacsim.benchmark.services.metrics.measurements import SingleMeasurement

        result = self.finalize()
        for name in STATUS_METRICS:
            benchmark.store_custom_measurement(phase, SingleMeasurement(name=name, value=self.metrics[name], unit=""))
        summary = {
            "benchmark": self.benchmark_name,
            "run_id": self.run_id,
            **{name: self.metrics[name] for name in STATUS_METRICS},
            "validation_elapsed_ms": round(self.metrics["validation_elapsed_ms"], 1),
            "report": str(self.directory / "validation.json"),
        }
        # Deliberate result output, visible even when Carb INFO messages are filtered.
        print(f"BENCHMARK_VALIDATION {json.dumps(summary)}", flush=True)
        for check in result["checks"]:
            if check["status"] != 1:
                print(f"BENCHMARK_VALIDATION_CHECK {json.dumps(check)}", flush=True)
        if self.metrics["reference_status"] != 1:
            print(f"BENCHMARK_VALIDATION_REFERENCE {json.dumps(self.details['reference']['reason'])}", flush=True)
        return result


def read_gpu_inventory(text: str) -> list[dict]:
    """Parse ``nvidia-smi --query-gpu=index,name,driver_version,compute_cap --format=csv,noheader``.

    Args:
        text: CSV output, one GPU per line.

    Returns:
        GPU index, name, driver, compute capability, and architecture per GPU.

    Example:

    .. code-block:: python

        >>> from isaacsim.benchmark.services import validation_report as validation
        >>>
        >>> validation.read_gpu_inventory("0, NVIDIA L40S, 595.58.03, 8.9")[0]["architecture"]
        'Ada'
    """
    gpus = []
    for line in text.splitlines():
        fields = [field.strip() for field in line.split(",")]
        if len(fields) == 4 and fields[0].isdigit():
            gpus.append(
                {
                    "index": int(fields[0]),
                    "name": fields[1],
                    "driver_version": fields[2],
                    "compute_cap": fields[3],
                    "architecture": gpu_architecture(fields[3]),
                }
            )
    return gpus


def read_cpu_model() -> str:
    """Return the host CPU model name.

    Returns:
        ``model name`` from ``/proc/cpuinfo`` on Linux, else ``platform.processor()``.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_report as validation

        cpu = validation.read_cpu_model()
    """
    try:
        for line in Path("/proc/cpuinfo").read_text().splitlines():
            if line.startswith("model name"):
                return line.split(":", 1)[1].strip()
    except OSError:
        pass
    return platform.processor() or platform.machine()


def collect_provenance(report: ValidationReport) -> None:
    """Record software and hardware identity; hardware never selects a reference.

    Args:
        report: Report receiving ``details.provenance``.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_report as validation

        validation.collect_provenance(report)
    """
    import omni.kit.app

    provenance = {
        "kit_version": omni.kit.app.get_app().get_build_version(),
        "host": platform.node(),
        "cpu_model": read_cpu_model(),
        "cpu_count": os.cpu_count(),
        "ci": {key: os.environ.get(key) for key in ("CI_PIPELINE_ID", "CI_JOB_ID", "CI_JOB_NAME", "CI_COMMIT_SHA")},
    }
    try:
        output = subprocess.run(
            ["nvidia-smi", "--query-gpu=index,name,driver_version,compute_cap", "--format=csv,noheader"],
            capture_output=True,
            text=True,
            check=True,
            timeout=10,
        ).stdout
        provenance["gpus"] = read_gpu_inventory(output)
    except (OSError, subprocess.SubprocessError) as error:
        provenance["gpu_inventory_error"] = f"{type(error).__name__}: {error}"
    report.details["provenance"] = provenance


def run_validation(
    benchmark: Any,
    configuration: dict,
    collect: Callable[[ValidationReport], None],
    *,
    reference_root: Path | None = None,
    phase: str = "validation",
    part: str | None = None,
) -> dict:
    """Stop benchmark recorders, collect validation evidence, and publish the report.

    A failing collector is recorded as the incomplete check ``capture_completed``; the report
    is still published. The caller writes benchmark metrics afterwards (``benchmark.stop()``).
    Workloads that measure several cases in one process validate each case under its own ``phase`` and
    ``part``; each part of a canonical variant has its own reference.

    Args:
        benchmark: Benchmark in its measured phase.
        configuration: Output-affecting workload arguments.
        collect: Callback recording checks, metrics, and artifacts on the report.
        reference_root: Root of the references; defaults to the ones that ship next to the running script.
        phase: KPI phase of the validation statuses.
        part: Name of this case within the run, such as ``population_1``; None when the run validates once.

    Returns:
        The published report.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_report as validation

        result = validation.run_validation(
            benchmark, {"num_robots": 1}, collect, phase="validation_1_robots", part="population_0"
        )
    """
    benchmark.begin_validation()
    import carb.settings
    from isaacsim.benchmark.services.benchmark_profiles import read_profiles
    from isaacsim.benchmark.services.fixed_step_start import START_CONTRACT

    policy = read_profiles().get(benchmark.benchmark_name)
    variant = match_variant(sys.argv[1:], policy["variants"]) if policy else None
    settings = carb.settings.get_settings()
    audit = getattr(benchmark, "loading_audit", None)
    sharing = None
    if variant and variant in policy.get("render_sharing_split", {}):
        # Documented exception to hardware-agnostic references, with the reason in the profile: the RTX
        # Real-Time 2.0 radiance cache (see ISIM-5417 for the RTX bug) gives a render product darker indirect light when
        # another product renders on the same GPU, so camera 0's golden depends on whether it renders alone.
        # Decided from the device masks the loading audit recorded; an unknown assignment fails below instead
        # of guessing. Measured with 1 to 3 co-resident products; the effect is binary (any other active product
        # on the same GPU). Remove the split (and its references) once the RTX issue is fixed.
        sharing_part, sharing = render_sharing_part(audit if isinstance(audit, dict) else {})
        if sharing_part:
            part = f"{part}_{sharing_part}" if part else sharing_part
    report = ValidationReport(
        benchmark.benchmark_name,
        configuration,
        Path(os.environ.get(OUTPUT_ENV) or DEFAULT_OUTPUT),
        reference_root=reference_root if reference_root is not None else find_reference_root(),
        variant=reference_name(variant, part) if variant else None,
        reference_error=(
            f"Reference not selected: render sharing undetermined ({sharing['error']})"
            if sharing and "error" in sharing
            else None
        ),
    )
    if sharing is not None:
        report.details["render_sharing"] = sharing
        report.check(
            "render_sharing_determined",
            "decision" in sharing,
            f"Cannot select the alone or shared reference: {sharing.get('error')}",
        )
    if isinstance(audit, dict):
        report.save_json("loading", audit)
        report.details["loading_audit_id"] = audit.get("audit_id")
    report.details["profile_policy"] = {"start_contract": START_CONTRACT, **policy} if policy else {}
    report.details["execution_mode"] = {key: settings.get(key) for key in EXECUTION_SETTINGS}
    try:
        from isaacsim.core.version import get_version

        version = get_version()
        report.details["isaac_sim_version"] = f"{version[2]}.{version[3]}"
        report.details["isaac_sim_build"] = list(version)
    except Exception as error:  # noqa: BLE001
        report.details["isaac_sim_version_error"] = f"{type(error).__name__}: {error}"
    try:
        collect(report)
    except Exception as error:  # noqa: BLE001
        report.incomplete("capture_completed", f"{type(error).__name__}: {error}")
    try:
        collect_provenance(report)
    except Exception as error:  # noqa: BLE001
        report.details["provenance_error"] = f"{type(error).__name__}: {error}"
    return report.publish(benchmark, phase)


def require_validation_execution(result: dict) -> None:
    """Raise when validation did not pass, after benchmark metrics are written.

    A canonical run passes only when its shipped reference matches; a custom configuration passes on its
    execution checks.

    Args:
        result: Published report.

    Raises:
        RuntimeError: If execution failed, a check failed, or the reference did not match.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_report as validation

        validation.require_validation_execution(result)
    """
    metrics = result["metrics"]
    if metrics["validation_execution_status"] != 1 or metrics["performance_valid"] != 1:
        failures = [check for check in result["checks"] if check["status"] != 1]
        reason = result["details"].get("reference", {}).get("reason", "")
        raise RuntimeError(f"Benchmark validation failed: {failures} {reason}".strip())


def finish_validation(
    benchmark: Any,
    configuration: dict,
    collect: Callable[[ValidationReport], None],
    *,
    reference_root: Path | None = None,
) -> dict:
    """Run validation, write benchmark metrics, then fail if validation did not pass.

    Benchmark metrics are written even when validation raises. Application shutdown remains the
    caller's responsibility.

    Args:
        benchmark: Benchmark in its measured phase.
        configuration: Output-affecting workload arguments.
        collect: Callback recording checks, metrics, and artifacts on the report.
        reference_root: Root of the references; defaults to the ones that ship next to the running script.

    Returns:
        The published report.

    Raises:
        RuntimeError: If validation did not pass.

    Example:

    .. code-block:: python

        finish_validation(benchmark, {"num_frames": n_frames}, collect_validation)
    """
    try:
        result = run_validation(benchmark, configuration, collect, reference_root=reference_root)
    except BaseException as error:
        try:
            benchmark.stop()
        except Exception as stop_error:  # noqa: BLE001
            error.add_note(f"Writing benchmark metrics also failed: {type(stop_error).__name__}: {stop_error}")
        raise
    benchmark.stop()
    require_validation_execution(result)
    return result


def stage_required_prims(stage: Any) -> list[str]:
    """Return every mesh prim path of the stage, including instance proxies.

    Args:
        stage: USD stage.

    Returns:
        Sorted mesh prim paths.

    Example:

    .. code-block:: python

        import omni.usd
        from isaacsim.benchmark.services import validation_report as validation

        meshes = validation.stage_required_prims(omni.usd.get_context().get_stage())
    """
    from pxr import Usd, UsdGeom

    return sorted(
        str(prim.GetPath())
        for prim in Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies())
        if prim.IsA(UsdGeom.Mesh)
    )


def _mdl_search_roots() -> list[tuple[Path, int]]:
    """Return MDL search roots, each with the number of its leading directories a module name may omit."""
    import carb.tokens

    tokens = carb.tokens.get_tokens_interface()
    roots = [(Path(tokens.resolve(token)) / "mdl", 2) for token in ("${kit}", "${exe-path}")]
    roots.extend(
        (Path(path), 0)
        for key in ("MDL_SYSTEM_PATH", "MDL_USER_PATH")
        for path in os.environ.get(key, "").split(os.pathsep)
        if path
    )
    return roots


def resolve_mdl_names(paths: list[str], roots: list[tuple[Path, int]]) -> list[str]:
    """Remove MDL search names that resolve under the renderer's MDL search roots.

    USD reports MDL module names such as ``OmniPBR.mdl`` as unresolved because the renderer,
    not USD, resolves them. ``depth`` leading directories of a search root may be omitted.

    Args:
        paths: Unresolved asset paths reported by USD.
        roots: MDL search roots and the number of omissible leading directories.

    Returns:
        The paths that remain unresolved.

    Example:

    .. code-block:: python

        >>> from isaacsim.benchmark.services import validation_report as validation
        >>>
        >>> validation.resolve_mdl_names(["/abs/missing.usd"], [])
        ['/abs/missing.usd']
    """
    pending = set(map(str, paths))
    names = {
        name
        for name in pending
        if name.endswith(".mdl")
        and not name.startswith(("/", "."))
        and ":" not in name
        and ".." not in Path(name).parts
    }
    for root, depth in roots:
        if not names or not root.is_dir():
            continue
        for file in root.rglob("*.mdl"):
            parts = file.relative_to(root).parts
            for drop in range(min(depth, len(parts) - 1) + 1):
                name = "/".join(parts[drop:])
                if name in names:
                    names.discard(name)
                    pending.discard(name)
    return sorted(pending)


def collect_stage(report: ValidationReport, stage: Any) -> None:
    """Check stage composition, that the scene has geometry, and that asset dependencies resolve.

    Run it after measurement: traversing a large stage during loading would add to the loading time.

    Args:
        report: Report receiving the checks.
        stage: USD stage after measurement.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_report as validation

        validation.collect_stage(report, stage)
    """
    from pxr import UsdUtils

    errors = [str(error) for error in stage.GetCompositionErrors()]
    meshes = stage_required_prims(stage)
    report.metrics.update(mesh_count=len(meshes), composition_errors=len(errors))
    report.check("stage_composition", not errors, "; ".join(errors[:20]))
    report.check("scene_geometry_present", bool(meshes), "The scene has no mesh")
    _, _, unresolved = UsdUtils.ComputeAllDependencies(stage.GetRootLayer().identifier)
    unresolved = resolve_mdl_names(unresolved, _mdl_search_roots())
    report.metrics["unresolved_assets"] = len(unresolved)
    report.check("dependencies_resolved", not unresolved, str(unresolved[:20]))
