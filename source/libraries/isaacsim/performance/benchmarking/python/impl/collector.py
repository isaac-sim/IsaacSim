# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Adapt resource metric providers to the benchmark runner."""

from __future__ import annotations

import importlib
import math
import os
import platform
import re
from contextlib import AbstractContextManager, nullcontext
from dataclasses import dataclass
from typing import Any

from isaacsim.performance.benchmarking.impl import profiles

_DOMAIN = "isaacsim.performance.benchmarking"
_MIB = 1024.0 * 1024.0
_GPU_SUFFIXES = (
    "utilization_ratio",
    "memory.used_bytes",
    "memory.reserved_bytes",
)
_GPU_METRIC_PATTERN = re.compile(r"^gpu\.(.+)\.(" + "|".join(map(re.escape, _GPU_SUFFIXES)) + r")$")


def _validate_resource_options(capture: bool) -> None:
    """Validate provider options shared by the public API and collector.

    Args:
        capture: Whether to retain native collection data.

    Raises:
        TypeError: If capture is not Boolean.

    """
    if not isinstance(capture, bool):
        raise TypeError("capture_collector must be a bool")


@dataclass(slots=True)
class _CollectorState:
    """Track run progress, owned native references, and capture export.

    Initialization and collection ownership are independent of run progress:
    startup can fail after acquiring a reference that cleanup must still release.
    """

    #: Provider startup completed.
    started: bool = False
    #: Close completed with no owned native references remaining.
    closed: bool = False

    #: This run acquired an initialization reference that still needs release.
    init_owned: bool = False
    #: This run acquired a collection reference that still needs release.
    collection_owned: bool = False

    #: Periodic collection started for this run's warmup and measurement.
    capture_started: bool = False
    #: Capture export was attempted, whether it succeeded or failed.
    capture_export_attempted: bool = False


@dataclass(frozen=True)
class _ResourceSnapshot:
    """Resource observations captured at one measured boundary."""

    process: profiles._ProcessSnapshot | None
    gpu: profiles._GpuSnapshot | None
    raw: dict[str, Any] | None


def _load_ovperf() -> Any:
    """Load the released native collector package.

    Returns:
        Imported ovperf-collector Python API.

    """
    return importlib.import_module("ovperf_collector")


def _preload_native() -> None:
    """Load the native collector library without initializing it.

    Native libraries resolve the collector once, at their first annotated operation, which workload construction or
    setup can reach. Loading it first keeps their later warmup and measurement regions recording. Any failure is left
    for :meth:`_ResourceCollector.start` to report.

    """
    try:
        _load_ovperf().get_version()
    except Exception:
        return


def _native_platform_supported() -> bool:
    """Return whether the released wheel supports this host platform.

    Returns:
        Whether the host is Linux x86_64/aarch64 or Windows x86_64.

    """
    return (platform.system(), platform.machine().lower()) in {
        ("Linux", "x86_64"),
        ("Linux", "aarch64"),
        ("Windows", "amd64"),
    }


def _native_error(native: Any, operation: str, status: int) -> RuntimeError:
    """Create a benchmark-facing native lifecycle error.

    Args:
        native: Loaded collector API supplying error details.
        operation: Name of the failed native operation.
        status: Native error status returned by the operation.

    Returns:
        Exception describing the failed operation and available native error details.

    """
    detail = native.get_last_error()
    suffix = f": {detail}" if detail else ""
    return RuntimeError(f"ovperf-collector {operation} failed with status {status}{suffix}")


def _current_observation(metrics: dict[str, Any], name: str) -> dict[str, Any] | None:
    """Return one available observation acquired by the current fresh request.

    Args:
        metrics: Observations from a native snapshot, keyed by metric name.
        name: Metric to retrieve.

    Returns:
        Observation with a finite numeric value, or ``None`` if it is missing,
        unavailable, stale, or has an invalid value.

    """
    observation = metrics.get(name)
    if not isinstance(observation, dict):
        return None
    if not observation.get("available") or not observation.get("fresh"):
        return None
    value = observation.get("value")
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        return None
    return observation


class _ResourceCollector:
    """Collect process and GPU boundary observations for one benchmark run.

    Args:
        metric_profiles: Metric profile names requested by the benchmark.
        run_id: Identifier stored in an optional collector artifact.
        capture: Whether to retain native collection data across warmup and measurement.

    Raises:
        TypeError: If capture is not Boolean.
    """

    def __init__(
        self,
        metric_profiles: tuple[str, ...],
        run_id: str,
        *,
        capture: bool = False,
    ) -> None:
        _validate_resource_options(capture)

        self._state = _CollectorState()
        self._capture = capture
        self._capture_samples: list[dict[str, Any]] = []
        self._domain: Any | None = None
        self._gpu_memory_architectures: dict[str, str] = {}
        self._measure_range: AbstractContextManager[Any] | None = None
        self._native: Any | None = None
        self._requested_gpu = "gpu" in metric_profiles
        self._requested_process = "process" in metric_profiles
        self._run_id = run_id
        self.capture_document: dict[str, Any] | None = None
        self.provenance: dict[str, Any] = {"backend": "none"}

    def start(self) -> None:
        """Initialize the native ovperf-collector and the resource providers requested by this run.

        Every run requires the native collector, whatever metric profiles it requests. A second call after a
        successful start does nothing.

        Raises:
            RuntimeError: If the platform is not Linux x86_64/aarch64 or Windows x86_64, the ovperf-collector
                package cannot be loaded or has no native snapshots, another owner already initialized it,
                native initialization fails, or requested GPU discovery is incomplete.

        """
        if self._state.started:
            return

        if not _native_platform_supported():
            raise RuntimeError("ovperf-collector requires Linux x86_64/aarch64 or Windows x86_64")
        self._start_native()

    def begin_collection(self) -> None:
        """Start periodic capture before warmup and keep it running through measurement.

        Does nothing when this run already owns collection or capture was not requested.

        Raises:
            RuntimeError: If the native API is not loaded, another owner is already collecting, or native
                collection fails to start.

        """  # noqa: DOC501
        if self._state.collection_owned:
            return
        if self._capture:
            native = self._native_api()
            if native.is_collecting():
                raise RuntimeError("ovperf-collector is already collecting for another owner")
            status = native.start_collection()
            self._state.collection_owned = status in (
                native.API_SUCCESS,
                native.API_ERROR_ALREADY_RUNNING,
            )
            if status == native.API_ERROR_ALREADY_RUNNING:
                release_error = self._release_collection()
                message = "ovperf-collector collection owner appeared during start"
                if release_error is not None:
                    message = f"{message}; {release_error}"
                raise RuntimeError(message)
            if status != native.API_SUCCESS:
                raise _native_error(native, "start_collection", status)
            self._state.capture_started = True

    def begin_measurement(self) -> None:
        """Begin native MEASURE tracing without restarting warmup collection.

        Raises:
            RuntimeError: If a measurement is already active, or starting collection fails (see
                :meth:`begin_collection`).

        """
        if self._measure_range is not None:
            raise RuntimeError("Resource measurement is already active")
        self.begin_collection()
        self._measure_range = self.range("MEASURE")
        self._measure_range.__enter__()

    def end_measurement(self) -> None:
        """End native MEASURE tracing and preserve optional capture data."""
        first_error: BaseException | None = None
        if self._state.collection_owned:
            first_error = self._release_collection()
        if self._measure_range is not None:
            measure_range = self._measure_range
            self._measure_range = None
            try:
                measure_range.__exit__(None, None, None)
            except BaseException as error:
                first_error = first_error or error
        if self._state.capture_started and not self._state.capture_export_attempted and first_error is None:
            try:
                self._preserve_capture()
            except BaseException as error:
                first_error = error
        if first_error is not None:
            raise first_error

    def snapshot(self) -> _ResourceSnapshot:
        """Capture a fresh resource boundary outside the benchmark stopwatch.

        Returns:
            Boundary observations for the requested profiles and optional native capture.
            Unrequested profiles are ``None``; raw native data is ``None``
            when no resource queries are needed.

        Raises:
            RuntimeError: If the provider cannot supply a snapshot or required GPU observations.

        """
        if not (self._requested_process or self._requested_gpu or self._capture):
            return _ResourceSnapshot(process=None, gpu=None, raw=None)
        native = self._native_api()
        document = native.snapshot(mode="fresh")
        metrics = document.get("metrics")
        if not isinstance(metrics, dict):
            raise RuntimeError("ovperf-collector fresh snapshot did not contain a metrics object")
        process = self._process_snapshot(metrics) if self._requested_process else None
        gpu = self._gpu_snapshot(metrics) if self._requested_gpu else None
        return _ResourceSnapshot(process=process, gpu=gpu, raw=document)

    def range(self, name: str) -> AbstractContextManager[Any]:
        """Create a native profiling range or a no-op context manager.

        Args:
            name: Label displayed in the profiling timeline.

        Returns:
            Profiling context manager, or a no-op context manager without a native domain.

        """
        if self._domain is None:
            return nullcontext()
        return self._domain.range(name)

    def record_sample(
        self,
        index: int,
        batch_size: int,
        elapsed_seconds: float,
        before: _ResourceSnapshot,
        after: _ResourceSnapshot,
        *,
        cpu_before: float,
        cpu_after: float,
    ) -> None:
        """Retain boundary records for one measured sample when capture is enabled.

        Args:
            index: Zero-based measured sample index.
            batch_size: Number of workload invocations in the sample.
            elapsed_seconds: Workload wall-clock duration in seconds.
            before: Resource observations captured before the workload stopwatch.
            after: Resource observations captured after the workload stopwatch.
            cpu_before: Cumulative process CPU seconds read before the workload stopwatch.
            cpu_after: Cumulative process CPU seconds read after the workload stopwatch.

        """
        if not self._capture:
            return
        self._capture_samples.append(
            {
                "index": index,
                "batch_size": batch_size,
                "elapsed_seconds": elapsed_seconds,
                "before": {
                    "snapshot": before.raw,
                    "process_cpu_seconds": cpu_before,
                },
                "after": {
                    "snapshot": after.raw,
                    "process_cpu_seconds": cpu_after,
                },
            }
        )

    def close(self) -> None:
        """Release every provider reference acquired by this collector."""
        if self._state.closed:
            return
        first_error: BaseException | None = None
        try:
            self.end_measurement()
        except BaseException as error:
            first_error = error
        if self._state.init_owned:
            release_error = self._release_initialization()
            first_error = first_error or release_error
        self._state.closed = not self._state.collection_owned and not self._state.init_owned
        if first_error is not None:
            raise first_error

    def _start_native(self) -> None:
        """Prepare the released native collector with exclusive ownership.

        Raises:
            RuntimeError: If the ovperf-collector package cannot be loaded or has no native snapshots, another
                owner already initialized it, native initialization fails, or requested GPU discovery is
                incomplete.

        """  # noqa: DOC501
        try:
            native = _load_ovperf()
        except (ImportError, OSError) as error:
            raise RuntimeError("The ovperf backend requires ovperf-collector") from error
        if not native.SUPPORTED:
            raise RuntimeError("ovperf-collector native snapshots are unavailable on this host")
        native_version = native.get_version()
        if native.is_initialized():
            raise RuntimeError("ovperf-collector is already initialized by another owner")

        # Use native metric defaults with NVML-backed GPU utilization.
        status = native.init(
            component=_DOMAIN,
            gpu=self._requested_gpu or self._capture,
            gpm=False,
        )
        self._native = native
        self._state.init_owned = status in (native.API_SUCCESS, native.API_ERROR_ALREADY_RUNNING)
        if status == native.API_ERROR_ALREADY_RUNNING:
            release_error = self._release_initialization()
            message = "ovperf-collector initialization owner appeared during init"
            if release_error is not None:
                message = f"{message}; {release_error}"
            raise RuntimeError(message)
        if status != native.API_SUCCESS:
            raise _native_error(native, "init", status)

        if self._requested_gpu:
            hardware = native.hardware_info()
            capability = hardware.get("capability", {})
            discovery = capability.get("gpu_discovery", "unknown")
            if discovery != "ready" or not hardware.get("gpus"):
                detail = capability.get("gpu_discovery_error") or "no complete NVIDIA GPU inventory"
                raise RuntimeError(f"ovperf-collector GPU discovery {discovery}: {detail}")
            self._gpu_memory_architectures = {
                str(gpu["index"]): profiles._gpu_memory_architecture(gpu.get("pci_bus_id")) for gpu in hardware["gpus"]
            }

        self._domain = native.Domain(_DOMAIN)
        self._state.started = True
        self.provenance = {
            "backend": "ovperf",
            "wrapper_version": native.__version__,
            "native_version": ".".join(str(part) for part in native_version),
        }
        if self._requested_gpu:
            self.provenance["gpu_memory_architecture"] = self._gpu_memory_architectures

    def _process_snapshot(self, metrics: dict[str, Any]) -> profiles._ProcessSnapshot:
        """Translate native observations to a process memory snapshot.

        Args:
            metrics: Observations from a native snapshot, keyed by metric name.

        Returns:
            Process snapshot with RSS in mebibytes, or ``None`` for RSS when unavailable.

        """
        rss = _current_observation(metrics, "process.memory.rss_bytes")
        rss_mib = float(rss["value"]) / _MIB if rss is not None else None
        return profiles._ProcessSnapshot(rss_mib=rss_mib)

    def _gpu_snapshot(self, metrics: dict[str, Any]) -> profiles._GpuSnapshot:
        """Translate native observations to GPU boundary snapshots.

        Args:
            metrics: Observations from a native snapshot, keyed by metric name.

        Returns:
            Device snapshots with independent process activity and memory availability.
            Either process field is ``None`` when its observation is unavailable.
            Device VRAM is ``None`` for confirmed unified-memory devices.

        Raises:
            RuntimeError: If no devices or required fresh device observations are reported.

        """
        device_names = {match.group(1) for name in metrics if (match := _GPU_METRIC_PATTERN.match(name)) is not None}
        if not device_names:
            raise RuntimeError("ovperf-collector fresh snapshot did not report any GPU devices")

        devices: list[profiles._GpuDeviceSnapshot] = []
        current_pid = os.getpid()
        for device_name in sorted(device_names):
            unified_memory = self._gpu_memory_architectures.get(device_name) == "unified"
            required: dict[str, dict[str, Any]] = {}
            for suffix in _GPU_SUFFIXES:
                if unified_memory and suffix.startswith("memory."):
                    continue
                observation = _current_observation(metrics, f"gpu.{device_name}.{suffix}")
                if observation is None:
                    raise RuntimeError(
                        f"ovperf-collector GPU observation {suffix!r} is missing, unavailable, or not fresh"
                    )
                required[suffix] = observation

            process = _current_observation(
                metrics,
                f"gpu.{device_name}.process.pid{current_pid}.memory_bytes",
            )
            activity = _current_observation(metrics, f"gpu.{device_name}.process.pid{current_pid}.active_count")
            devices.append(
                profiles._GpuDeviceSnapshot(
                    utilization=float(required["utilization_ratio"]["value"]),
                    vram_used_mib=(
                        None
                        if unified_memory
                        else (
                            float(required["memory.used_bytes"]["value"])
                            + float(required["memory.reserved_bytes"]["value"])
                        )
                        / _MIB
                    ),
                    process_vram_used_mib=float(process["value"]) / _MIB if process is not None else None,
                    process_active=bool(activity["value"]) if activity is not None else None,
                )
            )
        return profiles._GpuSnapshot(devices=tuple(devices))

    def _release_collection(self) -> BaseException | None:
        """Release this collector's native collection reference.

        Returns:
            ``None`` after a successful release, or an error with ownership retained for retry.

        """
        native = self._native_api()
        status = native.stop_collection()
        if status != native.API_SUCCESS:
            return _native_error(native, "stop_collection", status)
        self._state.collection_owned = False
        return None

    def _release_initialization(self) -> BaseException | None:
        """Release this collector's native initialization reference.

        Returns:
            ``None`` after a successful release, or an error with ownership retained for retry.

        """
        native = self._native_api()
        status = native.shutdown()
        if status != native.API_SUCCESS:
            return _native_error(native, "shutdown", status)
        self._state.init_owned = False
        return None

    def _preserve_capture(self) -> None:
        """Retain the collector artifact before native shutdown clears the run.

        Raises:
            RuntimeError: If the native API is not loaded or another owner is still collecting.

        """
        native = self._native_api()
        self._state.capture_export_attempted = True
        if native.is_collecting():
            raise RuntimeError("Cannot capture ovperf-collector while another owner is still collecting")
        self.capture_document = {
            "schema": "isaacsim.performance.benchmarking.collector.v1",
            "run_id": self._run_id,
            "collection_scope": "warmup_and_measurement",
            "clocks": {
                "snapshot_timestamp": "absolute CLOCK_MONOTONIC seconds",
                "native_run_t": "seconds relative to ovperf-collector initialization",
                "process_cpu_seconds": "cumulative process CPU seconds from time.process_time()",
            },
            "samples": self._capture_samples,
            "run": native.run(),
        }

    def _native_api(self) -> Any:
        """Return the loaded native collector API.

        Returns:
            Loaded ovperf-collector Python API.

        Raises:
            RuntimeError: If the native API has not been loaded.

        """
        if self._native is None:
            raise RuntimeError("ovperf-collector native API is not loaded")
        return self._native
