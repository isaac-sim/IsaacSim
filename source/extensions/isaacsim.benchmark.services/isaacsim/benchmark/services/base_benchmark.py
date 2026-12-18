# SPDX-FileCopyrightText: Copyright (c) 2018-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Benchmark base classes and helpers for performance measurement."""

import json
import os
import tempfile
import time
import uuid
from collections.abc import Callable, Iterator, Mapping, Sequence
from pathlib import Path

import carb
import carb.logging
import isaacsim.core.experimental.utils.stage as stage_utils
import omni.kit.app
import omni.kit.test
import omni.usd
from isaacsim.benchmark.services import utils
from isaacsim.benchmark.services.benchmark_profiles import read_profiles

# Import all recorders to trigger decorator registration (intentionally unused imports)
from isaacsim.benchmark.services.datarecorders import app_frametime  # noqa: F401
from isaacsim.benchmark.services.datarecorders import cpu_continuous  # noqa: F401
from isaacsim.benchmark.services.datarecorders import gpu_frametime  # noqa: F401
from isaacsim.benchmark.services.datarecorders import hardware  # noqa: F401
from isaacsim.benchmark.services.datarecorders import memory  # noqa: F401
from isaacsim.benchmark.services.datarecorders import physics_frametime  # noqa: F401
from isaacsim.benchmark.services.datarecorders import physics_step_interval  # noqa: F401
from isaacsim.benchmark.services.datarecorders import render_frametime  # noqa: F401
from isaacsim.benchmark.services.datarecorders import rtf_stability  # noqa: F401
from isaacsim.benchmark.services.datarecorders import runtime  # noqa: F401
from isaacsim.benchmark.services.datarecorders import (
    InputContext,
    MeasurementDataRecorderRegistry,
)
from isaacsim.benchmark.services.datarecorders.interface import MeasurementDataRecorder
from isaacsim.benchmark.services.fixed_step_start import (
    START_CONTRACT,
    FixedStepWarmup,
    classify_render_products,
    export_physics_transforms,
    initialize_simulation,
    read_start_policy,
)
from isaacsim.benchmark.services.loading import LoadingReadiness, app_snapshot, physics_state, stage_loading_steps
from isaacsim.benchmark.services.metrics import backend, measurements, report
from isaacsim.storage.native import get_assets_root_path, get_assets_root_path_async

logger = utils.set_up_logging(__name__)


# Default recorders used if none specified
DEFAULT_RECORDERS = [
    "app_frametime",
    "physics_frametime",
    "runtime",
    "memory",
    "cpu_continuous",
    "hardware",
]


def _defer_paused_streaming(classes: Mapping[str, dict]) -> bool:
    """Return whether to defer the renderer streaming drain from paused readiness to the warmup boundary.

    Streaming progresses only as products render. A tick-rate camera, or a declared set with no product that
    renders while paused (only RTX lidar and radar), renders nothing until simulation time advances, so its
    streaming cannot drain in paused readiness. It progresses during the playing fixed warmup instead. The
    boundary drain after the warmup is paused too, so for a set with no paused-rendering product it only lets
    asynchronous loaders finish and records an unsettled boundary (``UNSETTLED_WITHOUT_PAUSED_RENDER``); a set
    with a paused-rendering product keeps the paused drain and the fatal boundary timeout.

    Args:
        classes: Product classifications from ``classify_render_products``.

    Returns:
        Whether paused readiness skips the streaming drain, which the boundary drain then performs.
    """
    timed = [entry for entry in classes.values() if entry["kind"] == "time_driven"]
    paused = [entry for entry in classes.values() if entry["kind"] == "camera"]
    return any(entry["camera_source"] for entry in timed) or bool(timed and not paused)


def set_sync_mode() -> None:
    """Enable synchronous USD and material loading.

    This adjusts Kit settings to block until assets and materials are fully
    loaded, which helps produce deterministic benchmark measurements.

    Example:

    .. code-block:: python

        set_sync_mode()
    """
    carb_settings = carb.settings.get_settings()
    if carb_settings.get("/app/asyncRendering"):
        logger.warning("Async rendering is enabled, setting sync mode might not work")
    carb_settings.set("/omni.kit.plugin/syncUsdLoads", True)
    carb_settings.set("/rtx-defaults/materialDb/syncLoads", True)
    carb_settings.set("/rtx-defaults/hydra/materialSyncLoads", True)


class _BaseIsaacBenchmarkCore:
    """Core benchmark functionality shared between sync and async implementations."""

    def _initialize_benchmark(
        self,
        benchmark_name: str,
        backend_type: str,
        report_generation: bool,
        workflow_metadata: dict | None,
        recorders: list[str] | None,
    ) -> None:
        """Initialize common benchmark state and recorders.

        Args:
            benchmark_name: Name of benchmark to use in outputs.
            backend_type: Type of backend used to collect and print metrics.
            report_generation: Whether to generate a formatted report.
            workflow_metadata: Metadata describing the benchmark workflow.
            recorders: List of recorder names to use, or None for defaults.
        """
        self._loading_log_handle = None
        self._loading_errors: list[str] = []
        self._loading_failed = False
        self.loading_audit: dict | None = None
        self.benchmark_name = benchmark_name
        self.report = report_generation
        self._test_phases: list[measurements.TestPhase] = []

        self.settings = carb.settings.get_settings()
        version, _, _ = utils.get_kit_version_branch()
        prefix = f"{benchmark_name}_{version}"

        self.context: InputContext | None = InputContext(
            artifact_prefix=prefix,
            kit_version=version,
            phase="benchmark",
        )

        # Use provided recorders or defaults
        if recorders is None:
            recorders = DEFAULT_RECORDERS.copy()

        # Instantiate recorders from registry
        self.recorders: list[MeasurementDataRecorder] | None = []
        self._active_recorders: set[MeasurementDataRecorder] = set()  # Track which recorders are currently collecting
        for recorder_name in recorders:
            recorder_class = MeasurementDataRecorderRegistry.get(recorder_name)
            if recorder_class:
                self.recorders.append(recorder_class(self.context))
                logger.info("Loaded recorder: %s", recorder_name)
            else:
                logger.warning("Unknown recorder: %s (skipped)", recorder_name)

        self._metrics_output_folder = self.settings.get(
            "/exts/isaacsim.benchmark.services/metrics/metrics_output_folder"
        )

        if not self._metrics_output_folder:
            self._metrics_output_folder = tempfile.gettempdir()

        # Create report
        if self.report:
            logger.info("Generating formatted report")
            self.final_report = report.Report()

        # Get metrics backend
        logger.info("Using metrics backend = %s", backend_type)
        self._metrics = backend.MetricsBackend.get_instance(instance_type=backend_type)

        # Generate workflow-level metadata
        self._metadata: list[measurements.MetadataBase] = [
            measurements.StringMetadata(name="workflow_name", data=self.benchmark_name)
        ]
        if workflow_metadata:
            if "metadata" in workflow_metadata:
                self._metadata.extend(measurements.TestPhase.metadata_from_dict(workflow_metadata))
            else:
                logger.warning(
                    "workflow_metadata provided, but missing expected 'metadata' entry. Metadata will not be read."
                )

        logger.info("Local folder location = %s", self._metrics_output_folder)
        logger.info("Starting")
        self.benchmark_start_time = time.time()
        self.test_mode = os.getenv("ISAAC_TEST_MODE") == "1"
        logger.info("Test mode = %s", self.test_mode)

    def _close_loading_log(self) -> None:
        if getattr(self, "_loading_log_handle", None) is not None:
            # Drain native queued errors on this thread. A Python ILogging callback
            # on worker threads can deadlock a native wait that holds the GIL.
            omni.kit.app.get_app().get_log_event_stream().pump()
            self._loading_log_handle = None

    def _observe_loading_error(self, event: object) -> None:
        if event.payload.get("level", 0) >= carb.logging.LEVEL_ERROR and len(self._loading_errors) < 20:
            self._loading_errors.append(f"{event.payload.get('source', '')}: {event.payload.get('message', '')}")

    def _abort_loading(self) -> None:
        self._close_loading_log()
        self._loading_failed = True
        for recorder in self._active_recorders:
            if hasattr(recorder, "stop_collecting"):
                recorder.stop_collecting()
        self._active_recorders.clear()

    def _check_loading_phase(self) -> None:
        if getattr(self, "_loading_failed", False):
            raise RuntimeError("Benchmark loading previously failed; start a new benchmark")
        if self.context is None or not self.context.phase.startswith("loading") or not self._active_recorders:
            raise RuntimeError("finish_loading requires an active loading phase")

    def _begin_fixed_step_start(
        self,
        render_products: Sequence[str],
        required_aovs: Mapping[str, Sequence[str]] | None,
        timeout_seconds: float = 300.0,
    ) -> tuple[dict, FixedStepWarmup]:
        """Split the product manifest, initialize physics without playing, and arm the fixed warmup.

        Args:
            render_products: Every declared render product of the workload.
            required_aovs: Required AOV names keyed by render-product path.
            timeout_seconds: Wall-clock budget of the boundary streaming drain when a declared product renders
                while paused.

        Returns:
            Readiness plan and the armed fixed warmup.

        Raises:
            ValueError: If the product manifest is invalid.
            RuntimeError: If the timeline is playing or the run loop cannot give a fixed start.
        """
        products = list(render_products)
        if any(not isinstance(path, str) or not path.startswith("/") for path in products):
            raise ValueError("Every expected render product must have an absolute USD path")
        if len(set(products)) != len(products):
            raise ValueError("Expected render-product paths must be unique")
        aovs = {path: sorted(names) for path, names in (required_aovs or {}).items()}
        if set(aovs) - set(products):
            raise ValueError("Required AOVs must refer to an expected render product")
        classes = classify_render_products(omni.usd.get_context().get_stage(), products)
        paused = [path for path in products if classes[path]["kind"] == "camera"]
        timed = [path for path in products if classes[path]["kind"] == "time_driven"]
        policy = read_start_policy(self.benchmark_name, read_profiles())
        # Initialization performs PhysX warm-start steps once; nothing steps again until playback.
        initialize_simulation()
        export_physics_transforms()
        warmup = FixedStepWarmup(
            policy,
            timed,
            aovs,
            {path: classes[path]["rate_hz"] for path in timed},
            streaming_required=bool(products),
            drain_timeout_seconds=timeout_seconds,
            # Without a paused-rendering product nothing renders during the boundary drain.
            has_paused_renderers=bool(paused),
        )
        plan = {
            "products": products,
            "classes": classes,
            "paused": paused,
            "timed": timed,
            "required_aovs": aovs,
            "paused_aovs": {path: names for path, names in aovs.items() if path in paused},
            # Tick-rate cameras, and sets with no paused-rendering product, render (and stream) only as simulation
            # time advances; their streaming drains at the boundary after the warmup.
            "defer_streaming": _defer_paused_streaming(classes),
        }
        return plan, warmup

    def _record_fixed_step_start(self, audit: dict, plan: dict, warmup: FixedStepWarmup) -> None:
        """Merge paused readiness and fixed warmup evidence into one boundary audit.

        Args:
            audit: Completed paused-readiness audit, updated in place.
            plan: Readiness plan returned by ``_begin_fixed_step_start``.
            warmup: Completed fixed warmup.
        """
        audit.update(
            schema_version=3,
            start_contract=START_CONTRACT,
            expected_render_products=plan["products"],
            render_sources=plan["classes"],
            paused_render_products=plan["paused"],
            time_driven_products=plan["timed"],
            required_aovs=plan["required_aovs"],
            paused_readiness_completed=audit["readiness_completed"],
            physics_at_paused_completion=audit["physics_at_completion"],
            readiness_completed=app_snapshot(),
            physics_at_completion=physics_state(),
            start_state=warmup.evidence,
        )
        audit["products"].update(warmup.product_evidence())

    def _finish_loading_steps(
        self,
        render_products: Sequence[str],
        warmup_frames: int,
        timeout_seconds: float,
        required_aovs: Mapping[str, Sequence[str]] | None,
        before_benchmark: Callable[[], None] | None,
    ) -> Iterator[str]:
        """Run paused readiness and the fixed warmup, then stop loading and write the audit.

        Shared by the sync and async ``finish_loading``; the caller performs each requested update.

        Args:
            render_products: Expected product paths; empty explicitly means no rendering.
            warmup_frames: Minimum paused app updates before readiness can complete.
            timeout_seconds: Wall-clock budget of paused readiness, and separately of the boundary streaming drain
                when a declared product renders while paused.
            required_aovs: Required AOV names per product, if applicable.
            before_benchmark: Queue external commands without updating or changing the rendered scene.

        Yields:
            None: Request for exactly one more application update.

        Raises:
            RuntimeError: If loading fails, physics steps while paused, or the fixed warmup misses its state.
            TimeoutError: If paused readiness exceeds its deadline.
        """
        self._check_loading_phase()
        readiness = None
        warmup = None
        try:
            plan, warmup = self._begin_fixed_step_start(render_products, required_aovs, timeout_seconds)
            readiness = LoadingReadiness(
                plan["paused"],
                plan["paused_aovs"],
                timeout_seconds,
                streaming_required=bool(plan["products"]),
                defer_streaming=plan["defer_streaming"],
            )
            yield from readiness.steps(warmup_frames)
            readiness.close()
            audit = readiness.audit
            yield from warmup.steps()
            self._record_fixed_step_start(audit, plan, warmup)
            if before_benchmark is not None:
                before_benchmark()
                if (
                    physics_state() != audit["physics_at_completion"]
                    or omni.kit.app.get_app().get_update_number() != audit["readiness_completed"]["app_update"]
                ):
                    raise RuntimeError("Pre-benchmark command hook advanced the application or simulation")
        except BaseException as error:
            # Scripts may close the app before a propagating traceback prints; keep the reason in the log.
            logger.error("finish_loading failed: %s: %s", type(error).__name__, error)
            self._abort_loading()
            raise
        finally:
            if readiness is not None:
                readiness.close()
            if warmup is not None:
                warmup.close()
        self._complete_loading(audit)

    def _complete_loading(self, audit: dict) -> None:
        """Stop loading timers, then persist boundary evidence before measurement starts.

        Args:
            audit: Completed loading-readiness audit to retain at the phase boundary.
        """
        self._close_loading_log()
        if self._loading_errors:
            self._abort_loading()
            raise RuntimeError("Errors during benchmark loading: " + "; ".join(self._loading_errors))
        audit["loading_errors"] = []
        self._store_measurements_impl()
        # Loading recorders are stopped; nothing below is timed.
        audit["loading_stopped"] = app_snapshot()
        audit["loading_runtime_ms"] = {item.name: item.value for item in self._test_phases[-1].measurements}.get(
            "Runtime"
        )
        audit.update(audit_id=uuid.uuid4().hex, benchmark_id=self.benchmark_name, phase=self.context.phase)
        audit["execution_mode"] = {
            "/app/runLoops/main/manualModeEnabled": self.settings.get_as_bool("/app/runLoops/main/manualModeEnabled"),
            "/app/asyncRendering": self.settings.get_as_bool("/app/asyncRendering"),
            "/app/asyncRenderingLowLatency": self.settings.get_as_bool("/app/asyncRenderingLowLatency"),
            "/renderer/multiGpu/currentGpuCount": self.settings.get("/renderer/multiGpu/currentGpuCount"),
        }
        audit["loading_settings"] = {
            name: self.settings.get(name)
            for name in ("/omni.kit.plugin/syncUsdLoads", "/rtx/materialDb/syncLoads", "/rtx/hydra/materialSyncLoads")
        }
        self.loading_audit = audit
        directory = Path(self._metrics_output_folder)
        directory.mkdir(parents=True, exist_ok=True)
        serialized = json.dumps(audit, allow_nan=False)
        (directory / f"loading_{audit['audit_id']}.json").write_text(serialized + "\n")
        # Deliberate result output: visible even when Carb INFO messages are filtered.
        print(f"BENCHMARK_LOADING_AUDIT {serialized}", flush=True)

    def _run_warmup_sync(self, n_frames: int) -> None:
        """Run warmup frames synchronously without recording.

        Args:
            n_frames: Number of app update frames to run.
        """
        logger.info("Running %d warmup frames", n_frames)
        app = omni.kit.app.get_app()
        for _ in range(n_frames):
            app.update()

    async def _run_warmup_async(self, n_frames: int) -> None:
        """Run warmup frames asynchronously without recording.

        Args:
            n_frames: Number of app update frames to run.
        """
        logger.info("Running %d warmup frames (async)", n_frames)
        app = omni.kit.app.get_app()
        for _ in range(n_frames):
            await app.next_update_async()

    def set_phase(
        self,
        phase: str,
        start_recording_frametime: bool = True,
        start_recording_runtime: bool = True,
        warmup_frames: int = 0,
    ) -> None:
        """Set the active benchmarking phase and start recorders.

        Args:
            phase: Name of the phase, used in output.
            start_recording_frametime: False to skip frametime recorders.
            start_recording_runtime: False to skip runtime recorder.
            warmup_frames: Number of app update frames to run before starting
                recorders. Use this instead of statistical outlier trimming to
                exclude startup transients from measurements.

        Raises:
            RuntimeError: If the benchmark context or recorders are not initialized.

        Example:

        .. code-block:: python

            benchmark.set_phase("loading", start_recording_frametime=False)
            benchmark.set_phase("benchmark", warmup_frames=30)
        """
        context = self.context
        if context is None:
            raise RuntimeError("Benchmark context is not initialized")
        recorders = self.recorders
        if recorders is None:
            raise RuntimeError("Recorders are not initialized")

        logger.info("Starting phase: %s", phase)
        context.phase = phase

        if warmup_frames > 0:
            self._run_warmup_sync(warmup_frames)

        self._start_recorders(start_recording_frametime, start_recording_runtime, phase)

    def _start_recorders(self, start_recording_frametime: bool, start_recording_runtime: bool, phase: str) -> None:
        """Activate and start the appropriate recorders for the current phase.

        Args:
            start_recording_frametime: Whether to start frametime recorders.
            start_recording_runtime: Whether to start runtime recorders.
            phase: Name of the phase to assign to started recorders.

        Raises:
            RuntimeError: If recorders are not initialized.
        """
        recorders = self.recorders
        if recorders is None:
            raise RuntimeError("Recorders are not initialized")

        # Frametime recorders - only start if requested
        frametime_recorders = {
            "AppFrametimeRecorder",
            "PhysicsFrametimeRecorder",
            "PhysicsStepIntervalRecorder",
            "GPUFrametimeRecorder",
            "RenderFrametimeRecorder",
            "RtfStabilityRecorder",
        }

        # Always-on recorders - collect in every phase
        always_on_recorders = {
            "CPUContinuousRecorder",
            "MemoryRecorder",
            "HardwareSpecRecorder",
        }

        # Active recorders should already be cleared by store_measurements()
        # If not (e.g., set_phase called without store_measurements), clear them now
        if self._active_recorders:
            logger.warning(
                "Active recorders not cleared before new phase. "
                "Ensure store_measurements() is called before set_phase()."
            )
            self._active_recorders.clear()

        # Errors logged while loading fail finish_loading.
        self._close_loading_log()
        if phase.startswith("loading"):
            self._loading_errors = []
            log_events = omni.kit.app.get_app().get_log_event_stream()
            log_events.pump()
            self._loading_log_handle = log_events.create_subscription_to_pop(
                self._observe_loading_error, name="benchmark_loading_errors"
            )

        # Start appropriate recorders
        for recorder in recorders:
            recorder_name = recorder.__class__.__name__
            should_activate = False

            # Frametime recorders - conditional
            if recorder_name in frametime_recorders:
                if start_recording_frametime:
                    should_activate = True
                else:
                    logger.debug("Skipped %s for phase '%s' (frametime disabled)", recorder_name, phase)

            # Runtime recorder - conditional
            elif recorder_name == "RuntimeRecorder":
                if start_recording_runtime:
                    should_activate = True
                else:
                    logger.debug("Skipped %s for phase '%s' (runtime disabled)", recorder_name, phase)

            # Always-on recorders (including stateless ones like Memory and Hardware)
            elif recorder_name in always_on_recorders:
                should_activate = True

            # Custom recorders - always activate them
            else:
                should_activate = True

            # Activate recorder: start collecting if it has the method, otherwise just track it
            if should_activate:
                if hasattr(recorder, "start_collecting"):
                    recorder.start_collecting()
                    logger.debug("Started %s for phase '%s'", recorder_name, phase)
                else:
                    logger.debug("Activated stateless recorder %s for phase '%s'", recorder_name, phase)
                self._active_recorders.add(recorder)

    def _store_measurements_impl(self) -> None:
        """Stop active recorders and collect their data."""
        context = self.context
        if context is None:
            raise RuntimeError("Benchmark context is not initialized")
        # Stop only the recorders that were started in this phase
        for recorder in self._active_recorders:
            if hasattr(recorder, "stop_collecting"):
                recorder.stop_collecting()

        # Retrieve metrics, metadata, and artifacts only from active recorders
        run_measurements = []
        run_metadata = []
        run_artifacts = []
        for m in self._active_recorders:
            data = m.get_data()
            run_measurements.extend(data.measurements)
            run_metadata.extend(data.metadata)
            run_artifacts.extend(data.artefacts)

        # Create a new test phase to store these measurements
        test_phase = measurements.TestPhase(
            phase_name=context.phase, measurements=run_measurements, metadata=run_metadata
        )
        # Update test phase metadata with phase name and benchmark metadata
        test_phase.metadata.extend(self._metadata)
        test_phase.metadata.append(measurements.StringMetadata(name="phase", data=context.phase))
        self._test_phases.append(test_phase)

        # Clear active recorders after storing measurements
        self._active_recorders.clear()

    def _finalize_impl(self) -> None:
        """Finalize metrics collection and write output files.

        Raises:
            RuntimeError: If ``finish_loading`` failed; its partial measurements are not published.
        """
        self._close_loading_log()
        if getattr(self, "_loading_failed", False):
            raise RuntimeError("Cannot publish benchmark metrics after loading readiness failed")
        if not os.path.exists(self._metrics_output_folder):
            os.mkdir(path=self._metrics_output_folder)

        randomize_filename_prefix = self.settings.get(
            "/exts/isaacsim.benchmark.services/metrics/randomize_filename_prefix"
        )

        logger.info("Stopping")

        if not self._test_phases:
            logger.warning(
                "No test phases collected. After set_phase(), store_measurements() should be called. "
                "No metrics will be written."
            )
            return

        logger.info("Writing metrics data.")
        logger.info("Metrics type = %s", type(self._metrics).__name__)

        # Finalize by adding all test phases to the backend metrics
        for test_phase in self._test_phases:
            self._metrics.add_metrics(test_phase)
            if self.report:
                self.final_report.add_metric_phase(test_phase)

        self._metrics.finalize(self._metrics_output_folder, randomize_filename_prefix)
        if self.report:
            self.final_report.create_report()

        self.test_run = None
        self.recorders = None
        self.context = None

    def begin_validation(self) -> None:
        """Stop the measured phase's recorders before validation probes attach.

        Performs no app update. A phase already stored with ``store_measurements`` is not stored
        again. Validation statuses are published to the ``validation`` phase.

        Raises:
            RuntimeError: If loading failed or no measured (``benchmark``) phase is active.

        Example:

        .. code-block:: python

            benchmark.begin_validation()
        """
        context = self.context
        if getattr(self, "_loading_failed", False) or context is None or not context.phase.startswith("benchmark"):
            raise RuntimeError("Validation requires a measured benchmark phase after successful loading")
        if self._active_recorders:
            self._store_measurements_impl()
        context.phase = "validation"
        logger.info("Starting validation with benchmark recorders stopped")

    def _store_custom_measurement_impl(self, phase_name: str, custom_measurement: measurements.Measurement) -> None:
        """Store a custom measurement for a specific phase.

        Args:
            phase_name: The phase name to which the measurement belongs.
            custom_measurement: The measurement object to store.
        """
        if isinstance(self._metrics, backend.OmniPerfKPIFile) and not isinstance(
            custom_measurement, measurements.SingleMeasurement
        ):
            carb.log_warn(
                "OmniPerfKPIFile supports only SingleMeasurement custom measurements. "
                f"{type(custom_measurement).__name__} '{custom_measurement.name}' for phase '{phase_name}' "
                "will not be written; use JSONFileMetrics to preserve this measurement type."
            )

        # Check if the phase already exists
        existing_phase = next((phase for phase in self._test_phases if phase.phase_name == phase_name), None)

        if existing_phase:
            # Add the custom measurement to the existing phase
            existing_phase.measurements.append(custom_measurement)
            logger.info("Stored %s for phase '%s'", custom_measurement, phase_name)
        else:
            # If the phase does not exist, create a new test phase
            new_test_phase = measurements.TestPhase(
                phase_name=phase_name, measurements=[custom_measurement], metadata=[]
            )
            # Update test phase metadata with phase name and benchmark metadata
            new_test_phase.metadata.extend(self._metadata)
            new_test_phase.metadata.append(measurements.StringMetadata(name="phase", data=phase_name))

            # Add the new test phase to the list of test phases
            self._test_phases.append(new_test_phase)

            logger.info("Created new phase '%s' and stored %s", phase_name, custom_measurement)


class BaseIsaacBenchmark(_BaseIsaacBenchmarkCore):
    """Benchmark class for standalone (synchronous) scripts.

    Args:
        benchmark_name: Name of benchmark to use in outputs.
        backend_type: Type of backend used to collect and print metrics.
        report_generation: Whether to generate a formatted report.
        workflow_metadata: Metadata describing benchmark.
        recorders: List of recorder names to use, or None for defaults.

    Example:

    .. code-block:: python

        benchmark = BaseIsaacBenchmark(benchmark_name="MyBenchmark", workflow_metadata={"metadata": []})
        benchmark.set_phase("loading")
        # load stage, configure sim, etc.
        benchmark.store_measurements()
        benchmark.set_phase("benchmark")
        # run benchmark
        benchmark.store_measurements()
        benchmark.stop()
    """

    def __init__(
        self,
        benchmark_name: str = "BaseIsaacBenchmark",
        backend_type: str = "OmniPerfKPIFile",
        report_generation: bool = True,
        workflow_metadata: dict | None = None,
        recorders: list[str] | None = None,
    ) -> None:
        set_sync_mode()

        self.assets_root_path = get_assets_root_path()
        if self.assets_root_path is None:
            logger.error("Could not find Isaac Sim assets folder")
            return

        self._initialize_benchmark(
            benchmark_name=benchmark_name,
            backend_type=backend_type,
            report_generation=report_generation,
            workflow_metadata=workflow_metadata or {},
            recorders=recorders,
        )

    def run_warmup(self, n_frames: int) -> None:
        """Run warmup frames without recording any metrics.

        Call before ``set_phase`` to let the renderer, physics, and JIT
        pipelines stabilise so that the subsequent phase captures only
        steady-state behaviour.

        Args:
            n_frames: Number of app update frames to run.

        Example:

        .. code-block:: python

            benchmark.run_warmup(30)
            benchmark.set_phase("benchmark")
        """
        self._run_warmup_sync(n_frames)

    def stop(self) -> None:
        """Stop benchmarking and write accumulated metrics to file.

        Example:

        .. code-block:: python

            benchmark.stop()
        """
        self._finalize_impl()

    def store_measurements(self) -> None:
        """Store measurements and metadata collected during the previous phase.

        Example:

        .. code-block:: python

            benchmark.store_measurements()
        """
        self._store_measurements_impl()

    def finish_loading(
        self,
        render_products: Sequence[str],
        *,
        warmup_frames: int = 15,
        timeout_seconds: float = 300.0,
        required_aovs: Mapping[str, Sequence[str]] | None = None,
        benchmark_phase: str = "benchmark",
        before_benchmark: Callable[[], None] | None = None,
    ) -> None:
        """Drain loading while paused, run the fixed warmup, and start measurement.

        Call after final sensor, graph, camera, and controller setup, with the timeline not
        playing. Physics is initialized without playback and must not step while loading
        drains. Declared camera products must render while paused. The profile's fixed number
        of playing updates follows; its step count, simulation time, and time-driven sensor
        outputs are verified, never waited for. USD loading during the warmup fails the start;
        renderer streaming is recorded and, if still busy at the boundary, finishes with the
        timeline paused and physics held. When no declared product renders while paused, that
        drain waits at most ``fixed_step_start.UNRENDERED_DRAIN_S`` and may leave streaming busy, which is recorded.
        Frame-time stabilization belongs to measurement.

        Args:
            render_products: Expected product paths; empty explicitly means no rendering.
            warmup_frames: Minimum paused app updates before readiness can complete.
            timeout_seconds: Wall-clock budget of paused readiness, and separately of the boundary streaming drain
                when a declared product renders while paused.
            required_aovs: Required AOV names per product, if applicable.
            benchmark_phase: Name of the measurement phase to start on success.
            before_benchmark: Queue external commands without updating or changing the rendered scene.

        Raises:
            RuntimeError: If loading fails, physics steps while paused, or the fixed warmup misses its state.
            TimeoutError: If paused readiness exceeds its deadline.

        Example:

        .. code-block:: python

            benchmark.finish_loading([viewport.render_product_path])
        """
        steps = self._finish_loading_steps(
            render_products, warmup_frames, timeout_seconds, required_aovs, before_benchmark
        )
        try:
            for _ in steps:
                omni.kit.app.get_app().update()
        finally:
            steps.close()
        self.set_phase(benchmark_phase)

    def fully_load_stage(self, usd_path: str) -> None:
        """Load a USD stage and block until it is fully loaded.

        Args:
            usd_path: Path to USD stage.

        Raises:
            RuntimeError: If the stage could not be opened.

        Example:

        .. code-block:: python

            benchmark.fully_load_stage("/path/to/scene.usd")
        """
        result, _ = stage_utils.open_stage(usd_path)
        if not result:
            raise RuntimeError(f"Failed to open USD stage: {usd_path}")
        for _ in stage_loading_steps():
            omni.kit.app.get_app().update()

    def store_custom_measurement(self, phase_name: str, custom_measurement: measurements.Measurement) -> None:
        """Store a custom measurement for the current benchmark.

        ``OmniPerfKPIFile`` writes only ``SingleMeasurement`` custom measurements.
        Other measurement types produce a warning and are omitted from its KPI output.

        Args:
            phase_name: The phase name to which the measurement belongs.
            custom_measurement: The measurement object to store.

        Example:

        .. code-block:: python

            benchmark.store_custom_measurement("warmup", custom_measurement)
        """
        self._store_custom_measurement_impl(phase_name, custom_measurement)


class BaseIsaacBenchmarkAsync(_BaseIsaacBenchmarkCore, omni.kit.test.AsyncTestCase):
    """Benchmark class for async test cases.

    Example:

    .. code-block:: python

        class MyBenchmark(BaseIsaacBenchmarkAsync):
            async def setUp(self):
                await super().setUp()

            async def test_my_benchmark(self):
                await self.set_phase("loading")
                await self.fully_load_stage("path/to/stage.usd")
                await self.store_measurements()

                await self.set_phase("benchmark", warmup_frames=30)
                # ... run benchmark ...
                await self.store_measurements()

            async def tearDown(self):
                await super().tearDown()
    """

    async def setUp(
        self,
        backend_type: str = "JSONFileMetrics",
        report_generation: bool = False,
        workflow_metadata: dict | None = None,
        recorders: list[str] | None = None,
    ) -> None:
        """Must be awaited by derived benchmarks to properly set up the benchmark.

        Args:
            backend_type: Type of backend used to collect and print metrics.
            report_generation: Whether to generate a formatted report.
            workflow_metadata: Metadata describing the benchmark workflow.
            recorders: List of recorder names to use, or None for defaults.
        """
        set_sync_mode()

        self.assets_root_path = await get_assets_root_path_async()
        if self.assets_root_path is None:
            logger.error("Could not find Isaac Sim assets folder")
            return

        await omni.usd.get_context().new_stage_async()
        await omni.kit.app.get_app().next_update_async()

        # Use test method name as benchmark name for async tests
        benchmark_name = getattr(self, "_testMethodName", "AsyncBenchmark")

        self._initialize_benchmark(
            benchmark_name=benchmark_name,
            backend_type=backend_type,
            report_generation=report_generation,
            workflow_metadata=workflow_metadata or {},
            recorders=recorders,
        )

    async def run_warmup(self, n_frames: int) -> None:
        """Run warmup frames asynchronously without recording any metrics.

        Args:
            n_frames: Number of app update frames to run.

        Example:

        .. code-block:: python

            await benchmark.run_warmup(30)
        """
        await self._run_warmup_async(n_frames)

    async def set_phase(
        self,
        phase: str,
        start_recording_frametime: bool = True,
        start_recording_runtime: bool = True,
        warmup_frames: int = 0,
    ) -> None:
        """Set the active benchmarking phase and start recorders (async).

        Args:
            phase: Name of the phase, used in output.
            start_recording_frametime: False to skip frametime recorders.
            start_recording_runtime: False to skip runtime recorder.
            warmup_frames: Number of app update frames to run before starting
                recorders.

        Example:

        .. code-block:: python

            await benchmark.set_phase("benchmark", warmup_frames=30)
        """
        context = self.context
        if context is None:
            raise RuntimeError("Benchmark context is not initialized")
        recorders = self.recorders
        if recorders is None:
            raise RuntimeError("Recorders are not initialized")

        logger.info("Starting phase: %s", phase)
        context.phase = phase

        if warmup_frames > 0:
            await self._run_warmup_async(warmup_frames)

        # Delegate to the shared recorder-start logic (skip the sync warmup path)
        self._start_recorders(start_recording_frametime, start_recording_runtime, phase)

    async def tearDown(self) -> None:
        """Tear down the benchmark and finalize metrics."""
        # Wait for stage to finish loading
        while stage_utils.is_stage_loading():
            print("asset still loading, waiting to finish")
            await omni.kit.app.get_app().next_update_async()
        await omni.kit.app.get_app().next_update_async()

        self._finalize_impl()

        await omni.kit.app.get_app().next_update_async()

    async def store_measurements(self) -> None:
        """Store measurements and metadata collected during the previous phase.

        Example:

        .. code-block:: python

            await benchmark.store_measurements()
        """
        self._store_measurements_impl()

    async def finish_loading(
        self,
        render_products: Sequence[str],
        *,
        warmup_frames: int = 15,
        timeout_seconds: float = 300.0,
        required_aovs: Mapping[str, Sequence[str]] | None = None,
        benchmark_phase: str = "benchmark",
        before_benchmark: Callable[[], None] | None = None,
    ) -> None:
        """Async equivalent of ``BaseIsaacBenchmark.finish_loading``.

        Cancellation releases readiness and warmup observers and prevents publication of
        incomplete loading measurements.

        Args:
            render_products: Expected product paths; empty explicitly means no rendering.
            warmup_frames: Minimum paused app updates before readiness can complete.
            timeout_seconds: Wall-clock budget of paused readiness, and separately of the boundary streaming drain
                when a declared product renders while paused.
            required_aovs: Required AOV names per product, if applicable.
            benchmark_phase: Name of the measurement phase to start on success.
            before_benchmark: Queue external commands without updating or changing the rendered scene.

        Raises:
            RuntimeError: If loading fails, physics steps while paused, or the fixed warmup misses its state.
            TimeoutError: If paused readiness exceeds its deadline.

        Example:

        .. code-block:: python

            await benchmark.finish_loading([viewport.render_product_path])
        """
        steps = self._finish_loading_steps(
            render_products, warmup_frames, timeout_seconds, required_aovs, before_benchmark
        )
        try:
            for _ in steps:
                await omni.kit.app.get_app().next_update_async()
        finally:
            steps.close()
        await self.set_phase(benchmark_phase)

    async def fully_load_stage(self, usd_path: str) -> None:
        """Open a stage and wait for it to fully load.

        Args:
            usd_path: Path to USD stage.

        Raises:
            RuntimeError: If the stage could not be opened.

        Example:

        .. code-block:: python

            await benchmark.fully_load_stage("/path/to/scene.usd")
        """
        result, _ = stage_utils.open_stage(usd_path)
        if not result:
            raise RuntimeError(f"Failed to open USD stage: {usd_path}")
        for _ in stage_loading_steps():
            await omni.kit.app.get_app().next_update_async()

    async def store_custom_measurement(self, phase_name: str, custom_measurement: measurements.Measurement) -> None:
        """Store a custom measurement for the current benchmark.

        ``OmniPerfKPIFile`` writes only ``SingleMeasurement`` custom measurements.
        Other measurement types produce a warning and are omitted from its KPI output.

        Args:
            phase_name: The phase name to which the measurement belongs.
            custom_measurement: The measurement object to store.

        Example:

        .. code-block:: python

            await benchmark.store_custom_measurement("warmup", custom_measurement)
        """
        self._store_custom_measurement_impl(phase_name, custom_measurement)
