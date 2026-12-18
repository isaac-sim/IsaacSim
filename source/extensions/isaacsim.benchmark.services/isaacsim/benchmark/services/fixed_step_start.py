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

"""Hardware-independent benchmark start: no physics during readiness, then a fixed warmup.

Variable-length loading readiness runs with the timeline not playing, so physics never
steps while assets stream. A declared number of playing app updates follows. The service
verifies the resulting step count, simulation time, and time-driven sensor output instead
of waiting for them, so every hardware configuration enters measurement in the same state.

Policy and verification helpers use only the standard library. Kit modules are imported
only where runtime state is read.
"""

from __future__ import annotations

import math
import time
from collections.abc import Callable, Iterable, Iterator, Mapping, Sequence
from dataclasses import dataclass

START_CONTRACT = "fixed_step_start_v1"
TIMELINE_PLAYBACK = "timeline_playback"
EXPLICIT_STEPPING = "explicit_stepping"
START_MODES = (TIMELINE_PLAYBACK, EXPLICIT_STEPPING)
STREAMING_IGNORED = "ignored"
STREAMING_DRAIN_AT_BOUNDARY = "drain_at_boundary"
DEFAULT_WARMUP_UPDATES = 20
DEFAULT_DRAIN_TIMEOUT_S = 300.0
UNRENDERED_DRAIN_S = 10.0
"""Boundary drain budget when no declared product renders at a held simulation time.

Only asynchronous loaders can still finish then; render-dependent streaming (texture feedback) cannot.
"""
UNSETTLED_WITHOUT_PAUSED_RENDER = "unsettled_without_paused_render"
SENSOR_RATE_ATTRIBUTES = ("omni:sensor:tickRate", "omni:sensor:Core:scanRateBaseHz")
_TIME_TOLERANCE_S = 1e-9


@dataclass(frozen=True)
class StartPolicy:
    """Declared start policy for one benchmark profile.

    Args:
        warmup_updates: Playing app updates between paused readiness and measurement.
        start_mode: ``timeline_playback`` or ``explicit_stepping``.
        source: Origin of the policy, ``profile`` or ``default``.

    Raises:
        ValueError: If the policy is malformed.
    """

    warmup_updates: int
    start_mode: str
    source: str = "profile"

    def __post_init__(self) -> None:
        if type(self.warmup_updates) is not int or self.warmup_updates < 0:
            raise ValueError("Warmup updates must be a nonnegative integer")
        if self.start_mode not in START_MODES:
            raise ValueError(f"Unknown benchmark start mode: {self.start_mode}")
        if self.start_mode == EXPLICIT_STEPPING and self.warmup_updates:
            raise ValueError("Explicit-stepping workloads advance physics themselves and declare no warmup updates")


def read_start_policy(benchmark_name: str, profiles: Mapping[str, Mapping] | None) -> StartPolicy:
    """Return the declared start policy, or the default for an unprofiled benchmark.

    Args:
        benchmark_name: Benchmark identity used as the profile key.
        profiles: Packaged benchmark profiles keyed by benchmark name.

    Returns:
        Validated start policy for the benchmark.

    Example:

    .. code-block:: python

        >>> read_start_policy("benchmark_unprofiled", {}).warmup_updates
        20
    """
    profile = (profiles or {}).get(benchmark_name)
    if profile is None:
        return StartPolicy(DEFAULT_WARMUP_UPDATES, TIMELINE_PLAYBACK, "default")
    return StartPolicy(profile["warmup_updates"], profile["start_mode"])


def compute_steps_per_update(app_dt: float, physics_dt: float) -> int:
    """Return the integral number of physics steps in one fixed app update.

    Args:
        app_dt: Fixed run-loop step size in seconds.
        physics_dt: Physics step size in seconds.

    Returns:
        Physics steps per app update.

    Raises:
        ValueError: If either step is invalid or the app step is not an integral multiple of the physics step.

    Example:

    .. code-block:: python

        >>> compute_steps_per_update(1 / 30, 1 / 60)
        2
    """
    if not all(
        isinstance(value, (int, float)) and math.isfinite(value) and value > 0 for value in (app_dt, physics_dt)
    ):
        raise ValueError(f"App and physics steps must be finite and positive: app={app_dt}, physics={physics_dt}")
    ratio = app_dt / physics_dt
    steps = round(ratio)
    if steps < 1 or not math.isclose(ratio, steps, rel_tol=1e-6, abs_tol=1e-6):
        raise ValueError(f"App step {app_dt} s is not an integral multiple of physics step {physics_dt} s")
    return steps


def compute_minimum_warmup_updates(sensor_rates_hz: Iterable[float | None], app_dt: float) -> int:
    """Size the warmup from the slowest time-driven sensor.

    The first full scan completes one period after play and arrives after a few frames of
    render latency. Two periods plus two updates covers both on every supported renderer.

    Args:
        sensor_rates_hz: Output rates of the time-driven sensors; unknown rates are ignored.
        app_dt: Fixed run-loop step size in seconds.

    Returns:
        Minimum warmup updates, or 0 when no sensor rate is known.

    Example:

    .. code-block:: python

        >>> compute_minimum_warmup_updates([10.0], 1 / 60)
        14
    """
    rates = [rate for rate in sensor_rates_hz if rate is not None and math.isfinite(rate) and rate > 0]
    if not rates:
        return 0
    period_updates = math.ceil(1.0 / min(rates) / app_dt - 1e-9)
    return 2 * period_updates + 2


def require_fixed_step_size(run_loop: Mapping) -> None:
    """Reject a run loop without a positive fixed step, from which steps per update are derived.

    Args:
        run_loop: Run-loop observations from :func:`read_run_loop`.

    Raises:
        RuntimeError: If the main run loop has no positive fixed step size.

    Example:

    .. code-block:: python

        >>> require_fixed_step_size({"manual_step_size_s": 1 / 60})
    """
    step = run_loop.get("manual_step_size_s")
    if not isinstance(step, (int, float)) or not math.isfinite(step) or step <= 0:
        raise RuntimeError(
            "Fixed-step benchmark start requires the fixed-timestep main run loop "
            f"(/app/runLoops/main/manualModeEnabled=true): {dict(run_loop)}"
        )


def measurement_rendering_violations(run_loop: Mapping) -> list[str]:
    """Name the run-loop settings that make playback unsupported for measurement.

    Async rendering during playback is unsupported: a playing benchmark must render
    synchronously and run the fixed-timestep loop. While the timeline is paused, these
    settings are not required.

    Args:
        run_loop: Run-loop observations from :func:`read_run_loop`.

    Returns:
        Human-readable violations; empty when measurement can run.

    Example:

    .. code-block:: python

        >>> measurement_rendering_violations({"manual_mode": True, "async_rendering": False})
        []
    """
    violations = []
    if run_loop.get("async_rendering") or run_loop.get("async_rendering_low_latency"):
        violations.append(
            "benchmarks require synchronous rendering while measuring "
            "(/app/asyncRendering and /app/asyncRenderingLowLatency must be false during playback)"
        )
    if not run_loop.get("manual_mode"):
        violations.append(
            "benchmarks require the fixed-timestep main run loop during playback "
            "(/app/runLoops/main/manualModeEnabled=true)"
        )
    return violations


def check_physics_hold(initial: Mapping, current: Mapping, playing: bool) -> None:
    """Fail when anything advances physics during paused readiness.

    Args:
        initial: Physics clocks observed when readiness started.
        current: Physics clocks observed now.
        playing: Whether the timeline is playing now.

    Raises:
        RuntimeError: If the timeline plays or the physics step count or time changes.

    Example:

    .. code-block:: python

        >>> clocks = {"physics_steps": 2, "physics_time_s": 2 / 60}
        >>> check_physics_hold(clocks, dict(clocks), playing=False)
    """
    if playing:
        raise RuntimeError("Timeline started playing during paused loading readiness")
    if (current["physics_steps"], current["physics_time_s"]) != (initial["physics_steps"], initial["physics_time_s"]):
        raise RuntimeError(
            "Physics advanced during paused loading readiness; a workload component steps physics without playback: "
            f"{dict(initial)} -> {dict(current)}"
        )


def verify_warmup(evidence: Mapping) -> list[str]:
    """Compare a completed fixed warmup with the state it must produce.

    Args:
        evidence: Warmup evidence assembled by :class:`FixedStepWarmup`.

    Returns:
        Human-readable violations; empty when the warmup produced the expected state.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services.fixed_step_start import verify_warmup

        violations = verify_warmup(warmup.evidence)
    """
    violations = []
    start, end = evidence["physics_at_play"], evidence["physics_at_end"]
    if evidence["updates_run"] != evidence["warmup_updates"]:
        violations.append(f"ran {evidence['updates_run']} warmup updates instead of {evidence['warmup_updates']}")
    if end["physics_steps"] != evidence["expected_physics_steps"]:
        violations.append(
            f"physics steps {end['physics_steps']} differ from expected {evidence['expected_physics_steps']}"
        )
    if not math.isclose(
        end["physics_time_s"], evidence["expected_physics_time_s"], rel_tol=1e-9, abs_tol=_TIME_TOLERANCE_S
    ):
        violations.append(
            f"physics time {end['physics_time_s']} s differs from expected {evidence['expected_physics_time_s']} s"
        )
    if evidence["start_mode"] == TIMELINE_PLAYBACK and not evidence["timeline_playing_at_end"]:
        violations.append("timeline is not playing at the measurement boundary")
    if evidence["start_mode"] == EXPLICIT_STEPPING and evidence["timeline_playing_at_end"]:
        violations.append("explicit-stepping workload left the timeline playing")
    for sample in evidence["loading_samples"]:
        violations.append(f"USD stage loading started during the fixed warmup: {sample}")
    drain = evidence.get("boundary_drain", {})
    if drain.get("outcome") == "timeout":
        violations.append(
            f"renderer streaming did not finish within {drain['timeout_s']} s after the fixed warmup "
            f"({drain['updates']} render-only updates)"
        )
    if drain.get("physics_before") is not None and drain.get("physics_after") != drain["physics_before"]:
        violations.append(f"physics advanced during the boundary streaming drain: {drain}")
    for path in evidence["time_driven_products"]:
        required = set(evidence["required_aovs"].get(path, []))
        outputs = [
            output
            for output in evidence["sensor_outputs"].get(path, [])
            if output["aovs"]
            and required <= set(output["aovs"])
            and len(output["resolution"]) == 2
            and all(value > 0 for value in output["resolution"])
            and output["status"] != 3
            and start["physics_time_s"] < output["observed_physics_time_s"] <= end["physics_time_s"]
        ]
        if not outputs:
            violations.append(
                f"time-driven sensor produced no output within simulation time "
                f"({start['physics_time_s']}, {end['physics_time_s']}] s: {path}"
            )
    return violations


def read_run_loop() -> dict:
    """Read the main run-loop mode, step size, and rendering execution mode.

    Returns:
        Run-loop observations recorded in the loading audit.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services.fixed_step_start import read_run_loop

        run_loop = read_run_loop()
        print(run_loop["manual_mode"], run_loop["manual_step_size_s"])
    """
    import carb.settings

    settings = carb.settings.get_settings()
    observed = {
        "manual_mode_setting": settings.get_as_bool("/app/runLoops/main/manualModeEnabled"),
        "rate_limit_enabled": settings.get_as_bool("/app/runLoops/main/rateLimitEnabled"),
        "async_rendering": settings.get_as_bool("/app/asyncRendering"),
        "async_rendering_low_latency": settings.get_as_bool("/app/asyncRenderingLowLatency"),
        "loop_runner": None,
        "manual_mode": settings.get_as_bool("/app/runLoops/main/manualModeEnabled"),
        "manual_step_size_s": None,
    }
    try:
        from omni.kit.loop import _loop

        runner = _loop.acquire_loop_interface()
        observed.update(
            loop_runner="omni.kit.loop-isaac",
            manual_mode=bool(runner.get_manual_mode()),
            manual_step_size_s=float(runner.get_manual_step_size()),
        )
    except (ImportError, AttributeError, RuntimeError):
        # Without the Isaac loop runner there is no queryable fixed step; the check rejects it.
        pass
    return observed


def read_sensor_rate_hz(prim: object) -> float | None:
    """Return the authored output rate of a sensor prim, if any.

    Args:
        prim: USD prim targeted by a render product.

    Returns:
        Positive authored rate in hertz, or None when no rate is authored.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services.fixed_step_start import read_sensor_rate_hz

        rate_hz = read_sensor_rate_hz(stage.GetPrimAtPath("/World/Lidar"))
    """
    for name in SENSOR_RATE_ATTRIBUTES:
        attribute = prim.GetAttribute(name)
        value = attribute.Get() if attribute and attribute.HasAuthoredValue() else None
        if isinstance(value, (int, float)) and math.isfinite(value) and value > 0:
            return float(value)
    return None


def classify_render_products(stage: object, paths: Sequence[str]) -> dict[str, dict]:
    """Separate products that render while paused from products driven by simulation time.

    USD cameras without an authored tick rate render on every app update, including while
    paused. RTX lidar and radar products, and cameras with an authored tick rate, produce
    output only as simulation time advances. They are verified after the fixed warmup.

    Args:
        stage: Live USD stage containing the benchmark workload.
        paths: Declared render-product paths.

    Returns:
        Classification, render source, and authored rate for each product.

    Raises:
        ValueError: If a product does not have exactly one existing render source.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services.fixed_step_start import classify_render_products

        classes = classify_render_products(stage, ["/Render/OmniverseKit/HydraTextures/rp_0"])
    """
    from pxr import UsdGeom, UsdRender

    classes = {}
    for path in paths:
        product = UsdRender.Product(stage.GetPrimAtPath(path))
        targets = product.GetCameraRel().GetTargets() if product else []
        if len(targets) != 1 or not stage.GetPrimAtPath(targets[0]):
            raise ValueError(f"Expected one existing render source for {path}")
        source = stage.GetPrimAtPath(targets[0])
        rate = read_sensor_rate_hz(source)
        camera = source.IsA(UsdGeom.Camera)
        classes[path] = {
            "kind": "camera" if camera and rate is None else "time_driven",
            "camera_source": camera,
            "render_source_path": str(targets[0]),
            "render_source_type": source.GetTypeName(),
            "rate_hz": rate,
        }
    return classes


def initialize_simulation() -> dict:
    """Create physics state and tensor views without playing the timeline.

    PhysX performs its two warm-start steps once. Physics does not step again until the
    timeline plays. Use this before setting initial task state that needs physics views.

    Returns:
        Simulation clocks after initialization.

    Raises:
        RuntimeError: If the timeline is playing.

    Example:

    .. code-block:: python

        >>> from isaacsim.benchmark.services.fixed_step_start import initialize_simulation
        >>>
        >>> initialize_simulation()["physics_steps"]
        2
    """
    import isaacsim.core.experimental.utils.app as app_utils
    from isaacsim.benchmark.services.loading import physics_state
    from isaacsim.core.simulation_manager import SimulationManager

    if app_utils.is_playing():
        raise RuntimeError("Initialize benchmark physics before the timeline plays")
    SimulationManager.initialize_physics()
    return physics_state()


def play_fixed_updates(updates: int, update: Callable[[], None] | None = None) -> dict:
    """Play for an exact number of app updates, then pause.

    Use this only for setup that executes on playback ticks, such as graphs that create
    their render products on the first tick. The step count is fixed, so the resulting
    state does not depend on hardware.

    Args:
        updates: Positive number of playing app updates.
        update: Application-update callback; defaults to the Kit app update.

    Returns:
        Simulation clocks after the timeline is paused.

    Raises:
        ValueError: If the update count is not positive.
        RuntimeError: If the timeline is already playing.

    Example:

    .. code-block:: python

        >>> from isaacsim.benchmark.services.fixed_step_start import play_fixed_updates
        >>>
        >>> state = play_fixed_updates(1)
    """
    import isaacsim.core.experimental.utils.app as app_utils
    import omni.kit.app
    from isaacsim.benchmark.services.loading import physics_state

    if type(updates) is not int or updates < 1:
        raise ValueError("Fixed setup playback requires a positive integer update count")
    if app_utils.is_playing():
        raise RuntimeError("Fixed setup playback requires a timeline that is not playing")
    app_utils.play()
    for _ in range(updates):
        (update or omni.kit.app.get_app().update)()
    app_utils.pause()
    return physics_state()


def export_physics_transforms() -> None:
    """Write current PhysX poses to USD without stepping, so paused views show the prepared state.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services.fixed_step_start import export_physics_transforms, initialize_simulation

        initialize_simulation()
        export_physics_transforms()
    """
    import omni.physx
    from isaacsim.core.simulation_manager import SimulationManager

    if SimulationManager.is_simulating():
        omni.physx.get_physx_interface().update_transformations(False, True, False)


class FixedStepWarmup:
    """Play for a declared number of updates, then verify the resulting state.

    Args:
        policy: Declared start policy for the benchmark.
        time_driven_products: Render products verified after the warmup.
        required_aovs: Required AOV names keyed by render-product path.
        sensor_rates_hz: Authored output rates keyed by time-driven product path.
        streaming_required: Whether renderer streaming is tracked; a nonrendering workload cannot drain it.
            Streaming during the warmup is recorded. If it is still busy at the boundary, the timeline pauses and
            render-only updates run, with physics held, until it is idle.
        drain_timeout_seconds: Wall-clock budget for the boundary streaming drain.
        has_paused_renderers: Whether a declared product renders while the timeline is paused (a camera or viewport
            without a tick rate). Without one, nothing renders during the paused drain, so render-dependent
            streaming cannot progress: the drain is bounded by ``UNRENDERED_DRAIN_S`` and an unsettled
            boundary is recorded instead of failing.

    Raises:
        RuntimeError: If a playback start lacks a fixed step size.
        ValueError: If the products or physics step are invalid.
    """

    def __init__(
        self,
        policy: StartPolicy,
        time_driven_products: Sequence[str] = (),
        required_aovs: Mapping[str, Sequence[str]] | None = None,
        sensor_rates_hz: Mapping[str, float | None] | None = None,
        streaming_required: bool = True,
        drain_timeout_seconds: float = DEFAULT_DRAIN_TIMEOUT_S,
        has_paused_renderers: bool = True,
    ) -> None:
        import carb.eventdispatcher
        import omni.hydratexture
        import omni.usd
        from isaacsim.core.simulation_manager import SimulationManager

        if len(set(time_driven_products)) != len(time_driven_products):
            raise ValueError("Time-driven products must be unique")
        if policy.start_mode == EXPLICIT_STEPPING and time_driven_products:
            raise ValueError("Explicit-stepping workloads cannot require time-driven sensor output")
        self.policy = policy
        if not math.isfinite(drain_timeout_seconds) or drain_timeout_seconds <= 0:
            raise ValueError("Boundary drain timeout must be finite and positive")
        self.streaming_policy = STREAMING_DRAIN_AT_BOUNDARY if streaming_required else STREAMING_IGNORED
        self.drain_timeout_seconds = float(drain_timeout_seconds)
        self.has_paused_renderers = has_paused_renderers
        self.paths = tuple(time_driven_products)
        self.required_aovs = {
            path: sorted(names) for path, names in (required_aovs or {}).items() if path in self.paths
        }
        # Paused-readiness state. The full app may render asynchronously and leave manual mode off
        # while paused; only the step size is required now, and playback state is checked later.
        self.run_loop = read_run_loop()
        self.physics_dt = SimulationManager.get_physics_dt()
        app_dt = self.run_loop["manual_step_size_s"]
        if policy.start_mode == EXPLICIT_STEPPING:
            # App updates never step physics without playback; the workload steps explicitly.
            self.steps_per_update = 0
        else:
            require_fixed_step_size(self.run_loop)
            self.steps_per_update = compute_steps_per_update(app_dt, self.physics_dt)
        rates = dict(sensor_rates_hz or {})
        minimum = compute_minimum_warmup_updates(rates.values(), app_dt) if app_dt else 0
        self.warmup_updates = max(policy.warmup_updates, minimum) if policy.start_mode == TIMELINE_PLAYBACK else 0
        self.evidence = {
            "contract": START_CONTRACT,
            "start_mode": policy.start_mode,
            "policy_source": policy.source,
            "declared_warmup_updates": policy.warmup_updates,
            "minimum_warmup_updates": minimum,
            "warmup_updates": self.warmup_updates,
            "run_loop": self.run_loop,
            "rendering_mode": {"paused_readiness": self.run_loop},
            "app_dt_s": app_dt,
            "physics_dt_s": self.physics_dt,
            "steps_per_update": self.steps_per_update,
            "time_driven_products": list(self.paths),
            "streaming_policy": self.streaming_policy,
            "has_paused_renderers": has_paused_renderers,
            "streaming_busy_updates": [],
            "required_aovs": self.required_aovs,
            "sensor_rates_hz": {path: rates.get(path) for path in self.paths},
            "sensor_outputs": {path: [] for path in self.paths},
            "loading_samples": [],
            "updates_run": 0,
        }
        self._context = omni.usd.get_context()
        self._armed = False
        self._streaming_busy = False
        self._streaming_detail: object = None
        self._error: Exception | None = None
        self._factory = omni.hydratexture.acquire_hydra_texture_factory_interface()
        dispatcher = carb.eventdispatcher.get_eventdispatcher()
        self._observer = dispatcher.observe_event(
            observer_name="isaacsim.benchmark.services.fixed_step_warmup",
            event_name=omni.hydratexture.GLOBAL_EVENT_DRAWABLE_CHANGED,
            on_event=self._on_frame,
        )
        self._streaming_observer = dispatcher.observe_event(
            observer_name="isaacsim.benchmark.services.fixed_step_streaming",
            event_name="omni.streamingstatus:streaming_status",
            on_event=self._on_streaming,
        )

    def close(self) -> None:
        """Release observers before measurement or after any failure.

        Example:

        .. code-block:: python

            warmup.close()
        """
        self._armed = False
        self._observer = None
        self._streaming_observer = None

    def _on_streaming(self, event: object) -> None:
        if self.streaming_policy == STREAMING_IGNORED:
            return
        payload = event.payload
        busy = payload.get("isBusy", False)
        # Which systems are busy (textures, materials, shaders, render context): the only way to tell a
        # render-dependent wait from an asynchronous load in PerfLab logs. Formatted only when recorded.
        self._streaming_detail = payload.get("DetailedStatus") if busy else None
        if self._armed and busy:
            self._streaming_busy = True

    def _busy_detail(self) -> str | None:
        return None if self._streaming_detail is None else str(self._streaming_detail)[:2000]

    def _on_frame(self, event: object) -> None:
        if not self._armed or self._error is not None:
            return
        try:
            import omni.kit.app
            from isaacsim.benchmark.services.loading import physics_state

            texture = self._factory.get_hydra_texture_from_handle(event.payload["handle"])
            path = texture.get_render_product_path()
            if path not in self.paths:
                return
            # Native result handles are only valid inside this callback.
            result = event.payload["result_handle"]
            info = texture.get_frame_info(result)
            clocks = physics_state()
            self.evidence["sensor_outputs"][path].append(
                {
                    "frame_number": info.get("frame_number"),
                    "status": info.get("status"),
                    "resolution": list(info.get("resolution", (0, 0))),
                    "aovs": sorted(aov["name"] for aov in texture.get_aov_info(result)),
                    "observed_app_ms": omni.kit.app.get_app().get_time_since_start_ms(),
                    "observed_app_update": omni.kit.app.get_app().get_update_number(),
                    "observed_physics_time_s": clocks["physics_time_s"],
                    "observed_physics_steps": clocks["physics_steps"],
                }
            )
        except Exception as error:  # noqa: BLE001
            # Native dispatch may swallow Python exceptions. Raise after the next update.
            self._error = error

    def steps(self) -> Iterator[str]:
        """Play, run exactly the declared updates, and verify without waiting further.

        Yields:
            None: Request for exactly one more application update.

        Raises:
            RuntimeError: If the timeline is already playing, playback does not use the fixed-timestep loop,
                or the warmup does not reach the expected state with synchronous rendering at the boundary.

        Example:

        .. code-block:: python

            import omni.kit.app

            for _ in warmup.steps():
                omni.kit.app.get_app().update()
        """
        import isaacsim.core.experimental.utils.app as app_utils
        import omni.kit.app
        from isaacsim.benchmark.services.loading import app_snapshot, physics_state

        if app_utils.is_playing():
            raise RuntimeError("The fixed warmup must start from a timeline that is not playing")
        start = physics_state()
        self.evidence.update(physics_at_play=start, started=app_snapshot())
        steps = self.warmup_updates * self.steps_per_update
        self.evidence.update(
            expected_physics_steps=start["physics_steps"] + steps,
            expected_physics_time_s=start["physics_time_s"] + steps * self.physics_dt,
        )
        playback = self.policy.start_mode == TIMELINE_PLAYBACK
        modes = self.evidence["rendering_mode"]
        self._armed = True
        if playback:
            app_utils.play()
            # The full app's throttling sets manual mode on the play event, before any update, and
            # disables async rendering one update later. Steps per update depend on manual mode only.
            modes["at_play"] = read_run_loop()
            if not modes["at_play"]["manual_mode"]:
                self._armed = False
                raise RuntimeError(
                    "Fixed-step benchmark start requires the fixed-timestep main run loop during playback "
                    f"(/app/runLoops/main/manualModeEnabled=true): {modes['at_play']}"
                )
        for _ in range(self.warmup_updates):
            yield "update"
            if self._error is not None:
                raise self._error
            self.evidence["updates_run"] += 1
            if self.evidence["updates_run"] == 1:
                modes["first_warmup_update"] = read_run_loop()
            snapshot = app_snapshot()
            # Renderer streaming is recorded; it does not change the simulated scene.
            if self.streaming_policy != STREAMING_IGNORED and (snapshot["renderer_streaming"] or self._streaming_busy):
                self.evidence["streaming_busy_updates"].append(self.evidence["updates_run"])
            # USD loading during the warmup changes the scene and fails the start.
            if snapshot["stage_loading"][2] > 0:
                self.evidence["loading_samples"].append(snapshot)
            self._streaming_busy = False
        self._armed = False
        yield from self._drain_streaming(playback)
        completed = app_snapshot()
        self.evidence.update(
            physics_at_end=physics_state(),
            completed=completed,
            timeline_playing_at_end=app_utils.is_playing(),
            completed_app_update=omni.kit.app.get_app().get_update_number(),
        )
        # Checked at the actual measurement start, after any boundary drain.
        modes["boundary"] = read_run_loop()
        violations = verify_warmup(self.evidence)
        if playback:
            violations += measurement_rendering_violations(modes["boundary"])
        self.evidence["violations"] = violations
        if violations:
            raise RuntimeError("Fixed-step benchmark start verification failed: " + "; ".join(violations))

    def _drain_streaming(self, playback: bool) -> Iterator[str]:
        """Finish renderer streaming at the boundary with the timeline paused and physics held.

        Extra playing updates would move the physics boundary. Render-only updates do not.

        Args:
            playback: Whether the warmup played the timeline, which then resumes after the drain.

        Yields:
            None: Request for one render-only application update.
        """
        import isaacsim.core.experimental.utils.app as app_utils
        from isaacsim.benchmark.services.loading import _keep_texture_feedback_active, app_snapshot, physics_state

        drain = {"updates": 0, "timeout_s": self.drain_timeout_seconds, "outcome": "not_needed"}
        self.evidence["boundary_drain"] = drain
        if self.streaming_policy == STREAMING_IGNORED or not app_snapshot()["renderer_streaming"]:
            return
        # Nothing renders at a held simulation time unless a paused-rendering product is declared; then only
        # asynchronous loaders can finish, so wait briefly and record instead of waiting for the full budget.
        budget = self.drain_timeout_seconds
        if not self.has_paused_renderers:
            budget = min(budget, UNRENDERED_DRAIN_S)
        drain["timeout_s"] = budget
        drain["busy_at_boundary"] = self._busy_detail()
        if playback:
            app_utils.pause()
        drain["physics_before"] = physics_state()
        deadline = time.monotonic() + budget
        with _keep_texture_feedback_active():
            while True:
                yield "update"
                drain["updates"] += 1
                snapshot = app_snapshot()
                if snapshot["stage_loading"][2] > 0:
                    self.evidence["loading_samples"].append(dict(snapshot, boundary_drain=True))
                if not snapshot["renderer_streaming"]:
                    drain["outcome"] = "drained"
                    break
                if time.monotonic() >= deadline:
                    drain["outcome"] = "timeout" if self.has_paused_renderers else UNSETTLED_WITHOUT_PAUSED_RENDER
                    drain["busy_at_end"] = self._busy_detail()
                    break
        if drain["outcome"] == UNSETTLED_WITHOUT_PAUSED_RENDER:
            import carb

            carb.log_warn(
                "Renderer streaming is still busy at the measurement boundary; no declared product renders while "
                f"paused, so it cannot finish without advancing simulation time: {drain}"
            )
        drain["physics_after"] = physics_state()
        if playback:
            app_utils.play()

    def product_evidence(self) -> dict:
        """Summarize each time-driven product in the loading-audit product format.

        Returns:
            First and last observed warmup outputs for each time-driven product that produced output.

        Example:

        .. code-block:: python

            products = warmup.product_evidence()
        """
        products = {}
        for path, outputs in self.evidence["sensor_outputs"].items():
            if not outputs:
                continue
            first, last = outputs[0], outputs[-1]
            products[path] = {
                "phase": "fixed_warmup",
                "baseline_frame_number": first["frame_number"],
                "baseline_observed_app_ms": first["observed_app_ms"],
                "frame_number": last["frame_number"],
                "completed_app_ms": last["observed_app_ms"],
                "aovs": last["aovs"],
                "resolution": last["resolution"],
                "status": last["status"],
                "observed_physics_time_s": last["observed_physics_time_s"],
                "outputs": len(outputs),
            }
        return products
