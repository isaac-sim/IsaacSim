# SPDX-FileCopyrightText: Copyright (c) 2024-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Paused loading readiness: initial-view activity and drained resource loading.

Readiness runs with the timeline not playing and fails if physics steps. Observers read
completed-frame metadata inside drawable callbacks; no image buffers are copied. Readiness
establishes renderer activity, not benchmark-specific content correctness.
"""

from __future__ import annotations

import math
import time
from collections.abc import Iterator, Mapping, Sequence
from contextlib import contextmanager, nullcontext
from dataclasses import dataclass

import carb
import carb.eventdispatcher
import carb.settings
import omni.hydratexture
import omni.kit.app
import omni.usd


@contextmanager
def _keep_texture_feedback_active() -> Iterator[None]:
    """Keep RTX sampler feedback active during a paused streaming wait."""
    settings = carb.settings.get_settings()
    key = "/rtx/ecoMode/enabled"
    previous = settings.get(key)
    if previous is False:
        yield
        return
    settings.set_bool(key, False)
    try:
        yield
    finally:
        if previous is None:
            settings.destroy_item(key)
        else:
            settings.set_bool(key, previous)


@dataclass(frozen=True)
class _RenderFrame:
    """An observed completed frame, scoped to one native render-product instance.

    Args:
        texture_handle: Hydra texture handle from drawable events.
        viewport_handle: Native viewport handle from drawable events.
        frame_number: Observed completed render counter.
    """

    texture_handle: int
    viewport_handle: int
    frame_number: int
    observed_app_ms: float = 0.0


def physics_state() -> dict:
    """Read simulation clocks without stepping or changing physics.

    Returns:
        Current timeline, physics time, and physics-step observations.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services.loading import physics_state

        steps = physics_state()["physics_steps"]
    """
    import omni.timeline
    from isaacsim.core.simulation_manager import SimulationManager

    return {
        # No isaacsim.core.experimental.utils.app helper reads the current timeline time.
        "timeline_time_s": omni.timeline.get_timeline_interface().get_current_time(),
        "physics_time_s": SimulationManager.get_simulation_time(),
        "physics_steps": SimulationManager.get_num_physics_steps(),
    }


def app_snapshot() -> dict:
    """Read stage loading status and the clock used by the runtime recorder.

    Returns:
        Current loading, rendering, and clock observations.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services.loading import app_snapshot

        update = app_snapshot()["app_update"]
    """
    app = omni.kit.app.get_app()
    context = omni.usd.get_context()
    return {
        "app_ms": app.get_time_since_start_ms(),
        "app_update": app.get_update_number(),
        "stage_id": context.get_stage_id(),
        "stage_loading": list(context.get_stage_loading_status()),
        "renderer_streaming": context.get_stage_streaming_status(),
    }


VIEWPORT_OVERLAY_SETTINGS = {
    "/app/viewport/grid/enabled": False,
    "/app/viewport/outline/enabled": False,
    "/app/viewport/show/lights": False,
    "/app/viewport/show/camera": False,
    "/persistent/physics/visualizationDisplayColliders": 0,
}
"""Viewport overlays that RTX draws into every render product, set as Replicator sets them for a capture."""


def hide_viewport_overlays() -> dict:
    """Turn off the viewport grid and gizmos that RTX draws into render products.

    Replicator turns these off only while it captures, so a capture taken right after the switch may or may
    not still show the grid. Turning them off before readiness makes the measured frames and every capture
    render the same scene.

    Returns:
        ``before`` (each setting's value before, None when unset) and ``after`` (the applied values).

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services.loading import hide_viewport_overlays

        applied = hide_viewport_overlays()
    """
    settings = carb.settings.get_settings()
    before = {path: settings.get(path) for path in VIEWPORT_OVERLAY_SETTINGS}
    for path, value in VIEWPORT_OVERLAY_SETTINGS.items():
        settings.set(path, value)
    return {"before": before, "after": {path: settings.get(path) for path in VIEWPORT_OVERLAY_SETTINGS}}


RTX_ENGINE = "rtx"
RENDERER_WAIT_S = 120.0
"""Longest wait, from the start of readiness, for the RTX attach and the material library.

Readiness uses at most half of its own timeout for this wait. Past the budget it records the wait as timed out,
logs a warning, and continues without failing.
"""


def is_rtx_renderer_expected() -> bool:
    """Return whether this app runs the RTX Hydra engine, which must attach before loading can drain.

    With ``/renderer/asyncInit=true``, RTX initializes in a background task and attaches to the USD context after
    the stage opens. Its built-in and scene MDL loads report through the stage loading status only after the attach.

    Returns:
        Whether ``omni.hydra.rtx`` is enabled and ``/renderer/enabled``, when set, lists ``rtx``.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services.loading import is_rtx_renderer_expected

        expected = is_rtx_renderer_expected()
    """
    manager = omni.kit.app.get_app().get_extension_manager()
    if not manager.is_extension_enabled("omni.hydra.rtx"):
        return False
    enabled = carb.settings.get_settings().get("/renderer/enabled")
    if not enabled or not isinstance(enabled, str):
        return True
    return RTX_ENGINE in (name.strip() for name in enabled.split(","))


def query_material_library_ready() -> bool | None:
    """Return whether ``omni.kit.material.library`` has finished building its MDL cache.

    The library rebuilds the cache when it is missing (for example in a fresh container) and saves it on the main
    thread; nothing reports this through the stage loading status. The library has no public readiness query, so
    this reads its module-level ready state.

    Returns:
        ``None`` when there is nothing to wait for: the library is disabled, does not cache MDL (the only path that
        reaches ``ALL_READY``), or its ready state is not available. Otherwise whether it is ``ALL_READY``.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services.loading import query_material_library_ready

        ready = query_material_library_ready()
    """
    manager = omni.kit.app.get_app().get_extension_manager()
    if not manager.is_extension_enabled("omni.kit.material.library"):
        return None
    if not carb.settings.get_settings().get_as_bool("/exts/omni.kit.material.library/cache_mdl"):
        return None
    try:
        from omni.kit.material.library import material_library
    except ImportError:
        return None
    state = getattr(material_library, "material_ready_state", None)
    ready = getattr(getattr(material_library, "ReadyState", None), "ALL_READY", None)
    if state is None or ready is None:
        return None
    return state == ready


def stage_loading_steps(timeout_seconds: float = 300.0) -> Iterator[str]:
    """Process stage changes and wait for USD loading without frame-time heuristics.

    Args:
        timeout_seconds: Positive wall-clock budget in seconds.

    Yields:
        None: Request for another application update while stage loading is pending.

    Example:

    .. code-block:: python

        import omni.kit.app
        from isaacsim.benchmark.services.loading import stage_loading_steps

        for _ in stage_loading_steps():
            omni.kit.app.get_app().update()
    """
    context = omni.usd.get_context()
    stage_id = context.get_stage_id()
    deadline = time.monotonic() + timeout_seconds
    while True:
        yield "update"
        if context.get_stage() is None or context.get_stage_id() != stage_id:
            raise RuntimeError("Stage changed while waiting for USD loading")
        if time.monotonic() >= deadline:
            raise TimeoutError(f"USD loading timed out: {context.get_stage_loading_status()}")
        if context.get_stage_loading_status()[2] == 0:
            return


class LoadingReadiness:
    """Track stage identity and fresh output for an explicit render-product manifest while physics is held.

    The timeline must not play and the physics clock must not change while readiness runs.

    Args:
        render_products: Expected USD product paths; empty explicitly means no rendering.
        required_aovs: Optional required AOV names for each product.
        timeout_seconds: Wall-clock deadline across loading, warmup, frame progress, and quiet updates.
        streaming_required: Whether renderer streaming must drain; defaults to whether products are expected.
        defer_streaming: Do not wait for renderer streaming. Use when a declared view renders only as
            simulation time advances; its streaming cannot drain while paused and is checked later.

    Raises:
        ValueError: If the manifest or timeout is invalid.
        RuntimeError: If no stage is open, or the timeline is playing.
    """

    def __init__(
        self,
        render_products: Sequence[str],
        required_aovs: Mapping[str, Sequence[str]] | None = None,
        timeout_seconds: float = 300.0,
        streaming_required: bool | None = None,
        defer_streaming: bool = False,
    ) -> None:
        if not math.isfinite(timeout_seconds) or timeout_seconds <= 0:
            raise ValueError("Loading timeout must be finite and positive")
        if any(not isinstance(path, str) or not path.startswith("/") for path in render_products):
            raise ValueError("Every expected render product must have an absolute USD path")
        if len(set(render_products)) != len(render_products):
            raise ValueError("Expected render-product paths must be unique")
        self.paths = tuple(render_products)
        self.required_aovs = {path: set(names) for path, names in (required_aovs or {}).items()}
        if set(self.required_aovs) - set(self.paths):
            raise ValueError("Required AOVs must refer to an expected render product")
        self._context = omni.usd.get_context()
        self._stage_id = self._context.get_stage_id()
        if self._context.get_stage() is None:
            raise RuntimeError("Loading readiness requires an open stage")
        self._deadline = time.monotonic() + timeout_seconds
        self._baseline: dict[str, _RenderFrame] = {}
        self._latest: dict[str, _RenderFrame] = {}
        self._observed: dict[str, dict] = {}
        self._frames: dict[str, dict] = {}
        self._error: Exception | None = None
        self._armed = False
        self._phase = "stage"
        self._streaming_changed = False
        self._streaming_required = bool(self.paths) if streaming_required is None else streaming_required
        self._defer_streaming = defer_streaming
        # Required for every manifest, including an empty one: the renderer loads materials whether or not
        # the workload declares a product, and the fixed warmup fails on any loading it sees.
        self._await_renderer = is_rtx_renderer_expected()
        # At most half the readiness timeout, leaving the rest for frame progress and the quiet updates.
        self._renderer_budget_s = min(timeout_seconds / 2, RENDERER_WAIT_S)
        self._renderer_deadline = time.monotonic() + self._renderer_budget_s
        self.audit = {
            "schema_version": 2,
            "contract": "initial_views_v2",
            "clock": "kit_app_time_since_start_ms",
            "stage_id": self._stage_id,
            "expected_render_products": list(self.paths),
            "required_aovs": {path: sorted(names) for path, names in self.required_aovs.items()},
            "streaming_required": self._streaming_required,
            "renderer_attach": {"required": self._await_renderer, "attached": None},
            "material_library": {"required": None, "ready": None},
            "renderer_wait_timed_out": None,
            "physics_hold": True,
            "viewport_overlays": hide_viewport_overlays(),
            "readiness_started": self.snapshot(),
            "physics_at_start": physics_state(),
        }
        self._check_physics_hold()
        self._factory = omni.hydratexture.acquire_hydra_texture_factory_interface()
        self._observer = carb.eventdispatcher.get_eventdispatcher().observe_event(
            observer_name="isaacsim.benchmark.services.loading_readiness",
            event_name=omni.hydratexture.GLOBAL_EVENT_DRAWABLE_CHANGED,
            on_event=self._on_frame,
        )
        self._streaming_observer = carb.eventdispatcher.get_eventdispatcher().observe_event(
            observer_name="isaacsim.benchmark.services.loading_streaming",
            event_name="omni.streamingstatus:streaming_status",
            on_event=self._on_streaming,
        )
        carb.log_info(f"Loading readiness: stage={self._stage_id}, expected_render_products={self.paths}")

    def snapshot(self) -> dict:
        """Read stage status and the same clock used by the runtime recorder.

        Returns:
            Current loading, rendering, and clock observations.

        Example:

        .. code-block:: python

            snapshot = readiness.snapshot()
        """
        return app_snapshot()

    def close(self) -> None:
        """Release observers before measurement or after any failure.

        Example:

        .. code-block:: python

            readiness.close()
        """
        self._armed = False
        self._observer = None
        self._streaming_observer = None

    def _streaming_enforced(self) -> bool:
        return self._streaming_required and not self._defer_streaming

    def _on_streaming(self, event: carb.eventdispatcher.Event) -> None:
        if self._streaming_enforced() and event.payload.get("isBusy", False):
            self._streaming_changed = True

    def _renderer_startup_pending(self) -> bool:
        # Without RTX nothing attaches, and the material library cannot build its MDL cache.
        if not self._await_renderer or self.audit["renderer_wait_timed_out"] is not None:
            return False
        attach = self.audit["renderer_attach"]
        if attach["attached"] is None and RTX_ENGINE in self._context.get_attached_hydra_engine_names():
            attach["attached"] = self.snapshot()
            carb.log_info(f"Loading readiness: renderer attached: {attach['attached']}")
        library = self.audit["material_library"]
        if library["ready"] is None:
            ready = query_material_library_ready()
            library["required"] = ready is not None
            if ready:
                library["ready"] = self.snapshot()
                carb.log_info(f"Loading readiness: material library ready: {library['ready']}")
        if attach["attached"] is not None and (not library["required"] or library["ready"] is not None):
            return False
        if time.monotonic() < self._renderer_deadline:
            return True
        self.audit["renderer_wait_timed_out"] = self.snapshot()
        carb.log_warn(
            f"Loading readiness: renderer startup not finished within {self._renderer_budget_s:g} s; continuing: "
            f"renderer_attach={attach}, material_library={library}, "
            f"hydra_engines={self._context.get_attached_hydra_engine_names()}"
        )
        return False

    def _assets_busy(self) -> bool:
        # An explicit nonrendering workload cannot drain renderer streaming work.
        # USD assets must still load before physics can be measured, and so must the materials the
        # asynchronously attaching renderer loads, which report through the same counter.
        return (
            self._renderer_startup_pending()
            or self._context.get_stage_loading_status()[2] > 0
            or (self._streaming_enforced() and self._context.get_stage_streaming_status())
        )

    def _check_physics_hold(self) -> None:
        import isaacsim.core.experimental.utils.app as app_utils
        from isaacsim.benchmark.services.fixed_step_start import check_physics_hold

        check_physics_hold(self.audit["physics_at_start"], physics_state(), app_utils.is_playing())

    def _arm(self) -> None:
        self._check()
        self._baseline = dict(self._latest)
        self._frames.clear()
        self._armed = True
        self._phase = "frame_progress"
        carb.log_info(f"Loading readiness: observed_baselines={self._baseline}")

    def _on_frame(self, event: carb.eventdispatcher.Event) -> None:
        if self._error is not None:
            return
        try:
            handle = event.payload["handle"]
            texture = self._factory.get_hydra_texture_from_handle(handle)
            path = texture.get_render_product_path()
            if path not in self.paths:
                return
            viewport = event.payload["viewport_handle"]
            result = event.payload["result_handle"]
            # Native result handles are only valid inside this callback.
            info = texture.get_frame_info(result)
            aovs = {aov["name"] for aov in texture.get_aov_info(result)}
            if info.get("status") == 3:
                raise RuntimeError(f"Rendering failed during loading: {path}")
            frame = info.get("frame_number")
            resolution = info.get("resolution", (0, 0))
            observed_app_ms = omni.kit.app.get_app().get_time_since_start_ms()
            self._observed[path] = {
                "frame_number": frame,
                "aovs": sorted(aovs),
                "resolution": resolution,
                "completed_app_ms": observed_app_ms,
                "progression": info.get("progression"),
                "device_mask": info.get("device_mask"),
                "status": info.get("status"),
            }
            if type(frame) is not int or frame < 0:
                return
            current = _RenderFrame(handle, viewport, frame, observed_app_ms)
            previous = self._latest.get(path)
            if (
                previous is None
                or (handle, viewport) != (previous.texture_handle, previous.viewport_handle)
                or frame > previous.frame_number
            ):
                self._latest[path] = current
            if not self._armed:
                return
            baseline = self._baseline.get(path)
            if baseline is None:
                # A previously unseen product needs a second completion to prove progress.
                self._baseline[path] = current
                return
            if (handle, viewport) != (baseline.texture_handle, baseline.viewport_handle):
                raise RuntimeError(f"Render product instance changed during readiness: {path}")
            if (
                frame > baseline.frame_number
                and aovs
                and len(resolution) == 2
                and all(value > 0 for value in resolution)
                and self.required_aovs.get(path, set()) <= aovs
            ):
                self._frames[path] = self._observed[path]
        except Exception as error:  # noqa: BLE001
            # Native dispatch may swallow Python exceptions. Raise on the next poll.
            self._error = error

    def _check(self) -> None:
        if self._context.get_stage_id() != self._stage_id or self._context.get_stage() is None:
            raise RuntimeError("Stage changed during benchmark loading")
        if self._error is not None:
            raise self._error
        self._check_physics_hold()
        if time.monotonic() >= self._deadline:
            missing = sorted(set(self.paths) - set(self._frames))
            raise TimeoutError(
                f"Loading readiness timed out: stage={self._stage_id}, phase={self._phase}, "
                f"renderer_attach={self.audit['renderer_attach']}, "
                f"material_library={self.audit['material_library']}, "
                f"renderer_wait_timed_out={self.audit['renderer_wait_timed_out']}, "
                f"stage_loading={self._context.get_stage_loading_status()}, "
                f"renderer_streaming={self._context.get_stage_streaming_status()}, "
                f"hydra_engines={self._context.get_attached_hydra_engine_names()}, "
                f"observed_baselines={self._baseline}, missing_render_products={missing}, observed={self._observed}"
            )

    def _wait_for_stage(self) -> Iterator[str]:
        self._armed = False
        self._phase = "stage"
        # Process pending stage/graph changes before consulting loading status.
        yield "update"
        self._check()
        while self._assets_busy():
            yield "update"
            self._check()
        self._streaming_changed = False
        self.audit["stage_ready"] = self.snapshot()

    def _wait_for_frames(self) -> Iterator[str]:
        if not self.paths:
            return
        while True:
            self._streaming_changed = False
            self._arm()
            while not self._assets_busy() and not self._streaming_changed:
                if set(self._frames) == set(self.paths):
                    self._armed = False
                    carb.log_info(f"Loading readiness: fresh_render_products={self._frames}")
                    return
                yield "update"
                self._check()
            # Newly discovered assets invalidate the current frame-progress check.
            self._frames.clear()
            yield from self._wait_for_stage()

    def steps(self, warmup_frames: int, quiet_updates: int = 3) -> Iterator[str]:
        """Exercise initial views, then require consecutive updates without new loading.

        Quiet means no reported resource loading; frame-time stability is never
        consulted. No scene, controller, or simulation-clock reset follows readiness.

        Args:
            warmup_frames: Minimum number of application updates before readiness can complete.
            quiet_updates: Required consecutive updates with no pending loading work.

        Yields:
            None: Request for another application update before readiness can complete.

        Example:

        .. code-block:: python

            import omni.kit.app

            for _ in readiness.steps(warmup_frames=15):
                omni.kit.app.get_app().update()
            audit = readiness.audit
        """
        if warmup_frames < 0 or quiet_updates < 1:
            raise ValueError("Warmup frames must be nonnegative and quiet updates positive")
        with _keep_texture_feedback_active() if self._streaming_enforced() else nullcontext():
            yield from self._observe_readiness(warmup_frames, quiet_updates)

    def _observe_readiness(self, warmup_frames: int, quiet_updates: int) -> Iterator[str]:
        self.audit.update(warmup_frames=warmup_frames, quiet_updates=quiet_updates, physics_reset_required=False)
        yield from self._wait_for_stage()
        for _ in range(warmup_frames):
            yield "update"
            self._check()
        self.audit["invalidated_attempts"] = []
        while True:
            yield from self._wait_for_stage()
            yield from self._wait_for_frames()
            self.audit["frames_ready"] = self.snapshot()
            self.audit["products"] = self.frame_evidence()
            self._phase = "quiet_loading"
            samples = []
            for _ in range(quiet_updates):
                yield "update"
                self._check()
                if self._assets_busy() or self._streaming_changed:
                    break
                samples.append(self.snapshot())
            if len(samples) == quiet_updates:
                self.audit["quiet_samples"] = samples
                break
            self.audit["invalidated_attempts"].append(
                {
                    "frames_ready": self.audit["frames_ready"],
                    "invalidated_at": self.snapshot(),
                    "streaming_changed": self._streaming_changed,
                }
            )
            self._frames.clear()
            carb.log_info("Loading readiness: renewed loading invalidated completion; exercising views again")
        self.audit["physics_at_completion"] = physics_state()
        self.audit["streaming_drained"] = self._streaming_enforced()
        self.audit["readiness_completed"] = self.snapshot()
        carb.log_info(f"Benchmark loading complete: stage={self._stage_id}, contract=initial_views_v2")

    def frame_evidence(self) -> dict:
        """Copy the observed baselines and completed-frame metadata for diagnostics.

        Returns:
            Per-product frame progress and AOV evidence.

        Example:

        .. code-block:: python

            products = readiness.frame_evidence()
        """
        return {
            path: {
                "baseline_frame_number": self._baseline[path].frame_number,
                "baseline_observed_app_ms": self._baseline[path].observed_app_ms,
                **self._frames[path],
            }
            for path in self.paths
            if path in self._frames
        }
