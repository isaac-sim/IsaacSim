# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Attach the shared application client to externally driven viewport sources."""

from __future__ import annotations

import json
import math
import re
import secrets
import threading
import time
from collections.abc import Callable, Mapping, Sequence
from contextlib import ExitStack, suppress
from dataclasses import dataclass
from http import HTTPStatus
from pathlib import Path
from typing import TYPE_CHECKING, Any
from urllib.parse import unquote, urlencode

from isaacsim.application.client import renderer_directory, start_desktop
from isaacsim.application.host import (
    Access,
    ApplicationHost,
    ManagedFrames,
    Request,
    Router,
    ServiceError,
    ViewportRoutes,
)
from isaacsim.common.interfaces import IContext
from isaacsim.simulation import Period, PythonParticipant, RationalRate, Simulation
from isaacsim.viewer.impl.config import ViewerConfig
from isaacsim.viewports.adapters import CallbackSource
from isaacsim.viewports.manager import ViewportFrame, ViewportManager

if TYPE_CHECKING:
    import isaacsim.viewports.adapters
    from isaacsim.viewports.authoring import AuthoringSession


#: The borrowed simulation is never replaced, so stage panes see one generation of it.
_STAGE_GENERATION = 1

_WORLD_STATE = re.compile(r"^/simulations/([^/]+)/world-state:(read|read-simulation-time|write)$")

_READ_ONLY = "This viewer serves the stage read-only"

#: Capture only needs visibility. Pane sizes never resize the producer, so request the smallest valid size.
_CAPTURE_DEMAND_SIZE = (1, 1)


@dataclass(frozen=True)
class _ContextReads:
    """The borrowed context or simulation view, as the host's ``WorldReader`` that its stage readers take."""

    #: Context or simulation view the panes read.
    reader: Any
    #: Time in nanoseconds that reads are reported at.
    current_time: int
    #: The viewer cannot edit the stage, so no attribute types are declared.
    authoring: AuthoringSession | None = None

    @property
    def published(self) -> Any:
        """The reader serves its own values: a context's latest values, or a view's."""
        return self.reader

    @property
    def local_context(self) -> Any:
        """The reader also answers structural reads and interned text."""
        return self.reader

    @property
    def simulation(self) -> Any:
        """The reader is its own clock: a context has none, so its latest values are read."""
        return self.reader


def _mapping_as_dict(value: Any) -> dict:
    # Accept read-only mappings anywhere in a layout tree; json rejects every other unknown type.
    if isinstance(value, Mapping):
        return dict(value)
    raise TypeError(f"Object of type {type(value).__name__} is not JSON serializable")


def _validate_config(config: ViewerConfig) -> tuple[list[str], dict | None, Path]:
    """Check the settings that need no viewport, before the viewer opens any resource.

    Args:
        config: Window, panel, server and interaction settings.

    Returns:
        Panel IDs, a JSON copy of the layout, and the renderer entry directory.

    Raises:
        ValueError: A setting is invalid.
    """
    for name in ("desktop", "navigation", "clicks", "layout_editing"):
        if not isinstance(getattr(config, name), bool):
            raise ValueError(f"ViewerConfig.{name} must be a boolean")
    if isinstance(config.port, bool) or not isinstance(config.port, int) or not 0 <= config.port <= 65535:
        raise ValueError("ViewerConfig.port must be an integer from 0 to 65535")
    if config.image_codec not in ("auto", "jpeg", "png"):
        raise ValueError("ViewerConfig.image_codec must be auto, jpeg or png")
    if config.rate is not None and not isinstance(config.rate, RationalRate):
        raise ValueError("ViewerConfig.rate must be a RationalRate or None")
    if isinstance(config.panels, str):
        raise ValueError("Panels must be a sequence of IDs, not one string")
    panels = list(config.panels)
    if any(not isinstance(panel, str) or not re.fullmatch(r"[\w.-]+", panel) for panel in panels):
        raise ValueError("Panels must be valid nonempty IDs")
    if "viewports" not in panels or len(set(panels)) != len(panels):
        raise ValueError("Enable 'viewports' exactly once; panel IDs must be unique")
    if not config.title or not isinstance(config.title, str):
        raise ValueError("A viewer needs a nonempty title")
    if not isinstance(config.application_id, str) or not re.fullmatch(r"[\w.-]+", config.application_id):
        raise ValueError("A viewer needs a stable application ID")
    # Copy mutable configuration and reject unserializable input before opening resources.
    try:
        layout = json.loads(json.dumps(config.layout, allow_nan=False, default=_mapping_as_dict))
    except (TypeError, ValueError, RecursionError) as error:
        raise ValueError(f"Layout must be JSON serializable: {error}") from error
    if layout is not None and not isinstance(layout, dict):
        raise ValueError("Layout must be a declarative tree")
    if "content" in panels:
        raise ValueError("The content panel requires AppHost services, not a viewport manager")
    if config.renderer is None and set(panels) - {"viewports", "toolbar", "stage", "property"}:
        raise ValueError("Custom panels need a renderer entry that registers their definitions")
    renderer = Path(config.renderer).resolve() if config.renderer is not None else renderer_directory() / "viewer"
    if not (renderer / "index.js").is_file():
        raise ValueError(f"Missing viewer renderer entry: {renderer / 'index.js'}")
    return panels, layout, renderer


class Viewer:
    """An Electron or browser viewer that shows one or more viewports of one simulation.

    The caller owns simulation stepping. Call ``control()`` before rendering on the producer thread,
    or attach it as a simulation participant. Completed frames are delivered independently. The viewer owns the
    viewport manager its clients subscribe through and registers every viewport with it; closing the viewer stops
    the manager and unregisters the viewports, never closing them. Navigation of a viewport affects every client of
    its camera. A viewer supports one simulation for its lifetime; attached control cannot return to direct mode.
    Close the viewer and its viewports before that simulation. Keep stepping it to process input, even while
    physics is paused, or use ``on_control_submit`` to wake an application loop waiting for work.

    Viewports open in the panes ``viewport:0``, ``viewport:1`` and so on, in the order given. Without a configured
    ``layout``, the panes sit side by side. Each viewport needs its own RenderProduct and camera to navigate on its
    own, and every viewport over a ``RenderProductSource`` must read the same context; viewports over a
    ``CallbackSource`` only display frames. A pane whose product has several RenderVars, such as color, depth and
    normals, shows a menu of them; choosing one calls the viewport source's ``select_render_var`` in ``control()``.

    The ``stage`` and ``property`` panels show that context read-only, so they need at least one viewport over a
    ``RenderProductSource``. Their reads run in ``control()`` on the producer thread, so a request fails with 504 when
    the producer stops calling it.

    Args:
        viewports: Borrowed viewport, or a sequence of them; never closed by this viewer.
        config: Window, panel, server and interaction settings.
        on_control_submit: Nonblocking callback on the submitting HTTP thread; wake the owner to step input.

    Raises:
        ValueError: No viewport is given, viewports share a ``source_id`` or read different contexts, or the
            configured panels, layout, renderer, title, application ID, port, rate, image codec, desktop flag or
            interaction flags are invalid, or stage panels need a context that reads simulation data.
        RuntimeError: A viewport is closed or registered with another viewer.
    """

    def __init__(
        self,
        viewports: isaacsim.viewports.adapters.Viewport | Sequence[isaacsim.viewports.adapters.Viewport],
        config: ViewerConfig = ViewerConfig(),
        *,
        on_control_submit: Callable[[], None] | None = None,
    ) -> None:
        viewports = list(viewports) if isinstance(viewports, Sequence) else [viewports]
        if not viewports:
            raise ValueError("A viewer needs at least one viewport")
        if any(viewport.closed for viewport in viewports):
            raise RuntimeError("Viewport is closed")
        source_ids = [viewport.source_id for viewport in viewports]
        if len(set(source_ids)) != len(source_ids):
            raise ValueError("Viewports of one viewer need distinct source_id values")
        sources = [viewport.source for viewport in viewports]
        contexts = {id(source.context): source.context for source in sources if source.context is not None}
        if len(contexts) > 1:
            raise ValueError("Viewports of one viewer must read the same context")
        context = next(iter(contexts.values()), None)
        panels, layout, renderer = _validate_config(config)
        stage_panels = bool({"stage", "property"} & set(panels))
        # Stage and property panels read the context through viewport outputs, which need a context with data.
        if stage_panels and (not isinstance(context, IContext) or not callable(getattr(context, "read", None))):
            raise ValueError("Stage and property panels need a viewport whose context reads simulation data")
        assets = renderer_directory()
        # The host owns the manager, and stopping the host drains every provider callback.
        self._host = ApplicationHost(port=config.port, client_roots=[("/app/", renderer), ("/", assets)])
        registered = []
        try:
            manager = self._host.viewport_manager
            self._viewports = viewports
            # The simulation renders only viewports that read its context; a callback supplies the others' frames.
            self._rendered = [viewport for viewport in viewports if not isinstance(viewport.source, CallbackSource)]
            self._context = context
            self._frames = ManagedFrames(
                self._host,
                sources=source_ids,
                render_sources=[viewport.source_id for viewport in self._rendered],
                on_submit=on_control_submit,
                video=config.image_codec != "png",
                image_codec=config.image_codec,
            )
            ViewportRoutes(manager, frames=self._frames).register_routes(self._host.router)
            panes = [{"panel": f"viewport:{index}"} for index in range(len(viewports))]
            side_by_side = (
                panes[0] if len(panes) == 1 else {"type": "split", "direction": "horizontal", "children": panes}
            )
            client_config = {
                "id": config.application_id,
                "title": config.title,
                "panels": panels,
                "initialSources": source_ids,
                "layout": layout or side_by_side,
                "layoutEditing": config.layout_editing,
            }
            self._host.router.add("GET", "/viewer/config", lambda request: client_config)
            self._title = config.title
            self._time_ns = 0
            self._stage_resource = None
            if stage_panels:
                self._register_stage_routes()
            for viewport in viewports:
                # Panes of a product with several outputs, such as color, depth and normals, offer a menu of them.
                self._frames.register_outputs(
                    viewport.source_id,
                    viewport.source.describe_render_vars,
                    viewport.source.select_render_var,
                    viewport.source.preview_pixels,
                )
                if viewport.navigation is not None:
                    # Registered even with both disabled, so the camera route refuses gestures and clicks alike.
                    self._frames.register_navigation(
                        viewport.source_id,
                        viewport.navigation_state,
                        viewport.navigate,
                        navigable=config.navigation,
                        clickable=config.clicks and viewport.on_click is not None,
                    )
            self._active_view = None
            self._phase_thread = None
            self._scheduled = False
            # Serializes scheduled phase bodies with close, so the owner can close while the simulation runs.
            # Reentrant so a direct call from inside a phase, such as close() on desktop exit, cannot deadlock.
            self._phase_lock = threading.RLock()
            self._alive = True
            #: Callable input phase, also attachable as a participant before the renderer.
            self.control = _ViewerControl(self, rate=config.rate)
            self._control_period = Period(config.rate or RationalRate(60))
            self._manifest = {"title": config.title, "rendererDir": str(renderer), "envPrefix": "ISAACSIM_VIEWER"}
            self._desktop_enabled = config.desktop
            self._desktop = None
            self._started = False
            self._closed = False
            self._cleanup_complete = False
            self._owner = threading.get_ident()
            self._capture_owner = "capture-" + secrets.token_hex(16)
            # Capture subscriptions by source identifier, opened on first read.
            self._capture_panes: dict[str, str] = {}
            self._next_update = 0.0
            self._host_stopped = False
            # Last, so nothing after it can fail with a viewport registered.
            for viewport in viewports:
                viewport.register(manager)
                registered.append(viewport)
        except BaseException:
            # Stop the host, and its manager, before the registered viewports forget it.
            with ExitStack() as cleanup:
                for viewport in registered:
                    cleanup.callback(viewport.unregister)
                cleanup.callback(self._host.stop)
            raise

    def __enter__(self) -> Viewer:
        """Start this viewer.

        Returns:
            This viewer.
        """
        return self.start()

    def __exit__(self, kind: Any, error: Any, traceback: Any) -> None:
        """Close this viewer on context exit.

        Args:
            kind: Exception type, if any.
            error: Original exception, if any.
            traceback: Original traceback, if any.
        """
        try:
            self.close()
        except Exception as cleanup_error:
            if error is None:
                raise
            error.add_note(f"Viewer cleanup also failed: {cleanup_error}")

    @property
    def router(self) -> Router:
        """Return the HTTP router for application-owned routes.

        Routes should be registered before startup so they are ready when clients connect.
        ``Router.add()`` defaults to ``Access.PUBLIC``; explicitly require ``Access.SESSION``
        for session-scoped reads or ``Access.COMMAND`` for operator actions. Observer and
        operator sessions can connect without the launch credential; use ``Access.AUTHOR``
        when constructor rights established with that credential are required.
        Use an application namespace such as ``/example/``;
        prefix routes run before static-file serving and can shadow the client assets.
        Handlers run on HTTP threads; queue simulation changes for the owning loop.

        Returns:
            Router served by this viewer's host.
        """
        return self._host.router

    @property
    def manager(self) -> ViewportManager:
        """Viewport manager that this viewer's clients and other frame consumers subscribe through.

        It stops when the viewer closes.
        """
        return self._host.viewport_manager

    @property
    def url(self) -> str:
        """Browser URL including the local launch credential; treat it as a secret."""
        return self._host.url + "/?" + urlencode({"token": self._host.token})

    @property
    def ready(self) -> bool:
        """Whether a client has drawn a frame, rather than merely connected."""
        return self._frames.presented.is_set()

    def start(self) -> Viewer:
        """Start the host and optional desktop without blocking.

        Returns:
            This viewer, ready for calls to ``control()``.

        Raises:
            RuntimeError: The viewer is closed, called from another thread, or the desktop fails to start.
        """
        self._check_thread()
        if self._closed:
            raise RuntimeError("A closed viewer cannot be restarted")
        if self._started:
            return self
        try:
            self._host.start()
            self._frames.start()
            if self._desktop_enabled:
                self._desktop = start_desktop(
                    self._manifest,
                    environment={
                        "ISAACSIM_VIEWER_ATTACH_URL": self._host.url,
                        "ISAACSIM_VIEWER_ATTACH_TOKEN": self._host.token,
                    },
                )
            self._started = True
        except BaseException:
            self.close()
            raise
        return self

    def _control_input(self, *, interval: float = 0.0) -> bool:
        """Apply queued camera input.

        Call before each simulation step. Browser-only viewers keep running until closed
        explicitly. An Electron startup failure raises instead of looking like a normal exit.

        Args:
            interval: Minimum interval between paced updates in seconds. Zero never waits.

        Returns:
            False after the desktop exits or this viewer is closed.

        Raises:
            ValueError: The interval is invalid.
            RuntimeError: The viewer is not started, the calling thread is invalid, or delivery or the desktop failed.
        """
        self._check_thread()
        if not math.isfinite(interval) or interval < 0:
            raise ValueError("Update interval must be finite and nonnegative")
        if self._closed or not self._alive:
            return False
        if not self._started:
            raise RuntimeError("Start the viewer or enter its context before processing control input")
        if interval:
            # Use the high-resolution clock for pacing on Windows.
            remaining = self._next_update - time.perf_counter()
            if remaining > 0:
                time.sleep(min(remaining, interval))
            self._next_update = time.perf_counter() + interval
        if self._desktop is not None and self._desktop.returncode is not None:
            code = self._desktop.returncode
            self._alive = False
            self._frames.stop_input()
            if not self._scheduled:
                try:
                    self.close()
                except Exception as error:
                    # Report the exit status with the cleanup failure as its cause; close() can be retried.
                    if code:
                        raise RuntimeError(f"Electron exited with status {code}") from error
                    raise
            if code:
                raise RuntimeError(f"Electron exited with status {code}")
            return False
        # Observe completed output before applying new input, so it cannot clear a newer camera change.
        self._frames.observe_publications(
            {viewport.source_id: viewport.read_publication(context=self._active_view) for viewport in self._rendered}
        )
        if self._stage_resource is not None:
            current = getattr(self._stage_reader(), "current_time", None)
            # A context without a simulation clock is dated by control calls, so clients see later changes.
            self._time_ns = int(current) if current is not None else self._time_ns + 1
        self._frames.update()
        # Only rendered viewports navigate; a callback source refuses navigation.
        for viewport in self._rendered:
            if viewport.flush_camera(context=self._active_view):
                self._frames.request_render(viewport.source_id)
        return True

    def wait_until_ready(
        self, simulation: Simulation, *, suspend: Sequence[str] = (), timeout: float | None = None
    ) -> bool:
        """Step ``simulation`` until a client draws its first frame, holding ``suspend`` participants still.

        Attach :attr:`control` and the renderer to ``simulation`` first. Each step advances just past the next control
        activation and then sleeps for that interval, so the window opens on the initial scene rather than one already
        in motion, and owner time stays on the activation grid for the steps that follow.

        Args:
            simulation: Simulation that runs this viewer's control and the renderer.
            suspend: Participants kept suspended while waiting, such as physics; resumed once a client has drawn.
            timeout: Maximum seconds to wait; None waits until a client draws or the viewer closes.

        Returns:
            True once a client has drawn, False if the viewer closed first.

        Raises:
            ValueError: The timeout is invalid.
            TimeoutError: No client drew before the timeout.
            RuntimeError: The calling thread is invalid.

        Example:

            .. code-block:: python

                simulation.attach_participant("viewer_control", viewer.control, position=1)
                simulation.attach_participant("renderer", renderer, position=4)
                viewer.wait_until_ready(simulation, suspend=("physics",))
        """
        if timeout is not None and (not math.isfinite(timeout) or timeout <= 0):
            raise ValueError("Ready timeout must be finite and positive")
        deadline = None if timeout is None else time.monotonic() + timeout
        self._step_while(simulation, suspend, lambda: not self.ready, deadline)
        return self.ready

    def hold_until_closed(self, simulation: Simulation, *, suspend: Sequence[str] = ()) -> None:
        """Keep a finished scene navigable: step ``simulation`` with ``suspend`` participants still until closed.

        Attach :attr:`control` and the renderer to ``simulation`` first. A browser-only viewer stays open until
        :meth:`close` or an interrupt.

        Args:
            simulation: Simulation that runs this viewer's control and the renderer.
            suspend: Participants kept suspended, such as physics and application control.

        Raises:
            RuntimeError: The calling thread is invalid.
        """
        self._step_while(simulation, suspend, lambda: True, None)

    def _step_while(
        self, simulation: Simulation, suspend: Sequence[str], condition: Callable[[], bool], deadline: float | None
    ) -> None:
        self._check_thread()
        period = self._control_period
        for identity in suspend:
            simulation.suspend_participant(identity)
        while self.alive and condition():
            if deadline is not None and time.monotonic() >= deadline:
                raise TimeoutError("No client displayed the viewer before the timeout")
            # Step just past the next control activation, so owner time stays on the activation grid however many
            # steps this takes: 0 -> 1, then period.time_at(k) + 1.
            now = int(simulation.current_time)
            interval = period.time_at(period.index_at_or_after(now)) + 1 - now
            simulation.step(interval)
            time.sleep(interval / 1_000_000_000)
        # Only on a normal exit: an exception unwinds into the caller closing the simulation.
        for identity in suspend:
            simulation.resume_participant(identity)

    @property
    def needs_render(self) -> bool:
        """Whether navigation or visibility changed since a rendered viewport's last observed render.

        Viewports over a ``CallbackSource`` never count, since no render produces their frames.
        """
        return self._frames.needs_render or self._frames.has_pending_input

    @property
    def frame_requested(self) -> bool:
        """Whether a consumer has room for another image, including one prefetched image."""
        return self._frames.frame_requested

    def should_render(self, scene_changed: bool = False) -> bool:
        """Decide whether a visible client needs a frame of a rendered viewport, including startup and navigation.

        When this returns True, render every viewport that reads the context: ``needs_render`` stays True until each
        of those that needs a frame, including one whose pane is hidden, has published one. Viewports over a
        ``CallbackSource`` take no part, since no render produces their frames.

        Args:
            scene_changed: Whether simulation or application authoring changed the scene since its last render.

        Returns:
            Whether to render. Keep unrendered scene changes pending until rendering completes.
        """
        visible = any(viewport.visible for viewport in self._rendered)
        return visible and (self.needs_render or (self.ready and scene_changed and self.frame_requested))

    def close(self) -> None:
        """Release the desktop, server and viewport manager, and unregister the viewports; preserve the producer.

        A running control activation finishes first; later activations do nothing. Delivery workers
        drain before subscriptions are released. Close the viewer and its viewports before the simulation
        closes the renderer. If a worker cannot drain, retry close after its outstanding read finishes.
        Once drained, every cleanup is attempted once, even when another cleanup raises, except stopping the
        viewport manager: if its provider callbacks do not finish, a later close stops it again. Close raises in
        that case, unless another exception is propagating, when the failure is logged instead. The viewports are
        unregistered once the manager has stopped.

        Raises:
            RuntimeError: The calling thread is invalid, delivery did not drain, or resource cleanup failed.
        """
        self._check_thread()
        with self._phase_lock:
            if self._cleanup_complete:
                # The manager's workers must drain before the interpreter exits, so retry a host that failed to stop.
                if not self._host_stopped:
                    self._stop_host()
                return
            self._closed = True
        # Keep the host and borrowed providers alive if a delivery read cannot drain yet.
        # A subsequent close retries cleanup after the outstanding reader finishes.
        self._frames.drain()
        with ExitStack() as cleanup:
            # Callbacks run in reverse, so the host stops last.
            cleanup.callback(self._stop_host)
            if self._desktop is not None:
                desktop, self._desktop = self._desktop, None
                cleanup.callback(desktop.close)
            panes, self._capture_panes = self._capture_panes, {}
            for pane in panes.values():
                cleanup.callback(self._host.viewport_manager.close, pane, owner=self._capture_owner)
            cleanup.callback(self._frames.close)
            # Mark completion before the callbacks unwind: each disposal is attempted once, even if one raises.
            self._cleanup_complete = True

    def _stop_host(self) -> None:
        # Stops the owned manager; unregister only after it drained, so a failed stop keeps the viewports here.
        # While an exception propagates, the host logs an undrained manager instead of raising, so check it here.
        self._host.stop()
        if not self._host.viewport_manager.wait_stopped(0):
            return
        self._host_stopped = True
        with ExitStack() as cleanup:
            for viewport in self._viewports:
                cleanup.callback(viewport.unregister)

    def read_frame(self, *, source_id: str | None = None, timeout: float = 10.0) -> ViewportFrame:
        """Capture a retained image of one viewport without requiring a desktop or connected browser.

        The producer still owns stepping. This method reads the manager on the owner
        thread without running viewer control, including when control is scheduled.
        Enable CPU readback in the renderer configuration when pixels are needed; reading never renders.
        Capturing does not mark the image as presented by a client. The returned pixels
        retain the producer's dimensions and values; display scaling never changes capture.

        Args:
            source_id: ``source_id`` of the viewport to capture; defaults to the first viewport.
            timeout: Maximum seconds to wait for the source to become ready.

        Returns:
            Retained producer image and capture metadata.

        Raises:
            ValueError: Timeout is invalid, or no viewport of this viewer has ``source_id``.
            RuntimeError: The viewer closed or the source failed.
            TimeoutError: The source did not produce an image before the deadline.
        """
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("Capture timeout must be finite and positive")
        if source_id is None:
            source_id = self._viewports[0].source_id
        elif source_id not in {viewport.source_id for viewport in self._viewports}:
            raise ValueError(f"No viewport of this viewer has source_id {source_id!r}")
        self._check_thread()
        if not self.alive:
            raise RuntimeError("Viewer closed before reading a frame")
        if not self._started:
            raise RuntimeError("Start the viewer before reading a frame")
        manager = self._host.viewport_manager
        index = next(i for i, viewport in enumerate(self._viewports) if viewport.source_id == source_id)
        # Reopening the same ID renews a live pane or recreates it after idle expiry. The ID extends the secret
        # owner token, so no other owner can claim it while the pane is expired.
        pane = manager.open(source_id, owner=self._capture_owner, viewport_id=f"{self._capture_owner}-{index}")["id"]
        self._capture_panes[source_id] = pane
        try:
            frame = self._await_capture(manager, pane, timeout)
        except BaseException:
            # Release the temporary visibility without masking the capture failure.
            with suppress(Exception):
                self._hide_capture(manager, pane)
            raise
        self._hide_capture(manager, pane)
        return frame

    def _await_capture(self, manager: ViewportManager, pane: str, timeout: float) -> ViewportFrame:
        width, height = _CAPTURE_DEMAND_SIZE
        manager.update(pane, owner=self._capture_owner, visible=True, width=width, height=height)
        deadline = time.monotonic() + timeout
        while True:
            state = manager.state(pane, owner=self._capture_owner)
            if state["phase"] == "failed":
                raise RuntimeError(state.get("error") or "Capture source failed")
            if state["phase"] == "ready":
                try:
                    frame = manager.read_frame(pane, owner=self._capture_owner)
                except Exception as error:
                    raise RuntimeError(f"Capture source failed: {error}") from error
                if frame is not None:
                    return frame
            if time.monotonic() >= deadline:
                raise TimeoutError("Capture source did not produce an image")
            if not self.alive:
                raise RuntimeError("Viewer closed during capture")
            time.sleep(0.001)

    def _hide_capture(self, manager: ViewportManager, pane: str) -> None:
        width, height = _CAPTURE_DEMAND_SIZE
        manager.update(pane, owner=self._capture_owner, visible=False, width=width, height=height)

    def _register_stage_routes(self) -> None:
        # Clients discover one simulation; stage and property reads run in control() on the producer thread.
        # Lazy: the stage readers load only for stage panels, so importing the viewer stays light (test_imports.py).
        from isaacsim.application.host import WORLD_STATE_SCHEMA_VERSION, StageAccess

        self._stage = StageAccess()
        self._stage_resource = secrets.token_hex(12)
        add = self._host.router.add
        add("GET", "/simulations", self._list_simulations)
        add("POST", "/simulations/", self._world_state, prefix=True)
        add("GET", "/prim/metadata", self._prim_metadata)
        add("POST", "/prim/inspection", self._inspect_properties, access=Access.SESSION)
        # The client's stage and property panes follow a playing simulation that keeps its scene.
        state = {
            "generation": _STAGE_GENERATION,
            "run_state": "playing",
            "resetting": False,
            "scene": {"path": self._title, "loading": False, "error": None},
            "data_api": {
                "generation": _STAGE_GENERATION,
                "schema_version": WORLD_STATE_SCHEMA_VERSION,
                "hidden_roots": sorted(self._stage.hidden_roots),
            },
            "ticks": 0,
            "step_count": 0,
            "sim_epoch": 0,
            "failure": None,
            "views": [],
            "streams": {},
            "webrtc_status": "disabled",
        }
        for name, value in state.items():
            self._host.add_state(name, lambda value=value: value)
        for name in ("sim_time_ns", "presentation_time_ns"):
            self._host.add_state(name, lambda: self._time_ns)

    def _stage_reader(self) -> Any:
        return self._active_view if self._active_view is not None else self._context

    def _read_stage(self, read: Callable[[_ContextReads], Any]) -> Any:
        def run() -> Any:
            reader = self._stage_reader()
            # A view reports no publication times; a context has no clock, so its latest values are read.
            return read(_ContextReads(reader, self._time_ns))

        return self._frames.call(None, run)

    def _list_simulations(self, request: Request) -> dict[str, Any]:
        return {
            "simulations": [{"simulation_id": self._stage_resource, "status": "RUNNING"}],
            "total": 1,
            "limit": 10,
            "offset": 0,
        }

    def _world_state(self, request: Request) -> dict[str, Any]:
        # Lazy for the same reason as StageAccess in _register_stage_routes.
        from isaacsim.application.host import WorldState

        match = _WORLD_STATE.fullmatch(request.path)
        if match is None or unquote(match[1]) != self._stage_resource:
            raise ServiceError(HTTPStatus.NOT_FOUND, "NOT_FOUND", "The simulation does not exist")
        if match[2] == "write":
            raise ServiceError(HTTPStatus.FORBIDDEN, "PERMISSION_DENIED", _READ_ONLY, reason="read_only")
        try:
            body = request.json()
        except ServiceError as error:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "INVALID_ARGUMENT", error.message) from error
        if match[2] == "read":
            return self._read_stage(lambda world: WorldState(world).read(body))
        return self._read_stage(lambda world: WorldState(world).read_simulation_time(body))

    def _prim_metadata(self, request: Request) -> dict[str, Any]:
        paths = [path for path in request.params("path") if path]
        if not paths:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "no_path", "At least one prim path is required")
        result = self._read_stage(lambda world: self._stage.prim_metadata(world, paths))
        for row in result["attributes"]:
            row.update(writable=False, write_reason=_READ_ONLY)
        result["simulation_id"] = self._stage_resource
        return result

    def _inspect_properties(self, request: Request) -> dict[str, Any]:
        # World poses come from the context; other values come from world-state reads, which the client
        # repeats whenever the snapshot's time has advanced.
        # Lazy for the same reason as StageAccess in _register_stage_routes.
        from isaacsim.application.host import PropertyInspection

        body = request.json()
        if type(body.get("generation")) is not int or body["generation"] != _STAGE_GENERATION:
            raise ServiceError(HTTPStatus.CONFLICT, "scene_changed", "The inspected scene changed")
        paths = body.get("paths", [])
        if (
            not isinstance(paths, list)
            or len(paths) > 32
            or not all(isinstance(path, str) and path.startswith("/") for path in paths)
        ):
            raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_inspection", "Inspect at most 32 absolute prim paths")

        def inspect(world: _ContextReads) -> dict[str, Any]:
            objects = {}
            for path in paths:
                pose, transform = PropertyInspection.read_pose(world.published, path)
                objects[path] = {"pose": pose, "transform": transform, "values": {}}
            return {
                "state": "ready",
                "generation": _STAGE_GENERATION,
                "time_ns": str(world.current_time),
                "objects": objects,
            }

        return self._read_stage(inspect)

    @property
    def alive(self) -> bool:
        """Whether the viewer remains open; control checks desktop exit during scheduled activations."""
        return self._alive and not self._closed

    def _check_thread(self) -> None:
        if threading.get_ident() not in (self._owner, self._phase_thread):
            raise RuntimeError("Viewer lifecycle and direct phases must run on the producer thread")


class _ViewerControl(PythonParticipant):
    """Callable producer-thread control, also attachable to a simulation.

    Args:
        viewer: Viewer whose queued input this participant applies.
        rate: Scheduled control activation rate.
    """

    def __init__(self, viewer: Viewer, *, rate: RationalRate | None) -> None:
        self._viewer = viewer
        super().__init__(self._run, rate=rate)

    def initialize(self, view: Any) -> None:
        with self._viewer._phase_lock:
            # A viewer closed after attachment initializes normally; its activations then do nothing.
            if not self._viewer._started and not self._viewer._closed:
                raise RuntimeError("Start the viewer before starting its simulation")
            self._viewer._scheduled = True
            super().initialize(view)

    def __call__(self, *, interval: float = 0.0) -> bool:
        with self._viewer._phase_lock:
            if self._initialized:
                raise RuntimeError("The simulation drives attached viewer control")
            return self._viewer._control_input(interval=interval)

    def on_stopped(self) -> None:
        # Do not join presentation workers from the simulation's shutdown hook.
        self._viewer._frames.stop_input()

    def _run(self, view: Any) -> Any:
        viewer = self._viewer
        while True:
            # A closed viewer still yields so the scheduler's activation completes without work.
            with viewer._phase_lock:
                if not viewer._closed:
                    viewer._active_view = view
                    viewer._phase_thread = threading.get_ident()
                    try:
                        viewer._control_input()
                    finally:
                        viewer._active_view = None
                        viewer._phase_thread = None
            yield
