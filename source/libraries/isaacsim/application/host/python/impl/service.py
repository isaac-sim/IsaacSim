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

"""The assembled host: simulation host, stage access, viewports, sessions and the HTTP routes over them.

An app builds an :class:`AppHost` with a world opener and its viewport slots, adds its own routes to
:attr:`AppHost.router` and verbs to :attr:`AppHost.inbox`, contributes ``/state`` entries with
:meth:`AppHost.add_state`, and calls :meth:`AppHost.start`.
"""

from __future__ import annotations

import os
import signal
import sys
import threading
import time
import weakref
from collections.abc import Callable, Iterable, Sequence
from http import HTTPStatus
from importlib.machinery import ExtensionFileLoader
from pathlib import Path
from typing import Any

from isaacsim.application.host.impl import content
from isaacsim.application.host.impl.application_host import ApplicationHost
from isaacsim.application.host.impl.client_viewports import ClientViewports
from isaacsim.application.host.impl.host_launch import LAUNCH_TOKEN_VARIABLE, require_loopback_address
from isaacsim.application.host.impl.run_loop import SimulationHost, WorldOpener
from isaacsim.application.host.impl.session import Capabilities, Session
from isaacsim.application.host.impl.simulation_routes import SimulationRoutes
from isaacsim.application.host.impl.stage_access import StageAccess
from isaacsim.application.host.impl.streams import StreamRegistry
from isaacsim.application.host.impl.transport import Access, Request, ServiceError
from isaacsim.application.host.impl.viewport_routes import (
    ViewportRoutes,
    VisualizerRoutes,
)
from isaacsim.application.host.impl.viewports import ViewportSet, ViewportSpec
from isaacsim.application.host.impl.world import RendererMode, RendererPlan
from isaacsim.application.host.impl.worldstate_routes import WorldStateRoutes
from isaacsim.viewports.presentation import FrameEncoder
from isaacsim.viewports.visualizers import VisualizerManager

__all__ = ["AppHost", "STARTUP_MARKER"]

#: Prefix of the startup phase lines the Electron shell shows while the host starts.
STARTUP_MARKER = "STARTUP"

#: Content-browser writes: operation -> required body keys, in argument order.
_CONTENT_EDITS: dict[str, tuple[Callable[..., dict[str, Any]], tuple[str, ...], tuple[str, ...]]] = {
    "mkdir": (content.create_directory, ("parent", "name"), ()),
    "rename": (content.rename_entry, ("path", "name"), ()),
    "delete": (content.delete_entry, ("path",), ()),
    "copy": (content.copy_entry, ("source", "destination"), ("name",)),
    "move": (content.move_entry, ("source", "destination"), ()),
}


class AppHost(ApplicationHost):
    """A simulation host with the shared HTTP protocol.

    Args:
        open_world: Opens a world for a scene path.
        scene: Initial scene path.
        viewports: Viewport slots, matching the RenderProducts the opener authors.
        renderer_name: Default renderer supplied by the world opener (full.rtx, lite.vk or lite.gl). Its first mode
            renders new viewports and the scene's own RenderProducts, and it names the client viewport source.
        renderer_modes: Render modes each viewport may switch to. The host then opens every world with
            ``open_world(scene, wake, renderer_plan=plan)``: a :class:`RendererPlan` that opens the default mode, the
            preloaded modes, and each mode a viewport renders with, and assigns each viewport product its mode.
            Switching a viewport to an open mode moves it to that renderer; another mode reopens the world. Without
            modes, the opener is called without a plan and viewports cannot switch.
        preload_renderer_modes: Render modes of ``renderer_modes`` every world opens even while no viewport renders
            with them, so switching a viewport to them never reopens the world. Of modes that share a participant, a
            world opens one, and switching to another applies its settings in place.
        viewport_factory: Creates a unique camera and product specification when a renderer pane opens.
        hidden_roots: Viewer-owned roots, in addition to ``/TempChangeTracking``. The host reports them as hidden,
            rejects external writes under them, and keeps their cameras out of viewport camera lists.
        world_up: Stage up axis.
        host: IPv4 loopback address or ``localhost`` to bind.
        port: Port to bind; 0 picks a free one.
        client_roots: ``(url_prefix, directory)`` pairs of client files to serve.
        content_writes: Offer the content browser's writes.
        stage_writes: Permit stage edits, including property writes and moving bound scene cameras.
        encoder: HTTP frame encoder; CPU JPEG by default, or lossless PNG.
        presentation: Requested transport policy for viewport images.
        token: Launch token ``/connect`` requires for the constructor role. Defaults to
            ``ISAACSIM_APP_TOKEN`` (``LAUNCH_TOKEN_VARIABLE``) from the Electron window that started this host, else
            generated.

    Raises:
        ValueError: ``host`` is not an IPv4 loopback address or ``localhost``, ``renderer_modes`` repeats a mode or
            none of them belongs to ``renderer_name``, ``preload_renderer_modes`` names a mode it does not offer,
            or ``viewports`` are out of index order or share a ``camera`` or ``product``. A ``viewport_factory``
            spec that does either is refused when its pane is allocated.
    """

    def __init__(
        self,
        *,
        open_world: WorldOpener,
        scene: str,
        viewports: Sequence[ViewportSpec] = (),
        renderer_name: str = "full.rtx",
        renderer_modes: Sequence[RendererMode] = (),
        preload_renderer_modes: Sequence[RendererMode] = (),
        viewport_factory: Callable[[int], ViewportSpec] | None = None,
        hidden_roots: Iterable[str] = (),
        world_up: tuple[float, float, float] = (0.0, 0.0, 1.0),
        host: str = "127.0.0.1",
        port: int = 0,
        client_roots: Iterable[tuple[str, Path]] = (),
        content_writes: bool = True,
        stage_writes: bool = True,
        encoder: FrameEncoder | None = None,
        presentation: str = "http",
        token: str | None = None,
    ) -> None:
        # Refuse a remote interface before creating native resources.
        require_loopback_address(host)
        renderer_modes = tuple(renderer_modes)
        if len(set(renderer_modes)) != len(renderer_modes):
            raise ValueError("renderer_modes must not repeat a mode")
        initial_mode = next((mode for mode in renderer_modes if mode.renderer == renderer_name), None)
        if renderer_modes and initial_mode is None:
            raise ValueError(f"renderer_modes offers no mode of {renderer_name}")
        if not set(preload_renderer_modes) <= set(renderer_modes):
            raise ValueError("preload_renderer_modes must be offered by renderer_modes")
        initial_plan = None
        if initial_mode is not None:
            # A world runs one mode of a participant with settings; a preloaded mode that shares one already chosen
            # opens that participant, as later plans do.
            initial_modes = [initial_mode]
            for mode in renderer_modes:
                if mode in preload_renderer_modes and not any(
                    other == mode or other.shares_participant(mode) for other in initial_modes
                ):
                    initial_modes.append(mode)
            initial_plan = RendererPlan(tuple(initial_modes))
        self._started_at = time.monotonic()
        self._content_writes = content_writes
        self._stage_writes = stage_writes
        self.streams = StreamRegistry()
        self.simulation = SimulationHost(open_world, scene, mark=self.mark, renderer_plan=initial_plan)
        self.inbox = self.simulation.inbox
        self.stage = StageAccess(self.simulation, hidden_roots=hidden_roots)
        self.world_state = WorldStateRoutes(self)
        self.viewports = (
            ViewportSet(
                self.simulation,
                self.stage,
                self.streams,
                viewports,
                encoder=encoder or FrameEncoder(),
                presentation=presentation,
                world_up=world_up,
                renderer_name=renderer_name,
                renderer_modes=renderer_modes,
                preload_modes=preload_renderer_modes,
                factory=viewport_factory,
                private_camera_roots=tuple(self.stage.hidden_roots),
            )
            if viewports or viewport_factory is not None
            else None
        )
        if initial_plan is not None and self.viewports is not None:
            self.simulation.set_renderer_planner(self.viewports.renderer_plan)
        # Only a client given this token may connect as a constructor and author files or the stage.
        token = token or os.environ.get(LAUNCH_TOKEN_VARIABLE) or None
        super().__init__(host=host, port=port, client_roots=client_roots, token=token)
        self.client_views = (
            ClientViewports(self.viewports, self.viewport_manager) if self.viewports is not None else None
        )
        # Native callback ownership is invisible to Python's cycle collector.
        host = weakref.proxy(self)
        self.visualizers = VisualizerManager(
            self.viewport_manager,
            generation=lambda: host.simulation.progress.generation,
            write_property=(lambda *args: host._write_visualizer_property(*args)) if stage_writes else None,
        )
        if self.client_views is not None:
            self.simulation.add_world_listener(
                lambda world: host.client_views.restore_selection(world, host.sessions.all())
            )
        self._register_routes()

    def mark(self, phase: str) -> None:
        """Print a startup phase marker for the Electron shell.

        Args:
            phase: Phase name, such as ``world`` or ``first_frame``.
        """
        print(f"{STARTUP_MARKER} {phase} {time.monotonic() - self._started_at:.2f}", flush=True)

    def _capabilities(self, session: Session | None) -> Capabilities:
        viewports = self.viewports
        clients = self.client_views
        allowed = clients.streams(session) if clients else set(self.streams.streams())
        streams = tuple(sorted(map(str, allowed)))
        indices = session.view_indices if session else ()
        view_streams = tuple(
            {**entry, "index": indices.index(entry["index"])}
            for entry in (viewports.view_streams() if viewports else ())
            if entry["index"] in indices
        )
        return Capabilities(
            stage_writes=self._stage_writes,
            viewport_sources=tuple(clients.sources() if clients else self.viewport_manager.sources()),
            native_textures=viewports.native_textures if viewports else False,
            webrtc=tuple(
                {**entry, "index": indices.index(entry["index"])}
                for entry in (viewports.presentations() if viewports else ())
                if entry["index"] in indices
            ),
            verbs=self.inbox.verbs,
            streams=streams,
            encodings=viewports.encodings if viewports else (),
            renderer=viewports.renderer_name if viewports else None,
            view_capacity=None if viewports and viewports.supports_dynamic_views else 0,
            active_views=tuple(
                indices.index(index) for index in (viewports.active_views() if viewports else ()) if index in indices
            ),
            view_streams=view_streams,
        )

    def _state(self, session: Session | None) -> dict[str, Any]:
        payload = self.simulation.status()
        views = self.client_views.states(session) if self.client_views else []
        payload.update(
            {
                "views": views,
                "data_api": self.world_state.describe(),
                "streams": self.client_views.stream_stats(session) if self.client_views else self.streams.stats(),
                "viewport_sources": (
                    self.client_views.sources() if self.client_views else self.viewport_manager.sources()
                ),
                "webrtc_status": "available" if self.viewports and self.viewports.presentations() else "disabled",
            }
        )
        for name, provider in self._state_providers.items():
            payload[name] = provider()
        return payload

    def start(self, *, on_listening: Callable[[], None] | None = None) -> AppHost:
        """Serve loading state while opening the scene, then start the simulation loop.

        Args:
            on_listening: Called when HTTP is available, before scene initialization.

        Returns:
            This host.
        """
        self.mark("runtime")
        try:
            super().start()
            self.mark("service")
            if on_listening is not None:
                on_listening()
            if self.viewports is not None:
                self.viewports.on_first_frame = lambda: self.mark("first_frame")
                self.viewports.start()
            self.mark("scene")
            self.simulation.start()
        except BaseException:
            self.stop()
            raise
        return self

    def serve(self, *, seconds: float = 0.0, on_listening: Callable[[], None] | None = None) -> int:
        """Start, serve until interrupted, terminated or out of time, then stop.

        On the main thread, ``SIGTERM`` (sent by the Electron shell when it quits or cancels startup) and ``SIGINT``
        (Ctrl+C) unwind startup or serving: startup cleanup and :meth:`stop` run once, without a second interruption.
        During native module initialization the host requests a stop and lets the loader finish. Interrupting
        registration can leave native types partially initialized. If startup absorbs an interruption or raises
        another error from it, the host still stops. Independent startup and cleanup errors propagate.
        An ignored signal stays ignored.

        Args:
            seconds: Serve at most this long; zero serves until interrupted.
            on_listening: Called when HTTP is available, before scene initialization.

        Returns:
            ``128 + SIGINT`` (130) after Ctrl+C, ``128 + SIGTERM`` (143) after termination, otherwise zero.

        Raises:
            ValueError: ``seconds`` is negative or not finite.
            OSError: The port is in use (``errno.EADDRINUSE``) or startup failed.

        Example:

            .. code-block:: python

                sys.exit(host.serve(on_listening=lambda: print("SERVICE_READY", flush=True)))
        """
        if not 0 <= seconds < float("inf"):
            raise ValueError(f"seconds must be finite and nonnegative, got {seconds!r}")
        # The first SIGTERM or SIGINT delivered; it decides the exit status.
        received: int | None = None
        # The interruption the handler raised; startup errors raised from it are its consequences, not failures.
        raised: KeyboardInterrupt | None = None
        deferred = False
        stopping = False
        # The exception the caller is handling, if any; any other active exception is startup's own error unwinding.
        outer = sys.exception()

        def request_stop(signum: int, frame: Any) -> None:
            """Unwind startup or serving once, then let cleanup finish without interruption.

            Runs between any two bytecodes of the main thread, so it takes no lock and does not block. While startup
            unwinds its own error, including the cleanup that error runs, the signal is recorded and that error wins.

            Args:
                signum: Signal number received.
                frame: Interrupted Python frame, if available.

            Raises:
                KeyboardInterrupt: On a stop outside native imports, shutdown and error handling.
            """
            nonlocal received, raised, deferred
            if received is not None and not deferred:
                return
            if received is None:
                received = signum
            deferred = False
            # Startup errors that the interruption causes are then not reported as scene or listener failures.
            self.simulation.request_stop()
            # Do not raise through a native initializer. The run loop already knows to stop,
            # and serve skips its wait loop even if startup returns normally.
            while frame is not None and frame.f_code is not AppHost.serve.__code__:
                if (
                    frame.f_code is ExtensionFileLoader.create_module.__code__
                    or frame.f_code is ExtensionFileLoader.exec_module.__code__
                ):
                    deferred = True
                    return
                frame = frame.f_back
            if not stopping and sys.exception() is outer:
                raised = KeyboardInterrupt()
                raise raised

        def listening() -> None:
            if on_listening is not None:
                on_listening()
            if deferred:
                raise KeyboardInterrupt

        previous: dict[int, Any] = {}
        if threading.current_thread() is threading.main_thread():
            # A handler installed outside Python reads as None and cannot be restored, and an ignored signal stays
            # ignored, so leave both alone.
            handlers = {signum: signal.getsignal(signum) for signum in (signal.SIGTERM, signal.SIGINT)}
            previous = {
                signum: handler for signum, handler in handlers.items() if handler not in (None, signal.SIG_IGN)
            }
        try:
            for signum in previous:
                signal.signal(signum, request_stop)
            self.start(on_listening=listening if on_listening is not None else None)
            deadline = time.monotonic() + seconds if seconds > 0 else None
            # Startup may have absorbed the interruption; the signal still ends serving.
            while received is None and (deadline is None or time.monotonic() < deadline):
                time.sleep(0.25)
        except KeyboardInterrupt:
            # An interruption that did not come through the handler, for example raised by the host itself, is a Ctrl+C.
            if received is None:
                received = signal.SIGINT
        except BaseException as error:
            # An import or native call converts the interruption, and startup wraps that, with explicit causes. An error
            # that has the interruption only as its context, such as a failed cleanup, is not a consequence.
            cause: BaseException | None = error
            while cause is not None and cause is not raised:
                cause = cause.__cause__
            if raised is None or cause is None:
                raise
        finally:
            stopping = True
            try:
                self.stop()
            finally:
                for signum, handler in previous.items():
                    signal.signal(signum, handler)
        # As a shell reports a process that a signal ended.
        return 128 + received if received is not None else 0

    def stop(self) -> None:
        """Stop serving, stop the publishers and the loop, and close the world. Safe to call twice.

        Raises:
            RuntimeError: Owned viewport provider connections did not finish closing; call ``stop`` again.
        """
        try:
            self._stop_serving()
        finally:
            try:
                if self.viewports is not None:
                    self.viewports.stop()
            finally:
                # Wake image readers before the HTTP server drains its request workers.
                self.streams.close()
                try:
                    # Cancel outstanding publications before joining their HTTP callers.
                    self.simulation.shutdown()
                finally:
                    super().stop()

    def __enter__(self) -> AppHost:
        """Enter the resource scope.

        Returns:
            This resource owner.
        """
        return self.start()

    def __exit__(self, *exc_info: Any) -> None:
        """Release the resource on scope exit.

        Args:
            *exc_info: Exception type, value, and traceback supplied by the context manager.
        """
        self.stop()

    def _register_routes(self) -> None:
        from isaacsim.application.host.impl.editing_routes import EditingRoutes

        EditingRoutes(self).register()
        SimulationRoutes(self).register()
        ViewportRoutes(self.viewport_manager, self.client_views).register_routes(self.router)
        VisualizerRoutes(self.visualizers).register_routes(self.router)
        add = self.router.add
        add("GET", "/prim/metadata", self._prim_metadata)
        add("POST", "/prim/inspection", self._inspect_properties, access=Access.SESSION)
        add("GET", "/prim/command", self._prim_command, access=Access.AUTHOR)
        add("POST", "/scene", self._scene, access=Access.AUTHOR)
        add("GET", "/roots", lambda request: content.roots())
        add("GET", "/browse", self._browse)
        add("POST", "/content/", self._content_edit, access=Access.AUTHOR, prefix=True)
        if self.viewports is not None:
            self.client_views.register_routes(self.router)

    def _attach_session(self, session: Session) -> None:
        if self.client_views is not None:
            self.client_views.attach(session)
            session.scene = self.simulation.status()["scene"]["path"]

    def _release_session(self, session: Session) -> None:
        if self.client_views is not None:
            self.client_views.release(session)
        else:
            super()._release_session(session)

    def _inspect_properties(self, request: Request) -> dict[str, Any]:
        """Read session-owned snapshots without reading simulation tensors on HTTP threads.

        Args:
            request: Property paths and selection to inspect.

        Returns:
            Current property values and metadata.

        Raises:
            ServiceError: With status 409 if the requested generation is not the current scene, or 400 if the
                inspected paths are invalid.
            ReloadingError: If no world is open, or one is being loaded or replaced.
        """
        body = request.json()
        with self.simulation.reading(wait=False) as world:
            generation = self.simulation.progress.generation
            if type(body.get("generation")) is not int or body["generation"] != generation:
                raise ServiceError(HTTPStatus.CONFLICT, "scene_changed", "The inspected scene changed")
            inspection = world.inspection
            if inspection is None:
                return {"state": "unsupported", "generation": generation}
            try:
                result = inspection.request(
                    request.session.session_id,
                    body.get("paths", []),
                    [],
                    refresh=body.get("refresh") is True,
                )
            except ValueError as error:
                raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_inspection", str(error)) from error
            return {
                **result,
                "objects": {
                    path: {
                        "pose": item.get("pose"),
                        "transform": item.get("transform"),
                        # Ordinary attributes still come from the data API. Only computed
                        # physics state overrides its authored initial-condition values.
                        "values": {
                            name: item["values"][name]
                            for name in ("physics:velocity", "physics:angularVelocity")
                            if name in item.get("values", {})
                        },
                    }
                    for path, item in result.get("objects", {}).items()
                },
                "generation": generation,
            }

    def _prim_metadata(self, request: Request) -> dict[str, Any]:
        """Serve editor descriptions; simulation values are read through world-state:read.

        Args:
            request: Request containing the prim paths to describe.

        Returns:
            Prim metadata and the current simulation resource identity.

        Raises:
            ServiceError: The request does not include a prim path.
        """
        with self.simulation.data_access() as world:
            paths = [path for path in request.params("path") if path]
            if not paths:
                raise ServiceError(
                    HTTPStatus.BAD_REQUEST,
                    "no_path",
                    "At least one prim path is required",
                )
            result = self.stage.prim_metadata(world, paths)
            if not self._stage_writes:
                for attribute in result["attributes"]:
                    attribute.update(writable=False, write_reason="This host serves the stage read-only")
            result["simulation_id"] = self.world_state.resource_id(self.simulation.progress.generation)
        return result

    def _write_visualizer_property(self, path: str, name: str, value: Any, generation: int) -> dict[str, Any]:
        return self.stage.write_property(path, name, value, expected_generation=generation)

    def _prim_command(self, request: Request) -> dict[str, Any]:
        identifier = request.param("id", "")
        try:
            generation = int(request.param("generation", ""))
            if not 1 <= len(identifier) <= 64:
                raise ValueError("A command identifier is required")
        except ValueError as error:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "invalid_command", str(error)) from error
        with self.simulation.reading(wait=False) as world:
            if generation != self.simulation.progress.generation:
                return {"state": "unknown"}
            source = request.param("source", "capture")
            key = f"{request.session.session_id}:{identifier}"
            if source == "external":
                status = world.external_client.command_status(key)
            elif source == "capture":
                status = world.commands.ledger.status(key)
            else:
                raise ServiceError(HTTPStatus.BAD_REQUEST, "INVALID_ARGUMENT", "Unknown property command source")
        if "result" in status:
            status["activation_time_ns"] = str(status.pop("result"))
        return status

    def _scene(self, request: Request) -> tuple[dict[str, Any], HTTPStatus]:
        path = request.json().get("path")
        if not path:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "no_path", "scene switch requires 'path'")
        try:
            result = self.simulation.open_scene(str(path))
        except FileNotFoundError as error:
            raise ServiceError(HTTPStatus.NOT_FOUND, "not_found", str(error)) from error
        return result, HTTPStatus.ACCEPTED if result["accepted"] else HTTPStatus.CONFLICT

    def _browse(self, request: Request) -> dict[str, Any]:
        path = request.param("path")
        if not path:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "no_path", "this route requires ?path=<absolute directory>")
        try:
            return content.list_directory(
                path, show_hidden=request.flag("show_hidden"), dirs_only=request.flag("dirs_only")
            )
        except FileNotFoundError as error:
            raise ServiceError(HTTPStatus.NOT_FOUND, "not_found", str(error)) from error
        except NotADirectoryError as error:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "not_a_directory", str(error)) from error
        except PermissionError as error:
            raise ServiceError(HTTPStatus.FORBIDDEN, "access_denied", str(error)) from error

    def _content_edit(self, request: Request) -> dict[str, Any]:
        if not self._content_writes:
            raise ServiceError(
                HTTPStatus.SERVICE_UNAVAILABLE, "no_content_edit", "this host serves the content browser read-only"
            )
        operation = request.path[len("/content/") :]
        if operation not in _CONTENT_EDITS:
            raise ServiceError(HTTPStatus.NOT_FOUND, "unknown_route", f"no content operation {operation!r}")
        function, required, optional = _CONTENT_EDITS[operation]
        body = request.json()
        arguments = []
        for key in required:
            value = body.get(key)
            if not isinstance(value, str) or not value:
                raise ServiceError(
                    HTTPStatus.BAD_REQUEST, "missing_argument", f"{operation} requires a non-empty {key!r}"
                )
            arguments.append(value)
        options = {}
        for key in optional:
            if body.get(key) is None:
                continue
            if not isinstance(body[key], str) or not body[key]:
                raise ServiceError(HTTPStatus.BAD_REQUEST, "missing_argument", f"{key!r} must be a non-empty string")
            options[key] = body[key]
        try:
            return function(*arguments, **options)
        except FileNotFoundError as error:
            raise ServiceError(HTTPStatus.NOT_FOUND, "not_found", str(error)) from error
        except FileExistsError as error:
            raise ServiceError(HTTPStatus.CONFLICT, "exists", str(error)) from error
        except NotADirectoryError as error:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "not_a_directory", str(error)) from error
        except PermissionError as error:
            raise ServiceError(HTTPStatus.FORBIDDEN, "access_denied", str(error)) from error
        except ValueError as error:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "refused", str(error)) from error
        except OSError as error:
            raise ServiceError(HTTPStatus.INTERNAL_SERVER_ERROR, "io_error", str(error)) from error
