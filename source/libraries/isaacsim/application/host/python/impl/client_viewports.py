# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Session ownership and per-pane allocation of independent renderer outputs."""

from __future__ import annotations

import threading
import uuid
from http import HTTPStatus
from typing import Any

from isaacsim.application.host.impl.renderer_adapter import RendererViewportAdapter
from isaacsim.application.host.impl.session import Session
from isaacsim.application.host.impl.transport import Access, ReloadingError, Router, ServiceError, StreamResponse
from isaacsim.common.logging import Logger
from isaacsim.viewports.manager import ViewportSource

__all__ = ["ClientViewports"]

_LOGGER = Logger(__name__)


class ClientViewports:
    """Allocate independent viewports when clients open panes.

    Args:
        views: Owner of dynamic renderer outputs.
        manager: Application source subscription manager.
    """

    def __init__(self, views: Any, manager: Any) -> None:
        self.views = views
        self.manager = manager
        self._lock = threading.RLock()
        self._panes: dict[tuple[str, str], tuple[int, int, str]] = {}
        self._selections: dict[str, tuple[str, ...]] = {}

    def attach(self, session: Session) -> None:
        """Connect a client without reserving any viewport resources.

        Args:
            session: Client connecting to the host.
        """
        session.view_indices = ()

    def open(self, session: Session, source: str, pane_id: str | None = None) -> dict[str, Any]:
        """Create an independent camera/output for every renderer pane.

        Args:
            session: Client owning the pane.
            source: Renderer factory or external source identifier.
            pane_id: Optional stable pane identity for idempotent opening.

        Returns:
            Managed pane state with client-local viewport indices.
        """
        if source != self.views.renderer_name and not source.startswith(f"{self.views.renderer_name}:"):
            return self.manager.open(source, owner=session.session_id, viewport_id=pane_id)
        pane_id = pane_id or uuid.uuid4().hex
        key = (session.session_id, pane_id)
        internal = f"{self.views.renderer_name}:{session.session_id}:{pane_id}"

        def subscribed() -> bool:
            """Check the lease without renewing it on the client's behalf."""
            return self.manager.has_subscription(pane_id, owner=session.session_id, source_id=internal)

        with self._lock:
            if key in self._panes:
                try:
                    current = self.manager.state(pane_id, owner=session.session_id)
                except (KeyError, PermissionError):
                    current = None
                if current is not None and current["source"] == internal:
                    return self.pane(session, current)
                # A fresh physical index keeps the expired provider from creating the replacement.
                self._retire(session, pane_id)
            physical = self.views.allocate_view(session.session_id)
            local = session.view_indices.index(-1) if -1 in session.view_indices else len(session.view_indices)
            indices = list(session.view_indices)
            if local == len(indices):
                indices.append(physical)
            else:
                indices[local] = physical
            session.view_indices = tuple(indices)
            self._panes[key] = physical, local, internal

            def connect() -> Any:
                """Prepare the private output and return its managed subscription.

                Returns:
                    Adapter owning this pane's renderer subscription.
                """
                try:
                    self.views.prepare_view(physical, subscribed=subscribed)
                finally:
                    # A lease can expire during publication. Never retire a replacement with the same ID.
                    if not subscribed():
                        with session.lock, self._lock:
                            if self._panes.get(key) == (physical, local, internal):
                                self._retire(session, pane_id)
                return RendererViewportAdapter(self.views, physical, owner=session.session_id)

            self.manager.register(
                ViewportSource(
                    internal,
                    "Viewport",
                    self.views.renderer_name,
                    connect,
                    ("camera", "picking", "render-vars"),
                    "simulation",
                )
            )
            try:
                return self.pane(session, self.manager.open(internal, owner=session.session_id, viewport_id=pane_id))
            except Exception:
                self._retire(session, pane_id)
                raise

    def close(self, session: Session, pane_id: str) -> None:
        """Release the pane's camera, product, publisher, and source subscription.

        Args:
            session: Client owning the pane.
            pane_id: Managed pane identifier.
        """
        try:
            self.manager.close(pane_id, owner=session.session_id)
        finally:
            self._retire(session, pane_id)

    def _retire(self, session: Session, pane_id: str) -> None:
        """Remove a pane's allocation and source, ignoring already retired panes.

        Args:
            session: Client owning the pane.
            pane_id: Managed pane identifier.
        """
        with self._lock:
            owned = self._panes.pop((session.session_id, pane_id), None)
            if owned is None:
                return
            physical, local, source = owned
            indices = list(session.view_indices)
            indices[local] = -1
            while indices and indices[-1] == -1:
                indices.pop()
            session.view_indices = tuple(indices)
            try:
                self.manager.unregister(source)
            finally:
                self.views.remove_view(physical)

    def release(self, session: Session) -> None:
        """Release all resources and this client's contribution to shared highlighting.

        Args:
            session: Disconnected or expired client.
        """
        with session.lock:
            panes = {pane["id"] for pane in self.manager.states(owner=session.session_id)}
            with self._lock:
                panes.update(pane_id for owner, pane_id in self._panes if owner == session.session_id)
            for pane_id in panes:
                try:
                    self.close(session, pane_id)
                except Exception as error:
                    _LOGGER.error(f"Session {session.session_id} pane {pane_id} cleanup failed: {error}")
            for presenter in (self.views._gpu, self.views._media):
                if presenter is not None:
                    try:
                        presenter.close_owner(session.session_id)
                    except Exception as error:
                        _LOGGER.error(f"Session {session.session_id} presentation cleanup failed: {error}")
            session.selection.replace([])
            with self._lock:
                self._selections.pop(session.session_id, None)
            try:
                with self.views._host.reading(wait=False) as world:
                    self._apply_selection(session, world)
            except ReloadingError:
                pass

    def physical_view(self, session: Session, index: int) -> int:
        """Resolve a local view owned by the caller.

        Args:
            session: Client whose presentation state is accessed.
            index: Client-local viewport number.

        Returns:
            Physical renderer slot owned by the caller.

        Raises:
            ServiceError: If the session has disconnected or does not own viewport ``index``.
        """
        if not session.active:
            raise ServiceError(HTTPStatus.UNAUTHORIZED, "unknown_session", "Session has disconnected")
        if not 0 <= index < len(session.view_indices) or session.view_indices[index] < 0:
            raise ServiceError(HTTPStatus.NOT_FOUND, "unknown_view", f"No client viewport {index}")
        return session.view_indices[index]

    def sources(self) -> list[dict[str, Any]]:
        """Advertise a renderer factory plus shared external sources.

        Returns:
            Renderer factory and external source descriptors.
        """
        prefix = f"{self.views.renderer_name}:"
        renderer = (
            [
                {
                    "id": self.views.renderer_name,
                    "label": "Viewport",
                    "provider": self.views.renderer_name,
                    "capabilities": ["camera", "picking", "render-vars"],
                    "clock": "simulation",
                }
            ]
            if self.views.supports_dynamic_views
            else []
        )
        return renderer + [entry for entry in self.manager.sources() if not entry["id"].startswith(prefix)]

    def pane(self, session: Session, state: dict[str, Any]) -> dict[str, Any]:
        """Translate a managed renderer descriptor back to client-local indices.

        Args:
            session: Client whose presentation state is accessed.
            state: Managed viewport descriptor returned by the source manager.

        Returns:
            Descriptor with client-local renderer indices.
        """
        presentation = state.get("presentation")
        if presentation and presentation.get("type") == "renderer":
            index = session.view_indices.index(presentation["view"])
            state = {**state, "presentation": {**presentation, "view": index}}
        prefix = f"{self.views.renderer_name}:"
        if state.get("source", "").startswith(prefix):
            state = {**state, "source": self.views.renderer_name}
        return state

    def states(self, session: Session | None) -> list[dict[str, Any]]:
        """Read only this client's viewport state; anonymous discovery has no UI state.

        Args:
            session: Client whose presentation state is accessed.

        Returns:
            Requested client viewport states.
        """
        if session is None:
            return []
        states = {
            state["index"]: state for state in self.views.states(tuple(i for i in session.view_indices if i >= 0))
        }
        return [
            {**states[index], "index": local} if index >= 0 else None
            for local, index in enumerate(session.view_indices)
        ]

    def streams(self, session: Session | None) -> set[Any]:
        """Return the outputs currently bound to the client's private slots.

        Args:
            session: Client whose presentation state is accessed.

        Returns:
            Currently bound stream identities.
        """
        if session is None:
            return set()
        return {
            stream
            for index in session.view_indices
            if index >= 0 and (stream := self.views._slot(index).stream_id) is not None
        }

    def restore_selection(self, world: Any, sessions: list[Session]) -> None:
        """Reapply client selections after a world reset.

        Args:
            world: Current simulation world.
            sessions: Live client sessions to restore.
        """
        for session in sessions:
            with session.lock:
                if not session.active:
                    continue
                if session.scene != world.scene:
                    session.selection.replace([])
                session.scene = world.scene
                self._apply_selection(session, world)

    def _apply_selection(self, session: Session, world: Any = None) -> bool:
        """Publish the client's gizmo target and its contribution to shared outlines.

        Args:
            session: Client whose selection is applied.
            world: Current world, or None to acquire it from the host.

        Returns:
            Whether any renderer supports selection outlines.
        """
        if world is None:
            with self.views._host.reading() as current:
                return self._apply_selection(session, current)
        paths = session.selection.paths
        capture = world.gizmo_capture
        if capture is not None:
            capture.select(paths, owner=session.session_id)
        # Native outlines are shared; one union keeps all products in the same render
        # batch while each client's inspector and gizmo retain their own selection.
        with self._lock:
            if paths:
                self._selections[session.session_id] = tuple(paths)
            else:
                self._selections.pop(session.session_id, None)
            supported = world.set_selection_outline(
                sorted({path for paths in self._selections.values() for path in paths})
            )
        self.views._host.request_redraw()
        return supported

    def register_routes(self, router: Router) -> None:
        """Scope every viewport read, write, and media negotiation to its session.

        Args:
            router: Application route registry.
        """
        routes = Router()
        self.views.register_routes(routes)
        for route in routes.routes():
            access = Access.SESSION if route.access is Access.PUBLIC else route.access
            # Output selection is presentation state, available to observers too.
            if route.path == "/rendervars":
                access = Access.SESSION
            router.add(route.method, route.path, self._handler(route), access=access, prefix=route.prefix)

    def _handler(self, route: Any) -> Any:
        """Scope a viewport route to its owner without locking across frame or pick waits.

        Args:
            route: Renderer route to wrap.

        Returns:
            Handler translating client-local views and checking session ownership.
        """

        def handle(request: Any) -> Any:
            """Authorize and dispatch a request, rejecting results for a released pane.

            Args:
                request: Session-authorized transport request.

            Returns:
                Wrapped route response.

            Raises:
                ServiceError: If the session has disconnected, the selection is invalid, the session does not own
                    the requested viewport or stream, or the viewport closed while the route ran.
            """
            session = request.session
            with session.lock:
                if not session.active:
                    raise ServiceError(HTTPStatus.UNAUTHORIZED, "unknown_session", "Session has disconnected")
                if route.path == "/selection":
                    try:
                        paths = session.selection.replace(request.json().get("paths"))
                    except ValueError as error:
                        raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_selection", str(error)) from error
                    supported = self._apply_selection(session)
                    return {
                        "paths": paths,
                        "supported": supported,
                        "views": (
                            sum(self.views._slot(index).active for index in session.view_indices if index >= 0)
                            if supported
                            else 0
                        ),
                    }
                if route.path in {"/presentation/close", "/presentation/stats", "/presentation/gpu/close"}:
                    # These presenters authorize by token and session, independent of any pane index.
                    return route.handler(request)
                if route.path == "/streams":
                    streams = self.streams(session)
                    return {"streams": sorted(map(str, streams)), "stats": self.stream_stats(session)}
                if route.path in {"/frame", "/stream"}:
                    self._check_stream(request, session)
                # A proxy preserves the original request for transport-owned streaming callbacks.
                if route.path in {"/frame", "/stream"}:
                    physical = next(
                        index
                        for index in session.view_indices
                        if index >= 0 and str(self.views._slot(index).stream_id) == request.param("id")
                    )
                else:
                    physical = self.physical_view(session, request.view())
                scoped = _ViewportRequest(request, physical)
                if route.path not in {"/frame", "/pick"}:
                    result = route.handler(scoped)
                    if isinstance(result, StreamResponse):
                        original = result.write

                        def write(raw: Any) -> None:
                            """Stream frames while checking the client's current binding.

                            Args:
                                raw: Transport-owned streaming request.
                            """
                            original(_ViewportRequest(raw, physical, lambda: self._check_stream(raw, session)))

                        return StreamResponse(write)
                    return result
            # Reset restores selection under the session lock before the first step.
            # Frame and pick waits must allow that step to produce their results.
            result = route.handler(scoped)
            with session.lock:
                if not session.active:
                    raise ServiceError(HTTPStatus.UNAUTHORIZED, "unknown_session", "Session has disconnected")
                if physical not in session.view_indices:
                    raise ServiceError(HTTPStatus.NOT_FOUND, "unknown_view", "Viewport has closed")
                if route.path == "/frame":
                    self._check_stream(request, session)
            return result

        return handle

    def stream_stats(self, session: Session | None) -> dict[str, Any]:
        """Read frame counters for the caller's currently bound streams.

        Args:
            session: Client whose presentation state is accessed.

        Returns:
            Frame counters for the caller's streams.
        """
        allowed = set(map(str, self.streams(session)))
        return {key: value for key, value in self.views._streams.stats().items() if key in allowed}

    def _check_stream(self, request: Any, session: Session) -> None:
        """Reject streams no longer bound to a live client.

        Args:
            request: Request containing the stream identifier.
            session: Client consuming the stream.

        Raises:
            ServiceError: The session is inactive or does not own the stream binding.
        """
        if not session.active or request.param("id") not in set(map(str, self.streams(session))):
            raise ServiceError(HTTPStatus.NOT_FOUND, "unknown_stream", "Stream is not bound to this client")


class _ViewportRequest:
    """Delegate transport access while translating the local viewport number.

    Args:
        request: Original HTTP request.
        view: Resolved physical renderer slot.
        check: Optional ownership check repeated while streaming.
    """

    def __init__(self, request: Any, view: int, check: Any = None) -> None:
        self._request = request
        self._view = view
        self.check_stream = check or (lambda: None)

    def view(self) -> int:
        """Return the physical renderer index authorized for this request.

        Returns:
            Physical viewport index resolved at authorization.
        """
        return self._view

    def __getattr__(self, name: str) -> Any:
        """Read an attribute from the original transport request.

        Args:
            name: Requested attribute name.

        Returns:
            Attribute value supplied by the original request.
        """
        return getattr(self._request, name)
