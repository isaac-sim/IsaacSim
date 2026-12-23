# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""HTTP and session ownership shared by simulation hosts and attached viewers."""

from __future__ import annotations

import hmac
import secrets
import sys
import threading
from collections.abc import Callable, Iterable
from contextlib import nullcontext
from http import HTTPStatus
from pathlib import Path
from typing import Any

from isaacsim.application.host.impl.host_launch import require_loopback_address
from isaacsim.application.host.impl.session import Capabilities, NeedUnavailableError, Role, Session, SessionRegistry
from isaacsim.application.host.impl.transport import Access, HttpServer, Request, Router, ServiceError
from isaacsim.common.logging import Logger
from isaacsim.viewports.manager import ViewportManager

_LOGGER = Logger(__name__)


class ApplicationHost:
    """Serve application sessions without owning a simulation or borrowed viewport manager.

    Args:
        manager: Borrowed viewport manager. Created and owned by this host when omitted.
        host: IPv4 loopback address or ``localhost`` to listen on.
        port: Listening port, or zero for an available port.
        client_roots: Static client resource mounts.
        token: Constructor-role secret, generated when omitted.

    Raises:
        ValueError: ``host`` is not an IPv4 loopback address or ``localhost``.
    """

    def __init__(
        self,
        *,
        manager: ViewportManager | None = None,
        host: str = "127.0.0.1",
        port: int = 0,
        client_roots: Iterable[tuple[str, Path]] = (),
        token: str | None = None,
    ) -> None:
        require_loopback_address(host)
        self.viewport_manager = manager if manager is not None else ViewportManager()
        self._owns_manager = manager is None
        self._host_address = (host, port)
        self._client_roots = list(client_roots)
        self.token = token or secrets.token_urlsafe(24)
        self.sessions = SessionRegistry(self.capabilities)
        self._session_stop = threading.Event()
        self._session_thread: threading.Thread | None = None
        self._server: HttpServer | None = None
        self._closed = False
        self._state_providers: dict[str, Callable[[], Any]] = {}
        self._session_cleanup: list[Callable[[str], None]] = []
        self.router = Router()
        self.router.add("GET", "/health", lambda request: {"ok": True})
        self.router.add("GET", "/capabilities", lambda request: self.capabilities(request.session).as_dict())
        self.router.add("GET", "/state", lambda request: self.state(request.session))
        self.router.add("POST", "/connect", self._connect)
        self.router.add("POST", "/disconnect", self._disconnect, access=Access.SESSION)

    def _capabilities(self, session: Session | None) -> Capabilities:
        return Capabilities(viewport_sources=tuple(self.viewport_manager.sources()), command_scheduling=("immediate",))

    def _state(self, session: Session | None) -> dict[str, Any]:
        return {
            "viewport_sources": self.viewport_manager.sources(),
            **{name: provider() for name, provider in self._state_providers.items()},
        }

    def _attach_session(self, session: Session) -> None:
        pass

    def _release_session(self, session: Session) -> None:
        with session.lock:
            for cleanup in self._session_cleanup:
                try:
                    cleanup(session.session_id)
                except Exception as error:
                    _LOGGER.error(f"Session {session.session_id} resource cleanup failed: {error}")
            for pane in self.viewport_manager.states(owner=session.session_id):
                try:
                    self.viewport_manager.close(pane["id"], owner=session.session_id)
                except Exception as error:
                    _LOGGER.error(f"Session {session.session_id} pane cleanup failed: {error}")

    def start(self) -> ApplicationHost:
        """Start serving; simulation and rendering remain with their existing owners.

        Returns:
            This host.

        Raises:
            RuntimeError: If the host was stopped or is already serving.
        """
        if self._closed:
            raise RuntimeError("A stopped host cannot be restarted")
        if self._server is not None:
            raise RuntimeError("The host is already serving")
        self._session_stop.clear()
        self._server = HttpServer(
            self.router,
            self.sessions,
            host=self._host_address[0],
            port=self._host_address[1],
            client_roots=self._client_roots,
        )
        try:
            self._server.start()
            self._session_thread = threading.Thread(target=self._expire_sessions, name="client-leases", daemon=True)
            self._session_thread.start()
        except BaseException:
            self.stop()
            raise
        return self

    def _stop_serving(self) -> None:
        """Stop request and lease admission before canceling application work or draining callbacks."""
        self._closed = True
        self._session_stop.set()
        try:
            if self._server is not None:
                self._server.stop_accepting()
        finally:
            if self._session_thread is not None:
                self._session_thread.join(timeout=5)
                self._session_thread = None

    def stop(self) -> None:
        """Close this host's sessions and server, leaving borrowed producers running.

        Raises:
            RuntimeError: An owned viewport manager's provider connections did not finish closing.
                Call ``stop`` again before the interpreter exits. While another exception is propagating,
                the failure is logged instead so that exception is preserved.
        """
        try:
            self._stop_serving()
            if self._server is not None:
                self._server.stop()
                self._server = None
        finally:
            # A stuck request is reported by the server, but must not skip the
            # remaining resources. Keep the server reference so stop can be retried.
            for session in self.sessions.all():
                self.sessions.close(session.session_id)
                self._release_session(session)
            if self._owns_manager:
                self.viewport_manager.stop()
                # Workers release provider connections asynchronously. Drain them while the
                # interpreter is alive; a release during finalization aborts the process.
                if not self.viewport_manager.wait_stopped():
                    message = "Viewport provider connections did not finish closing"
                    # Never replace a failure already propagating through this stop or its caller.
                    if sys.exc_info()[1] is not None:
                        _LOGGER.error(message)
                    else:
                        raise RuntimeError(message)

    @property
    def url(self) -> str:
        """Base URL of the HTTP service.

        Raises:
            RuntimeError: If the host is not serving.
        """
        if self._server is None:
            raise RuntimeError("the host is not serving; call start() first")
        return self._server.url

    def add_state(self, name: str, provider: Callable[[], Any]) -> None:
        """Add an entry to ``/state``.

        Args:
            name: Key in the ``/state`` payload.
            provider: Returns the JSON-serializable value.
        """
        self._state_providers[name] = provider

    def add_session_cleanup(self, callback: Callable[[str], None]) -> None:
        """Register cleanup of session-owned presentation resources.

        Args:
            callback: Receives the disconnected session identifier.
        """
        self._session_cleanup.append(callback)

    def capabilities(self, session: Session | None = None) -> Capabilities:
        """Return what this host can do now.

        Args:
            session: Optional client whose presentation metadata is included.

        Returns:
            Currently available host operations and presentation modes.

        Raises:
            ServiceError: If ``session`` has disconnected.
        """
        with session.lock if session else nullcontext():
            if session is not None and not session.active:
                raise ServiceError(HTTPStatus.UNAUTHORIZED, "unknown_session", "Session has disconnected")
            return self._capabilities(session)

    def state(self, session: Session | None = None) -> dict[str, Any]:
        """Return the authoritative run state served by ``/state``.

        Args:
            session: Optional client whose viewport state is included.

        Returns:
            Current presentation and lifecycle state.

        Raises:
            ServiceError: If ``session`` has disconnected.
        """
        with session.lock if session else nullcontext():
            if session is not None and not session.active:
                raise ServiceError(HTTPStatus.UNAUTHORIZED, "unknown_session", "Session has disconnected")
            return self._state(session)

    def _connect(self, request: Request) -> tuple[dict[str, Any], HTTPStatus]:
        body = request.json()
        role = body.get("role", Role.OBSERVER.value)
        needs = body.get("needs") or []
        client_info = body.get("client_info") or {}
        if not isinstance(needs, list) or not all(isinstance(need, str) for need in needs):
            raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_needs", "'needs' must be a list of strings")
        if not isinstance(client_info, dict):
            raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_client_info", "'client_info' must be an object")
        needs = tuple(needs)
        if role == Role.CONSTRUCTOR.value:
            offered = body.get("token")
            if not isinstance(offered, str) or not hmac.compare_digest(offered.encode(), self.token.encode()):
                raise ServiceError(
                    HTTPStatus.FORBIDDEN, "token_required", "the constructor role needs the host's launch token"
                )
        try:
            session = self.sessions.connect(role=role, needs=needs, client_info=client_info)
        except ValueError as error:
            raise ServiceError(
                HTTPStatus.BAD_REQUEST, "unknown_role", f"unknown role {role!r}", valid=[item.value for item in Role]
            ) from error
        except NeedUnavailableError as error:
            raise ServiceError(HTTPStatus.CONFLICT, "need_unavailable", str(error), needs=list(needs)) from error
        try:
            self._attach_session(session)
            session.capabilities = self.capabilities(session)
        except Exception:
            self.sessions.close(session.session_id)
            self._release_session(session)
            raise
        return session.as_dict(), HTTPStatus.CREATED

    def _disconnect(self, request: Request) -> dict[str, bool]:
        if self.sessions.close(request.session.session_id):
            self._release_session(request.session)
        return {"closed": True}

    def _expire_sessions(self) -> None:
        while not self._session_stop.wait(5):
            for session in self.sessions.expire():
                try:
                    self._release_session(session)
                except Exception as error:
                    _LOGGER.error(f"Session {session.session_id} cleanup failed: {error}")
