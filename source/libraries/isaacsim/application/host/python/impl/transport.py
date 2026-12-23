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

"""HTTP transport: a route registry served by a loopback ``ThreadingHTTPServer``.

Two channels, never mixed: reliable JSON (sessions, commands, state, stage reads and edits) and a lossy
``application/x-isaacsim-frames`` image stream. Errors are uniform ``{"code", "message", "details"}`` with a matching HTTP
status. Apps extend the host by adding routes to the :class:`Router`; the transport checks the session and role each
route declares before calling its handler.

Every POST must be ``application/json`` (which forces a browser to preflight it) and, when it carries an ``Origin``,
come from an allowed origin: the Electron client's ``app://renderer``, origins named in
``ISAACSIM_APP_ALLOWED_ORIGINS``, or the page this host serves itself when reached through a loopback name.
"""

from __future__ import annotations

import enum
import errno
import io
import ipaddress
import json
import os
import select
import socket
import sys
import threading
import time
from collections.abc import Callable, Iterable
from dataclasses import dataclass, field
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import parse_qs, urlparse

from isaacsim.application.host.impl.host_launch import require_loopback_address
from isaacsim.application.host.impl.session import Session, SessionRegistry

__all__ = [
    "Access",
    "DEFAULT_ALLOWED_ORIGINS",
    "MAX_BODY_BYTES",
    "NoSuchViewError",
    "HttpServer",
    "RawResponse",
    "ReloadingError",
    "Request",
    "Route",
    "Router",
    "ServiceError",
    "StreamResponse",
    "ViewportInactiveError",
    "is_loopback_host",
]

#: Origins allowed to call the host from a browsing context, before ``ISAACSIM_APP_ALLOWED_ORIGINS`` is added.
DEFAULT_ALLOWED_ORIGINS = frozenset({"app://renderer"})

#: Response headers a cross-origin page may read: the frame identity ``/frame`` sends.
EXPOSED_HEADERS = (
    "X-Frame-capture, X-Frame-frame-id, X-Frame-sim-time-ns, X-Frame-width, X-Frame-height, X-Frame-encoding"
)

#: Seconds a connection may stay idle, or a write may block, before the handler gives up on it.
SOCKET_TIMEOUT_SECONDS = 60.0

#: Maximum time to drain request callbacks after their sockets have been shut down.
REQUEST_SHUTDOWN_SECONDS = 5.0

#: How often the accept loop checks for shutdown. The 0.5 s library default delays every stop by up to that long;
#: 50 ms keeps stops prompt at the cost of 20 idle wakeups per second.
_ACCEPT_POLL_SECONDS = 0.05

#: Largest accepted request body.
MAX_BODY_BYTES = 1 << 20

#: Extensions served from client directories, and their content types. An allowlist: nothing else is served.
CLIENT_CONTENT_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".js": "text/javascript; charset=utf-8",
    ".css": "text/css; charset=utf-8",
}


class ServiceError(Exception):
    """An error with a wire representation.

    Args:
        status: HTTP status.
        code: Stable machine-readable code.
        message: Human-readable message.
        **details: Extra fields for the client.
    """

    def __init__(self, status: HTTPStatus, code: str, message: str, **details: Any) -> None:
        super().__init__(message)
        self.status = status
        self.code = code
        self.message = message
        self.details = details

    def as_dict(self) -> dict[str, Any]:
        """Return the wire form.

        Returns:
            JSON-compatible discovery or response metadata.
        """
        return {"code": self.code, "message": self.message, "details": self.details}


class NoSuchViewError(LookupError):
    """A viewport slot index the host does not have."""


class ViewportInactiveError(RuntimeError):
    """A viewport slot exists but is not active."""


class ReloadingError(RuntimeError):
    """The world is being rebuilt; retry shortly."""


class Access(enum.Enum):
    """What a route requires of its caller."""

    #: No session.
    PUBLIC = "public"
    #: Any session (``?session=``).
    SESSION = "session"
    #: A session whose role may command.
    COMMAND = "command"
    #: A session whose role may author.
    AUTHOR = "author"


@dataclass(frozen=True)
class RawResponse:
    """A non-JSON response body."""

    #: Payload bytes.
    body: bytes
    #: ``Content-Type`` value.
    content_type: str
    #: HTTP status.
    status: HTTPStatus = HTTPStatus.OK
    #: Extra headers.
    headers: dict[str, str] = field(default_factory=dict)


@dataclass(frozen=True)
class StreamResponse:
    """A response written by the handler itself, such as a framed image stream."""

    #: Called with the request once headers may be sent; writes to ``request.wfile``.
    write: Callable[[Request], None]


#: A handler returns a JSON-serializable payload, ``(payload, status)``, a RawResponse or a StreamResponse.
Handler = Callable[["Request"], Any]


@dataclass(frozen=True)
class Route:
    """One registered route."""

    #: ``GET`` or ``POST``.
    method: str
    #: Exact path, or a prefix when ``prefix`` is set.
    path: str
    #: Called with the request.
    handler: Handler
    #: What the caller needs.
    access: Access = Access.PUBLIC
    #: Match every path starting with ``path``.
    prefix: bool = False


class Router:
    """Routes by method and path. Exact routes win over prefix routes; the longest prefix wins."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._exact: dict[tuple[str, str], Route] = {}
        self._prefixes: list[Route] = []

    def add(
        self, method: str, path: str, handler: Handler, *, access: Access = Access.PUBLIC, prefix: bool = False
    ) -> Route:
        """Register a route.

        Args:
            method: HTTP method.
            path: Path starting with ``/``.
            handler: Called with the :class:`Request`.
            access: What the caller needs.
            prefix: Match every path starting with ``path``.

        Returns:
            The route.

        Raises:
            ValueError: The path is malformed or already registered.
        """
        if not path.startswith("/"):
            raise ValueError(f"route path must start with '/': {path!r}")
        route = Route(method.upper(), path, handler, access, prefix)
        with self._lock:
            if prefix:
                if any(item.method == route.method and item.path == path for item in self._prefixes):
                    raise ValueError(f"route {route.method} {path}* is already registered")
                self._prefixes.append(route)
                self._prefixes.sort(key=lambda item: len(item.path), reverse=True)
            else:
                key = (route.method, path)
                if key in self._exact:
                    raise ValueError(f"route {route.method} {path} is already registered")
                self._exact[key] = route
        return route

    def resolve(self, method: str, path: str) -> Route | None:
        """Return the route for a request, or None.

        Args:
            method: HTTP method.
            path: Absolute prim or resource path.

        Returns:
            The matching route, or None when no route accepts the request.
        """
        with self._lock:
            route = self._exact.get((method, path))
            if route is not None:
                return route
            return next((item for item in self._prefixes if item.method == method and path.startswith(item.path)), None)

    def routes(self) -> list[Route]:
        """Return every route, exact first.

        Returns:
            Registered routes, with exact routes before prefix routes.
        """
        with self._lock:
            return [*self._exact.values(), *self._prefixes]


def is_loopback_host(host_header: str) -> bool:
    """Check whether a ``Host`` header names the loopback interface by a name no DNS can repoint.

    Args:
        host_header: Host with or without a port; IPv6 in brackets.

    Returns:
        Whether it is a loopback literal or ``localhost``.
    """
    name = host_header
    if not name.endswith("]"):
        name = name.rsplit(":", 1)[0] if ":" in name else name
    name = name.strip("[]")
    try:
        return ipaddress.ip_address(name).is_loopback
    except ValueError:
        return name.lower() == "localhost"


class Request:
    """One request, as a route handler sees it.

    Args:
        handler: HTTP request handler owning the connection.
        method: HTTP method.
        path: Absolute prim or resource path.
        query: Parsed query parameters, retaining repeated values.
    """

    def __init__(self, handler: _Handler, method: str, path: str, query: dict[str, list[str]]) -> None:
        self._handler = handler
        self.method = method
        self.path = path
        self.query = query
        self.session: Session | None = None
        self._raw_body: bytes | None = None
        self._body: Any = None
        self.streaming = False

    @property
    def headers(self) -> Any:
        """Request headers."""
        return self._handler.headers

    @property
    def wfile(self) -> Any:
        """Writable socket file, for a :class:`~isaacsim.application.host.StreamResponse`."""
        return self._handler.wfile

    @property
    def body_read(self) -> bool:
        """Whether the request body was consumed from the connection."""
        return self._raw_body is not None

    def send_headers(self, status: HTTPStatus, headers: dict[str, str]) -> None:
        """Start a streamed response: send the status line and headers. For a :class:`~isaacsim.application.host.StreamResponse` only.

        The connection closes when the response ends, since a stream has no length.

        Args:
            status: HTTP response status.
            headers: HTTP response headers.
        """
        self._handler.close_connection = True
        self.streaming = True
        self._handler.send_response(status)
        for name, value in headers.items():
            self._handler.send_header(name, value)
        self._handler.send_header("Connection", "close")
        self._handler.end_headers()

    def read_body(self) -> bytes:
        """Consume the request body from the connection, once.

        Returns:
            The raw body.

        Raises:
            ServiceError: ``Content-Length`` is malformed or larger than ``MAX_BODY_BYTES``.
        """
        if self._raw_body is None:
            raw_length = self.headers.get("Content-Length") or "0"
            try:
                length = int(raw_length)
            except ValueError as error:
                raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_length", "malformed Content-Length") from error
            if length < 0:
                raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_length", "malformed Content-Length")
            if length > MAX_BODY_BYTES:
                raise ServiceError(HTTPStatus.REQUEST_ENTITY_TOO_LARGE, "body_too_large", "request body is too large")
            self._raw_body = self._handler.rfile.read(length) if length else b""
        return self._raw_body

    def param(self, name: str, default: str | None = None) -> str | None:
        """Return the first value of a query parameter.

        Args:
            name: Query parameter name.
            default: Value returned when the query parameter is absent.

        Returns:
            First parameter value, or the supplied default when absent.
        """
        values = self.query.get(name)
        return values[0] if values else default

    def params(self, name: str) -> list[str]:
        """Return every value of a repeated query parameter.

        Args:
            name: Query parameter name.

        Returns:
            All values for the parameter, or an empty list when absent.
        """
        return list(self.query.get(name, []))

    def flag(self, name: str) -> bool:
        """Return whether a query flag is set to anything but ``0``, ``false``, ``no`` or empty.

        Args:
            name: Query parameter name.

        Returns:
            Whether the parameter has a truthy query value.
        """
        return (self.param(name) or "0").strip().lower() not in ("0", "", "false", "no")

    def view(self) -> int:
        """Return the ``?view=`` index; 0 when absent.

        Raises:
            ServiceError: Not a non-negative integer.

        Returns:
            Requested viewport slot index.
        """
        raw = self.param("view", "0")
        try:
            index = int(raw)
        except (TypeError, ValueError) as error:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_view", f"view must be an integer, got {raw!r}") from error
        if index < 0:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_view", f"view must be non-negative, got {index}")
        return index

    def json(self) -> dict[str, Any]:
        """Return the JSON object body; an empty body is ``{}``.

        Raises:
            ServiceError: The body is not a JSON object.

        Returns:
            Parsed JSON object, or an empty mapping for an empty body.
        """
        if self._body is None:
            raw = self.read_body()
            try:
                self._body = json.loads(raw) if raw else {}
            except (json.JSONDecodeError, UnicodeDecodeError) as error:
                raise ServiceError(
                    HTTPStatus.BAD_REQUEST, "malformed_json", "request body is not valid JSON", reason=str(error)
                ) from error
        if not isinstance(self._body, dict):
            raise ServiceError(HTTPStatus.BAD_REQUEST, "malformed_json", "request body must be a JSON object")
        return self._body


class _CancellableReader(io.RawIOBase):
    """Read a request socket while allowing the server to wake Windows readiness waits."""

    def __init__(self, connection: socket.socket, wake: socket.socket, cancelled: threading.Event) -> None:
        self._connection = connection
        self._wake = wake
        self._cancelled = cancelled

    def readable(self) -> bool:
        """Allow buffered request parsing to read from this stream."""
        return True

    def readinto(self, buffer: bytearray) -> int:
        """Read available bytes, or return EOF when request draining cancels the reader.

        Args:
            buffer: Destination for the received bytes.

        Returns:
            Number of bytes read, or 0 at EOF or after cancellation.

        Raises:
            TimeoutError: If no bytes arrive within the connection timeout.
        """
        if self._cancelled.is_set():
            return 0
        ready, _, _ = select.select([self._connection, self._wake], [], [], self._connection.gettimeout())
        # Leave the wake byte unread: one cancellation must release every worker.
        if self._wake in ready:
            return 0
        if not ready:
            raise TimeoutError("timed out")
        # This handler is the only reader, so Winsock guarantees recv will not
        # block after select reports the connection readable.
        return self._connection.recv_into(buffer)


class _Handler(BaseHTTPRequestHandler):
    """Dispatches one request; ``server_state`` is injected by :class:`HttpServer`."""

    server_state: HttpServer
    protocol_version = "HTTP/1.1"
    disable_nagle_algorithm = True
    timeout = SOCKET_TIMEOUT_SECONDS

    def setup(self) -> None:
        """Keep normal socket buffering, with cancellable reads on Windows."""
        super().setup()
        if self.server._read_cancellation is not None:
            self.rfile.close()
            self.rfile = io.BufferedReader(
                _CancellableReader(self.connection, self.server._read_cancellation[0], self.server._reads_cancelled)
            )

    def handle(self) -> None:
        """Close quietly when a client disconnects while sending or awaiting a request."""
        try:
            super().handle()
        except ConnectionError:
            # Request parsing and keep-alive reads happen outside _dispatch.
            self.close_connection = True

    def log_message(self, format: str, *args: Any) -> None:  # noqa: A002 - signature of the base class
        """Silence per-request logging.

        Args:
            format: Request log format string.
            *args: Positional arguments forwarded to the test double.
        """

    def end_headers(self) -> None:
        """Attach CORS headers to every allowed cross-origin response."""
        if self.server_state._stopping.is_set():
            self.send_header("Connection", "close")
            self.close_connection = True
        origin = self.headers.get("Origin")
        if origin and self._origin_allowed(origin):
            self.send_header("Access-Control-Allow-Origin", origin)
            self.send_header("Vary", "Origin")
            self.send_header("Access-Control-Expose-Headers", EXPOSED_HEADERS)
        super().end_headers()

    def do_OPTIONS(self) -> None:  # noqa: N802 - name required by the base class
        """Answer the preflight a JSON POST triggers."""
        origin = self.headers.get("Origin")
        if not origin or not self._origin_allowed(origin):
            self.send_response(HTTPStatus.FORBIDDEN)
            self.send_header("Content-Length", "0")
            self.end_headers()
            return
        self.send_response(HTTPStatus.NO_CONTENT)
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.send_header("Access-Control-Max-Age", "600")
        self.send_header("Content-Length", "0")
        self.end_headers()

    def do_GET(self) -> None:  # noqa: N802 - name required by the base class
        """Dispatch a GET."""
        self._dispatch("GET")

    def do_POST(self) -> None:  # noqa: N802 - name required by the base class
        """Dispatch a POST."""
        self._dispatch("POST")

    def _origin_allowed(self, origin: str) -> bool:
        """Whether ``origin`` may call this host: the allowlist, or this host's own page reached via loopback.

        Args:
            origin: Origin supplied by the requesting browser.

        Returns:
            Whether the origin is authorized to access this host.
        """
        if origin in self.server_state.allowed_origins:
            return True
        host = self.headers.get("Host")
        return bool(host) and is_loopback_host(host) and origin == f"http://{host}"

    def _check_host(self) -> None:
        """Refuse a request whose ``Host`` a rebound DNS name could have produced.

        A page served from ``evil.example`` and rebound to 127.0.0.1 is same-origin with this host and sends no
        ``Origin`` on a GET, so the name it used is the only thing that gives it away.

        Raises:
            ServiceError: With status 403 if the ``Host`` header is neither a loopback name nor an allowed host.
        """
        host = self.headers.get("Host")
        if host and not is_loopback_host(host) and host not in self.server_state.allowed_hosts:
            raise ServiceError(HTTPStatus.FORBIDDEN, "forbidden_host", "this host answers loopback names only")

    def _guard_post(self) -> None:
        origin = self.headers.get("Origin")
        if origin is not None and not self._origin_allowed(origin):
            raise ServiceError(HTTPStatus.FORBIDDEN, "forbidden_origin", f"origin {origin} may not call this host")
        media_type = (self.headers.get("Content-Type") or "").split(";")[0].strip().lower()
        if media_type != "application/json":
            raise ServiceError(
                HTTPStatus.UNSUPPORTED_MEDIA_TYPE,
                "unsupported_media_type",
                "POST requires Content-Type: application/json",
            )

    def _authorize(self, request: Request, access: Access) -> None:
        session_id = request.param("session")
        if access is Access.PUBLIC and not session_id:
            return
        if not session_id:
            raise ServiceError(HTTPStatus.UNAUTHORIZED, "no_session", "this route requires ?session=<id>")
        try:
            session = self.server_state.sessions.get(session_id)
        except KeyError as error:
            raise ServiceError(
                HTTPStatus.UNAUTHORIZED, "unknown_session", "no such session", session=session_id
            ) from error
        try:
            if access is Access.COMMAND:
                session.require_command_rights()
            elif access is Access.AUTHOR:
                session.require_authoring_rights()
        except PermissionError as error:
            raise ServiceError(HTTPStatus.FORBIDDEN, "role_forbidden", str(error), role=session.role.value) from error
        request.session = session

    def _dispatch(self, method: str) -> None:
        parsed = urlparse(self.path)
        request = Request(self, method, parsed.path, parse_qs(parsed.query, keep_blank_values=True))
        try:
            if self.server_state._stopping.is_set():
                raise ServiceError(HTTPStatus.SERVICE_UNAVAILABLE, "stopping", "The host is stopping")
            # Drain a bounded POST body before rejecting headers: closing with unread incoming bytes can reset
            # the connection on Windows before the client receives the error response.
            if method == "POST":
                request.read_body()
            self._check_host()
            if method == "POST":
                self._guard_post()
                if self.server_state._stopping.is_set():
                    raise ServiceError(HTTPStatus.SERVICE_UNAVAILABLE, "stopping", "The host is stopping")
            route = self.server_state.router.resolve(method, parsed.path)
            if route is None:
                if method == "GET" and self.server_state.client_roots:
                    self._send_client_file(parsed.path)
                    return
                raise ServiceError(HTTPStatus.NOT_FOUND, "unknown_route", f"no route for {parsed.path}")
            self._authorize(request, route.access)
            self._send(route.handler(request), request)
        except (ConnectionError, TimeoutError):
            self.close_connection = True
            return
        except Exception as error:  # noqa: BLE001 - every failure becomes a uniform error payload
            if request.streaming:
                # The status line is already out; a second response would corrupt the stream.
                self.close_connection = True
                return
            mapped = self.server_state.map_error(error)
            try:
                # An unread body would be parsed as the next request on a kept-alive connection.
                self._send_json(mapped.as_dict(), mapped.status, close=method == "POST" and not request.body_read)
            except ConnectionError:
                return

    def _send(self, result: Any, request: Request) -> None:
        if isinstance(result, StreamResponse):
            result.write(request)
            return
        if isinstance(result, RawResponse):
            self.send_response(result.status)
            self.send_header("Content-Type", result.content_type)
            self.send_header("Content-Length", str(len(result.body)))
            for name, value in result.headers.items():
                self.send_header(name, value)
            self.end_headers()
            self.wfile.write(result.body)
            return
        if isinstance(result, tuple):
            payload, status = result
            self._send_json(payload, status)
            return
        self._send_json(result, HTTPStatus.OK)

    def _send_json(self, payload: Any, status: HTTPStatus, *, close: bool = False) -> None:
        body = json.dumps(payload, allow_nan=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        if close:
            self.close_connection = True
            self.send_header("Connection", "close")
        self.end_headers()
        self.wfile.write(body)

    def _send_client_file(self, path: str) -> None:
        """Serve a client file, refusing anything that resolves outside its directory.

        Args:
            path: Absolute prim or resource path.

        Raises:
            ServiceError: With status 403 if the path escapes its client directory, or 404 if no client file
                matches it.
        """
        for prefix, root in self.server_state.client_roots:
            if not (path == prefix.rstrip("/") or path.startswith(prefix)):
                continue
            relative = path[len(prefix) :].lstrip("/") or "index.html"
            try:
                candidate = (root / relative).resolve()
                if candidate.is_dir():
                    candidate = (candidate / "index.html").resolve()
                if candidate != root and root not in candidate.parents:
                    raise ServiceError(HTTPStatus.FORBIDDEN, "outside_client", "path escapes the client directory")
                content_type = CLIENT_CONTENT_TYPES.get(candidate.suffix.lower())
                if content_type is None or not candidate.is_file():
                    raise ServiceError(HTTPStatus.NOT_FOUND, "unknown_route", f"no route for {path}")
                body = candidate.read_bytes()
            except (OSError, ValueError) as error:
                # Never echo a filesystem error: it would reveal install paths to an unauthenticated caller.
                raise ServiceError(HTTPStatus.NOT_FOUND, "unknown_route", f"no route for {path}") from error
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Frame-Options", "DENY")
            self.send_header("Content-Security-Policy", "frame-ancestors 'none'")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            self.wfile.write(body)
            return
        raise ServiceError(HTTPStatus.NOT_FOUND, "unknown_route", f"no route for {path}")


#: Maps an exception raised by a handler to a wire error, or returns None to try the next mapper.
ErrorMapper = Callable[[Exception], ServiceError | None]


def _default_error(error: Exception) -> ServiceError:
    if isinstance(error, ReloadingError):
        return ServiceError(HTTPStatus.SERVICE_UNAVAILABLE, "reloading", str(error))
    if isinstance(error, ViewportInactiveError):
        return ServiceError(HTTPStatus.CONFLICT, "viewport_inactive", str(error))
    if isinstance(error, NoSuchViewError):
        return ServiceError(HTTPStatus.NOT_FOUND, "no_view", str(error))
    return ServiceError(HTTPStatus.INTERNAL_SERVER_ERROR, "internal", f"{type(error).__name__}: {error}")


#: Windows Sockets code for a bind refused by an exclusive holder or a system-reserved port range.
_WSAEACCES = 10013


class _RequestServer(ThreadingHTTPServer):
    """Retain accepted workers until they finish, including idle HTTP keep-alive connections."""

    #: Lets a port in TIME_WAIT be reused on POSIX; on Windows the option would let a second server bind a busy port.
    allow_reuse_address = sys.platform != "win32"

    def __init__(self, address: tuple[str, int], handler: type[BaseHTTPRequestHandler]) -> None:
        self._request_lock = threading.Lock()
        self._requests: dict[threading.Thread, socket.socket] = {}
        self._reads_cancelled = threading.Event()
        self._read_cancellation: tuple[socket.socket, socket.socket] | None = None
        super().__init__(address, handler)
        if sys.platform == "win32":
            try:
                self._read_cancellation = socket.socketpair()
            except BaseException:
                self.server_close()
                raise

    def server_bind(self) -> None:
        """Bind, first refusing on Windows a fixed port that another socket holds on any interface.

        Windows lets a specific address share a port held on the wildcard address, so a loopback server could
        silently shadow another listener. A trial wildcard bind detects any listener on the port; unlike an
        exclusive bind, it does not hold the port while closed connections linger in TIME_WAIT.
        """
        port = self.server_address[1]
        if sys.platform == "win32" and port:
            # Another process could bind the port between this probe and the real bind; the window is brief.
            with socket.socket(self.address_family, self.socket_type) as probe:
                probe.bind(("0.0.0.0", port))
        super().server_bind()

    def process_request(self, request: socket.socket, client_address: tuple[str, int]) -> None:
        """Register a worker before starting it so shutdown cannot miss an accepted request."""
        worker = threading.Thread(
            target=self.process_request_thread, args=(request, client_address), name="app-http-request", daemon=True
        )
        with self._request_lock:
            self._requests = {thread: connection for thread, connection in self._requests.items() if thread.is_alive()}
            self._requests[worker] = request
            try:
                worker.start()
            except BaseException:
                del self._requests[worker]
                raise

    def drain_requests(self) -> None:
        """Wake socket waits and join callbacks, retaining unfinished workers for a later retry.

        Raises:
            RuntimeError: If any request worker other than the caller does not stop in time.
        """
        caller = threading.current_thread()
        with self._request_lock:
            if self._read_cancellation is not None and not self._reads_cancelled.is_set():
                self._reads_cancelled.set()
                self._read_cancellation[1].send(b"\0")
            requests = tuple(
                (worker, connection) for worker, connection in self._requests.items() if worker is not caller
            )
        for _, connection in requests:
            try:
                connection.shutdown(socket.SHUT_RDWR)
            except OSError:
                # The worker may already have closed its socket.
                pass
        deadline = time.monotonic() + REQUEST_SHUTDOWN_SECONDS
        for worker, _ in requests:
            worker.join(max(0.0, deadline - time.monotonic()))
        with self._request_lock:
            self._requests = {thread: connection for thread, connection in self._requests.items() if thread.is_alive()}
            remaining = sum(worker is not caller for worker in self._requests)
            if remaining:
                raise RuntimeError(f"{remaining} HTTP request worker(s) did not stop")
            if self._read_cancellation is not None:
                for wake in self._read_cancellation:
                    wake.close()


class HttpServer:
    """Serves a :class:`Router` on its own thread.

    Args:
        router: Routes to serve.
        sessions: Session registry the access checks consult.
        host: IPv4 loopback address or ``localhost`` to bind.
        port: Port to bind; 0 picks a free one.
        client_roots: ``(url_prefix, directory)`` pairs served for GETs no route matches, longest prefix first.
        allowed_origins: Browser origins allowed besides this host's own page; defaults to
            :data:`DEFAULT_ALLOWED_ORIGINS` plus ``ISAACSIM_APP_ALLOWED_ORIGINS``.
        allowed_hosts: ``Host`` values accepted besides loopback names, such as for a proxy.
        error_mappers: Map app exceptions to wire errors before the defaults apply.

    Raises:
        ValueError: ``host`` is not an IPv4 loopback address or ``localhost``.
        OSError: The port is already in use (``errno.EADDRINUSE`` on every platform) or cannot be bound.
    """

    def __init__(
        self,
        router: Router,
        sessions: SessionRegistry,
        *,
        host: str = "127.0.0.1",
        port: int = 0,
        client_roots: Iterable[tuple[str, Path]] = (),
        allowed_origins: Iterable[str] | None = None,
        allowed_hosts: Iterable[str] = (),
        error_mappers: Iterable[ErrorMapper] = (),
    ) -> None:
        self.router = router
        self.sessions = sessions
        self.client_roots = sorted(
            ((prefix, Path(root).resolve()) for prefix, root in client_roots), key=lambda item: -len(item[0])
        )
        if allowed_origins is None:
            extra = os.environ.get("ISAACSIM_APP_ALLOWED_ORIGINS") or ""
            allowed_origins = DEFAULT_ALLOWED_ORIGINS | {item.strip() for item in extra.split(",") if item.strip()}
        self.allowed_origins = frozenset(allowed_origins)
        self.allowed_hosts = frozenset(allowed_hosts)
        self._error_mappers = list(error_mappers)
        require_loopback_address(host)
        handler = type("_BoundHandler", (_Handler,), {"server_state": self})
        try:
            self._server = _RequestServer((host, port), handler)
        except OSError as error:
            # Windows reports WSAEADDRINUSE, or WSAEACCES for a port held exclusively or reserved by the system.
            # Python maps WSAEACCES to errno EACCES, so match its Windows code; on POSIX, EACCES means a privileged
            # port. Report one portable errno so callers can explain an unavailable port.
            if error.errno in {errno.EADDRINUSE, getattr(errno, "WSAEADDRINUSE", errno.EADDRINUSE)}:
                raise OSError(errno.EADDRINUSE, f"Port {port} on {host} is already in use") from error
            if getattr(error, "winerror", None) == _WSAEACCES:
                raise OSError(errno.EADDRINUSE, f"Port {port} on {host} is in use or reserved") from error
            raise
        self._thread: threading.Thread | None = None
        self._stopping = threading.Event()

    @property
    def port(self) -> int:
        """Bound port."""
        return int(self._server.server_address[1])

    @property
    def url(self) -> str:
        """Base URL of the server."""
        host, port = self._server.server_address[:2]
        return f"http://{host}:{port}"

    def map_error(self, error: Exception) -> ServiceError:
        """Return the wire error for an exception raised by a handler.

        Args:
            error: Raised exception, or None on normal exit.

        Returns:
            The corresponding HTTP service error.
        """
        if isinstance(error, ServiceError):
            return error
        for mapper in self._error_mappers:
            mapped = mapper(error)
            if mapped is not None:
                return mapped
        return _default_error(error)

    def start(self) -> HttpServer:
        """Serve on a daemon thread.

        Returns:
            This running server.
        """
        self._thread = threading.Thread(
            target=self._server.serve_forever,
            kwargs={"poll_interval": _ACCEPT_POLL_SECONDS},
            name="app-http",
            daemon=True,
        )
        self._thread.start()
        return self

    def stop_accepting(self) -> None:
        """Close the listener and reject new requests on existing connections without draining callbacks."""
        self._stopping.set()
        if self._thread is not None:
            self._server.shutdown()
            self._thread.join(timeout=5.0)
            self._thread = None
        self._server.server_close()

    def stop(self) -> None:
        """Stop serving, close connections, and drain request callbacks.

        Owners can first call :meth:`stop_accepting`, then cancel callbacks waiting on application work,
        such as frame streams, before draining them here. Safe to call without :meth:`start` and repeatedly,
        including after a drain timeout. A calling request worker is allowed to finish its response.

        Raises:
            RuntimeError: Request callbacks did not finish within the shutdown deadline.
        """
        self.stop_accepting()
        self._server.drain_requests()
