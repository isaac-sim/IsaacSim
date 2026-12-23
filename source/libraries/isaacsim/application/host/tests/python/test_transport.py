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

"""HTTP transport: routing, uniform errors, the POST guard, sessions and roles, and client file serving."""

from __future__ import annotations

import http.client
import json
import os
import socket
import struct
import threading
import time
from collections.abc import Iterator
from http import HTTPStatus
from pathlib import Path
from types import SimpleNamespace
from typing import Any
from unittest.mock import Mock

import pytest
from isaacsim.application.host.impl import transport
from isaacsim.application.host.impl.session import Capabilities, SessionRegistry
from isaacsim.application.host.impl.transport import (
    MAX_BODY_BYTES,
    Access,
    HttpServer,
    NoSuchViewError,
    RawResponse,
    ReloadingError,
    Request,
    Router,
    ServiceError,
    StreamResponse,
    ViewportInactiveError,
    is_loopback_host,
)


class TeapotError(Exception):
    """An app exception with a custom mapping."""


@pytest.fixture(params=[False, True], ids=["platform-reader", "windows-reader"])
def socket_reader(request: pytest.FixtureRequest, monkeypatch: pytest.MonkeyPatch) -> None:
    """Exercise shutdown using both the platform reader and explicit Windows read cancellation."""
    if request.param:
        monkeypatch.setattr(transport, "sys", SimpleNamespace(platform="win32"))


def _stream(request: Request) -> None:
    request.send_headers(HTTPStatus.OK, {"Content-Type": "text/plain", "Content-Length": "6"})
    request.wfile.write(b"stream")


@pytest.fixture
def client_root(tmp_path: Path) -> Path:
    """Provide client root behavior for the test.

    Args:
        tmp_path: Temporary directory for this test.

    Returns:
        Value supplied by the test fixture.
    """
    shell = tmp_path / "shell"
    (shell / "panes").mkdir(parents=True)
    (shell / "index.html").write_text("<html>shell</html>")
    (shell / "app.js").write_text("export {};")
    (shell / "image.png").write_bytes(b"png")
    (shell / "panes" / "index.html").write_text("<html>panes</html>")
    app = tmp_path / "app"
    app.mkdir()
    (app / "index.js").write_text("// app")
    (tmp_path / "secret.js").write_text("// outside")
    return tmp_path


@pytest.fixture
def server(client_root: Path) -> Iterator[HttpServer]:
    """Provide server behavior for the test.

    Args:
        client_root: Test input for client root.

    Yields:
        The initialized test resource, released after the test.
    """
    sessions = SessionRegistry(lambda: Capabilities(verbs=("play",)))
    router = Router()
    router.add("GET", "/echo", lambda request: {"view": request.view(), "values": request.params("v")})
    router.add("POST", "/echo", lambda request: request.json())
    router.add("POST", "/created", lambda request: ({"made": True}, HTTPStatus.CREATED))
    router.add("POST", "/ignores-body", lambda request: {"ok": True})
    router.add("GET", "/flag", lambda request: {"set": request.flag("x")})
    router.add("GET", "/raw", lambda request: RawResponse(b"bytes", "image/png", headers={"X-Frame-id": "3"}))
    router.add("GET", "/stream", lambda request: StreamResponse(_stream))
    router.add("GET", "/session", lambda request: {"role": request.session.role.value}, access=Access.SESSION)
    router.add("POST", "/command", lambda request: {"ok": True}, access=Access.COMMAND)
    router.add("POST", "/author", lambda request: {"ok": True}, access=Access.AUTHOR)
    router.add("GET", "/content/", lambda request: {"rest": request.path}, prefix=True)
    for path, error in (
        ("/no-view", NoSuchViewError("no view 9")),
        ("/index-error", IndexError("list index out of range")),
        ("/reloading", ReloadingError("loading")),
        ("/inactive", ViewportInactiveError("view 1 is inactive")),
        ("/broken", RuntimeError("boom")),
        ("/teapot", TeapotError("short and stout")),
    ):
        router.add("GET", path, lambda request, error=error: (_ for _ in ()).throw(error))

    def teapot(error: Exception) -> ServiceError | None:
        """Provide teapot for the test.

        Args:
            error: Test fixture or input value.

        Returns:
            Value supplied by the test helper.
        """
        if isinstance(error, TeapotError):
            return ServiceError(HTTPStatus.IM_A_TEAPOT, "teapot", str(error))
        return None

    instance = HttpServer(
        router,
        sessions,
        client_roots=[("/app/", client_root / "app"), ("/", client_root / "shell")],
        allowed_origins={"app://renderer"},
        error_mappers=[teapot],
    ).start()
    instance.test_sessions = sessions
    yield instance
    instance.stop()


def call(
    server: HttpServer, method: str, path: str, body: Any = None, headers: dict[str, str] | None = None
) -> tuple[int, dict[str, str], bytes]:
    """Provide call behavior for the test.

    Args:
        server: Test input for server.
        method: HTTP method.
        path: Absolute prim or resource path.
        body: Test input for body.
        headers: HTTP response headers.

    Returns:
        Value supplied by the test fixture.
    """
    connection = http.client.HTTPConnection("127.0.0.1", server.port, timeout=10)
    try:
        payload = None if body is None else (body if isinstance(body, bytes) else json.dumps(body).encode())
        all_headers = {"Content-Type": "application/json"} if method == "POST" else {}
        all_headers.update(headers or {})
        connection.request(method, path, body=payload, headers=all_headers)
        response = connection.getresponse()
        return response.status, dict(response.getheaders()), response.read()
    finally:
        connection.close()


def error_code(raw: bytes) -> str:
    """Provide error code behavior for the test.

    Args:
        raw: Test input for raw.

    Returns:
        Value supplied by the test fixture.
    """
    payload = json.loads(raw)
    assert set(payload) == {"code", "message", "details"}
    return payload["code"]


def test_routes_answer_json_and_parse_queries(server: HttpServer) -> None:
    """Verify routes answer json and parse queries.

    Args:
        server: Test input for server.
    """
    status, headers, body = call(server, "GET", "/echo?view=2&v=a&v=b")
    assert status == 200 and headers["Content-Type"] == "application/json"
    assert json.loads(body) == {"view": 2, "values": ["a", "b"]}
    assert json.loads(call(server, "POST", "/echo", {"x": 1})[2]) == {"x": 1}
    assert call(server, "POST", "/created", {})[0] == HTTPStatus.CREATED


@pytest.mark.parametrize("keep_alive", [False, True])
def test_client_reset_closes_connection_without_server_error(
    server: HttpServer, monkeypatch: pytest.MonkeyPatch, keep_alive: bool
) -> None:
    """Handle peer resets before the first request and between keep-alive requests.

    Args:
        server: Running HTTP server.
        monkeypatch: Fixture for observing server error handling and connection cleanup.
        keep_alive: Whether to complete a request before resetting the connection.
    """
    closed = threading.Event()
    handle_error = Mock()
    shutdown_request = server._server.shutdown_request

    def observe_shutdown(request: socket.socket) -> None:
        try:
            shutdown_request(request)
        finally:
            closed.set()

    monkeypatch.setattr(server._server, "handle_error", handle_error)
    monkeypatch.setattr(server._server, "shutdown_request", observe_shutdown)
    connection = http.client.HTTPConnection("127.0.0.1", server.port, timeout=10)
    try:
        connection.connect()
        if keep_alive:
            connection.request("GET", "/echo")
            response = connection.getresponse()
            assert response.status == HTTPStatus.OK
            response.read()
        # Abort the TCP connection with RST, as a terminated client can do.
        connection.sock.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0))
    finally:
        connection.close()

    assert closed.wait(timeout=5), "Server did not close the reset connection"
    handle_error.assert_not_called()
    assert call(server, "GET", "/echo")[0] == HTTPStatus.OK


def test_raw_and_streamed_responses_pass_through(server: HttpServer) -> None:
    """Verify raw and streamed responses pass through.

    Args:
        server: Test input for server.
    """
    status, headers, body = call(server, "GET", "/raw")
    assert (status, headers["Content-Type"], headers["X-Frame-id"], body) == (200, "image/png", "3", b"bytes")
    assert call(server, "GET", "/stream")[2] == b"stream"


def test_prefix_routes_match_longer_paths(server: HttpServer) -> None:
    """Verify prefix routes match longer paths.

    Args:
        server: Test input for server.
    """
    assert json.loads(call(server, "GET", "/content/a/b")[2]) == {"rest": "/content/a/b"}


def test_unknown_routes_and_bad_queries_are_uniform_errors(server: HttpServer) -> None:
    """Verify unknown routes and bad queries are uniform errors.

    Args:
        server: Test input for server.
    """
    status, _, body = call(server, "POST", "/missing", {})
    assert status == 404 and error_code(body) == "unknown_route"
    status, _, body = call(server, "GET", "/echo?view=x")
    assert status == 400 and error_code(body) == "bad_view"
    status, _, body = call(server, "GET", "/echo?view=-1")
    assert status == 400 and error_code(body) == "bad_view"


def test_malformed_and_non_object_bodies_are_refused(server: HttpServer) -> None:
    """Verify malformed and non object bodies are refused.

    Args:
        server: Test input for server.
    """
    status, _, body = call(server, "POST", "/echo", b"{not json")
    assert status == 400 and error_code(body) == "malformed_json"
    status, _, body = call(server, "POST", "/echo", [1, 2])
    assert status == 400 and error_code(body) == "malformed_json"


@pytest.mark.parametrize(
    ("path", "status", "code"),
    [
        ("/no-view", 404, "no_view"),
        ("/index-error", 500, "internal"),
        ("/reloading", 503, "reloading"),
        ("/inactive", 409, "viewport_inactive"),
        ("/broken", 500, "internal"),
        ("/teapot", 418, "teapot"),
    ],
)
def test_handler_exceptions_map_to_codes(server: HttpServer, path: str, status: int, code: str) -> None:
    """Verify handler exceptions map to codes.

    Args:
        server: Test input for server.
        path: Absolute prim or resource path.
        status: HTTP response status.
        code: Test input for code.
    """
    answer, _, body = call(server, "GET", path)
    assert answer == status and error_code(body) == code


@pytest.mark.parametrize("media", ["text/plain", "application/x-www-form-urlencoded", "multipart/form-data", ""])
def test_a_post_that_a_page_could_send_without_preflight_is_refused(server: HttpServer, media: str) -> None:
    """Verify a post that a page could send without preflight is refused.

    Args:
        server: Test input for server.
        media: Test input for media.
    """
    status, _, body = call(server, "POST", "/echo", {}, headers={"Content-Type": media})
    assert status == 415 and error_code(body) == "unsupported_media_type"


def test_content_type_parameters_and_case_do_not_matter(server: HttpServer) -> None:
    """Verify content type parameters and case do not matter.

    Args:
        server: Test input for server.
    """
    assert call(server, "POST", "/echo", {}, headers={"Content-Type": "Application/JSON; charset=utf-8"})[0] == 200


def test_origins(server: HttpServer) -> None:
    """Verify origins.

    Args:
        server: Test input for server.
    """
    host = f"127.0.0.1:{server.port}"
    allowed = {
        "app://renderer": host,
        f"http://{host}": host,
        f"http://localhost:{server.port}": f"localhost:{server.port}",
    }
    for origin, host_header in allowed.items():
        status, headers, _ = call(server, "POST", "/echo", {}, headers={"Origin": origin, "Host": host_header})
        assert status == 200, origin
        assert headers["Access-Control-Allow-Origin"] == origin
    refused = {
        "http://evil.example": host,
        f"http://127.0.0.1:{server.port + 1}": host,
        f"https://{host}": host,
    }
    for origin, host_header in refused.items():
        status, headers, body = call(server, "POST", "/echo", {}, headers={"Origin": origin, "Host": host_header})
        assert status == 403 and error_code(body) == "forbidden_origin", origin
        assert "Access-Control-Allow-Origin" not in headers


def test_a_dns_rebound_page_cannot_read_or_write(server: HttpServer) -> None:
    # Same-origin by name, so a browser sends no Origin on a GET; only the Host gives it away.
    """Verify a dns rebound page cannot read or write.

    Args:
        server: Test input for server.
    """
    host = f"evil.example:{server.port}"
    status, _, body = call(server, "GET", "/echo", headers={"Host": host})
    assert status == 403 and error_code(body) == "forbidden_host"
    status, _, body = call(server, "POST", "/echo", {}, headers={"Host": host, "Origin": f"http://{host}"})
    assert status == 403 and error_code(body) == "forbidden_host"


@pytest.mark.parametrize("body", [b"{}", b'{"padding":"' + b"x" * 65536 + b'"}'], ids=["small", "large"])
def test_forbidden_hosts_return_json_errors_for_posts_with_bodies(body: bytes) -> None:
    """Return a complete rejection without dispatching POSTs from forbidden hosts.

    Args:
        body: Request body sent separately from the HTTP headers.
    """
    router = Router()
    handler = Mock(return_value={"ok": True})
    router.add("POST", "/echo", handler)
    server = HttpServer(router, SessionRegistry(Capabilities)).start()
    connection = http.client.HTTPConnection("127.0.0.1", server.port, timeout=10)
    try:
        connection.putrequest("POST", "/echo", skip_host=True)
        connection.putheader("Host", f"evil.example:{server.port}")
        connection.putheader("Content-Type", "application/json")
        connection.putheader("Content-Length", str(len(body)))
        connection.endheaders()
        # Headers and a body can arrive in separate packets, even for a small JSON request.
        time.sleep(0.02)
        connection.send(body)
        response = connection.getresponse()
        assert response.status == HTTPStatus.FORBIDDEN and error_code(response.read()) == "forbidden_host"
        handler.assert_not_called()
    finally:
        connection.close()
        server.stop()


def test_allowed_hosts_extend_the_loopback_names(client_root: Path) -> None:
    """Verify allowed hosts extend the loopback names.

    Args:
        client_root: Test input for client root.
    """
    server = HttpServer(Router(), SessionRegistry(Capabilities), allowed_hosts={"viewer.internal"})
    server.router.add("GET", "/ok", lambda request: {"ok": True})
    server.start()
    try:
        assert call(server, "GET", "/ok", headers={"Host": "viewer.internal"})[0] == 200
    finally:
        server.stop()


def test_a_connection_survives_a_post_whose_body_was_not_read(server: HttpServer) -> None:
    """Verify a connection survives a post whose body was not read.

    Args:
        server: Test input for server.
    """
    connection = http.client.HTTPConnection("127.0.0.1", server.port, timeout=10)
    try:
        for path in ("/ignores-body", "/missing", "/ignores-body"):
            connection.request("POST", path, body=b'{"padding": "x"}', headers={"Content-Type": "application/json"})
            response = connection.getresponse()
            response.read()
            assert response.status in (200, 404)
        connection.request("GET", "/echo")
        response = connection.getresponse()
        assert response.status == 200 and json.loads(response.read())["view"] == 0
    finally:
        connection.close()


def test_a_post_refused_before_its_body_is_read_closes_the_connection(server: HttpServer) -> None:
    """Verify a post refused before its body is read closes the connection.

    Args:
        server: Test input for server.
    """
    connection = http.client.HTTPConnection("127.0.0.1", server.port, timeout=10)
    try:
        connection.putrequest("POST", "/echo")
        connection.putheader("Content-Type", "application/json")
        connection.putheader("Content-Length", str(MAX_BODY_BYTES + 1))
        connection.endheaders()
        response = connection.getresponse()
        assert response.status == 413 and response.getheader("Connection") == "close"
    finally:
        connection.close()


@pytest.mark.parametrize(
    ("length", "status", "code"),
    [("abc", 400, "bad_length"), ("-5", 400, "bad_length"), (str(MAX_BODY_BYTES + 1), 413, "body_too_large")],
)
def test_malformed_content_lengths_are_refused(server: HttpServer, length: str, status: int, code: str) -> None:
    """Verify malformed content lengths are refused.

    Args:
        server: Test input for server.
        length: Test input for length.
        status: HTTP response status.
        code: Test input for code.
    """
    connection = http.client.HTTPConnection("127.0.0.1", server.port, timeout=10)
    try:
        connection.putrequest("POST", "/echo")
        connection.putheader("Content-Type", "application/json")
        connection.putheader("Content-Length", length)
        connection.endheaders()
        response = connection.getresponse()
        assert response.status == status and error_code(response.read()) == code
    finally:
        connection.close()


@pytest.mark.parametrize(
    ("value", "expected"), [("1", True), ("yes", True), ("0", False), ("False", False), ("no", False)]
)
def test_flags(server: HttpServer, value: str, expected: bool) -> None:
    """Verify flags.

    Args:
        server: Test input for server.
        value: Value to validate and apply.
        expected: Test input for expected.
    """
    assert json.loads(call(server, "GET", f"/flag?x={value}")[2]) == {"set": expected}


def test_streams_close_their_connection(server: HttpServer) -> None:
    """Verify streams close their connection.

    Args:
        server: Test input for server.
    """
    status, headers, body = call(server, "GET", "/stream")
    assert status == 200 and headers["Connection"] == "close" and body == b"stream"


def test_preflight(server: HttpServer) -> None:
    """Verify preflight.

    Args:
        server: Test input for server.
    """
    status, headers, _ = call(server, "OPTIONS", "/echo", headers={"Origin": "app://renderer"})
    assert status == 204 and "POST" in headers["Access-Control-Allow-Methods"]
    assert call(server, "OPTIONS", "/echo", headers={"Origin": "http://evil.example"})[0] == 403
    assert call(server, "OPTIONS", "/echo")[0] == 403


def test_sessions_and_roles(server: HttpServer) -> None:
    """Verify sessions and roles.

    Args:
        server: Test input for server.
    """
    sessions: SessionRegistry = server.test_sessions
    observer = sessions.connect("observer").session_id
    operator = sessions.connect("operator").session_id
    constructor = sessions.connect("constructor").session_id
    status, _, body = call(server, "GET", "/session")
    assert status == 401 and error_code(body) == "no_session"
    status, _, body = call(server, "GET", "/session?session=nope")
    assert status == 401 and error_code(body) == "unknown_session"
    assert json.loads(call(server, "GET", f"/session?session={observer}")[2]) == {"role": "observer"}
    status, _, body = call(server, "POST", f"/command?session={observer}", {})
    assert status == 403 and error_code(body) == "role_forbidden"
    assert call(server, "POST", f"/command?session={operator}", {})[0] == 200
    status, _, body = call(server, "POST", f"/author?session={operator}", {})
    assert status == 403 and error_code(body) == "role_forbidden"
    assert call(server, "POST", f"/author?session={constructor}", {})[0] == 200


def test_client_files_are_served_from_the_shell_and_the_app(server: HttpServer) -> None:
    """Verify client files are served from the shell and the app.

    Args:
        server: Test input for server.
    """
    status, headers, body = call(server, "GET", "/")
    assert status == 200 and body == b"<html>shell</html>"
    assert headers["Content-Type"].startswith("text/html")
    assert headers["X-Frame-Options"] == "DENY" and headers["X-Content-Type-Options"] == "nosniff"
    assert headers["Cache-Control"] == "no-store"
    assert call(server, "GET", "/app.js")[2] == b"export {};"
    assert call(server, "GET", "/app/index.js")[2] == b"// app"
    assert call(server, "GET", "/panes")[2] == b"<html>panes</html>"


@pytest.mark.parametrize("path", ["/../secret.js", "/escape.js", "/image.png", "/missing.js", "/" + "a" * 300 + ".js"])
def test_client_files_outside_the_allowlist_are_refused(server: HttpServer, client_root: Path, path: str) -> None:
    """Verify client files outside the allowlist are refused.

    Args:
        server: Test input for server.
        client_root: Test input for client root.
        path: Absolute prim or resource path.
    """
    if path == "/escape.js":
        try:
            os.symlink(client_root / "secret.js", client_root / "shell" / "escape.js")
        except OSError as error:
            if getattr(error, "winerror", None) == 1314:
                pytest.skip("Windows account lacks the privilege to create symbolic links")
            raise
    status, _, body = call(server, "GET", path)
    assert status in (403, 404)
    # The reply never reveals where the client is installed.
    assert str(client_root) not in json.loads(body)["message"]


def test_routes_shadow_client_files(server: HttpServer) -> None:
    """Verify routes shadow client files.

    Args:
        server: Test input for server.
    """
    assert json.loads(call(server, "GET", "/echo")[2])["view"] == 0


def test_router_rejects_duplicates_and_bad_paths() -> None:
    """Verify router rejects duplicates and bad paths."""
    router = Router()
    router.add("GET", "/a", lambda request: None)
    with pytest.raises(ValueError):
        router.add("get", "/a", lambda request: None)
    with pytest.raises(ValueError):
        router.add("GET", "a", lambda request: None)
    router.add("GET", "/p/", lambda request: "short", prefix=True)
    router.add("GET", "/p/long/", lambda request: "long", prefix=True)
    assert router.resolve("GET", "/p/long/x").handler(None) == "long"
    assert router.resolve("GET", "/p/x").handler(None) == "short"
    assert router.resolve("POST", "/a") is None
    assert len(router.routes()) == 3


@pytest.mark.parametrize(
    ("host", "loopback"),
    [
        ("127.0.0.1:8214", True),
        ("127.0.0.2", True),
        ("[::1]:8214", True),
        ("[::1]", True),
        ("localhost:8214", True),
        ("LOCALHOST", True),
        ("evil.example:8214", False),
        ("10.0.0.1:80", False),
        ("localhost.evil.example", False),
    ],
)
def test_is_loopback_host(host: str, loopback: bool) -> None:
    """Verify is loopback host.

    Args:
        host: Test input for host.
        loopback: Test input for loopback.
    """
    assert is_loopback_host(host) is loopback


def test_allowed_origins_extend_from_the_environment(monkeypatch: pytest.MonkeyPatch) -> None:
    """Verify allowed origins extend from the environment.

    Args:
        monkeypatch: Fixture for isolated dependency overrides.
    """
    monkeypatch.setenv("ISAACSIM_APP_ALLOWED_ORIGINS", "http://a.example, http://b.example")
    server = HttpServer(Router(), SessionRegistry(Capabilities))
    try:
        assert server.allowed_origins == {"app://renderer", "http://a.example", "http://b.example"}
    finally:
        server.stop()


@pytest.mark.usefixtures("socket_reader")
def test_stop_closes_idle_keepalive_and_joins_its_worker() -> None:
    """Release an accepted HTTP connection and its handler before returning from stop."""
    workers = []
    router = Router()

    def handler(request: Request) -> dict[str, bool]:
        workers.append(threading.current_thread())
        return {"ok": True}

    router.add("GET", "/ready", handler)
    instance = HttpServer(router, SessionRegistry(Capabilities)).start()
    connection = http.client.HTTPConnection("127.0.0.1", instance.port, timeout=2)
    try:
        connection.request("GET", "/ready")
        assert json.loads(connection.getresponse().read()) == {"ok": True}
        assert workers[0].is_alive()
        peer = connection.sock
        assert peer is not None
        instance.stop()
        assert not workers[0].is_alive()
        assert peer.recv(1) == b""
        instance.stop()
    finally:
        connection.close()
        instance.stop()


@pytest.mark.usefixtures("socket_reader")
def test_request_can_stop_server_and_finish_its_response() -> None:
    """A quit handler drains other workers without closing or waiting on its own connection."""
    router = Router()
    workers = []

    def stop(request: Request) -> dict[str, bool]:
        workers.append(threading.current_thread())
        instance.stop()
        return {"stopped": True}

    router.add("GET", "/stop", stop)
    instance = HttpServer(router, SessionRegistry(Capabilities)).start()
    try:
        status, headers, body = call(instance, "GET", "/stop")
        assert status == HTTPStatus.OK
        assert json.loads(body) == {"stopped": True}
        assert headers["Connection"] == "close"
        workers[0].join(2)
        assert not workers[0].is_alive()
    finally:
        instance.stop()


@pytest.mark.usefixtures("socket_reader")
def test_stop_waits_for_inflight_stream_callback() -> None:
    """Drain a stream's cleanup after shutting its socket down."""
    release = threading.Event()
    finished = threading.Event()
    stopped = threading.Event()
    errors = []
    router = Router()

    def write(request: Request) -> None:
        request.send_headers(HTTPStatus.OK, {"Content-Length": "0"})
        release.wait(5)
        finished.set()

    router.add("GET", "/stream", lambda request: StreamResponse(write))
    instance = HttpServer(router, SessionRegistry(Capabilities)).start()
    connection = socket.create_connection(("127.0.0.1", instance.port), timeout=2)

    def stop() -> None:
        try:
            instance.stop()
        except Exception as error:
            errors.append(error)
        finally:
            stopped.set()

    stopper = threading.Thread(target=stop)
    try:
        connection.sendall(b"GET /stream HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n")
        headers = b""
        while b"\r\n\r\n" not in headers:
            chunk = connection.recv(4096)
            assert chunk
            headers += chunk
        assert headers.startswith(b"HTTP/1.1 200")
        stopper.start()
        assert connection.recv(1) == b""
        assert not stopped.is_set()
        release.set()
        stopper.join(2)
        assert stopped.is_set()
        assert finished.is_set()
        assert not errors
    finally:
        release.set()
        if stopper.ident is not None:
            stopper.join(5)
        connection.close()
        instance.stop()


@pytest.mark.usefixtures("socket_reader")
def test_stop_reports_a_stuck_callback_and_can_retry(monkeypatch: pytest.MonkeyPatch) -> None:
    """Report incomplete teardown and retain the worker so a retry can finish draining it."""
    monkeypatch.setattr(transport, "REQUEST_SHUTDOWN_SECONDS", 0.05)
    release = threading.Event()
    finished = threading.Event()
    workers = []
    router = Router()

    def write(request: Request) -> None:
        workers.append(threading.current_thread())
        request.send_headers(HTTPStatus.OK, {"Content-Length": "0"})
        release.wait(5)
        finished.set()

    router.add("GET", "/stream", lambda request: StreamResponse(write))
    instance = HttpServer(router, SessionRegistry(Capabilities)).start()
    connection = http.client.HTTPConnection("127.0.0.1", instance.port, timeout=2)
    try:
        connection.request("GET", "/stream")
        assert connection.getresponse().read() == b""
        with pytest.raises(RuntimeError, match="HTTP request worker.*did not stop"):
            instance.stop()
        assert workers[0].is_alive()
        assert not finished.is_set()
        release.set()
        monkeypatch.setattr(transport, "REQUEST_SHUTDOWN_SECONDS", 2)
        instance.stop()
        assert finished.is_set()
        assert not workers[0].is_alive()
    finally:
        release.set()
        connection.close()
        instance.stop()


@pytest.mark.parametrize(
    "partial_request",
    [
        b"",
        b"GET /ready HTTP/1.1\r\nHost:",
        b"POST /ready HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: 20\r\n\r\n{",
    ],
    ids=["idle", "partial-headers", "partial-body"],
)
def test_windows_read_cancellation_does_not_depend_on_socket_shutdown(
    monkeypatch: pytest.MonkeyPatch, partial_request: bytes
) -> None:
    """Wake every buffered reader even when local socket shutdown does not interrupt its read."""
    monkeypatch.setattr(transport, "sys", SimpleNamespace(platform="win32"))
    monkeypatch.setattr(socket.socket, "shutdown", lambda *_: None)
    entered = threading.Event()
    readers = set()
    lock = threading.Lock()
    readinto = transport._CancellableReader.readinto

    def observe(reader: transport._CancellableReader, buffer: bytearray) -> int:
        with lock:
            readers.add(reader)
            if len(readers) == 3:
                entered.set()
        return readinto(reader, buffer)

    monkeypatch.setattr(transport._CancellableReader, "readinto", observe)
    instance = HttpServer(Router(), SessionRegistry(Capabilities)).start()
    connections = []
    wake_sockets = instance._server._read_cancellation
    try:
        for _ in range(3):
            connection = socket.create_connection(("127.0.0.1", instance.port), timeout=2)
            connections.append(connection)
            connection.sendall(partial_request)
        assert entered.wait(2)
        instance.stop()
        assert not instance._server._requests
        assert all(wake.fileno() == -1 for wake in wake_sockets)
    finally:
        for connection in connections:
            connection.close()
        instance.stop()


def test_windows_reader_preserves_buffered_request_fragments(monkeypatch: pytest.MonkeyPatch) -> None:
    """Keep partial header and body bytes when more data arrives after a readiness wait."""
    monkeypatch.setattr(transport, "sys", SimpleNamespace(platform="win32"))
    waiting = threading.Event()
    readinto = transport._CancellableReader.readinto
    reads = 0

    def observe(reader: transport._CancellableReader, buffer: bytearray) -> int:
        nonlocal reads
        reads += 1
        if reads >= 2:
            waiting.set()
        return readinto(reader, buffer)

    monkeypatch.setattr(transport._CancellableReader, "readinto", observe)
    router = Router()
    router.add("POST", "/echo", lambda request: request.json())
    instance = HttpServer(router, SessionRegistry(Capabilities)).start()
    connection = socket.create_connection(("127.0.0.1", instance.port), timeout=2)
    try:
        body = b'{"message":"fragmented"}'
        connection.sendall(
            b"POST /echo HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: "
            + str(len(body)).encode()
            + b"\r\n\r\n"
            + body[:5]
        )
        assert waiting.wait(2)
        connection.sendall(body[5:])
        response = http.client.HTTPResponse(connection)
        response.begin()
        assert response.status == HTTPStatus.OK
        assert json.loads(response.read()) == {"message": "fragmented"}
        response.close()
    finally:
        connection.close()
        instance.stop()


def test_windows_reader_keeps_idle_timeout_and_releases_wakeup_sockets(monkeypatch: pytest.MonkeyPatch) -> None:
    """Idle peers still expire, and cancellation sockets close even if serving never started."""
    monkeypatch.setattr(transport, "sys", SimpleNamespace(platform="win32"))
    monkeypatch.setattr(transport._Handler, "timeout", 0.05)
    instance = HttpServer(Router(), SessionRegistry(Capabilities)).start()
    connection = socket.create_connection(("127.0.0.1", instance.port), timeout=2)
    try:
        assert connection.recv(1) == b""
    finally:
        connection.close()
        instance.stop()
    assert all(wake.fileno() == -1 for wake in instance._server._read_cancellation)
    unopened = HttpServer(Router(), SessionRegistry(Capabilities))
    unopened.stop()
    unopened.stop()
    assert all(wake.fileno() == -1 for wake in unopened._server._read_cancellation)


def test_router_rejects_duplicate_prefix_routes() -> None:
    """Refuse a second prefix route for the same method and path, but allow another method."""
    router = Router()
    router.add("GET", "/p/", lambda request: "first", prefix=True)
    with pytest.raises(ValueError, match="already registered"):
        router.add("get", "/p/", lambda request: "second", prefix=True)
    router.add("POST", "/p/", lambda request: "post", prefix=True)
    assert router.resolve("GET", "/p/x").handler(None) == "first"
    assert len(router.routes()) == 2


def test_paths_outside_every_client_root_are_not_found(tmp_path: Path) -> None:
    """Answer 404 when no client root's prefix matches the requested file path."""
    (tmp_path / "index.js").write_text("// app")
    instance = HttpServer(Router(), SessionRegistry(Capabilities), client_roots=[("/app/", tmp_path)]).start()
    try:
        assert call(instance, "GET", "/app/index.js")[2] == b"// app"
        status, _, body = call(instance, "GET", "/other/index.js")
        assert status == HTTPStatus.NOT_FOUND
        assert json.loads(body)["message"] == "no route for /other/index.js"
    finally:
        instance.stop()


@pytest.mark.parametrize("failure", [ConnectionResetError, TimeoutError])
def test_handler_connection_failures_close_without_a_response(
    failure: type[Exception],
) -> None:
    """Drop the connection silently when a handler fails because the peer went away."""
    router = Router()
    router.add("GET", "/gone", lambda request: (_ for _ in ()).throw(failure("peer gone")))
    router.add("GET", "/ok", lambda request: {"ok": True})
    instance = HttpServer(router, SessionRegistry(Capabilities)).start()
    try:
        connection = http.client.HTTPConnection("127.0.0.1", instance.port, timeout=5)
        try:
            connection.request("GET", "/gone")
            with pytest.raises(http.client.RemoteDisconnected):
                connection.getresponse()
        finally:
            connection.close()
        assert call(instance, "GET", "/ok")[0] == HTTPStatus.OK
    finally:
        instance.stop()


def test_a_stream_failure_after_headers_does_not_append_an_error_response() -> None:
    """Close a started stream rather than writing a second response into its body."""

    def broken_stream(request: Request) -> None:
        request.send_headers(HTTPStatus.OK, {"Content-Type": "text/plain", "Content-Length": "100"})
        request.wfile.write(b"partial")
        raise RuntimeError("encoder failed")

    router = Router()
    router.add("GET", "/broken-stream", lambda request: StreamResponse(broken_stream))
    instance = HttpServer(router, SessionRegistry(Capabilities)).start()
    try:
        connection = http.client.HTTPConnection("127.0.0.1", instance.port, timeout=5)
        try:
            connection.request("GET", "/broken-stream")
            response = connection.getresponse()
            assert response.status == HTTPStatus.OK
            with pytest.raises(http.client.IncompleteRead) as incomplete:
                response.read()
            assert incomplete.value.partial == b"partial"
        finally:
            connection.close()
    finally:
        instance.stop()


def test_request_server_releases_its_socket_when_windows_wakeup_setup_fails(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Close the listening socket and re-raise when the Windows cancellation socketpair cannot be created."""
    monkeypatch.setattr(transport, "sys", SimpleNamespace(platform="win32"))

    def fail() -> None:
        raise OSError("no socketpair")

    closed = []
    server_close = transport._RequestServer.server_close
    monkeypatch.setattr(
        transport._RequestServer,
        "server_close",
        lambda self: (closed.append(self), server_close(self)),
    )
    monkeypatch.setattr(transport.socket, "socketpair", fail)
    with pytest.raises(OSError, match="no socketpair"):
        transport._RequestServer(("127.0.0.1", 0), transport._Handler)
    assert len(closed) == 1
    assert closed[0].socket.fileno() == -1


def test_request_server_does_not_retain_a_worker_that_failed_to_start(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Forget an accepted connection whose worker thread cannot start, and propagate the failure."""
    instance = transport._RequestServer(("127.0.0.1", 0), transport._Handler)
    accepted, peer = socket.socketpair()

    class Unstartable(threading.Thread):
        """A worker the platform refuses to start."""

        def start(self) -> None:
            """Fail like an exhausted thread limit."""
            raise RuntimeError("can't start new thread")

    # Replace only the module's view of threading, so threads started elsewhere are unaffected.
    monkeypatch.setattr(transport, "threading", SimpleNamespace(Thread=Unstartable))
    try:
        with pytest.raises(RuntimeError, match="can't start new thread"):
            instance.process_request(accepted, ("127.0.0.1", 0))
        assert instance._requests == {}
    finally:
        accepted.close()
        peer.close()
        instance.server_close()
