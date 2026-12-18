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

"""TCP socket server extension for remote Python code execution in Isaac Sim."""

from __future__ import annotations

__all__ = []

import asyncio
import contextlib
import hmac
import io
import json
import secrets
import socket
import sys  # noqa: F401 - available in the shared default execution context
import threading
import time
import traceback
import uuid
from collections import OrderedDict
from collections.abc import Callable, Coroutine

import carb
import omni.ext

from ._listener import ListenerThread
from .executor import ExecutionResult, Executor
from .server import BoundEndpoint, ServerState, ServerStatus, StatusCallback, _set_active_server

_SETTINGS_PREFIX = "/exts/isaacsim.code_editor.python_server"
_AUTH_HEADER_PREFIX = "# isaacsim-python-server-token:"

#: Maximum number of completed fire-and-forget task results to retain (FIFO eviction).
_MAX_COMPLETED_TASKS = 100


class _CoroutineDriver:
    """Drive a coroutine to completion without creating an asyncio Task.

    This avoids the ``RuntimeError: Cannot enter into task`` that occurs on
    Python 3.12+ when a coroutine running inside a Task yields to the event
    loop and other pending tasks try to wake up.  By stepping the coroutine
    manually via ``coro.send()`` and scheduling continuations with
    ``loop.call_soon()``, the coroutine never becomes the *current task*,
    so other tasks are free to run concurrently.

    :meth:`cancel` follows ``asyncio.Task.cancel``: it cancels the awaited
    future, or throws ``CancelledError`` into the coroutine at its next step,
    so asyncio primitives and ``finally`` blocks clean up as they would in a
    Task. Like a Task, a coroutine that suppresses the error keeps running.

    Args:
        expired: Set by a watchdog thread when the request's timeout expires.
            A step that runs after it is set throws ``CancelledError`` even if
            the watchdog's :meth:`cancel` callback is still queued behind it.
    """

    def __init__(self, expired: threading.Event) -> None:
        self._loop = _get_event_loop()
        self._expired = expired
        self._coro: Coroutine | None = None
        self._waiting: asyncio.Future | None = None
        self._cancel_requested = False
        self._must_cancel = False
        self._done = False

    def start(self, coro: Coroutine) -> None:
        """Begin stepping a coroutine on the next event loop iteration.

        Args:
            coro: The coroutine to drive.
        """
        self._coro = coro
        self._loop.call_soon(self._step)

    def cancel(self) -> None:
        """Request cancellation of the coroutine. Must be called on the event loop thread."""
        if self._done or self._cancel_requested:
            return
        self._cancel_requested = True
        if self._waiting is not None and self._waiting.cancel():
            # The done callback throws the CancelledError into the coroutine.
            return
        self._must_cancel = True

    def _step(self, value: object = None, exc: BaseException | None = None) -> None:
        self._waiting = None
        if self._expired.is_set():
            self.cancel()
        if self._must_cancel:
            self._must_cancel = False
            if not isinstance(exc, asyncio.CancelledError):
                exc = asyncio.CancelledError()
        try:
            if exc is not None:
                result = self._coro.throw(exc)
            else:
                result = self._coro.send(value)
        except BaseException:
            # StopIteration or an exception the coroutine did not handle.
            self._done = True
            return

        if isinstance(result, asyncio.Future):
            # Reset the flag as asyncio.Task does; otherwise a second
            # coroutine awaiting the same pending future fails at once.
            result._asyncio_future_blocking = False
            self._waiting = result
            if self._must_cancel and result.cancel():
                self._must_cancel = False
            result.add_done_callback(self._on_future_done)
        else:
            # Yielded something else (e.g. None) — continue on next loop tick
            self._loop.call_soon(self._step)

    def _on_future_done(self, fut: asyncio.Future) -> None:
        try:
            result = fut.result()
        except BaseException as e:
            self._loop.call_soon(self._step, None, e)
        else:
            self._loop.call_soon(self._step, result)


def _get_event_loop() -> asyncio.AbstractEventLoop:
    """Retrieve the current event loop with a fallback for older Python runtimes.

    Returns:
        The current asyncio event loop.
    """
    try:
        return asyncio.get_event_loop()
    except RuntimeError:
        return asyncio.get_event_loop_policy().get_event_loop()


def _serialize_result(value: object) -> object:
    """Attempt to convert *value* into a JSON-native representation.

    Falls back to `repr` for objects that are not directly JSON-serializable.

    Args:
        value: The Python object to serialize.

    Returns:
        A JSON-compatible representation of *value*.
    """
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    if isinstance(value, (list, tuple)):
        return [_serialize_result(item) for item in value]
    if isinstance(value, dict):
        return {str(k): _serialize_result(v) for k, v in value.items()}
    return repr(value)


class Extension(omni.ext.IExt):
    """TCP socket server for remote Python code execution in Isaac Sim.

    The extension creates a TCP server that accepts Python source code from any
    client (VS Code, LLM agents, custom tools), executes it within Isaac Sim's
    Python environment, and returns structured JSON responses.

    Requests may be sent as raw Python source or as a JSON envelope that
    enables named execution contexts, per-request timeouts, fire-and-forget
    execution, and server introspection.

    Optionally, Carbonite log messages can be broadcast over UDP to connected
    clients.

    Configuration is managed through Carbonite settings under
    ``/exts/isaacsim.code_editor.python_server/``.
    """

    def on_startup(self, ext_id: str) -> None:
        """Initialize the TCP server and optional UDP log broadcaster.

        Args:
            ext_id: The extension identifier.
        """
        #: Monotonic timestamp recorded when the extension started.
        self._start_time: float = time.monotonic()

        # Named execution contexts; "" (empty string) is the default context and
        # is the shared default namespace.
        self._contexts: dict[str, dict] = {"": {**globals()}}

        # Completed fire-and-forget task results, keyed by task UUID.
        # Bounded to _MAX_COMPLETED_TASKS entries with FIFO eviction.
        self._completed_tasks: OrderedDict[str, dict] = OrderedDict()

        #: Number of currently active TCP connections.
        self._active_connections: int = 0

        self._server: asyncio.AbstractServer | None = None
        self._server_state = ServerState.STOPPED
        self._bound_endpoints: tuple[BoundEndpoint, ...] = ()
        self._last_error: str | None = None
        self._status_callbacks: list[StatusCallback] = []
        self._startup_task: asyncio.Task | None = None
        self._lifecycle_lock = asyncio.Lock()
        self._shutting_down = False

        settings = carb.settings.get_settings()
        self._socket_host: str = settings.get(f"{_SETTINGS_PREFIX}/host")
        self._socket_port: int = settings.get(f"{_SETTINGS_PREFIX}/port")
        self._require_auth: bool = bool(settings.get(f"{_SETTINGS_PREFIX}/require_auth"))
        self._auth_token: str = self._get_or_create_auth_token(settings) if self._require_auth else ""
        self._publish_carb_logs: bool = settings.get(f"{_SETTINGS_PREFIX}/carb_logs")
        self._execution_timeout: float = float(settings.get(f"{_SETTINGS_PREFIX}/execution_timeout") or 0.0)
        self._keepalive_interval: float = float(settings.get(f"{_SETTINGS_PREFIX}/keepalive_interval") or 0.0)

        if self._publish_carb_logs:
            self._logging = carb.logging.acquire_logging()
            self._logger_handle = self._logging.add_logger(self._carb_logging)
            self._logging_levels: dict[int, str] = {
                carb.logging.LEVEL_INFO: "Info",
                carb.logging.LEVEL_WARN: "Warning",
                carb.logging.LEVEL_ERROR: "Error",
                carb.logging.LEVEL_FATAL: "Fatal",
            }

            self._udp_server: socket.socket | None = None
            self._udp_clients: list[tuple[str, int]] = []
            self._udp_stop_event: threading.Event | None = None
            self._udp_thread: threading.Thread | None = None

        self._kit_loop = _get_event_loop()
        self._results_lock = threading.Lock()
        self._listener = ListenerThread(self._handle_connection)
        _set_active_server(self)
        self._startup_task = _get_event_loop().create_task(self.start())

    # ------------------------------------------------------------------
    # Listener lifecycle and status
    # ------------------------------------------------------------------

    @property
    def status(self) -> ServerStatus:
        """Return an immutable listener status snapshot."""
        return ServerStatus(
            state=self._server_state,
            configured_host=self._socket_host,
            configured_port=self._socket_port,
            bound_endpoints=self._bound_endpoints,
            active_connections=self._active_connections,
            authentication_required=self._require_auth,
            last_error=self._last_error,
        )

    def subscribe(self, callback: StatusCallback) -> Callable[[], None]:
        """Subscribe to status changes and return an unsubscribe callback."""
        self._status_callbacks.append(callback)
        try:
            callback(self.status)
        except Exception:
            self._status_callbacks.remove(callback)
            raise

        def unsubscribe() -> None:
            with contextlib.suppress(ValueError):
                self._status_callbacks.remove(callback)

        return unsubscribe

    async def start(self) -> bool:
        """Start listening with the configured endpoint."""
        async with self._lifecycle_lock:
            return await self._start()

    async def _start(self) -> bool:
        if self._shutting_down:
            return False
        if self._server is not None:
            return True
        self._set_server_state(ServerState.STARTING)
        try:
            server, endpoints = await self._listener.open(self._socket_host, self._socket_port)
        except Exception as exc:  # noqa: BLE001 - socket failures are UI-visible
            self._set_server_state(ServerState.ERROR, str(exc))
            carb.log_error(f"Python server failed to start: {exc}")
            return False
        if self._shutting_down:
            await self._listener.close(server)
            return False
        self._server = server
        self._bound_endpoints = endpoints
        self._start_udp_socket()
        self._set_server_state(ServerState.RUNNING)
        carb.log_info(f"Python server listening at {self._format_endpoints(endpoints)}")
        return True

    async def stop(self) -> bool:
        """Stop accepting new connections."""
        async with self._lifecycle_lock:
            return await self._stop()

    async def _stop(self) -> bool:
        if self._server is None:
            await self._stop_udp_socket()
            self._set_server_state(ServerState.STOPPED)
            return True
        self._set_server_state(ServerState.STOPPING)
        server = self._server
        self._server = None
        await self._listener.close(server)
        await self._stop_udp_socket()
        self._bound_endpoints = ()
        self._set_server_state(ServerState.STOPPED)
        return True

    async def restart(self, host: str, port: int) -> bool:
        """Move the listener, restoring the previous endpoint on failure."""
        async with self._lifecycle_lock:
            return await self._restart(host, port)

    async def _restart(self, host: str, port: int) -> bool:
        if self._shutting_down:
            return False
        if not host:
            raise ValueError("Host must not be empty")
        if port < 1 or port > 65535:
            raise ValueError("Port must be between 1 and 65535")
        if self._server is not None and (host, port) == (self._socket_host, self._socket_port):
            return True

        old_server = self._server
        old_host, old_port = self._socket_host, self._socket_port
        self._set_server_state(ServerState.RESTARTING)

        same_port = old_server is not None and any(endpoint.port == port for endpoint in self._bound_endpoints)
        if old_server is not None and not same_port:
            try:
                server, endpoints = await self._listener.open(host, port)
            except Exception as exc:  # noqa: BLE001 - the working listener remains active
                self._set_server_state(ServerState.RUNNING, str(exc))
                return False
            if self._shutting_down:
                await self._listener.close(server)
                return False
            await self._listener.close(old_server)
        else:
            if old_server is not None:
                await self._listener.close(old_server)
                self._server = None
                if self._shutting_down:
                    return False
            try:
                server, endpoints = await self._listener.open(host, port)
            except Exception as exc:  # noqa: BLE001 - restore an overlapping listener
                if old_server is None or self._shutting_down:
                    self._bound_endpoints = ()
                    self._set_server_state(ServerState.ERROR, str(exc))
                    return False
                try:
                    restored_server, restored_endpoints = await self._listener.open(old_host, old_port)
                except Exception as rollback_exc:  # noqa: BLE001
                    self._bound_endpoints = ()
                    self._set_server_state(ServerState.ERROR, f"Restart failed: {exc}; rollback failed: {rollback_exc}")
                    return False
                if self._shutting_down:
                    await self._listener.close(restored_server)
                    return False
                self._server, self._bound_endpoints = restored_server, restored_endpoints
                self._set_server_state(ServerState.RUNNING, f"Restart failed: {exc}")
                return False

        if self._shutting_down:
            await self._listener.close(server)
            return False

        self._server = server
        self._socket_host, self._socket_port = host, port
        self._bound_endpoints = endpoints
        settings = carb.settings.get_settings()
        settings.set_string(f"{_SETTINGS_PREFIX}/host", host)
        settings.set_int(f"{_SETTINGS_PREFIX}/port", port)
        await self._stop_udp_socket()
        if self._shutting_down:
            return False
        self._start_udp_socket()
        self._set_server_state(ServerState.RUNNING)
        return True

    def _set_server_state(self, state: ServerState, error: str | None = None) -> None:
        self._server_state = state
        self._last_error = error
        for callback in tuple(self._status_callbacks):
            try:
                callback(self.status)
            except Exception as exc:  # noqa: BLE001 - one observer must not break the server
                carb.log_warn(f"Python server status listener failed: {exc}")

    @staticmethod
    def _format_endpoints(endpoints: tuple[BoundEndpoint, ...]) -> str:
        return ", ".join(f"{endpoint.host}:{endpoint.port}" for endpoint in endpoints)

    def on_shutdown(self) -> None:
        """Shut down the TCP server and clean up resources."""
        self._shutting_down = True
        _set_active_server(None)
        if self._startup_task is not None and not self._startup_task.done():
            self._startup_task.cancel()
        self._startup_task = None
        self._listener.shutdown()
        self._server = None

        self._bound_endpoints = ()
        self._server_state = ServerState.STOPPED
        self._status_callbacks.clear()

        self._contexts.clear()
        self._completed_tasks.clear()

        if self._publish_carb_logs:
            self._logging.remove_logger(self._logger_handle)
            self._logging = None
            self._logger_handle = None
            thread = self._request_udp_stop()
            if thread is not None:
                thread.join(timeout=0.5)

    # ------------------------------------------------------------------
    # UDP carb log broadcasting
    # ------------------------------------------------------------------

    def _carb_logging(self, source: str, level: int, filename: str, line_number: int, message: str) -> None:
        """Broadcast a carb log message to all registered UDP clients.

        Args:
            source: The source of the log message.
            level: The logging level.
            filename: The source filename.
            line_number: The line number in the source file.
            message: The log message content.
        """
        if level in self._logging_levels and self._udp_server and self._udp_clients:
            data = f"[{self._logging_levels[level]}][{source}] {message}".encode()
            for client in self._udp_clients:
                try:
                    self._udp_server.sendto(data, client)
                except Exception as exc:
                    carb.log_error(f"{exc} len:{len(data)}")

    def _start_udp_socket(self) -> None:
        if not self._publish_carb_logs:
            return
        stop_event = threading.Event()
        self._udp_stop_event = stop_event
        self._udp_thread = threading.Thread(
            target=self._create_udp_socket,
            args=(self._socket_host, self._socket_port, stop_event),
            daemon=True,
        )
        self._udp_thread.start()

    async def _stop_udp_socket(self) -> None:
        thread = self._request_udp_stop()
        if thread is not None:
            await asyncio.to_thread(thread.join, 0.5)
        self._udp_thread = None

    def _request_udp_stop(self) -> threading.Thread | None:
        if not self._publish_carb_logs:
            return None
        if self._udp_stop_event is not None:
            self._udp_stop_event.set()
        if self._udp_server is not None:
            self._udp_server.close()
            self._udp_server = None
        return self._udp_thread

    def _create_udp_socket(self, host: str, port: int, stop_event: threading.Event) -> None:
        """Create a UDP socket for broadcasting carb log messages."""
        self._udp_clients = []
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as server:
            try:
                server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                server.bind((host, port))
                server.setblocking(False)
                server.settimeout(0.25)
            except Exception as exc:
                carb.log_error(str(exc))
                return

            if stop_event.is_set():
                return
            self._udp_server = server
            while not stop_event.is_set():
                try:
                    _, addr = server.recvfrom(1024)
                    if addr not in self._udp_clients:
                        self._udp_clients.append(addr)
                except socket.timeout:
                    pass
                except Exception as exc:
                    if not stop_event.is_set():
                        carb.log_warn(f"UDP server error: {exc}")
                    break
            if self._udp_server is server:
                self._udp_server = None
            self._udp_clients = []

    # ------------------------------------------------------------------
    # Context management
    # ------------------------------------------------------------------

    def _get_context(self, name: str) -> dict:
        """Get or create a named execution context.

        Each context is an independent globals dict.  The default context
        (``name=""``) is created at startup with module-level globals for
        backwards compatibility.  Named contexts start with a minimal seed
        containing only ``__builtins__`` so user code has access to built-in
        functions without inheriting internal extension symbols.

        Args:
            name: Context name; empty string selects the default context.

        Returns:
            The globals dict for the named context.
        """
        if name not in self._contexts:
            self._contexts[name] = {"__builtins__": __builtins__}
        return self._contexts[name]

    def _store_completed_task(self, task_id: str, result: dict) -> None:
        """Store a completed task result, evicting the oldest entry if at capacity.

        Args:
            task_id: The unique task identifier.
            result: The JSON-serializable result dict.
        """
        with self._results_lock:
            if len(self._completed_tasks) >= _MAX_COMPLETED_TASKS:
                self._completed_tasks.popitem(last=False)
            self._completed_tasks[task_id] = result

    # ------------------------------------------------------------------
    # TCP code execution server
    # ------------------------------------------------------------------

    def _get_or_create_auth_token(self, settings: object) -> str:
        """Read the configured auth token or generate one for this settings store.

        Args:
            settings: The Carbonite settings interface used to read and store the token.

        Returns:
            The configured authentication token, or an empty string when authentication is disabled.
        """
        if not self._require_auth:
            return ""
        token = settings.get_as_string(f"{_SETTINGS_PREFIX}/auth_token")
        if not token:
            token = secrets.token_urlsafe(32)
            settings.set_string(f"{_SETTINGS_PREFIX}/auth_token", token)
        carb.log_info(f"Python server authentication token: {token}")
        print(f"Python server authentication token: {token}")
        return token

    def _connection_changed(self, delta: int) -> None:
        """Publish connection changes to subscribers on the Kit thread."""
        if not self._shutting_down:
            self._active_connections += delta
            self._set_server_state(self._server_state, self._last_error)

    async def _handle_connection(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        """Authenticate a complete request and route it to its owning thread."""
        carb.log_info(f"Connection from {writer.get_extra_info('peername')}")
        self._kit_loop.call_soon_threadsafe(self._connection_changed, 1)
        try:
            try:
                source = (await reader.read()).decode()
                reply = await self._route_request(source)
                data = json.dumps(reply, separators=(",", ":")).encode()
            except (ConnectionError, asyncio.CancelledError):
                raise
            except Exception as exc:
                data = json.dumps(
                    {"status": "error", "output": "", "ename": type(exc).__name__, "evalue": str(exc), "traceback": []}
                ).encode()
            writer.write(data)
            await writer.drain()
        except ConnectionError:
            pass  # Client disconnected before it could receive the reply.
        finally:
            writer.close()
            self._kit_loop.call_soon_threadsafe(self._connection_changed, -1)

    async def _route_request(self, source: str) -> dict:
        """Answer authenticated task polls on the I/O loop and dispatch other work to Kit."""
        code, envelope = self._parse_envelope(source)
        if not self._is_authenticated(envelope):
            return {
                "status": "error",
                "output": "",
                "ename": "AuthenticationError",
                "evalue": "Missing or invalid authentication token",
                "traceback": ["AuthenticationError: Missing or invalid authentication token"],
            }
        if envelope.get("introspect") == "task":
            with self._results_lock:
                result = self._completed_tasks.get(envelope.get("task_id", ""))
            return {"status": "ok", "result": result}

        pending = asyncio.get_running_loop().create_future()

        def deliver(value: dict) -> None:
            if not pending.done():
                pending.set_result(value)

        def send_reply(value: dict) -> None:
            with contextlib.suppress(RuntimeError):  # Extension shutdown closed the listener.
                pending.get_loop().call_soon_threadsafe(deliver, value)

        self._kit_loop.call_soon_threadsafe(self._process_code, code, envelope, send_reply)
        return await pending

    def _strip_auth_header(self, source: str) -> tuple[str | None, str]:
        """Extract the optional raw-source token header from *source*.

        Args:
            source: The raw incoming string from the TCP connection.

        Returns:
            A ``(token, source)`` tuple where *token* is the header token if present,
            and *source* is the remaining Python source.
        """
        if not source.startswith(_AUTH_HEADER_PREFIX):
            return None, source
        header, separator, remainder = source.partition("\n")
        token = header[len(_AUTH_HEADER_PREFIX) :].strip()
        return token, remainder if separator else ""

    def _parse_envelope(self, source: str) -> tuple[str, dict]:
        """Parse the incoming request as a JSON envelope or raw Python code.

        If *source* starts with ``{`` and is valid JSON containing a ``dict``,
        the envelope is returned.  Otherwise the source is treated as raw Python
        and an empty envelope dict is returned (raw code fallback).

        Args:
            source: The raw incoming string from the TCP connection.

        Returns:
            A ``(code, envelope)`` tuple where *code* is the Python source to
            execute and *envelope* contains any extra request metadata.
        """
        header_token, source = self._strip_auth_header(source)
        if source.lstrip().startswith("{"):
            try:
                parsed = json.loads(source)
                if isinstance(parsed, dict):
                    if header_token is not None:
                        parsed.setdefault("auth_token", header_token)
                    return parsed.get("code", ""), parsed
            except json.JSONDecodeError:
                pass
        if header_token is not None:
            return source, {"auth_token": header_token}
        return source, {}

    def _is_authenticated(self, envelope: dict) -> bool:
        """Return whether the request envelope contains a valid authentication token.

        Args:
            envelope: The parsed request envelope.

        Returns:
            True if authentication is disabled or the envelope token is valid; otherwise False.
        """
        if not self._require_auth:
            return True
        token = envelope.get("auth_token")
        if not token or not isinstance(token, str):
            return False
        return hmac.compare_digest(token, self._auth_token)

    def _process_code(self, code: str, envelope: dict, send_reply: Callable[[dict], None]) -> None:
        """Dispatch an authenticated request on Kit, outside of an asyncio Task."""
        if self._shutting_down:
            return
        try:
            self._process_code_inner(code, envelope, send_reply)
        except Exception as exc:
            carb.log_error(f"python_server internal error: {exc}")
            send_reply(
                {
                    "status": "error",
                    "output": "",
                    "ename": type(exc).__name__,
                    "evalue": f"Internal server error: {exc}",
                    "traceback": [],
                }
            )

    def _process_code_inner(self, code: str, envelope: dict, send_reply: Callable[[dict], None]) -> None:
        """Execute user code and inspect Kit-owned state on the application thread."""
        # Introspection shortcut — no code execution needed
        if "introspect" in envelope:
            reply = self._handle_introspect(envelope)
            send_reply(reply)
            return

        context_name: str = envelope.get("context", "")
        raw_timeout = envelope.get("timeout")
        timeout: float = float(raw_timeout if raw_timeout is not None else (self._execution_timeout or 0.0))
        fire_and_forget: bool = bool(envelope.get("fire_and_forget", False))
        args: dict = envelope.get("args") or {}

        ctx_globals = self._get_context(context_name)
        if args:
            ctx_globals.update(args)

        if fire_and_forget:
            task_id = str(uuid.uuid4())
            ack: dict[str, object] = {
                "status": "ok",
                "output": "",
                "fire_and_forget": True,
                "task_id": task_id,
            }
            send_reply(ack)
            _get_event_loop().call_soon(self._execute_background, code, ctx_globals, task_id, timeout)
            return

        # Watchdog timer for sync-code timeout.
        # Threading.Timer fires from a background thread even while sync code
        # blocks the event loop, queuing the error reply via call_soon_threadsafe.
        # The sync code continues running but the client gets notified.
        timeout_sent = threading.Event()
        timer_handle: threading.Timer | None = None

        if timeout > 0:
            # Capture the loop reference NOW (main thread) — the Timer fires
            # in a background thread where _get_event_loop() may fail on
            # Python 3.12+ ("no current event loop in thread").
            loop = _get_event_loop()

            def _timeout_watchdog() -> None:
                timeout_sent.set()
                watchdog_reply: dict[str, object] = {
                    "status": "error",
                    "output": "",
                    "ename": "TimeoutError",
                    "evalue": f"Execution timed out after {timeout}s",
                    "traceback": [],
                }
                loop.call_soon_threadsafe(send_reply, watchdog_reply)

            timer_handle = threading.Timer(timeout, _timeout_watchdog)
            timer_handle.start()

        start_time = time.monotonic()
        executor = Executor(ctx_globals, ctx_globals)
        exec_result: ExecutionResult = executor.execute(code)
        elapsed = time.monotonic() - start_time

        if timer_handle is not None:
            timer_handle.cancel()

        if timeout_sent.is_set():
            # Watchdog already queued the error reply — discard the sync result
            if exec_result.exception is None and asyncio.iscoroutine(exec_result.result):
                exec_result.result.close()
            return

        if exec_result.exception is None and asyncio.iscoroutine(exec_result.result):
            remaining = max(0.0, timeout - elapsed) if timeout > 0 else 0.0
            timeout_fired = threading.Event()
            driver = _CoroutineDriver(timeout_fired)
            driver.start(
                self._await_and_reply(
                    exec_result,
                    send_reply,
                    remaining,
                    start_time,
                    timeout,
                    timeout_fired=timeout_fired,
                    cancel=driver.cancel,
                )
            )
            return

        reply = self._build_reply_dict(exec_result)
        if self._keepalive_interval > 0 and elapsed >= self._keepalive_interval:
            reply["elapsed_seconds"] = elapsed
        send_reply(reply)

    def _execute_background(self, code: str, ctx_globals: dict, task_id: str, timeout: float) -> None:
        """Execute code in the background for a fire-and-forget request.

        Stores the result in ``self._completed_tasks`` when done.  If the
        compiled code is a coroutine, it is stepped without an asyncio Task.

        Args:
            code: The Python source code to execute.
            ctx_globals: The execution namespace (named context globals).
            task_id: The unique identifier for this background task.
            timeout: Per-request execution timeout in seconds (0 = no limit).
        """
        executor = Executor(ctx_globals, ctx_globals)
        exec_result: ExecutionResult = executor.execute(code)

        if exec_result.exception is None and asyncio.iscoroutine(exec_result.result):
            timeout_fired = threading.Event()
            driver = _CoroutineDriver(timeout_fired)
            driver.start(
                self._await_and_store(exec_result, task_id, timeout, timeout_fired=timeout_fired, cancel=driver.cancel)
            )
            return

        self._store_completed_task(task_id, self._build_reply_dict(exec_result))

    # ------------------------------------------------------------------
    # Introspection
    # ------------------------------------------------------------------

    def _handle_introspect(self, envelope: dict) -> dict[str, object]:
        """Handle an introspection request and return a JSON-serializable reply.

        Args:
            envelope: The parsed JSON envelope containing the ``introspect`` command.

        Returns:
            A reply dict with ``status`` and ``result`` fields.
        """
        command: str = envelope.get("introspect", "")

        if command == "contexts":
            return {
                "status": "ok",
                "result": {name: len(ctx) for name, ctx in self._contexts.items()},
            }

        if command == "context":
            name: str = envelope.get("context", "")
            if name not in self._contexts:
                return {"status": "error", "result": f"Context '{name}' not found"}
            return {
                "status": "ok",
                "result": {k: type(v).__name__ for k, v in self._contexts[name].items()},
            }

        if command == "tasks":
            completed = {tid: res.get("status") for tid, res in self._completed_tasks.items()}
            return {"status": "ok", "result": {"completed": completed}}

        if command == "delete_context":
            name = envelope.get("context", "")
            if name == "":
                return {"status": "error", "result": "Cannot delete the default context"}
            if name in self._contexts:
                del self._contexts[name]
                return {"status": "ok", "result": f"Context '{name}' deleted"}
            return {"status": "ok", "result": f"Context '{name}' not found"}

        if command == "status":
            uptime = time.monotonic() - self._start_time
            return {
                "status": "ok",
                "result": {
                    "uptime_seconds": uptime,
                    "active_connections": self._active_connections,
                    "completed_tasks": len(self._completed_tasks),
                    "contexts": list(self._contexts.keys()),
                },
            }

        return {"status": "error", "result": f"Unknown introspect command: '{command}'"}

    # ------------------------------------------------------------------
    # Reply helpers
    # ------------------------------------------------------------------

    def _build_reply_dict(self, exec_result: ExecutionResult) -> dict[str, object]:
        """Build the JSON reply dict from an execution result.

        Args:
            exec_result: The completed execution result.

        Returns:
            A JSON-serializable reply dict.
        """
        output = exec_result.output
        if output.endswith("\n"):
            output = output[:-1]

        reply: dict[str, object] = {
            "status": "ok" if exec_result.exception is None else "error",
            "output": output,
        }

        if exec_result.exception is None and exec_result.is_expression:
            reply["result"] = _serialize_result(exec_result.result)

        if exec_result.exception is not None:
            reply["traceback"] = [exec_result.traceback_str]
            reply["ename"] = type(exec_result.exception).__name__
            reply["evalue"] = str(exec_result.exception)

        return reply

    async def _await_and_reply(
        self,
        exec_result: ExecutionResult,
        send_reply: Callable[[dict], None],
        timeout: float = 0.0,
        start_time: float | None = None,
        requested_timeout: float | None = None,
        *,
        timeout_fired: threading.Event,
        cancel: Callable[[], None],
    ) -> None:
        """Await a coroutine result produced by user code and send the reply.

        Stdout is redirected during the await so that ``print()`` calls inside
        the coroutine are captured in the JSON response ``output`` field.

        Args:
            exec_result: The execution result whose ``result`` is a coroutine.
            send_reply: Callback to deliver the reply on the socket thread.
            timeout: Maximum seconds to wait for the coroutine (0 = no limit).
                This may be less than *requested_timeout* when sync compilation
                consumed part of the budget.
            start_time: Monotonic timestamp from before sync compilation, used
                to calculate total elapsed time for keepalive tracking.
            requested_timeout: The original user-facing timeout value, used in
                the error message.  Falls back to *timeout* if not provided.
            timeout_fired: Set by the watchdog thread when the timeout expires.
            cancel: Cancels the coroutine's driver when the timeout expires.
        """
        display_timeout = requested_timeout if requested_timeout is not None else timeout
        _start = start_time if start_time is not None else time.monotonic()
        coro = exec_result.result
        async_output = io.StringIO()

        # Use a threading.Timer for async timeout instead of asyncio.wait_for,
        # because _CoroutineDriver runs outside a Task context and
        # asyncio.timeout() requires being inside a Task on Python 3.12+.
        timer_handle: threading.Timer | None = None

        if timeout > 0:
            loop = _get_event_loop()

            def _cancel_and_reply() -> None:
                # Cancel before replying so the coroutine cannot take another
                # normal step after the client has seen the timeout.
                try:
                    cancel()
                finally:
                    combined_output = exec_result.output + async_output.getvalue()
                    if combined_output.endswith("\n"):
                        combined_output = combined_output[:-1]
                    reply: dict[str, object] = {
                        "status": "error",
                        "output": combined_output,
                        "ename": "TimeoutError",
                        "evalue": f"Execution timed out after {display_timeout}s",
                        "traceback": [],
                    }
                    send_reply(reply)

            def _async_timeout_watchdog() -> None:
                timeout_fired.set()
                # The loop may already be closed if the app shut down meanwhile.
                with contextlib.suppress(RuntimeError):
                    loop.call_soon_threadsafe(_cancel_and_reply)

            timer_handle = threading.Timer(timeout, _async_timeout_watchdog)
            timer_handle.start()

        try:
            with contextlib.redirect_stdout(async_output):
                awaited = await coro
        except (Exception, asyncio.CancelledError) as exc:
            # CancelledError without a timeout means other code cancelled an
            # awaited future, for example one shared with a timed-out request.
            if timer_handle is not None:
                timer_handle.cancel()
            if timeout_fired.is_set():
                return
            combined_output = exec_result.output + async_output.getvalue()
            exec_result = ExecutionResult(
                output=combined_output,
                exception=exc,
                traceback_str=traceback.format_exc(),
            )
        else:
            if timer_handle is not None:
                timer_handle.cancel()
            if timeout_fired.is_set():
                return
            combined_output = exec_result.output + async_output.getvalue()
            exec_result = ExecutionResult(output=combined_output, result=awaited)

        elapsed = time.monotonic() - _start
        reply = self._build_reply_dict(exec_result)
        if self._keepalive_interval > 0 and elapsed >= self._keepalive_interval:
            reply["elapsed_seconds"] = elapsed
        send_reply(reply)

    async def _await_and_store(
        self,
        exec_result: ExecutionResult,
        task_id: str,
        timeout: float = 0.0,
        *,
        timeout_fired: threading.Event,
        cancel: Callable[[], None],
    ) -> None:
        """Await a coroutine from a fire-and-forget request and store the result.

        When the timeout expires, the timeout result is stored immediately and
        the coroutine is cancelled; its eventual outcome is discarded.

        Args:
            exec_result: The execution result whose ``result`` is a coroutine.
            task_id: The unique identifier for this background task.
            timeout: Maximum seconds to wait for the coroutine (0 = no limit).
            timeout_fired: Set by the watchdog thread when the timeout expires.
            cancel: Cancels the coroutine's driver when the timeout expires.
        """
        coro = exec_result.result
        async_output = io.StringIO()
        # Only touched on the event loop thread, so the first writer wins.
        finished = False

        # Use threading.Timer for timeout (same as _await_and_reply) to avoid
        # asyncio.wait_for which requires a Task context on Python 3.12+.
        timer_handle: threading.Timer | None = None

        if timeout > 0:
            loop = _get_event_loop()

            def _store_timeout() -> None:
                nonlocal finished
                if finished:
                    return
                finished = True
                combined_output = exec_result.output + async_output.getvalue()
                if combined_output.endswith("\n"):
                    combined_output = combined_output[:-1]
                self._store_completed_task(
                    task_id,
                    {
                        "status": "error",
                        "output": combined_output,
                        "ename": "TimeoutError",
                        "evalue": f"Execution timed out after {timeout}s",
                        "traceback": [],
                    },
                )
                cancel()

            def _ff_timeout_watchdog() -> None:
                timeout_fired.set()
                # The loop may already be closed if the app shut down meanwhile.
                with contextlib.suppress(RuntimeError):
                    loop.call_soon_threadsafe(_store_timeout)

            timer_handle = threading.Timer(timeout, _ff_timeout_watchdog)
            timer_handle.start()

        try:
            with contextlib.redirect_stdout(async_output):
                awaited = await coro
        except (Exception, asyncio.CancelledError) as exc:
            if finished or timeout_fired.is_set():
                return
            combined_output = exec_result.output + async_output.getvalue()
            inner = ExecutionResult(
                output=combined_output,
                exception=exc,
                traceback_str=traceback.format_exc(),
            )
        else:
            if finished or timeout_fired.is_set():
                return
            combined_output = exec_result.output + async_output.getvalue()
            inner = ExecutionResult(output=combined_output, result=awaited)
        finally:
            if timer_handle is not None:
                timer_handle.cancel()

        finished = True
        self._store_completed_task(task_id, self._build_reply_dict(inner))
