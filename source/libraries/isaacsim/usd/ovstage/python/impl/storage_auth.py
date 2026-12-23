# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Deliver rotating file credentials to the process-owned OmniClient instance."""

from __future__ import annotations

import atexit
import base64
import ctypes
import json
import math
import os
import threading
import time
import tomllib
from pathlib import Path
from urllib.parse import urlsplit

_CALLBACK = ctypes.CFUNCTYPE(ctypes.c_bool, ctypes.c_void_p, ctypes.c_uint32, ctypes.c_char_p)
_DISCOVERY_CALLBACK = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.c_int, ctypes.POINTER(ctypes.c_char_p))


class _TokenFileSession:
    """Keep an explicitly configured credential file and native registration alive."""

    def __init__(self, library: object, path: Path, origin: str) -> None:
        self._library = library
        self._path = path
        self._origin = origin
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._handles: set[int] = set()
        self._token = ""
        self._expiry = 0.0
        self._registration: int | None = None
        self._thread: threading.Thread | None = None
        self._callback = _CALLBACK(self._authenticate)
        self._discovery_callback = None
        self._discovery_request = 0

    def _read_token(self) -> tuple[str, float]:
        """Read a complete credential snapshot without exposing parser diagnostics.

        Returns:
            Token and its Unix expiry timestamp.

        Raises:
            RuntimeError: The snapshot is unavailable, malformed or near expiration.
        """  # noqa: DOC501
        try:
            with self._path.open("rb") as stream:
                token = tomllib.load(stream)[self._origin]["accessToken"]
            payload = token.split(".")[1]
            claims = json.loads(base64.urlsafe_b64decode(payload + "=" * (-len(payload) % 4)))
            expiry = float(claims["exp"])
            if not math.isfinite(expiry) or expiry - time.time() <= 120:
                raise ValueError
            return token, expiry
        except (OSError, ValueError, TypeError, KeyError, IndexError, AttributeError):
            raise RuntimeError("Storage credential snapshot is unavailable or expiring") from None

    def start(self) -> None:
        """Register authentication before the runtime starts asset requests.

        Raises:
            RuntimeError: The initial snapshot or native registration cannot be accepted.
        """
        self._token, self._expiry = self._read_token()
        self._registration = self._library.omniClientRegisterStorageAuthCallback(None, self._callback)
        if not self._registration:
            raise RuntimeError("Storage credential callback registration failed")
        self._thread = threading.Thread(target=self._watch, name="storage-token-delivery", daemon=True)
        self._thread.start()

    def _authenticate(self, user_data: object, handle: int, server: bytes) -> bool:
        """Handle only the configured origin, without interactive fallback on failure."""  # noqa: DOC501
        if server != self._origin.encode():
            return False
        try:
            with self._lock:
                self._handles.add(handle)
            if not self._deliver(handle):
                raise RuntimeError("Storage client rejected token delivery")
        except Exception:
            # Never unwind through a C callback or allow an interactive fallback on an owned origin.
            self._stop.set()
            try:
                (self._path.parent / ".worker-failed").touch(mode=0o600, exist_ok=True)
                self._library.omniClientAuthenticationCancel(handle)
            except Exception:
                pass
        return True

    def _deliver(self, handle: int) -> bool:
        """Deliver a current snapshot without holding Python locks across native calls."""
        while True:
            with self._lock:
                token, expiry = self._token, self._expiry
            if self._stop.is_set() or expiry - time.time() <= 120:
                self._library.omniClientAuthenticationCancel(handle)
                return True
            if not self._library.omniClientSetStorageAccessToken(handle, token.encode()):
                return False
            with self._lock:
                if token == self._token and not self._stop.is_set():
                    return True

    def discover(self, timeout: float = 60) -> None:
        """Register discovery only after the token callback is installed.

        Retry connection failures within the overall deadline. Other native
        failures and invalid requests fail immediately.

        Args:
            timeout: Maximum number of seconds to wait across discovery attempts.

        Raises:
            RuntimeError: Discovery fails or exceeds its deadline.
        """
        deadline = time.monotonic() + timeout
        failure = "Storage discovery timed out"
        for attempt in range(3):
            finished = threading.Event()
            results: list[int] = []

            def registered(user_data: object, result: int, addresses: object) -> None:
                results.append(result)
                finished.set()

            self._discovery_callback = _DISCOVERY_CALLBACK(registered)
            self._discovery_request = self._library.omniClientRegisterStorageFromDiscovery(
                self._origin.encode(), None, self._discovery_callback
            )
            if not self._discovery_request:
                failure = "Storage discovery could not start (invalid native request)"
                break
            completed = finished.wait(max(0, deadline - time.monotonic()))
            if self._stop.is_set():
                failure = "Storage discovery stopped after credential delivery failed"
                break
            if not completed:
                failure = "Storage discovery timed out"
                break
            result = results[0]
            if result == 0:
                return
            failure = f"Storage discovery failed (native result {result})"
            # Only `eOmniClientResult_ErrorConnection` is retryable; access and configuration errors stay fatal.
            if result != 4 or attempt == 2:
                break
            # `omniClientStop` drains callbacks before their Python owner is replaced on the next attempt.
            self._library.omniClientStop(self._discovery_request)
            self._discovery_request = 0
            if self._stop.wait(min(0.25 * 2**attempt, max(0, deadline - time.monotonic()))):
                failure = "Storage discovery stopped after credential delivery failed"
                break
            if time.monotonic() >= deadline:
                failure = "Storage discovery timed out"
                break
            # The client does not automatically reconnect after a failed connection.
            self._library.omniClientReconnect(self._origin.encode())
        self.close()
        raise RuntimeError(failure)

    def _refresh(self) -> None:
        """Deliver a new snapshot to every active authentication handle.

        Raises:
            RuntimeError: The snapshot is invalid or refreshed delivery is rejected.
        """
        token, expiry = self._read_token()
        with self._lock:
            if token == self._token:
                return
            self._token, self._expiry = token, expiry
            handles = tuple(self._handles)
        for handle in handles:
            if not self._deliver(handle):
                raise RuntimeError("Storage client rejected refreshed token delivery")

    def _watch(self) -> None:
        """Cancel owned authentication if delivery or the credential source fails."""
        while not self._stop.wait(1):
            try:
                self._refresh()
            except Exception:
                # Native/parser errors can contain credentials. Only the fixed failure marker leaves this thread.
                self._stop.set()
                try:
                    (self._path.parent / ".worker-failed").touch(mode=0o600, exist_ok=True)
                finally:
                    with self._lock:
                        handles = tuple(self._handles)
                        self._handles.clear()
                        self._token = ""
                    for handle in handles:
                        self._library.omniClientAuthenticationCancel(handle)
                return

    def close(self) -> None:
        """Stop delivery and release the native registration before interpreter teardown."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=5)
        if self._discovery_request:
            self._library.omniClientStop(self._discovery_request)
            self._discovery_request = 0
        if self._registration is not None:
            self._library.omniClientUnregisterCallback(self._registration)
            self._registration = None
        self._token = ""


_sessions: dict[Path, _TokenFileSession] = {}
_sessions_lock = threading.Lock()


def _configure_storage_auth(library_path: Path) -> None:
    """Attach file-token delivery only when the caller explicitly configures it.

    Args:
        library_path: Native client library owned by this runtime.

    Raises:
        RuntimeError: The configured discovery origin, credential source or discovery result is invalid.
        OSError: The native library or one of its dependencies cannot be loaded.
        AttributeError: The native library does not provide the required public API.
    """
    path = os.environ.get("ISAACSIM_STORAGE_AUTH_FILE")
    if not path:
        return
    origin = os.environ.get("OMNI_STORAGE_DISCOVERY", "")
    parsed = urlsplit(origin)
    if (
        parsed.scheme != "https"
        or not parsed.hostname
        or parsed.username is not None
        or parsed.password is not None
        or parsed.path
        or parsed.query
        or parsed.fragment
    ):
        raise RuntimeError("Storage file credentials require a discovery origin")
    with _sessions_lock:
        key = library_path.resolve()
        if key in _sessions:
            return
        # Loading/registering a callback can initialize OmniClient. Defer automatic discovery until it has credentials.
        os.environ.pop("OMNI_STORAGE_DISCOVERY", None)
        try:
            library = ctypes.CDLL(str(key))
            session = _create_session(library, Path(path), origin)
            session.start()
            session.discover()
        finally:
            os.environ["OMNI_STORAGE_DISCOVERY"] = origin
        _sessions[key] = session
        atexit.register(session.close)


def _create_session(library: object, path: Path, origin: str) -> _TokenFileSession:
    """Bind the public native authentication and discovery ABI."""
    library.omniClientRegisterStorageAuthCallback.argtypes = [ctypes.c_void_p, _CALLBACK]
    library.omniClientRegisterStorageAuthCallback.restype = ctypes.c_uint32
    library.omniClientSetStorageAccessToken.argtypes = [ctypes.c_uint32, ctypes.c_char_p]
    library.omniClientSetStorageAccessToken.restype = ctypes.c_bool
    library.omniClientAuthenticationCancel.argtypes = [ctypes.c_uint32]
    library.omniClientAuthenticationCancel.restype = None
    library.omniClientUnregisterCallback.argtypes = [ctypes.c_uint32]
    library.omniClientUnregisterCallback.restype = None
    library.omniClientRegisterStorageFromDiscovery.argtypes = [ctypes.c_char_p, ctypes.c_void_p, _DISCOVERY_CALLBACK]
    library.omniClientRegisterStorageFromDiscovery.restype = ctypes.c_uint64
    library.omniClientStop.argtypes = [ctypes.c_uint64]
    library.omniClientStop.restype = None
    library.omniClientReconnect.argtypes = [ctypes.c_char_p]
    library.omniClientReconnect.restype = None
    return _TokenFileSession(library, path, origin)
