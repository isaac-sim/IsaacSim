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

"""Explicit, non-interactive Storage sessions backed by a rotating private token file."""

from __future__ import annotations

import base64
import json
import math
import threading
import time
import tomllib
from pathlib import Path
from typing import Any
from urllib.parse import urlsplit


def _server_url(value: str) -> str:
    """Accept only an HTTPS server origin, with no credentials or URL suffix."""
    parsed = urlsplit(value)
    if (
        parsed.scheme != "https"
        or not parsed.hostname
        or parsed.username is not None
        or parsed.password is not None
        or parsed.path not in ("", "/")
        or parsed.query
        or parsed.fragment
    ):
        raise ValueError("Storage authentication requires an HTTPS server origin")
    return f"https://{parsed.netloc.lower()}"


class StorageSession:
    """Keep authentication and discovery registrations alive for a Storage session.

    Args:
        auth_file: Private TOML file containing an atomically replaced access token.
        auth_host: Server origin allowed to receive the access token.
        discovery_url: Storage discovery server origin.

    Example:

    .. code-block:: python

        from pathlib import Path

        from isaacsim.storage.native.impl.storage_session import StorageSession

        session = StorageSession(
            Path("storage-session.toml"),
            "https://storage.example.com",
            "https://storage.example.com",
        )
    """

    def __init__(self, auth_file: Path, auth_host: str, discovery_url: str) -> None:
        self._auth_file = auth_file
        self._auth_host = auth_host
        self._discovery_url = discovery_url
        self._auth_registration = None
        self._discovery_request = None
        self._handles: set[int] = set()
        self._token = ""
        self._expiry = 0.0
        self._stop = threading.Event()
        self._thread = None
        self._lock = threading.RLock()

    def _read_token(self) -> tuple[str, float]:
        """Read an atomic token snapshot and reject credentials near expiration."""
        try:
            with self._auth_file.open("rb") as stream:
                token = tomllib.load(stream)[_server_url(self._auth_host)]["accessToken"]
            payload = token.split(".")[1]
            claims = json.loads(base64.urlsafe_b64decode(payload + "=" * (-len(payload) % 4)))
            expiry = float(claims["exp"])
            if not math.isfinite(expiry) or expiry - time.time() <= 120:
                raise ValueError
            return token, expiry
        except (OSError, ValueError, TypeError, KeyError, IndexError, AttributeError):
            raise RuntimeError("Cannot load a valid configured Storage access token") from None

    def _refresh(self, client: Any) -> None:
        """Push each new credential snapshot into the running client instance."""
        token, expiry = self._read_token()
        with self._lock:
            if token == self._token:
                return
            self._token, self._expiry = token, expiry
            handles = tuple(self._handles)
        for handle in handles:
            if not self._deliver(client, handle):
                raise RuntimeError("Storage client rejected refreshed token delivery")

    def _deliver(self, client: Any, handle: int) -> bool:
        """Deliver the latest snapshot without holding Python locks across client calls."""
        while True:
            with self._lock:
                token, expiry = self._token, self._expiry
            if self._stop.is_set() or expiry - time.time() <= 120:
                client.authentication_cancel(handle)
                return True
            if not client.set_storage_access_token(handle, token):
                return False
            with self._lock:
                if token == self._token and not self._stop.is_set():
                    return True

    def _watch(self, client: Any) -> None:
        """Fail closed and notify the supervisor when credential delivery fails."""
        while not self._stop.wait(1):
            try:
                self._refresh(client)
            except Exception:
                self._stop.set()
                try:
                    (self._auth_file.parent / ".worker-failed").touch(mode=0o600, exist_ok=True)
                finally:
                    with self._lock:
                        handles = tuple(self._handles)
                        self._handles.clear()
                        self._token = ""
                    for handle in handles:
                        client.authentication_cancel(handle)
                return

    def start(self, client: Any, *, timeout: float = 60.0) -> None:
        """Authenticate discovery before asset requests, or raise on failure.

        Args:
            client: Initialized Omniverse client module.
            timeout: Maximum time to wait for discovery registration.

        Raises:
            ValueError: Authentication and discovery origins are invalid or differ.
            RuntimeError: The configured token or discovery registration fails.

        Example:

        .. code-block:: python

            import omni.client

            session.start(omni.client)
        """
        auth_host = _server_url(self._auth_host)
        discovery_url = _server_url(self._discovery_url)
        if discovery_url != auth_host:
            raise ValueError("Storage discovery and authentication origins must match")
        self._token, self._expiry = self._read_token()

        def authenticate(auth_handle: int, server: str) -> bool:
            try:
                if _server_url(server) != auth_host:
                    return False
            except ValueError:
                return False
            try:
                with self._lock:
                    self._handles.add(auth_handle)
                if not self._deliver(client, auth_handle):
                    raise RuntimeError("Storage client rejected token delivery")
            except Exception:
                self._stop.set()
                try:
                    (self._auth_file.parent / ".worker-failed").touch(mode=0o600, exist_ok=True)
                    client.authentication_cancel(auth_handle)
                except Exception:
                    pass
            return True

        finished = threading.Event()
        results = []

        def registered(result: Any, addresses: list[str]) -> None:
            results.append(result)
            finished.set()

        self._auth_registration = client.register_storage_auth_callback(authenticate)
        try:
            self._discovery_request = client.register_storage_from_discovery_with_callback(discovery_url, registered)
            if not finished.wait(timeout):
                raise RuntimeError("Storage discovery timed out")
            if results[0] != client.Result.OK:
                raise RuntimeError(f"Storage discovery failed: {results[0]}")
            self._thread = threading.Thread(
                target=self._watch, args=(client,), daemon=True, name="storage-token-delivery"
            )
            self._thread.start()
        except Exception:
            self.close()
            raise

    def close(self) -> None:
        """Release registrations after token delivery has stopped.

        Raises:
            RuntimeError: Delivery remains active, with registrations retained for safe cleanup.

        Example:

        .. code-block:: python

            session.close()
        """
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=5)
            if self._thread.is_alive():
                try:
                    (self._auth_file.parent / ".worker-failed").touch(mode=0o600, exist_ok=True)
                except OSError:
                    raise RuntimeError(
                        "Storage token delivery did not stop and failure signaling was unavailable; registrations retained"
                    ) from None
                raise RuntimeError("Storage token delivery did not stop; registrations retained") from None
        if self._discovery_request is not None:
            self._discovery_request.stop()
            self._discovery_request = None
        self._auth_registration = None
        self._token = ""
