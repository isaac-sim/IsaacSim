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

"""Kit-side persistence for opaque USD layer URLs.

The portable authoring core owns image construction, revision review, write
ordering, readback, and recovery. This adapter supplies the host's storage
operations without importing Kit or omni.client into that core.
"""

from __future__ import annotations

import hashlib
from typing import TYPE_CHECKING, Any
from urllib.parse import urlsplit

import omni.client
from isaacsim.asset.transformer.authoring.targeted_save import (
    LocalPersistenceBackend,
    SaveConflictError,
)

if TYPE_CHECKING:
    from pxr import Sdf

__all__ = ["OmniClientPersistenceBackend", "AuthoringPersistenceBackend"]


def _remote_url(layer: Sdf.Layer) -> str:
    """Return an opaque remote URL or an empty string for a local layer.

    Args:
        layer: USD layer whose identifier carries its durable location.

    Returns:
        Remote URL, or an empty string for a local path.
    """
    identifier = layer.identifier
    scheme = urlsplit(identifier).scheme.lower()
    return identifier if scheme and scheme != "file" and "://" in identifier else ""


class OmniClientPersistenceBackend:
    """Read and checkpoint remote layers through the initialized Kit client.

    The Python client exposes no conditional/versioned write. A byte digest is
    rechecked immediately before each write and the core verifies its readback,
    but another writer can race between those two remote operations.

    Args:
        client: Optional omni.client-compatible module for tests.
    """

    def __init__(self, client: Any = None) -> None:
        self._client = client if client is not None else omni.client

    def read_bytes(self, layer: Sdf.Layer) -> bytes:
        """Read the exact durable image of one remote layer.

        Args:
            layer: Remote USD layer.

        Returns:
            Exact stored bytes.
        """
        url = _remote_url(layer)
        if not url:
            raise SaveConflictError(f"Layer has no remote URL: {layer.identifier}")
        result, _version, content = self._client.read_file(url)
        if result != self._client.Result.OK or content is None:
            raise SaveConflictError(f"Could not read remote layer {url}: {result}")
        return memoryview(content).tobytes()

    def can_write(self, layer: Sdf.Layer) -> bool:
        """Check current remote access flags without writing.

        Args:
            layer: Remote USD layer.

        Returns:
            Whether the provider reports write access.
        """
        url = _remote_url(layer)
        if not url:
            return False
        result, entry = self._client.stat(url)
        if result == self._client.Result.ERROR_ACCESS_DENIED:
            return False
        if result != self._client.Result.OK or entry is None:
            raise SaveConflictError(f"Could not inspect remote layer {url}: {result}")
        return bool(entry.access & self._client.AccessFlags.WRITE)

    def replace_if_revision(self, layer: Sdf.Layer, expected_digest: str, contents: bytes) -> None:
        """Recheck remote bytes, then write a checkpointed replacement.

        Args:
            layer: Remote USD layer.
            expected_digest: Reviewed SHA-256 of its stored bytes.
            contents: Complete replacement image.
        """
        url = _remote_url(layer)
        if not self.can_write(layer):
            raise PermissionError(f"Remote layer is not writable: {url}")
        if hashlib.sha256(self.read_bytes(layer)).hexdigest() != expected_digest:
            raise SaveConflictError(f"Remote layer changed since review: {url}")
        result, _info = self._client.write_file_ex(url, contents, "Asset Transformer targeted Save")
        if result != self._client.Result.OK:
            raise OSError(f"Could not write remote layer {url}: {result}")


class AuthoringPersistenceBackend:
    """Keep local atomic writes and route remote URLs through omni.client.

    Args:
        remote: Optional remote provider for tests.
    """

    def __init__(self, *, remote: OmniClientPersistenceBackend | None = None) -> None:
        self._local = LocalPersistenceBackend()
        self._remote = remote if remote is not None else OmniClientPersistenceBackend()

    def _backend(self, layer: Sdf.Layer) -> LocalPersistenceBackend | OmniClientPersistenceBackend:
        """Select storage by the layer's opaque identifier.

        Args:
            layer: Layer to access.

        Returns:
            Local or remote storage provider.
        """
        return self._remote if _remote_url(layer) else self._local

    def read_bytes(self, layer: Sdf.Layer) -> bytes:
        """Read a local or remote persisted layer.

        Args:
            layer: Persisted layer.

        Returns:
            Exact stored bytes.
        """
        return self._backend(layer).read_bytes(layer)

    def can_write(self, layer: Sdf.Layer) -> bool:
        """Check the selected storage provider's write policy.

        Args:
            layer: Persisted layer.

        Returns:
            Whether replacement is currently permitted.
        """
        return self._backend(layer).can_write(layer)

    def replace_if_revision(self, layer: Sdf.Layer, expected_digest: str, contents: bytes) -> None:
        """Replace one reviewed image through the selected provider.

        Args:
            layer: Persisted layer.
            expected_digest: Reviewed SHA-256 revision.
            contents: Complete replacement bytes.
        """
        self._backend(layer).replace_if_revision(layer, expected_digest, contents)
