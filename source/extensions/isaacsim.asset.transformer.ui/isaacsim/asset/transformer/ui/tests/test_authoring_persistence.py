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

"""Remote persistence adapter regressions without writes to a real server."""

import hashlib
import tempfile
from pathlib import Path
from types import SimpleNamespace

import omni.kit.test
from isaacsim.asset.transformer.authoring.targeted_save import SaveConflictError
from isaacsim.asset.transformer.ui.persistence import AuthoringPersistenceBackend, OmniClientPersistenceBackend
from pxr import Sdf

_URL = "omniverse://unit.example/Assets/Robot/physics.usda"


class _FakeClient:
    """In-memory subset of omni.client with controllable access and failures.

    Args:
        content: Initial stored bytes.
    """

    Result = SimpleNamespace(OK=0, ERROR_ACCESS_DENIED=1, ERROR_CONNECTION=2)
    AccessFlags = SimpleNamespace(WRITE=2)

    def __init__(self, content: bytes = b"before") -> None:
        self.content = content
        self.writable = True
        self.write_result = self.Result.OK
        self.writes: list[tuple[str, bytes, str]] = []

    def read_file(self, url: str) -> tuple[int, str, memoryview]:
        """Read the current remote bytes.

        Args:
            url: Remote file URL.

        Returns:
            Result, version, and a byte buffer.
        """
        assert url == _URL
        return self.Result.OK, "version-1", memoryview(self.content)

    def stat(self, url: str) -> tuple[int, SimpleNamespace]:
        """Report current write policy.

        Args:
            url: Remote file URL.

        Returns:
            Result and access flags.
        """
        assert url == _URL
        return self.Result.OK, SimpleNamespace(access=self.AccessFlags.WRITE if self.writable else 0)

    def write_file_ex(self, url: str, contents: bytes, message: str) -> tuple[int, SimpleNamespace]:
        """Record a checkpointed write, optionally reporting failure afterward.

        Args:
            url: Remote file URL.
            contents: Replacement bytes.
            message: Checkpoint message.

        Returns:
            Result and response metadata.
        """
        self.writes.append((url, contents, message))
        self.content = contents
        return self.write_result, SimpleNamespace(version="version-2")


class TestAuthoringPersistence(omni.kit.test.AsyncTestCase):
    """Verify remote revision behavior and local fallback without a server."""

    async def setUp(self) -> None:
        """Create an opaque URL layer stand-in and a fake client."""
        super().setUp()
        self.layer = SimpleNamespace(identifier=_URL, realPath=_URL)
        self.client = _FakeClient()
        self.remote = OmniClientPersistenceBackend(self.client)

    def test_remote_read_and_checkpointed_replace(self) -> None:
        """The adapter reads exact bytes and rechecks them before writing."""
        self.assertEqual(self.remote.read_bytes(self.layer), b"before")
        self.assertTrue(self.remote.can_write(self.layer))
        digest = hashlib.sha256(b"before").hexdigest()
        self.remote.replace_if_revision(self.layer, digest, b"after")
        self.assertEqual(self.client.writes, [(_URL, b"after", "Asset Transformer targeted Save")])
        self.assertEqual(self.remote.read_bytes(self.layer), b"after")

    def test_stale_or_locked_remote_layer_never_writes(self) -> None:
        """A stale preview or missing write access fails before replacement."""
        digest = hashlib.sha256(b"before").hexdigest()
        self.client.content = b"someone else's edit"
        with self.assertRaisesRegex(SaveConflictError, "changed since review"):
            self.remote.replace_if_revision(self.layer, digest, b"after")
        self.assertEqual(self.client.writes, [])
        self.client.writable = False
        self.assertFalse(self.remote.can_write(self.layer))
        with self.assertRaises(PermissionError):
            self.remote.replace_if_revision(self.layer, hashlib.sha256(self.client.content).hexdigest(), b"after")
        self.assertEqual(self.client.writes, [])

    def test_write_error_after_bytes_land_is_reported_for_core_recovery(self) -> None:
        """A late provider error propagates while preserving readable output."""
        self.client.write_result = self.client.Result.ERROR_CONNECTION
        with self.assertRaises(OSError):
            self.remote.replace_if_revision(self.layer, hashlib.sha256(b"before").hexdigest(), b"after")
        self.assertEqual(self.remote.read_bytes(self.layer), b"after")

    def test_mixed_backend_keeps_local_file_writer(self) -> None:
        """Local layers still use the existing atomic persistence backend."""
        backend = AuthoringPersistenceBackend(remote=self.remote)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "local.usda"
            local = Sdf.Layer.CreateNew(str(path))
            path.write_bytes(b"before")
            self.assertEqual(backend.read_bytes(local), b"before")
            backend.replace_if_revision(local, hashlib.sha256(b"before").hexdigest(), b"after")
            self.assertEqual(path.read_bytes(), b"after")
        self.assertEqual(backend.read_bytes(self.layer), b"before")
