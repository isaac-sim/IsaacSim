# SPDX-FileCopyrightText: Copyright (c) 2021-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Verifies that the cloud pip archive packages Azure, AWS, authentication, request, and platform-specific dependencies needed by the extension."""

import sys
import tempfile
from pathlib import Path

import omni.kit.app
import omni.kit.test


class TestPipArchive(omni.kit.test.AsyncTestCase):
    """TestPipArchive implementation."""

    async def test_startup_preserves_typing_extensions_classes(self) -> None:
        """Verify extension startup does not replace live typing_extensions classes."""
        import typing_extensions
        from omni.pip.cloud import Extension

        alias_type = typing_extensions.TypeAliasType
        alias_before = typing_extensions.TypeAliasType("AliasBefore", int)
        Extension().on_startup("omni.pip.cloud")
        alias_after = typing_extensions.TypeAliasType("AliasAfter", int)
        self.assertIs(typing_extensions.TypeAliasType, alias_type)
        self.assertIs(type(alias_after), type(alias_before))

    # import all packages to make sure dependencies were not missed
    async def test_import_all(self) -> None:
        """Verify import all."""
        # isort: off
        # Must be at the top so that dependencies later on work
        import typing_extensions

        if sys.platform == "win32":
            import pywintypes  # noqa: F401

        # isort: on
        import azure.core
        import azure.identity
        import azure.storage.blob
        import boto3
        import cryptography
        import isodate
        import msal
        import msal_extensions
        import portalocker
        import requests
        import requests_oauthlib
        import s3transfer

        self.assertIsNotNone(azure.identity)
        self.assertIsNotNone(azure.storage.blob)
        self.assertIsNotNone(boto3)
        self.assertIsNotNone(cryptography)
        self.assertIsNotNone(isodate)
        self.assertIsNotNone(requests)
        self.assertIsNotNone(requests_oauthlib)
        self.assertIsNotNone(s3transfer)
        self.assertIsNotNone(typing_extensions)
        self.assertIsNotNone(azure.core)
        self.assertIsNotNone(msal)
        self.assertIsNotNone(msal_extensions)
        self.assertIsNotNone(portalocker)

    async def test_windows_portalocker_lock(self) -> None:
        """Acquire and release a file lock with the trimmed Windows prebundle."""
        if sys.platform != "win32":
            self.skipTest("The Cloud pywin32 prebundle is Windows-only")

        import portalocker
        import pywintypes
        import win32con
        import win32file

        manager = omni.kit.app.get_app().get_extension_manager()
        prebundle = (Path(manager.get_extension_path_by_module("omni.pip.cloud")) / "pip_prebundle").resolve()
        for module in (portalocker, pywintypes, win32con, win32file):
            self.assertTrue(Path(module.__file__).resolve().is_relative_to(prebundle), module.__file__)
        self.assertFalse((prebundle / "pythonwin" / "scintilla.dll").exists())

        with tempfile.TemporaryDirectory() as directory:
            lock_path = Path(directory) / "cloud.lock"
            with portalocker.Lock(str(lock_path), mode="a+", timeout=1) as locked:
                locked.write("cloud")
            with portalocker.Lock(str(lock_path), mode="r+", timeout=1) as locked:
                self.assertEqual(locked.read(), "cloud")
