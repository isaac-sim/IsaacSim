# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Exercise worker isolation and cleanup without downloading remote assets."""

import asyncio
import sys
from pathlib import Path
from typing import Any
from unittest.mock import patch

import omni.kit.app
import omni.kit.test
from isaacsim.asset.retrieve import client
from usd_validation_nvidia import CategoryRuleRegistry, ProfileRegistry


class TestClient(omni.kit.test.AsyncTestCase):
    """Check failure propagation and process ownership in the interactive host."""

    async def test_host_does_not_expose_worker_packages(self) -> None:
        """Keep the bundled SimReady packages off the host's import path."""
        manager = omni.kit.app.get_app().get_extension_manager()
        root = Path(manager.get_extension_path(manager.get_enabled_extension_id("isaacsim.asset.retrieve")))
        bundle = (root / "pip_prebundle").resolve()
        self.assertTrue(bundle.is_dir())
        self.assertNotIn(bundle, {Path(path).resolve() for path in sys.path})
        for name, module in tuple(sys.modules.items()):
            if name == "simready" or name.startswith("simready."):
                filename = getattr(module, "__file__", None)
                if filename:
                    # The container deduplicates individual files across bundles with symlinks.
                    self.assertFalse(Path(filename).parent.resolve().is_relative_to(bundle), name)

    async def test_worker_failure_preserves_host_registries(self) -> None:
        """Report a worker failure without changing the host's validation registries."""
        rules = set(CategoryRuleRegistry().rules)
        profiles = list(ProfileRegistry().keys())
        # Profile syntax is rejected before the upstream API performs any I/O.
        with self.assertRaisesRegex(RuntimeError, "profile|Profile"):
            await client.fetch("unsupported-local-test://asset", "missing-version", timeout=60)
        self.assertEqual(rules, set(CategoryRuleRegistry().rules))
        self.assertEqual(profiles, list(ProfileRegistry().keys()))

    async def test_timeout_stops_worker(self) -> None:
        """Stop the worker and report the time limit when retrieval times out."""
        processes = []
        launch = client.asyncio.create_subprocess_exec

        async def record_process(*args: str, **kwargs: Any) -> asyncio.subprocess.Process:
            """Launch the worker and keep its process for inspection."""
            process = await launch(*args, **kwargs)
            processes.append(process)
            return process

        with patch.object(client.asyncio, "create_subprocess_exec", side_effect=record_process):
            with self.assertRaisesRegex(TimeoutError, "exceeded 0.001 seconds"):
                await client.fetch("unsupported-local-test://asset", timeout=0.001)
        self.assertEqual(len(processes), 1)
        self.assertIsNotNone(processes[0].returncode)

    async def test_cancellation_stops_worker(self) -> None:
        """Stop the worker when the calling task is cancelled."""
        processes = []
        launch = client.asyncio.create_subprocess_exec

        async def record_process(*args: str, **kwargs: Any) -> asyncio.subprocess.Process:
            """Launch the worker and keep its process for inspection."""
            process = await launch(*args, **kwargs)
            processes.append(process)
            return process

        with patch.object(client.asyncio, "create_subprocess_exec", side_effect=record_process):
            task = asyncio.create_task(client.fetch("unsupported-local-test://asset"))
            try:
                while not processes:
                    await asyncio.sleep(0)
                task.cancel()
                with self.assertRaises(asyncio.CancelledError):
                    await task
            finally:
                if not task.done():
                    task.cancel()
                    try:
                        await task
                    except asyncio.CancelledError:
                        pass
        self.assertIsNotNone(processes[0].returncode)
