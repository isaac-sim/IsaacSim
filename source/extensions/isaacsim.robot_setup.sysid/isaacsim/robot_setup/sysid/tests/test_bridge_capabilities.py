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

# ruff: noqa: D101, D102

"""Optional runtime capabilities preserve existing support and fallback behavior."""

from __future__ import annotations

import omni.kit.test

from ..contracts import env_bridge


class BridgeCapabilitiesTests(omni.kit.test.AsyncTestCase):
    """Exercise optional callbacks without requiring every runtime to implement them."""

    async def test_absent_and_noncallable_capabilities_remain_unsupported(self) -> None:
        """Missing operations must stay optional, including noncallable sentinels."""
        self.assertTrue(hasattr(env_bridge, "BridgeCapabilities"))

        class Unsupported:
            request_stop = False
            cleanup_async = None

        capabilities = env_bridge.BridgeCapabilities.resolve(Unsupported())
        for name in ("validate_parameters", "configure_signals", "cleanup_async", "request_stop", "release_memory"):
            self.assertIsNone(getattr(capabilities, name))

    async def test_supported_capabilities_keep_bound_receiver_and_keywords(self) -> None:
        """Resolution retains the runtime receiver and existing keyword contracts."""
        self.assertTrue(hasattr(env_bridge, "BridgeCapabilities"))
        calls = []

        class Supported:
            def validate_parameter_entries(self, entries: list[object]) -> None:
                calls.append(("validate", entries))

            def configure_rollout_signals(self, *, torque: bool, end_effector_pose: bool, contact_force: bool) -> None:
                calls.append(("signals", torque, end_effector_pose, contact_force))

            async def cleanup_async(self, remove_clones: bool = True) -> None:
                calls.append(("cleanup", remove_clones))

            def request_stop(self) -> None:
                calls.append(("stop",))

            def release_rollout_memory(self) -> None:
                calls.append(("release",))

        capabilities = env_bridge.BridgeCapabilities.resolve(Supported())
        entries = []
        capabilities.validate_parameters(entries)
        capabilities.configure_signals(torque=True, end_effector_pose=False, contact_force=True)
        capabilities.request_stop()
        capabilities.release_memory()
        await capabilities.cleanup_async(remove_clones=False)
        self.assertEqual(
            calls, [("validate", entries), ("signals", True, False, True), ("stop",), ("release",), ("cleanup", False)]
        )
