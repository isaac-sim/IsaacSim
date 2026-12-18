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

"""Interactive Save dispatch and lifecycle regression tests."""

import asyncio
from unittest.mock import AsyncMock, Mock, patch

import omni.kit.test
from isaacsim.gui.menu.save_dispatch import (
    clear_save_handler,
    dispatch_save,
    register_save_handler,
)


class TestSaveDispatch(omni.kit.test.AsyncTestCase):
    """Keep native saves single-dispatch and handler failures non-destructive."""

    def setUp(self) -> None:
        """Isolate the interactive handler registry."""
        clear_save_handler()
        self.native = Mock()

    def tearDown(self) -> None:
        """Release callback references after each case."""
        clear_save_handler()

    def test_native_fallback_and_release(self) -> None:
        """No owner and a declining owner each invoke native Save exactly once."""
        dispatch_save(self.native)
        self.native.assert_called_once_with()
        self.native.reset_mock()
        handler = Mock(return_value=False)
        release = register_save_handler(handler)
        dispatch_save(self.native)
        handler.assert_called_once_with()
        self.native.assert_called_once_with()
        release()
        release()
        dispatch_save(self.native)
        self.assertEqual(self.native.call_count, 2)
        handler.assert_called_once_with()

    def test_consumed_and_repeated_review(self) -> None:
        """The owner receives repeated keys without dispatching native Save."""
        handler = Mock(return_value=True)
        register_save_handler(handler)
        dispatch_save(self.native)
        dispatch_save(self.native)
        self.assertEqual(handler.call_count, 2)
        self.native.assert_not_called()

    def test_failure_or_invalid_return_never_saves(self) -> None:
        """A broken owner cannot fall through and serialize deferred changes."""
        release = register_save_handler(Mock(side_effect=RuntimeError("failed review")))
        with self.assertRaisesRegex(RuntimeError, "failed review"):
            dispatch_save(self.native)
        release()
        register_save_handler(Mock(return_value=None))
        with self.assertRaisesRegex(TypeError, "boolean"):
            dispatch_save(self.native)
        self.native.assert_not_called()

    def test_reentrant_dispatch_is_consumed(self) -> None:
        """Prevent recursive adapter dispatch from writing twice."""

        def handler() -> bool:
            dispatch_save(self.native)
            return False

        register_save_handler(handler)
        dispatch_save(self.native)
        self.native.assert_called_once_with()

    def test_shutdown_and_old_release_do_not_remove_new_owner(self) -> None:
        """Old lifecycle tokens cannot release a replacement registration."""
        handler = Mock(return_value=True)
        old_release = register_save_handler(handler)
        with self.assertRaisesRegex(RuntimeError, "already"):
            register_save_handler(handler)
        clear_save_handler()
        register_save_handler(handler)
        old_release()
        dispatch_save(self.native)
        handler.assert_called_once_with()
        self.native.assert_not_called()

    def test_shared_kit_save_hook_preserves_native_arguments_and_restores_on_release(self) -> None:
        """Direct-layer fallback retains Kit options, and unloading restores its method."""
        from omni.kit.window.file.file_window import DialogOptions, FileUtils

        with patch.object(FileUtils, "save", autospec=True) as native:
            handler = Mock(return_value=False)
            release = register_save_handler(Mock(), file_save_handler=handler)
            instance = Mock()
            options = DialogOptions.FORCE
            FileUtils.save(instance, None, False)
            self.assertFalse(handler.call_args.args[1])
            native.assert_called_once_with(instance, None, False)
            FileUtils.save(instance, None, False, options)
            self.assertEqual(handler.call_count, 1)
            native.assert_called_with(instance, None, False, options)
            release()
            self.assertIs(FileUtils.save, native)

    def test_shared_kit_save_hook_never_falls_back_after_handler_failure(self) -> None:
        """A failed review cannot become an unreviewed native save."""
        from omni.kit.window.file.file_window import FileUtils

        with patch.object(FileUtils, "save", autospec=True) as native:
            release = register_save_handler(Mock(), file_save_handler=Mock(side_effect=RuntimeError("review failed")))
            try:
                with self.assertRaisesRegex(RuntimeError, "review failed"):
                    FileUtils.save(Mock(), Mock(), allow_skip_sublayers=True)
                native.assert_not_called()
            finally:
                release()

    async def test_native_completion_waits_for_hook_and_deduplicates_callbacks(self) -> None:
        """Wait until post-save work finishes before resuming a transition exactly once."""
        from omni.kit.window.file.file_window import FileUtils

        captured = []
        ready = asyncio.get_running_loop().create_future()
        events = []

        async def hook(result: bool, message: str) -> None:
            events.append(("validation", result))
            await ready
            events.append(("report", result))

        with patch.object(FileUtils, "save", autospec=True) as native:
            release = register_save_handler(
                Mock(), file_save_handler=lambda save, awaiting: captured.append(save) or True
            )
            continued = Mock(side_effect=lambda *args: events.append(("continued", args[0])))
            try:
                FileUtils.save(Mock(), continued, True)
                captured[0](after_save=hook)
                done = native.call_args.args[1]
                done(True, "saved")
                done(False, "duplicate failure")
                done(True, "duplicate success")
                await asyncio.sleep(0)
                await asyncio.sleep(0)
                continued.assert_not_called()
                ready.set_result(None)
                for _ in range(6):
                    await asyncio.sleep(0)
                continued.assert_called_once_with(True, "saved")
                self.assertEqual([("validation", True), ("report", True), ("continued", True)], events)
            finally:
                release()

    async def test_failed_native_completion_runs_cleanup_without_transition(self) -> None:
        """Deliver failed completion to cleanup while preserving the native no-transition guard."""
        from omni.kit.window.file.file_window import FileUtils

        captured = []
        with patch.object(FileUtils, "save", autospec=True) as native:
            release = register_save_handler(
                Mock(), file_save_handler=lambda save, awaiting: captured.append(save) or True
            )
            try:
                continued = Mock()
                hook = AsyncMock()
                FileUtils.save(Mock(), continued, True)
                captured[0](after_save=hook)
                done = native.call_args.args[1]
                done(False, "disk failure")
                done(True, "duplicate")
                for _ in range(6):
                    await asyncio.sleep(0)
                hook.assert_awaited_once_with(False, "disk failure")
                continued.assert_not_called()
            finally:
                release()

    async def test_hook_failure_preserves_successful_save_transition(self) -> None:
        """A worker failure cannot undo native persistence or strand a successful transition."""
        from omni.kit.window.file.file_window import FileUtils

        captured = []
        with patch.object(FileUtils, "save", autospec=True) as native:
            release = register_save_handler(
                Mock(), file_save_handler=lambda save, awaiting: captured.append(save) or True
            )
            try:
                continued = Mock()
                FileUtils.save(Mock(), continued, True)
                captured[0](after_save=AsyncMock(side_effect=RuntimeError("worker failed")))
                native.call_args.args[1](True, "saved")
                for _ in range(6):
                    await asyncio.sleep(0)
                continued.assert_called_once_with(True, "saved")
            finally:
                release()

    async def test_release_cancels_pending_post_save_work(self) -> None:
        """Unloading the save owner cancels its worker hook and suppresses its stale transition."""
        from omni.kit.window.file.file_window import FileUtils

        captured = []
        pending = asyncio.get_running_loop().create_future()
        with patch.object(FileUtils, "save", autospec=True) as native:
            release = register_save_handler(
                Mock(), file_save_handler=lambda save, awaiting: captured.append(save) or True
            )
            continued = Mock()
            FileUtils.save(Mock(), continued, True)
            captured[0](after_save=lambda result, message: pending)
            native.call_args.args[1](True, "saved")
            await asyncio.sleep(0)
            await asyncio.sleep(0)
            release()
            for _ in range(4):
                await asyncio.sleep(0)
            self.assertTrue(pending.cancelled())
            continued.assert_not_called()
