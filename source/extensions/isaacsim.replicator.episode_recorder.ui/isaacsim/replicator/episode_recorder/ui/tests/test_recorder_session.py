# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Widget-free lifecycle regressions for the window-scoped recorder session owner."""

from __future__ import annotations

import asyncio
import tempfile
import threading
from pathlib import Path
from unittest.mock import AsyncMock, MagicMock, patch

import omni.kit.test
from isaacsim.replicator.episode_recorder import EpisodeRecorder, EpisodeReplayer, SessionEvents
from isaacsim.replicator.episode_recorder.ui._session import CaptureTargets, RecorderSession

_MODULE = "isaacsim.replicator.episode_recorder.ui._session"
_TARGETS = CaptureTargets(rigid_bodies={"Cube": "/World/Cube"})


class TestRecorderSession(omni.kit.test.AsyncTestCase):
    """Exercise resource ownership without constructing a panel or any widgets."""

    async def setUp(self) -> None:
        """Create a session owner and isolated native resource factories."""
        self._output_dir = tempfile.TemporaryDirectory(prefix="recorder_session_")
        self.addCleanup(self._output_dir.cleanup)
        self._recording_path = str(Path(self._output_dir.name) / "owner_test.hdf5")
        self.changed = MagicMock()
        self.recorded = MagicMock()
        self.started = MagicMock()
        self.stopped = MagicMock()
        self.failed = MagicMock()
        self.frame = MagicMock()
        self.session = RecorderSession(
            on_change=self.changed,
            on_recording=self.recorded,
            on_replay_started=self.started,
            on_replay_stopped=self.stopped,
            on_replay_error=self.failed,
            on_frame=self.frame,
        )
        self.recorder = MagicMock(spec=EpisodeRecorder)
        self.recorder.events = SessionEvents()
        self.recorder.open_session.return_value = self._recording_path
        self.player = MagicMock(spec=EpisodeReplayer)
        self.player.list_episodes.return_value = ["episode_00000"]
        self.player.num_frames.return_value = 4
        self.player.start_replay_async = AsyncMock()
        self.timeline = MagicMock()
        self.timeline.is_playing.return_value = False
        self.patches = [
            patch(f"{_MODULE}.EpisodeRecorder", return_value=self.recorder),
            patch(f"{_MODULE}.EpisodeReplayer", return_value=self.player),
            patch(f"{_MODULE}.TimelineDrivenEpisodeController"),
            patch(f"{_MODULE}.apply_session_injectors"),
            patch(f"{_MODULE}.os.path.isfile", return_value=True),
            patch(f"{_MODULE}.omni.timeline.get_timeline_interface", return_value=self.timeline),
        ]
        self.factories = [p.start() for p in self.patches]

    async def tearDown(self) -> None:
        """Retire all owned tasks before restoring native factories."""
        self.session.destroy()
        for _ in range(3):
            await asyncio.sleep(0)
        for p in reversed(self.patches):
            p.stop()

    def _open(self) -> None:
        """Open one fake native capture session through the real coordinator."""
        self.session.open_capture(
            self._output_dir.name, file_prefix="owner_test", targets=_TARGETS, auto_start_on_play=False
        )

    def _load(self) -> None:
        """Load replay metadata through the real coordinator."""
        self.session.load_replay(self._recording_path)

    def test_open_capture_owns_contributed_tracks_and_timeline_cleanup(self) -> None:
        """Capture initialization and idempotent close need no widget access."""
        self._open()
        self.assertIs(self.session.recorder, self.recorder)
        self.factories[3].assert_called_once_with(self.recorder)
        self.factories[2].return_value.enable.assert_called_once()
        self.assertEqual(len(self.recorder.events._episode_started), 1)
        self.assertEqual(self.session.close_capture(), [])
        self.assertIsNone(self.session.recorder)
        self.assertEqual(self.recorder.events._episode_started, [])
        self.recorder.close_session.assert_called_once()
        self.factories[2].return_value.disable.assert_called_once()
        self.session.close_capture()
        self.recorder.close_session.assert_called_once()

    def test_failed_capture_initialization_releases_partial_resources(self) -> None:
        """An injector, file-open, or timeline failure cannot retain a partial session."""
        for phase in ("injector", "open", "timeline"):
            with self.subTest(phase=phase):
                self.recorder.close_session.reset_mock()
                self.factories[3].side_effect = RuntimeError("injected failure") if phase == "injector" else None
                self.recorder.open_session.side_effect = RuntimeError("open failure") if phase == "open" else None
                self.factories[2].return_value.enable.side_effect = (
                    RuntimeError("timeline failure") if phase == "timeline" else None
                )
                with self.assertRaises(RuntimeError):
                    self._open()
                self.assertIsNone(self.session.recorder)
                self.assertIsNone(self.session.timeline_controller)
                self.assertEqual(self.recorder.events._episode_started, [])
                self.recorder.close_session.assert_called_once()

    def test_failed_second_event_subscription_unsubscribes_the_first(self) -> None:
        """A partially installed observer cannot survive failed session setup."""
        with patch.object(self.recorder.events, "add_episode_ended", side_effect=RuntimeError("subscribe failed")):
            with self.assertRaisesRegex(RuntimeError, "subscribe failed"):
                self._open()
        self.assertEqual(self.recorder.events._episode_started, [])
        self.assertIsNone(self.session.recorder)
        self.recorder.close_session.assert_called_once()

    async def test_old_recording_events_cannot_update_a_replacement_session(self) -> None:
        """Queued and already-in-flight callbacks retain their original recorder identity."""
        self._open()
        old_callback = self.recorder.events._episode_started[0]
        old_callback(0)
        self.session.close_capture()
        replacement = MagicMock(spec=EpisodeRecorder)
        replacement.events = SessionEvents()
        self.factories[0].return_value = replacement
        self._open()
        old_callback(1)
        await asyncio.sleep(0)
        self.recorded.assert_not_called()
        self.assertEqual(self.session.episode_count, 0)
        replacement.events._fire_episode_started(0)
        await asyncio.sleep(0)
        self.recorded.assert_called_once_with(True, False)
        self.assertEqual(self.session.episode_count, 1)

    async def test_worker_events_are_delivered_on_the_owner_thread(self) -> None:
        """Workers with their own event loops still target the application's creating loop."""
        thread = threading.get_ident()
        deliveries = []
        self.session._on_recording = lambda *_: deliveries.append(threading.get_ident())

        def worker() -> None:
            async def emit() -> None:
                self.session.notify_recording(True)

            asyncio.run(emit())

        await asyncio.to_thread(worker)
        await asyncio.sleep(0)
        self.assertEqual(deliveries, [thread])
        self.assertEqual(self.session.episode_count, 1)

    async def test_destroy_discards_already_queued_events(self) -> None:
        """Teardown detaches callbacks even when a worker has already queued delivery."""
        self.session.notify_recording(True)
        self.session.destroy()
        await asyncio.sleep(0)
        self.recorded.assert_not_called()
        self.assertEqual(self.session.episode_count, 0)
        with self.assertRaisesRegex(RuntimeError, "window has closed"):
            self._open()

    def test_cleanup_continues_after_timeline_and_recorder_errors(self) -> None:
        """All owned handles are cleared even when native cleanup reports failures."""
        self._open()
        self.factories[2].return_value.disable.side_effect = RuntimeError("timeline cleanup")
        self.recorder.close_session.side_effect = RuntimeError("file cleanup")
        errors = self.session.close_capture()
        self.assertEqual(errors, ["timeline cleanup", "file cleanup"])
        self.assertIsNone(self.session.recorder)
        self.assertIsNone(self.session.timeline_controller)
        self.assertEqual(self.recorder.events._episode_started, [])

    def test_failed_replay_metadata_load_closes_the_candidate_reader(self) -> None:
        """A broken or empty recording cannot leave an open reader behind."""
        for result in (RuntimeError("metadata error"), []):
            with self.subTest(result=str(result)):
                self.player.close.reset_mock()
                self.player.list_episodes.side_effect = result if isinstance(result, Exception) else None
                self.player.list_episodes.return_value = result
                with self.assertRaises((ValueError, RuntimeError)):
                    self._load()
                self.player.close.assert_called_once()
                self.assertIsNone(self.session.replayer)
                self.assertEqual(self.session.replay_episodes, [])

    async def test_prepare_locks_capture_and_cancellation_before_execution_unlocks(self) -> None:
        """Stop can cancel a not-yet-started task without leaking a permanent busy state."""
        self._load()
        self.session.start_replay(0, seek_timeline=False)
        self.assertTrue(self.session.replay_preparing)
        with self.assertRaisesRegex(ValueError, "Stop replay"):
            self._open()
        self.session.stop_replay()
        with self.assertRaisesRegex(ValueError, "cleanup"):
            self.session.start_replay(0, seek_timeline=False)
        for _ in range(3):
            await asyncio.sleep(0)
        self.assertFalse(self.session.replay_busy)
        self.player.start_replay_async.assert_not_awaited()
        self.session.start_replay(0, seek_timeline=False)
        await self.session.replay_start_task
        self.assertTrue(self.session.replay_attached)
        self.started.assert_called_once()

    async def test_cancelled_completion_and_old_callbacks_cannot_attach_a_new_player(self) -> None:
        """Even a cancellation-suppressing backend cannot publish obsolete completion."""
        entered, release = asyncio.Event(), asyncio.Event()
        callbacks = {}

        async def slow_start(**kwargs: object) -> None:
            callbacks.update(kwargs)
            entered.set()
            try:
                await release.wait()
            except asyncio.CancelledError:
                await release.wait()

        self.player.start_replay_async.side_effect = slow_start
        self._load()
        self.session.start_replay(0, seek_timeline=False)
        task = self.session.replay_start_task
        await entered.wait()
        self.session.close_replay()
        replacement = MagicMock(spec=EpisodeReplayer)
        replacement.list_episodes.return_value = ["episode_00001"]
        replacement.num_frames.return_value = 3
        self.factories[1].return_value = replacement
        self._load()
        callbacks["on_applied"](2)
        callbacks["on_finished"]()
        self.frame.assert_not_called()
        replacement.stop_replay.assert_not_called()
        release.set()
        await task
        await asyncio.sleep(0)
        self.assertIs(self.session.replayer, replacement)
        self.assertFalse(self.session.replay_attached)
        self.started.assert_not_called()
        self.player.stop_replay.assert_called_once()

    async def test_prepare_failure_releases_partial_binding_and_reports_error(self) -> None:
        """A failed start returns to an idle loaded session with an explicit error."""
        self.player.start_replay_async.side_effect = RuntimeError("bind failed")
        self._load()
        self.session.start_replay(0, seek_timeline=True)
        await self.session.replay_start_task
        self.assertFalse(self.session.replay_busy)
        self.player.stop_replay.assert_called_once()
        self.failed.assert_called_once_with("bind failed")

    async def test_capture_prevents_replay_and_close_is_idempotent(self) -> None:
        """Capture and replay cannot own the scene concurrently through direct calls."""
        self._load()
        self._open()
        with self.assertRaisesRegex(ValueError, "Close the recording session"):
            self.session.start_replay(0, seek_timeline=True)
        with self.assertRaisesRegex(ValueError, "Close the recording session"):
            self._load()
        self.session.destroy()
        self.session.destroy()
        self.recorder.close_session.assert_called_once()
        self.player.close.assert_called_once()
