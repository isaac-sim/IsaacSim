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

"""Window-scoped recording and replay coordination without widget dependencies."""

from __future__ import annotations

import asyncio
import glob
import os
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field

import carb
import omni.timeline
import omni.usd
from isaacsim.replicator.episode_recorder import (
    ArticulationRecordable,
    EpisodeRecorder,
    EpisodeReplayer,
    ReplayPolicy,
    RigidBodyRecordable,
    SamplingConfig,
    TimelineDrivenEpisodeController,
    XformRecordable,
    apply_session_injectors,
    dispatch_episode_command,
    target_discovery,
)


@dataclass(frozen=True)
class CaptureTargets:
    """Named physical targets selected for a recording session."""

    articulations: Mapping[str, str] = field(default_factory=dict)
    rigid_bodies: Mapping[str, str] = field(default_factory=dict)
    xforms: Mapping[str, str] = field(default_factory=dict)

    @property
    def empty(self) -> bool:
        """Return whether no target is selected."""
        return not (self.articulations or self.rigid_bodies or self.xforms)


def discover_targets(root: str) -> CaptureTargets:
    """Find targets and assign unique recording-group names across all categories."""
    arts = target_discovery.discover_articulations_under(root)
    raw_rigids = target_discovery.discover_rigid_bodies_under(root, exclude_articulation_descendants=True)
    raw_xforms = target_discovery.discover_xforms_under(
        root, include_articulations=False, include_rigid_bodies=False, exclude_articulation_descendants=True
    )
    used_names = set(arts)
    rigids = {target_discovery.assign_unique_name(name, used_names): path for name, path in raw_rigids.items()}
    existing_paths = set(arts.values()) | set(rigids.values())
    xforms = {
        target_discovery.assign_unique_name(name, used_names): path
        for name, path in raw_xforms.items()
        if path not in existing_paths
    }
    return CaptureTargets(arts, rigids, xforms)


class RecorderSession:
    """Own recording resources and asynchronous replay for one window.

    Lifecycle operations run on the creating application thread. Episode events
    may arrive on worker threads and are delivered on the creating event loop.
    Closed or replaced sessions cannot deliver stale events. Core recorder and
    replayer classes retain file I/O, sampling, and USD binding responsibilities.

    Args:
        on_change: Refresh controls after resource or preparation-state changes.
        on_recording: Present an episode event and its previous recording state.
        on_replay_started: Present successful replay attachment.
        on_replay_stopped: Present the stop reason and prior attachment state.
        on_replay_error: Present an asynchronous start failure.
        on_frame: Present an applied replay frame.
    """

    def __init__(
        self,
        *,
        on_change: Callable[[], None] | None = None,
        on_recording: Callable[[bool, bool], None] | None = None,
        on_replay_started: Callable[[], None] | None = None,
        on_replay_stopped: Callable[[str, bool], None] | None = None,
        on_replay_error: Callable[[str], None] | None = None,
        on_frame: Callable[[int], None] | None = None,
    ) -> None:
        self.recorder: EpisodeRecorder | None = None
        self.timeline_controller: TimelineDrivenEpisodeController | None = None
        self.replayer: EpisodeReplayer | None = None
        self.replay_episodes: list[str] = []
        self.replay_frame_counts: list[int] = []
        self.replay_attached = False
        self.replay_active_episode: int | None = None
        self.replay_start_task: asyncio.Task | None = None
        self.was_recording = False
        self.episode_count = 0
        self.closed = False
        self._loop = asyncio.get_event_loop()
        self._capture_generation = 0
        self._replay_generation = 0
        self._event_subs: list[Callable[[], None]] = []
        self._retiring_tasks: set[asyncio.Task] = set()
        self._on_change = on_change
        self._on_recording = on_recording
        self._on_replay_started = on_replay_started
        self._on_replay_stopped = on_replay_stopped
        self._on_replay_error = on_replay_error
        self._on_frame = on_frame

    @property
    def replay_preparing(self) -> bool:
        """Return whether replay preparation or its cancelled cleanup is pending."""
        return bool(self._retiring_tasks) or (self.replay_start_task is not None and not self.replay_start_task.done())

    @property
    def replay_busy(self) -> bool:
        """Return whether replay owns the scene or is preparing or cleaning up."""
        return self.replay_attached or self.replay_preparing

    def _changed(self) -> None:
        """Notify the view while this owner remains alive."""
        if not self.closed and self._on_change is not None:
            self._on_change()

    def _require_open(self) -> None:
        """Reject resource creation after window teardown."""
        if self.closed:
            raise RuntimeError("The recorder window has closed.")

    def open_capture(
        self,
        output_dir: str,
        *,
        file_prefix: str,
        targets: CaptureTargets,
        auto_start_on_play: bool,
        pose_backend: str = "usd",
    ) -> str:
        """Open selected tracks, contributed inputs, and timeline control as one operation.

        Raises:
            ValueError: If no targets are selected or capture conflicts with replay.
            RuntimeError: If a session is already open or resource preparation fails.
        """
        self._require_open()
        if self.recorder is not None:
            raise RuntimeError("A recording session is already open.")
        if self.replay_busy:
            raise ValueError("Stop replay and wait for cleanup before opening a recording session.")
        if targets.empty:
            raise ValueError("Nothing selected - click Discover and tick at least one target.")
        self._capture_generation += 1
        self.was_recording = False
        self.episode_count = 0
        try:
            recorder = EpisodeRecorder(
                output_dir, file_prefix=file_prefix, sampling=SamplingConfig(), pose_backend=pose_backend
            )
            self.recorder = recorder
            for track_type, paths in (
                (ArticulationRecordable, targets.articulations),
                (XformRecordable, targets.xforms),
                (RigidBodyRecordable, targets.rigid_bodies),
            ):
                for name, path in paths.items():
                    recorder.add(track_type(group=f"state/{name}", prim_path=path))
            apply_session_injectors(recorder)
            path = recorder.open_session()
            generation = self._capture_generation
            self._event_subs.append(
                recorder.events.add_episode_started(lambda _idx: self._queue_recording(True, recorder, generation))
            )
            self._event_subs.append(
                recorder.events.add_episode_ended(
                    lambda _idx, _success, _frames: self._queue_recording(False, recorder, generation)
                )
            )
            self.timeline_controller = TimelineDrivenEpisodeController(recorder, auto_start_on_play=auto_start_on_play)
            self.timeline_controller.enable()
        except Exception:
            self.close_capture()
            raise
        self._changed()
        return path

    def notify_recording(self, started: bool) -> None:
        """Marshal an episode event to the owning loop, discarding obsolete deliveries."""
        self._queue_recording(started, self.recorder, self._capture_generation)

    def _queue_recording(self, started: bool, recorder: EpisodeRecorder | None, generation: int) -> None:
        """Deliver only events belonging to the original recorder and generation."""

        def deliver() -> None:
            if self.closed or generation != self._capture_generation or self.recorder is not recorder:
                return
            previous = self.was_recording
            if started:
                self.episode_count += 1
            self.was_recording = started
            if self._on_recording is not None:
                self._on_recording(started, previous)

        if not self.closed and not self._loop.is_closed():
            self._loop.call_soon_threadsafe(deliver)

    def toggle_episode(self, *, auto_start_on_play: bool) -> bool:
        """Toggle capture; return whether startup is waiting for a physics step."""
        self._require_open()
        recorder = self.recorder
        if recorder is None:
            raise ValueError("Open a session first.")
        if recorder.is_recording:
            dispatch_episode_command("end", session_id=recorder.session_id, success=True)
            return False
        timeline = omni.timeline.get_timeline_interface()
        if not timeline.is_playing():
            timeline.play()
            if auto_start_on_play:
                return True
        dispatch_episode_command("start", session_id=recorder.session_id)
        return False

    def set_auto_start(self, value: bool) -> None:
        """Update active timeline control without reopening the recording file."""
        if self.timeline_controller is not None:
            self.timeline_controller.set_auto_start_on_play(value)

    def close_capture(self) -> list[str]:
        """Release event observers and timeline control, then flush and close the recorder."""
        self._capture_generation += 1
        errors = []
        for unsubscribe in self._event_subs:
            try:
                unsubscribe()
            except Exception as exc:
                carb.log_warn(f"[EpisodeRecorder][UI] recorder event unsubscribe raised: {exc}")
                errors.append(str(exc))
        self._event_subs.clear()
        if self.timeline_controller is not None:
            try:
                self.timeline_controller.disable()
            except Exception as exc:
                carb.log_warn(f"[EpisodeRecorder][UI] timeline_controller.disable raised: {exc}")
                errors.append(str(exc))
            self.timeline_controller = None
        if self.recorder is not None:
            try:
                self.recorder.close_session()
            except Exception as exc:
                carb.log_warn(f"[EpisodeRecorder][UI] close_session raised: {exc}")
                errors.append(str(exc))
            self.recorder = None
        self.was_recording = False
        self.episode_count = 0
        self._changed()
        return errors

    @staticmethod
    def latest_recording(output_dir: str, file_prefix: str) -> str | None:
        """Return the newest matching HDF5 recording, or None."""
        files = glob.glob(os.path.join(output_dir, f"{file_prefix}_*.hdf5"))
        return max(files, key=os.path.getmtime) if files else None

    def load_replay(self, path: str, *, pose_backend: str = "usd") -> None:
        """Load replay metadata, closing a failed candidate without retaining its reader."""
        self._require_open()
        if self.recorder is not None:
            raise ValueError("Close the recording session first.")
        self.close_replay()
        path = os.path.abspath(os.path.expanduser(path))
        if not os.path.isfile(path):
            raise ValueError(f"File not found: {path}")
        replayer = EpisodeReplayer(path, policy=ReplayPolicy(strictness="best_effort"), pose_backend=pose_backend)
        try:
            episodes = replayer.list_episodes()
            counts = [replayer.num_frames(name) for name in episodes]
            if not episodes:
                raise ValueError("Session has no episodes.")
        except Exception:
            try:
                replayer.close()
            except Exception as exc:
                carb.log_warn(f"[EpisodeRecorder][UI] replayer.close raised: {exc}")
            raise
        self.replayer = replayer
        self.replay_episodes, self.replay_frame_counts = episodes, counts
        self._changed()

    def start_replay(self, episode: int, *, seek_timeline: bool) -> None:
        """Prepare and attach replay asynchronously while retaining cancellation ownership."""
        self._require_open()
        if self.recorder is not None:
            raise ValueError("Close the recording session first.")
        if self.replayer is None or not self.replay_episodes:
            raise ValueError("Load a session first.")
        if self.replay_busy:
            raise ValueError("Replay is already active or cleanup is still finishing.")
        if not 0 <= episode < len(self.replay_episodes):
            raise ValueError("Pick an episode.")
        timeline = omni.timeline.get_timeline_interface()
        if timeline.is_playing():
            timeline.pause()
        self._replay_generation += 1
        generation = self._replay_generation
        self.replay_start_task = asyncio.ensure_future(
            self._start_replay(episode, seek_timeline, self.replayer, generation)
        )
        self._changed()

    def _current_replay(self, replayer: EpisodeReplayer, generation: int) -> bool:
        """Check that a replay callback still belongs to this scene operation."""
        return not self.closed and self.replayer is replayer and generation == self._replay_generation

    async def _start_replay(
        self, episode: int, seek_timeline: bool, replayer: EpisodeReplayer, generation: int
    ) -> None:
        """Attach the core replay driver and ignore late completion of cancelled work."""
        task = asyncio.current_task()

        def applied(frame: int) -> None:
            if self._current_replay(replayer, generation) and self.replay_attached and self._on_frame is not None:
                self._on_frame(frame)

        def finished() -> None:
            if self._current_replay(replayer, generation):
                self.stop_replay(reason="finished")

        try:
            await replayer.start_replay_async(
                episode=episode, seek_timeline=seek_timeline, on_applied=applied, on_finished=finished
            )
            if not self._current_replay(replayer, generation):
                try:
                    replayer.stop_replay()
                except Exception as exc:
                    carb.log_warn(f"[EpisodeRecorder][UI] obsolete replay cleanup raised: {exc}")
                return
            self.replay_attached = True
            self.replay_active_episode = episode
            if self._on_replay_started is not None:
                self._on_replay_started()
        except asyncio.CancelledError:
            return
        except Exception as exc:
            if self._current_replay(replayer, generation):
                try:
                    replayer.stop_replay()
                except Exception as cleanup:
                    carb.log_warn(f"[EpisodeRecorder][UI] replay start cleanup raised: {cleanup}")
                self.replay_attached = False
                self.replay_active_episode = None
                if self._on_replay_error is not None:
                    self._on_replay_error(str(exc))
        finally:
            if self.replay_start_task is task:
                self.replay_start_task = None
            self._changed()

    def _cancel_preparation(self) -> None:
        """Retain cancelled tasks until their cleanup completes before allowing reuse."""
        task = self.replay_start_task
        self.replay_start_task = None
        if task is not None and not task.done():
            task.cancel()
            self._retiring_tasks.add(task)
            task.add_done_callback(self._preparation_retired)

    def _preparation_retired(self, task: asyncio.Task) -> None:
        """Unlock controls after cancellation cleanup, including cancellation before first execution."""
        self._retiring_tasks.discard(task)
        self._changed()

    def stop_replay(self, *, reason: str = "user") -> None:
        """Cancel preparation or stop playback and restore the scene through the core replayer."""
        was_attached = self.replay_attached
        self._replay_generation += 1
        self._cancel_preparation()
        if self.replayer is not None:
            try:
                self.replayer.stop_replay()
            except Exception as exc:
                carb.log_warn(f"[EpisodeRecorder][UI] stop_replay raised: {exc}")
        self.replay_attached = False
        self.replay_active_episode = None
        if not self.closed and self._on_replay_stopped is not None:
            self._on_replay_stopped(reason, was_attached)
        self._changed()

    def step_replay(self, delta: int) -> None:
        """Step the attached core replay driver and refresh its controls."""
        if self.replayer is not None and self.replay_attached:
            self.replayer.step_frame(delta)
            self._changed()

    def toggle_replay_pause(self) -> None:
        """Pause or resume the attached core replay driver."""
        if self.replayer is not None and self.replay_attached:
            if self.replayer.is_paused:
                self.replayer.resume_replay()
            else:
                self.replayer.pause_replay()
            self._changed()

    def replay_stage_warning(self) -> str:
        """Describe missing source paths in the current stage without modifying it."""
        if self.replayer is None:
            return ""
        try:
            manifest = self.replayer.manifest()
        except Exception as exc:
            carb.log_warn(f"[EpisodeRecorder][UI] manifest read failed: {exc}")
            return ""
        paths = list(
            dict.fromkeys(
                str(path)
                for entry in manifest.tracks
                if isinstance(entry, dict)
                for path in (entry.get("prim_path"), *(entry.get("link_paths") or ()))
                if path
            )
        )
        if not paths:
            return ""
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return "No stage is currently open. Replay will fail until you load the matching scene."
        missing = [path for path in paths if not stage.GetPrimAtPath(path).IsValid()]
        if not missing:
            return ""
        preview = ", ".join(missing[:3])
        if len(missing) > 3:
            preview += f", … ({len(missing) - 3} more)"
        return (
            f"{len(missing)} recorded prim/link path(s) not found in the current stage: {preview}. "
            "Open the matching scene before pressing Play."
        )

    def close_replay(self) -> None:
        """Release replay preparation, scene bindings, metadata, and the HDF5 reader."""
        self._replay_generation += 1
        self._cancel_preparation()
        if self.replayer is not None:
            try:
                self.replayer.close()
            except Exception as exc:
                carb.log_warn(f"[EpisodeRecorder][UI] replayer.close raised: {exc}")
        self.replayer = None
        self.replay_attached = False
        self.replay_active_episode = None
        self.replay_episodes = []
        self.replay_frame_counts = []
        self._changed()

    def destroy(self) -> None:
        """Permanently release resources and detach view callbacks; safe to repeat."""
        if self.closed:
            return
        self.closed = True
        self.close_capture()
        self.close_replay()
        self._on_change = self._on_recording = self._on_replay_started = None
        self._on_replay_stopped = self._on_replay_error = self._on_frame = None
