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

"""Shared input-frame binding and pose channel conventions for teleop recording."""

from __future__ import annotations

import json
from typing import Any

import numpy as np
from isaacsim.replicator.episode_recorder import ChannelDescriptor, Recordable

from ..teleop_input import TeleopFrame, TeleopPose

INPUT_MODES = {"unavailable": 0, "live": 1, "debug": 2, "mcap_replay": 3}
_MODE_LABELS = {"live": "Live VR", "debug": "Manual Control", "mcap_replay": "MCAP replay"}


def pose_channels(prefix: str, space: str) -> dict[str, ChannelDescriptor]:
    """Describe a pose and its explicit validity in one coordinate space."""
    return {
        f"{prefix}position": ChannelDescriptor(shape=(3,), dtype="f4", units="meters", space=space),
        f"{prefix}orientation": ChannelDescriptor(shape=(4,), dtype="f4", space=space, quaternion_order="wxyz"),
        f"{prefix}valid": ChannelDescriptor(shape=(), dtype="u1", attrs={"meaning": "1 = valid, 0 = unavailable"}),
    }


def sample_pose(pose: TeleopPose, prefix: str) -> dict[str, Any]:
    """Convert xyzw input to wxyz storage; validity is authoritative for missing poses."""
    valid = pose.is_valid and pose.position is not None and pose.orientation_xyzw is not None
    orientation = pose.orientation_xyzw if valid else (0.0, 0.0, 0.0, 1.0)
    return {
        f"{prefix}position": np.asarray(pose.position if valid else (0.0, 0.0, 0.0), dtype=np.float32),
        f"{prefix}orientation": np.asarray((orientation[3], *orientation[:3]), dtype=np.float32),
        f"{prefix}valid": int(valid),
    }


def source_pose(snapshot: Any) -> TeleopPose:
    """Adapt a legacy tracked-pose snapshot without inventing a world transform."""
    if snapshot is None or not getattr(snapshot, "is_valid", False) or getattr(snapshot, "pose", None) is None:
        return TeleopPose()
    p, q = snapshot.pose.position, snapshot.pose.orientation
    return TeleopPose.from_values((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))


class InputFrameRecordable(Recordable):
    """Bind a teleop track to finalized frames, with a legacy-manager adapter.

    Args:
        group: HDF5 group path.
        teleop_manager: Input source; never serialized.
        recording_version: Version 1 retains the original channel layout on replay.
    """

    def __init__(self, *, group: str, teleop_manager: Any, recording_version: int = 2) -> None:
        super().__init__(group=group)
        if recording_version not in (1, 2):
            raise ValueError(f"Unsupported teleop recording version: {recording_version}")
        self.recording_version = recording_version
        self._tm = teleop_manager
        self._frame: TeleopFrame | None = None
        self._remove_observer: Any = None
        self._uses_frames = False

    def on_session_open(self, stage: Any) -> None:
        """Subscribe once, preferring finalized input frames over raw snapshots."""
        self.on_session_close()
        if self._tm is None:
            return
        self._uses_frames = hasattr(self._tm, "add_input_frame_observer")
        if self._uses_frames:
            self._tm.add_input_frame_observer(self._on_frame)
            self._remove_observer = lambda: self._tm.remove_input_frame_observer(self._on_frame)
            self._frame = getattr(self._tm, "last_input_frame", None)
        else:
            self._bind_legacy()

    def on_session_close(self) -> None:
        """Detach the owned subscription and forget cached inputs."""
        if self._remove_observer is not None:
            self._remove_observer()
            self._remove_observer = None
        self._frame = None
        self._clear_legacy()

    def _bind_legacy(self) -> None:
        """Subscribe to raw snapshots when an older manager lacks typed frames."""

    def _clear_legacy(self) -> None:
        """Forget raw snapshots when a recording session closes."""

    def _on_frame(self, frame: TeleopFrame) -> None:
        self._frame = frame

    def _current_frame(self) -> TeleopFrame | None:
        # The manager clears its authoritative frame on disconnect/stage replacement.
        # Respect that instead of recording the last connected pose indefinitely.
        if self._uses_frames and self._remove_observer is not None:
            return getattr(self._tm, "last_input_frame", self._frame)
        return None

    def _input_channels(self) -> dict[str, ChannelDescriptor]:
        if self.recording_version == 1:
            return {}
        return {
            "input_mode": ChannelDescriptor(shape=(), dtype="u1", attrs={"values": json.dumps(INPUT_MODES)}),
            "input_sequence_id": ChannelDescriptor(shape=(), dtype="i8"),
            "input_time_ns": ChannelDescriptor(shape=(), dtype="i8", units="nanoseconds", space="host_monotonic"),
        }

    def _sample_input(self) -> dict[str, int]:
        if self.recording_version == 1:
            return {}
        frame = self._current_frame()
        return {
            "input_mode": INPUT_MODES[frame.input_mode.value] if frame is not None else 0,
            "input_sequence_id": frame.sequence_id if frame is not None else -1,
            "input_time_ns": frame.monotonic_time_ns if frame is not None else -1,
        }

    def _pose_manifest(self) -> dict[str, Any]:
        if self.recording_version == 1:
            return {}
        return {
            "recording_version": 2,
            "source_space": "source_tracking",
            "world_space": "world",
            "position_units": "meters",
            "quaternion_order": "wxyz",
            "input_modes": INPUT_MODES,
            "sampling": "latest input frame held until the next input sample; inspect input_sequence_id/input_time_ns",
            "invalid_pose": "valid=0; position=zero; orientation=identity",
        }

    def _input_label(self) -> str:
        frame = self._current_frame()
        if frame is None:
            return "Waiting for input" if self._uses_frames else "Legacy input (source poses only)"
        return _MODE_LABELS[frame.input_mode.value]
