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

"""Per-side VR controller snapshot recordable (inputs + aim pose)."""

from __future__ import annotations

from collections.abc import Mapping
from typing import Any

import numpy as np
from isaacsim.replicator.episode_recorder import (
    ChannelDescriptor,
    ReplayPolicy,
    register_recordable,
)

from ..teleop_input import TeleopPose
from ._input import InputFrameRecordable, pose_channels, sample_pose, source_pose

_SCALAR_FIELDS = ("trigger_value", "squeeze_value", "thumbstick_x", "thumbstick_y")
_BOOL_FIELDS = ("primary_click", "secondary_click", "thumbstick_click")


@register_recordable
class TeleopControllerRecordable(InputFrameRecordable):
    """Records one VR controller's inputs + aim pose per frame.

    Uses finalized ``TeleopFrame`` samples. Existing ``aim_*`` channels remain in
    source tracking space; ``world_aim_*`` channels match resolved controller targets.
    Manual Control has world targets but no raw source pose.

    One instance records one side. Create two for bimanual setups.

    Args:
        group: HDF5 group path (e.g. ``"teleop/left"``).
        side: ``"left"`` or ``"right"``.
        record_aim_pose: Whether to record aim_pose channels.
        recording_version: Track layout version; absent in legacy manifests.
        teleop_manager: Live :class:`TeleopManager`. Passed here for binding; NOT persisted in the manifest (replay ignores teleop anyway).
    """

    TYPE_ID = "teleop_controller"

    def __init__(
        self,
        *,
        group: str,
        side: str,
        record_aim_pose: bool = True,
        teleop_manager: Any = None,
        recording_version: int = 2,
    ) -> None:
        super().__init__(group=group, teleop_manager=teleop_manager, recording_version=recording_version)
        if side not in ("left", "right"):
            raise ValueError(f"TeleopControllerRecordable.side must be 'left' or 'right', got {side!r}.")
        self.side = side
        self.record_aim_pose = bool(record_aim_pose)
        self._last_left: Any = None
        self._last_right: Any = None

    def describe_channels(self) -> dict[str, ChannelDescriptor]:
        """Describe the recorded channels.

        Returns:
            The requested value.
        """
        channels: dict[str, ChannelDescriptor] = {
            "trigger": ChannelDescriptor(shape=(), dtype="f4", units="normalized"),
            "squeeze": ChannelDescriptor(shape=(), dtype="f4", units="normalized"),
            "thumbstick_x": ChannelDescriptor(shape=(), dtype="f4", units="normalized"),
            "thumbstick_y": ChannelDescriptor(shape=(), dtype="f4", units="normalized"),
            "primary_click": ChannelDescriptor(shape=(), dtype="u1"),
            "secondary_click": ChannelDescriptor(shape=(), dtype="u1"),
            "thumbstick_click": ChannelDescriptor(shape=(), dtype="u1"),
        }
        if self.record_aim_pose:
            channels["aim_position"] = ChannelDescriptor(shape=(3,), dtype="f4")
            channels["aim_orientation"] = ChannelDescriptor(shape=(4,), dtype="f4", quaternion_order="wxyz")
        if self.recording_version == 2:
            channels.update(self._input_channels())
            channels["inputs_valid"] = ChannelDescriptor(shape=(), dtype="u1")
            if self.record_aim_pose:
                channels.update(pose_channels("aim_", "source_tracking"))
                channels.update(pose_channels("world_aim_", "world"))
        return channels

    def _bind_legacy(self) -> None:
        if hasattr(self._tm, "add_controller_inputs_observer"):
            self._tm.add_controller_inputs_observer(self._on_inputs)
            self._remove_observer = lambda: getattr(self._tm, "remove_controller_inputs_observer", lambda _cb: None)(
                self._on_inputs
            )

    def _clear_legacy(self) -> None:
        self._last_left = None
        self._last_right = None

    def _on_inputs(self, left: Any, right: Any) -> None:
        self._last_left = left
        self._last_right = right

    def _current(self) -> Any:
        if self._uses_frames:
            frame = self._current_frame()
            return getattr(frame, self.side).snapshot if frame is not None else None
        return self._last_left if self.side == "left" else self._last_right

    def sample(self) -> dict[str, Any]:
        """Sample one frame of data.

        Returns:
            The requested value.
        """
        snapshot = self._current()
        inputs = getattr(snapshot, "inputs", None) if snapshot is not None else None
        frame: dict[str, Any] = {}
        for field_name in _SCALAR_FIELDS:
            channel = field_name.replace("_value", "") if field_name.endswith("_value") else field_name
            value = float(getattr(inputs, field_name, 0.0) or 0.0) if inputs is not None else 0.0
            frame[channel] = value
        for field_name in _BOOL_FIELDS:
            value = 1 if (inputs is not None and bool(getattr(inputs, field_name, False))) else 0
            frame[field_name] = value
        frame.update(self._sample_input())
        if self.recording_version == 2:
            frame["inputs_valid"] = int(inputs is not None)
        if self.record_aim_pose:
            typed = self._current_frame()
            state = getattr(typed, self.side) if typed is not None else None
            source = state.source_aim_pose if state is not None else source_pose(getattr(snapshot, "aim_pose", None))
            frame.update(sample_pose(source, "aim_"))
            if self.recording_version == 2:
                frame.update(sample_pose(state.world_aim_pose if state is not None else TeleopPose(), "world_aim_"))
            else:
                frame.pop("aim_valid")
                if not source.is_valid:
                    frame["aim_orientation"] = np.zeros(4, dtype=np.float32)
        return frame

    def describe_recording_status(self) -> str:
        """Describe the current input source and pose availability without sampling."""
        if not self.record_aim_pose:
            return f"{self._input_label()}: buttons and analog inputs; poses disabled"
        typed = self._current_frame()
        state = getattr(typed, self.side) if typed is not None else None
        source = state.source_aim_pose if state is not None else source_pose(getattr(self._current(), "aim_pose", None))
        world = state.world_aim_pose if state is not None else TeleopPose()
        return (
            f"{self._input_label()}: source {'valid' if source.is_valid else 'unavailable'}, "
            f"world target {'valid' if world.is_valid else 'unavailable'}"
        )

    def apply(self, frame: Mapping[str, Any], *, policy: ReplayPolicy) -> None:
        """Apply one recorded frame.

        Args:
            frame: Value for frame.
            policy: Value for policy.
        """
        return

    def to_manifest(self) -> dict[str, Any]:
        """Serialize this object to a manifest entry.

        Returns:
            The requested value.
        """
        return {
            "type": self.TYPE_ID,
            "group": self.group,
            "side": self.side,
            "record_aim_pose": self.record_aim_pose,
            **self._pose_manifest(),
        }

    @classmethod
    def from_manifest(cls, entry: Mapping[str, Any]) -> TeleopControllerRecordable:
        """Create an instance from a manifest entry.

        Args:
            entry: Value for entry.

        Returns:
            The requested value.
        """
        return cls(
            group=entry["group"],
            side=entry["side"],
            record_aim_pose=bool(entry.get("record_aim_pose", True)),
            teleop_manager=None,
            recording_version=int(entry.get("recording_version", 1)),
        )
