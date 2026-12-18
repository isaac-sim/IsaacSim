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

"""Headset pose recordable."""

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


@register_recordable
class TeleopHeadRecordable(InputFrameRecordable):
    """Records the VR headset pose per frame. No-op on replay.

    Args:
        group: HDF5 group path (e.g. ``"teleop/head"``).
        teleop_manager: Live input manager.
        recording_version: Track layout version; absent in legacy manifests.
    """

    TYPE_ID = "teleop_head"

    def __init__(self, *, group: str = "teleop/head", teleop_manager: Any = None, recording_version: int = 2) -> None:
        super().__init__(group=group, teleop_manager=teleop_manager, recording_version=recording_version)
        self._last_head: Any = None

    def describe_channels(self) -> dict[str, ChannelDescriptor]:
        """Describe the recorded channels.

        Returns:
            The requested value.
        """
        if self.recording_version == 1:
            return {
                "position": ChannelDescriptor(shape=(3,), dtype="f4"),
                "orientation": ChannelDescriptor(shape=(4,), dtype="f4", quaternion_order="wxyz"),
            }
        return {**pose_channels("", "source_tracking"), **pose_channels("world_", "world"), **self._input_channels()}

    def _bind_legacy(self) -> None:
        if hasattr(self._tm, "add_head_observer"):
            self._tm.add_head_observer(self._on_head)
            self._remove_observer = lambda: getattr(self._tm, "remove_head_observer", lambda _cb: None)(self._on_head)

    def _clear_legacy(self) -> None:
        self._last_head = None

    def _on_head(self, head: Any) -> None:
        self._last_head = head

    def sample(self) -> dict[str, Any]:
        """Sample source and world poses; debug input never manufactures a head pose."""
        typed = self._current_frame()
        source = typed.head.source_pose if typed is not None else source_pose(self._last_head)
        result = sample_pose(source, "")
        if self.recording_version == 1:
            result.pop("valid")
            if not source.is_valid:
                result["orientation"] = np.zeros(4, dtype=np.float32)
        else:
            result.update(sample_pose(typed.head.world_pose if typed is not None else TeleopPose(), "world_"))
            result.update(self._sample_input())
        return result

    def describe_recording_status(self) -> str:
        """Describe headset availability without suggesting debug poses are tracked."""
        typed = self._current_frame()
        source = typed.head.source_pose if typed is not None else source_pose(self._last_head)
        world = typed.head.world_pose if typed is not None else TeleopPose()
        return (
            f"{self._input_label()}: head source {'valid' if source.is_valid else 'unavailable'}, "
            f"world {'valid' if world.is_valid else 'unavailable'}"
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
        return {"type": self.TYPE_ID, "group": self.group, **self._pose_manifest()}

    @classmethod
    def from_manifest(cls, entry: Mapping[str, Any]) -> TeleopHeadRecordable:
        """Create an instance from a manifest entry.

        Args:
            entry: Value for entry.

        Returns:
            The requested value.
        """
        return cls(
            group=entry.get("group", "teleop/head"),
            teleop_manager=None,
            recording_version=int(entry.get("recording_version", 1)),
        )
