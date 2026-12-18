# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0

"""Self-contained tests for teleop controller/head recordables."""

from __future__ import annotations

import tempfile
from dataclasses import dataclass, field
from typing import Any

import isaacsim.core.experimental.utils.app as app_utils
import numpy as np
import omni.kit.test
import omni.usd
from isaacsim.replicator.episode_recorder import EpisodeReplayer, ReplayPolicy, SamplingConfig, SessionReader
from isaacsim.replicator.teleop import TeleopControllerRecordable, TeleopHeadRecordable, build_teleop_recorder
from isaacsim.replicator.teleop.teleop_input import (
    DebugTeleopFrameProvider,
    TeleopControllerState,
    TeleopFrame,
    TeleopHeadState,
    TeleopInputMode,
    TeleopPose,
)


@dataclass
class _Vec3:
    x: float
    y: float
    z: float


@dataclass
class _Quat:
    x: float
    y: float
    z: float
    w: float


@dataclass
class _Pose:
    position: _Vec3
    orientation: _Quat


@dataclass
class _TrackedPose:
    pose: _Pose | None = None
    is_valid: bool = True


@dataclass
class _Inputs:
    trigger_value: float = 0.0
    squeeze_value: float = 0.0
    thumbstick_x: float = 0.0
    thumbstick_y: float = 0.0
    primary_click: bool = False
    secondary_click: bool = False
    thumbstick_click: bool = False


@dataclass
class _ControllerSnapshot:
    inputs: _Inputs = field(default_factory=_Inputs)
    aim_pose: _TrackedPose = field(default_factory=_TrackedPose)


class _FakeTeleopManager:
    def __init__(self) -> None:
        self.controller_observers: list[Any] = []
        self.head_observers: list[Any] = []

    def add_controller_inputs_observer(self, observer) -> None:  # noqa: ANN001
        self.controller_observers.append(observer)

    def remove_controller_inputs_observer(self, observer) -> None:  # noqa: ANN001
        try:
            self.controller_observers.remove(observer)
        except ValueError:
            pass

    def add_head_observer(self, observer) -> None:  # noqa: ANN001
        self.head_observers.append(observer)

    def remove_head_observer(self, observer) -> None:  # noqa: ANN001
        try:
            self.head_observers.remove(observer)
        except ValueError:
            pass

    def emit_controllers(self, left, right) -> None:  # noqa: ANN001
        for observer in list(self.controller_observers):
            observer(left, right)

    def emit_head(self, head) -> None:  # noqa: ANN001
        for observer in list(self.head_observers):
            observer(head)


class _FrameManager:
    def __init__(self) -> None:
        self.last_input_frame = None
        self.observers = []

    def add_input_frame_observer(self, callback: Any) -> None:
        self.observers.append(callback)

    def remove_input_frame_observer(self, callback: Any) -> None:
        self.observers.remove(callback)

    def emit(self, frame: TeleopFrame | None) -> None:
        self.last_input_frame = frame
        if frame is not None:
            for observer in list(self.observers):
                observer(frame)


def _pose(x: float, y: float, z: float, qx: float, qy: float, qz: float, qw: float) -> _TrackedPose:
    return _TrackedPose(pose=_Pose(position=_Vec3(x, y, z), orientation=_Quat(qx, qy, qz, qw)), is_valid=True)


class TestTeleopRecordables(omni.kit.test.AsyncTestCase):
    """Test TestTeleopRecordables behavior."""

    async def setUp(self) -> None:
        """Set up the test fixture."""
        await app_utils.update_app_async()

    async def test_controller_recordable_samples_selected_side(self) -> None:
        """Run the controller recordable samples selected side test."""
        tm = _FakeTeleopManager()
        rec = TeleopControllerRecordable(group="teleop/left", side="left", teleop_manager=tm)
        rec.on_session_open(None)

        left = _ControllerSnapshot(
            inputs=_Inputs(
                trigger_value=0.25,
                squeeze_value=0.5,
                thumbstick_x=-0.75,
                thumbstick_y=1.0,
                primary_click=True,
                secondary_click=False,
                thumbstick_click=True,
            ),
            aim_pose=_pose(1.0, 2.0, 3.0, 0.1, 0.2, 0.3, 0.4),
        )
        right = _ControllerSnapshot(
            inputs=_Inputs(trigger_value=0.9),
            aim_pose=_pose(9.0, 9.0, 9.0, 0.0, 0.0, 0.0, 1.0),
        )
        tm.emit_controllers(left, right)

        frame = rec.sample()
        self.assertAlmostEqual(frame["trigger"], 0.25)
        self.assertAlmostEqual(frame["squeeze"], 0.5)
        self.assertAlmostEqual(frame["thumbstick_x"], -0.75)
        self.assertAlmostEqual(frame["thumbstick_y"], 1.0)
        self.assertEqual(frame["primary_click"], 1)
        self.assertEqual(frame["secondary_click"], 0)
        self.assertEqual(frame["thumbstick_click"], 1)
        np.testing.assert_allclose(frame["aim_position"], np.array([1.0, 2.0, 3.0], dtype=np.float32))
        np.testing.assert_allclose(frame["aim_orientation"], np.array([0.4, 0.1, 0.2, 0.3], dtype=np.float32))

        rec.on_session_close()
        self.assertEqual(tm.controller_observers, [])

    async def test_controller_recordable_defaults_invalid_or_disabled_aim(self) -> None:
        """Run the controller recordable defaults invalid or disabled aim test."""
        tm = _FakeTeleopManager()
        rec = TeleopControllerRecordable(group="teleop/right", side="right", teleop_manager=tm)
        rec.on_session_open(None)

        frame = rec.sample()
        np.testing.assert_array_equal(frame["aim_position"], np.zeros(3, dtype=np.float32))
        np.testing.assert_array_equal(frame["aim_orientation"], np.array([1, 0, 0, 0], dtype=np.float32))

        no_aim = TeleopControllerRecordable(
            group="teleop/right/no_aim",
            side="right",
            record_aim_pose=False,
            teleop_manager=tm,
        )
        channels = no_aim.describe_channels()
        self.assertNotIn("aim_position", channels)
        self.assertNotIn("aim_orientation", channels)
        self.assertNotIn("aim_position", no_aim.sample())

        restored = TeleopControllerRecordable.from_manifest(
            {"group": "teleop/right", "side": "right", "record_aim_pose": False}
        )
        self.assertFalse(restored.record_aim_pose)

    async def test_head_recordable_samples_and_detaches(self) -> None:
        """Run the head recordable samples and detaches test."""
        tm = _FakeTeleopManager()
        rec = TeleopHeadRecordable(teleop_manager=tm)
        rec.on_session_open(None)

        frame = rec.sample()
        np.testing.assert_array_equal(frame["position"], np.zeros(3, dtype=np.float32))
        np.testing.assert_array_equal(frame["orientation"], np.array([1, 0, 0, 0], dtype=np.float32))

        tm.emit_head(_pose(-1.0, 2.5, 4.0, 0.2, 0.3, 0.4, 0.5))
        frame = rec.sample()
        np.testing.assert_allclose(frame["position"], np.array([-1.0, 2.5, 4.0], dtype=np.float32))
        np.testing.assert_allclose(frame["orientation"], np.array([0.5, 0.2, 0.3, 0.4], dtype=np.float32))

        rec.on_session_close()
        self.assertEqual(tm.head_observers, [])

    async def test_finalized_frame_preserves_source_and_world_spaces(self) -> None:
        """Record transformed targets separately from raw source poses in wxyz order."""
        tm = _FrameManager()
        controller = TeleopControllerRecordable(group="teleop/right", side="right", teleop_manager=tm)
        head = TeleopHeadRecordable(teleop_manager=tm)
        source = TeleopPose.from_values((1, 2, 3), (0.0, 0.0, 1.0, 0.0))
        world = TeleopPose.from_values((4, 5, 6), (0.0, 1.0, 0.0, 0.0))
        frame = TeleopFrame(
            sequence_id=12,
            monotonic_time_ns=500,
            input_mode=TeleopInputMode.LIVE,
            right=TeleopControllerState(
                snapshot=_ControllerSnapshot(inputs=_Inputs(trigger_value=0.75)),
                source_aim_pose=source,
                world_aim_pose=world,
            ),
            head=TeleopHeadState(source_pose=source, world_pose=world),
        )
        # Opening after input started must see the current frame immediately.
        tm.emit(frame)
        for rec in (controller, head):
            rec.on_session_open(None)
            rec.on_session_open(None)
        self.assertEqual(len(tm.observers), 2)
        sampled = controller.sample()
        self.assertAlmostEqual(sampled["trigger"], 0.75)
        np.testing.assert_allclose(sampled["aim_position"], (1, 2, 3))
        np.testing.assert_allclose(sampled["world_aim_position"], (4, 5, 6))
        np.testing.assert_allclose(sampled["aim_orientation"], (0, 0, 0, 1))
        np.testing.assert_allclose(sampled["world_aim_orientation"], (0, 0, 1, 0))
        self.assertEqual(sampled["aim_valid"], 1)
        self.assertEqual(sampled["world_aim_valid"], 1)
        self.assertEqual(sampled["input_mode"], 1)
        self.assertEqual(sampled["inputs_valid"], 1)
        self.assertEqual(sampled["input_sequence_id"], 12)
        self.assertEqual(sampled["input_time_ns"], 500)
        np.testing.assert_allclose(head.sample()["world_position"], (4, 5, 6))
        self.assertEqual(head.sample()["valid"], 1)
        self.assertEqual(controller.describe_channels()["world_aim_position"].space, "world")
        self.assertEqual(controller.describe_channels()["aim_position"].space, "source_tracking")
        for rec in (controller, head):
            restored = type(rec).from_manifest(rec.to_manifest())
            self.assertEqual(restored.describe_channels(), rec.describe_channels())
            self.assertEqual(set(rec.sample()), set(rec.describe_channels()))
        # Disconnect clears availability even though the observer cached a valid frame.
        tm.emit(None)
        self.assertEqual(controller.sample()["world_aim_valid"], 0)
        self.assertEqual(head.sample()["world_valid"], 0)
        self.assertEqual(controller.sample()["input_mode"], 0)
        self.assertEqual(controller.sample()["inputs_valid"], 0)
        for rec in (controller, head):
            rec.on_session_close()
            rec.on_session_close()
        self.assertEqual(tm.observers, [])

    async def test_old_manifests_keep_original_channels_and_replay_noop(self) -> None:
        """The old track layout remains readable without inferring missing validity."""
        entries = (
            (TeleopControllerRecordable, {"type": "teleop_controller", "group": "teleop/left", "side": "left"}),
            (TeleopHeadRecordable, {"type": "teleop_head", "group": "teleop/head"}),
        )
        for cls, entry in entries:
            rec = cls.from_manifest(entry)
            self.assertEqual(rec.recording_version, 1)
            self.assertNotIn("input_mode", rec.describe_channels())
            self.assertNotIn("valid", rec.describe_channels())
            self.assertNotIn("aim_valid", rec.describe_channels())
            self.assertEqual(set(rec.sample()), set(rec.describe_channels()))
            rec.apply(rec.sample(), policy=ReplayPolicy())
            self.assertEqual(
                rec.to_manifest(), {**entry, **({"record_aim_pose": True} if cls is TeleopControllerRecordable else {})}
            )

    async def test_debug_targets_roundtrip_hdf5_without_inventing_head_tracking(self) -> None:
        """Fresh HDF5 captures match manual markers and preserve unavailable head/source poses."""
        omni.usd.get_context().new_stage()
        poses = {"left": ((1, 2, 3), (0, 0, 0, 1)), "right": ((4, 5, 6), (0, 0, 1, 0))}
        provider = DebugTeleopFrameProvider(poses.__getitem__, _ControllerSnapshot(), _ControllerSnapshot())
        tm = _FrameManager()
        provider.open()
        tm.emit(provider.poll().frame)
        try:
            with tempfile.TemporaryDirectory(prefix="teleop_input_roundtrip_") as directory:
                recorder = build_teleop_recorder(
                    directory, teleop_manager=tm, sampling=SamplingConfig(mode="app_update")
                )
                path = recorder.open_session()
                try:
                    recorder.start_episode()
                    recorder._tick()
                    poses["left"] = ((7, 8, 9), (0, 1, 0, 0))
                    tm.emit(provider.poll().frame)
                    recorder._tick()
                    # Loss of tracking must clear validity instead of holding a valid pose.
                    tm.emit(TeleopFrame(3, 600, TeleopInputMode.DEBUG))
                    recorder._tick()
                    recorder.end_episode()
                finally:
                    recorder.close_session()
                self.assertEqual(tm.observers, [])
                with SessionReader(path) as reader:
                    self.assertEqual(reader.num_frames(0), 3)
                    left = reader.read_frame(0, "teleop/left", 0)
                    np.testing.assert_allclose(left["world_aim_position"], (1, 2, 3))
                    self.assertEqual(int(left["world_aim_valid"]), 1)
                    self.assertEqual(int(left["aim_valid"]), 0)
                    self.assertEqual(int(left["input_mode"]), 2)
                    left = reader.read_frame(0, "teleop/left", 1)
                    np.testing.assert_allclose(left["world_aim_position"], (7, 8, 9))
                    head = reader.read_frame(0, "teleop/head", 1)
                    self.assertEqual(int(head["valid"]), 0)
                    self.assertEqual(int(head["world_valid"]), 0)
                    np.testing.assert_allclose(head["orientation"], (1, 0, 0, 0))
                    self.assertEqual(int(reader.read_frame(0, "teleop/left", 2)["world_aim_valid"]), 0)
                    self.assertEqual(reader.manifest().tracks[1]["recording_version"], 2)
                # Updated tracks remain analysis-only during normal HDF5 scene replay.
                replayer = EpisodeReplayer(path)
                try:
                    replayer.prepare_episode(0)
                    replayer.apply_frame(0)
                finally:
                    replayer.close()
        finally:
            provider.close()
            omni.usd.get_context().close_stage()
            await app_utils.update_app_async()
