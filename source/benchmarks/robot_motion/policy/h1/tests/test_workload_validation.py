# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check that the benchmark rejects drift through its complete validation hook."""

from __future__ import annotations

import gc
import unittest
import weakref
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import warp as wp
from isaacsim.robot_motion.motion_generation import SpatialState
from main import Workload, _PolicyUpdate


class _Clock:
    """Advance simulated time without physics."""

    current_time = 0

    def step(self, duration: int) -> None:
        self.current_time += duration


class TestWorkloadValidation(unittest.TestCase):
    """Feed timestamped snapshots to the real hooks without advancing a simulator."""

    @staticmethod
    def _idle_workload(num_robots: int) -> Workload:
        workload = Workload(num_robots=num_robots)
        workload._initial_time = 0
        workload._period = SimpleNamespace(time_at=lambda tick: tick)
        workload._simulation = _Clock()
        workload._control = SimpleNamespace(value=None)
        return workload

    @staticmethod
    def _tick(workload: Workload, poses: tuple[object, ...] | None) -> None:
        """Complete one sample as the benchmark runner does: untimed preparation, then the timed tick."""
        workload.prepare_sample()
        workload._control.value = None if poses is None else _PolicyUpdate(poses, None)
        workload.run()

    def _workload(
        self,
        speed: float,
        *,
        steps: int = 1100,
        stop_after_half: bool = False,
        second_speed: float | None = None,
        second_strays: bool = False,
        second_start_offset: float = 0.0,
        faulted_robot: int | None = None,
        orientation: tuple[float, ...] = (0, 0, 0, 1),
        final_height: float = 1,
    ) -> Workload:
        workload = self._idle_workload(1 if second_speed is None else 2)
        ticks = list(range(0, steps, workload.decimation))
        forward = [speed * tick * workload.time_step for tick in ticks]
        if stop_after_half:
            start = len(ticks) // 2
            forward[start:] = [forward[start]] * (len(ticks) - start)

        def array(value: list[float] | list[list[float]]) -> object:
            return SimpleNamespace(numpy=lambda: np.asarray(value))

        rollout = (
            [(forward, 0.0)]
            if second_speed is None
            else [(forward, -1.5), ([second_speed * tick * workload.time_step for tick in ticks], 1.5)]
        )
        workload._faults = tuple(array([int(robot == faulted_robot)]) for robot in range(len(rollout)))
        workload._lane_centers = tuple(center for _, center in rollout)
        for tick in range(steps):
            index, hold = divmod(tick, workload.decimation)
            if hold:
                self._tick(workload, None)
                continue
            last = index == len(ticks) - 1
            poses = tuple(
                SimpleNamespace(
                    position_data=array(
                        [
                            [
                                positions[index],
                                center + (second_start_offset if robot == 1 and index == 0 else 0.0),
                                final_height if last else 1,
                            ]
                        ]
                    ),
                    orientation_data=array([list(orientation)]),
                )
                for robot, (positions, center) in enumerate(rollout)
            )
            if second_strays and last:
                poses[1].position_data = array([[2.5, 4, 1]])
            self._tick(workload, poses)
        return workload

    def test_drift_is_rejected_by_workload(self) -> None:
        with self.assertRaisesRegex(RuntimeError, "track"):
            self._workload(0.034 / 5.48).validate()

    def test_initial_motion_does_not_hide_standing_by_workload(self) -> None:
        with self.assertRaisesRegex(RuntimeError, "track"):
            self._workload(0.5, stop_after_half=True).validate()

    def test_tracking_rollout_passes_workload(self) -> None:
        self.assertTrue(self._workload(0.49).validate())

    def test_every_robot_must_walk_and_stay_in_its_lane(self) -> None:
        self.assertTrue(self._workload(0.49, second_speed=0.49).validate())
        with self.assertRaisesRegex(RuntimeError, "lane 1.*track"):
            self._workload(0.49, second_speed=0.0).validate()
        with self.assertRaisesRegex(RuntimeError, "lane 1.*left"):
            self._workload(0.49, second_speed=0.49, second_strays=True).validate()
        with self.assertRaisesRegex(RuntimeError, "lane 1.*did not start"):
            self._workload(0.49, second_speed=0.49, second_start_offset=0.5).validate()

    def test_a_latched_fault_of_any_robot_is_rejected_by_workload(self) -> None:
        with self.assertRaisesRegex(RuntimeError, "lane 0.*latched a fault"):
            self._workload(0.49, faulted_robot=0).validate()
        with self.assertRaisesRegex(RuntimeError, "lane 1.*latched a fault"):
            self._workload(0.49, second_speed=0.49, faulted_robot=1).validate()

    def test_fall_is_rejected_by_workload(self) -> None:
        for fall in ({"orientation": (1, 0, 0, 0)}, {"orientation": (0, 1, 0, 0)}, {"final_height": 0.5}):
            with self.subTest(fall=fall), self.assertRaisesRegex(RuntimeError, "fell"):
                self._workload(0.49, **fall).validate()

    def test_policy_update_on_the_final_tick_is_validated(self) -> None:
        self.assertTrue(self._workload(0.49, steps=1101).validate())
        with self.assertRaisesRegex(RuntimeError, "fell"):
            self._workload(0.49, steps=1101, final_height=0.5).validate()

    def test_missed_policy_update_is_rejected_by_workload(self) -> None:
        workload = self._workload(0.49)
        self._tick(workload, None)
        with self.assertRaisesRegex(RuntimeError, "cadence"):
            workload.validate()

    def test_policy_snapshots_do_not_accumulate_in_the_collector(self) -> None:
        workload = self._idle_workload(num_robots=2)
        workload._faults = tuple(wp.zeros(1, dtype=wp.bool, device="cpu") for _ in range(2))
        workload._lane_centers = (-1.5, 1.5)
        updates = 16

        def advance(update: int) -> np.ndarray:
            rows = np.asarray(
                [[0.01 * update, lane, 1, 0, 0, 0, 1] for lane in workload._lane_centers], dtype=np.float32
            )
            poses = tuple(
                SpatialState.from_name(
                    ["root"],
                    positions=(["root"], wp.array([row[:3]], dtype=wp.float32, device="cpu")),
                    orientations=(["root"], wp.array([row[3:]], dtype=wp.float32, device="cpu")),
                )
                for row in rows
            )
            self._tick(workload, poses)
            for _ in range(workload.decimation - 1):
                self._tick(workload, None)
            return rows

        expected = [advance(update) for update in range(updates)]
        gc.collect()
        tracked = len(gc.get_objects())
        expected.extend(advance(update) for update in range(updates, 2 * updates))
        gc.collect()
        # Retaining anything tracked for each update adds at least one object per update.
        self.assertLess(len(gc.get_objects()) - tracked, updates)
        self.assertTrue(workload.validate())
        np.testing.assert_array_equal(workload._poses, expected)

    def test_policy_snapshots_are_released_between_samples(self) -> None:
        workload = self._idle_workload(num_robots=1)
        pose = SpatialState.from_name(
            ["root"],
            positions=(["root"], wp.zeros((1, 3), dtype=wp.float32, device="cpu")),
            orientations=(["root"], wp.zeros((1, 4), dtype=wp.float32, device="cpu")),
        )
        snapshot = weakref.ref(pose)
        self._tick(workload, (pose,))
        del pose
        # The control participant drops the update during the next tick; that must not release it in the timer.
        self._tick(workload, None)
        self.assertIsNotNone(snapshot())
        workload.prepare_sample()
        self.assertIsNone(snapshot())

    def test_profiled_cuda_update_finishes_controller_work_before_timing_the_setter(self) -> None:
        events = []
        state = SimpleNamespace(sites=object())
        stream = object()
        lane = SimpleNamespace(
            adapter=SimpleNamespace(read=lambda: state, apply=lambda action: events.append("apply")),
            controller=SimpleNamespace(forward=lambda **_: (events.append("forward"), object())[1]),
            command=object(),
            timed_model=SimpleNamespace(elapsed_ms=0.1),
        )
        for profile in (False, True):
            events.clear()
            workload = Workload(device="cuda:0", profile_components=profile)
            with (
                patch("main.wp.get_stream", return_value=stream),
                patch("main.wp.synchronize_stream", side_effect=lambda _: events.append("finish controller")),
            ):
                workload._update((lane,), None, tick=0)
            expected = ["forward", "finish controller", "apply"] if profile else ["forward", "apply"]
            self.assertEqual(events, expected)

    def test_rejected_policy_update_does_not_write_targets(self) -> None:
        for batched in (False, True):
            with self.subTest(batched=batched):
                state = SimpleNamespace(sites=object())
                adapter = SimpleNamespace(read=lambda: state, apply=Mock())
                lane = SimpleNamespace(
                    adapter=adapter, controller=SimpleNamespace(forward=lambda **_: None), command=None
                )
                batch = SimpleNamespace(read=lambda: (state,), apply=Mock()) if batched else None
                with self.assertRaisesRegex(RuntimeError, "rejected"):
                    Workload()._update((lane,), batch, tick=0)
                adapter.apply.assert_not_called()
                if batch is not None:
                    batch.apply.assert_not_called()


class TestRenderedFrames(unittest.TestCase):
    """Run the real tick hook against a publication that is a frame or a producer error."""

    def _workload(self, error: bytes) -> Workload:
        workload = Workload(render=True)
        workload._steps = 0
        workload._poses = []
        workload._rendered = []
        workload._capture = 1
        workload._period = SimpleNamespace(time_at=lambda tick: tick)
        workload._simulation = SimpleNamespace(step=lambda duration: None)
        workload._control = SimpleNamespace(value=None)
        workload._frame_attribute = "frame"
        # The capture ordinal moved on: the renderer published.
        workload._product = SimpleNamespace(read_publication=lambda: (7, 2), render_var="/Camera/Product/LdrColor")
        row = [None, None, SimpleNamespace(numpy=lambda: np.frombuffer(error, np.uint8).reshape(1, -1)), None]
        workload._context = SimpleNamespace(read=lambda path, attribute: row)
        return workload

    def test_a_frame_counts(self) -> None:
        workload = self._workload(b"")
        workload.run()
        self.assertEqual(workload._rendered, [1])

    def test_a_producer_error_fails_the_run(self) -> None:
        with self.assertRaisesRegex(RuntimeError, "bad camera"):
            self._workload(b"bad camera").run()
