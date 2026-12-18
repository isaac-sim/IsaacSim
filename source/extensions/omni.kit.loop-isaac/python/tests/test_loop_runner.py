# SPDX-FileCopyrightText: Copyright (c) 2021-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Test loop runner functionality."""

import time
from collections.abc import Callable
from itertools import pairwise
from statistics import median
from typing import Any

import carb.eventdispatcher
import carb.settings
import omni.kit.app
import omni.kit.test


class TestLoopRunner(omni.kit.test.AsyncTestCase):
    """Test cases for the Isaac run loop runner functionality."""

    async def test_manual_mode(self) -> None:
        """Test enabling and disabling manual stepping mode and verifying dt behavior."""
        from omni.kit.loop import _loop as omni_loop

        _loop_runner = omni_loop.acquire_loop_interface()
        # Manual mode is enabled via carb setting in test settings
        self.assertTrue(_loop_runner.get_manual_mode())

        _loop_runner.set_manual_step_size(1.0 / 30.0)
        # There should be no delay between setting the manual mode and getting the manual mode
        _loop_runner.set_manual_mode(True)
        self.assertTrue(_loop_runner.get_manual_mode())
        _loop_runner.set_manual_mode(False)
        self.assertFalse(_loop_runner.get_manual_mode())

        carb.settings.get_settings().set_bool("/app/runLoops/main/manualModeEnabled", True)
        await omni.kit.app.get_app().next_update_async()
        self.assertTrue(_loop_runner.get_manual_mode())

        # Test that the manual mode is working
        current_dt = 0

        def _render_callback(event: Any) -> None:
            nonlocal current_dt
            current_dt = event.payload["dt"]
            print("render callback", event.payload["dt"])

        subscription = carb.eventdispatcher.get_eventdispatcher().observe_event(
            event_name=omni.kit.app.GLOBAL_EVENT_UPDATE,
            on_event=_render_callback,
            observer_name="loop_runner_test",
        )

        # Test that the manual mode is working
        await omni.kit.app.get_app().next_update_async()
        self.assertEqual(current_dt, 1.0 / 30.0)
        _loop_runner.set_manual_mode(False)
        await omni.kit.app.get_app().next_update_async()
        self.assertLess(current_dt, 1.0 / 30.0)
        # Using carb setting requires two frames to take effect
        carb.settings.get_settings().set_bool("/app/runLoops/main/manualModeEnabled", True)
        await omni.kit.app.get_app().next_update_async()
        await omni.kit.app.get_app().next_update_async()
        self.assertEqual(current_dt, 1.0 / 30.0)

        carb.settings.get_settings().set_bool("/app/runLoops/main/manualModeEnabled", False)
        await omni.kit.app.get_app().next_update_async()
        await omni.kit.app.get_app().next_update_async()
        self.assertLess(current_dt, 1.0 / 30.0)

        subscription = None

    async def test_rendering_loop_pacing_follows_main_cap(self) -> None:
        """Apply the main cap to async render ticks without changing their configured rate."""
        app = omni.kit.app.get_app()
        settings = carb.settings.get_settings()
        cap_setting = "/app/runLoopsGlobal/capAsyncRenderingToMainRate"
        async_setting = "/app/asyncRendering"
        main_rate_limit_setting = "/app/runLoops/main/rateLimitEnabled"
        manual_mode_setting = "/app/runLoops/main/manualModeEnabled"
        render_loop = "rendering_987654"
        # Same configuration as the render loop, but a name the cap must not match.
        other_loop = "isaac_pacing_987654"
        render_settings = f"/app/runLoops/{render_loop}"
        render_frequency = f"{render_settings}/rateLimitFrequency"
        render_manual_mode = f"{render_settings}/manualModeEnabled"
        overrides = {
            async_setting: True,
            main_rate_limit_setting: True,
            "/app/runLoops/main/rateLimitFrequency": 20,
            cap_setting: False,
            manual_mode_setting: False,
        }
        previous = {path: settings.get(path) for path in overrides}
        frame_timestamps: dict[str, list[float]] = {render_loop: [], other_loop: []}

        def make_recorder(loop: str) -> Callable[[carb.eventdispatcher.Event], None]:
            def record_frame_time(_event: carb.eventdispatcher.Event) -> None:
                # Manual mode dispatches a fixed dt, so measure the actual tick cadence.
                frame_timestamps[loop].append(time.monotonic())

            return record_frame_time

        async def sample_frame_time(loop: str = render_loop) -> float:
            # Let the loop consume any settings changes before sampling.
            for _ in range(2):
                await app.next_update_async()
            frame_timestamps[loop].clear()
            # Bound by time, not main frames: the main loop can run unthrottled in some cases.
            deadline = time.monotonic() + 3.0
            while len(frame_timestamps[loop]) < 9 and time.monotonic() < deadline:
                await app.next_update_async()
            timestamps = frame_timestamps[loop].copy()
            self.assertGreaterEqual(len(timestamps), 9)
            return median(end - start for start, end in pairwise(timestamps))

        observers = []
        try:
            for path, value in overrides.items():
                settings.set(path, value)
            for loop in (render_loop, other_loop):
                loop_settings = f"/app/runLoops/{loop}"
                settings.set_bool(f"{loop_settings}/rateLimitEnabled", True)
                settings.set_int(f"{loop_settings}/rateLimitFrequency", 120)
                settings.set_bool(f"{loop_settings}/syncToPresent", False)
                settings.set_bool(f"{loop_settings}/update/enabled", True)
                settings.set_bool(f"{loop_settings}/manualModeEnabled", False)
                self.assertTrue(app.ensure_runloop(loop))
                observers.append(
                    carb.eventdispatcher.get_eventdispatcher().observe_event(
                        event_name=f"runloop:{loop}:update",
                        on_event=make_recorder(loop),
                        observer_name=f"loop_runner_pacing_test_{loop}",
                    )
                )

            baseline = await sample_frame_time()
            settings.set_bool(cap_setting, True)
            capped = await sample_frame_time()
            # The main loop runs at 20 Hz, so a capped render loop ticks about every 50 ms.
            self.assertGreaterEqual(capped, 0.045)
            self.assertLess(capped, 0.075)
            self.assertGreater(capped, 2 * baseline)
            self.assertEqual(settings.get_as_int(render_frequency), 120)

            # Only loops named like Kit's async render loops are capped.
            self.assertLess(await sample_frame_time(other_loop), capped / 2)

            settings.set_bool(async_setting, False)
            self.assertLess(await sample_frame_time(), capped / 2)
            settings.set_bool(async_setting, True)

            settings.set_bool(main_rate_limit_setting, False)
            self.assertLess(await sample_frame_time(), capped / 2)
            settings.set_bool(main_rate_limit_setting, True)

            settings.set_bool(manual_mode_setting, True)
            self.assertLess(await sample_frame_time(), capped / 2)

            settings.set_bool(manual_mode_setting, False)
            settings.set_bool(render_manual_mode, True)
            self.assertLess(await sample_frame_time(), capped / 2)

            settings.set_bool(render_manual_mode, False)
            settings.set_int(render_frequency, 10)
            self.assertGreaterEqual(await sample_frame_time(), 0.09)
        finally:
            # The Python app interface can create a run loop but cannot terminate it.
            # Keep the synthetic loops idle until the test application shuts down.
            for loop in (render_loop, other_loop):
                loop_settings = f"/app/runLoops/{loop}"
                settings.set_bool(f"{loop_settings}/update/enabled", False)
                settings.set_int(f"{loop_settings}/rateLimitFrequency", 10)
                settings.set_bool(f"{loop_settings}/manualModeEnabled", False)
            for observer in observers:
                observer.reset()
            for path, value in previous.items():
                if value is None:
                    settings.destroy_item(path)
                else:
                    settings.set(path, value)
