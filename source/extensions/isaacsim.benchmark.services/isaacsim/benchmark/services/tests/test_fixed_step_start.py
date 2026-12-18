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

"""Fixed-step benchmark start: policy, paused guard, warmup accounting, boundary drain, and verification."""

from __future__ import annotations

import copy
import json
import tempfile
from collections.abc import Iterator
from contextlib import ExitStack, contextmanager
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import carb.eventdispatcher
import carb.settings
import isaacsim.core.experimental.utils.app as app_utils
import omni.hydratexture
import omni.kit.app
import omni.kit.test
import omni.usd
from isaacsim.benchmark.services import base_benchmark, benchmark_profiles
from isaacsim.benchmark.services import fixed_step_start as start
from isaacsim.benchmark.services import loading
from isaacsim.core.simulation_manager import SimulationManager
from omni.kit.loop import _loop


def evidence(**overrides: object) -> dict:
    """A verified 20-update warmup at 60 Hz with one 10 Hz lidar."""
    value = {
        "start_mode": start.TIMELINE_PLAYBACK,
        "warmup_updates": 20,
        "updates_run": 20,
        "steps_per_update": 1,
        "physics_at_play": {"physics_steps": 2, "physics_time_s": 2 / 60, "timeline_time_s": 1 / 60},
        "physics_at_end": {"physics_steps": 22, "physics_time_s": 22 / 60, "timeline_time_s": 21 / 60},
        "expected_physics_steps": 22,
        "expected_physics_time_s": 2 / 60 + 20 / 60,
        "timeline_playing_at_end": True,
        "loading_samples": [],
        "time_driven_products": ["/Render/lidar"],
        "required_aovs": {"/Render/lidar": ["GenericModelOutput"]},
        "sensor_outputs": {
            "/Render/lidar": [
                {
                    "frame_number": 126,
                    "status": 0,
                    "resolution": [1, 1],
                    "aovs": ["GenericModelOutput", "LdrColor"],
                    "observed_physics_time_s": 9 / 60,
                }
            ]
        },
    }
    value.update(overrides)
    return value


class TestStartPolicy(omni.kit.test.AsyncTestCase):
    """Profiles declare a valid start; unprofiled benchmarks get the documented default."""

    def test_default_policy_for_unprofiled_benchmark(self) -> None:
        policy = start.read_start_policy("benchmark_custom", {})
        self.assertEqual(
            (policy.warmup_updates, policy.start_mode, policy.source),
            (20, "timeline_playback", "default"),
        )

    def test_profile_policy_is_read(self) -> None:
        profiles = {"benchmark_x": {"warmup_updates": 0, "start_mode": "explicit_stepping"}}
        policy = start.read_start_policy("benchmark_x", profiles)
        self.assertEqual((policy.warmup_updates, policy.start_mode, policy.source), (0, "explicit_stepping", "profile"))

    def test_invalid_policies_are_rejected(self) -> None:
        for args in ((-1, "timeline_playback"), (1.5, "timeline_playback"), (5, "explicit_stepping")):
            with self.subTest(args=args), self.assertRaises(ValueError):
                start.StartPolicy(*args)
        with self.assertRaises(ValueError):
            start.StartPolicy(20, "wall_clock")

    def test_packaged_profiles_declare_consistent_starts(self) -> None:
        profiles = benchmark_profiles.read_profiles()
        for name, policy in profiles.items():
            with self.subTest(profile=name):
                parsed = start.read_start_policy(name, profiles)
                self.assertEqual(
                    (parsed.warmup_updates, parsed.start_mode), (policy["warmup_updates"], policy["start_mode"])
                )
        camera = profiles["benchmark_camera"]
        self.assertIn("default", camera["render_sharing_split"])
        self.assertEqual(
            {key: value for key, value in camera.items() if key != "render_sharing_split"},
            {
                "start_mode": "timeline_playback",
                "warmup_updates": 20,
                "validation_checks": ["rgb_golden", "segmentation"],
                "variants": {"default": "--num-frames 10 --num-cameras 2"},
            },
        )
        self.assertEqual(profiles["benchmark_mobility_gen_recording"]["start_mode"], "explicit_stepping")

    def test_profile_file_rejects_invalid_declarations(self) -> None:
        cases = (
            {"schema_version": 2, "profiles": {"benchmark_x": {}}},
            {"schema_version": 3, "profiles": {}},
            {"schema_version": 3, "profiles": {"x": {"start_mode": "timeline_playback", "warmup_updates": 1}}},
            {
                "schema_version": 3,
                "profiles": {"benchmark_x": {"start_mode": "explicit_stepping", "warmup_updates": 3}},
            },
            {"schema_version": 3, "profiles": {"benchmark_x": {"start_mode": "wall_clock", "warmup_updates": 0}}},
            {"schema_version": 3, "defaults": {"start_mode": "timeline_playback"}, "profiles": {"benchmark_x": {}}},
        )
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "profiles.json"
            for manifest in cases:
                path.write_text(json.dumps(manifest))
                with self.subTest(manifest=manifest), self.assertRaises(ValueError):
                    benchmark_profiles.read_profiles(path)


class TestStreamingDeferral(omni.kit.test.AsyncTestCase):
    """Product sets that render nothing while paused drain renderer streaming at the warmup boundary."""

    @staticmethod
    def entry(kind: str, camera_source: bool) -> dict:
        return {"kind": kind, "camera_source": camera_source}

    def test_sensor_only_sets_defer_and_sets_with_a_paused_camera_do_not(self) -> None:
        lidar = self.entry("time_driven", False)
        camera = self.entry("camera", True)
        tick_rate_camera = self.entry("time_driven", True)
        defer = base_benchmark._defer_paused_streaming
        self.assertTrue(defer({"/Render/Lidar": lidar, "/Render/Radar": lidar}))
        self.assertFalse(defer({"/Render/Lidar": lidar, "/Render/Viewport": camera}))
        self.assertFalse(defer({"/Render/Camera": camera}))
        self.assertTrue(defer({"/Render/Camera": camera, "/Render/TickRateCamera": tick_rate_camera}))
        # A nonrendering workload has no streaming to defer; it is ignored through `streaming_required` instead.
        self.assertFalse(defer({}))

    def test_boundary_drain_knows_whether_a_product_renders_while_paused(self) -> None:
        """The fixed warmup is told whether any declared product renders while the timeline is paused."""
        classes = {
            "/Render/Lidar": {"kind": "time_driven", "camera_source": False, "rate_hz": 10.0},
            "/Render/Camera": {"kind": "camera", "camera_source": True, "rate_hz": None},
        }
        captured = []
        core = SimpleNamespace(benchmark_name="benchmark_robots_o3dyn")
        for products, expected in ((["/Render/Lidar"], False), (["/Render/Lidar", "/Render/Camera"], True)):
            with ExitStack() as stack:
                for name, value in (
                    ("classify_render_products", lambda stage, paths: {path: classes[path] for path in paths}),
                    ("read_start_policy", lambda name, profiles: object()),
                    ("read_profiles", lambda: {}),
                    ("initialize_simulation", lambda: None),
                    ("export_physics_transforms", lambda: None),
                    ("FixedStepWarmup", lambda *args, **kwargs: captured.append(kwargs) or object()),
                ):
                    stack.enter_context(patch.object(base_benchmark, name, value))
                stack.enter_context(
                    patch.object(omni.usd, "get_context", lambda: SimpleNamespace(get_stage=lambda: None))
                )
                base_benchmark._BaseIsaacBenchmarkCore._begin_fixed_step_start(core, products, {})
            self.assertEqual(captured[-1]["has_paused_renderers"], expected, products)


class TestWarmupSizing(omni.kit.test.AsyncTestCase):
    """Physics steps per update and the sensor-derived minimum depend only on configuration."""

    def test_integral_steps_per_update(self) -> None:
        self.assertEqual(start.compute_steps_per_update(1 / 60, 1 / 60), 1)
        self.assertEqual(start.compute_steps_per_update(1 / 30, 1 / 60), 2)

    def test_nonintegral_or_invalid_steps_are_rejected(self) -> None:
        # A rounded loop step such as 0.01667 s accumulates an occasional extra physics step.
        cases = ((1 / 60, 1 / 90), (1 / 120, 1 / 60), (0.01667, 1 / 60), (0.0, 1 / 60), (1 / 60, float("nan")))
        for app_dt, physics_dt in cases:
            with self.subTest(app_dt=app_dt, physics_dt=physics_dt), self.assertRaises(ValueError):
                start.compute_steps_per_update(app_dt, physics_dt)

    def test_minimum_warmup_follows_slowest_sensor(self) -> None:
        self.assertEqual(start.compute_minimum_warmup_updates([], 1 / 60), 0)
        self.assertEqual(start.compute_minimum_warmup_updates([None, 0.0], 1 / 60), 0)
        self.assertEqual(start.compute_minimum_warmup_updates([10.0], 1 / 60), 14)
        self.assertEqual(start.compute_minimum_warmup_updates([20.0, 10.0, None], 1 / 60), 14)
        self.assertEqual(start.compute_minimum_warmup_updates([30.0], 1 / 30), 4)
        self.assertEqual(start.compute_minimum_warmup_updates([5.0], 1 / 60), 26)


class TestRunLoopAndPausedGuard(omni.kit.test.AsyncTestCase):
    """Playback needs a fixed step and synchronous rendering; paused readiness needs a held physics clock."""

    def test_missing_fixed_step_is_rejected(self) -> None:
        for run_loop in ({"manual_step_size_s": None}, {"manual_step_size_s": 0.0}, {}):
            with self.subTest(run_loop=run_loop), self.assertRaisesRegex(RuntimeError, "fixed-timestep"):
                start.require_fixed_step_size(run_loop)
        # Manual mode may be off while paused (full app); only the step size is needed then.
        start.require_fixed_step_size({"manual_mode": False, "manual_step_size_s": 1 / 60})

    def test_measurement_requires_synchronous_rendering_and_manual_mode(self) -> None:
        synchronous = {"manual_mode": True, "async_rendering": False, "async_rendering_low_latency": False}
        self.assertEqual(start.measurement_rendering_violations(synchronous), [])
        for change, reason in (
            ({"async_rendering": True}, "synchronous rendering"),
            ({"async_rendering_low_latency": True}, "synchronous rendering"),
            ({"manual_mode": False}, "fixed-timestep"),
        ):
            with self.subTest(change=change):
                violations = start.measurement_rendering_violations(dict(synchronous, **change))
                self.assertTrue(any(reason in violation for violation in violations))

    def test_paused_guard_rejects_stepping_or_playback(self) -> None:
        initial = {"physics_steps": 2, "physics_time_s": 2 / 60, "timeline_time_s": 0.0}
        start.check_physics_hold(initial, dict(initial), playing=False)
        with self.assertRaisesRegex(RuntimeError, "started playing"):
            start.check_physics_hold(initial, dict(initial), playing=True)
        with self.assertRaisesRegex(RuntimeError, "Physics advanced"):
            start.check_physics_hold(initial, dict(initial, physics_steps=3), playing=False)
        with self.assertRaisesRegex(RuntimeError, "Physics advanced"):
            start.check_physics_hold(initial, dict(initial, physics_time_s=0.05), playing=False)


class TestWarmupVerification(omni.kit.test.AsyncTestCase):
    """Verification compares the fixed warmup with its expected state and never asks for more updates."""

    def test_expected_state_passes(self) -> None:
        self.assertEqual(start.verify_warmup(evidence()), [])

    def test_step_time_and_update_mismatches_fail(self) -> None:
        cases = {
            "physics steps": evidence(physics_at_end={"physics_steps": 23, "physics_time_s": 22 / 60}),
            "physics time": evidence(physics_at_end={"physics_steps": 22, "physics_time_s": 23 / 60}),
            "warmup updates": evidence(updates_run=19),
            "not playing": evidence(timeline_playing_at_end=False),
            "loading started": evidence(loading_samples=[{"stage_loading": ["", 0, 1]}]),
        }
        for reason, value in cases.items():
            with self.subTest(reason=reason):
                self.assertTrue(any(reason in violation for violation in start.verify_warmup(value)))

    def test_sensor_output_must_exist_and_follow_play(self) -> None:
        missing = evidence(sensor_outputs={"/Render/lidar": []})
        stale = copy.deepcopy(evidence())
        stale["sensor_outputs"]["/Render/lidar"][0]["observed_physics_time_s"] = 2 / 60
        late = copy.deepcopy(evidence())
        late["sensor_outputs"]["/Render/lidar"][0]["observed_physics_time_s"] = 23 / 60
        no_aov = copy.deepcopy(evidence())
        no_aov["sensor_outputs"]["/Render/lidar"][0]["aovs"] = ["LdrColor"]
        failed = copy.deepcopy(evidence())
        failed["sensor_outputs"]["/Render/lidar"][0]["status"] = 3
        empty = copy.deepcopy(evidence())
        empty["sensor_outputs"]["/Render/lidar"][0]["resolution"] = [0, 0]
        for value in (missing, stale, late, no_aov, failed, empty):
            with self.subTest(outputs=value["sensor_outputs"]):
                self.assertTrue(any("/Render/lidar" in violation for violation in start.verify_warmup(value)))

    def test_explicit_stepping_requires_paused_timeline(self) -> None:
        explicit = evidence(
            start_mode=start.EXPLICIT_STEPPING,
            warmup_updates=0,
            updates_run=0,
            physics_at_end={"physics_steps": 2, "physics_time_s": 2 / 60},
            expected_physics_steps=2,
            expected_physics_time_s=2 / 60,
            timeline_playing_at_end=False,
            time_driven_products=[],
            sensor_outputs={},
        )
        self.assertEqual(start.verify_warmup(explicit), [])
        self.assertTrue(start.verify_warmup(dict(explicit, timeline_playing_at_end=True)))


class _FakeKit:
    """Timeline, physics, and app stubs that step physics only while the timeline plays."""

    def __init__(self, steps_per_update: int = 1, extra_step_at: int | None = None) -> None:
        self.app_dt = steps_per_update / 60
        self.playing = False
        self.steps = 2
        self.update_number = 100
        self.steps_per_update = steps_per_update
        self.extra_step_at = extra_step_at
        self.streaming = False
        self.eco_mode = True
        self.stage_loading = 0
        self.observers = {}
        self.manual_mode = True
        self.async_rendering = False
        self.full_app = False
        self.pending_async = None
        self.physics_dt = 1 / 60

    def play(self) -> None:
        self.playing = True
        self.eco_mode = False
        if self.full_app:
            # isaacsim.core.throttling: manual mode on the play event, async off one update later.
            self.manual_mode = True
            self.pending_async = False

    def pause(self) -> None:
        self.playing = False
        self.eco_mode = True

    def update(self) -> None:
        self.update_number += 1
        if self.pending_async is not None:
            self.async_rendering, self.pending_async = self.pending_async, None
        if self.playing:
            self.steps += self.steps_per_update
            if self.update_number == self.extra_step_at:
                self.steps += 1

    def physics_state(self) -> dict:
        return {"physics_steps": self.steps, "physics_time_s": self.steps / 60, "timeline_time_s": 0.0}

    def app_snapshot(self) -> dict:
        return {
            "app_ms": float(self.update_number),
            "app_update": self.update_number,
            "stage_id": 1,
            "stage_loading": ["", 0, self.stage_loading],
            "renderer_streaming": self.streaming,
        }

    @contextmanager
    def patched(
        self, manual_mode: bool = True, async_rendering: bool = False, full_app: bool = False
    ) -> Iterator[None]:
        """Route the start module's runtime reads to this fake for the duration of the context.

        This patches process-global Kit accessors; never await inside this context.

        Args:
            manual_mode: Initial fixed-timestep run-loop mode.
            async_rendering: Initial async rendering setting.
            full_app: Emulate the full app's throttling on play.

        Yields:
            None: The patched context.
        """
        self.manual_mode, self.async_rendering, self.full_app = manual_mode, async_rendering, full_app
        settings = SimpleNamespace(
            get=lambda name: self.eco_mode if name == "/rtx/ecoMode/enabled" else None,
            set_bool=lambda name, value: setattr(self, "eco_mode", value),
            get_as_bool=lambda name: {
                "/app/runLoops/main/manualModeEnabled": self.manual_mode,
                "/app/runLoops/main/rateLimitEnabled": False,
                "/app/asyncRendering": self.async_rendering,
                "/app/asyncRenderingLowLatency": False,
            }[name],
        )
        runner = SimpleNamespace(get_manual_mode=lambda: self.manual_mode, get_manual_step_size=lambda: self.app_dt)
        app = SimpleNamespace(
            get_update_number=lambda: self.update_number,
            get_time_since_start_ms=lambda: float(self.update_number),
        )

        def observe_event(observer_name: str, event_name: str, on_event: object) -> object:
            self.observers[event_name] = on_event
            return object()

        with ExitStack() as stack:
            for target, name, value in (
                (app_utils, "is_playing", lambda: self.playing),
                (app_utils, "play", lambda **_: self.play()),
                (app_utils, "pause", lambda **_: self.pause()),
                (omni.usd, "get_context", lambda: SimpleNamespace()),
                (omni.hydratexture, "acquire_hydra_texture_factory_interface", lambda: None),
                (omni.kit.app, "get_app", lambda: app),
                (_loop, "acquire_loop_interface", lambda: runner),
                (carb.settings, "get_settings", lambda: settings),
                (carb.eventdispatcher, "get_eventdispatcher", lambda: SimpleNamespace(observe_event=observe_event)),
                (SimulationManager, "get_physics_dt", lambda: self.physics_dt),
                (loading, "physics_state", self.physics_state),
                (loading, "app_snapshot", self.app_snapshot),
            ):
                stack.enter_context(patch.object(target, name, value))
            yield


class TestFixedStepWarmup(omni.kit.test.AsyncTestCase):
    """The warmup plays, runs exactly N updates, and verifies instead of waiting."""

    def run_warmup(
        self,
        kit: _FakeKit,
        policy: object,
        products: tuple = (),
        on_update: object = None,
        drain_timeout_seconds: float = 300.0,
        has_paused_renderers: bool = True,
        **modules: bool,
    ) -> tuple[object, int]:
        with kit.patched(**modules):
            warmup = start.FixedStepWarmup(
                policy,
                products,
                {},
                {path: 10.0 for path in products},
                drain_timeout_seconds=drain_timeout_seconds,
                has_paused_renderers=has_paused_renderers,
            )
            warmup._factory = SimpleNamespace(get_hydra_texture_from_handle=lambda handle: handle)
            updates = 0
            try:
                for _ in warmup.steps():
                    kit.update()
                    updates += 1
                    if on_update is not None:
                        on_update(warmup, updates)
            finally:
                warmup.close()
            return warmup, updates

    @staticmethod
    def deliver_scan(warmup: object, path: str) -> None:
        texture = SimpleNamespace(
            get_render_product_path=lambda: path,
            get_frame_info=lambda result: {"frame_number": 7, "status": 0, "resolution": (1, 1)},
            get_aov_info=lambda result: [{"name": "GenericModelOutput"}],
        )
        warmup._on_frame(SimpleNamespace(payload={"handle": texture, "result_handle": 1}))

    def test_fixed_updates_reach_expected_steps(self) -> None:
        kit = _FakeKit()

        def scan(warmup: object, updates: int) -> None:
            if updates == 7:
                self.deliver_scan(warmup, "/Render/lidar")

        warmup, updates = self.run_warmup(kit, start.StartPolicy(20, start.TIMELINE_PLAYBACK), ("/Render/lidar",), scan)
        self.assertEqual(updates, 20)
        self.assertEqual(kit.steps, 22)
        self.assertEqual(warmup.evidence["violations"], [])
        self.assertEqual(warmup.evidence["minimum_warmup_updates"], 14)
        self.assertEqual(warmup.product_evidence()["/Render/lidar"]["outputs"], 1)
        self.assertEqual(
            set(kit.observers),
            {omni.hydratexture.GLOBAL_EVENT_DRAWABLE_CHANGED, "omni.streamingstatus:streaming_status"},
        )

    def test_sensor_minimum_raises_declared_warmup(self) -> None:
        kit = _FakeKit()

        def scan(warmup: object, updates: int) -> None:
            if updates == 7:
                self.deliver_scan(warmup, "/Render/lidar")

        warmup, updates = self.run_warmup(kit, start.StartPolicy(5, start.TIMELINE_PLAYBACK), ("/Render/lidar",), scan)
        self.assertEqual((updates, warmup.warmup_updates, kit.steps), (14, 14, 16))

    def test_extra_physics_step_fails_without_waiting(self) -> None:
        kit = _FakeKit(extra_step_at=105)
        with self.assertRaisesRegex(RuntimeError, "physics steps 23 differ from expected 22"):
            self.run_warmup(kit, start.StartPolicy(20, start.TIMELINE_PLAYBACK))
        self.assertEqual(kit.update_number, 120)

    def test_missing_sensor_output_fails_after_exactly_n_updates(self) -> None:
        kit = _FakeKit()
        with self.assertRaisesRegex(RuntimeError, "no output.*?/Render/lidar"):
            self.run_warmup(kit, start.StartPolicy(20, start.TIMELINE_PLAYBACK), ("/Render/lidar",))
        self.assertEqual(kit.update_number, 120)

    def test_loading_during_warmup_fails(self) -> None:
        kit = _FakeKit()

        def stream(warmup: object, updates: int) -> None:
            kit.stage_loading = 1 if updates == 3 else 0

        with self.assertRaisesRegex(RuntimeError, "USD stage loading started"):
            self.run_warmup(kit, start.StartPolicy(20, start.TIMELINE_PLAYBACK), (), stream)

    def test_streaming_during_warmup_is_recorded(self) -> None:
        kit = _FakeKit()

        def stream(warmup: object, updates: int) -> None:
            kit.streaming = 3 <= updates <= 5

        warmup, updates = self.run_warmup(kit, start.StartPolicy(20, start.TIMELINE_PLAYBACK), (), stream)
        self.assertEqual((updates, kit.steps, warmup.evidence["violations"]), (20, 22, []))
        self.assertEqual(warmup.evidence["streaming_busy_updates"], [3, 4, 5])
        self.assertEqual(warmup.evidence["boundary_drain"]["outcome"], "not_needed")

    def test_idle_streaming_at_the_boundary_needs_no_drain(self) -> None:
        kit = _FakeKit()
        warmup, updates = self.run_warmup(kit, start.StartPolicy(20, start.TIMELINE_PLAYBACK))
        self.assertEqual((updates, kit.update_number, kit.playing), (20, 120, True))
        self.assertEqual(
            (warmup.evidence["boundary_drain"]["updates"], warmup.evidence["boundary_drain"]["outcome"]),
            (0, "not_needed"),
        )

    def test_busy_streaming_at_the_boundary_drains_with_physics_held(self) -> None:
        kit = _FakeKit()
        timeline_states = []
        eco_states = []

        def stream(warmup: object, updates: int) -> None:
            # Busy from the last warmup update through the fourth render-only update.
            kit.streaming = 20 <= updates <= 23
            if updates > 20:
                timeline_states.append(kit.playing)
                eco_states.append(kit.eco_mode)

        eco_before_play = []
        original_play = kit.play

        def play() -> None:
            eco_before_play.append(kit.eco_mode)
            original_play()

        with patch.object(kit, "play", play):
            warmup, updates = self.run_warmup(kit, start.StartPolicy(20, start.TIMELINE_PLAYBACK), (), stream)
        drain = warmup.evidence["boundary_drain"]
        self.assertEqual((updates, drain["updates"], drain["outcome"]), (24, 4, "drained"))
        self.assertEqual(timeline_states, [False] * 4)
        self.assertEqual(eco_states, [False] * 4)
        self.assertEqual(eco_before_play, [True, True])
        # Physics stops at the warmup boundary and the timeline plays again for measurement.
        self.assertEqual((kit.steps, kit.playing, warmup.evidence["violations"]), (22, True, []))
        self.assertEqual(drain["physics_before"], drain["physics_after"])
        self.assertEqual(warmup.evidence["physics_at_end"]["physics_steps"], 22)
        self.assertEqual(warmup.evidence["completed_app_update"], 124)
        kit.update()
        self.assertEqual(kit.steps, 23)

    def test_boundary_drain_timeout_fails(self) -> None:
        kit = _FakeKit()

        def stream(warmup: object, updates: int) -> None:
            kit.streaming = updates >= 20

        # One simulated second per wall-clock read: the 5 s budget expires after a fixed number of drain updates.
        clock = iter(range(1000))
        with (
            patch.object(start, "time", SimpleNamespace(monotonic=lambda: float(next(clock)))),
            self.assertRaisesRegex(RuntimeError, "renderer streaming did not finish"),
        ):
            self.run_warmup(kit, start.StartPolicy(20, start.TIMELINE_PLAYBACK), (), stream, drain_timeout_seconds=5.0)
        self.assertEqual((kit.steps, kit.update_number), (22, 125))

    def test_unrendered_boundary_drain_is_bounded_and_recorded(self) -> None:
        """Without a paused-rendering product, stuck streaming is recorded after a short budget, not fatal."""
        kit = _FakeKit()

        def stream(warmup: object, updates: int) -> None:
            kit.streaming = updates >= 20
            # The streaming status names the busy systems: before the boundary, then during the drain.
            if updates in (19, 24):
                detail = {"textures": 3 if updates == 19 else 1}
                warmup._on_streaming(SimpleNamespace(payload={"isBusy": True, "DetailedStatus": detail}))

        # One simulated second per wall-clock read: only the 10 s unrendered budget applies, not the 300 s one.
        clock = iter(range(1000))
        with (
            patch.object(start, "time", SimpleNamespace(monotonic=lambda: float(next(clock)))),
            patch.object(carb, "log_warn") as warn,
        ):
            warmup, updates = self.run_warmup(
                kit, start.StartPolicy(20, start.TIMELINE_PLAYBACK), (), stream, has_paused_renderers=False
            )
        self.assertEqual(warn.call_count, 1)
        drain = warmup.evidence["boundary_drain"]
        self.assertEqual((drain["outcome"], drain["timeout_s"]), (start.UNSETTLED_WITHOUT_PAUSED_RENDER, 10.0))
        self.assertEqual((drain["busy_at_boundary"], drain["busy_at_end"]), ("{'textures': 3}", "{'textures': 1}"))
        self.assertEqual(warmup.evidence["violations"], [])
        # Physics stays at the warmup boundary and measurement resumes playing.
        self.assertEqual((kit.steps, kit.playing), (22, True))
        self.assertEqual(drain["physics_before"], drain["physics_after"])

    def test_unrendered_boundary_drain_still_ends_early_when_loaders_finish(self) -> None:
        """Asynchronous loaders that finish without rendering still drain the boundary."""
        kit = _FakeKit()

        def stream(warmup: object, updates: int) -> None:
            kit.streaming = 20 <= updates <= 31

        warmup, _ = self.run_warmup(
            kit, start.StartPolicy(20, start.TIMELINE_PLAYBACK), (), stream, has_paused_renderers=False
        )
        self.assertEqual(
            (warmup.evidence["boundary_drain"]["outcome"], warmup.evidence["boundary_drain"]["updates"]),
            ("drained", 12),
        )

    def test_boundary_checks_run_after_the_drain(self) -> None:
        kit = _FakeKit()

        def stream(warmup: object, updates: int) -> None:
            kit.streaming = updates == 20
            if updates == 21:
                kit.async_rendering = True

        with self.assertRaisesRegex(RuntimeError, "synchronous rendering while measuring"):
            self.run_warmup(kit, start.StartPolicy(20, start.TIMELINE_PLAYBACK), (), stream)

    def test_nonrendering_workload_ignores_streaming(self) -> None:
        kit = _FakeKit()
        kit.streaming = True
        with kit.patched():
            warmup = start.FixedStepWarmup(start.StartPolicy(20, start.TIMELINE_PLAYBACK), streaming_required=False)
            for _ in warmup.steps():
                kit.update()
            warmup.close()
        self.assertEqual((warmup.evidence["streaming_policy"], warmup.evidence["violations"]), ("ignored", []))

    def test_playing_timeline_is_rejected(self) -> None:
        kit = _FakeKit()
        kit.playing = True
        with self.assertRaisesRegex(RuntimeError, "not playing"):
            self.run_warmup(kit, start.StartPolicy(20, start.TIMELINE_PLAYBACK))
        self.assertEqual(kit.update_number, 100)

    def test_wall_clock_run_loop_is_rejected_before_the_first_update(self) -> None:
        kit = _FakeKit()
        with self.assertRaisesRegex(RuntimeError, "fixed-timestep"):
            self.run_warmup(kit, start.StartPolicy(20, start.TIMELINE_PLAYBACK), manual_mode=False)
        self.assertEqual((kit.update_number, kit.steps), (100, 2))

    def test_paused_async_rendering_is_allowed_when_playback_is_synchronous(self) -> None:
        # Full app: async rendering and no manual mode while paused; throttling switches on play.
        kit = _FakeKit()
        warmup, updates = self.run_warmup(
            kit, start.StartPolicy(20, start.TIMELINE_PLAYBACK), manual_mode=False, async_rendering=True, full_app=True
        )
        modes = warmup.evidence["rendering_mode"]
        self.assertEqual((updates, kit.steps, warmup.evidence["violations"]), (20, 22, []))
        self.assertEqual(
            (modes["paused_readiness"]["async_rendering"], modes["paused_readiness"]["manual_mode"]), (True, False)
        )
        self.assertEqual((modes["at_play"]["async_rendering"], modes["at_play"]["manual_mode"]), (True, True))
        self.assertFalse(modes["first_warmup_update"]["async_rendering"])
        self.assertEqual((modes["boundary"]["async_rendering"], modes["boundary"]["manual_mode"]), (False, True))

    def test_async_rendering_at_the_boundary_fails(self) -> None:
        kit = _FakeKit()
        with self.assertRaisesRegex(RuntimeError, "synchronous rendering while measuring"):
            self.run_warmup(kit, start.StartPolicy(20, start.TIMELINE_PLAYBACK), async_rendering=True)
        self.assertEqual(kit.update_number, 120)

    def test_manual_mode_off_at_the_boundary_fails(self) -> None:
        kit = _FakeKit()

        def leave_manual_mode(warmup: object, updates: int) -> None:
            if updates == 10:
                kit.manual_mode = False

        with self.assertRaisesRegex(RuntimeError, "fixed-timestep main run loop during playback"):
            self.run_warmup(kit, start.StartPolicy(20, start.TIMELINE_PLAYBACK), (), leave_manual_mode)

    def test_explicit_stepping_never_plays(self) -> None:
        kit = _FakeKit()
        warmup, updates = self.run_warmup(kit, start.StartPolicy(0, start.EXPLICIT_STEPPING))
        self.assertEqual((updates, kit.steps, kit.playing), (0, 2, False))
        self.assertEqual(warmup.evidence["violations"], [])

    def test_explicit_stepping_accepts_any_physics_rate(self) -> None:
        kit = _FakeKit()
        kit.physics_dt = 0.005
        with kit.patched():
            warmup = start.FixedStepWarmup(start.StartPolicy(0, start.EXPLICIT_STEPPING))
            self.assertEqual(list(warmup.steps()), [])
            warmup.close()
        self.assertEqual((warmup.steps_per_update, warmup.evidence["violations"]), (0, []))
        with kit.patched(), self.assertRaisesRegex(ValueError, "integral multiple"):
            start.FixedStepWarmup(start.StartPolicy(20, start.TIMELINE_PLAYBACK))

    def test_zero_warmup_plays_at_the_boundary(self) -> None:
        kit = _FakeKit()
        warmup, updates = self.run_warmup(kit, start.StartPolicy(0, start.TIMELINE_PLAYBACK))
        self.assertEqual((updates, kit.steps, kit.playing), (0, 2, True))
        self.assertEqual(warmup.evidence["violations"], [])

    def test_two_steps_per_update_are_counted(self) -> None:
        kit = _FakeKit(steps_per_update=2)
        warmup, _ = self.run_warmup(kit, start.StartPolicy(20, start.TIMELINE_PLAYBACK))
        self.assertEqual((warmup.steps_per_update, kit.steps, warmup.evidence["expected_physics_steps"]), (2, 42, 42))
        self.assertEqual(warmup.evidence["violations"], [])
