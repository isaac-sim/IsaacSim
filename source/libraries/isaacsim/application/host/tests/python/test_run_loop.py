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

"""The host run loop over a real simulation: pacing, paused redraws, step, stop (reset) and scene switches."""

from __future__ import annotations

import platform
import sys
import threading
import time
from collections.abc import Callable, Iterator
from pathlib import Path
from types import SimpleNamespace
from typing import TYPE_CHECKING, Any
from unittest.mock import Mock

import isaacsim.context.usd  # noqa: F401 - a declared dependency; a broken install fails the suite
import numpy as np
import pytest
from isaacsim.application.host.impl import run_loop
from isaacsim.application.host.impl.commands import Command, TimeTarget
from isaacsim.application.host.impl.run_loop import (
    IDLE_WAIT_SECONDS,
    MAX_STEP_COUNT,
    RunState,
    SimulationHost,
    _WorldGate,
)
from isaacsim.application.host.impl.transport import ReloadingError
from isaacsim.application.host.impl.world import NativeParticipant, RendererMode, RendererPlan, World
from isaacsim.simulation import Period, RationalRate
from isaacsim_test import SIMULATION_STAGE_HEADER

if TYPE_CHECKING:
    from isaacsim.context.local import LocalContext

RATE = RationalRate(60)
PERIOD = Period(RATE)
FRAME_NS = PERIOD.time_at(1) + 1


def stage_text(value: float) -> str:
    """Provide stage text behavior for the test.

    Args:
        value: Value to validate and apply.

    Returns:
        Value supplied by the test fixture.
    """
    return SIMULATION_STAGE_HEADER + f"""def Xform "World"
{{
    custom double value = {value}
}}
"""


def opener(scene: str, wake: Callable[[], None]) -> World:
    """Provide opener behavior for the test.

    Args:
        scene: Scene identifier or file path.
        wake: Callback waking the host after new work arrives.

    Returns:
        Value supplied by the test fixture.
    """
    text = Path(scene).read_text()
    if "broken" in text:
        raise RuntimeError("cannot open a broken scene")
    return World.open(text, scene=scene, rate=RATE, on_capture_submit=wake)


@pytest.fixture
def scene(tmp_path: Path) -> Path:
    """Provide scene behavior for the test.

    Args:
        tmp_path: Temporary directory for this test.

    Returns:
        Value supplied by the test fixture.
    """
    path = tmp_path / "scene.usda"
    path.write_text(stage_text(1.0))
    return path


@pytest.fixture
def host(scene: Path) -> Iterator[SimulationHost]:
    """Provide host behavior for the test.

    Args:
        scene: Scene identifier or file path.

    Yields:
        The initialized test resource, released after the test.
    """
    simulation = SimulationHost(opener, str(scene))
    opened: list[int] = []
    simulation.add_world_listener(lambda world: opened.append(id(world)))
    simulation.opened = opened
    simulation.start()
    yield simulation
    simulation.shutdown()


def wait_until(condition: Callable[[], bool], timeout_s: float = 10.0) -> None:
    """Provide wait until behavior for the test.

    Args:
        condition: Test input for condition.
        timeout_s: Maximum wait in seconds.
    """
    deadline = time.monotonic() + timeout_s
    while not condition():
        assert time.monotonic() < deadline, "condition not met in time"
        time.sleep(0.01)


def command(host: SimulationHost, verb: str, **args: object) -> Command:
    """Provide command behavior for the test.

    Args:
        host: Test input for host.
        verb: Test input for verb.
        **args: Positional arguments forwarded to the test double.

    Returns:
        Value supplied by the test fixture.
    """
    submitted = host.inbox.submit(Command(verb, dict(args)))
    assert submitted.completed.wait(5)
    return submitted


def redraw(host: SimulationHost) -> None:
    """Request a redraw and wait for its step to complete.

    Args:
        host: Test input for host.
    """
    steps = host.progress.steps
    host.request_redraw()
    wait_until(lambda: host.progress.steps > steps)


def value(host: SimulationHost) -> float:
    """Provide value behavior for the test.

    Args:
        host: Test input for host.

    Returns:
        Value supplied by the test fixture.
    """
    with host.reading() as world:
        return float(np.asarray(world.published.read(["/World"], "value").numpy())[0])


def test_the_first_frame_is_rendered_at_simulation_time_zero(host: SimulationHost) -> None:
    """Verify the first frame is rendered at simulation time zero.

    Args:
        host: Test input for host.
    """
    assert host.progress.steps == 1 and host.progress.sim_time_ns == 0 and host.progress.owner_time_ns == 1
    assert host.run_state is RunState.STOPPED and len(host.opened) == 1
    time.sleep(0.3)
    assert host.progress.steps == 1
    status = host.status()
    assert status["run_state"] == "stopped" and status["step_count"] == 0 and status["failure"] is None
    assert status["capture"]["activation"] == 1 and status["commands"]["pending"] == 0
    assert status["sim_time_ns"] == 0 and status["presentation_time_ns"] == 1 and status["sim_epoch"] == 0
    with host.reading() as world:
        assert all(world.simulation.is_participant_suspended(name) for name in world.simulation_participants)


@pytest.mark.parametrize("redraws", [2, 4])
def test_initial_redraws_do_not_accumulate_simulation_steps(host: SimulationHost, redraws: int) -> None:
    """Loading and viewport redraws publish frames without accumulating simulation steps."""
    for _ in range(redraws):
        redraw(host)
    assert host.progress.steps == redraws + 1
    assert host.status()["sim_time_ns"] == 0
    assert host.status()["step_count"] == 0


def test_a_paused_write_renders_by_stepping_exactly_one_frame(host: SimulationHost) -> None:
    """Verify a paused write renders by stepping exactly one frame.

    Args:
        host: Test input for host.
    """
    with host.reading() as world:
        future = world.commands.submit("/World", "value", lambda view: view.write(["/World"], "value", np.array([5.0])))
        generation = host.progress.generation
    applied_at = future.result(timeout=5)
    progress = host.wait_for_time(applied_at, generation, 5)
    # Rendered by a presentation frame: owner time moved, simulation time did not.
    assert progress.steps == 2 and progress.owner_time_ns == FRAME_NS and progress.sim_time_ns == 0
    assert host.status()["step_count"] == 0
    assert value(host) == 5.0
    time.sleep(0.2)
    assert host.progress.steps == 2


def test_redraw_requests_step_once(host: SimulationHost) -> None:
    """Verify redraw requests step once.

    Args:
        host: Test input for host.
    """
    host.request_redraw()
    wait_until(lambda: host.progress.steps == 2)
    time.sleep(0.2)
    assert host.progress.steps == 2


def test_step_advances_exactly_the_requested_frames(host: SimulationHost) -> None:
    # Stepping leaves the world part-way through its timeline: paused, not stopped.
    """Verify step advances exactly the requested frames.

    Args:
        host: Test input for host.
    """
    assert command(host, "step", count=3).result == "paused"
    wait_until(lambda: host.progress.steps == 4)
    assert host.progress.sim_time_ns == PERIOD.time_at(3)
    time.sleep(0.2)
    assert host.progress.steps == 4
    with host.reading() as world:
        assert not world.running and world.simulation.is_participant_suspended(world.clock.identity)
    assert host.status()["step_count"] == 3
    # Redraws in between do not count as simulated frames.
    for _ in range(3):
        redraw(host)
    assert host.status()["step_count"] == 3
    command(host, "step")
    wait_until(lambda: host.progress.sim_time_ns == PERIOD.time_at(4))
    time.sleep(0.2)
    assert host.progress.sim_time_ns == PERIOD.time_at(4)
    assert host.status()["step_count"] == 4
    assert command(host, "step", count=0).error.startswith("ValueError")


def test_play_does_not_outrun_the_wall_clock_and_pause_freezes(host: SimulationHost) -> None:
    """Verify play is paced, makes progress, and freezes when paused.

    Args:
        host: Test input for host.
    """
    started = time.monotonic()
    command(host, "play")
    wait_until(lambda: host.progress.sim_time_ns >= 500_000_000)
    simulated = host.progress.sim_time_ns / 1e9
    elapsed = time.monotonic() - started
    assert host.run_state is RunState.PLAYING
    # The loop drops missed intervals on a busy runner, so slow progress is valid.
    # It must still advance and never run ahead, apart from the first immediate frame.
    assert simulated < elapsed + 2 * FRAME_NS / 1e9
    command(host, "pause")
    frozen = host.progress.sim_time_ns
    time.sleep(0.2)
    assert host.progress.sim_time_ns == frozen and host.run_state is RunState.PAUSED
    frames = PERIOD.index_at_or_after(frozen)
    command(host, "step")
    wait_until(lambda: host.progress.sim_time_ns > frozen)
    assert host.progress.sim_time_ns == PERIOD.time_at(frames + 1)
    assert host.run_state is RunState.PAUSED


def test_play_after_pause_continues_simulation_time(host: SimulationHost, monkeypatch: pytest.MonkeyPatch) -> None:
    """Verify play after pause continues simulation time.

    Args:
        host: Test input for host.
        monkeypatch: Fixture restoring the frame observer after the test.
    """
    command(host, "play")
    wait_until(lambda: host.progress.sim_time_ns >= 100_000_000)
    command(host, "pause")
    time.sleep(0.05)
    paused_at = host.progress.sim_time_ns
    with host.reading() as world:
        epoch = world.clock.epoch
    for _ in range(5):
        redraw(host)
    time.sleep(0.05)
    assert host.progress.sim_time_ns == paused_at
    owner_before_play = host.progress.owner_time_ns
    assert owner_before_play > paused_at
    resumed = threading.Event()
    frame_times: list[int] = []
    original_step = World.step_simulation_frame

    def record_step(world: World) -> int:
        """Capture completed frame times on the loop thread before it advances again.

        Args:
            world: World being advanced by the host.

        Returns:
            Simulation time after the frame.
        """
        timestamp = original_step(world)
        frame_times.append(timestamp)
        resumed.set()
        return timestamp

    monkeypatch.setattr(World, "step_simulation_frame", record_step)
    command(host, "play")
    assert resumed.wait(5), "simulation did not resume"
    command(host, "pause")
    # Check the actual first frame, even if the test thread was descheduled for several frames.
    assert frame_times[0] == PERIOD.time_at(PERIOD.index_at_or_after(paused_at) + 1)
    with host.reading() as world:
        assert world.clock.epoch > epoch
    assert host.status()["sim_epoch"] > epoch


def test_stop_resets_to_a_fresh_world(host: SimulationHost) -> None:
    """Verify stop resets to a fresh world.

    Args:
        host: Test input for host.
    """
    with host.reading() as world:
        world.commands.submit("/World", "value", lambda view: view.write(["/World"], "value", np.array([9.0])))
    wait_until(lambda: host.progress.steps >= 2)
    assert value(host) == 9.0
    command(host, "play")
    generation = host.progress.generation
    command(host, "stop")
    wait_until(lambda: host.progress.generation > generation and host.progress.owner_time_ns == 1)
    assert host.progress.sim_time_ns == 0
    assert host.status()["step_count"] == 0
    assert host.run_state is RunState.STOPPED and value(host) == 1.0 and len(host.opened) == 2
    with pytest.raises(ReloadingError):
        host.wait_for_time(10**12, generation, 1)


def test_a_reset_releases_the_freed_heap_after_the_next_world_renders(
    host: SimulationHost, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Verify a reset returns the freed heap once, after closing the old world and rendering the new first frame.

    Args:
        host: Test input for host.
        monkeypatch: Fixture replacing the heap release and the world close with recorders.
    """
    events: list[object] = []
    monkeypatch.setattr(
        run_loop,
        "_release_freed_heap",
        lambda: events.append(("release", host.progress.generation, host.progress.owner_time_ns)),
    )
    with host.reading() as world:
        close = world.close

        def recorded_close() -> None:
            close()
            events.append("close")

        monkeypatch.setattr(world, "close", recorded_close)
    host.add_world_listener(lambda world: events.append("open"))
    generation = host.progress.generation
    command(host, "stop")
    wait_until(lambda: len(events) == 3)
    assert events == ["close", "open", ("release", generation + 1, 1)]


def test_releasing_the_freed_heap_trims_every_arena(monkeypatch: pytest.MonkeyPatch) -> None:
    """Verify the heap release asks ``malloc_trim`` for every free page and is a no-op without it.

    Args:
        monkeypatch: Fixture replacing the C function with a recorder.
    """
    calls: list[int] = []
    monkeypatch.setattr(run_loop, "_MALLOC_TRIM", calls.append)
    run_loop._release_freed_heap()
    assert calls == [0]
    monkeypatch.setattr(run_loop, "_MALLOC_TRIM", None)
    run_loop._release_freed_heap()
    assert calls == [0]


@pytest.mark.skipif(sys.platform != "linux" or platform.libc_ver()[0] != "glibc", reason="glibc only")
def test_malloc_trim_is_found_with_glibc() -> None:
    """Verify the heap release finds ``malloc_trim`` in a glibc process."""
    trim = run_loop._find_malloc_trim()
    assert trim is not None
    assert trim(0) in (0, 1)


def test_scene_switches_report_progress_and_fall_back(host: SimulationHost, scene: Path, tmp_path: Path) -> None:
    """Verify scene switches report progress and fall back.

    Args:
        host: Test input for host.
        scene: Scene identifier or file path.
        tmp_path: Temporary directory for this test.
    """
    other = tmp_path / "other.usda"
    other.write_text(stage_text(3.0))
    with pytest.raises(FileNotFoundError):
        host.open_scene(str(tmp_path / "missing.usda"))
    command(host, "step", count=2)
    wait_until(lambda: host.progress.sim_time_ns == PERIOD.time_at(2))
    assert host.open_scene(str(other)) == {"accepted": True, "path": str(other.resolve())}
    wait_until(lambda: not host.scene_state()["loading"] and value(host) == 3.0)
    assert host.scene_state() == {"path": str(other.resolve()), "loading": False, "error": None}
    assert host.status()["step_count"] == 0
    broken = tmp_path / "broken.usda"
    broken.write_text("broken")
    host.open_scene(str(broken))
    wait_until(lambda: not host.scene_state()["loading"] and host.scene_state()["error"] is not None)
    assert "cannot open a broken scene" in host.scene_state()["error"]
    assert host.world_load_state() == (False, None)
    assert host.scene_state()["path"] == str(other.resolve()) and value(host) == 3.0


def test_reading_without_waiting_refuses_during_a_rebuild(host: SimulationHost) -> None:
    """Verify reading without waiting refuses during a rebuild.

    Args:
        host: Test input for host.
    """
    with host.reading(wait=False) as world:
        assert world.scene
    host._gate._writer = True  # noqa: SLF001 - simulate a rebuild in progress
    try:
        with pytest.raises(ReloadingError), host.reading(wait=False):
            pass
    finally:
        host._gate._writer = False  # noqa: SLF001


def test_a_failed_initial_scene_raises(tmp_path: Path) -> None:
    """Verify a failed initial scene raises.

    Args:
        tmp_path: Temporary directory for this test.
    """
    broken = tmp_path / "broken.usda"
    broken.write_text("broken")
    simulation = SimulationHost(opener, str(broken))
    with pytest.raises(RuntimeError, match="could not open"):
        simulation.start()
    simulation.shutdown()


def test_a_scheduled_command_applies_when_play_reaches_its_time(host: SimulationHost) -> None:
    """Verify a scheduled command applies when play reaches its time.

    Args:
        host: Test input for host.
    """
    target = 200_000_000
    paused = host.inbox.submit(Command("pause", time_target=TimeTarget.at(target)))
    command(host, "play")
    assert paused.completed.wait(5) and paused.error is None
    assert host.run_state is RunState.PAUSED
    # Applied by the first drain at or past the target: within one frame of it.
    assert target <= host.progress.sim_time_ns <= target + 2 * FRAME_NS
    assert host.status()["commands"]["last_rejected"] is None


def test_play_and_pause_cancel_pending_steps(host: SimulationHost) -> None:
    """Verify play and pause cancel pending steps.

    Args:
        host: Test input for host.
    """
    with host._lock:  # noqa: SLF001 - queue steps without letting the loop take them first
        host._pending_steps = 500  # noqa: SLF001
    command(host, "pause")
    assert host._pending_steps == 0  # noqa: SLF001
    with host._lock:  # noqa: SLF001
        host._pending_steps = 500  # noqa: SLF001
    command(host, "play")
    assert host._pending_steps == 0  # noqa: SLF001
    command(host, "pause")


@pytest.mark.parametrize("count", [0, MAX_STEP_COUNT + 1, 2.5, "3", True])
def test_step_counts_are_bounded_whole_numbers(host: SimulationHost, count: object) -> None:
    """Verify step counts are bounded whole numbers.

    Args:
        host: Test input for host.
        count: Test input for count.
    """
    assert command(host, "step", count=count).error.startswith("ValueError")
    assert command(host, "step", count=MAX_STEP_COUNT).error is None
    command(host, "pause")


def test_a_failed_step_pauses_and_play_refuses_until_stop(host: SimulationHost) -> None:
    """Verify a failed step pauses and play refuses until stop.

    Args:
        host: Test input for host.
    """
    with host.reading() as world:
        world.step_simulation_frame = lambda: (_ for _ in ()).throw(RuntimeError("participant timed out"))
    command(host, "play")
    wait_until(lambda: host.status()["failure"] is not None)
    assert "participant timed out" in host.status()["failure"] and host.run_state is RunState.PAUSED
    assert "stop to reset" in command(host, "play").error
    generation = host.progress.generation
    command(host, "stop")
    wait_until(lambda: host.progress.generation > generation and host.status()["failure"] is None)
    assert command(host, "play").error is None


def test_shutdown_ends_a_step_that_is_in_flight(scene: Path) -> None:
    """Verify shutdown ends a step that is in flight.

    Args:
        scene: Scene identifier or file path.
    """
    import isaacsim.simulation as orchestration

    release = threading.Event()
    workers: list[threading.Thread] = []

    def slow_opener(path: str, wake: Callable[[], None]) -> World:
        """Provide slow opener for the test.

        Args:
            path: USD prim path.
            wake: Test fixture or input value.

        Returns:
            Value supplied by the test helper.
        """
        world = opener(path, wake)
        world.simulation.attach_participant("slow", position=60)
        view = world.simulation.bind_view(orchestration.SimulationViewContext("slow", rate=RationalRate(60)))

        def work() -> None:
            """Provide work for the test."""
            activations = 0
            while view.step():
                activations += 1
                if activations == 3:
                    release.wait(10)

        workers.append(threading.Thread(target=work, daemon=True))
        workers[-1].start()
        return world

    simulation = SimulationHost(slow_opener, str(scene))
    simulation.start()
    command(simulation, "play")
    wait_until(lambda: simulation.progress.steps >= 2)
    time.sleep(0.2)
    started = time.monotonic()
    simulation.shutdown()
    release.set()
    workers[0].join(5)
    assert time.monotonic() - started < 5.0


class FrameCounter:
    """A fixed-rate native participant standing in for physics: counts its activations."""

    @staticmethod
    def make(fail_at: int | None = None) -> object:
        """Provide make behavior for the test.

        Args:
            fail_at: Test input for fail at.

        Returns:
            Value supplied by the test fixture.
        """
        import isaacsim.simulation as orchestration
        from isaacsim.common.interfaces import ISimulationView

        class Counter(orchestration.IViewParticipant):
            """Provide Counter for the test."""

            def __init__(self) -> None:
                super().__init__()
                self.times: list[tuple[int, int]] = []
                self.publishes: list[bool] = []
                self.next_time = 0

            def initialize(self, data: ISimulationView) -> None:
                """Provide initialize for the test.

                Args:
                    data: Test fixture or input value.
                """
                self.data = data

            def get_next_activation_time(self) -> int:
                """Provide get next activation time for the test.

                Returns:
                    Value supplied by the test helper.
                """
                return self.next_time

            def execute(self, activation: object) -> bool:
                """Provide execute for the test.

                Args:
                    activation: Test fixture or input value.

                Returns:
                    Value supplied by the test helper.
                """
                if fail_at is not None and len(self.times) == fail_at:
                    raise RuntimeError("the physics engine diverged")
                self.times.append((int(activation.time), int(activation.epoch)))
                self.publishes.append(bool(activation.publishes_output))
                self.next_time = PERIOD.time_at(PERIOD.index_at_or_after(int(activation.time)) + 1)
                return False

            def close(self) -> None:
                """Provide close for the test."""

        return Counter()


def test_registered_simulation_participants_run_only_with_the_clock(scene: Path) -> None:
    """Verify registered simulation participants run only with the clock.

    Args:
        scene: Scene identifier or file path.
    """
    counters: list[object] = []

    def physics_opener(path: str, wake: Callable[[], None]) -> World:
        """Provide physics opener for the test.

        Args:
            path: USD prim path.
            wake: Test fixture or input value.

        Returns:
            Value supplied by the test helper.
        """
        counter = FrameCounter.make()
        counters.append(counter)
        participants = [NativeParticipant("physics", counter, 70, simulation=True)]
        return World.open(
            Path(path).read_text(), scene=path, rate=RATE, on_capture_submit=wake, participants=lambda: participants
        )

    simulation = SimulationHost(physics_opener, str(scene))
    simulation.start()
    try:
        counter = counters[0]
        with simulation.reading() as world:
            assert world.simulation_participants == (world.clock.identity, "physics")
            assert world.simulation.is_participant_suspended("physics")
        for _ in range(3):
            redraw(simulation)
        time.sleep(0.1)
        assert counter.times == []
        command(simulation, "step", count=2)
        wait_until(lambda: simulation.progress.sim_time_ns == PERIOD.time_at(2))
        time.sleep(0.1)
        assert [own for own, _ in counter.times] == [PERIOD.time_at(0), PERIOD.time_at(1)]
        with simulation.reading() as world:
            assert world.simulation.is_participant_suspended("physics")
    finally:
        simulation.shutdown()


def test_a_native_participant_publishes_at_its_output_rate(scene: Path) -> None:
    """Verify a world attaches a native participant with its output rate.

    Args:
        scene: Scene identifier or file path.
    """
    counters: list[object] = []

    def physics_opener(path: str, wake: Callable[[], None]) -> World:
        """Open a world whose physics stand-in publishes at half its rate.

        Args:
            path: USD prim path.
            wake: Test fixture or input value.

        Returns:
            The opened world.
        """
        counter = FrameCounter.make()
        counters.append(counter)
        participants = [NativeParticipant("physics", counter, 70, simulation=True, output_rate=RationalRate(30))]
        return World.open(
            Path(path).read_text(), scene=path, rate=RATE, on_capture_submit=wake, participants=lambda: participants
        )

    simulation = SimulationHost(physics_opener, str(scene))
    simulation.start()
    try:
        counter = counters[0]
        command(simulation, "step", count=4)
        wait_until(lambda: simulation.progress.sim_time_ns == PERIOD.time_at(4))
        wait_until(lambda: len(counter.publishes) == 4)
        assert counter.publishes == [True, False, True, False]
    finally:
        simulation.shutdown()


def test_a_terminal_failure_while_playing_keeps_its_first_diagnostic(
    scene: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Verify a terminal failure while playing keeps its first diagnostic.

    Args:
        scene: Scene identifier or file path.
        monkeypatch: Delay host error handling to expose the worker failure race.
    """

    def failing_opener(path: str, wake: Callable[[], None]) -> World:
        """Provide failing opener for the test.

        Args:
            path: USD prim path.
            wake: Test fixture or input value.

        Returns:
            Value supplied by the test helper.
        """
        participants = [NativeParticipant("physics", FrameCounter.make(fail_at=3), 70, simulation=True)]
        return World.open(
            Path(path).read_text(), scene=path, rate=RATE, on_capture_submit=wake, participants=lambda: participants
        )

    failed = threading.Event()
    release = threading.Event()
    original_step = World.step_simulation_frame

    def delayed_failure(world: World) -> None:
        try:
            original_step(world)
        except Exception:
            failed.set()
            assert release.wait(10)
            raise

    monkeypatch.setattr(World, "step_simulation_frame", delayed_failure)
    simulation = SimulationHost(failing_opener, str(scene))
    simulation.start()
    try:
        command(simulation, "play")
        assert failed.wait(10)
        assert simulation.status()["failure"] is None
        assert simulation.run_state is RunState.PLAYING
        release.set()
        wait_until(lambda: simulation.status()["failure"] is not None)
        first = simulation.status()["failure"]
        assert "diverged" in first and simulation.run_state is RunState.PAUSED
        time.sleep(0.6)
        assert simulation.status()["failure"] == first
        assert "stop to reset" in command(simulation, "play").error
        generation = simulation.progress.generation
        command(simulation, "stop")
        wait_until(lambda: simulation.progress.generation > generation and simulation.status()["failure"] is None)
    finally:
        release.set()
        simulation.shutdown()


def test_scheduled_commands_do_not_survive_a_reset(host: SimulationHost) -> None:
    """Verify scheduled commands do not survive a reset.

    Args:
        host: Test input for host.
    """
    scheduled = host.inbox.submit(Command("pause", time_target=TimeTarget.at(10**12)))
    generation = host.progress.generation
    command(host, "stop")
    assert scheduled.completed.wait(10)
    assert "replaced" in scheduled.error
    wait_until(lambda: host.progress.generation > generation)
    assert host.status()["commands"]["last_rejected"]["verb"] == "pause"


def test_scene_command_is_not_coalesced_and_retries_reuse_receipt(host: SimulationHost) -> None:
    """Execute a scene command once even when a client retries before acknowledgement.

    Args:
        host: Running test world.
    """
    calls = []
    with host.reading() as world:

        def apply(view: object) -> None:
            """Provide apply for the test.

            Args:
                view: Simulation view or viewport being inspected.
            """
            calls.append(1)
            view.write(["/World"], "value", np.array([8.0]))

        future = world.commands.submit_command("edit", "value=8", ("value",), apply)
        assert world.commands.submit_command("edit", "value=8", ("value",), apply) is future
        ui = world.commands
    future.result(timeout=5)
    assert calls == [1]
    assert ui.ledger.status("edit")["state"] == "applied"


def test_failed_scene_command_requires_reset(host: SimulationHost) -> None:
    """Stop downstream execution after a grouped scene command fails.

    Args:
        host: Running test world.
    """
    with host.reading() as world:

        def apply(view: object) -> None:
            """Provide apply for the test.

            Args:
                view: Simulation view or viewport being inspected.
            """
            view.write(["/World"], "value", np.array([8.0]))
            raise RuntimeError("injected failure")

        future = world.commands.submit_command("edit", "failure", ("value",), apply)
    with pytest.raises(RuntimeError, match="injected failure"):
        future.result(timeout=5)
    wait_until(lambda: host.status()["failure"] is not None)


def test_stage_preparation_precedes_participant_construction() -> None:
    """Apply an authored starting configuration before any participant is created."""
    order = []

    def prepare(local_context: LocalContext) -> None:
        """Provide prepare for the test.

        Args:
            local_context: Finalized context passed before participant construction.
        """
        order.append("prepare")

    def participants() -> list:
        """Provide participants for the test.

        Returns:
            Value supplied by the test helper.
        """
        assert order == ["prepare"]
        order.append("participants")
        return []

    world = World.open(
        stage_text(1.0), scene="test", rate=RATE, prepare_local_context=prepare, participants=participants
    )
    try:
        assert order == ["prepare", "participants"]
    finally:
        world.close()


def test_first_frame_keeps_world_unavailable_to_http_readers(scene: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """A renderer initializing its first frame must not trap HTTP reads in the publication gate.

    Args:
        scene: Scene fixture.
        monkeypatch: Fixture for temporary environment and module overrides.
    """
    host = SimulationHost(opener, str(scene))
    entered = threading.Event()
    release = threading.Event()
    step = host._step

    def first_frame(world: Any, **kwargs: Any) -> Any:
        """Provide first frame for the test.

        Args:
            world: Current simulation world.
            **kwargs: Keyword test inputs.

        Returns:
            Value supplied by the test helper.
        """
        entered.set()
        assert release.wait(5)
        return step(world, **kwargs)

    monkeypatch.setattr(host, "_step", first_frame)
    startup = threading.Thread(target=host.start)
    startup.start()
    try:
        assert entered.wait(5)
        assert host.status()["resetting"]
        assert host.scene_state()["loading"]
        with pytest.raises(ReloadingError), host.reading(wait=False):
            pass
    finally:
        release.set()
        startup.join(timeout=5)
        host.shutdown()
    assert not startup.is_alive()


def test_world_listener_keeps_world_unavailable_to_http_readers(scene: Path) -> None:
    """HTTP reads must reject the gap between construction and first-frame initialization.

    Args:
        scene: Scene fixture.
    """
    host = SimulationHost(opener, str(scene))
    rejected = []

    def listener(world: Any) -> None:
        # Listeners may still inspect the world to restore camera poses before rendering.
        """Provide listener for the test.

        Args:
            world: Current simulation world.
        """
        with host.reading() as current:
            assert current is world
        try:
            with host.reading(wait=False):
                rejected.append(False)
        except ReloadingError:
            rejected.append(True)

    host.add_world_listener(listener)
    try:
        host.start()
        assert rejected == [True]
        with host.reading(wait=False) as world:
            assert world is not None
    finally:
        host.shutdown()


def test_owner_pause_during_capture_finishes_publication(host: SimulationHost) -> None:
    """An owner pause queued during capture completes its receipt without a resume."""
    entered, released = threading.Event(), threading.Event()

    def edit(view):
        entered.set()
        assert released.wait(2)
        view.write("/World", "value", np.array([8.0]))

    command(host, "play")
    with host.reading() as world:
        receipt = world.commands.submit("/World", "value", edit)
    try:
        assert entered.wait(2)
        pause = host.inbox.submit(Command("pause"))
    finally:
        released.set()
    assert pause.completed.wait(2) and pause.error is None
    assert receipt.result(timeout=2) >= 0
    assert host.run_state is RunState.PAUSED
    assert value(host) == 8.0


def test_a_nonblocking_read_reports_a_pending_writer_without_entering() -> None:
    """Yield False, not an error, to a nonblocking reader while a rebuild holds the gate."""
    gate = _WorldGate()
    with gate.write():
        with gate.read(wait=False) as entered:
            assert entered is False
        assert gate._readers == 0  # noqa: SLF001 - a refused reader must not be counted
    with gate.read(wait=False) as entered:
        assert entered is True


def test_data_access_raises_the_terminal_failure(host: SimulationHost) -> None:
    """Refuse data transactions with the recorded diagnostic once the simulation has failed."""
    with host.reading() as world:
        world.step_simulation_frame = lambda: (_ for _ in ()).throw(RuntimeError("participant timed out"))
    command(host, "play")
    wait_until(lambda: host.status()["failure"] is not None)
    with pytest.raises(RuntimeError, match="participant timed out"):
        with host.data_access():
            pytest.fail("data access must not enter a failed world")


def test_a_second_scene_switch_is_refused_while_one_is_pending(host: SimulationHost, tmp_path: Path) -> None:
    """Report the in-progress switch instead of queuing a second one."""
    first, second = tmp_path / "first.usda", tmp_path / "second.usda"
    first.write_text(stage_text(3.0))
    second.write_text(stage_text(4.0))
    with host._execution_gate.hold():  # noqa: SLF001 - keep the loop from starting the switch
        assert host.open_scene(str(first)) == {"accepted": True, "path": str(first.resolve())}
        assert host.open_scene(str(second)) == {
            "accepted": False,
            "path": str(second.resolve()),
            "reason": "a scene switch is already in progress",
        }
    wait_until(lambda: not host.scene_state()["loading"] and value(host) == 3.0)
    assert host.scene_state()["path"] == str(first.resolve())


def test_waiting_for_an_unreached_time_times_out(host: SimulationHost) -> None:
    """Raise TimeoutError naming the owner time when no step covers it in time."""
    command(host, "pause")
    with pytest.raises(TimeoutError, match=r"owner time 1000000000000000 was not reached within 0\.05s"):
        host.wait_for_time(10**15, host.progress.generation, 0.05)


def test_shutdown_leaves_the_world_open_when_the_loop_will_not_stop(
    host: SimulationHost, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Log and keep the world when the loop thread outlives the join timeout."""
    real_thread = host._thread  # noqa: SLF001
    stuck = SimpleNamespace(join=lambda timeout: None, is_alive=lambda: True)
    errors: list[str] = []
    monkeypatch.setattr(run_loop, "_LOGGER", SimpleNamespace(error=errors.append))
    host._thread = stuck  # noqa: SLF001
    try:
        host.shutdown()
        assert errors == ["The host loop did not stop; leaving its world open"]
        assert host._thread is stuck  # noqa: SLF001
        assert host._world is not None  # noqa: SLF001
    finally:
        host._thread = real_thread  # noqa: SLF001


def test_a_failing_loop_iteration_is_recorded_and_the_loop_survives(
    host: SimulationHost, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Publish an iteration error as the failure while the loop thread keeps running."""
    attempts = []

    def explode() -> float:
        attempts.append(1)
        raise ValueError("tick exploded")

    monkeypatch.setattr(host, "_tick", explode)
    host.wake()
    wait_until(lambda: host.status()["failure"] is not None)
    assert host.status()["failure"] == "host loop failed: ValueError: tick exploded"
    assert host._thread.is_alive()  # noqa: SLF001
    wait_until(lambda: len(attempts) >= 2)


def test_a_loop_without_a_world_idles(scene: Path) -> None:
    """Wait the idle interval instead of stepping when no world is open."""
    simulation = SimulationHost(opener, str(scene))
    assert simulation._tick() == IDLE_WAIT_SECONDS  # noqa: SLF001 - one iteration without a world
    assert simulation.progress.steps == 0


def test_a_failed_pause_transition_is_terminal_and_keeps_its_diagnostic(
    host: SimulationHost, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Record why the native simulation could not change running state, and stay paused."""
    with host.reading() as world:

        def refuse(running: bool) -> None:
            raise RuntimeError("clock unavailable")

        monkeypatch.setattr(world, "set_running", refuse)
    host.request_redraw()
    wait_until(lambda: host.status()["failure"] is not None)
    assert host.status()["failure"] == "RuntimeError: clock unavailable"
    assert host.run_state is RunState.PAUSED


def test_a_world_that_fails_to_close_does_not_block_its_replacement(
    host: SimulationHost, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Open the replacement world even when closing the previous one raises."""
    with host.reading() as world:
        close = world.close

        def close_then_fail() -> None:
            close()
            raise RuntimeError("close failed")

        monkeypatch.setattr(world, "close", close_then_fail)
    generation = host.progress.generation
    command(host, "stop")
    wait_until(lambda: host.progress.generation > generation and host.progress.owner_time_ns == 1)
    assert len(host.opened) == 2
    assert value(host) == 1.0


def test_a_failing_world_listener_does_not_keep_the_world_from_running(host: SimulationHost) -> None:
    """Keep rendering the new world when one listener raises, and still call later listeners."""
    called: list[str] = []

    def failing(world: World) -> None:
        called.append("failing")
        raise RuntimeError("listener failed")

    host.add_world_listener(failing)
    host.add_world_listener(lambda world: called.append("later"))
    generation = host.progress.generation
    command(host, "stop")
    wait_until(lambda: host.progress.generation > generation and host.progress.owner_time_ns == 1)
    assert called == ["failing", "later"]
    assert host.status()["failure"] is None
    steps = host.progress.steps
    command(host, "step")
    wait_until(lambda: host.progress.steps > steps)


def test_a_step_that_shutdown_ends_is_not_reported_as_a_failure(scene: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Shutdown stops the simulation to end a step in progress; that step's error is expected, not a failure."""
    stepping = threading.Event()
    logged = Mock()

    def open_interruptible(path: str, wake: Callable[[], None]) -> World:
        world = opener(path, wake)

        def step_until_shutdown() -> int:
            stepping.set()
            assert host._stopping.wait(10)  # noqa: SLF001 - wait for shutdown to begin
            raise RuntimeError("the simulation was stopped during the step")

        world.step_simulation_frame = step_until_shutdown
        return world

    host = SimulationHost(open_interruptible, str(scene))
    monkeypatch.setattr(run_loop, "_LOGGER", SimpleNamespace(error=logged, warning=Mock(), info=Mock()))
    host.start()
    try:
        command(host, "play")
        assert stepping.wait(10)
    finally:
        host.shutdown()
    logged.assert_not_called()
    assert host.status()["failure"] is None


def test_an_open_that_a_stop_request_interrupts_is_not_reported(scene: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """A stop that lands in a scene open, and that an import turns into another error, logs no open failure."""
    logged = Mock()
    opens: list[str] = []

    def open_interrupted(path: str, wake: Callable[[], None]) -> World:
        opens.append(path)
        host.request_stop()  # As serve()'s signal handler does before it raises the interruption.
        raise ImportError("Encountered an error while initializing the extension.")

    host = SimulationHost(open_interrupted, str(scene))
    monkeypatch.setattr(run_loop, "_LOGGER", SimpleNamespace(error=logged, warning=Mock(), info=Mock()))
    try:
        with pytest.raises(RuntimeError, match="could not open") as raised:
            host.start()
    finally:
        host.shutdown()
    logged.assert_not_called()
    assert opens == [str(scene)]
    # serve() recognizes the interruption through this chain.
    assert isinstance(raised.value.__cause__, ImportError)


def test_a_stop_request_during_a_scene_switch_skips_the_fallback(
    scene: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A stop that interrupts opening the requested scene does not open the fallback scene."""
    requested = tmp_path / "requested.usda"
    requested.write_text(stage_text(2.0))
    opens: list[str] = []

    def open_tracked(path: str, wake: Callable[[], None]) -> World:
        opens.append(path)
        if path == str(requested.resolve()):
            host.request_stop()  # As serve()'s signal handler does before it raises the interruption.
            raise ImportError("Encountered an error while initializing the extension.")
        return opener(path, wake)

    host = SimulationHost(open_tracked, str(scene))
    logged = Mock()
    monkeypatch.setattr(run_loop, "_LOGGER", SimpleNamespace(error=logged, warning=Mock(), info=Mock()))
    host.start()
    try:
        assert host.open_scene(str(requested))["accepted"]
        wait_until(lambda: len(opens) >= 2 and not host.scene_state()["loading"])
    finally:
        host.shutdown()
    assert opens == [str(scene), str(requested.resolve())]
    logged.assert_not_called()


def test_an_open_failure_without_a_stop_request_is_reported(scene: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """The same open error is a scene failure when no stop was requested."""
    logged = Mock()

    def open_failing(path: str, wake: Callable[[], None]) -> World:
        raise ImportError("Encountered an error while initializing the extension.")

    host = SimulationHost(open_failing, str(scene))
    monkeypatch.setattr(run_loop, "_LOGGER", SimpleNamespace(error=logged, warning=Mock(), info=Mock()))
    try:
        with pytest.raises(RuntimeError, match="could not open"):
            host.start()
    finally:
        host.shutdown()
    logged.assert_called_once()


@pytest.mark.parametrize("stopping", [False, True])
def test_a_world_listener_that_a_stop_request_interrupts_prints_no_traceback(
    scene: Path, monkeypatch: pytest.MonkeyPatch, stopping: bool
) -> None:
    """A listener error is printed, unless a stop was requested before it, which caused it.

    Args:
        scene: Scene file path.
        monkeypatch: Pytest monkeypatch fixture.
        stopping: Whether the listener requests a stop before it fails.
    """
    printed = Mock()
    monkeypatch.setattr(run_loop.traceback, "print_exc", printed)
    host = SimulationHost(opener, str(scene))

    def interrupted(world: World) -> None:
        if stopping:
            host.request_stop()
        raise ImportError("Encountered an error while initializing the extension.")

    host.add_world_listener(interrupted)
    try:
        host.start()
    finally:
        host.shutdown()
    assert printed.call_count == (0 if stopping else 1)


@pytest.mark.parametrize("failing", ["set_running", "tick"])
def test_a_loop_iteration_that_shutdown_ends_is_not_reported_as_a_failure(
    scene: Path, monkeypatch: pytest.MonkeyPatch, failing: str
) -> None:
    """A run-state change or loop iteration that shutdown interrupts is expected, and the loop still exits."""
    entered = threading.Event()
    logged = Mock()
    host = SimulationHost(opener, str(scene))

    def interrupted(*args: Any, **kwargs: Any) -> float:
        entered.set()
        assert host._stopping.wait(10)  # noqa: SLF001 - wait for shutdown to begin
        raise RuntimeError("the simulation was stopped")

    informed = Mock()
    monkeypatch.setattr(run_loop, "_LOGGER", SimpleNamespace(error=logged, warning=Mock(), info=informed))
    host.start()
    # An idle loop keeps the simulation suspended on every iteration.
    target = host._world if failing == "set_running" else host  # noqa: SLF001 - the open world
    monkeypatch.setattr(target, "set_running" if failing == "set_running" else "_tick", interrupted)
    host.wake()
    assert entered.wait(10)
    thread = host._thread  # noqa: SLF001 - the loop thread shutdown joins
    host.shutdown()
    assert thread is not None and not thread.is_alive()
    logged.assert_not_called()
    assert host.status()["failure"] is None
    expected = "Run state change ended by shutdown" if failing == "set_running" else "Host loop iteration ended"
    assert any(call.args[0].startswith(expected) for call in informed.call_args_list), informed.call_args_list


RASTER = RendererMode("raster", "Lit")
TRACED = RendererMode("traced", "PathTracing")
BROKEN = RendererMode("broken", "Lit")
UNLIT = RendererMode("raster", "Unlit")
RASTER_ONLY = RendererPlan((RASTER,))
#: A second viewport moved to the traced renderer.
BOTH = RendererPlan((RASTER, TRACED), {"/Viewport_1/Product": TRACED})
BROKEN_PLAN = RendererPlan((RASTER, BROKEN), {"/Viewport_1/Product": BROKEN})


class Planner:
    """Plan like a viewport set: a requested plan while a switch runs, else the plan the open world settled on.

    Args:
        host: Host whose opened plans become the settled plan.
        settled: Plan of the initial world.
    """

    def __init__(self, host: SimulationHost, settled: RendererPlan) -> None:
        self.settled = settled
        self.requested: RendererPlan | None = None
        self.calls: list[bool] = []
        host.add_world_listener(lambda world: self._opened(host))

    def __call__(self, requested: bool) -> RendererPlan:
        """Return the requested plan when asked for it and one is pending, else the settled plan.

        Args:
            requested: Whether the host asks for the plan to open rather than the one to fall back to.

        Returns:
            The plan.
        """
        self.calls.append(requested)
        return self.requested if requested and self.requested is not None else self.settled

    def _opened(self, host: SimulationHost) -> None:
        self.settled = host.renderer_plan
        if self.requested == self.settled:
            self.requested = None

    def request(self, host: SimulationHost, plan: RendererPlan) -> dict[str, Any]:
        """Request ``plan`` and ask the host to reload its renderers.

        Args:
            host: Host to reload.
            plan: Plan to open.

        Returns:
            The host's admission result.
        """
        self.requested = plan
        return host.reload_renderers()


def planned_host(
    open_world: Callable[..., World], scene: Path, plan: RendererPlan = RASTER_ONLY
) -> tuple[SimulationHost, Planner]:
    """Create, but do not start, a host that opens worlds with renderer plans.

    Args:
        open_world: Opener taking ``renderer_plan``.
        scene: Scene path.
        plan: Plan of the initial world.

    Returns:
        The host and its planner.
    """
    host = SimulationHost(open_world, str(scene), renderer_plan=plan)
    planner = Planner(host, plan)
    host.set_renderer_planner(planner)
    return host, planner


@pytest.fixture
def switching(scene: Path) -> Iterator[SimulationHost]:
    """Run a host whose opener records the renderer plan of every world it opens.

    Args:
        scene: Scene identifier or file path.

    Yields:
        The started host; its ``plans`` attribute lists each opened world's plan and ``planner`` plans its worlds.
    """
    plans: list[RendererPlan] = []

    def open_with_plan(scene: str, wake: Callable[[], None], *, renderer_plan: RendererPlan) -> World:
        if BROKEN in renderer_plan.modes:
            raise RuntimeError("cannot create the broken renderer")
        world = opener(scene, wake)
        plans.append(renderer_plan)
        return world

    simulation, planner = planned_host(open_with_plan, scene)
    simulation.plans = plans
    simulation.planner = planner
    simulation.start()
    yield simulation
    simulation.shutdown()


def switched(host: SimulationHost) -> bool:
    """Return whether no scene switch or renderer reload is in progress.

    Args:
        host: Host to inspect.

    Returns:
        True once the replacement world has rendered its first frame.
    """
    # A reset does not mark the scene as loading, so also wait until the world is no longer being replaced.
    return not host.scene_state()["loading"] and not host.renderer_reload()[0] and not host.status()["resetting"]


def test_a_renderer_reload_reopens_the_scene_with_the_requested_plan(scene: Path) -> None:
    """Replace the world with one opened with the requested plan, and plan every later world from the settled one."""
    plans: list[RendererPlan] = []

    def open_with_plan(path: str, wake: Callable[[], None], *, renderer_plan: RendererPlan) -> World:
        plans.append(renderer_plan)
        return opener(path, wake)

    simulation, planner = planned_host(open_with_plan, scene)
    simulation.start()
    try:
        assert simulation.renderer_plan == RASTER_ONLY and simulation.renderer_reload() == (False, None)
        command(simulation, "step", count=2)
        wait_until(lambda: simulation.progress.sim_time_ns == PERIOD.time_at(2))
        generation = simulation.progress.generation
        assert planner.request(simulation, BOTH) == {"accepted": True}
        wait_until(lambda: switched(simulation))
        assert simulation.renderer_plan == BOTH and simulation.renderer_reload() == (False, None)
        assert simulation.progress.generation > generation and simulation.status()["step_count"] == 0
        assert simulation.scene_state() == {"path": str(scene), "loading": False, "error": None}
        generation = simulation.progress.generation
        command(simulation, "stop")
        wait_until(lambda: simulation.progress.generation > generation and switched(simulation))
        other = scene.parent / "other.usda"
        other.write_text(stage_text(3.0))
        simulation.open_scene(str(other))
        wait_until(lambda: switched(simulation) and value(simulation) == 3.0)
        # The viewport moved back, so the next reset drops the renderer nothing uses.
        planner.settled = RASTER_ONLY
        command(simulation, "stop")
        # A reset bumps the generation before it reopens the world, so wait for the opener instead.
        wait_until(lambda: len(plans) == 5 and switched(simulation))
        assert plans == [RASTER_ONLY, BOTH, BOTH, BOTH, RASTER_ONLY]
        assert simulation.renderer_plan == RASTER_ONLY
    finally:
        simulation.shutdown()


def test_a_renderer_plan_that_fails_to_open_falls_back_to_the_settled_plan(switching: SimulationHost) -> None:
    """Reopen the scene with the settled plan and report why the requested one failed until the next reload."""
    assert switching.planner.request(switching, BROKEN_PLAN) == {"accepted": True}
    wait_until(lambda: switched(switching))
    assert switching.renderer_plan == RASTER_ONLY
    assert switching.renderer_reload() == (False, "RuntimeError: cannot create the broken renderer")
    # The scene reopened with the settled plan, so only the renderers report the failure.
    assert switching.scene_state()["error"] is None
    assert switching.plans == [RASTER_ONLY, RASTER_ONLY]
    assert value(switching) == 1.0
    assert switching.planner.request(switching, BOTH) == {"accepted": True}
    assert switching.renderer_reload()[1] is None
    wait_until(lambda: switched(switching))
    assert switching.renderer_plan == BOTH and switching.renderer_reload() == (False, None)


def test_a_renderer_reload_is_reported_until_the_new_world_renders(switching: SimulationHost) -> None:
    """Report the reload while it runs, and refuse a second reload, a scene switch and controls."""
    generation = switching.progress.generation
    with switching._execution_gate.hold():  # noqa: SLF001 - keep the loop from starting the reload
        assert switching.planner.request(switching, BOTH) == {"accepted": True}
        assert switching.renderer_reload() == (True, None)
        assert switching.status()["resetting"] is True
        assert switching.scene_state()["loading"] is True
        assert switching.reload_renderers() == {"accepted": False, "reason": "the world is being replaced"}
        result = switching.open_scene(switching.scene_state()["path"])
        assert result["accepted"] is False
        with pytest.raises(ReloadingError):
            switching.control_simulation(generation=generation, action="pause")
    wait_until(lambda: switched(switching))
    assert switching.renderer_plan == BOTH and switching.renderer_reload() == (False, None)
    assert switching.plans == [RASTER_ONLY, BOTH]


def test_a_host_without_a_renderer_plan_cannot_reload_renderers(host: SimulationHost, scene: Path) -> None:
    """Keep calling the opener without a plan, and refuse a planner or a reload, without a renderer plan."""
    assert host.renderer_plan is None and host.renderer_reload() == (False, None)
    with pytest.raises(ValueError, match="without a renderer plan"):
        host.set_renderer_planner(lambda requested: RASTER_ONLY)
    with pytest.raises(ValueError, match="no renderer planner"):
        host.reload_renderers()
    assert not host.scene_state()["loading"]
    # A host with a plan but no planner keeps that plan and cannot reload either.
    planless = SimulationHost(lambda path, wake, *, renderer_plan: opener(path, wake), str(scene), renderer_plan=BOTH)
    with pytest.raises(ValueError, match="no renderer planner"):
        planless.reload_renderers()
    assert planless.renderer_plan == BOTH


def test_a_renderer_reload_is_refused_while_a_reset_reopens_the_world(scene: Path) -> None:
    """Refuse a reload while Stop reopens the world, and run one admitted just before the reopen started."""
    plans: list[RendererPlan] = []
    opening, release = threading.Event(), threading.Event()

    def open_with_plan(path: str, wake: Callable[[], None], *, renderer_plan: RendererPlan) -> World:
        if len(plans) == 1:
            opening.set()
            assert release.wait(10)
        plans.append(renderer_plan)
        return opener(path, wake)

    host, planner = planned_host(open_with_plan, scene)
    host.start()
    try:
        command(host, "stop")
        assert opening.wait(10)
        assert planner.request(host, BOTH) == {"accepted": False, "reason": "the world is being replaced"}
        # A reload admitted after the loop took the reset but before the rebuild began stays queued; the reset
        # asked the planner before then, so it reopens with the settled plan.
        with host._lock:  # noqa: SLF001 - admit in the window the public check cannot observe
            host._requested_reload = object()  # noqa: SLF001
        release.set()
        wait_until(lambda: switched(host) and host.renderer_plan == BOTH)
        assert plans == [RASTER_ONLY, RASTER_ONLY, BOTH]
    finally:
        release.set()
        host.shutdown()


def test_a_renderer_plan_that_fails_its_first_frame_falls_back(scene: Path) -> None:
    """Reopen the scene with the settled plan when the requested one opens but cannot render, and report why."""
    plans: list[RendererPlan] = []
    reopening, release = threading.Event(), threading.Event()

    def open_with_plan(path: str, wake: Callable[[], None], *, renderer_plan: RendererPlan) -> World:
        if renderer_plan == RASTER_ONLY and BOTH in plans and not reopening.is_set():
            reopening.set()
            assert release.wait(10)
        world = opener(path, wake)
        plans.append(renderer_plan)
        if TRACED in renderer_plan.modes:

            def fail(*args: Any, **kwargs: Any) -> None:
                raise RuntimeError("renderer died on its first frame")

            world.step_frame = fail
        return world

    host, planner = planned_host(open_with_plan, scene)
    host.start()
    try:
        assert planner.request(host, BOTH) == {"accepted": True}
        # While the settled plan reopens, the reload is in progress and the failed frame is not a simulation failure.
        assert reopening.wait(10)
        status = host.status()
        assert (status["failure"], status["resetting"]) == (None, True)
        assert status["scene"]["loading"] is True and host.renderer_reload() == (True, None)
        with pytest.raises(ReloadingError):
            with host.reading(wait=False):
                pass
        release.set()
        wait_until(lambda: switched(host) and plans == [RASTER_ONLY, BOTH, RASTER_ONLY])
        assert host.renderer_plan == RASTER_ONLY
        assert host.renderer_reload() == (False, "RuntimeError: renderer died on its first frame")
        assert host.status()["failure"] is None and host.scene_state()["error"] is None
        redraw(host)
        # A reset replaces the world, so the report of the failed reload is cleared.
        planner.requested = None
        generation = host.progress.generation
        command(host, "stop")
        wait_until(lambda: host.progress.generation > generation and host.progress.owner_time_ns == 1)
        assert host.renderer_reload() == (False, None) and host.renderer_plan == RASTER_ONLY
    finally:
        release.set()
        host.shutdown()


def test_both_plans_failing_leaves_no_world_until_a_reload_succeeds(scene: Path) -> None:
    """Report the failed plan with no world when the settled plan cannot reopen either, then recover by reloading."""
    plans: list[RendererPlan] = []
    working = {RASTER, TRACED}

    def open_with_plan(path: str, wake: Callable[[], None], *, renderer_plan: RendererPlan) -> World:
        missing = [mode.renderer for mode in renderer_plan.modes if mode not in working]
        if missing:
            raise RuntimeError(f"cannot create {missing[0]}")
        plans.append(renderer_plan)
        return opener(path, wake)

    host, planner = planned_host(open_with_plan, scene)
    host.start()
    try:
        working.discard(RASTER)
        assert planner.request(host, BROKEN_PLAN) == {"accepted": True}
        wait_until(lambda: switched(host))
        assert host.renderer_reload() == (False, "RuntimeError: cannot create raster")
        # The settled plan failing to reopen is why the scene has no world.
        assert host.scene_state()["error"] == "RuntimeError: cannot create raster"
        assert host.world_load_state() == (False, "RuntimeError: cannot create raster")
        with pytest.raises(ReloadingError):
            with host.reading(wait=False):
                pass
        traced = RendererPlan((TRACED,))
        assert planner.request(host, traced) == {"accepted": True}
        wait_until(lambda: switched(host) and host.renderer_plan == traced)
        assert host.renderer_reload() == (False, None)
        assert value(host) == 1.0 and plans == [RASTER_ONLY, traced]
    finally:
        host.shutdown()


def test_a_reset_queued_with_a_pending_reload_opens_the_requested_plan(switching: SimulationHost) -> None:
    """Combine a reset the loop has not run yet with a pending reload into one reopen with the requested plan."""
    with switching._execution_gate.hold():  # noqa: SLF001 - keep the loop from starting the reload
        assert switching.planner.request(switching, BOTH) == {"accepted": True}
        switching.inbox.submit(Command("stop", {}))
    wait_until(lambda: switched(switching) and switching.renderer_plan == BOTH)
    time.sleep(0.2)
    assert switching.plans == [RASTER_ONLY, BOTH] and switching.renderer_reload() == (False, None)


@pytest.mark.parametrize("reopen", ["fails to open", "fails its first frame"])
def test_a_failed_reopen_after_a_first_frame_failure_keeps_the_settled_plan(scene: Path, reopen: str) -> None:
    """Report the settled plan as current, without retrying again, when the fallback reopen also fails."""
    plans: list[RendererPlan] = []
    broken: list[RendererPlan] = []

    def open_with_plan(path: str, wake: Callable[[], None], *, renderer_plan: RendererPlan) -> World:
        if renderer_plan in broken and reopen == "fails to open":
            raise RuntimeError("cannot create raster")
        world = opener(path, wake)
        plans.append(renderer_plan)
        if TRACED in renderer_plan.modes or renderer_plan in broken:
            name = "traced" if TRACED in renderer_plan.modes else "raster"

            def fail(*args: Any, **kwargs: Any) -> None:
                raise RuntimeError(f"{name} died on its first frame")

            world.step_frame = fail
        return world

    host, planner = planned_host(open_with_plan, scene)
    host.start()
    try:
        broken.append(RASTER_ONLY)
        assert planner.request(host, BOTH) == {"accepted": True}
        wait_until(lambda: switched(host))
        assert host.renderer_plan == RASTER_ONLY
        assert host.renderer_reload() == (False, "RuntimeError: traced died on its first frame")
        if reopen == "fails to open":
            assert plans == [RASTER_ONLY, BOTH]
            assert "cannot create raster" in host.scene_state()["error"]
            with pytest.raises(ReloadingError):
                with host.reading(wait=False):
                    pass
        else:
            assert plans == [RASTER_ONLY, BOTH, RASTER_ONLY]
            assert host.status()["failure"] == "RuntimeError: raster died on its first frame"
        # The host recovers by reloading with a plan that works.
        unlit = RendererPlan((UNLIT,))
        assert planner.request(host, unlit) == {"accepted": True}
        wait_until(lambda: switched(host))
        assert host.renderer_plan == unlit and host.renderer_reload() == (False, None)
        assert value(host) == 1.0 and host.status()["failure"] is None
    finally:
        host.shutdown()


@pytest.mark.parametrize("during", ["open", "listener"])
def test_stop_before_first_frame(scene: Path, monkeypatch: pytest.MonkeyPatch, during: str) -> None:
    """A successful open after a deferred stop must not launch the renderer or loop.

    Args:
        scene: Scene file path.
        monkeypatch: Pytest patch fixture.
        during: Startup phase receiving the stop request.
    """

    def open_world(path: str, wake: Callable[[], None]) -> World:
        if during == "open":
            host.request_stop()
        return opener(path, wake)

    host = SimulationHost(open_world, str(scene))
    if during == "listener":
        host.add_world_listener(lambda world: host.request_stop())
    step = Mock()
    monkeypatch.setattr(host, "_step", step)
    try:
        host.start()
        step.assert_not_called()
        assert host._thread is None
    finally:
        host.shutdown()
