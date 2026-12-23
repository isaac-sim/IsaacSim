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

"""The simulation clock against the real scheduler: where a resumed activation runs, and exact simulation frames."""

from __future__ import annotations

import time
from collections.abc import Iterator

import isaacsim.context.usd  # noqa: F401 - a declared dependency; a broken install fails the suite
import pytest
from isaacsim.application.host.impl.world import World
from isaacsim.simulation import Period, RationalRate
from isaacsim_test import SIMULATION_STAGE_HEADER

RATE = RationalRate(60)
PERIOD = Period(RATE)
STAGE = SIMULATION_STAGE_HEADER + 'def Xform "World"\n{\n}\n'


@pytest.fixture
def world() -> Iterator[World]:
    """Provide world behavior for the test.

    Yields:
        The initialized test resource, released after the test.
    """
    opened = World.open(STAGE, scene="test", rate=RATE)
    yield opened
    opened.close()


def step_to(world: World, owner_time: int) -> None:
    """Provide step to behavior for the test.

    Args:
        world: Open simulation world owning the stage and participants.
        owner_time: Test input for owner time.
    """
    world.simulation.step(owner_time - world.current_time)


def test_a_resume_after_owner_time_passed_the_clock_runs_one_nanosecond_later(world: World) -> None:
    """Verify a resume after owner time passed the clock runs one nanosecond later.

    Args:
        world: Open simulation world owning the stage and participants.
    """
    world.step_frame()
    world.step_frame()
    owner = world.current_time
    assert owner == PERIOD.time_at(1) + 1 and world.clock.next_owner_time() < owner
    world.set_running(True)
    assert world.clock.next_owner_time() == owner + 1
    epoch = world.clock.epoch
    # Steps run the activations at their target: owner + 1 runs the moved activation, owner did not.
    step_to(world, owner + 1)
    assert world.clock.next_index == 1 and world.clock.epoch == epoch + 1
    assert world.sim_time_ns == PERIOD.time_at(1)


def test_a_running_clock_keeps_its_place_and_runs_exactly_at_the_prediction(world: World) -> None:
    """Verify a running clock keeps its place and runs exactly at the prediction.

    Args:
        world: Open simulation world owning the stage and participants.
    """
    world.step_frame()
    world.step_simulation_frame()
    epoch = world.clock.epoch
    predicted = world.clock.next_owner_time()
    step_to(world, predicted - 1)
    assert world.clock.next_index == 1
    step_to(world, predicted)
    assert world.clock.next_index == 2 and world.clock.epoch == epoch


def test_a_resume_exactly_at_the_scheduled_time_also_moves(world: World) -> None:
    """Verify a resume exactly at the scheduled time also moves.

    Args:
        world: Open simulation world owning the stage and participants.
    """
    world.step_frame()
    world.step_simulation_frame()
    world.set_running(False)
    scheduled = world.clock.next_owner_time()
    step_to(world, scheduled)
    assert world.clock.next_index == 1, "suspended: the clock did not run"
    epoch = world.clock.epoch
    world.set_running(True)
    assert world.clock.next_owner_time() == scheduled + 1
    world.step_simulation_frame()
    assert world.clock.next_index == 2 and world.clock.epoch == epoch + 1


def test_simulation_frames_are_exact_across_suspensions_and_redraws(world: World) -> None:
    """Verify simulation frames are exact across suspensions and redraws.

    Args:
        world: Open simulation world owning the stage and participants.
    """
    world.step_frame()
    for frames in range(1, 7):
        world.step_simulation_frame()
        assert world.sim_time_ns == PERIOD.time_at(frames)
        if frames % 2:
            world.set_running(False)
            for _ in range(frames):
                world.step_frame()
            assert world.sim_time_ns == PERIOD.time_at(frames)


def test_a_mispredicted_step_is_reported(world: World) -> None:
    """Verify a mispredicted step is reported.

    Args:
        world: Open simulation world owning the stage and participants.
    """
    world.step_frame()
    world.step_simulation_frame()
    actual = world.clock.next_owner_time
    world.clock.next_owner_time = lambda: world.current_time + 1
    with pytest.raises(RuntimeError, match="expected frame 2"):
        world.step_simulation_frame()
    world.clock.next_owner_time = lambda: world.current_time
    with pytest.raises(RuntimeError, match="not after owner time"):
        world.step_simulation_frame()
    world.clock.next_owner_time = actual


def test_close_leaves_the_simulation_open_when_a_worker_does_not_exit() -> None:
    """Verify close leaves the simulation open when a worker does not exit."""
    world = World.open(STAGE, scene="test", rate=RATE)
    join = world.clock.join
    world.clock.join = lambda timeout_s=30.0: False
    with pytest.raises(RuntimeError, match="did not exit"):
        world.close()
    assert world.simulation is not None
    world.clock.join = join
    world.close()
    assert world.simulation is None
    world.close()


def test_the_clock_reports_its_failure() -> None:
    """Verify the clock reports its failure."""
    world = World.open(STAGE, scene="test", rate=RATE)
    world.simulation.fail("the physics engine diverged")
    deadline = time.monotonic() + 5
    while world.clock.failure is None:
        assert time.monotonic() < deadline
        time.sleep(0.01)
    assert "diverged" in world.clock.failure
    world.close()


def test_join_reports_a_worker_that_is_still_running(world: World) -> None:
    """A worker that outlives the timeout keeps its view so the simulation is not released under it."""
    clock = world.clock
    real = clock._thread
    waited: list[float | None] = []

    class Stuck:
        """Thread double that never exits."""

        def join(self, timeout: float | None = None) -> None:
            """Record the requested wait."""
            waited.append(timeout)

        def is_alive(self) -> bool:
            """Report a worker that is still running."""
            return True

    clock._thread = Stuck()
    try:
        view = clock._view
        assert clock.join(timeout_s=0.5) is False
        assert waited == [0.5] and clock._view is view
    finally:
        clock._thread = real


@pytest.mark.parametrize(
    ("failure", "message"), [("participants", "participants failed"), ("clock-start", "clock failed")]
)
def test_a_failed_open_releases_the_simulation_and_context(
    failure: str, message: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Any failure while attaching participants stops and closes everything that was started."""
    import isaacsim.context.local as context_module
    from isaacsim.application.host.impl import world as world_module

    contexts = []
    make = context_module.make_local_context

    def recording_make() -> object:
        contexts.append(make())
        return contexts[-1]

    monkeypatch.setattr(context_module, "make_local_context", recording_make)

    def broken_participants() -> list:
        raise RuntimeError("participants failed")

    def broken_start(self: object) -> None:
        raise RuntimeError("clock failed")

    kwargs = {}
    if failure == "participants":
        kwargs["participants"] = broken_participants
    else:
        monkeypatch.setattr(world_module.SimulationClock, "start", broken_start)
    with pytest.raises(RuntimeError, match=message):
        World.open(STAGE, scene="test", rate=RATE, **kwargs)
    assert len(contexts) == 1 and contexts[0].stage_id == -1
    monkeypatch.undo()
    reopened = World.open(STAGE, scene="test", rate=RATE)
    reopened.close()
