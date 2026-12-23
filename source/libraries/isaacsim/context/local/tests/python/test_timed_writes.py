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

"""A context's caller has no participant identity, so a write at a time is refused in every state of a run.

Participants write their own output at their activation's time through their views, and writes without a time keep
their routes.
"""

from __future__ import annotations

import threading
from collections.abc import Callable, Iterator

import numpy as np
import pytest
from isaacsim.context.local import LocalContext, StatusCode, StatusError
from isaacsim.simulation import (
    PythonParticipant,
    RationalRate,
    SimulationState,
    SimulationViewContext,
    make_simulation,
)
from isaacsim_test import SIMULATION_STAGE_HEADER

_TICK_NS = 10_000_000
_RATE = RationalRate(100)
_SCENE = SIMULATION_STAGE_HEADER + "".join(
    f'def Xform "{name}"\n{{\n    double size = 1\n    double weight = 1\n}}\n' for name in ("A", "B", "C", "D")
)


def _refused(call: Callable[[], object]) -> None:
    """Assert that a call is refused as a write at a time is."""
    with pytest.raises(StatusError) as error:
        call()
    assert error.value.code == StatusCode.INVALID_ARGUMENT, error.value
    assert "sets no simulation time" in str(error.value)


def _timed_calls(context: LocalContext, time: int) -> Iterator[Callable[[], object]]:
    """A write and batches at a time, of a stage attribute on /A and /B; the batch of one is handed to a write."""
    yield lambda: context.write("/A", "size", np.array([7.0]), time=time)
    yield lambda: context.write_batch([(["/B"], "size", np.array([7.0]))], time=time)
    yield lambda: context.write_batch(
        [(["/A"], "size", np.array([7.0])), (["/B"], "weight", np.array([7.0]))], time=time
    )
    # Values the context could not take refuse the same way: the time is checked first.
    yield lambda: context.write("/Missing", "size", np.array([7.0, 8.0]), time=time)


def _unchanged(context: LocalContext) -> None:
    """Assert that nothing of the refused calls reached the stage or the run."""
    for path, name in (("/A", "size"), ("/B", "size"), ("/B", "weight")):
        assert context.read(path, name).numpy().ravel().tolist() == [1.0], (path, name)


def _refuse_all(context: LocalContext, time: int) -> None:
    for call in _timed_calls(context, time):
        _refused(call)


def test_a_write_at_a_time_is_refused_in_every_state_of_a_run_and_without_one() -> None:
    """Refuse writes at a time without a simulation, before the first start, paused, running, stopped and closed."""
    context = LocalContext()
    context.create_from_string(_SCENE)
    context.finalize()
    hold = threading.Event()
    held = threading.Event()
    hold.set()
    try:
        _refuse_all(context, 0)
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("holder", position=1)
            holder = simulation.bind_view(SimulationViewContext("holder", rate=_RATE))

            def drive() -> None:
                while holder.step():
                    if not hold.is_set():
                        held.set()
                        hold.wait(timeout=60)

            worker = threading.Thread(target=drive)
            worker.start()
            try:
                # Before the first start, at time zero, which the run would still take.
                _refuse_all(context, 0)
                simulation.step(_TICK_NS)
                # Paused, at the next open input time.
                _refuse_all(context, simulation.inspect_timing().next_input_time)
                # Running, while an activation is held open; the calls come from outside it.
                hold.clear()
                simulation.play()
                assert held.wait(timeout=60)
                _refuse_all(context, simulation.current_time + _TICK_NS)
                # A write without a time keeps its route: the run's next input.
                context.write("/C", "size", np.array([3.0]))
                hold.set()
                simulation.pause()
                simulation.wait_until_paused()
                assert simulation.state == SimulationState.PAUSED
                simulation.step(5 * _TICK_NS)
                _unchanged(context)
                assert context.read("/C", "size").numpy().ravel().tolist() == [3.0]
                # Stopped, with the simulation still open.
                simulation.stop()
                _refuse_all(context, simulation.current_time + _TICK_NS)
            finally:
                hold.set()
                simulation.stop()
                worker.join(timeout=30)
            assert not worker.is_alive()
        # Closed: the stage is the context's again.
        _refuse_all(context, 0)
        _unchanged(context)
        context.write("/D", "size", np.array([4.0]))
        assert context.read("/D", "size").numpy().ravel().tolist() == [4.0]
    finally:
        context.close()


def test_a_participant_writes_its_output_through_its_view_and_not_at_a_time_through_a_context() -> None:
    """Inside a participant's activation, its view's write is its output; a context's write at a time is refused."""
    context = LocalContext()
    context.create_from_string(_SCENE)
    context.finalize()
    outcomes: dict[str, object] = {}

    def participant(view) -> Iterator[None]:
        while True:
            if view.current_time == _TICK_NS and not outcomes:
                time = view.current_time + _TICK_NS
                try:
                    context.write("/A", "size", np.array([7.0]), time=time)
                    outcomes["context at a time"] = "OK"
                except StatusError as error:
                    outcomes["context at a time"] = error.code
                view.write("/B", "size", np.array([5.0]))
                outcomes["view"] = view.current_time
            yield

    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("writer", PythonParticipant(participant, rate=_RATE), position=1)
            simulation.step(3 * _TICK_NS)
            assert outcomes["context at a time"] == StatusCode.INVALID_ARGUMENT
            # The view's write is the participant's output at its activation's time.
            values, times = context.read_with_timestamps("/B", "size")
            assert values.numpy().ravel().tolist() == [5.0]
            assert list(times) == [outcomes["view"]]
            assert context.read("/A", "size").numpy().ravel().tolist() == [1.0]
            simulation.stop()
    finally:
        context.close()
