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
# distributed under the License is distributed on an "AS IS" basis,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Tests for the host's reader of published World State in each state of a simulation's lifecycle."""

from __future__ import annotations

import threading
from collections.abc import Iterator
from dataclasses import dataclass
from typing import Any

import numpy as np
import pytest
from isaacsim.application.host.impl.world import _PublishedState
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.context.local import LocalContext
from isaacsim.simulation import RationalRate, SimulationViewContext, make_simulation
from isaacsim_test import SIMULATION_STAGE_HEADER

TICK = 1_000_000


@dataclass
class Run:
    """A stage, its simulation and the participant that holds each step until the run ends."""

    context: LocalContext
    simulation: Any
    worker: threading.Thread | None = None

    def start(self) -> None:
        """Start the holder's step loop on a worker thread."""
        view = self.simulation.bind_view(SimulationViewContext("holder", rate=RationalRate(1000)))
        self.worker = threading.Thread(target=lambda: [None for _ in iter(view.step, False)])
        self.worker.start()

    def stop(self) -> None:
        """Stop the run and wait, bounded, for the holder to end with it."""
        self.simulation.stop()
        if self.worker is not None:
            self.worker.join(timeout=30)
            assert not self.worker.is_alive(), "the holder did not end with the run"


@pytest.fixture
def context() -> Iterator[LocalContext]:
    """Yield a finalized stage with one prim that holds an authored value."""
    context = LocalContext()
    context.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "A"\n{\n    double x = 1\n}\n')
    context.finalize()
    try:
        yield context
    finally:
        if context.stage_id != -1:
            context.close()


@pytest.fixture
def run(context: LocalContext) -> Iterator[Run]:
    """Yield a created simulation over the stage, with one participant attached and not yet started."""
    simulation = make_simulation(context.stage_id)
    simulation.create()
    simulation.attach_participant("holder", position=1)
    run = Run(context, simulation)
    try:
        yield run
    finally:
        if run.worker is not None and run.worker.is_alive():
            run.stop()
        simulation.close()


def values(result: Any) -> list[float]:
    """Flatten read values to a list."""
    return np.asarray(result.numpy()).ravel().tolist()


def code_of(call: Any) -> StatusCode:
    """Run a read expected to fail and return its status code."""
    with pytest.raises(StatusError) as error:
        call()
    return error.value.code


def test_a_stage_without_a_simulation_has_nothing_published(context: LocalContext) -> None:
    """Refuse a read of a stage no simulation publishes into, with or without publication times."""
    state = _PublishedState(context.stage_id)
    assert code_of(lambda: state.read(["/A"], "x")) == StatusCode.PRECONDITION_FAILED
    assert code_of(lambda: state.read_with_timestamps(["/A"], "x")) == StatusCode.PRECONDITION_FAILED


def test_before_the_first_start_the_stage_values_are_published_at_time_zero(run: Run) -> None:
    """Read the authored value before the first start, while no time has been sealed yet."""
    state = _PublishedState(run.context.stage_id)
    result, times = state.read_with_timestamps(["/A"], "x")
    assert values(result) == [1.0]
    assert times == [0]
    assert values(state.read("/A", "x")) == [1.0]
    assert code_of(lambda: state.read(["/A"], "x", time=0)) == StatusCode.OUT_OF_RANGE


def test_paused_and_stopped_runs_serve_their_published_state(run: Run) -> None:
    """Read at a step's time while paused and at the latest state after the run stops."""
    state = _PublishedState(run.context.stage_id)
    run.start()
    run.simulation.step(TICK)
    result, times = state.read_with_timestamps("/A", "x", time=TICK)
    assert values(result) == [1.0]
    assert len(times) == 1
    assert values(state.read("/A", "x", time=TICK)) == [1.0]
    run.stop()
    assert values(state.read(["/A"], "x")) == [1.0]


def test_a_plain_read_reports_no_publication_times(run: Run) -> None:
    """Skip the publication-time lookup when the caller asks for values only."""
    from isaacsim.usd.ovstage.bindings._bindings import _read_published

    result, times = _read_published(run.context.stage_id, ["/A"], "x", timestamps=False)
    assert values(result) == [1.0]
    assert times == []


def test_a_missing_prim_is_absent(run: Run) -> None:
    """Report a prim the published state does not hold as an absent value."""
    state = _PublishedState(run.context.stage_id)
    with pytest.raises(StatusError) as error:
        state.read("/Nope", "x")
    assert error.value.code == StatusCode.INVALID_ARGUMENT
    assert "absent" in error.value.details


def test_closing_the_simulation_or_the_stage_ends_the_published_state(run: Run) -> None:
    """Refuse reads once the simulation is closed, and once the stage is closed too."""
    state = _PublishedState(run.context.stage_id)
    run.simulation.close()
    assert code_of(lambda: state.read(["/A"], "x")) == StatusCode.PRECONDITION_FAILED
    run.context.close()
    assert code_of(lambda: state.read(["/A"], "x")) == StatusCode.PRECONDITION_FAILED
