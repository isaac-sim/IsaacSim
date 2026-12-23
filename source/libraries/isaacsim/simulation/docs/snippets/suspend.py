# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Hold one participant's activations while the rest of the simulation keeps running."""

from __future__ import annotations

from collections.abc import Generator

from isaacsim.common.interfaces import ISimulationView
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation


def clock(view: ISimulationView) -> Generator[None, None, None]:
    """Keep the simulation advancing while the counter is suspended."""
    while True:
        yield


def count(view: ISimulationView) -> Generator[None, None, None]:
    """Publish the number of activations so far."""
    activations = 0
    while True:
        view.write("/Robot", "count", [float(activations)])
        activations += 1
        yield


stage = make_usd_context(Backend.OVSTAGE)
stage.create()
stage.define_prim("/Robot", "Xform")
context = make_local_context(stage.stage_id, Backend.OVSTAGE)
with make_simulation(stage.stage_id) as simulation:
    simulation.create()
    simulation.attach_participant("clock", PythonParticipant(clock, rate=RationalRate(60)), position=1)
    simulation.attach_participant("counter", PythonParticipant(count, rate=RationalRate(60)), position=2)
    simulation.step(100_000_000)
    before = context.read("/Robot", "count").numpy().copy()

    # [start-suspend]
    simulation.suspend_participant("counter")
    suspended = simulation.is_participant_suspended("counter")
    simulation.step(100_000_000)  # Simulation time advances; the counter does not activate.
    held = context.read("/Robot", "count").numpy().copy()

    simulation.resume_participant("counter")
    simulation.step(100_000_000)  # The counter activates again.
    resumed = context.read("/Robot", "count").numpy().copy()
    # [end-suspend]

    assert suspended and not simulation.is_participant_suspended("counter")
    assert simulation.current_time == 300_000_000
    assert (held == before).all() and (resumed > held).all(), (before, held, resumed)
context.close()
stage.close()
