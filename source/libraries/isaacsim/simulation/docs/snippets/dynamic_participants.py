# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Add and remove a controller without rebuilding a single-process simulation."""

from __future__ import annotations

from collections.abc import Generator

from isaacsim.common.interfaces import ISimulationView
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.simulation import make_simulation


def clock(data: ISimulationView) -> Generator[None, None, None]:
    """Keep advancing the simulation while controllers come and go."""
    while True:
        yield


def control(data: ISimulationView) -> Generator[None, None, None]:
    """Publish one command per controller activation."""
    command = 0
    while True:
        data.write("/Robot", "command", [float(command)])
        command += 1
        yield


stage = make_usd_context(Backend.OVSTAGE)
stage.create()
stage.define_prim("/Robot", "Xform")
context = make_local_context(stage.stage_id, Backend.OVSTAGE)
try:
    with make_simulation(stage.stage_id) as simulation:
        simulation.create()
        # [start-dynamic]
        from isaacsim.simulation import PythonParticipant

        simulation.attach_participant("clock", PythonParticipant(clock), position=1)
        simulation.step(100_000_000)

        simulation.attach_participant("controller", PythonParticipant(control), position=2)
        simulation.step(100_000_000)
        command = context.read("/Robot", "command").numpy().copy()

        simulation.remove_participant("controller")
        simulation.step(100_000_000)
        assert simulation.current_time == 300_000_000
        assert (context.read("/Robot", "command").numpy() == command).all()
        # [end-dynamic]
finally:
    context.close()
    stage.close()
