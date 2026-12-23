# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Step an application view from a worker thread while the simulation runs for 100 ms."""

from __future__ import annotations

import io
import sys

console = sys.stdout
sys.stdout = io.StringIO()

# [start-usage]
import threading

from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.simulation import RationalRate, SimulationView, SimulationViewContext, make_simulation


def produce(view: SimulationView) -> None:
    """Write the current time at each activation until the simulation stops."""
    while view.step():
        # Published when the next step() completes this activation.
        view.write("/Sensor", "observation", [view.current_time])


# Author the stage first; the simulation borrows it.
stage = make_usd_context(Backend.OVSTAGE)
stage.create()
stage.define_prim("/Sensor", "Xform")
# A context over the stage reads the run's results.
context = make_local_context(stage.stage_id, Backend.OVSTAGE)
with make_simulation(stage.stage_id) as simulation:
    simulation.create()
    simulation.attach_participant("producer", position=1)
    view = simulation.bind_view(SimulationViewContext("producer", rate=RationalRate(60)))
    worker = threading.Thread(target=produce, args=(view,))
    worker.start()
    try:
        simulation.step(100_000_000)  # Runs 100 ms of simulation time, then pauses.
    finally:
        simulation.stop()
        worker.join()
    # One value per prim, in a column of one.
    print(context.read("/Sensor", "observation").numpy().ravel())
context.close()
stage.close()
# [end-usage]

printed, sys.stdout = sys.stdout.getvalue(), console
# The last activation in the 100 ms run is at 100 ms; its write is the observation.
assert printed.splitlines()[-1] == "[100000000]", printed
