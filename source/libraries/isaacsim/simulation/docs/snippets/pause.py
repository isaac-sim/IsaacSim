# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Pause a continuous run, run it until 100 ms later without waiting, then wait until it pauses there."""

import threading

from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.simulation import RationalRate, SimulationView, SimulationViewContext, make_simulation


def produce(view: SimulationView) -> None:
    """Step the participant's view until the run ends.

    Args:
        view: The participant's simulation view.
    """
    while view.step():
        pass


stage = make_usd_context(Backend.OVSTAGE)
stage.create()
with make_simulation(stage.stage_id) as simulation:
    simulation.create()
    simulation.attach_participant("producer", position=1)
    view = simulation.bind_view(SimulationViewContext("producer", rate=RationalRate(60)))
    worker = threading.Thread(target=produce, args=(view,))
    worker.start()
    try:
        # [start-pause]
        simulation.play()
        simulation.pause()
        stops_at = simulation.run_until(simulation.current_time + 100_000_000)
        paused = simulation.wait_until_paused(timeout_ns=60_000_000_000)
        # [end-pause]
        reached = simulation.current_time
    finally:
        simulation.stop()
        worker.join()
stage.close()

# The run paused at the time `run_until` returned.
assert paused and reached == stops_at, (paused, reached, stops_at)
