# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Run a generator once per activation with PythonParticipant."""

from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.simulation import make_simulation

stage = make_usd_context(Backend.OVSTAGE)
stage.create()
stage.define_prim("/World/Robot", "Xform")
context = make_local_context(stage.stage_id, Backend.OVSTAGE)
with make_simulation(stage.stage_id) as simulation:
    simulation.create()

    # [start-control]
    from collections.abc import Generator

    from isaacsim.common.interfaces import ISimulationView
    from isaacsim.simulation import PythonParticipant, RationalRate

    def control(data: ISimulationView) -> Generator[int, None, str]:
        """Write one command per activation for ten activations, then finish with a result."""
        for value in range(10):
            data.write("/World/Robot", "command", [float(value)])
            yield value
        return "finished"

    controller = PythonParticipant(control, rate=RationalRate(60))
    simulation.attach_participant("controller", controller, position=1)
    # [end-control]

    # At 100 ms the generator has yielded 0 through 6, one value per 60 Hz activation.
    simulation.step(100_000_000)
    assert not controller.done and controller.value == 6, controller.value
    # Ten yielding activations run from 0 to 150 ms; the eleventh, at 166.7 ms, returns.
    simulation.step(200_000_000)

    assert controller.done and controller.result == "finished"
    simulation.suspend_participant("controller")
    assert simulation.is_participant_suspended("controller")
    assert context.read("/World/Robot", "command").numpy().ravel().tolist() == [9.0]

    # [start-output-rate]
    def publish(data: ISimulationView) -> Generator[None, None, None]:
        """Run every activation and write only on the activations that own an output time."""
        while True:
            if data.output_time is not None:
                data.write("/World/Robot", "target", [float(data.output_time)])
            yield

    publisher = PythonParticipant(publish, rate=RationalRate(120))
    simulation.attach_participant("publisher", publisher, position=2, output_rate=RationalRate(30))
    # [end-output-rate]

    # Over 50 ms the publisher runs at 120 Hz and publishes at output times 0 and 33.3 ms
    # on its own timeline, which starts when it attaches.
    simulation.step(50_000_000)
    assert context.read("/World/Robot", "target").numpy().ravel().tolist() == [33_333_333.0]
context.close()
stage.close()
