# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Run a PythonParticipant reactively whenever a producer publishes."""

from __future__ import annotations

# [start-consumer]
from collections.abc import Generator

from isaacsim.common.interfaces import ISimulationView
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation

stage = make_usd_context(Backend.OVSTAGE)
stage.create()
stage.define_prim("/Sensor", "Xform")
stage.define_prim("/Output", "Xform")
context = make_local_context(stage.stage_id, Backend.OVSTAGE)


def produce(view: ISimulationView) -> Generator[None, None, None]:
    """Publish the current time at each 20 Hz activation except the one at 50 ms."""
    while True:
        # Skip the 50 ms publication: an activation without writes must not trigger the consumer.
        if view.current_time != 50_000_000:
            view.write("/Sensor", "value", [float(view.current_time)])
        yield


with make_simulation(stage.stage_id) as simulation:
    simulation.create()
    simulation.attach_participant("producer", PythonParticipant(produce, rate=RationalRate(20)), position=1)

    def consume(view: ISimulationView) -> Generator[None, None, None]:
        """Copy the producer's value to the output at time zero and after each producer publication."""
        while True:
            # The producer must publish this value at time zero too, since every reactive participant starts there.
            value = view.read("/Sensor", "value")
            view.write("/Output", "value", value)
            yield

    consumer = PythonParticipant(consume)
    simulation.attach_participant(
        "consumer",
        consumer,
        position=2,
        reactive=True,
        trigger_producers=["producer"],
    )

    # The consumer writes on every activation, so this observer, triggered by the consumer, records when it ran.
    consumer_times = []

    def observe(view: ISimulationView) -> Generator[None, None, None]:
        """Record the time of each activation: at time zero and after each consumer publication."""
        while True:
            consumer_times.append(view.current_time)
            yield

    simulation.attach_participant(
        "observer", PythonParticipant(observe), position=3, reactive=True, trigger_producers=["consumer"]
    )
    # The producer publishes at 0 and 100 ms; each publication triggers the consumer, which copies it.
    simulation.step(120_000_000)
    assert consumer_times == [0, 100_000_000], consumer_times
    assert context.read("/Output", "value").numpy().ravel().tolist() == [100_000_000.0]
context.close()
stage.close()
# [end-consumer]
