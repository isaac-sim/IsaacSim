# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Run fixed-rate and reactive application workers that exchange data through an OVStage stage."""

from __future__ import annotations

import argparse
import threading
from collections.abc import Callable
from typing import NamedTuple

from isaacsim.context.local import make_local_context
from isaacsim.simulation import RationalRate, Simulation, SimulationView, SimulationViewContext, make_simulation


class RunResult(NamedTuple):
    """Observations from one bounded multirate run."""

    producer_count: int
    """Number of producer activations."""
    controller_times: list[int]
    """Simulation times of controller activations, in nanoseconds."""
    commands: list[int]
    """Commands computed by the controller."""
    reported_commands: list[int]
    """Commands read by the reporter."""
    final_time: int
    """Simulation time when the bounded run ended, in nanoseconds."""
    final_command: int
    """Command the owner read through its context after the run."""


def main() -> RunResult:
    """Coordinate a 60 Hz producer, reactive controller, and 30 Hz reporter for 100 ms.

    Returns:
        Observations recorded by the application workers.
    """
    producer_count = 0
    controller_times: list[int] = []
    commands: list[int] = []
    reported_commands: list[int] = []
    errors: list[Exception] = []

    def produce(view: SimulationView) -> None:
        nonlocal producer_count
        while view.step():
            producer_count += 1
            if producer_count % 4 != 2:
                # Writing is the publication that triggers the reactive controller.
                view.write("/Sensor", "observation", [producer_count])
                print(f"{view.current_time} ns producer: observation={producer_count}")
            else:
                print(f"{view.current_time} ns producer: NoOutput")

    def control(view: SimulationView) -> None:
        while view.step():
            command = int(view.read("/Sensor", "observation").numpy()[0]) * 10
            view.write("/Controller", "command", [command])
            controller_times.append(view.current_time)
            commands.append(command)
            print(f"{view.current_time} ns controller: command={command}")

    def report(view: SimulationView) -> None:
        while view.step():
            command = int(view.read("/Controller", "command").numpy()[0])
            reported_commands.append(command)
            print(f"{view.current_time} ns reporter: command={command}")

    # Author the stage before the simulation starts; the components exchange data through its attributes.
    local_context = make_local_context()
    try:
        local_context.create()
        local_context.define_prim(["/Sensor", "/Controller"], "Xform")
        # Move the authored stage to OVStage, which the simulation borrows.
        local_context.finalize()
        with make_simulation(local_context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("producer", position=1)
            simulation.attach_participant("controller", position=2, reactive=True, trigger_producers=["producer"])
            simulation.attach_participant("reporter", position=3)
            contexts = [
                SimulationViewContext("producer", rate=RationalRate(60)),
                SimulationViewContext("controller"),
                SimulationViewContext("reporter", rate=RationalRate(30)),
            ]

            def run_component(
                owner: Simulation, function: Callable[[SimulationView], None], view: SimulationView
            ) -> None:
                try:
                    function(view)
                except Exception as error:
                    errors.append(error)
                    owner.fail(str(error))

            threads: list[threading.Thread] = []
            try:
                for function, context in zip((produce, control, report), contexts, strict=True):
                    # The threads are joined before the simulation is released below.
                    thread = threading.Thread(
                        target=run_component,
                        args=(simulation, function, simulation.bind_view(context)),
                        name=context.identity,
                    )
                    thread.start()
                    threads.append(thread)
                simulation.step(100_000_000)
            finally:
                simulation.stop()
                for thread in threads:
                    thread.join()
            if errors:
                raise errors[0]
            final_time = simulation.current_time
            # The owner reads the result through its context after the run, a number per prim as a column.
            final_command = int(local_context.read("/Controller", "command").numpy().ravel()[0])
            print(f"final command={final_command}")
        # Release the simulation, which borrows the stage, before closing the stage.
        del simulation
    finally:
        if local_context.stage_id != -1:
            local_context.close()

    print(
        f"producer={producer_count} activations, controller={len(commands)} activations, "
        f"reporter={len(reported_commands)} activations"
    )
    return RunResult(producer_count, controller_times, commands, reported_commands, final_time, final_command)


if __name__ == "__main__":
    try:
        argparse.ArgumentParser(description=__doc__).parse_args()
        main()
    except KeyboardInterrupt:
        pass
