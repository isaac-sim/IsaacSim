# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Run a Python engine that subclasses IViewParticipant in a local simulation."""

from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.simulation import make_simulation

stage = make_usd_context(Backend.OVSTAGE)
stage.create()
stage.define_prim("/Controller", "Xform")
stage.create_prim_attribute("/Controller", "gain", "double")
stage.write("/Controller", "gain", [2.0])

# [start-engine]
from isaacsim.common.interfaces import ISimulationView
from isaacsim.simulation import IViewParticipant, ParticipantActivation, Period, RationalRate


class Engine(IViewParticipant):
    """Write a command from the controller gain at every 60 Hz activation."""

    def __init__(self) -> None:
        super().__init__()
        self._period = Period(RationalRate(60))
        self._index = 0

    def initialize(self, view: ISimulationView) -> None:
        """Keep the view that activations read and write."""
        self._view = view

    def get_next_activation_time(self) -> int:
        """Return the time of the next activation in nanoseconds."""
        return self._period.time_at(self._index)

    def execute(self, activation: ParticipantActivation) -> bool:
        """Write the command and schedule the next activation at the next exact 60 Hz deadline."""
        self._index += 1
        gain = self._view.read("/Controller", "gain").numpy()[0]
        self._view.write("/Controller", "command", [gain * activation.time])
        return True  # Reports that this activation wrote output.

    def close(self) -> None:
        """Release nothing; the engine holds no resources."""


# [end-engine]


context = make_local_context(stage.stage_id, Backend.OVSTAGE)
with make_simulation(stage.stage_id) as simulation:
    simulation.create()
    simulation.attach_participant("engine", Engine(), position=1)
    simulation.step(50_000_000)
    command = context.read("/Controller", "command").numpy().ravel()
context.close()
stage.close()

# Activations ran at 0, 16_666_667, 33_333_333 and 50_000_000 ns; the last one wrote the command.
assert command.tolist() == [2.0 * 50_000_000], command
