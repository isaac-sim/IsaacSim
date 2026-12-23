# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Write several attributes together, then read them back as one table."""

from __future__ import annotations

from collections.abc import Generator

from isaacsim.common.interfaces import ISimulationView
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation


def clock(view: ISimulationView) -> Generator[None, None, None]:
    """Keep the simulation advancing."""
    while True:
        yield


stage = make_usd_context(Backend.OVSTAGE)
stage.create_from_string("""#usda 1.0
(
    upAxis = "Z"
    metersPerUnit = 1
    kilogramsPerUnit = 1
)
def Cube "A" {
    double size = 4
    double weight = 1
}
def Cube "B" {
    double size = 8
}
""")
context = make_local_context(stage.stage_id, Backend.OVSTAGE)
with make_simulation(stage.stage_id) as simulation:
    simulation.create()
    simulation.attach_participant("clock", PythonParticipant(clock, rate=RationalRate(60)), position=1)
    # [start-batch]
    import numpy as np

    # Before the first start, a single write of an attribute the prims have authors the stage at once. A batch of
    # attributes the stage lacks is one input to the run: both columns publish at time zero.
    context.write(["/A", "/B"], "size", np.array([6.0, 7.0]))
    context.write_batch(
        [
            ("/A", "load", np.array([2.5])),
            (["/A", "/B"], "heat", np.array([20.0, 21.0])),
        ]
    )
    simulation.step(100_000_000)

    # Rows follow the paths and columns follow the attributes. A prim without the attribute has None.
    table = context.read_attributes(["/A", "/B"], ["size", "load"], time=simulation.current_time)
    sizes, loads = table.columns
    # [end-batch]

assert table.paths == ["/A", "/B"]
assert [row.numpy().item() for row in sizes.rows] == [6.0, 7.0]
assert loads.rows[0].numpy().item() == 2.5 and loads.rows[1] is None
context.close()
stage.close()
