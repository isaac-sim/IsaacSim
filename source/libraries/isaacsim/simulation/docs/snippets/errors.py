# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Catch the StatusError that a nonzero-latency view request raises."""

from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.simulation import make_simulation

stage = make_usd_context(Backend.OVSTAGE)
stage.create()
with make_simulation(stage.stage_id) as simulation:
    simulation.create()
    simulation.attach_participant("late", position=1)
    code = None

    # [start-errors]
    from isaacsim.simulation import RationalRate, SimulationViewContext, StatusError

    try:
        simulation.bind_view(SimulationViewContext("late", rate=RationalRate(30), latency=1))
    except StatusError as error:
        code = error.code  # StatusCode.NOT_SUPPORTED
    # [end-errors]

    from isaacsim.simulation import StatusCode

    assert code == StatusCode.NOT_SUPPORTED, code
stage.close()
