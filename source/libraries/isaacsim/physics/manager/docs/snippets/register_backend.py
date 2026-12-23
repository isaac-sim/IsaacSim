# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Register a backend's simulation callbacks under a name, then unregister it."""

import contextlib
import io

output = io.StringIO()
with contextlib.redirect_stdout(output):
    # [start-register]
    import isaacsim.physics.registration as registration

    simulation = registration.SimulationBackend()
    simulation.simulation_functions.initialize = lambda ovstage, usd_identifier: True
    simulation.simulation_functions.close = lambda: True
    simulation.simulation_functions.get_attached_stage = lambda: 0
    simulation.simulation_functions.has_attached_stage = lambda: False
    simulation.simulation_functions.simulate = lambda elapsed_time, current_time: None
    simulation.simulation_functions.simulate_asynchronously = lambda elapsed_time, current_time: None
    simulation.simulation_functions.fetch_results = lambda: None
    simulation.simulation_functions.check_results = lambda: True

    simulation_id = registration.register_simulation(simulation, "MyEngine")
    # A participant engine names the stage data it reads; this one reads nothing more than the stage holds.
    import ovstage
    from isaacsim.usd.ovstage import register_population, unregister_population

    register_population("MyEngine", ovstage.population.Desc())
    try:
        print(registration.get_simulation_name(simulation_id))
    finally:
        unregister_population("MyEngine")
        registration.unregister_simulation(simulation_id)
    # [end-register]

assert output.getvalue() == "MyEngine\n"
assert simulation_id not in registration.get_simulation_ids()
