# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Load the OvPhysX backend by importing its module, then select it."""

# doc-snippet: requires=cuda
# doc-snippet: locks=physics_backend

import isaacsim.physics.registration as registration
from isaacsim.physics.manager import PhysicsManager

# Another engine is registered and selected first, so selecting OvPhysX has an effect.
other = registration.register_simulation(registration.SimulationBackend(), "other")
assert PhysicsManager.get_instance().switch_physics_engine("other")

# [start-select]
import isaacsim.physics_engines.physx
from isaacsim.physics.manager import PhysicsManager

physics_manager = PhysicsManager.get_instance()
if not physics_manager.switch_physics_engine("physx"):
    raise RuntimeError("OvPhysX physics engine is unavailable.")
# [end-select]

# OvPhysX is the one active engine, so entity views and manager calls use it.
active = [
    registration.get_simulation_name(i)
    for i in registration.get_simulation_ids()
    if registration.is_simulation_active(i)
]
assert active == ["physx"], active
registration.unregister_simulation(other)
