# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Attach a caller-owned OVStage stage to the active engines, step it, and detach it."""

# doc-snippet: requires=cuda
# doc-snippet: locks=physics_backend

from pathlib import Path

import isaacsim.physics.manager
import isaacsim.physics_engines.physx
from isaacsim.context.local import LocalContext

USDA = (Path(__file__).parent / "scene.usda").read_text(encoding="utf-8")

# A finalized local context owns an OVStage stage; OvPhysX reads the stage through its native handle.
ovstage_owner = LocalContext()
ovstage_owner.create_from_string(USDA)
ovstage_owner.finalize()
ovstage_handle = ovstage_owner.stage_pointer
usd_identifier = ""
steps = []
step_events = isaacsim.physics.manager.subscribe_physics_on_step_events(
    pre_step=False, order=0, on_update=lambda elapsed_time, context: steps.append(elapsed_time)
)

# [start-drive]
import isaacsim.physics.manager as manager

# ovstage_handle, usd_identifier, and ovstage_owner are created by the caller.
if not manager.initialize(ovstage_handle, usd_identifier, owner=ovstage_owner):
    raise RuntimeError("physics initialization failed")

try:
    manager.simulate(1.0 / 60.0, 0.0)
    manager.simulate_asynchronously(1.0 / 60.0, 1.0 / 60.0)
    manager.fetch_results()
finally:
    if not manager.close():
        raise RuntimeError("a backend did not detach its stage")
# [end-drive]

# Both the synchronous and the asynchronous step ran, and close detached the stage.
assert len(steps) == 2, steps
assert isaacsim.physics.manager.get_attached_stage() == 0
step_events.unsubscribe()
ovstage_owner.close()
