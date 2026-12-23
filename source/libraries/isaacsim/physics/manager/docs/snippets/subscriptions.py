# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Receive a callback after each physics step until the subscription is released."""

# doc-snippet: requires=cuda
# doc-snippet: locks=physics_backend

import contextlib
import io
from pathlib import Path

import isaacsim.physics.manager as manager
import isaacsim.physics_engines.physx  # noqa: F401
from isaacsim.context.local import LocalContext

USDA = (Path(__file__).parent / "scene.usda").read_text(encoding="utf-8")

stage = LocalContext()
stage.create_from_string(USDA)
stage.finalize()
assert manager.initialize(stage.stage_pointer, "", owner=stage)

output = io.StringIO()
with contextlib.redirect_stdout(output):
    # [start-subscribe]
    import isaacsim.physics.registration as registration

    def on_step(elapsed_time: float, context: registration.PhysicsStepContext) -> None:
        """Print the step duration and the simulation that stepped."""
        print(elapsed_time, int(context.simulation_id))

    subscription = manager.subscribe_physics_on_step_events(
        pre_step=False,
        order=0,
        on_update=on_step,
    )
    try:
        manager.simulate(1.0 / 60.0, 0.0)
    finally:
        subscription.unsubscribe()
    # [end-subscribe]
    manager.simulate(1.0 / 60.0, 1.0 / 60.0)

# One line for the subscribed step, none after unsubscribe.
lines = output.getvalue().splitlines()
assert len(lines) == 1, lines
assert abs(float(lines[0].split()[0]) - 1.0 / 60.0) < 1e-6
assert manager.close()
stage.close()
