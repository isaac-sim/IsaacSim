<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Schedule physics and monitoring at different rates

`main.py` authors a cube above a ground plane. It runs the cube in an orchestration `Simulation`
with two participants:

- `physics`, a `PhysicsParticipant` from `isaacsim.physics.manager`, steps OvPhysX or Newton at 60 Hz
  and publishes each body's world transform to the stage.
- `monitor`, a `PythonParticipant` at 30 Hz placed before physics, reads the cube's height through
  a `RigidBody` over the finalized `LocalContext` during its own activations. Because it runs
  before physics, at each time it reads the previous physics step. Activations run one at a time, so
  it never reads while physics steps.

The monitor yields after each reading. The runtime schedules its generator and handles errors and
cleanup. The owner advances the simulation for a limited duration. It then stops the simulation and
reads the last transform that physics published.

Use OvPhysX by default, or select Newton with `--engine newton --device cpu`. For a CUDA smoke run,
replace `cpu` with `cuda:0`. The example passes `NewtonConfig(device=...)` through
`PhysicsConfig.engine_config`. The physics participant registers Newton and unregisters it when it
closes. You can run the example again in the same process after cleanup. A Newton engine that is
already registered must close before this example can create its configured participant.

The `default` and `newton_cpu` tests check that the cube falls and settles, the monitor runs at 30 Hz,
and physics publishes the settled pose to the stage. The `newton_after_physx_cpu` test first runs
OvPhysX in the same process. Both engines are then loaded, and the example selects Newton as the active engine.
It then runs Newton a second time to check that cleanup allows a rerun.
