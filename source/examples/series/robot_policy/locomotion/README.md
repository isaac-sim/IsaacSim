<!-- SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# H1 locomotion policy

Run a CPU Warp-NN locomotion policy for H1 on flat ground with CPU PhysX dynamics.

OpenGL renders on the GPU, including in headless mode. On Linux hosts without a GPU, it falls back
to Mesa's software renderer at lower frame rates. The manifest declares the Python packages and Isaac
Sim libraries for this example.

## Run options

- `--velocity`: Forward speed command in m/s. The default is `0.5`; use `0` to stand.
- `--duration`: Simulated seconds. The default is `10`.
- `--headless`: Render images at 2 Hz without opening the desktop viewer.

## Assets

The example bundles the ONNX policy, environment configuration, and IO descriptor.
It loads `Isaac/IsaacLab/Robots/Unitree/H1/h1_minimal.usd` from the default Isaac Sim
asset root. For offline use, set `ISAACSIM_ASSET_ROOT` to a compatible local asset
pack containing that file and its USD dependencies, including
`instanceable_meshes.usd` in the same directory. Keep the asset pack's directory
structure intact.

The example checks that the robot's visual and collision meshes resolve before
starting the simulation.

If your H1 USD overlay introduces a modern armature attribute, author its
intended value explicitly, including zero if that is the desired tuning. An
attribute declaration without a value can mask the armature authored in the
legacy PhysX joint property.

## Control loop

Before physics initializes, the example sets up the scene and applies spawn-time
PhysX settings. Once physics is ready, it applies explicit drive gains, armature,
and effort and velocity limits to the live articulation. If the H1 asset stores
armature only in the legacy PhysX joint property, the example uses that value as
a fallback before applying the exported overrides. It then resets the robot to
the exported state.

The example binds the policy to the live joint order and reads state, runs
inference, and applies targets at the interval in the environment configuration.
Implicit drives hold the targets between policy updates.
