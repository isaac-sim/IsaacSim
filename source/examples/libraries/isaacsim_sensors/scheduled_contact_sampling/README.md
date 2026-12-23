<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Schedule contact sampling

Measure contact as a rigid cube falls onto a ground plane.
Physics runs at 60 Hz. After each physics step, the `ovsensors` participant reads the sensor
and writes the sample to the RenderVars that the sensor's RenderProduct selects.
`main.py` prints the latest sample every quarter second of simulation time.
For an example with several IMUs, see `sensors.imu_simulation`.

## Prerequisites

The example needs the `isaacsim-sensors-physics` and `isaacsim-sensors-participant` libraries, which depend on the
`ovsensors` wheel. The scene is a cube and a ground plane that `main.py` authors, so it fetches no assets.

## What it shows

- **Scene and sensor:** `main.py` authors a ground plane, a cube with a collider and a rigid body, and a `PhysicsScene`
  on a simulation context. `ContactSensor.define` creates an `IsaacContactSensor` prim as a child of the cube that it
  reads, with a RenderProduct and one RenderVar for each output. The parent of the sensor prim is the body whose
  contacts it reports.
- **Sleeping:** A body that comes to rest falls asleep, and PhysX then reports no contacts for it. The example sets the
  sleep threshold of the cube to 0, so the sensor keeps reporting the cube's weight while it rests.
- **Contact points without force:** The contacts are the points that the engine reports, whatever their force. Newton
  reports the four corners of the cube in the report just before the first force, with an impulse of 0 and `InContact`
  at 0.
- **Contact reports:** PhysX reports the contacts of the bodies that carry the `PhysxContactReportAPI` schema, so the
  example applies it to the cube. Newton reports the contacts of any rigid body.
- **Outputs:** `ForceMagnitude` is the length of the net contact force on the cube, `InContact` is 1 while that force
  reaches the minimum of the sensor's `threshold`, and `Contacts` lists the contacts. The default `threshold` is
  `(0.01, 100000)`. A `radius` above 0 would count only the contacts within that distance of the sensor prim.
- **Contacts tensor:** `Contacts` is shaped `(N, C, 3)`: one row for each of the N contacts of the cube, and one vector
  of three for each of the C channels that its RenderVar lists, here `Position` and `Impulse`. `Position` is the point of
  the contact in the world frame, and `Impulse` is the force on the cube times the length of the step. A step with no
  contact has no rows. The engine keeps a fixed number of contact records, so a body with more contacts than that misses
  some.
- **Sensor participant:** Pass the provider from `make_physics_provider` to `make_participant`.
  The participant uses `isaac:sensor:provider` to match each enabled RenderProduct to its provider.
  By default, `define()` sets this attribute to `PROVIDER_TOKEN`, the key for the physics provider.
  Each RenderVar publishes the output with the same name.
- **Participant order:** Physics is at position 1 and the sensor participant at position 2. The sensor reads the latest
  physics state, so each activation fails unless physics stepped for the same time.
- **Reading samples:** After each `step()`, the host calls `read_output_frames` from
  `isaacsim.sensors.outputs` through its local context. One call reads the selected RenderVars
  for a sensor. The simulation is paused, so the outputs come from the same step. A frame without
  a sample has `valid` set to false. The stage keeps only the latest sample for each sensor.

## Options

- `--engine`: the physics engine, `physx` (OvPhysX, the default) or `newton`. The sensor is the same for both. Newton
  runs the MuJoCo-Warp solver, which needs the `mujoco-warp` package. The first Newton run compiles Warp kernels, which
  takes about a minute.

## Expected output

For each report, one line with the sample time, whether the cube is in contact, the force and the number of contacts,
and one line for each contact with its position and impulse. The first reports show no contact, because the cube is
still falling. At the end, the example prints the number of valid samples. `test.py` checks that the cube is free in the
first report and that the sensor then reports contact points on the ground.
