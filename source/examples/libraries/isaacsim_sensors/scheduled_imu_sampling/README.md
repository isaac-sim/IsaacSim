<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Schedule IMU sampling at multiple rates

Compare three inertial measurement units (IMUs) on a cube as it falls and tumbles.
Physics runs at 60 Hz. The IMUs measure the same motion at 15.5 Hz, 60 Hz, and 200 Hz.
Two `ovsensors` participants write samples to the RenderVars selected by each IMU's
RenderProduct. Every 255 ms of simulation time, `main.py` prints the latest sample from each IMU.

## Prerequisites

The example runner installs the sensor participant, physics sensor provider, IMU models,
shared interfaces, and `ovsensors` wheel.

The IMUs require rigid-body accelerations. OvPhysX reports them. Newton reports them only
with the MuJoCo-Warp solver, so `main.py` selects it with `MuJoCoSolverConfig`. This solver
requires `mujoco-warp`. IMU creation fails if the solver cannot report accelerations.

## What it shows

- **Scene and IMUs:** `main.py` authors a ground plane, a rigid cube, and a `PhysicsScene` on a simulation context.
  `ImuSensor.define` creates each IMU as an `IsaacImuSensor` prim under the cube that it measures, with a
  RenderProduct and one RenderVar for each output. An IMU must sit at the origin of its rigid body, with the axes of
  the body.
- **Outputs:** `SpecificForce` (the acceleration less gravity, in the body frame), `AngularVelocity`, `Orientation`
  (`(x, y, z, w)`), and `CoordinateAcceleration`. A body at rest reads +9.81 m/s^2 upward in `SpecificForce`.
- **IMU rates:** `main.py` passes each IMU's frame rate to `ImuSensor.define` as `frame_rate`. The sensors read the
  engine's latest state, so the rate decides which participant serves an IMU.
- **At or below the physics rate:** The `ovsensors` participant is at position 2, attached reactively with physics as
  its trigger producer. The simulation runs it each time physics publishes, at the physics time, so each sample reads
  that step's state. The 60 Hz IMU samples at every physics step. The 15.5 Hz IMU samples at the first physics step at
  or after each of its sample times, so its samples are 3 or 4 physics steps apart.
- **Faster than physics:** A reactive participant can sample at most once per physics publication.
  The 200 Hz IMU therefore uses `ovsensors_fast`, a separate participant at position 3 with a
  fixed rate of 200 Hz. Each sample uses the most recent physics step at or before its sample time.
  Samples between steps repeat that state. The 200 Hz sample times coincide with physics steps only every 50 ms.
- **Assigning sensors:** Each participant handles only enabled RenderProducts for its host.
  `ovsensors` serves host 0 by default. `ovsensors_fast` serves host 1. For the 200 Hz IMU,
  `main.py` passes `host=1` to `ImuSensor.define` to set `isaac:sensor:host` on its product.
- **Sensor models:** The 60 Hz IMU adds noise. The other two IMUs are ideal. Configure noise in
  code. Pass `models=[Imu()]` or `models=[NoisyImu(...)]` to `make_physics_provider` to create
  a provider for each model. Each provider serves only one participant.
- **Choosing a provider:** Both providers on `ovsensors` support the same IMU schema. Each IMU
  must identify one of them. Pass `imu_ideal` or `imu_noisy` as the `provider` argument to
  `ImuSensor.define` to set `isaac:sensor:provider`. The only provider on `ovsensors_fast` is
  ideal and uses the default token from `define()`, `PROVIDER_TOKEN`. If the product has no provider
  token, the participant logs a warning and cannot serve the IMU.
- **Filter widths:** The noisy IMU's prim sets filter widths of `[4, 4, 1]`, so it averages its latest four samples of
  linear acceleration and angular velocity, which reduces the noise.
- **Reading samples:** After each `step()`, the host calls `read_output_frames` from
  `isaacsim.sensors.outputs` through its local context. One call reads the selected RenderVars
  for a sensor. The simulation is paused, so the outputs come from the same step. A frame without
  a sample has `valid` set to false. The stage keeps only the latest sample for each sensor.

## Options

- `--engine`: the physics engine, `physx` (OvPhysX, the default) or `newton`. The sensors are the same for both, and
  the example's tests run both. The first Newton run compiles Warp kernels, which takes about a minute.

## Expected output

For each report, a line for each IMU with the sample time, its state, the specific force, and the angular velocity. The
reports come every 255 ms, 15.3 physics steps, so each of the 8 reports falls between physics steps. The 60 Hz IMU shows
the last physics step, with noise, and the 15.5 Hz IMU the last physics step it sampled at. The 200 Hz IMU shows the
report time, later than the 60 Hz IMU's sample, and repeats the state of the last physics step. At the end, the example
prints the number of valid samples and the specific force of the ideal 200 Hz IMU once the cube is at rest, which is
about 9.81 m/s^2 upward.
