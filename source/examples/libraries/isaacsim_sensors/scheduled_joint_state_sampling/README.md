<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Schedule joint state sampling

Read the joint state of a moving robot with one revolute joint and one prismatic joint.
Physics runs at 60 Hz. After each physics step, the `ovsensors` participant reads the sensor
and writes the sample to the RenderVars that the sensor's RenderProduct selects.
`main.py` prints the latest sample every quarter second of simulation time.
For an example with several IMUs, see `sensors.imu_simulation`.

## Prerequisites

The example needs the `isaacsim-sensors-physics` and `isaacsim-sensors-participant` libraries, which depend on the
`ovsensors` wheel. The first run downloads the `SimpleArticulation` robot from the Isaac Sim asset root.

## What it shows

- **Scene and sensor:** `main.py` references the robot and adds a `PhysicsScene` on a simulation context.
  `JointStateSensor.define` creates an `IsaacJointStateSensor` prim as a child of the articulation that it reads, with a
  RenderProduct and one RenderVar for each output. The sensor needs no settings.
- **Outputs:** `Positions`, `Velocities` and `Efforts`, each with one value for each degree of freedom (DOF), in
  articulation order. Revolute DOFs are in radians, radians per second and newton-meters. Prismatic DOFs are in stage
  length units, stage length units per second and newtons. This stage uses meters. The sensor does not convert units,
  because the engine does not report the type of a DOF.
- **Efforts:** the applied effort on each DOF (`Articulation.get_dof_projected_joint_forces()`), which includes the
  drives' force.
- **DOF names:** A sample holds numbers only, so it does not carry the names of the DOFs. The example reads them from
  the articulation with `Articulation.dof_names`, in the same order.
- **Sensor participant:** Pass the provider from `make_physics_provider` to `make_participant`.
  The participant uses `isaac:sensor:provider` to match each enabled RenderProduct to its provider.
  By default, `define()` sets this attribute to `PROVIDER_TOKEN`, the key for the physics provider.
  Each RenderVar publishes the output with the same name.
- **Participant order:** Physics is at position 1, the sensor participant at position 2, and a control participant that
  moves the position targets of the joints at position 3. The sensor reads the latest physics state, so each activation fails
  unless physics stepped for the same time.
- **Reading samples:** After each `step()`, the host calls `read_output_frames` from
  `isaacsim.sensors.outputs` through its local context. One call reads the selected RenderVars
  for a sensor. The simulation is paused, so the outputs come from the same step. A frame without
  a sample has `valid` set to false. The stage keeps only the latest sample for each sensor.

## Options

- `--engine`: the physics engine, `physx` (OvPhysX, the default) or `newton`. The sensor is the same for both. Newton
  runs the MuJoCo-Warp solver, which needs the `mujoco-warp` package, with `link_incoming_joint_force=True` so that it
  reports the projected joint forces. The first Newton run compiles Warp kernels, which takes about a minute.

## Expected output

For each report, one line for each DOF with the sample time, its position, its velocity and its effort. At the end, the
example prints the number of valid samples. `test.py` checks that the reported positions change and that the drives
apply an effort while they run, on both supported physics engines.
