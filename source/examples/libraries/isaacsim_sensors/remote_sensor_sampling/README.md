<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Sample physics sensors in another process

This example runs an IMU and a contact sensor in a process of their own. A cube falls 1 m onto a ground plane while
it spins about its vertical axis. The host process runs PhysX at 60 Hz. A sensor process joins the host's simulation
and samples the IMU's `SpecificForce` and `AngularVelocity` and the contact sensor's `ForceMagnitude` and `InContact`
at 60 or 30 Hz. With `--in-process`, the host runs the same sensors itself, and they sample the same values, bit for
bit.

| Process | File | Role |
| --- | --- | --- |
| Host | `main.py` | Authors the scene, runs PhysX at position 1 and serves the run with a `SimulationServer`. Steps the run one physics step at a time for one second and reads the sensors' frames after each step. |
| Sensors | `sensors.py` | Authors the same scene, joins the host's simulation with a `RemoteContext`, and attaches the sensor participant that `make_sensors()` makes at position 2. |

`scene.py` holds what both share: the simulation's identity, the rates, and the scene.

## Run

`python main.py` starts the sensor process and prints both sensors' samples every 50 ms of simulated time.
`--sensor-rate 30` makes the sensors sample at 30 Hz, and `--in-process` runs them in the host's process instead.

## How the sensors run in another process

- **Timing from the joined slot:** the host attaches a slot at position 2 with no participant and with
  `initialization=True`, and binds the process that joins it at 60 Hz. The sensor process attaches its participant
  to that slot, so it runs after each physics step, in the host's schedule, as it would in the host. Time zero waits
  for the slot's initialization activation, in which the sensors are created.
- **Data from the `RemoteContext`:** the sensors read the cube through the context they are given. In the sensor
  process that is its `RemoteContext`, which sends each read to the host.
- **Same code:** `make_sensors(context)` builds the participant in both modes. Only the context differs, and where the
  host attaches it.

## Why the samples are exact

The sensors read the cube's accelerations, velocities, pose, and net contact force.
The host waits for the sensor process to finish before it advances physics again.
It serves each read from the engine state at the end of the previous physics step.
Both local and remote sensors use the same values and the same float64 sensor model.

Physics publishes no transforms (`PhysicsConfig.publish_transforms = False`), in both modes. The IMU then reads the
cube's pose from the engine as well. With publication on, the host would serve the pose from the matrices it
publishes, and the IMU's outputs would differ from the in-process ones in their last bits.

## Not covered

- Physics in another process than the host's: the host serves engine data only from an engine that runs in its own
  process, so the sensors cannot be created.
- The contact sensor's `Contacts` output and a contact `radius`: both need the engine's raw contact records, which the
  host does not serve to other processes.
- Newton, reactive (physics-triggered) sensor participants in a joined process, and sensors faster than physics.

## Test

`test.py` runs the example in process and remotely at 60 and 30 Hz. It checks that both modes read the same frames on
every step, bit for bit: status, frame ID, times, type, shape and values. It checks that no frame exists at time zero,
that each sample is new and taken at its step's time, and that at 30 Hz the sensors hold their sample between
samples. It checks that the samples show the fall, the spin, the landing and the cube's weight at rest, and that
samples one physics step apart differ, so a read one step late would fail the comparison. Finally, a second remote
run at 60 Hz reads the same frames as the first.
