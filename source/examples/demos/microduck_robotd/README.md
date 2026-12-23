<!-- SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# MicroDuck body for Pollen robotd

Isaac Sim acts as the MicroDuck body for Pollen's own robot software. Pollen's daemons connect to
this example as they connect to Pollen's MuJoCo body, so an app written against the robot's API
runs on the simulated robot and on the physical robot without changes.

The desktop viewer and the head camera use OVRTX and require an NVIDIA GPU with an RTX
driver. The camera still renders if you combine `--headless` with `--camera`.

The **Related tutorial** link on the example page gives the Pollen setup, the daemon commands, and
the walk, stop, and head-camera checks.

## Body behavior

`robot_io.py` answers `hello`, `read`, `write`, `gain`, `torque`, `slow` and `tof`: one JSON object
per line over TCP port 7801 (`--port`). Isaac Sim runs no policy; `robotd` runs the walking policy
and sends joint targets. The simulation runs in real time, because `robotd` runs its policy at
50 Hz of wall-clock time.

With `--camera`, the example renders the head camera and sends 640x360 UYVY frames at 30 fps to
`mediad --sim-camera` on TCP port 7901 (`--frame-port`).

The example references the MicroDuck with joint backlash under the configured Isaac Sim asset root,
because Pollen's walking policy needs that model. Like Pollen's simulator, the example uses position
actuators and can walk slower than commanded. Both models lack a mouth joint: the mouth slot reads
0, and the example ignores its targets.

The robot starts standing and holds that pose until `robotd` turns the torque on. It tips during the
startup ramp, then the policy stands it up. The time-of-flight sensor sees only the floor and has no noise.
The example does not simulate motor currents.
