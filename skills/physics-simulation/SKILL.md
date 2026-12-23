---
name: physics-simulation
description: "Configure and validate standalone Isaac Sim physics managers, entities, registrations, and engine backends."
license: Apache-2.0
metadata:
  author: Renato Gasoto <info@nvidia.com>
---

# Standalone physics simulation

Read the public APIs and tests under `source/libraries/isaacsim/physics/{manager,registration,entities}`
and `source/libraries/isaacsim/physics_engines/{newton,physx}`. Use the installed-package
consumer examples under `source/examples/series/falling_cube` and `source/examples/series/physics_sensors`.

`isaacsim.physics_engines.runtime` prepares the installed engines and their USD schemas.
`isaacsim.usd.ovstage` owns generic OVStage runtime loading and stage-pointer integration.
Confirm backend support in the module tests rather than assuming equivalent behavior.

Use the public manager and entity facades to own setup, stepping, and teardown. Keep USD
units, initial transforms, body/joint definitions, and backend-specific settings explicit when
they affect the result. Validate the actual stepped state and sensor measurements.

Build with the CMake/Pixi commands in the [root README](/README.md) and select the
affected suites using [TESTING.md](/TESTING.md). Pure USD authoring helpers in [`scripts/prim_physics_setup.py`](scripts/prim_physics_setup.py) can run in an environment providing their declared USD dependencies.
