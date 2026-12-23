# evoBOT Physics benchmark

Measure a grid of Fraunhofer evoBOT robots turning in place in the Simple Warehouse using
standalone OvPhysX. Setup sets the left wheel to 5 rad/s and the right wheel to -5 rad/s.
The benchmark does not balance the robots, so they can tip over while their wheels turn.
One measured frame completes one physics step and reads the robot state. Validation checks
completed steps, finite robot state, and wheels that turn in their commanded directions.

The benchmark reads state directly from the physics engine. Because the benchmark runs
without rendering, physics skips publishing body poses to the stage.

Do not compare results from before 2026-12-10 with later results. Earlier runs published poses
at every step but used the same result ID.

## Prerequisites

Assets load from the root returned by `get_asset_root_path()` in `isaacsim.storage.native`.
Internet access or a local asset mirror is required. To use a mirror, set `ISAACSIM_ASSET_ROOT`
to a root that contains the `Isaac` directory.

## Options

Defaults: one robot, GPU physics, 0.005 s timestep, 100 excluded warmup frames, and 1,000
measured frames. CPU physics with the default TGS solver produces non-finite robot state for
this asset. Use `--num-robots N`, `--physics-device cpu|gpu` and `--output PATH`.
`--num-frames` is an alias for `--measured-frames`. Use `--help` for all options.
