# UR10 Physics benchmark

Measure a grid of Universal Robots UR10 arms following sinusoidal joint trajectories using
standalone OvPhysX. One measured frame sets position and velocity targets on all six joints of
every arm, completes one physics step, and reads the robot state. Validation checks
completed steps, finite joint state, tracking within 0.1 rad of the last command, and motion of
every joint. The scene has no floor, so the prescribed joint trajectories do not collide with it.

The benchmark reads state directly from the physics engine. Because the benchmark runs
without rendering, physics skips publishing body poses to the stage.

Do not compare results from before 2026-12-10 with later results. Earlier runs published poses
at every step but used the same result ID.

## Prerequisites

Assets load from the root returned by `get_asset_root_path()` in `isaacsim.storage.native`.
Internet access or a local asset mirror is required. To use a mirror, set `ISAACSIM_ASSET_ROOT`
to a root that contains the `Isaac` directory.

## Options

Defaults: one robot, CPU physics, 0.005 s timestep, 100 excluded warmup frames, and 1,000
measured frames. Use `--num-robots N`, `--physics-device cpu|gpu` and
`--output PATH`. `--num-frames` is an alias for `--measured-frames`. Use `--help` for all options.
