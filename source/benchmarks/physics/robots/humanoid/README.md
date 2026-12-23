# Humanoid Physics benchmark

Measure a grid of Unitree H1 humanoids in the Simple Warehouse using standalone OvPhysX. One
measured frame sets the left elbow position target, completes one physics step, and reads the
robot state. The elbow drive uses stiffness and damping of 1 and switches between -71°
and 149° every 100 steps. The humanoids are not balanced and fall. Validation checks completed
steps, finite robot state, and that physics holds the last elbow target.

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
