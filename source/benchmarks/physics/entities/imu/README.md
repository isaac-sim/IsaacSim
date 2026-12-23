# Rigid Body State Reads benchmark

A spinning cube falls onto a ground plane. After each physics step, the host reads the cube's
position, orientation, linear velocity, and angular velocity. This measures the public rigid-body
API calls that an IMU uses. It excludes the tutorial's filters and sensor-frame calculations.

The benchmark reads state directly from the physics engine. Because the benchmark runs
without rendering, physics skips publishing body poses to the stage.

Do not compare results from before 2026-12-10 with later results. Earlier runs published poses
at every step but used the same result ID.

## Options

The defaults are CPU physics, a 0.005 s timestep, 100 excluded warmup frames, and 1,000 measured
frames. For GPU dynamics, use `--physics-device gpu`.

Use `--output PATH` to save the benchmark result as JSON. Use `--help` for all options.
