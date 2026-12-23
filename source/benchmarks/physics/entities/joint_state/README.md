# Articulation State Reads benchmark

The SimpleArticulation robot has a revolute joint driven at 0.5 rad/s and a prismatic joint
driven at 0.5 m/s. After each physics step, the host reads joint positions, velocities, and
projected joint forces. The slider eventually reaches its limit.

The benchmark reads state directly from the physics engine. Because the benchmark runs
without rendering, physics skips publishing body poses to the stage.

Do not compare results from before 2026-12-10 with later results. Earlier runs published poses
at every step but used the same result ID.

## Options

The defaults are CPU physics, a 0.005 s timestep, 100 excluded warmup frames, and 1,000 measured
frames. For GPU dynamics, use `--physics-device gpu`.

Use `--output PATH` to save the benchmark result as JSON. Use `--help` for all options.
