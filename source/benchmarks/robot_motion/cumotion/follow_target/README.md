# Follow Target benchmark

Each frame updates the controller, advances physics by one step, and reads the robot state
for validation.

The benchmark reads state directly from the physics engine. Because the benchmark runs
without rendering, physics skips publishing body poses to the stage.

Do not compare results from before 2026-12-10 with later results. Earlier runs published poses
at every step but used the same result ID.

## Options

Defaults: CPU physics, 0.005 s timestep, 100 excluded warmup frames, and 1,000
measured frames.

Use `--output PATH` to save the benchmark result as JSON. Use `--help` for all options.

Use `--obstacle` to place the target at (0.5, 0, 0.7) m facing down, beside a static 5 cm
obstacle cube at (0.4, 0, 0.65) m that cuMotion avoids.
