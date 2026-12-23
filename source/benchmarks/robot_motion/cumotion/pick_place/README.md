# Pick Place benchmark

Each frame updates the controller, advances physics by one step, and reads the robot state
for validation.

The benchmark reads state directly from the physics engine. Because the benchmark runs
without rendering, physics skips publishing body poses to the stage.

Do not compare results from before 2026-12-10 with later results. Earlier runs published poses
at every step but used the same result ID.

Since 2026-12-12 each frame also applies gravity-compensation efforts to the arm. With the current
Franka asset's softer drives, a run now reaches later phases instead of staying in `approach_pick`,
so do not compare results from before that date with later ones.

## Options

Defaults: CPU physics, 0.005 s timestep, 100 excluded warmup frames, and 1,000
measured frames.

Frame timing includes checks on the measured state, world synchronization, and commands to
cuMotion and the fingers. The measurement can end before the robot finishes both transfers.
Validation checks that physics advances and that the robot approaches its target or moves to
the next phase.

Use `--output PATH` to save the benchmark result as JSON. Use `--help` for all options.
