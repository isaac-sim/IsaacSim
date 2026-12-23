# O3dyn Physics benchmark

Measure a grid of Fraunhofer O3dyn robots as they rotate in the Simple Warehouse with standalone
OvPhysX. By default, one measured frame completes a synchronous physics step and transform publication. Frame
timing excludes asset loading, articulation creation, and wheel velocity target setup.

With the default manager driver, before articulation tensor access, two initialization steps run at the requested timestep.
Setup then restores the grid positions, retains the initialized root orientations and joint
positions, and clears root velocities, joint velocities, and joint efforts. Position targets
match the initialized joints. Wheel velocity targets remain zero during warmup. The rotation
commands start immediately before the first measured step, outside its timer. Validation checks
completed steps, finite state, and motion in the commanded direction on every robot.

After asset references load, setup applies grid placement. This lets OVStage update the composed
transform hierarchy before physics starts. After the initialization steps, setup makes sure that the physics
roots match the requested grid within 2 cm.

## Prerequisites

The robot and warehouse use `get_asset_root_path()`, including its `ISAACSIM_ASSET_ROOT` override.
Internet access or a local asset mirror is necessary. `--asset-root` overrides that shared selection;
the result records the selected root and scene. `--scene` overrides only the environment USD path
or URL, leaving the robot asset root unchanged. Select the same asset snapshot in both runtimes for comparisons.
To use GPU physics, you must have a supported NVIDIA GPU.

## Execution path

`--driver manager` (default) uses `PhysicsManager`. `--driver participant` steps a simulation with
`make_physics()`. Both accept `--no-publish-transforms` to omit transform publication.
`--driver ovphysx` steps the native SDK directly and disables publication; requesting publication
in that mode is an error. All modes share scene preparation, grid placement, and command values.
The participant initializes at time zero, and direct OvPhysX uses native warmup before reset;
the manager retains its two initialization steps. Each result records the driver and publication choice.
See {ref}`Run a benchmark <isaacsim-libraries-benchmarking-run>` for commands and comparison limits.

## Options

Defaults: one robot, at most ten robots per row, CPU physics, a 0.005 s timestep, 100 excluded warmup
frames, and 1,000 measured frames. Selecting GPU physics keeps the same default timestep;
`--time-step` overrides it for either device.

- `--num-robots N` and `--max-in-line N` control the three-meter robot grid.
- `--physics-device cpu|gpu` selects dynamics. GPU aggregate-pair capacity scales
  with robot count without reducing the warehouse's existing capacity.
- `--time-step SECONDS`, `--warmup-frames N`, and `--measured-frames N` control sampling.
  `--num-frames` is an alias for `--measured-frames`.
- `--output PATH` saves the benchmark JSON, including timing samples, simulation
  throughput, configuration, and validation status. Invalid runs exit with an error.
- `--benchmark-id ID` overrides the result identity for CI variants. The default
  is `benchmarks.physics.robots.o3dyn`.
- `--setup-diagnostics` logs elapsed setup milestones and robot stage contents
  before physics initialization. It does not add logging to measured steps.

## Tests

The `smoke` test first makes sure that an environment override reaches the workload and recorded
configuration. It also checks unresolved-reference rejection and the command boundary with zero
and two warmup frames. It then runs two robots in separate rows with CPU physics. It examines
validation, retained sample count, and simulated time per frame. It does not assert throughput thresholds that depend on the
machine.

The benchmark runs without rendering or visualization. Result JSON records timings and
configuration, not a replay of robot motion.

## Migration notes

This example ports the legacy `benchmark_robots_o3dyn.py` workload to the Isaac Sim 7.x standalone
libraries. It keeps the warehouse, grid positions, named wheel commands, and GPU aggregate-pair
headroom. It uses `PhysicsManager`, batched `isaacsim.client.prims.physics.Articulation` access,
`isaacsim.context.usd` and `isaacsim.context.physics` contexts, and
`isaacsim.performance.benchmarking` without Kit or rendering.

Explicit CPU or GPU dynamics replace the legacy NumPy/Torch/Warp tensor-backend selector. Kit
viewport, multi-GPU renderer, GPU-frametime recorder, and legacy metrics-backend switches do not
apply. Results use the standalone JSON schema.

For a 6.3 comparison, select the same asset root in both runtimes. Use
1/60 s steps, 20 warmup updates, and 600 measured steps.
The robot and warehouse both use the selected root. Use GPU dynamics for the 6.3 Torch or Warp
case, or CPU dynamics for the 6.3 NumPy case. Match robot count, grid width, timestep, 20 physics
warmup updates, and measured-frame count. The 15 readiness updates in 6.3 run with physics paused;
they are separate from its physics warmup. Confirm the 6.3 loading audit reports one physics step
per app update before comparing it with one standalone step per frame.

The two initialization steps, state reset, and command boundary follow the 6.3 benchmark's
startup sequence. Their execution uses different engine integrations. Matching configuration
does not prove equal collision shapes, mass properties, or trajectories; check those at runtime.
Kit measures app updates, which can include rendering and event processing. Standalone measures
a fetched physics step and transform publication. Those frame times have different scopes even
when the physical workload matches.
