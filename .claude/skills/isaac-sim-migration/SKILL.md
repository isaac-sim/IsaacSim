---
name: isaac-sim-migration
description: "Audit and validate Isaac Sim release migrations: 5.1 to 6.0 and 6.x Kit extensions to 7.0 standalone libraries. Do NOT use for new-project setup or unrelated runtime bugs."
license: Apache-2.0
metadata:
  author: NVIDIA Isaac Sim Team <info@nvidia.com>
---

# Isaac Sim Migration

## Purpose

Move a project from one Isaac Sim release to another: inventory the affected
surfaces with the release audit tool, triage findings into owned work, and prove
each workflow still behaves correctly in the target release. This skill covers
Isaac Sim 5.1 -> 6.0 and 6.x -> 7.0; for projects that skip releases, see
"Migrating Across Releases" below.

## Prerequisites

- An Isaac Sim source checkout that provides `source/tools/isaac_sim_migration/`
  (`audit_isaac_sim_6_0.py`, `audit_isaac_sim_7_0.py`), or a copy of that
  directory placed in the project. The 7.0 audit imports the 6.0 scanner, so
  copy both files together. Installed packages and wheels do not bundle these tools.
- Python 3 on `PATH`. The audit tool uses only the standard library.
- `$WORKSPACE_DIR` pointing at the project being migrated.
- A built or installed target-release Isaac Sim for the runtime validation step.
  For 7.0 this is a Python environment with the `isaacsim-*` library wheels, the
  `isaacsim-cli` workspace, or the developer environment from
  `./build.sh libraries -r`.

## Limitations

- Covers Isaac Sim 5.1 -> 6.0 and 6.x -> 7.0; other hops need that release's own audit tool.
- Isaac Sim 7.0 libraries are an alpha. Many 6.x extensions (ROS 2, sensors,
  Replicator, robot policies, UI tools) have no 7.0 library yet; the 7.0 audit
  reports them as `Removed extension` so the team can decide to stay on 6.x.
- The audit is a static inventory helper, not a complete analyzer. It can miss
  project wrappers, generated files, binary USD layers, dynamic imports, custom
  OmniGraph nodes, extension settings, and behavior that appears only at runtime.
- A clean report is not proof that the project is migrated.

## Troubleshooting

| Error / symptom | Cause | Solution |
|---|---|---|
| Audit script not found or scanner import fails | Audit tools are incomplete | Check the source-directory prerequisite above |
| 7.0 audit flags `omni.isaac.*` names or 5.x APIs poorly | Project still targets 5.x names | Finish the 5.1 -> 6.0 hop with `audit_isaac_sim_6_0.py` first |
| Audit reports nothing but the app still breaks | Static scan cannot see dynamic imports, generated files, or binary USD layers | Fall back to runtime validation per workflow; do not treat a clean report as done |
| CI fails on `review` findings | `--fail-on` set too broadly for the project | Gate on `--fail-on required` and triage `review` findings manually |
| Imports resolve but behavior changed | Migration changed timing, authored USD schemas, graph data flow, or output metadata | Run the empirical smoke test for that workflow instead of relying on import success |
| Deprecated extension imports cleanly | Deprecation is logged as a warning, not an error | Treat the warning as a migration finding and move to the replacement extension |

## Instructions

### 1. Scope first

Before editing code, identify:

- Source and target Isaac Sim versions.
- Install type: source checkout, binary package, container, or pip packages.
- Customer-owned surfaces: app `.kit` files, extension dependencies, Python,
  USD/USDA stages, Action Graphs, ROS 2 workspaces, robot assets, sensor
  configs, benchmark scripts, CI jobs, and generated data pipelines.
- Runtime smoke tests that prove the workflow still behaves correctly.

For Isaac Sim 5.1 -> 6.0, start with the 6.0 migration guide and the project
audit tool in `source/tools/isaac_sim_migration/audit_isaac_sim_6_0.py`.
For Isaac Sim 6.x -> 7.0, use `audit_isaac_sim_7_0.py` and the
"Isaac Sim 6.x -> 7.0" section below.

### 2. Run the static audit

Run the audit tool from an Isaac Sim source checkout:

```bash
python source/tools/isaac_sim_migration/audit_isaac_sim_6_0.py "$WORKSPACE_DIR" --max-results 0
```

For automation, use JSON output. The default exit code is success so teams can
collect migration inventory without breaking CI:

```bash
python source/tools/isaac_sim_migration/audit_isaac_sim_6_0.py "$WORKSPACE_DIR" --json --max-results 0
```

For a 6.x -> 7.0 hop, run the 7.0 audit with the same flags:

```bash
python source/tools/isaac_sim_migration/audit_isaac_sim_7_0.py "$WORKSPACE_DIR" --max-results 0
```

The 7.0 audit also scans shell, batch and PowerShell scripts, Dockerfiles, CMake/`.txt` build
files, and C/C++ sources, so Kit launchers (`python.sh`, `ISAAC_SIM_DIR`) and
`#include <carb/...>` are caught. Hits in Markdown or reST are reported as `review`, never
`required`, so `--fail-on required` gates only on code and config. The audit is a text match for
user projects; run it on the project, not on the Isaac Sim library tree.

Gate only when the project explicitly wants unresolved findings to fail CI:

```bash
python source/tools/isaac_sim_migration/audit_isaac_sim_6_0.py "$WORKSPACE_DIR" --fail-on required
```

Do not gate on `review` findings without project-specific triage rules.

### 3. Triage findings

Treat each finding as an owner assignment:

- `required`: likely breaking or removed behavior; assign a workflow owner and
  validate before closing.
- `review`: migration inventory; inspect manually and validate if the code path
  is active in the project.

Do not clear a finding because imports resolve. Isaac Sim migrations often
change timing, authored USD schemas, graph data flow, package layout, and output
metadata without producing immediate import errors. A deprecated extension may
also import successfully while logging a deprecation warning; treat those
warnings as migration findings and move the workflow to the replacement
extension.

### 4. Validate at runtime

For each affected workflow, run an empirical smoke test in the target Isaac Sim
release:

- Extension/app: start with the migrated dependency set and open one stage.
- Simulation: reset, step, and verify expected prim/articulation state.
- Sensors: create or load the sensor, step frames, and inspect cadence and
  output fields.
- Action Graphs: open the USD, let deprecation-manager graph migration run,
  save a migrated layer, then reopen it.
- ROS 2: launch, publish/subscribe one message path, and verify frame IDs,
  message fields, QoS-sensitive behavior, and package names.
- Robot assets: verify catalog path, validation status, articulation load,
  mimic joints, and importer/exporter round trip where relevant.
- Benchmarks: run one warmup and one measured phase; compare KPI names and
  recorder output shape against the old baseline.

Record evidence: target Isaac Sim version, command, app experience, input asset
or workspace, expected source-release behavior, observed target-release behavior, pass/fail result,
and owner for remaining gaps.

## Examples

Inventory a 6.x Kit project before a 7.0 port, gating only on Kit-only usage:

```bash
python source/tools/isaac_sim_migration/audit_isaac_sim_7_0.py "$WORKSPACE_DIR" \
  --json --max-results 0 > migration-audit-7_0.json
python source/tools/isaac_sim_migration/audit_isaac_sim_7_0.py "$WORKSPACE_DIR" --fail-on required
```

Validate one triaged ROS 2 finding in the 6.0 target release before closing it:

```bash
"$ISAAC_SIM_DIR/python.sh" -c "import isaacsim; print(isaacsim.__file__)"
# then launch the project's ROS 2 graph and verify one publish/subscribe path,
# frame IDs, and package names against the 5.x baseline
```

## Isaac Sim 6.x -> 7.0

Isaac Sim 7.0 replaces Kit applications and extensions with standalone
libraries under `source/libraries` that install as `isaacsim-*` wheels and
native SDKs. Kit-based integrations are not source-compatible with 7.0. Inspect the target
module's `docs/index.rst`, public APIs, and tests before choosing its replacement. Do not move
a workflow to 7.0 when the capability it needs has no library yet.

| 6.x surface | 7.0 replacement | Audit category |
|---|---|---|
| `from isaacsim import SimulationApp`, `isaacsim.simulation_app` | No Kit app. Orchestrate with `isaacsim.context.local`, `isaacsim.simulation`, and `isaacsim.physics.manager`; apps live in `source/applications` on `isaacsim.application` | `SimulationApp` (required) |
| `isaacsim.core.simulation_manager.SimulationManager` | `isaacsim.physics.manager` for physics lifecycle, `isaacsim.context.local` for stage-backed simulation | `Simulation manager` (required) |
| `omni.kit.*`, `omni.ext`, `omni.timeline`, `omni.ui`, `omni.graph`, `omni.replicator`, `omni.physx` | No Kit runtime. Use `isaacsim.*` library APIs, e.g. `isaacsim.physics_engines.physx` for PhysX | `Kit runtime` (required) |
| `omni.usd` stage context | `pxr`, `isaacsim.usd.openusd`, `isaacsim.usd.ovstage` | `Kit USD context` (required) |
| `carb` logging and settings | `isaacsim.common.logging`; pass configuration explicitly | `Carbonite` (required) |
| `.kit` app files, `extension.toml` dependencies | Python projects that depend on `isaacsim-*` wheels | `Kit app file`, `Kit extension manifest` (required) |
| `python.sh`, `isaac-sim.sh`, `$ISAAC_SIM_DIR` | Any Python environment with the wheels, `isaacsim-cli`, or the `./build.sh libraries` developer environment | `Kit launcher` (review) |
| `isaacsim.benchmark.services` | `isaacsim.performance.benchmarking` (`ovperf-collector`) | `Benchmark services` (required) |
| `isaacsim.asset.importer.{urdf,mjcf,heightmap,utils}`, `isaacsim.asset.exporter.urdf`, `isaacsim.asset.transformer` | Same import path, shipped as library wheels | `Library module` (review) |
| `isaacsim.robot_motion.{cumotion,controllers,schema}`, `isaacsim.robot_setup.virtual_gantry_schema` | Same import path, shipped as library wheels | `Library module` (review) |
| Removed Kit `isaacsim.robot_motion.motion_generation` exports (RmpFlow, Lula kinematics, articulation wrappers, path planners, trajectory generators, configuration loaders) and old direct submodules | Port RmpFlow to `isaacsim.robot_motion.cumotion.RmpFlowController`; review standalone cuMotion support before porting other APIs | `Kit motion generation` (required) |
| Kit `isaacsim.robot_motion.motion_generation.examples.{kinematics,rrt,rmp_flow,trajectory_generator}`, including `UIBuilder` imports | These Kit UI packages are removed; port the application using standalone libraries and examples | `Kit motion generation` (required) |
| Standalone `isaacsim.robot_motion.motion_generation` exports, such as `RobotState` and `WorldBinding` | `isaacsim-robot-motion` wheel; review the standalone API contract | `Library module` (review) |
| Standalone `isaacsim.robot_motion.experimental.motion_generation`, including parent-package imports and the removed `isaacsim.robot_motion.experimental` shim namespace | `isaacsim.robot_motion.motion_generation`; pass contexts explicitly and use `xyzw` quaternions | `Experimental motion generation` (required) |
| `isaacsim.storage.native` | `isaacsim-storage` wheel provides `get_asset_root_path()` for environment-based asset-root configuration; review its narrower API before porting Kit code | `Library module` (review) |
| `isaacsim.storage.retrieve` | New in 7.0, with no 6.x extension; the `isaacsim-storage[retrieve]` extra installs SimReady for `fetch()` on Linux x86-64 and Windows x64 | No finding |
| `isaacsim.robot.schema` extension | `isaacsim-robot-schema` wheel, import `usd.schema.isaac` | `Robot schema` (review) |
| RenderProducts in USD assets | A sensor participant serves a product only when `isaac:sensor:provider` names one of its providers; it no longer picks one by the camera's schema. Author the token with `provider=` or `get_render_products().set_publication(provider=)` | `Sensor provider token` (review) |
| `sensorPeriod` and `enabled` authored on `IsaacContactSensor`, `IsaacImuSensor`, `IsaacJointStateSensor` or `IsaacRaycastSensor` prims | Nothing reads them. Author `omni:sensor:frameRate` with `frame_rate=` or `set_frame_rates()`, and `isaac:sensor:enabled` with `get_render_products().set_publication(enabled=)`, in `isaacsim.client.prims.sensors.physics` | `Removed sensor period`, `Removed sensor enabled` (review) |
| `isaacsim.core.experimental.{objects,prims,utils}` | Compatibility imports in `isaacsim-deprecated` while APIs migrate | `Compatibility import` (review) |
| `*.ui` extensions | Removed; use `isaacsim.viewports.*` for debug and authoring views | `Kit UI extension` (required) |
| `isaacsim.ros2.*`, `isaacsim.sensors.*`, `isaacsim.replicator.*`, `isaacsim.storage.*` other than `isaacsim.storage.native` and `isaacsim.storage.retrieve`, `isaacsim.core.{api,prims,utils,nodes,cloner,...}`, `isaacsim.robot.{policy,manipulators,wheeled_robots,...}`, `isaacsim.gui.*`, `isaacsim.code_editor.*`, `isaacsim.examples.*` | No 7.0 library yet; stay on 6.x for these workflows | `Removed extension` (required) |

The shared motion-generation namespace does not preserve the Kit API. The audit checks
known removed Kit exports and submodules, including multiline imports, aliases, and parent-package
imports. Public standalone `Trajectory` and `WorldInterface` imports remain advisory; the old
`motion_generation.trajectory` and `motion_generation.world_interface` submodules are removed.
Wildcard imports and API accesses through project aliases still require manual review.

For `Library module` findings, read the module docs and tests under
`source/libraries/isaacsim/<distribution>/<module>/` before promising parity;
the library API can differ from the Kit extension that used the same name.

Validate 7.0 workflows at runtime without Kit:

- Install the wheels into a clean environment and import every migrated module.
- Run the matching consumer example under `source/examples` or the project's
  own entry point, and compare stage contents, physics state, and outputs
  against the 6.x baseline.
- For benchmarks, compare KPI names and recorder output from
  `isaacsim.performance.benchmarking` against the 6.x `isaacsim.benchmark.services` baseline.

## Deprecation Warnings

Use deprecation warnings as a signal, not as the only migration mechanism.
In Isaac Sim 6.x, `isaacsim.core.deprecation_manager` migrates deprecated settings and
saved OmniGraph node namespaces, and logs what it changes. It is not a general
system that guarantees every deprecated Python symbol warns on import or use.

## Migrating Across Releases

Each release migration has its own audit tool and guides. When a project skips
releases, run each release-to-release migration in order (for example
5.1 -> 6.0, then 6.x -> 7.0), using that release's audit tool and guides, and
validate the project at each hop before starting the next one.
