---
name: isaac-sim-orchestrator
description: "Use when integrating approved multi-skill Isaac Sim 7.x library workflows and examples. Route arm-motion demos to motion-generation; scope gaps with isaac-sim-workflow."
license: Apache-2.0
metadata:
  author: Renato Gasoto <info@nvidia.com>
---

# Isaac Sim Orchestrator

## Purpose

Turn an established goal or contract into a validated library change, example, or application built on the
standalone 7.x libraries, by mapping capabilities to specialist skills and executing them in order. A request such
as "the pick-and-place demo is scoped; build it and show me it working" enters the four phases below directly. Use
`isaac-sim-workflow` first only when the deliverable or acceptance criteria still need scoping.

## Specialist ownership

A focused arm-motion demo (target following, trajectories, pick-and-place) belongs to `motion-generation`. If this
orchestrator is loaded first, hand off before implementation and keep that skill primary; orchestration supports
composition and delivery only.

When a native skill invocation tool is available, invoke the specialist with it; reading its files with shell
commands is not a substitute. When the runtime only supports file-based loading, use that and say so.

## Prerequisites

- A configured source build (`./build.sh libraries -r`) or installed wheels/SDKs from `isaacsim-cli`.
  See the [repository quick start](/README.md).
- Python 3.12; Linux examples need glibc 2.39 or newer.
- A GPU only when the deliverable renders, presents a viewport, or uses a GPU engine/solver. CPU library work does
  not need one; examples declare it with `system = ["gpu"]` in `isaacsim.toml`.

## Where code goes

| Deliverable | Location | Run / test |
|---|---|---|
| Reusable API | `source/libraries/isaacsim/<distribution>/<module>` | `./build.sh libraries -r --test-only --test-regex '<module>'` |
| Consumer example | `source/examples/libraries/` or `source/examples/series/<name>/` with `isaacsim.toml` | `isaacsim-cli run --source-root . <example.id>` |
| Benchmark | `source/benchmarks/<category>/` | `profile-isaac-sim` |
| Application | `source/applications/apps/<app>` (see `sim_viewer`) | app README |

Examples use public APIs only: no private `impl` imports and no library source paths on `sys.path`.
Start with [source examples](/source/examples/README.md).
Use the manifest reference in the [example development guide](/docs/isaacsim_libraries/development/examples.rst)
for `isaacsim.toml` fields and constraints.
Inspect a nearby `isaacsim.toml` for an example of the same workflow.

## Task decomposition

Identify capabilities first, verify each alone, then combine. For an approved implementation request, carry the
phases through execution and observed results; a plan or `WORKLOG.md` alone is not delivery. For a bounded
source-audit request, perform foundation verification and report its evidence without starting the simulation.

### Phase 1 — Verify foundations

**1a. Feature/skill mapping** (before any code):
- If acceptance criteria are missing, load `isaac-sim-workflow`, then return. If the request already fixes subject,
  behavior, constraints, and output, use it directly.
- Confirm each capability exists in a public library API. Check module docs and tests under
  `source/libraries/isaacsim/*/` and the closest example in `source/examples/` before promising parity with 6.x.
- Map each capability to a skill (table below). If none exists, build the procedure inline, flag it as
  `HIGH PRIORITY` for `skill-distillation`, and tell the user up front.
- Record the feature -> skill mapping in the task `WORKLOG.md`.

**1b. Foundation verification** — check each capability alone (asset loads, physics steps, controller converges,
viewport presents) before moving on.

### Phase 2 — Incremental integration

Combine verified foundations one at a time and re-run the checks after each addition, so every failure has
exactly one new variable.

For new or modified Python/C++ library operations, follow
[`profile-isaac-sim`](../profile-isaac-sim/SKILL.md) to add optional profiling regions at meaningful work boundaries.
Use explicit modes and cached subsystem categories; leave collector lifecycle to the application or benchmark.
Avoid per-element annotations and duplicate scopes around Python-to-native forwarding calls. Include the
operation names, categories, covered boundaries, and deliberate omissions in the delivery summary.

### Phase 3 — Polish and deliver

- Validate task success, not only process exit: assert numeric outcomes (poses, joint states, error norms) or
  inspect captured frames.
- Add a `[[test]]` entry to the example manifest so the result stays checked.
- Wait for launched checks to finish and inspect their output before reporting success or teardown.
- Run `isaac-sim-validator` and hand off the command, inputs, observed result, and any unmet criteria.

### Phase 4 — Distill (mandatory)

List iterations, failures, workarounds, and user corrections. Follow `skill-distillation` to decide whether a
lesson warrants a skill change; propose edits unless the user authorized them. Record "no reusable lesson" when
that is the outcome.

## Physical AI pipeline

```
1. Asset import ──▶ 2. Physics setup ──▶ 3. Control / sensing ──▶ 4. Validate and ship
```

| Stage | Skills | Handoff contract |
|---|---|---|
| 1. Asset import | `urdf-mjcf-to-usd-conversion`, `usd-pipeline`, `usd-composition-architecture`, `isaac-sim-assets` | USD on disk or a resolvable asset-root URL; prim paths known |
| 2. Physics setup | `physics-simulation`, `usd-articulation` | The `make_physics` participant attaches and steps; the robot holds pose under gravity for 200 steps with finite state |
| 3. Control / sensing | `motion-generation`, `manipulation-ik`, `spatial-reasoning` | Controller tracks its target; sensor readings (IMU, joint state) are non-empty and in range |
| 4. Validate and ship | `isaac-sim-validator`, `profile-isaac-sim`, `validation-diff-gifs` | Example test passes; benchmarks or captured frames meet the stated criteria |

The canonical lifecycle is in [`references/api-cheatsheet.md`](references/api-cheatsheet.md): create a
`LocalContext`, author through `isaacsim.client`, `finalize()`, attach physics and a `PythonParticipant` to a
simulation, step it with `FrameClock` intervals until the participant is done, then close everything through an
`ExitStack`.

## Routed skills

| Skill | Use for |
|---|---|
| `isaac-sim-workflow` | Scoping when the deliverable or acceptance criteria are unclear |
| `motion-generation` | Primary owner for arm and mobile-base controllers, cuMotion, pick-and-place |
| `manipulation-ik` | IK solver selection and validation |
| `urdf-mjcf-to-usd-conversion` | `isaacsim.asset.importer.{urdf,mjcf}` and asset transformer profiles |
| `usd-pipeline` | Inspect, measure, compose, and place USD assets |
| `usd-composition-architecture` | Layered root + physics + appearance assets |
| `usd-articulation` | Joint hierarchies and robot schema data |
| `physics-simulation` | Physics manager, entities, registrations, `physx` / `newton` engines |
| `spatial-reasoning` | Transforms, bounding boxes, layouts |
| `isaac-sim-assets` | Locating Isaac Sim assets (`ISAACSIM_ASSET_ROOT`, local packs) |
| `isaac-sim-migration` | Release migrations, including 6.x Kit extensions to the 7.0 libraries |
| `isaac-sim-ros-workspaces` | Building the external IsaacSim-ros_workspaces repo |
| `profile-isaac-sim` | Python/C++ library instrumentation, benchmarks, NVTX tracing with Nsight Systems |
| `isaac-sim-troubleshooting` | Import, native loading, dependency, and runtime failures |
| `isaac-sim-validator` | Final QA gate before delivery |

## Sub-agent rules

- Each phase can run as a sub-agent with its own `WORKLOG.md`; it survives timeouts for the next pickup.
- Checkpoint progress in `WORKLOG.md`; commit only when the user asks.
- Write large scripts incrementally to files; do not emit 200+ lines in one turn.

## Troubleshooting

| Symptom | Action |
|---|---|
| `ImportError` / missing native library | Rebuild or reinstall the distribution; route to `isaac-sim-troubleshooting` |
| `switch_physics_engine(...)` returns `False` | Import the engine module (`import isaacsim.physics_engines.physx`) and declare its distribution in `isaacsim.toml` |
| Physics initialization fails | Call `context.finalize()` before `make_simulation(context.stage_id)` and attaching `make_physics(config)`; confirm a `PhysicsScene` exists |
| Remote asset does not load | `https://` / `omniverse://` references resolve only at OVStage runtime, not in plain OpenUSD; see `isaac-sim-assets` |
| Robot explodes or drifts | Check articulation root path, drive gains, and time step via `physics-simulation` |
| Black or empty viewport | Confirm a light exists and the renderer (`lite.gl` / `full.rtx`) is available on a GPU host |
| Example skipped in tests | Host has no GPU and the manifest declares `gpu`; run on a GPU host |

## Limitations

- The 7.x libraries are pre-release; confirm behavior in module tests before promising parity with 6.x Kit features.
- Kit-only capabilities without a 7.x library (remote python_server control, ROS 2 bridge, Replicator SDG) are out of scope.

## Operating rules

- Never delete work folders; reuse and branch.
- Always save authored USD to disk; never assume it lives only in memory.
- Release resources through an `ExitStack`: register each close as soon as the object exists
  (`cleanup.callback(context.close)` after `context.create()`, `cleanup.enter_context(simulation)` right after
  `make_simulation(...)`).
- Every long-running process must be killable (Ctrl+C or a pidfile).
- No bare `~/` or machine-specific absolute paths in produced scripts; use arguments or environment variables.
- Do not use Kit-era APIs (`SimulationApp`, `omni.*`) in 7.x code, and do not start
  new code on the compatibility imports in `source/libraries/isaacsim_deprecated`; route ports through
  `isaac-sim-migration`.
- Resolve asset roots with `isaacsim.storage.native.get_asset_root_path()` from `isaacsim-storage`;
  Kit asset settings and other former storage helpers are not available.
- Run `skill-distillation` at task end; propose skill edits and apply them only after the user confirms.
