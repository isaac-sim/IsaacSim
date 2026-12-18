---
name: isaac-sim-robot-navigation
description: "Live robot navigation and RL policy deployment in Isaac Sim. Use for runtime control or deploying exported robot policies with RobotPolicyRunner, env.yaml, and IO descriptors."
license: Apache-2.0
metadata:
  author: Renato Gasoto <info@nvidia.com>
---

# Isaac Sim Robot Navigation — Runtime

## Purpose

Drive mobile robots at runtime with RL policies, trajectory followers, and physics/baked/per-frame stage strategies while avoiding common Kit 110 pitfalls.

## Prerequisites

- Built Isaac Sim (`$ISAAC_SIM_DIR` or `_build/linux-x86_64/release`).
- NVIDIA GPU with a current driver (`nvidia-smi`).
- Shell env contract from `isaac-sim-orchestrator`: `$ISAAC_SIM_DIR`, `$ISAAC_LAB_DIR`, `$WORKSPACE_DIR`.

## Limitations

- Targets Isaac Sim 6 / Kit 110 unless a section states otherwise.
- Does not replace official NVIDIA documentation for unsupported edge cases.

## Troubleshooting

| Error / symptom | Cause | Solution |
|---|---|---|
| Extension or import not found | Wrong `$ISAAC_SIM_DIR` or stale build | Point env vars at `_build/linux-x86_64/release` or rebuild |
| Black or empty frames | Missing lights or non-RTX render mode | Add dome/key light; confirm RTX / PathTracing settings |
| Hang on stage load or first render | MDL compile or oversized stage | Follow isolation steps in `isaac-sim-troubleshooting` |

Runtime navigation specialization. Driving a robot through a USD scene live, in your own Isaac Sim script.

## Read These Skills First

For policy export or deployment, start with [Robot policy deployment](references/policy-deployment.md).
It covers artifact discovery, direct `env.yaml` reuse, launch commands, validation, failure checks, and teardown.
For a composed SIL handoff, name `isaac-sim-robot-navigation` as policy implementation owner and
`isaac-sim-orchestrator` as integration owner; record the measured policy gate before handing off capture.
Use the linked Unitree H2 sample when a concrete robot example is needed.
The navigation and rendering prerequisites below apply when also planning paths or capturing renders.
For large scenes, use the [stage strategy and VRAM checks](#choose-a-stage-strategy).

- **navigation-primitives** — occupancy maps, A* planning, differential/holonomic kinematics, robot footprints (Spot Z=0.69, etc.), look-at chase camera math, common gotchas. This skill *assumes* you know that substrate.
- **isaac-sim-rendering** — RT2, persistent session, ACES, frame validation
- **isaac-sim-troubleshooting** — Kit 110 hang/freeze reference

## When To Use This Skill (vs siblings)

| Goal | Use |
|---|---|
| Drive a robot through a scene in real time, see it move | **this skill** |
| Export and deploy a robot RL policy in Isaac Sim | **this skill**, [policy deployment workflow](references/policy-deployment.md) |
| Record trajectories then re-render with sensors for SDG | `mobility-gen` |
| Publish/subscribe Nav2 topics to ROS 2 | `isaac-sim-ros2-bridge` |

## Runtime APIs

| Capability | API |
|---|---|
| RL policy execution | `isaacsim.robot.policy.examples.RobotPolicyRunner` with a shipped `get_*_spec` or a custom `PolicySpec` |
| Robot articulation | `isaacsim.core.experimental.prims.Articulation` |
| Physics lifecycle | `isaacsim.core.simulation_manager.SimulationManager` |

The policy extension in Isaac Sim 6.3 uses `RobotPolicyRunner`. The old `PolicyController` import
resolves to a migration shim that raises an error when constructed. For Carter, obtain a compatible
exported actor, matching `env.yaml`, and `IO_descriptors.yaml` before claiming live RL deployment.
Build a custom spec against those artifacts. Carter differential-drive waypoint control can test
the route but does not exercise policy inference.

For shared primitives (omap, A*, kinematics, look-at), see `navigation-primitives`.

## Choose a Stage Strategy

| Strategy | How it moves the robot | When to use |
|---|---|---|
| A. Live physics | The policy reads simulated state and applies actions on physics ticks. | Use for live RL and any run that needs physical contacts or feedback. |
| B. Baked time samples | USD stores precomputed poses as transform time samples and the timeline plays them back. | Use for saved animation when the trajectory is already known. Baking a long run can add memory pressure, especially on a large RT2 stage. |
| C. Per-frame transforms | The loop applies the next pose at each frame without storing a full animation on the stage. | Use for kinematic replay or visualization when baking is too costly. |

For a live Carter policy in a heavy scene, choose **live physics**. Keep the actual robot
articulation, ground and other contact surfaces, obstacles along the route, and task objects
active with their required joint, rigid-body, and collision APIs.

1. Record GPU memory before launch and after stage load. Start with the policy and physics
   alone if the policy does not consume rendered observations. Keep any sensors and render
   products required by the exported observations.
2. Bring up the runner using the exported physics timing and action decimation. Start the
   timeline before initialization and step the runner once per physics tick.
3. If GPU memory is tight, reduce optional viewport and capture resolution, disable unused
   render products or graphs, and unload unrelated USD payloads only after checking that
   they contain no required observations, colliders, or task objects. Test changes one at a
   time in a disposable session layer when changing the stage.
4. Re-run the route with the required sensors and report peak VRAM, policy inference or
   command-tracking evidence, and any Vulkan or CUDA allocation errors.

## Physics Simulation on Kit 110 (CRITICAL)

### Timeline MUST be playing for Physics simulation
```python
import isaacsim.core.experimental.utils.app as app_utils
app_utils.play(commit=True)  # WITHOUT THIS, PHYSICS NEVER STEPS
```

### Strip non-robot physics for disposable visualization

This legacy recipe is excluded from policy deployment, including locomotion and manipulation. It removes
all physics outside a hardcoded `/World/Robot` prefix, including ground, task objects, and robots rooted
elsewhere (such as `/World/H2`). Use it only on a disposable visualization scene where every affected prim
has been confirmed unnecessary for physics. A large prim count alone does not justify removing physics.

```python
from pxr import Usd, UsdPhysics

for p in Usd.PrimRange(stage.GetPseudoRoot()):
    if str(p.GetPath()).startswith("/World/Robot"):
        continue
    if p.HasAPI(UsdPhysics.RigidBodyAPI):
        p.RemoveAPI(UsdPhysics.RigidBodyAPI)
    if p.HasAPI(UsdPhysics.CollisionAPI):
        p.RemoveAPI(UsdPhysics.CollisionAPI)
```
## Kit 110 Exec Model (CRITICAL — 2026-03-15)

- **Synchronous code executes immediately** in `--exec` scripts. No async needed for scene setup.
- **`asyncio.ensure_future()` needs explicit event loop subscription**:
  ```python
  omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(lambda e: None)
  asyncio.ensure_future(main())
  ```
- **`capture_viewport_to_file()` returns `MultiAOVFileCapture`** — use `.wait_for_result(completion_frames=8)`, NOT `.wait()`.
- Pattern: sync scene build → async render scheduling → event loop keeps it alive
- Scene load + 100 asset placement + 3-camera render in ~40s total

## Camera Chase Cam

The look-at math and standard camera offsets (chase/overhead/POV) live in `navigation-primitives`. Runtime considerations on top of that:

- **Camera collision avoidance** (TODO): chase camera clips into rack geometry when robot enters narrow aisles. Need raycast from chase eye → robot; if occluded, raise camera or shift laterally. Not yet implemented.

## Failure Modes & Recovery

**FAILURE:** `VkResult: ERROR_OUT_OF_DEVICE_MEMORY` during navigation render
- SYMPTOMS: Vulkan crash partway through capture loop on heavy stage
- POSSIBLE CAUSE: Baked time samples and RT2 on a large stage
- FIX: For replay, apply per-frame transforms. For live policy control, keep physics active and follow the VRAM checks in [Choose a Stage Strategy](#choose-a-stage-strategy).

**FAILURE:** Robot floats above ground or falls through floor
- CAUSE: Wrong Z offset
- FIX: See `navigation-primitives` Robot Footprint table

**FAILURE:** Physics never steps after kill+relaunch
- CAUSE: Kill+relaunch bug, dirty GPU state
- FIX: Wait 30+ seconds, verify zero Kit processes, or reboot

**FAILURE:** A* path looks fine on omap but robot clips a rack at render
- CAUSE: Skipped step 5/6 of the validation pipeline (see `navigation-primitives`)
- FIX: Always validate every smoothed point is in navigable space



## Integration Points

- **RECEIVES from:** `navigation-primitives` — omap, A*, kinematics, robot specs, camera math
- **RECEIVES from:** `occupancy-map` — `map.yaml` or runtime grid
- **RECEIVES from:** `urdf-mjcf-to-usd-conversion` — robot USD
- **PRODUCES for:** `isaac-sim-rendering` — animated scene ready for RT2 capture and frame sequences of nav runs
