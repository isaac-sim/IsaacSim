# End-to-end authoring, SDG, and SIL

Use these procedures for an established delivery contract. Keep focused technique work in its
specialist skill. The Kit procedures target Isaac Sim 6 / Kit 110. Resolve the selected installation,
source revision, and public APIs before copying an example from a different release.

## Carry evidence between stages

Reuse the user's inputs and authorization. Record unresolved decisions only when they prevent the
next stage. For each stage, retain this small record in the task work log:

| Field | Content |
|---|---|
| Inputs | Build, assets, seed/config, units, selected engine, and relevant artifact hashes |
| Owner | Specialist skill and command or entry point |
| Output | Saved scene, dataset, policy-run log, or measured result; path and next consumer |
| Gate | Expected value/tolerance, actual observation, and evidence path |
| Status | `not_run`, `passed`, `failed`, or `blocked` |

Do not convert a planned check or startup banner into a passed gate. Bound each run and corrective
attempts to the task budget. On failure, preserve the log, repair the failed stage, and rerun its gate
before continuing. Close resources owned by this task; leave shared installations and inputs intact.

## Author a scene, save it, and prove its behavior

1. **Inspect assets.** Use `isaac-sim-assets` and `usd-pipeline` to find the requested stock assets
   before creating substitutes. Convert with `urdf-mjcf-to-usd-conversion` only for robot-description
   inputs. Record source URLs, units, up axis, prim paths, bounds, and required variants.
2. **Build a minimal scene.** Use `usd-composition-architecture` for root, physics, and appearance
   layers, `spatial-reasoning` for placement, and `usd-articulation` for joint hierarchy. Preserve
   externally referenced assets. Inspect
   `source/standalone_examples/api/isaacsim.core.experimental.api/` for current scene APIs;
   use `isaacsim.core.experimental.utils.stage` for Kit stage operations.
3. **Save and reopen.** Save the authored USD and its dependencies before handoff. Reopen it in a
   fresh stage, then check the default prim, expected paths, transforms, units, references, and
   requested schemas. In live Kit work, use `isaac-sim-remote` and retain the response as evidence.
   A scene that exists only in the current session has not passed this gate.
4. **Prove physics alone.** Use `physics-simulation` to enable the requested engine, gravity,
   collisions, articulation drives, and timeline stepping. Run a fixed settle interval before
   adding control or sensors. Record initial/final poses, finite joint state, limits, and floor
   contact or task-specific observations. Preserve task objects and contact surfaces.
5. **Integrate one capability at a time.** Add the controller or sensor, repeat the physical checks,
   then add rendering if requested. A changed camera must not conceal a failed contact or collision
   gate. Use `isaac-sim-validator` for final delivery and list command, inputs, measured results,
   saved scene, and any unmet criteria.

Worked cases:

- **A stock forklift in one aisle:** reference the stock USD, save and reopen the aisle scene,
  prove collisions, then implement driving. Do not insert a URDF conversion step for a stock USD.
- **An imported arm with separate appearance and physics layers:** validate the converted joint
  hierarchy before composition; reopen the composed root before a settle test. Fix unresolved mesh
  references before changing drive gains or attempting a motion demo.

## Static SDG: authored scene to checked annotations

1. **Fix the data contract.** Record modalities, class taxonomy, camera/intrinsics, resolution,
   writer format, frame count, randomization ranges, seeds, and output layout. Use
   `data-collection-sim` for static captures; mobile-robot trajectory recording/replay belongs to
   `mobility-gen`. Freeze simulation time for a static scene; do not treat moving-robot data as static.
2. **Prepare a labeled pilot scene.** Pass the authoring/reopen gate, add labels to every target
   object, and frame it with a camera and light. Read
   `source/standalone_examples/api/isaacsim.replicator.examples/sdg_getting_started_01.py`
   for current camera, render product, explicit DiskBackend, BasicWriter, and cleanup calls.
   The bundled `data-collection-sim/scripts/minimal_sdg_pipeline.py` is an importable function;
   it does not launch a `SimulationApp` or provide a command-line capture by itself.
3. **Capture a small pilot.** Start with two or three frames and all requested annotators before
   a full run. Create `SimulationApp` before Kit imports, disable capture-on-play, attach the writer,
   and record both RNG initializations in the handoff: `rng = np.random.default_rng(seed)` for
   NumPy sampling and `rep.set_global_seed(seed)` for Replicator. Pass that generator to NumPy
   randomization (or seed legacy `np.random` if the selected example uses it). For static data use
   `rep.orchestrator.step(delta_time=0.0, rt_subframes=...)`. Keep frame-to-annotation correspondence;
   do not use asynchronous rendering merely to improve throughput when correspondence is required.
4. **Flush, then inspect.** Call `rep.orchestrator.wait_until_complete()` before checking files,
   then detach writers and destroy render products in cleanup. Match frame IDs per camera and
   modality, decode RGB/depth, check resolution, inspect semantic ID-to-class maps, and confirm
   nonzero boxes for known visible labeled objects. Reject malformed/nonfinite data as required
   by the modality; allow documented background depth sentinels only when the contract permits them.
5. **Gate the full run.** `validate_sdg_output.sh` is a file-count smoke check: it counts all PNGs/JPGs
   and does not prove RGB counts, annotation pairing, labels, or image contents. Use a modality-aware
   check and inspect an overlay before accepting the pilot. If labels or boxes are missing, repair
   taxonomy, visibility, and annotator settings before increasing frame count.
6. **Scale and deliver.** Preserve the pilot configuration, writer/asset/build versions, seeds, and
   output manifest. Use a fresh/versioned directory so stale frames cannot satisfy counts. Run the
   same content checks on the full dataset and representative start/middle/end frames. Report
   actual accepted counts per modality and missing/rejected frames; do not promise byte-identical
   rendering from a random seed alone.

Worked cases:

- **Three warehouse RGB, depth, segmentation, and box frames:** pilot all four modalities with
  a known visible labeled prop; verify three matched frame IDs and its class/box, then scale.
- **KITTI pallets with randomized lighting:** keep the same taxonomy and KittiWriter format in
  pilot and full run. A folder with three RGB files and no pallet labels fails, even when the
  generic output helper returns zero.

## SIL: exported software to measured simulated behavior

Software-in-the-loop (SIL) runs the software against a simulated physical system. Select the policy
or external-software route before building an adapter; do not replace the requested policy with
scripted motion and call it validated.

1. **Resolve the interface.** Record the robot USD, task and artifact/run identity, engine,
   observation/action names and order, units/frames, normalization, history, control/physics rates,
   reset procedure, stop condition, and task tolerance. For ROS 2 software, use
   `isaac-sim-ros2-bridge` to establish topics, types, QoS, simulation clock, and message deadlines.
2. **Validate the plant.** Pass the asset/articulation and physics gates before starting the
   software. Preserve ground, contacts, manipulated objects, and the actual robot root. Do not
   apply a blanket removal of non-robot physics to a locomotion or manipulation policy scene.
3. **Load matched policy artifacts.** Delegate to `isaac-sim-robot-navigation` and load its
   [policy deployment contract](../../isaac-sim-robot-navigation/references/policy-deployment.md).
   Reuse exported `env.yaml` directly
   with the actor and `IO_descriptors.yaml` from the same run. Use `PolicyArtifact`, `PolicySpec`,
   and `RobotPolicyRunner`; the descriptor owns binding/history and the controller owns decimation.
   Custom TorchScript requires a trusted producer's full model SHA-256 before deserialization.
4. **Start in order.** Spawn while stopped, register one physics callback, start physics, initialize
   the runner, then call `runner.step(dt, command)` once per physics tick for policies with a command
   channel (`runner.step(dt)` otherwise). Supply task observations through the task-state provider,
   not extra `step()` arguments. Inspect the selected shipped example before supplying CLI flags.
5. **Run a bounded episode.** Record commands, simulation time, measured state, task error or
   displacement, stability, contact/joint checks, reset count, termination reason, and process status.
   Require actual inference and physics evidence. Check a zero command and reset when applicable;
   repeat from the prescribed initial state to detect leaked history or callbacks. For external
   software, test its defined missing/stale-input response and record the observed deadline behavior.
6. **Exercise a failure and clean up.** With disposable artifact paths/copies, verify missing
   config/model/descriptor errors and nonzero status. For custom TorchScript, use a wrong but
   well-formed digest with otherwise valid inputs to check rejection before deserialization. Stop
   the timeline, remove callbacks, close the runner, and close `SimulationApp`, preserving failure
   status. Add capture or profiling only after the behavior gate passes.

Worked cases:

- **Unitree H2 locomotion:** use the specialist's H2 export/launch example and its own smoke-test
  criteria. Record measured displacement and process status; a bounded frame count is insufficient.
- **A custom ONNX quadruped:** build the spec from its supplied USD, actor, environment, and IO
  descriptor. Use task-appropriate stability/tracking thresholds; do not copy H2 joint counts,
  binding hooks, training commands, or digest requirements into the ONNX route.

## Recover at the failed gate

| Symptom | Action and next check |
|---|---|
| Saved scene loses objects | Fix references/layer paths; repeat fresh-stage reopen before simulation |
| RGB exists but labels/boxes are empty | Check target labels, visibility, taxonomy and writer flags; repeat the pilot |
| Frame counts exceed the request | Check per-camera/modality IDs and stale outputs; rerun in a fresh directory |
| Robot falls or actions are misordered | Check artifact identity, joints, gains, timing and preserved contact physics before tuning |
| Reset changes the next initial observation | Restore robot and policy state; ensure only one callback remains |
| Video looks correct but the task metric fails | Keep delivery failed; repair behavior before changing presentation |
