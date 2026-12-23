<!-- SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# H1 locomotion policy benchmark

Measure one or more H1 robots as they walk on flat ground at a commanded speed of 0.5 m/s.
By default, PhysX and Warp-NN run on the CPU. CPU and CUDA runs use the same model and
settings, update the controller at the same rate, and apply the same walking checks.

By default, the benchmark runs without a viewer or renderer. The policy reads the robot's
joint and body state directly from PhysX. The physics participant skips publishing poses, so
the stage does not show the robot's motion. To add one camera, use `--render`. See
"Measure with rendering" below.

## Assets

The benchmark includes the H1 locomotion example's ONNX model, environment settings, and
input/output descriptor. The environment settings specify the H1 armature values explicitly.
The policy library applies them to the simulated robot.

The benchmark loads `Isaac/IsaacLab/Robots/Unitree/H1/h1_minimal.usd` and its meshes from
the Isaac Sim asset root. To work offline, set `ISAACSIM_ASSET_ROOT` to a local mirror.
Keep the original asset paths, including `instanceable_meshes.usd` next to the robot file.

## Measurement

Each sample advances physics by 5 ms. Every fourth tick, the controller reads the current
robot state, runs the policy once per robot, and sets new targets before physics advances.
The drives hold those targets between updates. Physics runs at 200 Hz and the policy runs
at 50 Hz in simulation time. The benchmark does not wait for real time to catch up.

The benchmark copies the root poses for validation to host memory and releases
their snapshots between samples, outside the sample timer.

Defaults: 100 warmup ticks and 1,000 measured ticks. Use `--warmup-frames`,
`--num-frames` (alias `--measured-frames`), and `--output` to change sampling or
save the result to a specific JSON path. Warmup advances the same rollout.
Validation checks the completed tick and policy counts, finite and upright root
poses, and policy faults for every robot. In a multi-robot run, each H1 must
also stay in its assigned lane. Forward speed over the second half of
the observed rollout must be within 30 percent of the 0.5 m/s command.
Very short runs can fail validation before walking settles.

The lane and speed bounds fit the default run length. The policy holds no
heading, so a robot turns slowly as it walks, and a much longer run reports
invalid although the robot still walks. On the CPU, a two-robot run is valid at
3,000 measured ticks and leaves its lane by 4,000; a one-robot run is valid at
13,000 and falls below the speed bound along world x by 15,000.

Check `status.valid` before comparing results. Divide 1,000 by the mean of
`metrics.duration_ms` to obtain completed physics ticks per second. Multiply
that rate by 0.005 to obtain the real-time factor. Join
`metrics.policy_updates.samples` with the duration samples by sample index to
compare ticks with a policy update (1) against ticks that hold the last target
(0). In a multi-robot run, `metrics.robot_policy_updates`
counts individual controllers that updated on each tick. Throughput remains
scene ticks per second.

## Run locally

Use the catalog's run instructions for your environment. For throughput
measurements, use a warmed Release build and leave profiling off. To save the
result as `h1.json`, pass `--output h1.json` as a benchmark option.

The result ID is `benchmarks.robot_motion.policy.h1.no_publication`. A run with
another runtime, on CUDA, or with profiling gets a distinct result ID. Pass `--benchmark-id` to set the whole ID
yourself. Use distinct IDs when comparing workloads with different robot counts.

Select the inference runtime with `--runtime warp-nn`, `--runtime onnxruntime`, or `--runtime torch`.
Select `--device cpu` for CPU PhysX or `--device cuda:0` for PhysX DirectGPU
and inference on the first CUDA device visible to Warp. Warp-NN and ONNX Runtime
use the same bundled ONNX model. Result IDs append `.cuda` for CUDA before
the runtime suffix: `.onnxruntime` for ONNX Runtime or `.torchscript` for TorchScript.
The selected runtime and device are recorded in `benchmark.parameters`.

The default catalog build installs Warp-NN, not ONNX Runtime. To use
`--runtime onnxruntime`, add the matching dependency override to both the
catalog build and run commands:

- CPU: `--python-override onnxruntime==1.31.0`.
- CUDA: `--python-override onnxruntime-gpu==1.31.0`.

Keep the two installations separate: both wheels provide the `onnxruntime`
Python package. In a source checkout, use `--build-root _build/h1-ort-cpu`
and `--build-root _build/h1-ort-cuda` respectively. With the published
catalog, use a separate workspace for each.

CUDA PhysX uses the CUDA driver and needs no CUDA Toolkit library. The CUDA
ONNX Runtime provider needs compatible CUDA runtime, cuBLAS, and cuRAND
libraries. When using NVIDIA wheels, add
`--python-override nvidia-cuda-runtime==13.0.88`,
`--python-override nvidia-cublas==13.0.2.14`, and
`--python-override nvidia-curand==10.4.0.35` to both commands. CUDA runs fail
rather than fall back to CPU.

For TorchScript, add `--python-override torch==2.12.0` to the catalog build
and run commands in a separate environment. For CUDA, use a CUDA-enabled Torch build.
Pass `--runtime torch --torchscript /path/to/physx_policy.pt` as benchmark
options. Use the original H1 PhysX TorchScript export from
`6.1/Isaac/Samples/Policies/h1/physx_policy.pt`; the benchmark verifies it
against its pinned SHA-256 before loading it.

### Multi-robot runs

Pass `--num-robots 16` to measure 16 H1s walking in separate lanes in one
scene. The robot count can be 1–32. With more than one robot, the benchmark uses
the public `isaacsim.robot_motion.policy.BatchedArticulationPolicyAdapter`.
Each policy tick reads the four state fields for all robots together as tables
and submits one complete joint-position target table. Each robot still has its
own controller and inference call; the model batch size stays one.

Multi-robot runs add `.scale_n<count>.io_both` before the device, runtime, or
profiling suffix. For example, the 16-robot CUDA Warp-NN case uses
`benchmarks.robot_motion.policy.h1.no_publication.scale_n16.io_both.cuda`.

## Measure with rendering

`--render` adds a lite.gl renderer with one 1280x720 camera and a distant
light. The renderer runs headless, with CPU readback and no window, at 50 Hz,
the policy rate. Physics publishes transforms at the same 50 Hz, through the
participant's output rate, so it publishes only the poses the renderer draws.
The policy keeps its binding: every fourth 200 Hz tick. Each 50 Hz frame
renders on the tick that ends on a multiple of 20 ms.

`--render` runs on CPU PhysX, with one robot or several. The benchmark rejects
it with `--device cuda:0`, because PhysX does not publish transforms from a
DirectGPU scene.

The result ID starts with `benchmarks.robot_motion.policy.h1.render`. Suffixes identify the
robot count, runtime, and profiling options. Alongside `duration_ms` and `policy_updates`,
the benchmark reports `rendered_frames`. It checks the render product's capture ordinal to
detect a new frame and reports 1 for each tick with a new frame.

Every fourth tick, the benchmark checks the new frame for a renderer error. This takes
about 60 microseconds. The arrays share storage, so the check does not copy pixels.
A renderer error fails the run, even at time zero. Validation also checks that the
renderer produces frames at 50 Hz.

Rendering needs OpenGL. On Linux that is an EGL device: a GPU's, or else Mesa's
software device (llvmpipe), which renders on the CPU and is much slower. On
Windows it is a GPU with an OpenGL 4.1 driver. A software-rendered result is
not comparable with a GPU-rendered one. The manifest does not require a GPU, so
the other tests run on any host; the `render` test is not gated and fails where
OpenGL is unavailable. The `render` smoke
test checks the result ID, the declared resources, the frame cadence, the
walking validation and, with profiling, that physics publishes and the renderer
renders once per four ticks.

## Profile physics and inference separately

Add `--profile-components` to the run command. The profile appends
`.components` to the result ID and writes a companion `*.collector.json`. Profile
runs add instrumentation overhead; use the unprofiled runs for throughput.

- `metrics.policy_update_ms` measures wall time for the full scene policy
  update, from the first state read through the last target write. It
  only has samples at indices where `policy_updates` is 1.
- `metrics.policy_inference_ms` sums the completed model calls on each policy
  tick, excluding observation and action processing. On CUDA this diagnostic
  synchronizes the inference boundary; it is not a device-kernel-only timer.
- `metrics.adapter_read_ms`, `metrics.controller_ms`, and
  `metrics.adapter_write_ms` split the policy update into state I/O, controller
  work (including inference), and target I/O. Batched calls are counted once
  per scene update. CUDA profiling waits for controller work to finish before
  timing target I/O. Subtract inference time from controller time to isolate
  other controller work.
- `metrics.scene_step_wall_ms` measures the simulation step, including
  participant scheduling. `metrics.workload_bookkeeping_ms` measures metric
  recording after it.
- In the companion file, `run.series` contains
  `scope.OvPhysxAdapter._doSimulate.duration_ms` for synchronous physics
  simulation. There is no transform publication scope. Native capture includes
  warmup; if the simulate series contains one value per warmup and measured
  physics tick, discard the warmup prefix before comparing with the policy timings.

Use milliseconds per policy update for latency. For its contribution per
physics tick, sum policy durations and divide by the number of measured
physics ticks. Compare native top-level scopes, not the sum of a scope and
its nested regions. The scopes do not cover all work in the whole tick.
