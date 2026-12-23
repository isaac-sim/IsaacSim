.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

Architecture and device ownership
=================================

Your application sets up the scene and assets, advances physics, sends commands, resets the
simulation, and renders the scene. The controller implements the native motion-generation
``BaseController`` interface. It never advances the simulation. The ``ArticulationPolicyAdapter``
borrows an ``Articulation`` from ``isaacsim.client.prims.physics``. Keep the articulation
alive while the adapter uses it.
Your application chooses and manages the physics engine.

Use ``PolicyArtifact`` to describe local files. When it reads the model bytes, it verifies the
SHA-256 digest if you supplied one. The ``PolicyEnvConfig`` class reads deployment settings
without importing Isaac Lab.

The ``PolicyBinding`` specifies the order of observations and actions. The ``bind_policy``
function resolves joint names and allocates static policy buffers on the requested device.

A ``PolicyModel`` accepts float32 observations of shape ``(1, O)`` and returns borrowed actions of
shape ``(1, A)``. The supplied executors run ONNX models with Warp-NN or ONNX Runtime, or run
trusted TorchScript models. Importing the policy module does not load an inference package or Kit.

State and control
-----------------

Physics and inference use the same configured device. The adapter reads root pose, root velocity,
joint positions, and joint velocities together through the live physics context.
Each read returns an independent ``RobotState`` with the base pose and velocities in the
named ``root`` site. On CUDA, a read and an apply each wait for the caller's current Warp
stream, so work queued on that stream is finished when they return. The adapter and
``PolicyEnvConfig`` return XYZW orientations. Legacy WXYZ exports are converted when parsed.

Observation kernels gather joints in descriptor order, subtract defaults, rotate
world velocities into the root frame, project gravity, then clip and scale.
History is ordered oldest to newest within each observation term. The first
controller update after reset fills each history from that update's observation.
Previous-action feedback uses the raw model action before scaling and clipping.

All three providers run synchronously on the CPU and support CUDA execution.
Output storage is borrowed until the next
inference call. The controller decodes sparse position, velocity, or effort
commands into the ``joints`` field of a new ``RobotState`` on each forward call.
The adapter validates the command before writing fields. For a field with a target
for every joint, it writes the entire row in articulation order. For a partial
field, it writes only the selected joints, leaving the others unchanged.

The application infers at the exported decimation and applies each new command
before the corresponding physics step. Implicit drives hold targets between
policy updates. Each controller owns its history, previous actions, and fault
state. A controller, model, or adapter is used by one caller at a time.
CUDA Warp-NN and TorchScript capture inference with fixed buffers. CUDA ONNX Runtime binds its
device buffers to the CUDA provider's compute stream. Read borrowed outputs on the
invoking Warp stream, or explicitly order work on another stream. Keep externally
owned input buffers alive until the invoking stream finishes using them.
CUDA commands use position targets; velocity and effort commands remain CPU-only.

Batched physics I/O
-------------------

Use ``BatchedArticulationPolicyAdapter`` to read and command several robots in
one live simulation. Pass distinct single-robot Client articulations
with the same joint-name order. The first articulation's context performs the
grouped I/O and must resolve every robot; the articulations can hold separate
handles to the same simulation, and contexts that report a stage must report the
same one. The adapter reads four state tables, returns
one owned snapshot per robot in input order, and applies one table of position
targets in the same order. Prepare one controller and command per robot.
For each policy tick, call ``read()``, pass each snapshot to its corresponding
controller's ``forward()``, and pass the resulting sequence to ``apply()`` before
advancing physics.

Use complete joint-position commands with the batched adapter. Use
``ArticulationPolicyAdapter`` when individual robots need sparse targets or CPU
velocity or effort commands. The batched adapter groups only physics I/O:
each controller still owns its own history, faults, and model invocation.

Validation and reset
--------------------

Bindings reject unsupported terms, ambiguous joint mappings, noise, modifiers,
and nonzero observation delays. ONNX preparation checks a self-contained graph
with one float32 input and output of compatible widths. TorchScript preparation
requires a trusted digest and admits deterministic feed-forward graphs before
warmup. Each selected executor must support the export; the library does not
fall back to another executor.

Nonfinite observed values or actions latch a fault. A nonfinite or near-zero root
quaternion norm also latches a fault when the descriptor uses root-frame observations.
The controller emits the descriptor's zero-action command until reset. This fallback
does not guarantee robot stability. Controller reset clears history, previous actions,
faults, and model input. The application restores physical state separately with
``reset_articulation`` or Client setters. Explicit actuator classes are rejected during
joint configuration.

Physics and display
-------------------

The application owns its physics participant and applies spawn-time settings
before initialization. ``configure_articulation`` applies exported implicit-drive
properties through Client operations, including on a live articulation before
its first physics step. See :doc:`deployment` for the setup sequence.
``reset_articulation`` restores
exported CPU joint state, root velocities, and drive targets while preserving
application root placement. Applying the exported root pose as an absolute world
pose requires ``reset_root_pose=True``; omitted pose components remain unchanged.
Controller history is reset separately.

PhysX and Newton physics participants publish body poses as reset-stack local transforms.
OVStage derives world matrices for bodies and visual descendants before readers consume
the sealed version. Rendering cadence does not change physics or policy timing.
CPU dynamics and inference do not change how OpenGL renders: it uses the GPU, and on
Linux hosts without one it falls back to Mesa's software renderer at lower frame rates.
