.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

Deploy a robot policy
=====================

Choose one optional executor in the environment containing the matching standalone
libraries. Warp-NN is the default; installing one executor does not require the
other two.

.. list-table:: Inference providers
   :header-rows: 1

   * - ``runtime``
     - Artifact
     - Installation
   * - ``warp-nn`` (default)
     - Self-contained ONNX
     - ``isaacsim-robot-motion[policy]``
   * - ``onnxruntime``
     - Self-contained ONNX
     - ``isaacsim-robot-motion[policy-onnx]`` (CPU) or
       ``isaacsim-robot-motion[policy-onnx-cuda]`` (CUDA)
   * - ``torch``
     - Trusted TorchScript (``.pt``)
     - ``isaacsim-robot-motion[policy-torch]``

For example:

.. code-block:: bash

   pip install "isaacsim-robot-motion[policy-onnx]"

You can configure and bind policies and use your own models without installing an inference
package. Choose an extra if you need a built-in executor.

The ``policy`` extra installs Warp-NN and its ONNX parser.

For ONNX Runtime, install only one of the CPU and GPU extras per environment. Both distributions
provide the same Python package. For CUDA, make the required `CUDA libraries
<https://onnxruntime.ai/docs/execution-providers/CUDA-ExecutionProvider.html#requirements>`__
available to ONNX Runtime. If you installed these libraries from NVIDIA Python wheels, call
``onnxruntime.preload_dlls()`` before loading the model. The loader does not search those wheels.

The ``policy-torch`` extra installs Torch 2.12.0 without ONNX or Warp-NN. Choose a CUDA-enabled
build for CUDA inference. A CPU-only build is sufficient for CPU inference.

On Linux ARM64, the default Torch 2.12.0 package requires
``nvidia-cusparselt-cu13==0.8.1``. That dependency's wheel has an invalid internal
platform tag: installation succeeds, but ``pip check`` with pip 24.2 or newer
rejects the wheel before inference runs. This pinned-package defect is documented in
`PyTorch issue #202632 <https://github.com/pytorch/pytorch/issues/202632>`_.

Executors accept contiguous float32 ``(1, O)`` Warp arrays and return stable,
borrowed float32 ``(1, A)`` arrays on the configured device. CPU inference is
synchronous. CUDA executors order model work on the invoking Warp stream.
Copy actions to retain their values across calls. Instances are not reentrant.
Reset clears input storage; these providers support feed-forward exports, not
recurrent state. Closing is idempotent;
inference and reset after close raise ``RuntimeError``. The selected provider,
format, and device must match: there is no implicit provider or device fallback.
ONNX Runtime binds its input and output buffers to the selected device. CUDA
ONNX Runtime requires an export whose operators can all be assigned to
``CUDAExecutionProvider``; it does not fall back to CPU operators. The executor
uses explicit session settings; leave ``ORT_LOAD_CONFIG_FROM_MODEL`` unset or set
it to ``0`` for either device.

TorchScript requires ``model_sha256`` from a trusted source. The loader verifies the
exact bytes before deserializing, freezes the evaluation-mode module, and rejects
persistent mutation, input mutation, constants on another device, random operations,
opaque calls, and nontrivial reset methods before warmup. Output must be one
float32 tensor of the bound shape on the selected device. CUDA preparation warms
and captures the graph; exports that cannot be captured are rejected. This
admission check is not a sandbox: only load trusted exports. TorchScript is a
legacy export format and Torch emits deprecation warnings for these APIs.

The library loads prepared local artifacts; applications select the model and metadata
files. See the :doc:`locomotion example </examples/items/robot_policy.locomotion>`
for an end-to-end deployment.

Prepare the simulation
----------------------

A model file alone does not specify the trained robot. Supply its matching
environment YAML and deployment IO descriptor. Before physics initialization,
author the scene and apply spawn-time settings such as contact materials and
solver options.

The standard ``Simulation`` lifecycle initializes and warms up the selected
physics backend. In the control participant, use ``configure_articulation`` on
the live Client articulation to apply the exported gains, armature, and effort
and velocity limits for implicit drives before the first physics step. Missing
overrides preserve existing values. Explicit actuator classes are not supported.

Restore the exported state, then construct an ``ArticulationPolicyAdapter``
over the live articulation and bind the descriptor to its actual joint order.
Prepare the controller and command buffers, then reset the controller.
Infer and apply targets once per exported decimation. Implicit drives hold targets
between updates. The physics participant publishes transforms for the independently
scheduled renderer.

Load the model before the simulation starts. A ``Simulation`` activation has 15
seconds by default, and the first CUDA Warp-NN load in a process compiles Warp
kernels, which takes tens of seconds while the Warp kernel cache is empty. A model
uses only the bound observation and action widths and the device, so
``load_policy_model`` accepts a binding made from the joint names in the descriptor,
before the live joint order is known. If the model must be loaded inside a
participant, pass a longer ``activation_timeout_ns`` to ``make_simulation``.

Call ``reset_articulation(robot, configuration)`` to restore exported joint state
and root velocities in world axes, initialize position targets, and clear velocity targets and
efforts before clearing controller history. This setup helper uses CPU buffers;
``entity_name`` selects the exported scene entity.

Root placement belongs to the application. By default, reset preserves the current
world position and orientation of both fixed-base and floating robots. Use
``reset_articulation(robot, configuration, reset_root_pose=True)`` only when the
exported root pose is the intended absolute world-space pose. This option also
moves fixed-base anchors. Missing position or orientation fields preserve the
corresponding current component; they do not reset it to the origin or identity.
For environment-relative placement, the application composes and applies its
world pose through Client setters and leaves ``reset_root_pose`` disabled.
Close the model when inference is finished. Close physics before its scene. See
:doc:`architecture` for snapshot, borrowed-model-output, and quaternion contracts.

CUDA position control
---------------------

Enable GPU dynamics on the PhysX scene. Call
``isaacsim.physics_engines.physx.set_suppress_readback(True)`` before attaching
the scene to select DirectGPU. Call ``physx.set_tensor_device_ordinal(0)`` to
select the first visible CUDA device, then use ``device="cuda:0"`` for both
``bind_policy`` and the articulation adapter. The model inherits its device
from the binding. Allocate command buffers on the same device: pass CUDA arrays to the
``SpatialState`` constructor, because ``SpatialState.from_name`` and ``RobotSpec.spatial_state``
build CPU storage.

PhysX DirectGPU reads and writes use the CUDA driver that the display driver
installs; they need no CUDA Toolkit library. See
:ref:`isaacsim-physics-engines-physx-directgpu-tensors`.

Use a policy with joint-position actions. For ONNX, select ``runtime="warp-nn"``
or ``runtime="onnxruntime"``; for the latter, install the ``policy-onnx-cuda``
extra. For TorchScript, select ``runtime="torch"`` with a CUDA-enabled Torch
build. The binding rejects velocity and effort actions on
CUDA before model initialization. A headless application can read live physics
state without transform publication.

Backend configuration
---------------------

``PolicyEnvConfig`` exposes export metadata. ``configure_articulation`` can
apply gains, armature, effort limits, and velocity limits through the articulation's
context, both before physics starts and on a live articulation. On a USD stage,
armature is written to ``newton:armature`` and velocity limits to
``newton:velocityLimit``. A per-axis ``physxJointAxis`` value that takes
precedence over them is written as well, and so is a legacy
``physxJoint:maxJointVelocity`` limit when the override is unlimited, so the
physics parsers resolve the override. Before writing,
it reads the gains of all joints when a gain changes and reads the velocity
limits selected for an override. If the context cannot serve a required read,
its ``StatusError`` propagates before any value is written. The policy library
does not translate backend solver options or contact materials.

Named root-velocity and joint-property queries require an existing ``scene``
entry. The ``spawn``, ``initial_root_pose``, ``scene_entity_root_pose``,
``scene_entity_initial_state``, and ``scene_entity_joint_default_state`` views
return defaults for an absent entity. If supplied, ``init_state`` must be a
mapping. ``reset_articulation`` requires an existing entity and rejects applied
state values that cannot be represented as finite float32 before writing any
robot state.

Joint friction is resolved and validated only when a consumer requests
``joint_properties(..., include_friction=True)``. Generic drive parsing ignores
unused friction metadata rather than applying Newton-specific validation to it.

Validation
----------

Isolated-provider tests install each canonical extra in a separate environment, reject
skipped provider tests, and reject imports of unselected executors. Four environments run on
every host: no extra, ``policy``, ``policy-onnx``, and ``policy-torch``. The last one installs
the official CPU wheel of Torch with normal dependency resolution and ``pip check``.

Two more environments run the CUDA tests of ONNX Runtime and TorchScript on a host with a
CUDA device. One installs ``policy-onnx-cuda`` and the NVIDIA CUDA libraries that the
provider loads; it also runs the H1 benchmark on PhysX DirectGPU when that benchmark is
selected. The other installs the default ``policy-torch`` wheel and runs on Linux x86_64
only, where that wheel is a CUDA build that passes ``pip check``. When a CUDA environment
does not run, the test output gives the reason. The library test suite installs Warp-NN and
runs its CUDA tests when the host has a CUDA device. This test setup does not change the
dependencies declared by the extras.

Generated-model tests cover numerical agreement, artifact integrity, interface validation, output ownership,
reset, and close for each CPU executor, and CUDA agreement with the CPU result for each executor.
CPU unit tests cover
every supported observation and action term, history, faults, controller reset, and
descriptor validation. Live PhysX and Newton tests cover held drive targets on a joint subset
commanded out of articulation order, physics state resets, and root velocity. A live PhysX
DirectGPU test runs the control loop on CUDA through the single-robot and the batched adapter.
PhysX also covers immediate direct-manager pose publication. These library contracts
are independent of any particular robot or trained policy; application-owned rollout
tests establish policy quality for the selected robot, assets, and backend.
