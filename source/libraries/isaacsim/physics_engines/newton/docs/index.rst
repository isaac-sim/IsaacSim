..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

   Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

   http://www.apache.org/licenses/LICENSE-2.0

   Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.

.. _isaacsim-physics-engines-newton:

=================================
isaacsim.physics_engines.newton
=================================

``isaacsim.physics_engines.newton`` implements the physics manager and tensor interfaces with
Newton. Use a configured physics participant to register Newton for a scheduled simulation. A
module import alone does not register the backend.

The ``isaacsim-physics-engines-newton`` distribution (CMake group
``isaacsim_physics_engines_newton``) provides this engine and its Newton runtime dependencies.
Install it directly or select the ``newton`` extra of ``isaacsim-physics-engines``. See the Python
API reference for explicit configuration and lifecycle helpers.

.. _isaacsim-physics-engines-newton-participant:

Run Newton as a physics participant
-----------------------------------

With Python wheels, install ``isaacsim-simulation`` alongside the Newton engine for this example.
If you also need to create a local context for your stage, install ``isaacsim-context``. Use the
same version for all three packages.

Keep the participant local to a function so Python releases it before interpreter shutdown.

Pass ``NewtonConfig`` through ``PhysicsConfig.engine_config`` to select the Warp device and other
Newton settings. ``make_physics`` creates the registration. The returned participant owns it and
releases it when it closes. For an existing OVStage ``stage_id``:

.. literalinclude:: snippets/participant.py
   :language: python
   :start-after: # [start-participant]
   :end-before: # [end-participant]

The longer timeouts allow the first physics step to compile solver kernels when the cache is cold.
Use ``device="cuda:0"`` for the first CUDA device. Remote clients that read or write Newton's data
through a host's ``SimulationServer`` are supported only when Newton runs on the CPU. Construct the
participant before stage setup when it must also release the registration if stage setup fails.
Close the simulation and its context before leaving the outer ``closing`` block.

``PhysicsConfig.hierarchy_computation_model`` selects where OVStage derives body and descendant
world transforms. Use ``"cpu"`` or ``"gpu"`` to require incremental evaluation on that device.
The initial ``"auto"`` selection uses GPU incremental evaluation when offered and otherwise leaves
evaluation to the stage default. Automatic GPU evaluation failures also use that fallback; explicit
model failures fail the participant. A failed GPU computation is not retried for that attachment.

The participant copies this setting when ``make_physics`` is called. It applies to loaded and
configured Newton engines and is independent of ``NewtonConfig.device``, which selects the physics
solver device. This setting does not move the published pose arrays to GPU memory.

Set ``PhysicsConfig.publish_transforms`` to ``False`` to step Newton without writing body poses or
the transform journal to the stage. Entity views still read body state from Newton.

You can create and close configured participants in sequence in the same process. A configured
factory rejects an existing registration named ``"newton"``. It does not replace another owner's
engine or change its configuration. To use an engine that the application registered with
``register``, leave ``engine_config=None`` and let the application own its ``unregister`` call.

Explicitly select ``"newton"`` with ``switch_physics_engine`` before you create Client entity views,
including when OvPhysX is also loaded. The configured factory does not replace this selection step.
See :ref:`isaacsim-physics-manager-participants` for scheduling and view lifetime rules.

While the participant owns the engine:

* Pre/post step subscribers and contact-report subscribers are not called.
* Direct manager calls that step, flush, initialize, or close the engine are refused.

To migrate per-step logic, move it into a participant at the physics rate:

* Code that ran in a pre-step subscriber goes in a participant placed before ``PhysicsParticipant``.
* Code that ran in a post-step subscriber goes in a participant placed after it.
* Contacts and body state are read through entity views in that participant.

Stepping and collision configuration
------------------------------------

Before backend initialization, configure solver substeps and collision allocation:

.. literalinclude:: snippets/stepping.py
   :language: python
   :start-after: # [start-config]
   :end-before: # [end-config]

Each physics callback advances its supplied duration with ``num_substeps`` solver steps. The backend
detects contacts once before those substeps. It exports solved reactions after the last substep.
External body and particle forces apply throughout that callback. Then the backend clears them from
both state buffers. Body forces written through the entity views before one callback add up, as on PhysX CPU
scenes. A time-zero callback does not integrate or clear, so forces written before it act in the first
integrating callback.

On the direct manager path, pre/post step subscribers run once per callback, and the current state
buffer keeps its identity.

CPU and CUDA execution do an uncaptured warm-up before capture and replay of the physics work. A change to
the timestep or substep count invalidates the capture. Native MuJoCo CPU and MuJoCo configurations with
``update_data_interval`` greater than one bypass capture. For periodic MuJoCo
state synchronization, the Python step counter must advance on every solver step. After direct
solver changes that replace device resources, call ``stage.invalidate_graph()``. Writes into
existing state/control arrays stay visible to replay without recapture.

Collision settings apply during model initialization. MuJoCo can increase contact capacity to meet
its solver requirements and keep the selected collision options. Hydroelastic shape authoring stays
in USD. The runtime hydroelastic configuration controls processing and allocation without changes to
authored flags.
