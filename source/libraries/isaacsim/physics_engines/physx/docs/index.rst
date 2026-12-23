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

.. _isaacsim-physics-engines-physx:

================================
isaacsim.physics_engines.physx
================================

Import ``isaacsim.physics_engines.physx`` to register and activate PhysX. The module connects
the packaged OvPhysX and OVStage runtimes to the physics manager and tensor interfaces.
Most applications can skip the lifecycle helper calls.

The ``isaacsim-physics-engines-physx`` distribution (CMake group
``isaacsim_physics_engines_physx``) provides this engine. Install it directly or select the
``physx`` extra of ``isaacsim-physics-engines``.

Running as a Physics participant
--------------------------------

OvPhysX can run as a ``PhysicsParticipant`` from ``isaacsim.physics.manager``. At initialization,
it attaches to the simulation's OVStage stage. It runs a minimal warmup step (about 1 ns) to
complete its scene. Then it publishes the initial world transforms before time zero. The warmup is a
real solver step and can change authored state, such as contacts. The time-zero step does not
integrate. Each later step integrates its elapsed time. It publishes each dynamic rigid body and
articulation link pose at the step's output ordinal as the body's local transform (``omni:xform``) below a
reset transform stack (``omni:resetXformStack``). OVStage derives the world matrices
(``omni:fabric:worldMatrix``) of the bodies and their descendants from these inputs; read world poses there.

Other participants access bodies through the engine's entity views, for example an
``isaacsim.client.prims.physics`` ``RigidBody`` over ``PhysicsContext``. They read body state during
their own activations; a ``LocalContext`` write during a run, such as a force, inside or outside an
activation, is a command that physics applies before its next step. Forces accumulate until the next
integrating step consumes them, so forces applied before the time-zero step act in the first
integrating step. Direct GPU scenes are the exception: there a rigid-body force or wrench write replaces the force
of each body it names, and other bodies keep theirs, while a link force or wrench write replaces the whole
articulation's link forces, also through another view; so for each body the last write before a step wins, and a
force written at time zero is replaced by any force written later for that body. During a run, a later force filed
through a ``LocalContext`` for the same name, path list and dtype replaces the pending one before physics applies
it, on every scene, unless a write that enables or disables a body's simulation was filed in between; forces of
other names or selections are all applied (see :ref:`isaacsim-context-local` for the full rule). See
:ref:`isaacsim-physics-manager-participants` for the rules.

OvPhysX reads the UsdPhysics and PhysX stage attributes, such as drive targets and gains, mass and
density, and limits, when it attaches. A stage edit of one of them during a run waits for the next
attach; change the engine attributes to act during a run. See :ref:`stage edits after attach <isaacsim-context-usd-writes-during-a-run>`, including the
degrees of the stage drive target against the radians of ``articulation:dof-position-targets``.

While a participant runs OvPhysX, its worker owns the engine's lifecycle. The physics manager
refuses to attach, detach, step, fetch results from, or publish with that engine. Point instancers
are not covered by the published transforms.

Select CPU or GPU world-transform evaluation
--------------------------------------------

Set ``PhysicsConfig.hierarchy_computation_model`` before creating a participant to select where
OVStage derives body and descendant world transforms. This shared option works with PhysX and
Newton and is independent of the physics device.

.. literalinclude:: snippets/hierarchy_model.py
   :language: python
   :start-after: # [start-config]
   :end-before: # [end-config]

The selector accepts these values:

* ``"cpu"`` requests CPU incremental evaluation.
* ``"gpu"`` requests GPU incremental evaluation.
* ``"auto"`` uses GPU incremental evaluation when available and otherwise leaves evaluation to
  the stage default. This is the default.

Each participant retains its configuration when ``make_physics`` creates it. Changing the
configuration afterward does not change that participant or other participants.

An explicit CPU or GPU request fails publication if the requested model cannot run. A failed GPU
evaluation disables GPU requests for the attachment. In ``"auto"``, a GPU evaluation failure leaves
evaluation to the stage default.

GPU hierarchy evaluation does not move physics output to GPU memory. PhysX transform publication
still requires dense CPU position and orientation tensors from OvPhysX.

Set ``PhysicsConfig.publish_transforms`` to ``False`` to skip transform publication. PhysX still
steps and reads kinematic targets from the stage, but writes no local transform, reset flag, or
transform journal, and the participant declares no outputs. Read body state through entity views.

.. _isaacsim-physics-engines-physx-directgpu-tensors:

DirectGPU articulation tensors
------------------------------

Select DirectGPU for a GPU-dynamics scene by calling ``set_suppress_readback(True)`` in Python
or ``setSuppressReadback(true)`` in C++ before the scene is attached. The backend treats a scene
as DirectGPU from that call, not from the scene's own settings. Declare the scene's CUDA tensor
device through ``set_tensor_device_ordinal`` in Python or ``setTensorDeviceOrdinal`` in C++. The
device reported by the view describes the scene's tensor device, not the placement of every field.

For C++ reads without an explicit output, root transforms, root velocities, joint positions,
joint velocities, and joint position targets default to CUDA on a DirectGPU articulation
view with a CUDA tensor device. Other articulation fields default to host memory, including
velocity targets and joint limits. Check the returned array's device when consuming different
fields from the same view. Writes of joint positions, joint velocities, and position targets
take a CUDA input without staging it on the host when the input has a column for every joint of
the selected articulations; a narrower input is staged on the host.

Repeated CUDA joint reads and writes reuse the joint mapping while the selection and layout
stay the same. Each view keeps its own mapping for reads. Writes keep the mapping of one
selection at a time for the whole process, so views or index selections that write in turn
rebuild it on every write. Write several articulations through one view to keep the mapping.

DirectGPU copies and synchronization use the CUDA driver, which the NVIDIA display driver
installs, and load it the first time they run. They need no CUDA Toolkit library, and a session
that only reads and writes host memory never loads CUDA. Without the driver, a DirectGPU read or
write fails with an error that names it, such as ``ovphysx session copy needs the CUDA driver``.

.. _isaacsim-physics-engines-physx-kinematic-input:

Kinematic scene input
---------------------

Changes to a kinematic body's scene world transform become PhysX kinematic targets before integration. This
includes inherited animation. Scene pose updates can override entity-view control;
unchanged scene poses leave program-written physics poses and targets alone. Disabled kinematic bodies ignore scene
poses until they are re-enabled, then follow the next scene pose update. USD animation restamps animated poses each
step, so a re-enabled body catches up with its animation. When physics publishes its output, enabled kinematic bodies
write their physics poses as local transforms relative to their parents, so they keep parent inheritance and their
descendants follow, including on joined hosts. Unlike dynamic bodies, they do not reset their transform stacks.
Disabled kinematic bodies keep their scene transforms.

Scene-driven kinematic updates require CPU/readback mode. GPU dynamics with readback is supported; Direct GPU API
mode is not. Initialization warns when a Direct GPU scene has kinematic bodies, and a scene pose update fails with
an explicit error before accessing CPU poses. Mirrored scene pose updates are also rejected. Switching an attached
body between dynamic and kinematic modes requires reopening the scene.

.. _isaacsim-physics-engines-physx-registration:

Backend registration
--------------------

Import the module to load and register the OvPhysX backend. Then select it through the physics
manager:

.. literalinclude:: snippets/registration.py
   :language: python
   :start-after: # [start-select]
   :end-before: # [end-select]

It is not necessary to call ``activate()`` or ``shutdown()`` for normal application use. At
interpreter exit, the process that imported the module calls ``shutdown()``. The engine is released
when no Physics participant holds it any more. If this backend started the OvPhysX runtime, releasing
the engine shuts the runtime down. Without a persistent cache directory (see
:ref:`isaacsim-physics-engines-physx-cache`), that removes the runtime's private cache in the temporary
directory on Linux; on Windows the runtime keeps its datastore until the process exits.

Interpreter exit does not shut the backend down in these cases:

- The process ends without running interpreter exit handlers: through ``os._exit()``, which is how
  ``multiprocessing`` workers started with the fork or forkserver start method end, or through a fatal
  signal.
- The process is a child forked from the importing process, for example by ``os.fork()``, by the
  ``multiprocessing`` fork start method, or by a forkserver that preloaded the module.

.. _isaacsim-physics-engines-physx-cache:

Collider cache
--------------

OvPhysX cooks each collision mesh (a convex hull, triangle mesh, SDF, or convex decomposition) when it attaches a
stage. The backend gives OvPhysX a cache directory that outlives the process, so a later process that loads the same
scene reads the cooked colliders instead of cooking them again. By default it is ``ovphysx`` under the user cache
directory, next to other caches such as OVRTX's: ``$XDG_CACHE_HOME/ovphysx``, else ``%LOCALAPPDATA%\ovphysx`` on
Windows and ``~/.cache/ovphysx`` elsewhere.

``ISAACSIM_PHYSX_CACHE_DIR`` selects another absolute directory. An empty or relative value requests OvPhysX's
temporary, process-private directory, where every process cooks again. The backend reads the variable each time it
starts the OvPhysX runtime. A directory that the application sets with
``ovphysx.set_global_config(GlobalConfigKey.COOKED_COLLIDER_CACHE_DIRECTORY, ...)`` before the first start takes
precedence across backend restarts. After the backend writes a value, it follows the variable again while the setting
matches its last write. A different value set by the application takes precedence. A runtime started by another
component keeps that component's setting. On Windows, start a new process to change the active datastore directory.

PhysX loads cached results in place, so anyone who can write the directory can corrupt the memory of a process that
uses it. Choose a directory on a local disk that only the user can write; OvPhysX cannot tell a network share from a
local disk. In automatic mode OvPhysX can also cache supported compiled stages. On Linux, it creates missing
directories with owner-only permissions and checks the directory's privacy before using the compiled stage cache.
On Windows, protect the directory with user-specific access permissions. OvPhysX evicts old entries once the cache
exceeds its disk budget, by default 102,400 MB for large entries and 1,024 MB for small ones. Delete the directory
to reclaim the space at once.

.. toctree::
    :maxdepth: 2

    api_cpp
