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

.. _isaacsim-physics-manager:
.. _isaacsim-physics-manager-overview:

========================
isaacsim.physics.manager
========================

Choose the API for your task.

* To run a simulation, use :mod:`isaacsim.physics.manager`. You can attach stages, step
  the simulation, query the scene, subscribe to events, and create tensor views.
* To add a physics engine, use :mod:`isaacsim.physics.registration` to register the engine's
  simulation callbacks and tensor factories.

Both C++ APIs use declarations from public headers directly. There are no interface objects to
acquire or ``get_*_interface`` functions.

.. _isaacsim-physics-manager-registering-backend:

Registering a backend
---------------------

A backend fills a :class:`isaacsim.physics.registration.SimulationBackend` with the callback groups it
supports, then registers that value under a unique name. Unsupported callbacks can remain unset.
Manager operations skip backends that do not implement the requested operation.

Run this example inside a function so the backend releases its Python callbacks before the
interpreter shuts down.

.. literalinclude:: snippets/register_backend.py
   :language: python
   :start-after: # [start-register]
   :end-before: # [end-register]
   :dedent: 4

The callback groups are ``simulation_functions`` and ``scene_query_functions``.

A backend that runs as a physics participant also registers, under the same name, the OVStage
population descriptions of the data it reads, with ``isaacsim.usd.ovstage.register_population``
(``registerPopulation`` in C++). A simulation fails to start a participant whose engine registered
none on a stage imported from USD. A backend that reads only what the stage holds anyway registers an
empty ``ovstage.population.Desc()``.

.. _isaacsim-physics-manager-driving-simulation:

Driving simulation
------------------

The manager broadcasts lifecycle and stepping operations to every active registered backend.
``initialize`` takes a caller-built native stage handle and the identifier format expected by the
selected backend. For example, Newton resolves a numeric ``pxr.UsdUtils.StageCache`` identifier
encoded as a string, while OvPhysX consumes the supplied ovstage handle. A filesystem path is not a
portable stage identifier.

Pass the owning Python stage object through ``owner`` when the native handle is caller-owned. The
binding keeps it alive until every backend confirms detach.

.. literalinclude:: snippets/drive_simulation.py
   :language: python
   :start-after: # [start-drive]
   :end-before: # [end-drive]

.. _isaacsim-physics-manager-participants:

Physics participants
--------------------

``make_physics()`` (C++ ``makePhysics()``) creates a ``PhysicsParticipant`` that steps one
engine at a fixed rate inside a simulation. Before the first start, attach it to a simulation hosted
on an OVStage stage. You select its pipeline position when you attach it. Before time zero the
engine attaches to the stage and publishes its initial state. Each step then solves for the elapsed
time and publishes the engine's outputs, such as body world transforms. Turn transform publication
off with ``publish_transforms``, described below. The simulation seals each step's output and orders
it with the other participants' activations.

``PhysicsConfig`` selects the engine by name and the exact rate as a ``RationalRate`` (60 Hz by
default). In Python, ``engine_config=None`` selects an already registered engine. For Newton,
pass a ``NewtonConfig`` as ``engine_config`` to let ``make_physics`` register the engine and let the
participant release that registration when it closes. Create the participant before you select
Newton as the active engine. See :ref:`isaacsim-physics-engines-newton` for this workflow.

A configured Newton participant requires that no engine named ``"newton"`` is already registered.
It rejects an existing registration instead of replacing its configuration. After the participant
closes, you can create another configured participant in the same process. Use ``contextlib.closing``
or ``ExitStack`` to close the participant if stage creation or simulation setup fails. Closing a
participant more than once is safe.

An unknown engine raises ``StatusError`` with ``NOT_FOUND``, and an engine that cannot run
as a participant raises it with ``NOT_SUPPORTED``. A loaded engine drives one ``PhysicsParticipant``
at a time.

Each engine registers the OVStage population description of the physics data it reads under its
engine name with ``isaacsim.usd.ovstage``: OvPhysX when it is imported, Newton when it registers a
simulation. A stage imported while engines are registered holds their data from the import. If the
participant's engine registered after the import, the simulation, or the joining process of a participant
joined through ``isaacsim.context.remote``, populates its data when it first starts, before the engine
initializes. That rewrites the physics attributes the engine reads from USD, so values written directly
into the stage between the import and the start are reset for those attributes. Rendering data and
applied schemas edited natively keep such writes, and prims and attributes removed natively stay removed. A start fails with ``NOT_FOUND`` if the engine
registered no population description. ``PhysicsManager.initialize()`` attaches engines to an
``isaacsim.usd.ovstage`` stage as imported, so it fails, logging which engine lacks its data, when an
active engine registered after the import or registered nothing; load the engine before the stage is
opened or finalized.

Use ``hierarchy_computation_model`` to select where OVStage derives body and descendant world
transforms. PhysX and Newton both support this option:

.. literalinclude:: snippets/hierarchy_model.py
   :language: python
   :start-after: # [start-config]
   :end-before: # [end-config]

Select ``"cpu"`` for CPU incremental evaluation or ``"gpu"`` for GPU incremental evaluation.
The default, ``"auto"``, preserves the engine's automatic selection: PhysX and Newton use GPU
incremental evaluation when available, with the stage default as fallback. Explicit requests fail
initialization or publication when the requested model is unavailable or fails; they do not silently
fall back. This option does not select the physics device or move physics output to GPU memory.

``make_physics`` copies the selection into the participant. Set it before that call; later changes to
the source ``PhysicsConfig`` do not affect a created participant. Each participant keeps its own
selection. Invalid strings raise ``ValueError`` without changing the configuration.
In C++, set ``PhysicsConfig::hierarchyComputationModel`` to an
``isaacsim::physics::registration::HierarchyComputationModel`` value: ``eAuto``, ``eCpu``, or ``eGpu``.

If nothing reads body poses from the stage, set ``publish_transforms`` to ``False``
(C++ ``PhysicsConfig::publishTransforms``). For example, a simulation without a viewer
might read state only through entity views. PhysX and Newton support this option.
Other engines that cannot disable publication fail initialization with ``NOT_SUPPORTED``.
The ``make_physics`` call copies this setting and the hierarchy selection.

Physics still solves each step. It skips writing transforms, including the initial state,
so the stage keeps its authored poses. Physics does not evaluate ``hierarchy_computation_model``.
This option affects only transforms. Physics still publishes body velocities and articulation
state that an external context has read during the run. See :ref:`isaacsim-context-local`.

The effect on reactive participants, such as an IMU that reads entity views, depends on
where physics runs.

* In the host process, physics triggers reactive participants at each scheduled output. Without
  an output rate, this happens every step.
* In another process, the host triggers reactive participants only when it receives output from
  physics. Without transform publication, these triggers stop after time zero.

A context on the stage in the physics process, such as a ``LocalContext``, treats
``rigid-body:transforms`` as engine data when the run publishes no poses. During a run,
a caller outside a participant reads poses from the engine. A read at an explicit time
fails with ``NOT_SUPPORTED``. During a run, physics applies untimed pose writes before
its next physics step.

Pass ``output_rate`` to ``attach_participant``, or to ``NativeParticipant`` in a world, to publish
body transforms less often than physics steps, for example at the render rate. Physics still solves
every step, but writes transforms and triggers reactive participants only on the first step at or
after each point of the output rate's grid, which lies on the participant's own timeline. Readers
see the poses of those steps. PhysX and Newton support output rates; attaching an engine that does
not fails with ``NOT_SUPPORTED``.

Other participants use entity views to apply forces and read body state. An example is ``RigidBody``
over ``PhysicsContext``. Create and use those views only during an activation, between a ``step()``
that returns true and the next ``step()``. Activations run one at a time, so these calls never
overlap a physics step.

Engine writes that a ``LocalContext`` over the stage takes during a run, inside or outside an
activation and also while the run is paused, are commands, not engine calls. When the physics
participant attaches to the stage during a run, it binds the run's engine writes to the simulation
its engine steps: the engine's registered simulation, or the one a configured execution reports
through ``simulation_id()``. Contexts check and prepare each write for that simulation, whatever
engine ``switch_physics_engine`` selects, and file it; the participant applies the filed writes in
filing order on its own thread before each step, before it raises the engine generation, so reads
cached before them miss after. A participant whose engine reports no simulation leaves the writes
refused for the run, and so does a later attachment once the first one left: the binding is made
once per run. A ``UsdContext`` write is not one; see
:ref:`writes during a run <isaacsim-context-usd-writes-during-a-run>`. When the participant closes, the writes
still pending are dropped and counted.

.. _isaacsim-physics-manager-engine-contract:

The engine contract during a run:

* A ``LocalContext``'s engine writes reach the engine only through physics: it files them, from
  any thread and also for remote clients, and the physics participant applies them on its own
  thread before each step.
* Direct ``PhysicsContext`` and entity-view writes call the engine's setter on the caller's thread.
  Inside your participant's activation they never overlap a step or physics' apply. From outside
  an activation they are outside this contract, as before, and race physics' apply.
* Reads through a ``LocalContext`` may come from any thread: the run's lease, or the caller's
  activation, keeps them off a step, and the engine's access takes them one at a time. The lock
  order is the run's lease or an activation, then the engine's access, then the Python interpreter
  lock for a Python engine; a thread that holds the engine's access takes no lease and waits for no
  run.
* A setter that the participant calls to apply a filed write must change engine state only: it
  must not write the stage or use the run's access. A setter that raises fails that write only.
* Replacing an engine's entity factory while a run's writes are bound to it is not supported.
* Entity views and scene queries (raycasts, sweeps and overlaps) that you use directly are not
  serialized with context calls: they do not take the engine's access. Inside an activation they
  never overlap a step, but they can overlap a context call that another thread makes, such as a
  server's read for a remote client. Use a context for engine data when other threads also call
  the engine.

Entity views use the active engine, not the engine that ``PhysicsConfig`` names. When a process has
loaded several engines, call ``PhysicsManager.get_instance().switch_physics_engine(name)`` before you
create views. A configured factory does not change this explicit selection requirement.

While the participant owns the engine, use of these views from any other thread, including the
simulation owner's thread, is not supported. When the engine attaches or releases, cached views
become invalid, so a data context can outlive a run.

Each step integrates the interval that ends at its simulation time. A participant placed before
physics at that time reads the state of the previous step, and the forces that it applies act in
this step. Forces accumulate until the next integrating step uses them, on PhysX and Newton alike,
except on PhysX Direct GPU scenes, where a later force write replaces the force of each body it
names, and an articulation link wrench replaces the whole articulation's link forces. A force
written through a ``LocalContext`` during a run is a command instead, and a later force of the same
name, path list and dtype replaces it before physics applies it, unless a write that enables or
disables a body's simulation was filed in between; see :ref:`isaacsim-context-local` for the full
rule. The
time-zero step does not integrate, so forces applied before it act in the first integrating step,
together with forces applied before that step.

.. literalinclude:: snippets/participant.py
   :language: python
   :start-after: # [start-participant]
   :end-before: # [end-participant]

Engines that support participants describe what they publish. See
:ref:`isaacsim-physics-engines-physx` for OvPhysX and
:ref:`isaacsim-physics-engines-newton` for Newton.

.. _isaacsim-physics-manager-subscriptions:

Subscriptions
-------------

Registry, step, and contact subscriptions return a ``Subscription`` object. Keep it
while you want to receive events. Call ``unsubscribe()`` to release it without waiting for garbage
collection; registry events that other threads' changes already captured may still reach the callback
after it returns.

.. literalinclude:: snippets/subscriptions.py
   :language: python
   :start-after: # [start-subscribe]
   :end-before: # [end-subscribe]
   :dedent: 4

.. _isaacsim-physics-manager-scene-queries:

Scene queries
-------------

Scene queries use value types from the registration module and free functions from the manager
module.

.. literalinclude:: snippets/scene_queries.py
   :language: python
   :start-after: # [start-raycast]
   :end-before: # [end-raycast]
   :dedent: 4

The manager supplies closest, any, and reporting-callback variants for raycasts, sphere and box
sweeps, and sphere and box overlaps.

.. _isaacsim-physics-manager-tensor-views:

Tensor views
------------

Engine modules register tensor factories with
:mod:`isaacsim.physics.registration`. Applications request the high-level Warp
view through the manager. The following examples assume that you have initialized PhysX
on a stage with rigid bodies matching ``/World/envs/*/Cube``. The contact example also uses
a ground collider at ``/World/ground``.

.. literalinclude:: snippets/tensor_views.py
   :language: python
   :start-after: # [start-rigid-bodies]
   :end-before: # [end-rigid-bodies]

The first argument is the name under which the simulation registered its entity factories. The
factory resolves the active simulation with that name. A single pattern is expanded by the engine.
Pass a list to resolve several patterns. The engine concatenates the matches in the specified order.

Reads return data on the device that the view reports through ``device``, a device string such as
``"cpu"`` or ``"cuda:0"``. If an engine cannot report its own device, it takes the device from the
caller. This can occur at construction or later because every read reads the device again. This
assignment makes later reads return their arrays on the first CUDA device:

.. literalinclude:: snippets/tensor_views.py
   :language: python
   :start-after: # [start-device]
   :end-before: # [end-device]

Paths alone cannot describe every view. Pass any additional construction arguments necessary for the
engine as options:

.. literalinclude:: snippets/tensor_views.py
   :language: python
   :start-after: # [start-contacts]
   :end-before: # [end-contacts]

Each engine documents the option names that it reads. It ignores other options, so an option
that one engine does not recognize is not an error.

.. _isaacsim-physics-manager-cpp-usage:

C++ usage
---------

Include only the operation headers necessary for the caller. Link ``isaacsim::physics-manager`` and
``isaacsim::physics-registration``.

.. code-block:: cpp

    #include <isaacsim/physics/manager/PhysicsSimulation.hpp>
    #include <isaacsim/physics/registration/Physics.hpp>

    isaacsim::physics::registration::SimulationBackend simulation;
    // Populate the callback groups supported by this backend.
    const auto id =
        isaacsim::physics::registration::registerSimulation(simulation, "MyEngine");

    const auto result =
        isaacsim::physics::manager::initialize(ovstageHandle, usdIdentifier);
    if (result == isaacsim::physics::manager::InitializeResult::eOk)
    {
        isaacsim::physics::manager::simulate(1.0f / 60.0f, 0.0f);
        isaacsim::physics::manager::close();
    }

    isaacsim::physics::registration::unregisterSimulation(id);

.. toctree::
    :maxdepth: 2

    api_cpp
    api_python
