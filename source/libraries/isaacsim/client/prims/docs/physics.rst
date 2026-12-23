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

.. _isaacsim-client-prims-physics:

=============
Physics prims
=============

Use ``isaacsim.client.prims.physics`` to work with the physics properties of one or more USD
prims. Each class extends :py:class:`~isaacsim.client.prims.Xform`. Pass a simulation context
such as a ``UsdContext`` from :ref:`isaacsim.context.usd <isaacsim-context-usd>`.
The wrappers use only the ``isaacsim.common.interfaces`` types to access the context.
They reject ``None`` and raise ``StatusError`` if a context operation fails.

.. _isaacsim-client-prims-physics-wrappers:

Wrappers
========

:py:class:`~isaacsim.client.prims.physics.Articulation` wraps prims that carry the
``PhysicsArticulationRootAPI``. It supplies a unified interface for articulation structure (links,
joints, DOFs) and their physical properties (gains, limits, friction, drive types, targets).

The constructors of these classes only wrap existing prims and do not modify them. To configure
physics on prims, call the static ``apply`` method instead. It applies the physics API schemas and
the optional initialization arguments, and then returns a wrapper.

.. literalinclude:: snippets/physics_apply.py
   :language: python
   :start-after: # [start-apply]
   :end-before: # [end-apply]

:py:class:`~isaacsim.client.prims.physics.ColliderBody` wraps collider prims (its static ``apply`` method
applies the ``PhysicsCollisionAPI``) and exposes collision approximation, contact/rest offsets,
torsional patch radii, and enable/disable controls.

:py:class:`~isaacsim.client.prims.physics.RigidBody` wraps rigid-body prims (its static ``apply`` method
applies the ``PhysicsRigidBodyAPI`` and ``PhysicsMassAPI`` schemas) and exposes mass, density,
linear/angular velocity, gravity, and sleep properties.

:py:class:`~isaacsim.client.prims.physics.SurfaceDeformableBody` (cloth, shells) and
:py:class:`~isaacsim.client.prims.physics.VolumeDeformableBody` (soft solids) wrap deformable
bodies. They share the :py:class:`~isaacsim.client.prims.physics.DeformableBody` base. Their static
``apply`` methods set up one of two layouts:

- A triangle ``Mesh`` (surface) or a ``TetMesh`` (volume) becomes its own simulation mesh.
- An ``Xform`` with a nested ``Mesh`` becomes the root of an auto-deformable hierarchy. The physics
  engine generates its simulation mesh (and, for a volume body, its collision mesh) from the nested
  ``Mesh`` when it cooks the body, so these meshes have no points until then.

The wrappers expose the simulation and collision mesh paths and their node and element counts.

.. _isaacsim-client-prims-physics-simulated-state:

Simulated state
===============

Each prim requests its fields from the context. For example, ``RigidBody.get_velocities()`` reads
``physics:velocity`` and ``physics:angularVelocity`` in one snapshot when the context serves both
columns together. Contexts can also supply the fields through separate reads. When a context
requires separate writes, ``set_velocities()`` writes the linear component first. If the angular
write then fails, the linear write still takes effect. The angular-velocity field uses degrees
per second, and the rigid-body wrapper converts it to radians per second. A
:ref:`physics context <isaacsim-context-physics>` supplies the current simulated velocities. A USD context supplies the
authored values. A local context chooses the provider when the request arrives, so an existing
rigid-body wrapper can follow the transition into simulation. While a simulation runs over the
local context's stage, including after ``pause()`` until the pause settles, a read from outside a
participant, such as ``get_velocities()``, gives the engine's state after its last step where
physics runs in the context's process; elsewhere it raises ``PRECONDITION_FAILED`` with the
``simulation_running`` detail, as the run does not publish the engine's values, so make it inside a
participant or while nothing runs. A write during a run, such as ``set_velocities()``, also while
the run is paused, is a command that physics applies before its next step, where physics runs in the
context's process, so a getter in the same turn gives the values from before the write. A setter
that reads first, such as a joint setter given ``dof_indices``, reads as a read does.
Over a ``UsdContext``, a setter edits the stage or is refused; see
:ref:`writes during a run <isaacsim-context-usd-writes-during-a-run>`.

Availability is specific to the field. A context can supply poses and velocities even when it
cannot supply accelerations, contact forces or articulation Jacobians. Requesting an unavailable
field reports an error for that operation.

Run this example with PhysX active. The scene must contain rigid bodies at ``/World/Cube_0``
and ``/World/Cube_1`` and an articulation at ``/World/Robot`` with ``left_wheel`` and
``right_wheel`` joints.

.. literalinclude:: snippets/physics_state.py
   :language: python
   :start-after: # [start-simulated-state]
   :end-before: # [end-simulated-state]
   :dedent: 4

Give ``apply_forces`` its forces as a ``float32`` array; they act at each body's center of mass.
It writes the field ``forces``, which Newton does not apply: over a ``LocalContext`` while a
simulation runs on Newton, it raises ``NOT_SUPPORTED``. There, write Newton's ``apply-forces``
field through the context, or call ``apply_forces_and_torques_at_positions`` with the bodies'
world-space centers of mass as the positions; without positions, its forces act at the world
origin. The DOF target setters convert their input, so they also accept lists.

Use explicit prim paths with a physics context. Its articulation metadata follows the simulation's
DOF, joint and link order. Engines do not publish DOF, joint and link paths or types, so
``dof_paths``, ``dof_types``, ``joint_paths``, ``joint_types`` and ``link_paths`` raise
``StatusError`` while physics simulates the articulation; read them before the simulation starts.
A USD stage reports its own namespace order, which can differ between OpenUSD and OVStage, so
DOF indices can change at ``finalize()`` and again when physics starts. After either change, use
``get_dof_indices()`` to resolve the joints you control by name.

Reading a rigid body's or an articulation link's mass or density from a USD stage leaves its USD
schemas unchanged; a prim without an authored value reports 0.

.. _isaacsim-client-prims-physics-scenes:

Physics scenes
==============

``isaacsim.client.prims.physics_scenes`` wraps USD ``PhysicsScene`` prims, which hold the simulation
settings: gravity, timing, and solver options.

- :py:class:`~isaacsim.client.prims.physics_scenes.PhysicsScene` exposes the solver-agnostic settings:
  gravity, delta time, step frequency, gravity toggle, and maximum solver iterations. Except for
  gravity, they are attributes of the ``NewtonSceneAPI`` schema, which ``define`` applies.
- :py:class:`~isaacsim.client.prims.physics_scenes.PhysxScene` adds the PhysX settings of the
  ``PhysxSceneAPI`` schema: solver and broadphase types, GPU dynamics, continuous collision detection
  (CCD), stabilization, and GPU buffer sizes
  (:py:class:`~isaacsim.client.prims.physics_scenes.PhysxGpuConfiguration`).
- :py:class:`~isaacsim.client.prims.physics_scenes.NewtonMjcScene` adds the MuJoCo settings of the
  ``MjcSceneAPI`` schema: integrator, constraint solver, friction cone, Jacobian, tolerance, impedance
  ratio, wind, and medium density and viscosity. Register the MuJoCo USD schemas before the process
  first uses the USD schema registry, for example by importing ``mujoco_usd_converter`` before you
  create a stage.

The solver-specific classes spell some solver-agnostic settings their own way:
``physxScene:timeStepsPerSecond``, ``mjc:option:timestep``, and ``mjc:option:iterations``. Their
setters write both spellings, so the ``newton:*`` attributes stay in sync. Their getters read the
solver-specific attribute, and fall back to the ``newton:*`` one when a scene lacks the solver
schema. The delta time is stored as an integer step frequency, except by MuJoCo, so the value read
back can differ slightly from the one written. Delta times are always returned as ``float64`` and
step frequencies as ``int32``.

GPU dynamics does not support CCD, so ``PhysxScene`` keeps them mutually exclusive: enabling one on a
scene disables the other on that scene.

.. literalinclude:: snippets/physics_scene.py
   :language: python
   :start-after: # [start-scene]
   :end-before: # [end-scene]
