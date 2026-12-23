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

.. _isaacsim-libraries-concepts-engines-and-providers:

===============================
Physics, rendering, and sensors
===============================

To coordinate physics, rendering, sensors, and controllers on a shared timeline, attach
participants to a simulation. You can also call each API directly from your own loop.

Schedule participants
=====================

Attach a participant for each task you want ``Simulation`` to schedule. For example, the
physics participant steps the engine you select, such as PhysX or Newton. To render
during the run, attach the renderer participant before you first start the simulation.

.. figure:: ../images/isim_7.0_base_concepts_engines.svg
   :alt: The physics participant, from make_physics(), the renderer participant, from
         make_renderer(), and the sensor participant, from make_participant(), attach to the
         simulation. Under the physics participant, the engine name selects PhysX or Newton. Under the
         renderer participant, provider_config selects one of the renderer libraries full.rtx,
         lite.gl, or lite.vk. Under the sensor participant are the physics and rendered sensor
         providers.
   :align: center
   :width: 100%

   Each participant runs an implementation that configuration selects.

.. _isaacsim-libraries-concepts-direct-calls:

Call APIs directly
==================

* **Step physics.** Initialize :ref:`the physics manager <isaacsim-physics-manager-driving-simulation>`
  with your stage. Call
  ``isaacsim.physics.manager.simulate(elapsed_time, current_time)`` to advance
  all active backends. Both times are in seconds. Close the manager when you finish.
* **Render a frame.** Create a :ref:`StageRenderer <isaacsim-rendering-manager-render-directly>`
  for your stage and call ``render()`` when you need a frame. If a simulation has already
  stepped and still owns the stage, ``StageRenderer`` cannot render it.
* **Compute a sensor reading.** Pass the body's state to
  :ref:`ImuModel.measure <isaacsim-sensors-models>` to get an inertial measurement.
  You can also use recorded data without running physics.
* **Compute a control command.** For a two-wheeled robot, pass the desired linear and angular
  velocities at the control point to :ref:`DifferentialDriveController.forward
  <isaacsim-robot-motion-library>` in the ``setpoint_state`` argument. Apply the returned
  wheel velocity targets to the robot.

To render the latest body poses after a direct physics step, call
``isaacsim.physics.manager.publish_transforms_to_stage()`` before ``render()``.
Check that it returns ``True``. If it returns ``False``, the stage may still contain
old poses.

.. _isaacsim-libraries-concepts-engines-and-providers-physics:

Physics
=======

The physics library has two APIs:

* ``isaacsim.physics.registration`` is for engines. An engine registers a ``SimulationBackend``
  under a unique name.
* ``isaacsim.physics.manager`` is for applications. It attaches stages, steps physics, runs scene
  queries, and creates tensor views.

Two engines are available:

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Engine
     - Registration
   * - PhysX: ``isaacsim.physics_engines.physx``
     - Uses the OvPhysX runtime. The module import registers and activates the engine.
   * - Newton: ``isaacsim.physics_engines.newton``
     - Uses Newton and Warp. A configured physics participant registers the engine.

``make_physics()`` creates a ``PhysicsParticipant``, which steps one engine at a fixed rate inside a
simulation. ``PhysicsConfig.engine`` selects the engine by name. The default engine is PhysX, and the
default rate is 60 Hz. Before time zero, the engine attaches to the stage and publishes its initial
state. By default, each step then publishes the engine's outputs, such as the body transforms. To
publish less often, pass ``output_rate`` when you attach the participant. To stop publishing
transforms, set ``PhysicsConfig.publish_transforms`` to false.

Physics entity views use the active engine.
``PhysicsManager.switch_physics_engine()`` selects the active engine.

.. _isaacsim-libraries-concepts-engines-and-providers-rendering:

Rendering
=========

The renderer participant of ``isaacsim.rendering.manager`` renders the RenderProducts of a stage at
its rate, or when selected producers publish. It renders with any library that implements the OVRTX C
ABI. ``RendererConfig.provider_config`` selects the library:

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Library
     - Capabilities
   * - ``isaacsim.rendering.full.rtx``
     - RTX rendering with all camera outputs.
   * - ``isaacsim.rendering.lite.gl``, ``isaacsim.rendering.lite.vk``
     - OpenGL and Vulkan rendering, color and depth only.

To change the renderer, change the provider configuration. The rest of the code stays the same.

.. _isaacsim-libraries-concepts-engines-and-providers-sensors:

Sensors
=======

The sensor participant of ``isaacsim.sensors.participant`` steps its sensors and publishes each sample
as output attributes. It does not contain sensor models. A sensor library creates a sensor provider
and gives it to the participant:

* The physics sensor provider supplies IMU, joint state, and contact sensors. It reads the state of
  bodies through the client APIs. Attach the sensor participant after physics, as a reactive
  participant that physics triggers.
* The rendered sensor provider supplies cameras, lidars, and radars through an OVRTX renderer.

.. _isaacsim-libraries-concepts-engines-and-providers-other:

Other libraries
===============

* :ref:`isaacsim.robot_motion <isaacsim-robot-motion-library>` supplies robot controllers, policy
  deployment, and motion generation.
* :ref:`isaacsim.asset <isaacsim-asset-library>` imports URDF, MJCF, and heightmap assets into USD,
  exports URDF, and transforms USD assets.

.. _isaacsim-libraries-concepts-engines-and-providers-example:

Example
=======

This example attaches a PhysX participant, advances the simulation to half a second,
and reads the cube's transform through ``LocalContext``. The ``stage_id`` identifies an
open OVStage stage that contains a rigid body at ``/World/Cube``.

.. literalinclude:: ../../../../../source/libraries/isaacsim/simulation/docs/snippets/physics.py
   :language: python
   :start-after: # [start-physics]
   :end-before: # [end-physics]

Close the context with ``context.close()`` when you finish reading the results.

.. _isaacsim-libraries-concepts-engines-and-providers-related:

Related pages
=============

* :ref:`Physics manager <isaacsim-physics-manager>` documents the physics manager.
* :ref:`Registering a backend <isaacsim-physics-manager-registering-backend>` explains how a physics
  engine is registered.
* :ref:`Physics engines <isaacsim-physics-engines-library>` lists the physics engine libraries.
* :ref:`Compare the renderers <isaacsim-rendering-compare>` compares the renderer libraries.
* :ref:`Attach the renderer <isaacsim-rendering-manager-attach-the-renderer>` explains how a renderer
  connects to a simulation.
* :ref:`Sensor participant <isaacsim-sensors-participant>` explains how sensors connect to a
  simulation.
