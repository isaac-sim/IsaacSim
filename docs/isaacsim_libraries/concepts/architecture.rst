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

.. _isaacsim-libraries-concepts-architecture:

=====================
Architecture overview
=====================

Each Isaac Sim 7 library group is a package with public C, C++, or Python APIs. Install the
groups your application needs. See :ref:`why the architecture is changing
<isaacsim-libraries-why-change>` for the reasons behind this design.

.. _isaacsim-libraries-concepts-architecture-layers:

.. _isaacsim-libraries-concepts-architecture-together:

Build an application
====================

Use ``LocalContext`` to author a stage or work with a simulation in your process. Use
``RemoteContext`` to connect to a scheduled simulation in another process. Pass the
:doc:`context <scene-and-data>` to client prims such as ``RigidBody`` to read and write data.
Your code can also use the robot motion and visualization libraries directly.

.. figure:: ../images/isim_7.0_base_concepts_architecture.svg
   :alt: Your code can use client prims, schedule tasks with Simulation, or run its own loop.
         Client prims use LocalContext in the same process or RemoteContext to access
         a scheduled simulation in another process.
   :align: center
   :width: 100%

   To read a pose, pass a context to ``RigidBody``. To advance the simulation by
   10 milliseconds, call ``simulation.step(10_000_000)`` with the duration in nanoseconds.

Run a simulation
================

Choose **scheduled simulation** to coordinate tasks on a shared timeline or to
:doc:`run across processes <processes-and-deployment>`. Remote access requires a host
that serves a ``Simulation`` through ``SimulationServer``. If your application controls
the timing and needs no remote access, you can use **direct simulation**.

.. _isaacsim-libraries-concepts-scheduled:

Scheduled simulation
--------------------

Attach the participants you need to :doc:`Simulation <simulation-runtime>` and choose their
:doc:`engines and providers <engines-and-providers>`. For example, you can run physics at
a fixed rate and trigger a controller when physics publishes a new pose.

.. figure:: ../images/isim_7.0_base_concepts_architecture_runtime.svg
   :alt: Simulation schedules physics, rendering, sensors, and controllers. SimulationServer
         lets other processes join the scheduled simulation. The controller
         reads a pose from World State and queues a command for physics to apply before
         its next step.
   :align: center
   :width: 100%

   The controller reads a published pose and queues a command. Physics applies it before
   its next physics step. Reading the pose again during the same controller activation
   still gives the previous value.

Direct simulation
-----------------

In your own loop, call the :ref:`APIs you need <isaacsim-libraries-concepts-direct-calls>`
and pass the results between them. For example, you can step physics several times,
publish the latest poses to the stage, and then render a single frame.

.. figure:: ../images/isim_7.0_base_concepts_architecture_direct.svg
   :alt: The application calls the physics manager to step physics, StageRenderer to render
         a frame, ImuModel to measure body motion, or DifferentialDriveController to compute
         wheel velocity targets.
   :align: center
   :width: 100%

   Your code supplies the inputs and uses the results. For example, the controller
   computes wheel velocity targets. Your code sends them to the robot.

Run across processes
====================

``RemoteContext`` is the client's connection to a simulation in another process. It uses
the OV Sim World State protocol over gRPC to reach the host's ``SimulationServer``.
The server uses a context such as ``LocalContext`` to access the simulation's data.

If the client authors its own OpenUSD stage, writes affect only that stage until
``finalize()``. A client created with ``stage_free=True`` or with a borrowed OVStage stage
sends data writes to the host from the start. The client can control the run only if the
host enables run commands. See :doc:`processes-and-deployment`.

Prepare a scene
===============

You can :ref:`prepare a USD asset <isaacsim-libraries-concepts-prepare-asset>` without
starting a simulation. Open an existing USD file or use an importer to convert a robot
description such as a URDF file.

Library groups
==============

.. list-table::
   :header-rows: 1
   :widths: 25 75

   * - Group
     - What it supplies
   * - :ref:`isaacsim.common <isaacsim-common-library>`
     - Shared types, logging, math, and profiling. ``isaacsim.common.interfaces`` defines the data,
       participant, and run control interfaces that the other groups implement.
   * - :ref:`isaacsim.usd <isaacsim-usd-library>`
     - Adapters for the two USD runtimes: OpenUSD and OVStage.
   * - :ref:`isaacsim.simulation <isaacsim-simulation>`
     - The ``Simulation`` owner, which schedules participants on an OVStage stage.
   * - :ref:`isaacsim.context <isaacsim-context-library>`
     - Contexts, the objects through which code reads and writes simulation data.
   * - :ref:`isaacsim.client <isaacsim-client-library>`
     - Typed wrappers for prims, physics prims, and materials, which read and write through a
       context.
   * - :ref:`isaacsim.physics <isaacsim-physics-library>`
     - The physics manager for direct stepping, the physics participant, and engine registration.
   * - :ref:`isaacsim.physics_engines <isaacsim-physics-engines-library>`
     - The PhysX and Newton physics engines.
   * - :ref:`isaacsim.rendering <isaacsim-rendering>`
     - ``StageRenderer`` for on-demand rendering, the renderer participant, and the RTX, OpenGL,
       and Vulkan renderer libraries.
   * - :ref:`isaacsim.sensors.participant <isaacsim-sensors-participant-library>`,
       :ref:`isaacsim.sensors.models <isaacsim-sensors-models>`,
       :ref:`isaacsim.sensors.physics <isaacsim-sensors-physics-library>`,
       :ref:`isaacsim.sensors.rendered <isaacsim-sensors-rendered-library>`
     - The sensor participant, sensor models, and the physics and rendered sensor providers.
   * - :ref:`isaacsim.server <isaacsim-server-simulation>`,
       :ref:`isaacsim.protocol <isaacsim-protocol-ovsim>`,
       :ref:`isaacsim.transport <isaacsim-transport-grpc>`
     - The simulation server, the OV Sim World State protocol, and the gRPC transport, which serve a
       simulation to other processes.
   * - :ref:`isaacsim.robot_motion <isaacsim-robot-motion-library>`
     - Robot controllers, policy deployment, and motion generation.
   * - :ref:`isaacsim.asset <isaacsim-asset-library>`
     - Importers, exporters, and transformers for USD assets.
   * - :doc:`isaacsim.viewports </libraries/isaacsim-viewports/index>`,
       :ref:`isaacsim.viewer <isaacsim-viewer>`
     - Viewports for rendered frames and a viewer window, which your code or the app host can use.
   * - :ref:`isaacsim.application <isaacsim-application>`
     - The Python app host, which runs a simulation and serves it over HTTP to browser and
       Electron clients. See :doc:`viewers`.
   * - :ref:`isaacsim.application_runtime <isaacsim-application-runtime>`
     - The Electron runtime for desktop applications.
   * - :ref:`isaacsim.storage <isaacsim-storage-library>`
     - Asset root resolution and SimReady asset retrieval.
   * - :ref:`isaacsim.performance <isaacsim-performance-library>`
     - Benchmarks.

.. _isaacsim-libraries-concepts-architecture-external:

External runtime libraries
==========================

The USD adapters connect to the stage runtimes. Physics, rendering, and sensor libraries use
the external libraries for their selected implementations.

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Library
     - Main users
   * - OVStage
     - ``isaacsim.usd.ovstage``, the simulation, the contexts, the physics engines, the renderer
       participant, the OpenGL and Vulkan renderers, and the sensor participant.
   * - OvPhysX
     - ``isaacsim.physics_engines.physx``.
   * - Newton, OVNewton, MuJoCo Warp, and Warp
     - ``isaacsim.physics_engines.newton``.
   * - OVRTX
     - The renderer participant and the renderer libraries.
   * - OVSensors
     - The ``isaacsim.sensors`` libraries.
   * - OpenUSD
     - ``isaacsim.usd.openusd``, the contexts, and ``isaacsim.asset``.

.. _isaacsim-libraries-concepts-architecture-languages:

API languages
=============

Each module has a public API in one or more of C, C++, and Python. Some Python APIs call native code
through nanobind bindings. Most C++ interfaces report failures as ``Result`` and ``Status`` values,
and most Python APIs raise ``isaacsim.common.exceptions.StatusError``. Each module page gives its
failure rules.

.. _isaacsim-libraries-concepts-architecture-related:

Related pages
=============

* :ref:`Key terms <isaacsim-libraries-key-terms>` defines Isaac Sim libraries and Omniverse libraries.
* :ref:`Use the library APIs <isaacsim-libraries-api-and-build-system>` describes the C, C++, and
  Python APIs.
* :ref:`Find repository code <isaacsim-libraries-repository-structure>` shows where each library is
  in a source checkout.
* :ref:`Common interface concepts <isaacsim-common-interfaces-concepts>` defines the shared
  interfaces.
