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

.. _isaacsim-libraries-tutorial-falling-cube-workflow:

Author, simulate, and visualize a falling cube
==============================================

Build a scene with the Client API. Add rigid-body simulation through OvPhysX. Publish the simulated
transforms to an OpenGL viewport. The three examples form a sequence, but you can run each example
independently.

.. _isaacsim-libraries-tutorial-falling-cube-workflow-objectives:

Learning objectives
-------------------

After you complete this tutorial, you can:

* Author scene objects and transforms through Client.
* Add collision, rigid-body behavior, and gravity without direct USD access.
* Advance OvPhysX at a fixed time step and read measured body state.
* Publish physics transforms to a stage before rendering them with OpenGL.

.. _isaacsim-libraries-tutorial-falling-cube-workflow-prerequisites:

Prerequisites
-------------

* Complete :ref:`Install and run <isaacsim-libraries-installation>`. Continue in the same
  workspace with the CLI environment active, or use the source commands from the checkout root.
* Use a graphical desktop for the interactive visualization. A visible window is not necessary for
  the authoring, simulation, and headless rendering tests.

.. _isaacsim-libraries-tutorial-falling-cube-workflow-examples:

Examples used
-------------

.. include:: _examples/falling-cube-workflow.txt

.. _isaacsim-libraries-tutorial-falling-cube-workflow-author:

Author the scene through Client
-------------------------------

Each example creates its own scene. A *context* gives the program access to the scene and
its objects. Here, ``make_local_context()`` creates the context in the Python process.
Call ``context.create()`` to open an empty stage. Define a ``Cube`` at
``/World/Cube``, set its pose, and close the context to release its resources:

.. literalinclude:: ../../../../../source/examples/series/falling_cube/author_cube/main.py
   :language: python
   :start-at: def main
   :end-before: if __name__

``Cube`` defines the prim and authors its size. ``set_world_poses`` authors the translation without
direct ``pxr`` stage, attribute, or transform operations.

.. dropdown:: Complete authoring program (author_cube/main.py)

   .. literalinclude:: ../../../../../source/examples/series/falling_cube/author_cube/main.py
      :language: python

Run the authoring example:

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      .. code-block:: console
         :name: tutorial-falling-cube-author-cube-installed

         isaacsim-cli run falling_cube.author_cube

   .. tab-item:: Source checkout
      :sync: source

      .. tab-set::
         :sync-group: example-platform

         .. tab-item:: Linux
            :sync: linux

            .. code-block:: bash
               :name: tutorial-falling-cube-author-cube-source

               ./isaacsim-cli.sh build falling_cube.author_cube
               ./isaacsim-cli.sh run falling_cube.author_cube

         .. tab-item:: Windows
            :sync: windows

            .. code-block:: powershell

               .\isaacsim-cli.bat build falling_cube.author_cube
               .\isaacsim-cli.bat run falling_cube.author_cube

Look for ``Authored /World/Cube at (0.0, 0.0, 2.0).`` after the schema registration messages.
This program sets the initial position and exits.

.. _isaacsim-libraries-tutorial-falling-cube-workflow-simulate:

Add and advance physics
-----------------------

The simulation example authors the scene with additional Client objects and prim wrappers.
``GroundPlane`` creates the static support, ``ColliderBody`` adds a collision shape, ``RigidBody``
makes the cube dynamic, and ``PhysxScene`` uses default Earth gravity:

.. literalinclude:: ../../../../../source/examples/series/falling_cube/simulate_cube/main.py
   :language: python
   :start-at: def _author_stage
   :end-before: def _run

A *simulation* schedules work in time steps. Each *participant* performs one part of that work.
Here, the physics participant advances the scene. The control participant runs a Python
generator that observes the cube. Each ``yield`` hands control to the next physics
activation, so it reads the cube height through ``RigidBody`` before and after the scheduled steps:

.. literalinclude:: ../../../../../source/examples/series/falling_cube/simulate_cube/main.py
   :language: python
   :start-at: def _run
   :end-before: def main

One ``LocalContext`` serves the whole example. It authors through OpenUSD until ``finalize()``
moves the stage to OVStage for simulation. The example then attaches a 60 Hz physics participant
and the control participant to an orchestration ``Simulation``, and steps it until the control
participant finishes:

.. literalinclude:: ../../../../../source/examples/series/falling_cube/simulate_cube/main.py
   :language: python
   :start-at: def main()
   :end-at: return initial_height, final_height

Keep the ``isaacsim.physics_engines.physx`` import in the application. The import registers the
engine so the physics participant can select it. During cleanup, close the simulation before the
context. The complete example shows these steps.

.. dropdown:: Complete simulation program (simulate_cube/main.py)

   .. literalinclude:: ../../../../../source/examples/series/falling_cube/simulate_cube/main.py
      :language: python

Run the simulation without a viewport:

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      .. code-block:: console
         :name: tutorial-falling-cube-simulate-cube-installed

         isaacsim-cli run falling_cube.simulate_cube

   .. tab-item:: Source checkout
      :sync: source

      .. tab-set::
         :sync-group: example-platform

         .. tab-item:: Linux
            :sync: linux

            .. code-block:: bash
               :name: tutorial-falling-cube-simulate-cube-source

               ./isaacsim-cli.sh build falling_cube.simulate_cube
               ./isaacsim-cli.sh run falling_cube.simulate_cube

         .. tab-item:: Windows
            :sync: windows

            .. code-block:: powershell

               .\isaacsim-cli.bat build falling_cube.simulate_cube
               .\isaacsim-cli.bat run falling_cube.simulate_cube

Find the line that starts with ``Cube height:``. The height after the arrow should be lower
than the starting height.

.. _isaacsim-libraries-tutorial-falling-cube-workflow-visualize:

Publish and render simulation state
-----------------------------------

The visualization example adds a light and render product. Then it attaches viewer interaction, the
Python task controller, physics, and rendering to one simulation. The viewer delivers completed
images outside this schedule:

.. literalinclude:: ../../../../../source/examples/series/falling_cube/visualize_simulation/main.py
   :language: python
   :start-at: simulation.attach_participant("viewer_control"
   :end-at: simulation.attach_participant("renderer"
   :dedent: 8

The physics participant publishes measured transforms before the renderer runs. The controller reads
the cube's initial and final heights through ``RigidBody(context, ...)`` and yields between physics
steps:

.. literalinclude:: ../../../../../source/examples/series/falling_cube/visualize_simulation/main.py
   :language: python
   :start-at: def _run
   :end-before: def main

The owner loop calls ``simulation.step``. Interactive runs pace the loop at 60 Hz. Headless runs
omit the sleep. After the drop finishes, the task controller and physics are suspended while the
viewer remains available for navigation.

.. dropdown:: Complete visualization program (visualize_simulation/main.py)

   .. literalinclude:: ../../../../../source/examples/series/falling_cube/visualize_simulation/main.py
      :language: python

Run the interactive visualization:

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      .. code-block:: console

         isaacsim-cli run falling_cube.visualize_simulation

   .. tab-item:: Source checkout
      :sync: source

      .. tab-set::
         :sync-group: example-platform

         .. tab-item:: Linux
            :sync: linux

            .. code-block:: bash

               ./isaacsim-cli.sh build falling_cube.visualize_simulation
               ./isaacsim-cli.sh run falling_cube.visualize_simulation

         .. tab-item:: Windows
            :sync: windows

            .. code-block:: powershell

               .\isaacsim-cli.bat build falling_cube.visualize_simulation
               .\isaacsim-cli.bat run falling_cube.visualize_simulation

Watch the cube fall in the viewer. If the window fails to open, check the graphical session
and the GPU selected for OpenGL. To check rendering separately, run the
``falling_cube.visualize_simulation:headless`` test under `Verify the workflow`_.
Look for ``Headless rendering smoke test passed.`` This checks frame changes. Check the
interactive window separately.

Right-drag to look. Hold the right button with **W**, **A**, **S**, **D**, **Q**, and **E** to fly.
Hold **Alt** and drag with the left mouse button to orbit. Scroll to dolly. Close the window to finish.

.. _isaacsim-libraries-tutorial-falling-cube-workflow-newton:

Select Newton for scheduled physics
-----------------------------------

The ``orchestration.falling_cube`` example runs the same falling-cube scene with a physics
participant and a height monitor. Pass ``--engine newton --device cpu`` after ``--`` to run Newton
on the CPU. To use the first CUDA device, pass ``--engine newton --device cuda:0``. The default
engine is OvPhysX, which ignores ``--device``.

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      .. code-block:: console
         :name: tutorial-orchestration-falling-cube-installed

         isaacsim-cli run orchestration.falling_cube -- --engine newton --device cpu

   .. tab-item:: Source checkout
      :sync: source

      .. tab-set::
         :sync-group: example-platform

         .. tab-item:: Linux
            :sync: linux

            .. code-block:: bash
               :name: tutorial-orchestration-falling-cube-source

               ./isaacsim-cli.sh build orchestration.falling_cube
               ./isaacsim-cli.sh run orchestration.falling_cube -- --engine newton --device cpu

         .. tab-item:: Windows
            :sync: windows

            .. code-block:: powershell

               .\isaacsim-cli.bat build orchestration.falling_cube
               .\isaacsim-cli.bat run orchestration.falling_cube -- --engine newton --device cpu

Check that the example reports ``Newton model device: cpu`` and publishes a cube height
near 0.5 m after two seconds. The device comes from the model that stepped the scene.

The example assigns ``NewtonConfig(device=...)`` to ``PhysicsConfig.engine_config``.
``make_physics`` creates a participant that owns the Newton registration. The example then selects
Newton as the active engine for the monitor's Client queries. The example registers the
participant's ``close`` on an ``ExitStack`` first, which releases it if context or simulation setup
fails. You can run the example again in the same process after cleanup. See
:ref:`isaacsim-physics-engines-newton-participant` for the configuration, registration ownership,
and first-run timeout settings.

.. _isaacsim-libraries-tutorial-falling-cube-workflow-verify:

Verify the workflow
-------------------

Run each example's tests:

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      .. code-block:: console

         isaacsim-cli test falling_cube.author_cube
         isaacsim-cli test falling_cube.simulate_cube
         isaacsim-cli test falling_cube.visualize_simulation:headless

   .. tab-item:: Source checkout
      :sync: source

      .. tab-set::
         :sync-group: example-platform

         .. tab-item:: Linux
            :sync: linux

            .. code-block:: bash

               ./isaacsim-cli.sh test falling_cube.author_cube
               ./isaacsim-cli.sh test falling_cube.simulate_cube
               ./isaacsim-cli.sh test falling_cube.visualize_simulation:headless

         .. tab-item:: Windows
            :sync: windows

            .. code-block:: powershell

               .\isaacsim-cli.bat test falling_cube.author_cube
               .\isaacsim-cli.bat test falling_cube.simulate_cube
               .\isaacsim-cli.bat test falling_cube.visualize_simulation:headless

The authoring test verifies that stage creation completes successfully. The simulation test
verifies that the final cube height is lower than its initial height. The headless viewport test
also verifies that OpenGL renders changed frame data after the physics transforms are published.

.. _isaacsim-libraries-tutorial-falling-cube-workflow-tradeoffs:

Tradeoffs
---------

To construct only a stage, use the authoring example. For a headless physics workflow, use the
simulation example. To inspect the result, use the visualization example.

.. _isaacsim-libraries-tutorial-falling-cube-workflow-next:

Next steps
----------

* :doc:`Attach the shared Electron viewer <lite-gl-stage-viewer>` to display a simulation
  from your own application.
* See :doc:`Authoring and runtime <../concepts/authoring-and-runtime>` to understand
  which changes you can make to the scene after the simulation starts.
