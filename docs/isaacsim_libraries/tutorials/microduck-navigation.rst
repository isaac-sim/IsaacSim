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

.. _isaacsim-libraries-tutorial-microduck-navigation:

Simulate the MicroDuck in Isaac Sim
===================================

Run a trained Isaac Lab walking policy in Isaac Sim, or connect Pollen's robot software to the simulated MicroDuck.

.. _isaacsim-libraries-tutorial-microduck-navigation-examples:

.. rubric:: Examples used

.. include:: _examples/microduck-navigation.txt

.. _isaacsim-libraries-tutorial-microduck-navigation-objectives:

Learning objectives
-------------------

* Deploy `MicroDuck <https://github.com/pollen-robotics/microduck>`__ in Isaac Sim.
* Load an Isaac Lab policy artifact and run it in Isaac Sim.
* Use viewport callbacks to set navigation goals for a policy-driven actor.
* Use the robot software from Pollen Robotics, the maker of MicroDuck, to walk, stop, and view the simulated head camera.

.. _isaacsim-libraries-tutorial-microduck-navigation-prerequisites:

Prerequisites
-------------

Use an NVIDIA GPU with an RTX driver for both interactive runs and offscreen tests.

New to Isaac Sim examples? Start with :ref:`Run an example <isaacsim-libraries-run-examples>`. Use the same CLI
workspace throughout this tutorial, or run the source checkout commands from the repository root.

.. _isaacsim-libraries-tutorial-microduck-navigation-policy:

Run a trained walking policy
----------------------------

In this example, you run an Isaac Lab policy trained to walk on flat ground. To see the policy in action,
click a spot on the floor. The navigator plans a route around obstacles and tells the policy how fast to walk and
turn. It restarts the robot if the robot cannot recover from a fall or stalls repeatedly.

Load the policy
^^^^^^^^^^^^^^^

The example derives the observation and action layout from the policy's descriptor and binds it to the robot's joint
order. It runs the bundled ONNX model with Warp-NN:

.. literalinclude:: ../../../../../source/examples/demos/microduck/main.py
   :language: python
   :start-at: bound = bind_policy(
   :end-before: try:
   :dedent: 8

The bundled environment file sets PD drive gains that replace the servo models (BAM) used in training. The example
passes the training solver settings to the MuJoCo solver and authors the contact settings on the stage.

Command the policy
^^^^^^^^^^^^^^^^^^

At each control step, the navigator reads the robot's planar pose and returns a velocity command. The policy turns that
command into joint targets:

.. literalinclude:: ../../../../../source/examples/demos/microduck/main.py
   :language: python
   :start-at: yaw = math.atan2(
   :end-before: if next_goal_at is None and navigator.goal is None:
   :dedent: 16

Set goals from the viewport
^^^^^^^^^^^^^^^^^^^^^^^^^^^

A ``Viewport`` created with ``on_click`` receives the world-space ray under each left click. The example intersects the
ray with the floor and queues the point as a goal:

.. literalinclude:: ../../../../../source/examples/demos/microduck/main.py
   :language: python
   :start-at: def click(
   :end-before: viewer = Viewer(
   :dedent: 8

Use the navigation panel to pick a preset goal or restart the robot.

Run the MicroDuck navigation demo:

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      .. code-block:: console

         isaacsim-cli run demo.microduck.navigation

   .. tab-item:: Source checkout
      :sync: source

      .. tab-set::
         :sync-group: example-platform

         .. tab-item:: Linux
            :sync: linux

            .. code-block:: bash

               ./isaacsim-cli.sh build demo.microduck.navigation
               ./isaacsim-cli.sh run demo.microduck.navigation

         .. tab-item:: Windows
            :sync: windows

            .. code-block:: powershell

               .\isaacsim-cli.bat build demo.microduck.navigation
               .\isaacsim-cli.bat run demo.microduck.navigation

The robot visits the route goals in order. Click the floor or press a goal button to send it somewhere else. Pass
options after ``--``: for example, ``--goals "East bay" Home`` chooses the route, and ``--headless`` runs the route
without a viewer and exits. The video plays at twice real time.

.. image:: ../_static/videos/isim_7.0_base_tut_microduck_navigation.webp
   :alt: MicroDuck walking around props to goals marked by orange rings.
   :width: 800
   :align: center

.. _isaacsim-libraries-tutorial-microduck-navigation-verify:

Verify the workflow
^^^^^^^^^^^^^^^^^^^

Run the example test:

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      .. code-block:: console

         isaacsim-cli test demo.microduck.navigation

   .. tab-item:: Source checkout
      :sync: source

      .. tab-set::
         :sync-group: example-platform

         .. tab-item:: Linux
            :sync: linux

            .. code-block:: bash

               ./isaacsim-cli.sh test demo.microduck.navigation

         .. tab-item:: Windows
            :sync: windows

            .. code-block:: powershell

               .\isaacsim-cli.bat test demo.microduck.navigation

Without physics, the test checks navigator decisions, asset roots, collider footprints, and instance expansion.
It then verifies that props load as static geometry, checks that the robot reaches a goal 0.5 m
from its starting position without falling, and checks the rendered scene.

.. _isaacsim-libraries-tutorial-microduck-navigation-tradeoffs:

Navigation tradeoffs
^^^^^^^^^^^^^^^^^^^^

* You can change the policy, navigator, and scene in one process. This example does not use the robot's own
  software, so an app built for it needs changes to run on the physical robot.
* The servos use PD drives instead of the servo model used in training, so walking speed and balance differ
  from the physical robot.

.. _isaacsim-libraries-tutorial-microduck-robotd:

MicroDuck software-in-the-loop simulation
-----------------------------------------

Software-in-the-loop (SIL) simulation lets developers test control software locally without a physical robot.
On a real MicroDuck, Pollen's control daemon, called ``robotd``, uses sensor readings to run the walking policy
and send commands to the joints. In simulation, Isaac Sim supplies those readings and applies the same commands.

.. image:: ../_static/videos/isim_7.0_base_tut_microduck_robotd.webp
   :alt: MicroDuck turns and walks between colored props, with an inset from the head camera.
   :width: 800
   :align: center

The inset shows the head-camera view. The video plays at twice real time.

.. _isaacsim-libraries-tutorial-microduck-robotd-how:

How the integration works
^^^^^^^^^^^^^^^^^^^^^^^^^

Every 20 ms, ``robotd`` reads joint positions, velocities, and IMU data from Isaac Sim and sends back joint targets.
Newton runs at 200 Hz, so it simulates four physics steps per policy update at 50 Hz.

.. figure:: ../images/isim_7.0_base_tut_microduck_robotd_stack.png
   :alt: The web console connects to mediad over WebRTC. Pollen's software exchanges commands and sensor data
         with the physical robot or Isaac Sim.
   :align: center
   :width: 100%

   The same web console and control software work with both the physical and simulated MicroDuck.

.. _isaacsim-libraries-tutorial-microduck-robotd-prerequisites:

Software-in-the-loop setup
^^^^^^^^^^^^^^^^^^^^^^^^^^

.. note::

   Run Isaac Sim and Pollen's daemons on the same Linux machine. The example listens for body and camera
   connections only on the loopback address (``127.0.0.1``).

* Install Pollen's software as its
  `simulation guide <https://github.com/pollen-robotics/microduck/blob/main/docs/robot/simulation.md>`__ describes,
  with the ``microduck`` and ``microduck_rl`` checkouts in ``~/Pollen``.
* Run ``duck-sim`` once to build and configure the daemons. Shut it down before starting the Isaac Sim example:

  .. code-block:: bash

     cd ~/Pollen/microduck
     scripts/duck-sim
     scripts/duck-sim down

* For the head camera and the console, install GStreamer with the ``webrtcsink`` plugin, then run
  ``cargo build -p mediad`` in ``~/Pollen/microduck``.

.. _isaacsim-libraries-tutorial-microduck-robotd-run:

Connect Pollen's software to Isaac Sim
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

**Terminal 1: Simulation.** Start MicroDuck with the head camera from your Isaac Sim workspace or repository root:

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      .. code-block:: console

         isaacsim-cli run demo.microduck.robotd -- --camera

   .. tab-item:: Source checkout
      :sync: source

      .. code-block:: bash

         ./isaacsim-cli.sh build demo.microduck.robotd
         ./isaacsim-cli.sh run demo.microduck.robotd -- --camera

**Terminal 2: Robot control.** Wait for ``Serving the MicroDuck body`` in terminal 1.
Start ``robotd`` and ``tofd`` with ``--sim`` to connect both services to Isaac Sim on TCP port 7801.
``tofd`` reads an 8x8 grid from the simulated time-of-flight sensor.

.. dropdown:: Terminal 2 commands

   .. code-block:: bash

      cd ~/Pollen/microduck
      export DUCK_RUNTIME_DIR=~/.cache/duck-sim
      S=$DUCK_RUNTIME_DIR
      target/debug/tofd --sim 127.0.0.1:7801 --socket $S/duck-a-tof.sock &
      ORT_DYLIB_PATH="$(find ~/Pollen/microduck_rl/.venv -name 'libonnxruntime.so*' -type f | head -1)" \
          target/debug/robotd --sim 127.0.0.1:7801 --params $S/robotd-duck-a.toml --socket $S/duck.sock

**Terminal 3: Web console.** Start ``mediad`` and its supporting services. With ``--sim-camera``, ``mediad``
receives video on port 7901, streams it to the console over WebRTC, and forwards commands to ``robotd``.
Keep ``360p30`` to match the camera's 640x360 frames at 30 fps.

.. dropdown:: Terminal 3 commands

   .. code-block:: bash

      cd ~/Pollen/microduck
      export DUCK_RUNTIME_DIR=~/.cache/duck-sim
      S=$DUCK_RUNTIME_DIR
      printf '[media]\nquality = "360p30"\n' > $S/mediad-duck-a.toml
      target/debug/configd --socket $S/duck-a-config.sock --state-dir $S/duck-a \
          --simulated sim-duck-a --fake-net --fake-pads &
      MICRODUCK_TELEMETRY=0 target/debug/updaterd --config $S/updater-duck-a.toml --socket $S/duck-a-updater.sock \
          --robot-socket $S/duck.sock --token $S/duck-a/hf-token &
      target/debug/mediad --sim-camera 127.0.0.1:7901 --config $S/mediad-duck-a.toml \
          --robot-socket $S/duck.sock --tof-socket $S/duck-a-tof.sock --config-socket $S/duck-a-config.sock \
          --updater-socket $S/duck-a-updater.sock --token $S/duck-a/hf-token --frame-socket $S/duck-a-frame.sock

.. _isaacsim-libraries-tutorial-microduck-robotd-drive:

Walk MicroDuck
^^^^^^^^^^^^^^

Open Pollen's console at ``http://127.0.0.1:8080`` and select **connect**.

#. Check that the head-camera video plays.
#. Select **enable**. The robot tips during the torque ramp, then the policy brings it back to standing.
#. **Terminal 4: Driving.** Once MicroDuck stands, run ``scripts/duck-sim drive 0.15 0`` from ``~/Pollen/microduck``.
#. When the command ends, find **applied** and **requested** under **telemetry**. Check that **applied** is zero
   but **requested** is not.
#. Select **stop** and confirm. Check that **requested** changes to zero.

After 8 s, ``drive`` stops sending commands. The watchdog brings MicroDuck to a standstill but leaves the last
speed request in place. **stop** clears that request. It is not an emergency stop and does not block new commands.

Without ``mediad``, use ``scripts/duck-sim stand`` to enable the policy before running ``drive``.
Run ``target/debug/robotctl --robot-socket ~/.cache/duck-sim/duck.sock health`` to check the 50 Hz control loop.

Shut down the demo
^^^^^^^^^^^^^^^^^^

Press **Ctrl+C** in each daemon terminal to stop the foreground processes. Run ``kill %1`` in the second terminal
and ``kill %1 %2`` in the third to stop the background processes. Close the viewer.

.. _isaacsim-libraries-tutorial-microduck-robotd-verify:

Verify the body adapter
^^^^^^^^^^^^^^^^^^^^^^^

Run the example test:

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      .. code-block:: console

         isaacsim-cli test demo.microduck.robotd

   .. tab-item:: Source checkout
      :sync: source

      .. tab-set::
         :sync-group: example-platform

         .. tab-item:: Linux
            :sync: linux

            .. code-block:: bash

               ./isaacsim-cli.sh test demo.microduck.robotd

         .. tab-item:: Windows
            :sync: windows

            .. code-block:: powershell

               .\isaacsim-cli.bat test demo.microduck.robotd

The test does not need Pollen's software. Stand-in clients check the body protocol, the held standing pose, joint
tracking after torque on, ToF depth, and camera frames.

.. _isaacsim-libraries-tutorial-microduck-robotd-tradeoffs:

Simulation tradeoffs
^^^^^^^^^^^^^^^^^^^^

* The app uses the same WebRTC interface in simulation and on the physical robot. Test on hardware to confirm
  that the robot behaves as expected.
* The example uses position actuators instead of the servo models used in training. The robot can walk slower than
  commanded. The ToF sensor sees only the floor, and the example does not simulate motor currents.

.. _isaacsim-libraries-tutorial-microduck-navigation-next:

Next steps
----------

See the :ref:`H1 locomotion example <isaacsim-libraries-example-robot_policy.locomotion>` for another policy example.

To see how agents built the MicroDuck scene and trained a walking policy, read `Using AI Agents to Teach Robots
Like MicroDuck to Walk in Simulation
<https://developer.nvidia.com/blog/using-ai-agents-to-teach-robots-like-microduck-to-walk-in-simulation/>`__.

Read Pollen's `simulation design notes
<https://github.com/pollen-robotics/microduck/blob/main/docs/design/simulation.md>`__ for what its simulated robot
models.
