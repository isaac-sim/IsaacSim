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

Attach the shared Electron viewer
=================================

Add ``isaacsim.viewer.Viewer`` to an application that already runs a simulation. Your
application steps physics and publishes transforms. The viewer manages the viewports that
receive the images. Pass a list of viewports to compare camera views side by side.

The examples use the same Electron client for windows, camera controls, and panel layouts.

This tutorial shows the two ways to drive a viewer: direct calls from your loop, and participants
that a simulation schedules. The :doc:`attached viewer guide
</libraries/isaacsim-viewer/index>` is the reference for viewer
configuration, presentation, panels and application routes.

To load and inspect an existing USD stage with selection, properties and gizmos, use the
:ref:`simulation viewer application <isaacsim-app-sim-viewer>` instead.

Run an example
--------------

.. include:: _examples/lite-gl-stage-viewer.txt

You need a graphical desktop to open the viewer window. The examples use
``isaacsim-viewer``, which installs the shared application host, client, and Electron
runtime. Choose the setup that matches your installation.

* **Isaac Sim CLI.** :ref:`Install the CLI <isaacsim-libraries-cli>` and run the commands
  below from your workspace.
* **Source checkout.** :ref:`Build the libraries <isaacsim-libraries-source-guide>`,
  including the :ref:`Electron runtime <isaacsim-application-runtime-build>`. Select an
  example above and follow its **Source checkout** tab. For example, on Linux, run
  ``./isaacsim-cli.sh build EXAMPLE_ID`` and then ``./isaacsim-cli.sh run EXAMPLE_ID``
  from the repository root. Replace ``EXAMPLE_ID`` with the example name.

Start with OpenGL
^^^^^^^^^^^^^^^^^

Open the bundled scene with a static cube and a light. To open your own USD file, append
``--`` and its path to the command.

.. code-block:: bash

   isaacsim-cli run viewer.attached_viewer

Close the window before starting another example. Try the falling cube, compare direct
and scheduled rendering, or display images that your application draws.

.. code-block:: bash

   isaacsim-cli run falling_cube.visualize_simulation
   isaacsim-cli run viewer.viewport_direct
   isaacsim-cli run viewer.viewport_orchestrated
   isaacsim-cli run viewer.viewport_callback

If Electron does not start on Ubuntu, see :ref:`isaacsim-application-runtime-setup`.

Compare OpenGL and RTX (optional)
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

These two runs require an NVIDIA GPU with an RTX driver. The first uses OVRTX in place
of the default OpenGL renderer. The second shows both views side by side.

.. code-block:: bash

   isaacsim-cli run viewer.viewport_orchestrated -- --backend full.rtx
   isaacsim-cli run viewer.viewport_multiple

Connect the producer and viewer
-------------------------------

Author a camera and render product with ``isaacsim.client.prims.sensors.rendered.CameraSensor.define``
before you call ``context.finalize()``. Pass ``provider=`` the ``RENDERER_ID`` of
``isaacsim.rendering.lite.gl``, so the product names the renderer that draws it. The same finalized
``LocalContext`` then supplies the scene to the renderer and to the viewport:

.. code-block:: python

   from isaacsim.viewer import Viewer, ViewerConfig
   from isaacsim.rendering.manager import RendererConfig, StageRenderer
   from isaacsim.rendering.lite.gl import GlConfig
   from isaacsim.viewports import CameraNavigation, RenderProductSource, Viewport

   # context is the finalized LocalContext that authored this scene, with a CameraSensor
   # at /Viewer/Camera; physics is an initialized PhysicsManager for that stage.
   product = "/Viewer/Camera/RenderProduct"
   navigation = CameraNavigation(path="/Viewer/Camera", eye=(-5.2, 3.9, 3.4), target=(0, 0, 0.75))
   config = RendererConfig()
   config.provider_config = GlConfig()
   config.render_products = [product]
   config.gpu_presentation = True
   config.cpu_readback = False
   with (
       StageRenderer(context.stage_id, config) as renderer,
       Viewport(RenderProductSource(context, product), navigation=navigation) as viewport,
       Viewer(viewport, ViewerConfig(title="My simulation")) as viewer,
   ):
       scene_changed = False
       while viewer.control(interval=1 / 60):
           if viewer.ready:
               physics.step(steps=1)
               physics.publish_transforms_to_stage()
               scene_changed = True
           if viewer.should_render(scene_changed):
               renderer.render()
               scene_changed = False

``control()`` applies navigation input before you render, and returns ``False`` after the window
closes. ``should_render()`` combines navigation, pane visibility and your scene changes. The viewer
delivers completed images independently of the loop. Wait for ``ready`` before you advance an
interactive demonstration, so that its initial state is visible.

The context managers close the viewer before its viewport, renderer and context. When the viewer
closes, it releases its subscriptions and desktop process, stops its viewport manager and
unregisters the viewports, which stay open. To look around, drag with the right mouse button. To
fly, hold the right mouse button and use WASD.

Test without a window
---------------------

Set ``ViewerConfig(desktop=False)`` to run without Electron. ``read_frame()`` returns the newest
retained frame through the viewer's viewport manager, without a browser:

.. code-block:: python

   with Viewer(viewport, ViewerConfig(desktop=False)) as viewer:
       viewer.control()
       renderer.render()
       frame = viewer.read_frame()
       pixels = frame.read_pixels()
       print(pixels.shape)  # The RenderProduct resolution, independent of any pane size.

To read pixels, construct the renderer with ``cpu_readback=True``. ``read_frame()`` does not render,
call viewer control or advance the simulation; render or step first, then read. It does not mark an
image as displayed, so headless loops do not wait for ``ready``. These example tests use this
pattern:

.. code-block:: bash

   isaacsim-cli test falling_cube.visualize_simulation:headless
   isaacsim-cli test viewer.viewport_orchestrated:lite_gl

Schedule the viewer alongside other participants
------------------------------------------------

``viewer.control`` is also a participant. Attach it before the renderer, then advance the
simulation. The simulation runs viewer control and rendering, and frame delivery runs independently:

.. code-block:: python

   # context is the finalized local context, and simulation is created on its stage; renderer is an
   # OpenGL or OVRTX renderer participant for /Product.
   try:
       with (
           Viewport(
               RenderProductSource(context, "/Product", render_var="/Product/LdrColor"),
               navigation=CameraNavigation(path="/Camera"),
           ) as viewport,
           Viewer(viewport) as viewer,
       ):
           simulation.attach_participant("viewer_control", viewer.control, position=1)
           simulation.attach_participant("renderer", renderer, position=2)
           while viewer.alive:
               simulation.step(16_666_667)
   finally:
       # The viewer and viewport have closed; now close the simulation and its renderer.
       simulation.close()

A viewer belongs to one simulation. Close the viewer and viewport before the simulation, so that
renderer output is released before the renderer shuts down. Closing the viewer waits for a running
control activation and frame delivery; later activations do nothing. After the simulation starts
the attached ``viewer.control``, a direct call to it raises ``RuntimeError``. Use ``viewer.alive``
to check whether the window is open, and ``read_frame()`` to read retained pixels after a completed
step.

While physics is paused, continue to step control and rendering, and suspend only the physics
participants. ``wait_until_ready()`` and ``hold_until_closed()`` step the simulation for you while
the window opens and after the scene finishes. If the owner sleeps until work arrives, pass
``on_control_submit=wake`` to the ``Viewer`` to wake it for navigation. This callback runs on the
submitting HTTP thread and must not block. The :ref:`orchestrated viewport example
<isaacsim-libraries-example-viewer.viewport_orchestrated>` shows the complete scheduled setup for
both renderers, and ``falling_cube.visualize_simulation`` adds physics and an application
participant.

Next steps
----------

* Compare :doc:`the embedded viewer and the app host <../concepts/viewers>` to choose
  how users interact with your simulation.
* :ref:`Open a scene in the viewer application <isaacsim-app-sim-viewer-open-scene>`
  to explore an existing USD file with selection and property panels.
