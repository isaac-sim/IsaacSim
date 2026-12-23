.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-application-viewer:
.. _isaacsim-viewer:

Attach a viewer to your simulation
==================================

Use ``isaacsim.viewer.Viewer`` when your Python program already owns its simulation and
you want a window onto it. The viewer shows one or more ``Viewport`` objects in the same Electron or
browser shell that simulation applications use. It owns its desktop process, its HTTP server and
sessions, and the viewport manager that its clients subscribe through. Your program owns simulation
stepping and viewport lifetime.

Install the ``isaacsim-viewer`` package to use this API. It installs the shared application
host, client, and Electron runtime as dependencies. You do not need Node or npm. Import
``Viewport``, ``RenderProductSource``, ``SensorOutputSource``, ``CallbackSource``,
``CameraNavigation``, and ``ViewportFrame`` directly from ``isaacsim.viewports``. For the viewport
and source contracts, see :ref:`isaacsim.viewports.adapters <isaacsim-viewports-adapters>`.

Select the renderer dependencies used by your producer. For OpenGL, install:

.. code-block:: bash

   pip install "isaacsim-viewer[lite-gl]"

Use the ``lite-vk`` extra for Vulkan and the ``full-rtx`` extra for RTX, or install several, such as
``isaacsim-viewer[lite-gl,full-rtx]``.
These extras install renderer dependencies; the producer still selects and drives its renderer.

.. _isaacsim-application-viewer-show-a-viewport:
.. _isaacsim-viewer-show-a-viewport:

Show a viewport
---------------

This example authors a cube, a light, and a camera with a RenderProduct. It renders with the OpenGL
``StageRenderer`` and shows the result in an Electron window until you close it:

.. literalinclude:: snippets/show_viewport.py
   :language: python
   :start-after: # [start-show]
   :end-before: # [end-show]

The loop has two calls:

- ``control()`` applies queued camera input and pane visibility on the producer thread. It returns
  False after the window closes. ``interval`` paces the loop in seconds; the default ``0`` never
  waits.
- ``should_render()`` returns True when a visible client needs a new image, for example at startup,
  after navigation, or after a pane becomes visible. Render when it returns True.

When your loop changes the scene, pass ``scene_changed=True``. Keep your flag set until you render,
because a skipped or failed render leaves the change pending:

.. literalinclude:: snippets/scene_changes.py
   :language: python
   :start-after: # [start-scene-changed]
   :end-before: # [end-scene-changed]

``ready`` becomes True after a client draws its first image. ``needs_render`` reports navigation or
visibility changes since the last observed render, and ``frame_requested`` reports whether a
consumer has room for another image. ``should_render`` combines these checks with pane visibility.
Demand allows one image in flight and one prefetched image, so slow consumers do not create a
backlog. Presentation pacing does not advance physics. If your application needs real-time
catch-up, keep fixed simulation steps and accumulate elapsed time.

Create, control, and close the viewer on the producer thread. Close the viewer before you close the
viewport or its context; the ``with`` statement above does this in the correct order. The
:ref:`direct viewport example <isaacsim-libraries-example-viewer.viewport_direct>` is a complete
version of this program.

.. _isaacsim-application-viewer-browser:
.. _isaacsim-viewer-browser:

Open the viewer in a browser
----------------------------

With ``ViewerConfig(desktop=False)``, the viewer serves the browser client and does not start
Electron. Open ``viewer.url`` in your browser. The URL contains a local access credential, so keep
it secret. A browser-only viewer stays open until your program closes it. When automation waits
for a browser, add a deadline.

Browser display needs CPU pixels, so set ``cpu_readback=True`` on the renderer. See
:ref:`isaacsim-viewer-presentation`.

.. _isaacsim-application-viewer-navigation:
.. _isaacsim-viewer-navigation:

Navigate the camera
-------------------

Pass ``navigation=CameraNavigation(...)`` to ``Viewport`` to let users orbit, pan, zoom, and fly
the camera. Without it, the viewport is read-only and keeps the authored camera pose. The viewer
preserves the producer's resolution, camera pose, and lifecycle. Window resizing scales the image
with letterboxing; it never resizes a RenderProduct. To change the resolution, call
``camera.get_render_products().set_resolutions([width, height])`` on your ``CameraSensor``.

Navigation moves the shared source camera, so every client of that viewport sees the same pose. The
viewport owns the navigation state, and a later viewer continues from it. ``control()`` reads
completed renders before it applies new input, so an older image cannot clear a later gesture. In
scheduled mode, navigation writes through the control participant's simulation view, before later
participants run.

The viewer does not infer picking, selection framing, or simulation commands from an image source.
To receive clicks, pass ``on_click`` to ``Viewport``. For navigation and click details, see
:ref:`isaacsim.viewports.adapters <isaacsim-viewports-adapters>`.

.. _isaacsim-application-viewer-schedule:
.. _isaacsim-viewer-schedule:

Schedule viewer control
-----------------------

When a simulation runs your renderer as a participant, attach ``viewer.control`` before physics,
application control, and the renderer. The simulation then runs control at its own rate, and your
loop only steps the simulation. ``ViewerConfig(rate=RationalRate(...))`` sets the control rate,
independently of the renderer rate. The default is 60 Hz. Frame delivery runs outside the
simulation schedule.

.. literalinclude:: snippets/schedule.py
   :language: python
   :start-after: # [start-schedule]
   :end-before: # [end-schedule]

Start the viewer before you start the simulation. A viewer belongs to one simulation for its
lifetime, and it cannot return to direct mode after you attach its control. After the simulation
starts the attached control, a direct call to it raises ``RuntimeError``. Close the viewer and
viewport before you close the simulation, so that they release the renderer output before the
renderer stops. ``close()`` waits for a running control activation; later activations do nothing.

Scheduling controls simulation time. If your application needs real-time playback, add wall-clock
pacing. To keep the scene navigable while physics is paused, continue to step the simulation and
suspend only the physics participant.

``wait_until_ready(simulation, suspend=("physics",))`` steps just past each control activation
until a client draws, so the window opens on the initial scene. It then resumes the suspended
participants. Owner time stays on the activation grid, so continue from
``simulation.current_time`` rather than from zero. ``hold_until_closed(simulation, suspend=...)``
keeps a finished scene navigable until the window closes. Call both on the owner thread.

.. literalinclude:: snippets/wait_ready.py
   :language: python
   :start-after: # [start-wait-ready]
   :end-before: # [end-wait-ready]

If the owner sleeps between steps, pass ``on_control_submit=wake`` to ``Viewer``. The viewer calls
``wake`` from the HTTP thread when input arrives; the callback must return quickly, and the owner
does the step. The :ref:`orchestrated viewport example
<isaacsim-libraries-example-viewer.viewport_orchestrated>` and the :ref:`USD file viewer example
<isaacsim-libraries-example-viewer.attached_viewer>` use scheduled control.

.. _isaacsim-application-viewer-several-viewports:
.. _isaacsim-viewer-several-viewports:

Show several viewports
----------------------

Pass a list of viewports to show them side by side, for example two cameras of one scene. Each
viewport needs its own RenderProduct and camera and a distinct ``source_id``. ``source_id``
defaults to the RenderVar path, so viewports of different products already differ. All viewports
over a ``RenderProductSource`` must read the same context. One ``StageRenderer`` renders both
products.

.. literalinclude:: snippets/several_viewports.py
   :language: python
   :start-after: # [start-several]
   :end-before: # [end-several]

The viewports open in the panes ``viewport:0``, ``viewport:1``, and so on, in list order. They sit
side by side unless ``ViewerConfig.layout`` arranges them. When ``should_render()`` returns True,
render every viewport over a ``RenderProductSource``, including viewports whose panes are hidden:
``needs_render`` stays True until each of them publishes a new frame.

A viewport over a ``CallbackSource`` shows frames that your application returns from a callback,
such as images from a renderer that it runs itself. It reads no context, has no navigation or output
menu, and never makes ``should_render()`` True. A viewer can show only callback viewports, but the
stage and property panels need a viewport over a ``RenderProductSource``.

Use ``SensorOutputSource`` to display a camera sensor's color output and navigate its camera. The
sensor renders on its own schedule, so you can ignore ``should_render()``. Keep
``SensorOutputSource`` and ``RenderProductSource`` viewports in separate viewers. Otherwise,
``should_render()`` can keep requesting renders while the sensor has no new frame.

If the sensor renders in another process, run the viewer in a process that joined the simulation
with a stage-free ``RemoteContext``. Call ``viewer.control()`` in that process's loop. Closing the
window ends ``control()``. Call ``wait()`` on the joined simulation only if the host accepts run
control commands. See :ref:`isaacsim-viewports-adapters-sensor-output`.

A viewport belongs to one viewer at a time. After that viewer closes, you can pass the viewport to
another viewer. ``viewer.manager`` returns the viewer's viewport manager, for example to add another
frame consumer; it stops when the viewer closes. See the :ref:`multiple viewport example
<isaacsim-libraries-example-viewer.viewport_multiple>` and the :ref:`callback viewport example
<isaacsim-libraries-example-viewer.viewport_callback>`.

.. _isaacsim-application-viewer-outputs:
.. _isaacsim-viewer-outputs:

Switch outputs
--------------

A pane whose product has several outputs, such as color, depth, and normals, shows a menu of them.
When a user selects one, every pane of that viewport switches on the next ``control()`` call. The
viewer shows depth, distance, and normal outputs through a color preview and delivers them as
images, not native textures. OpenGL and Vulkan render only color and ``DistanceToImagePlaneSD``
depth, so use a renderer that publishes every output, such as OVRTX, to switch to normals or other
outputs. See :ref:`isaacsim-viewports-adapters-switch-outputs`.

.. _isaacsim-application-viewer-panels:
.. _isaacsim-viewer-panels:

Choose panels and restrict interaction
--------------------------------------

``ViewerConfig.panels`` selects the panels, and ``ViewerConfig.layout`` arranges them. The default
is ``("viewports",)``. The built-in panels are:

- ``viewports``: the viewport panes. It is necessary.
- ``toolbar``: the left control strip.
- ``stage`` and ``property``: a read-only stage tree and property inspector. See
  :ref:`isaacsim-viewer-stage`.

The ``content`` panel and property edits need an ``AppHost``; the viewer refuses ``content``. For
custom panels, see :ref:`isaacsim-viewer-custom-panels`.

The ``navigation``, ``clicks``, and ``layout_editing`` fields of ``ViewerConfig`` select what
connected users can change. By default, users can navigate the camera, send clicks to
``Viewport(on_click=...)``, and move, resize, close, and open docked panels. To let users watch a
running simulation without changing it, keep navigation and disable the other interactions:

.. literalinclude:: snippets/config.py
   :language: python
   :start-after: # [start-watch]
   :end-before: # [end-watch]

``navigation=False`` holds the camera still but still forwards clicks. The host refuses requests
for disabled interactions, so these settings do not depend on the client hiding its controls. With
``layout_editing=False``, the client shows the declared ``layout`` without drag, resize, close, or
open controls. It does not restore or overwrite a layout that an editable session saved under the
same ``application_id``.

The viewer does not show transform gizmos or viewport selection outlines. Selecting a row in the
stage panel shows its properties but does not highlight the prim in the viewport.

.. _isaacsim-application-viewer-stage:
.. _isaacsim-viewer-stage:

Inspect the stage
-----------------

Add ``"stage"`` and ``"property"`` to ``ViewerConfig.panels`` to browse the prims of the viewport's
context and read their properties and world poses. The context must read simulation data, such as a
``LocalContext`` or a ``Simulation``. The panels are read-only: the viewer refuses property
writes. Reads label each value with the stored type the context names, and with its layout where the
context names none. A read of prims that store one attribute as different text types, such as a token
beside a string on a stage OpenUSD holds, answers ``400 INVALID_ARGUMENT``.

.. literalinclude:: snippets/config.py
   :language: python
   :start-after: # [start-stage]
   :end-before: # [end-stage]

HTTP threads never read your simulation. They queue each read, and ``control()`` runs it on the
producer thread: between your steps in direct mode, or through the activation's simulation view in
scheduled mode. Keep calling ``control()`` while the panels are open; a read that does not run
within five seconds fails. A context without a simulation clock, such as an authoring
``LocalContext``, reports its latest values, dated by ``control()`` calls rather than
simulation time. The panels always report a playing simulation.

.. _isaacsim-application-viewer-capture:
.. _isaacsim-viewer-capture:

Capture without a window
------------------------

For offscreen tests and benchmarks, use ``ViewerConfig(desktop=False)`` and call
``viewer.read_frame()``. It returns a retained ``ViewportFrame``; read its CPU pixels with
``frame.read_pixels()``. A connected browser is not necessary.

- Set ``cpu_readback=True`` on the renderer before you render. Reading a frame never renders.
- Apply input and render before you read. ``read_frame()`` does not run viewer control or step the
  simulation.
- Capture keeps the producer's resolution and pixel values. It does not set ``ready``; only a
  client that draws an image does.
- With several viewports, pass ``read_frame(source_id=...)``. The default is the first viewport.

Call ``read_frame()`` on the owner thread. Closing the viewer releases its capture subscriptions.

.. _isaacsim-application-viewer-custom-panels:
.. _isaacsim-viewer-custom-panels:

Add a custom panel
------------------

Put your panel definitions in ``renderer/index.js`` and register them with ``startViewer``:

.. literalinclude:: snippets/renderer/index.js
   :language: javascript
   :start-at: import { startViewer }

Pass the directory to ``ViewerConfig.renderer`` and select the panel ID from Python:

.. literalinclude:: snippets/custom_panel.py
   :language: python
   :start-after: # [start-custom-panel]
   :end-before: # [end-custom-panel]

Panel definitions, saved layouts, and cleanup use the same contracts as ``startApp``. Custom panels
receive the shared services object, but they can only use services that the viewer supplies.
Registering a panel does not create a data service or a simulation command handler. To connect its
controls to Python, register routes. For installation, see
:ref:`isaacsim-application-client-custom-javascript`. For the panel contract, see :doc:`Panels and
layouts </libraries/isaacsim-application/isaacsim-application-client/panels_and_layouts>`.

.. _isaacsim-application-viewer-routes:
.. _isaacsim-viewer-routes:

Connect a panel to Python
-------------------------

``viewer.router`` returns the viewer's HTTP router. Register application routes before you start
the viewer, so that they are available when clients connect. You can also register them after
startup.

.. literalinclude:: snippets/routes.py
   :language: python
   :start-after: # [start-routes]
   :end-before: # [end-routes]

``Router.add()`` defaults to ``Access.PUBLIC``, which accepts requests without a session. Always
set ``access`` for application routes:

- ``Access.SESSION``: any session.
- ``Access.COMMAND``: a session that can send commands.
- ``Access.AUTHOR``: a session with constructor rights, which only the launch token gives.

Observer and operator sessions can connect without the launch token, so ``Access.SESSION`` and
``Access.COMMAND`` do not prove that the client has it. A secret launch token does not protect
public routes. For the roles, see :ref:`isaacsim-application-host-protocol`.

Handlers run on HTTP request threads. Validate each action, put it in a queue, and apply it in the
loop that owns the simulation. State handlers must return a consistent snapshot that is safe to
read from an HTTP thread.

Registered routes take precedence over the client's static files. A ``prefix=True`` route at ``/``
or ``/app/``, or a route at a client asset path such as ``/index.js``, can hide the viewer's client
assets. Keep application routes in a dedicated namespace such as ``/example/``. The :ref:`custom
panel example <isaacsim-libraries-example-application.custom_panel>` shows authenticated button
requests, a bounded action queue, and feedback that the panel polls.

.. _isaacsim-application-viewer-presentation:
.. _isaacsim-viewer-presentation:

Presentation and frame delivery
-------------------------------

The renderer controls which outputs it publishes; the viewer only reads published frames.

- For an Electron window only, set ``gpu_presentation=True, cpu_readback=False``. Electron imports
  native GPU images through the texture broker.
- For browser display, recording, or ``read_frame()`` pixels, enable ``cpu_readback``.
- When native export is not available, the renderer publishes CPU pixels instead. When a client
  cannot import a native image, it uses CPU images if they are available.

``ViewerConfig.image_codec`` selects the HTTP image codec:

- ``"auto"`` (default): JPEG with PNG fallback.
- ``"jpeg"``: JPEG without PNG fallback.
- ``"png"``: lossless pixels and alpha. This also disables WebRTC.

JPEG and WebRTC are lossy and do not keep alpha.

In ``auto`` transport mode, a supported browser uses WebRTC video when the host URL is not a
loopback address and the video runtime loads. Otherwise, the client uses images or native GPU
presentation, and failed video falls back to images. When video is available, click the transport
chip in the pane's status bar to select **Auto**, **WebRTC**, or the image codec. The chip shows
the active transport, which can differ from your selection after a fallback; select **WebRTC**
again to retry. Auto does not use video over ``localhost``, including SSH tunnels, but the
**WebRTC** selection does. Video needs a direct UDP route to the host, so a TCP-only SSH tunnel
keeps images.

Frame delivery runs on a worker, independently of ``control()`` and rendering. It reads the latest
completed frame, encodes images only when a visible consumer requests one, and shares the encoded
image between panes of the same source. Slow consumers skip obsolete images instead of building a
backlog. The browser polls for images every 33 ms. Native imports wait for GPU completion on the
texture broker thread, so the simulation can continue after render submission. When the viewer
closes, it waits for delivery work to finish.

Delivery logs and retries brief read failures. If reads for one pane fail for a few seconds,
delivery logs an error, stops that pane, and its managed-image route reports ``frame_read_failed``.
Delivery retries a stopped pane every few seconds, and the pane resumes when its output is readable
again. Encoding and programming failures stop all delivery and raise from ``control()`` and the
managed-image route. ``alive`` does not change, and ``read_frame()`` works independently of
delivery failures.

See the :doc:`Python API <isaacsim-viewer/api_python>` for the complete class reference.
