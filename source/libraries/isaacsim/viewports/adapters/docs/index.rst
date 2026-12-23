..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

.. _isaacsim-viewports-adapters:

isaacsim.viewports.adapters
===========================

Use ``isaacsim.viewports.adapters`` to connect rendered images and viewers to a viewport manager.
A ``Viewport`` shows the frames of one source:

- ``RenderProductSource(context, product)`` reads a RenderProduct that a renderer publishes into a
  context.
- ``SensorOutputSource(context, product)`` reads the color output that a camera sensor publishes,
  also from another process of the run.
- ``CallbackSource(read)`` shows frames that an application callback returns.

Neither source creates a renderer or a window. The renderer, such as a renderer participant or a
``StageRenderer`` of ``isaacsim.rendering.manager``, publishes the frames. A ``Viewer`` from
``isaacsim.viewer`` shows them. See :ref:`isaacsim-viewer` for windows, browsers, and layouts.

The ``isaacsim.viewports`` package re-exports ``Viewport``, ``CameraNavigation``,
``RenderProductSource``, ``SensorOutputSource``, and ``CallbackSource``, so applications can import
them from either package.

.. _isaacsim-viewports-adapters-render-product:

Show a RenderProduct
--------------------

Author the camera and its RenderProduct with ``isaacsim.client.prims.sensors.rendered.CameraSensor`` before
you call ``context.finalize()``. ``define`` creates the product at ``<camera>/RenderProduct``, with
the requested outputs, such as ``LdrColor`` or ``DistanceToImagePlaneSD``, as child RenderVars. A
RenderProduct's provider token names the renderer that renders it, so pass ``provider=`` the
``RENDERER_ID`` of the renderer that draws the viewport, such as that of
``isaacsim.rendering.lite.gl``; ``define`` otherwise names the RTX renderer. A sensor participant
whose provider has that token also serves the product, but it publishes sensor outputs, which a
``RenderProductSource`` does not show. Show those with a ``SensorOutputSource``
(:ref:`isaacsim-viewports-adapters-sensor-output`):

.. literalinclude:: snippets/render_product.py
   :language: python
   :start-after: # [start-render-product]
   :end-before: # [end-render-product]

The viewport owns its source. Closing the viewport closes the source and waits for running opens
and reads. Close viewports before their borrowed context.

Configure GPU textures and CPU pixels on the renderer. Viewports only read published frames, so
opening or closing a viewport never changes the renderer's output.

By default, a ``RenderProductSource`` shows the first output of the product that clients can
display. A context that does not expose relationships may not expose the product's
``orderedVars``. In that case, pass ``render_var`` explicitly, such as
``"/Viewer/Camera/RenderProduct/LdrColor"``. The source then shows only that output.

.. _isaacsim-viewports-adapters-navigate:

Configure and navigate a camera
-------------------------------

``CameraNavigation`` names the existing camera prim that clients can move, and its initial
world-space ``eye``, ``target``, and ``world_up``. Navigation orbits the target. ``Viewport``
validates that the path matches the camera of the RenderProduct. It does not create or delete prims,
and it does not change lens settings. Omit ``navigation`` to keep the authored pose and disable
navigation, for example for a sensor camera whose pose belongs to the simulation.

Without a viewer, queue gestures with ``viewport.navigate``. Then call ``viewport.flush_camera()``
before rendering:

.. literalinclude:: snippets/navigate.py
   :language: python
   :start-after: # [start-navigate]
   :end-before: # [end-navigate]

Gestures only queue the new pose, and many gestures become one camera write. A scheduled participant
passes its activation view as ``flush_camera(context=view)``. When no pose is pending,
``flush_camera`` does no scene work and returns False. ``navigation_state()`` returns the current
orbit state. The ``navigation`` property keeps the initial configuration.

In a ``Viewer``, ``viewer.control()`` calls ``flush_camera`` before rendering, in direct and
scheduled mode, so it writes the initial pose and the queued navigation of each control call. All
clients of a viewer share the navigation state of each viewport. The viewport keeps this state when
a viewer closes, so a later viewer continues from it. Closing the viewport keeps the camera prim.
:ref:`isaacsim-viewer-show-a-viewport` shows a navigable viewport in a viewer window.

``write_camera_transform(transform)`` writes a row-major world transform directly and moves
navigation to the same pose. The transform must be rigid, without roll, and at least one degree
from the world-up axis. Other transforms raise ``ValueError`` before the write. If the context
cannot read the transform of a camera ancestor, the write fails. It does not assume an identity
transform.

.. _isaacsim-viewports-adapters-click-rays:

Receive click rays
------------------

Pass ``on_click=callback`` together with ``navigation`` to receive the world-space
``callback(origin, direction)`` ray of each viewer click. The call comes from ``navigate``, which
``Viewer`` runs on its control thread. Without a viewer, call
``viewport.navigate({"click": [x, y]})`` with a normalized image point, where ``[0, 0]`` is the
top-left corner. Clicks do not move the camera.

The callback runs after the gestures of the same request are queued, without the viewport lock, so
it can navigate or close the viewport. ``navigate`` raises the callback's exceptions as
``RuntimeError``. Frame delivery waits for the callback, so return quickly. ``Viewport`` reads the
lens once, and rejects ``on_click`` for orthographic cameras, aperture offsets, and
``dataWindowNDC`` crops.

.. _isaacsim-viewports-adapters-sensor-output:

Show a camera sensor's output
-----------------------------

A sensor participant publishes each frame of a camera sensor as sensor output attributes on the
RenderVar (see :ref:`isaacsim-sensors-outputs`). A ``SensorOutputSource`` reads them through its
context, so the viewer can run in another process than the sensor. In a process that joined the
run, pass a stage-free ``RemoteContext``: the viewer then needs no scene. A ``RemoteContext`` that
authored or opened the scene and called ``finalize()`` works too.

.. literalinclude:: snippets/sensor_output.py
   :language: python
   :start-after: # [start-sensor-output]
   :end-before: # [end-sensor-output]

- **Outputs.** The source shows one color output, ``LdrColor`` or ``LdrColorSD``, that is a child of
  the product, by default the first in ``orderedVars`` order. ``describe_render_vars()`` lists the
  others as not selectable, and ``select_render_var`` refuses them. Make another source and
  viewport to show another output. A RenderVar shared by several products is not supported.
- **Frames.** The source reads a frame's pixels only when its identity changes. A frame's
  ``frame_id`` is the sensor's ``frameId``, and its ``capture_id`` is that identity plus one, so the
  first frame is a publication. Publications follow ``frameId``, which a new run or producer on the
  same RenderVar continues; a lower ``frameId``, as from a new RenderVar, starts a new generation.
  Each frame takes its size from the published image, which must be uint8 with four channels.
  Other images, other schemas and malformed frames fail the pane's read. ``read_publication()``,
  which ``viewer.control()`` calls, does not raise for them, so other panes keep running. It reads
  no image, so a valid frame whose image is unusable still counts as published.
- **Invalid frames.** An invalidated frame is not shown: a window keeps the last valid image until
  the next valid frame. A valid frame does not show that its producer is alive. A sensor that
  stopped, was suspended or was disabled leaves its last frame readable, and navigation then has no
  visible effect.
- **The renderer.** Navigation, click rays and camera writes are those of
  ``RenderProductSource``. To follow navigation, the sensor must read the camera's ``omni:xform``.
  A renderer that joined the run declares it in its synced inputs:
  ``make_remote_context(..., sync=[([camera], "omni:xform")])``. The renderer needs nothing else.
  Such a renderer writes each frame to the host as a request, which the host's ``GrpcListener``
  limits to ``maximum_request_bytes``, 64 MiB by default: a 4096 x 4096 color image does not fit.
- **The shared camera.** The first ``viewer.control()`` writes the navigation's initial pose to the
  camera that every reader of the product sees. Navigate a camera dedicated to the viewer, never
  one whose images other consumers use, and navigate it from one viewport.
- **Camera writes.** A viewer that calls ``viewer.control()`` from its own loop writes the camera
  directly, and the renderer sees the pose from the host's next step. The host refuses a second
  direct write of the camera before it advances, as on a paused host. The source then keeps the
  newest pose and writes it again before its next publication read, so ``control()`` does not
  raise. Without a ``Viewer``, call ``viewport.read_publication()`` before each
  ``flush_camera()``, so a refused pose is written again: for this source, ``flush_camera()``
  returning True means the pose was sent, not that the host wrote it.
- **The size of the image** belongs to the product. Panes never resize it.

.. _isaacsim-viewports-adapters-switch-outputs:

Switch outputs
--------------

A ``RenderProductSource``, such as ``viewport.source``, lists the product's outputs in
``render_vars`` and the output it shows in ``render_var``. ``select_render_var(path)`` shows
another output. Open subscriptions read it from their next frame, without reconnecting.

``describe_render_vars()`` reports which outputs a client can display, as one
``RenderVarDescription`` dictionary per output. Color outputs show as they are. Depth, distance, and
normal outputs show through a color preview that ``preview_pixels(frame)`` applies. Other numeric
outputs are listed, but you cannot select them. In an attached ``Viewer``, a pane whose product has
several outputs shows a menu of them.

OpenGL and Vulkan publish only ``LdrColor``, ``LdrColorSD``, and ``DistanceToImagePlaneSD``
outputs. To switch to normals, render with a library that publishes every output, such as RTX.

.. _isaacsim-viewports-adapters-callback:

Show frames from a callback
---------------------------

Use a ``CallbackSource`` for frames that do not come from the context, such as images from a
renderer that the application runs itself. ``read`` returns the newest ``ViewportFrame``, or None
before the first one. The optional ``demand`` callback, a ``DemandCallback``, receives ``visible``,
``width``, and ``height`` keyword arguments when a pane shows, hides, or resizes the viewport. The
viewport manager calls both callbacks from its own threads.

.. literalinclude:: snippets/callback.py
   :language: python
   :start-after: # [start-callback]
   :end-before: # [end-callback]

A callback viewport only displays frames. It needs its own ``source_id``. It does not accept
``navigation`` or ``on_click``, and it has no output menu. No renderer produces its frames, so a
viewer never requests a render for it. The :ref:`callback viewport example
<isaacsim-libraries-example-viewer.viewport_callback>` shows one beside a scene viewport.

.. _isaacsim-viewports-adapters-register:

Register a viewport
-------------------

A ``Viewer`` registers each of its viewports with its viewport manager and unregisters them when it
closes. A viewport belongs to one manager at a time, and no client can display it until it is
registered. ``source_id`` names the viewport's source in that manager. It defaults to the RenderVar
path. Viewports of one manager need different identifiers. ``label`` sets the name that clients
show.

To connect a viewport to your own consumer, call ``viewport.register(manager)``. Before you close
the viewport, call ``stop()`` and then ``wait_stopped()`` on that manager, and close the viewport
only when it returns ``True``. After a timeout, call ``wait_stopped()`` again later.
``viewport.visible`` is True while a consumer requests frames.

.. _isaacsim-viewports-adapters-detect-output:

Detect new output
-----------------

To detect completed output without reading pixels, compare ``viewport.read_publication()`` values.
Each value contains the producer generation and the capture ordinal, so a replacement producer
stays distinct even if it uses the same ordinal again. ``read_capture_id()`` returns only the
ordinal. Inside a scheduled participant, pass ``context=view`` to ``read_publication`` or
``read_capture_id`` to follow its ordered simulation view. Before the first publication, they
return ``(0, 0)`` and ``0``. For a ``CallbackSource``, they report the newest frame that the
callback returned. They raise ``RuntimeError`` once the viewport is closed.

.. _isaacsim-viewports-adapters-lower-level:

Lower-level adapters
--------------------

``Viewport`` uses these classes. Use them directly when you register sources with a
``ViewportManager`` yourself:

- ``ContextOutput(context, render_var, product)`` reads the frames that a renderer publishes into a
  context, without importing a renderer.
- ``RendererOutput(read, *, demand=None, memory="cpu")`` makes a viewport connection from
  application callbacks. Its static ``describe_preview`` and ``preview_pixels`` methods convert
  depth, distance, and normal outputs for display.
- ``CameraOutput(output, camera_for_frame)`` adds the ``CameraSnapshot`` of each capture to the
  frames of another output.
- ``EmbeddedVisualizer(url)`` is a visualizer backend that describes an existing loopback HTTP
  viewer. It does not start a server. Pass ``replace_scene`` to forward debug objects to the
  viewer.
- ``GizmoOverlay(visualizers, scene)`` draws translation handles over captured images and turns
  pointer events into visualizer edits. It draws a handle for each object of the visualizer's
  scene at the ``[x, y, z]`` position in its ``value``. The position is in normalized screen
  coordinates when the object's ``space`` is ``"screen"``, and in world coordinates otherwise.

A callback argument that is not callable raises ``TypeError``. The C++ classes have the same names
in the ``isaacsim::viewports::adapters`` namespace; see
:ref:`isaacsim-libraries-isaacsim-viewports-adapters-api-cpp`.

.. _isaacsim-viewports-adapters-camera-output:

Attach cameras to frames
~~~~~~~~~~~~~~~~~~~~~~~~

``CameraOutput`` calls ``camera_for_frame`` with each frame that the wrapped output reads, and
attaches the ``CameraSnapshot`` it returns. Return the calibration of that exact capture, or None
when it is unknown:

.. literalinclude:: snippets/camera_output.py
   :language: python
   :start-after: # [start-camera-output]
   :end-before: # [end-camera-output]

.. _isaacsim-viewports-adapters-gizmo-overlay:

Drag translation handles
~~~~~~~~~~~~~~~~~~~~~~~~

A ``GizmoOverlay`` draws the objects of one visualizer scene over captured images. ``compose``
returns a copy of the image with the handles drawn. Screen-space objects use normalized image
coordinates. World-space objects need the frame's camera, and frames without one omit them.
``pointer`` takes ``"down"``, ``"move"``, ``"up"``, or ``"cancel"`` with normalized coordinates and
returns whether navigation should ignore the event. Other event names raise ``ValueError``:

.. literalinclude:: snippets/gizmo_overlay.py
   :language: python
   :start-after: # [start-overlay]
   :end-before: # [end-overlay]

A ``"down"`` within 12 pixels of a handle drawn by the last ``compose`` begins a visualizer edit.
``"move"`` updates its private preview, and ``"up"`` commits it through the visualizer manager's
property writer. Dragging a world-space handle keeps its initial clip depth. Handles are not hidden
by scene depth.

.. toctree::
   :maxdepth: 1

   api_python
   api_cpp
