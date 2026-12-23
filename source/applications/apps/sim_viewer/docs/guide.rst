.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-app-sim-viewer-guide:

Use Isaac Sim Viewer
====================

Open a USD scene in a desktop window or browser to simulate, inspect, edit, and save it.
The viewer uses OvPhysX for physics and OVRTX, Vulkan, or OpenGL for rendering. It uses the
:ref:`Python host framework <isaacsim-application-host>` and the
:ref:`Electron framework <isaacsim-application-client>`.

.. _isaacsim-app-sim-viewer-open-scene:

Open a scene
------------

The default scene is the local ``host/scenes/falling_cube.usda`` sample. An asset server is not
necessary. With an installed CLI, run ``isaacsim-cli run applications.sim_viewer``. Append
``-- --ui-backend web`` for the browser client. The CLI builds the client and needs no system Node.

From a source checkout, build the libraries with ``./build.sh libraries -r``. Then run one of
these commands from the repository root:

.. code-block:: bash

   # Prepare the viewer's example dependencies once, and again after they change.
   ./isaacsim-cli.sh build applications.sim_viewer
   # Desktop: open the Electron window.
   ./isaacsim-cli.sh run applications.sim_viewer
   # Browser: serve the client and print its URL. Open that URL in a browser.
   ./isaacsim-cli.sh run applications.sim_viewer -- --ui-backend web
   # Desktop, after client source changes: build the client, then open Electron.
   ./tools/pixi.sh run --locked -e build-driver clients-start

To open a different scene, add ``--scene /path/to/scene.usd`` (or set ``SIM_VIEWER_SCENE`` for
``clients-start``). While the viewer runs, use **File > Open Scene…** to show the content browser,
and double-click a scene to open it. The bundled ``host/scenes/pyramid.usda`` sample has 1,015
stacked rigid blocks.

The desktop window opens before the host loads the simulation libraries, and it shows startup
progress while the viewport loads. When you close the window, the host stops, also during startup.

With ``--ui-backend web``, the host prints ``SERVICE_READY`` and a ``client`` URL when it is ready.
That URL contains the launch token that gives the page edit access. Keep it private.

.. _isaacsim-app-sim-viewer-command-line:

Command-line options
--------------------

Pass options after ``--`` in the ``isaacsim-cli.sh run`` command. To list them, add ``--help``.

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Option
     - Effect
   * - ``--scene PATH``
     - USD scene to open. The default is ``host/scenes/falling_cube.usda``.
   * - ``--ui-backend native|web``
     - ``native`` (default) opens the Electron window. ``web`` serves the browser client and opens
       no window.
   * - ``--renderer full.rtx|lite.vk|lite.gl``
     - Default renderer for new viewports and scene render products. The default is ``full.rtx``.
       ``lite.vk`` is offered only where it is built.
   * - ``--preload-renderers NAME [NAME ...]``
     - Also start these renderers with each scene, so a viewport can switch to them without a
       simulation restart.
   * - ``--presentation auto|gpu|http|webrtc``
     - How frames reach the client. See :ref:`isaacsim-app-sim-viewer-presentation`.
   * - ``--image-codec auto|jpeg|png``
     - Codec of image streams. See :ref:`isaacsim-app-sim-viewer-presentation`.
   * - ``--view-resolution WxH``
     - Initial render size of each viewport. The default is ``1280x720``.
   * - ``--viewport-hz HZ``
     - Rate of rendering and physics steps. The default is ``60``.
   * - ``--host ADDRESS``
     - Interface the host binds. It must be ``localhost`` or an IPv4 loopback address. The default
       is ``127.0.0.1``.
   * - ``--port N``
     - HTTP port. The default is ``8214``. ``0`` selects an available port.
   * - ``--content-writes``
     - Let the browser client create, rename, copy, move, and delete files in the content browser.
       The desktop window has this permission by default.
   * - ``--read-only-content``
     - Disable content-browser writes, also in the desktop window.
   * - ``--read-only-stage``
     - Disable property edits, transforms, and **Save As**.
   * - ``--visualizer NAME=URL``
     - Add a web viewer that already runs at an ``http://127.0.0.1`` URL. You can repeat this
       option.
   * - ``--seconds N``
     - Stop the host after ``N`` seconds. The desktop window stays open until you close it.
       Use ``--ui-backend web`` for a timed run without a window. The default (``0``) has no time limit.
   * - ``--serve``
     - Serve the HTTP API. The examples runner adds this option. Add it yourself only when you
       run ``host/host.py`` directly in a prepared environment.
   * - ``--self-test``
     - Open the scene without a window, check a frame (and a pick with OVRTX), then exit.

.. _isaacsim-app-sim-viewer-viewports:

Work with viewports
-------------------

Use **Viewport > New Viewport** to add a pane with its own free camera. Use **Viewport > Viewport
from source…** to add a pane that shows an existing renderer output or a registered visualizer.
Each pane has its own camera, so two Perspective panes navigate independently. Hidden panes do not
render.

Choose a renderer for each viewport from its renderer menu. The options include
``RealTimePathTracing (full.rtx)`` and ``OpenGL (lite.gl)``. You can use different renderers
side by side.

If an option says "(restarts simulation)", the viewer must reopen the scene to start that
renderer. You keep your scene edits and camera poses, but simulation time returns to zero.
If the renderer fails to start, the viewer restores the previous renderers and shows the error
in the viewport.

Switching to a running renderer is immediate. **Stop** closes renderers that no viewport uses.

On Linux x86-64, Linux aarch64, and Windows x86-64, the library build includes the Vulkan
renderer (``isaacsim.rendering.lite.vk``). Select ``Lit (lite.vk)`` in the menu or pass
``--renderer lite.vk`` at startup. Ambient occlusion and sky visibility are off by default.

Vulkan requires a Vulkan 1.3 driver. For MDL materials, it also requires the NVIDIA driver.
The renderer publishes frames in host memory.

Every renderer supports camera navigation and point picks. OVRTX and Vulkan also support
rectangle selection, multiple hits per pick, and orange selection outlines. For the outline and
selection rules, see the
:ref:`shared host selection contract <isaacsim-application-host-selection>`.

``--visualizer debug=http://127.0.0.1:8080`` embeds a web viewer, such as Viser or Rerun, that
already runs. Start its server separately. The viewer does not install the visualizer, and the
embedded page cannot edit the simulation. Applications can register managed debug scenes through
the :ref:`host guide <isaacsim-application-host-heterogeneous-viewports-and-visualizers>`.

The window has two workspaces: **Editing** and **Inspection**. Select one with the workspace
selector. See :doc:`Panels and layouts
</libraries/isaacsim-application/isaacsim-application-client/panels_and_layouts>` for saved layouts
and the reset control.

.. _isaacsim-app-sim-viewer-shared-scene:

Share a scene across viewports and clients
------------------------------------------

The viewer opens any scene without changes to the file. It adds the scene as a sublayer of a small
root layer and copies ``upAxis`` and ``metersPerUnit`` from it. If this metadata is missing or not
valid, the viewer uses Z-up and meters. The viewer keeps its pane cameras and render products under
``/ViewerCameras``. The stage tree hides ``/ViewerCameras`` and ``/Render``, and you cannot edit
prims under them. **Save As** does not export the viewer's scopes.

Several desktop and browser clients can connect to one host. They share the scene, the simulation
controls, and authorized edits. Each client has its own viewports, free-camera poses, selection, and
gizmos. A new client or a new pane does not reset physics. When a client disconnects, or sends no
requests for 60 seconds, the viewer releases its panes.

.. _isaacsim-app-sim-viewer-presentation:

Choose rendering and presentation
---------------------------------

While paused, the viewer renders a new frame when you move the camera, edit the scene, or
pick an object. Simulation time stays fixed. You can check it in the status bar.

``--presentation`` selects how frames reach the client. It is independent of the renderer.

``auto`` (default)
   In Electron, the client tries native GPU textures. It shows the image stream until the imported
   pixels pass validation, and falls back to images if import fails. A browser on the same machine
   uses images. A client that connects through a non-loopback host URL uses WebRTC video first,
   with image fallback.

``gpu``
   Try native GPU textures, with image fallback.

``http``
   Send JPEG or PNG images.

``webrtc``
   Send video in Electron or the browser. The host uses NVENC H.264 when available, or CPU VP8.
   The client must offer VP8 for the CPU fallback.

``auto`` decides from the host URL only, so a LAN address of this machine counts as remote and an
SSH tunnel through ``localhost`` counts as local. To override it, pass ``--presentation http`` or
``--presentation webrtc``, or select a transport in the viewport's status bar. For the shared
presentation rules, see :ref:`isaacsim-viewer-presentation`.

``--image-codec png`` keeps exact RGBA pixels. With ``auto`` or ``gpu`` presentation, it also turns
off GPU textures and automatic video. ``--image-codec jpeg`` uses JPEG for all image streams.

``Host RTT`` in the bottom bar shows the latest status-request round trip in milliseconds, including
host processing and any SSH tunnel or proxy. It does not measure video delivery or input-to-display
latency. A request that takes more than one second shows its wait time.

The host listens only on loopback. Only the edit (constructor) role needs the launch token. For
remote use, connect through an authenticated proxy or tunnel. WebRTC peers also need an ICE media
path to the host. Do not expose the host as a public service.

.. _isaacsim-app-sim-viewer-gpu-presentation:

Use native GPU presentation
---------------------------

Native GPU presentation is available in Electron on Linux. Windows, macOS, browsers, and remote
hosts use images or video. The library build compiles a bridge that transfers DMA-BUF file
descriptors to Electron. To build without it, see :ref:`isaacsim-application-runtime-development`.

On NVIDIA Linux X11 systems, the desktop launcher configures Electron to use ANGLE on EGL and loads
the installed NVIDIA GBM library. It does this only when the NVIDIA driver and libraries are
present. Wayland, other platforms, and explicit graphics-backend options keep their normal
configuration. These settings apply only to Electron, not to the simulation host. To disable this
configuration, set ``ISAACSIM_EGL_PRESENTATION=0``:

.. code-block:: bash

   ISAACSIM_EGL_PRESENTATION=0 ./isaacsim-cli.sh run applications.sim_viewer -- --renderer lite.gl

The CLI ``run`` command and ``clients-start`` apply this configuration. Direct Electron does not.

OpenGL exports textures when the driver supports ``EGL_MESA_image_dma_buf_export``. Vulkan exports
Vulkan images directly on Linux. Electron must be able to import the exported format on its GPU.
The client compares sample pixels before it shows the
native canvas and again after size or layout changes. If import or the comparison fails, the client
keeps the image stream. For OVRTX setup, synchronization, and frame lifetime, see :ref:`renderer GPU
presentation <renderer-local-gpu-presentation>`.

.. _isaacsim-app-sim-viewer-editing:

Edit a scene
------------

Select a prim in the stage tree or the viewport, then edit its properties in the inspector. See
:doc:`Controls <controls>` for the mouse and keyboard bindings, and the :ref:`shared selection and
transform tools <isaacsim-application-client-selection-and-transforms>` for multi-prim editing.

- **While stopped**, an edit changes the authored scene and the runtime state. The next Play or Step
  rebuilds physics from the edited scene, with its collision, mass, and pose changes.
- **During Play or Pause**, an edit changes only the runtime state. Stop or reset discards it.
  Physics can overwrite simulated values on its next step.

The inspector reads attribute names, types, allowed tokens, and schemas from USD, and runtime values
from the simulation. Arrays, matrices, quaternions, transform operation order, and instance proxies
are read-only. During Play or Pause, the inspector refreshes runtime values at 10 Hz and shows a
read-only **Simulation** section. This section shows world position, XYZ rotation in degrees,
scale, linear and angular velocity (in degrees per second), and the world matrix. **Authored
transform** keeps the start values.

Stop the simulation and choose **File > Save As…** to save the authored scene on the host.
Choose a new ``.usd``, ``.usda``, or ``.usdc`` file. The viewer never overwrites a file.

You keep your edits through Play and Stop while the scene is open. Save before opening
another scene. A successful load discards unsaved edits. If the load fails, the current
scene and its edits remain open.

Transform up to 128 selected prims with the viewport handles:

- **While stopped**, a drag authors the start transform. The viewport updates during the drag.
- **During Play or Pause**, a drag holds independent dynamic rigid bodies. Release ends the hold
  with zero velocity, so gravity and contacts continue. Escape restores the captured poses and
  velocities. Live drags do not change the authored start pose. Static and kinematic bodies,
  joints, articulations, and scaling are not available. If one target is not available, the viewer
  disables manipulation for the full selection.
- If a live drag fails to publish runtime state for some bodies, the simulation stops. Reset it to
  continue.

Handles show on calibrated RGB perspective outputs and match the displayed frame. Camera or crop
modes that the overlay does not support hide the handles.

.. _isaacsim-app-sim-viewer-environment:

Configure the desktop launch
----------------------------

A direct Electron launch, including ``clients-start``, reads these variables.
``isaacsim-cli.sh run applications.sim_viewer`` sets the port and host from ``--port`` and
``--host``, and always starts a new host.

``SIM_VIEWER_PORT``
   Host port. The default is ``8214``.

``SIM_VIEWER_HOST``
   Address that Electron uses to connect to its host. The default is ``127.0.0.1``. It does not
   change the address that the host listens on.

``SIM_VIEWER_ATTACH_URL``
   Connect to a running host instead of starting one.

``SIM_VIEWER_ATTACH_TOKEN``
   Launch token of the host at ``SIM_VIEWER_ATTACH_URL``. Supply it to get edit access. When
   Electron starts its own host, it generates a token and does not use this variable.

``SIM_VIEWER_SCENE``
   USD scene to open.

``SIM_VIEWER_HOST_LAUNCH``
   Prepared launch JSON with ``command``, ``launcher``, and ``extraArgs``. It replaces
   ``SIM_VIEWER_PYTHON``, the default launcher, and ``SIM_VIEWER_SCENE``.

``SIM_VIEWER_PYTHON``
   Interpreter that runs the CLI adapter ``source/cli/_run.py`` when ``SIM_VIEWER_HOST_LAUNCH`` is
   not set. Without either variable, Electron uses ``isaacsim-cli.sh`` on Linux or
   ``isaacsim-cli.bat`` through ``cmd.exe`` on Windows.
