.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-application-host-guide:

Build an application host
=========================

Use the application host to run a simulation and expose it to desktop or browser clients over HTTP.
It supplies the protocol that :ref:`@isaacsim/application <isaacsim-application-client>` uses.
The host uses the standalone simulation, rendering, and viewport libraries, including their native
dependencies and Python bindings. See :ref:`Isaac Sim Viewer <isaacsim-app-sim-viewer>` for an
application built on it. To show viewports of a simulation that your own program steps, use the
:doc:`attached viewer </libraries/isaacsim-viewer/index>` instead.

.. _isaacsim-application-host-writing-an-app:

Start a host
------------

Install :ref:`the application package <isaacsim-application-install-and-use>` in your Python
environment first. This complete example starts a CPU-only world with a cube and serves the HTTP API
on an available loopback port. It does not create a renderer or a desktop window.

Save it as ``host.py``. Run ``python host.py``:

.. literalinclude:: snippets/start_host.py
   :language: python
   :start-after: # [start-host]
   :end-before: # [end-host]

The script prints ``{"ok": true}`` for ``/health``. ``scene`` identifies the world in reports; this
example supplies its layer as text and does not read that path. The context manager starts the host
on entry. On exit, it stops the server and closes the world. The host calls ``open_world`` again
each time it needs a new world, for example for a reset. Pass ``wake`` to ``on_capture_submit`` so
that queued edits wake the simulation loop while it is paused.

.. _isaacsim-application-host-configure-app:

Add your scene, renderer, and client
------------------------------------

Change the world opener of the example:

1. Replace ``ROOT_LAYER`` with your scene text or loader. Use
   ``World.open(prepare_local_context=...)`` to configure the finalized local context
   before orchestration and participant construction. An authoring application can replay
   validated edits there before a new run.
2. Supply ``World.open(participants=...)`` to create your physics and renderer participants as
   ``NativeParticipant`` values. Place fixed-rate physics at ``PipelinePositions.physics`` with
   ``simulation=True`` and the renderer at ``PipelinePositions.renderer``. A scene with time-sampled
   USD animation also places ``isaacsim.usd.ovstage.make_usd_animation`` at
   ``PipelinePositions.animation`` with ``simulation=True``. Import
   ``isaacsim.rendering.full.rtx`` before you create the first stage to register its schemas.
3. Pass viewport specifications that match your cameras and RenderProducts to
   ``AppHost(viewports=...)``. Give each viewport its own camera and RenderProduct; the host refuses
   specifications that share one. After ``World.open`` returns, call
   ``attach_viewports(world, renderers={RendererMode(renderer, mode): participant},
   viewport_specs=...)`` for renderer outputs, picking, and viewport lifecycle. Use a mode the host
   offers: one of ``renderer_modes`` or, on a host without them, the default mode of its renderer
   (``OpenGL`` for OpenGL, ``RealTimePathTracing`` for OVRTX). For client-created panes, also supply
   ``AppHost(viewport_factory=...)`` and pass ``viewport_template`` to ``attach_viewports``.
4. For scene editing, call ``attach_editing(world, authoring=..., wake=wake)`` to install authoring
   and transform manipulation. Reuse the scene's ``AuthoringSession`` across worlds so that edits
   survive a reset. Call ``attach_inspection(world, wake=wake)`` for live property snapshots. It
   finds the rigid bodies in the world and samples their physics poses and velocities. Pass
   ``body_paths`` to select the bodies; an empty iterable disables velocity sampling.
5. Serve your client files through ``AppHost(client_roots=...)``, or launch a desktop client with
   :ref:`the client guide <isaacsim-application-client>`.

Attach viewports, editing, and inspection in any order, before the world starts serving. Editing
overlays start when both viewports and editing are attached. The host reports unattached services
as unavailable. In a source checkout,
``source/applications/apps/sim_viewer/host/sim_viewer/scene.py`` contains a complete opener, and
``source/applications/apps/sim_viewer/host/sim_viewer/app.py`` contains a complete host.

.. _isaacsim-application-host-desktop-launch:

Launch from the desktop shell
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

A host that the Electron shell starts must accept the shell's arguments. The shell passes
``--serve --port N --ui-backend web``. Add the host options to your parser with
``add_host_arguments(parser)``: ``--serve``, ``--host``, ``--port``, ``--ui-backend``, and
``--seconds``. ``AppHost`` reads the launch token from ``ISAACSIM_APP_TOKEN``
(``LAUNCH_TOKEN_VARIABLE``) when you do not pass ``token``.

When the host is ready, print and flush ``SERVICE_READY``, for example with
``host.serve(on_listening=lambda: print("SERVICE_READY", flush=True))``. ``AppHost`` prints
``STARTUP <phase> <seconds>`` progress lines for the phases ``runtime``, ``service``, ``scene``,
``world``, and ``first_frame``. Call ``host.mark(phase)`` to add a phase. ``serve`` stops the host
on ``SIGTERM``, which the shell sends when it quits, and on Ctrl+C. It returns ``128 + SIGTERM``
(143) after ``SIGTERM``, ``128 + SIGINT`` (130) after Ctrl+C, and zero after the time limit.

Extend the host
~~~~~~~~~~~~~~~

Before you start the host, register application routes with ``host.router.add``. Give each route an
``Access`` requirement: ``PUBLIC``, ``SESSION``, ``COMMAND`` (an operator or constructor), or
``AUTHOR`` (a constructor). ``Router.add`` uses ``PUBLIC`` by default, so set ``access`` on each
application route. Register internal command handlers with ``host.inbox.register``. Add ``/state``
fields with ``host.add_state``.

Serve a read-only scene
~~~~~~~~~~~~~~~~~~~~~~~

A headless application can attach editing without a renderer. A read-only viewer can attach
viewports and inspection without an ``AuthoringSession`` or editing workers. Set
``AppHost(stage_writes=False, content_writes=False)`` to refuse stage and content edits. The host
then reports ``capabilities.stage_writes: false`` and marks all property metadata as read-only.
The client disables property and visibility controls and does not let you unlock or move bound
scene cameras. Selection and navigation of each viewport's spectator camera stay available. See
the :ref:`scene inspector example <isaacsim-libraries-example-application.scene_inspector>` for a
complete application.

Switch renderers per viewport
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

To let each viewport select its renderer while the host runs, list the render modes in
``AppHost(renderer_modes=...)``. Each ``RendererMode(renderer, mode)`` names a renderer and one of
its modes; a renderer can offer several. The first offered mode of ``renderer_name`` is the
default: it renders new viewports and the scene's own RenderProducts.

The host then opens every world with ``open_world(scene, wake, renderer_plan=plan)``. The
``RendererPlan`` lists the modes to open, the default first, and assigns each viewport product to
its mode. The opener creates one renderer participant per mode, each at its own position from
``PipelinePositions.renderer``, gives each the products that the plan assigns to it, and passes
them to ``attach_viewports(world, renderers={mode: participant}, renderer_plan=plan)``. Without
``renderer_modes``, the host calls ``open_world(scene, wake)`` and viewports cannot switch.

An operator or constructor sends ``POST /renderer?view=N`` with ``{"mode": ...}`` to switch one
viewport. Add ``"renderer"`` when two renderers offer a mode with the same name. The renderer block
in the response and in ``GET /renderer`` reports the switch:

- If the world already runs that mode, the viewport's product moves to that renderer between two
  frames, and the simulation keeps running. ``phase`` is ``preparing``.
- Otherwise, the host reopens the current scene with that mode added. ``phase`` is ``loading``.
  The world is replaced as for a reset, so simulation time restarts for every viewport, and the
  opener must keep the scene's edits.
- If the new plan does not open or does not render its first frame, the host reopens the scene with
  each viewport on its previous mode, or on the mode it was moving to in the open world. The
  ``error`` field of the switching viewport reports the failure.

Each entry in ``modes`` reports ``loaded``: whether the current world runs that mode. Resets keep
the mode of each viewport and close renderers that no viewport uses. Pass
``preload_renderer_modes`` to open modes in every world, so that a switch to them never reopens the
world. A scene camera's authored RenderProduct always renders with the default renderer, with the
settings that renderer runs with.

You can include settings in a renderer mode, for example ``RendererMode("lite.vk", "Diffuse",
settings=VkConfig(...))``. When the world opens, the opener applies the settings to the
participant it creates for that mode.

Modes with settings for the same renderer share a participant. A plan can open at most one of
these modes, but all report ``loaded`` while any one runs.

If you switch one viewport to another of these modes, **all viewports that use the participant
switch together**. Between frames, the host calls ``set_provider_config()`` on the running
participant. During the change, ``phase`` is ``preparing``. When a new world opens, it uses the
current settings for those viewports.

.. _isaacsim-application-host-protocol:

Connect clients
---------------

The host binds only an IPv4 loopback address or ``localhost``. ``AppHost`` and ``HttpServer`` raise
``ValueError`` for any other interface, and ``OSError`` with ``errno.EADDRINUSE`` for a busy port.
The host refuses a request whose ``Host`` header is not a loopback name, to prevent DNS rebinding.
Every POST must have ``Content-Type: application/json``. The host refuses a POST or a CORS preflight
(``OPTIONS``) with ``403`` when its ``Origin`` header is not one of these origins:

- ``app://renderer``.
- An origin in ``ISAACSIM_APP_ALLOWED_ORIGINS`` (comma-separated).
- The host's own page through a loopback name.

The host runs a GET from any origin, but it sends CORS headers only to these origins. As a result,
a browser does not give the response to a page from another origin.

Errors are ``{"code", "message", "details"}`` with a matching HTTP status.

Sessions and roles
~~~~~~~~~~~~~~~~~~

A client sends ``POST /connect`` with ``{"role": ..., "token": ..., "needs": [...]}``. All fields
are optional; the default role is ``observer``. The host returns ``201`` with ``session_id``,
``role``, and ``capabilities``. A need the host cannot meet (``viewport``, ``commands``,
``history``, or ``encoding:<name>``) returns ``409 need_unavailable``. The host has three roles:

- An *observer* reads, navigates its own viewports, and picks.
- An *operator* also controls playback and switches renderers.
- A *constructor* also edits the stage, switches scenes, and writes files.

A constructor connection must supply the host's per-launch token (``AppHost.token``, or the
supplied token). The Electron shell generates the token, starts the host, and passes the token in
``ISAACSIM_APP_TOKEN``. A browser page receives the token in its URL (``?token=``). As a result,
another local process that finds the port cannot author.

Pass ``?session=<id>`` on every request that needs a session. Pass it to ``/state`` and
``/capabilities`` to get client-local view numbers, camera bindings, and streams. Anonymous reads
report simulation state and discovery without another client's UI state. Layout and panel state
stay in the client.

Each request with a session renews its lease. ``POST /disconnect`` releases the session's
subscriptions, media peers, camera state, and selection. The host releases sessions that are idle
for 60 seconds in the same way. A new connection starts with new UI state.

.. _isaacsim-application-host-routes:

Route reference
~~~~~~~~~~~~~~~

*Session* means any session. *Operator* means an operator or constructor session.
*Constructor* means a constructor session. *Public* routes accept an optional session.

.. list-table:: AppHost routes
   :header-rows: 1
   :widths: 45 15 40

   * - Route
     - Access
     - Purpose
   * - ``GET /health``
     - Public
     - Health check. Returns ``{"ok": true}``.
   * - ``GET /capabilities``, ``GET /state``
     - Public
     - Host capabilities, and run state with ``views``, ``data_api``, and ``streams``.
   * - ``POST /connect``, ``POST /disconnect``
     - Public, Session
     - Open or close a session.
   * - ``GET /simulations``, ``GET /simulations/{id}``
     - Public
     - :ref:`Discover and read the execution <isaacsim-application-host-ov-sim-control-http-operations>`.
   * - ``POST /simulations/{id}:{pause,resume,step,stop}``
     - Operator
     - Control playback.
   * - ``POST /simulations/{id}/world-state:{read,read-simulation-time}``
     - Public
     - :ref:`Read simulation data <isaacsim-application-host-ov-sim-data-http-operations>`.
   * - ``POST /simulations/{id}/world-state:write``
     - Session
     - Write properties (constructor) or navigate the session's own camera.
   * - ``GET /prim/metadata?path=...``
     - Public
     - Editor descriptions of the attributes that all given prims share, and ``simulation_id``.
   * - ``POST /prim/inspection``
     - Session
     - Derived world poses and live physics velocities. Body ``{generation, paths, refresh?}``.
   * - ``GET /prim/command?id=...&generation=...&source=...``
     - Constructor
     - Receipt of a property command. ``source`` is ``external`` or ``capture`` (default).
   * - ``GET /editing?path=...``
     - Public
     - :ref:`Editing capabilities <isaacsim-application-host-editing-capabilities>` of a
       selection.
   * - ``POST /manipulation``, ``GET /manipulation/command``
     - Constructor
     - :ref:`Transform gestures <isaacsim-application-host-authoring-commands>` and receipts.
   * - ``POST /authoring``, ``GET /authoring/command``
     - Constructor
     - Save the scene's edits, and receipts.
   * - ``POST /scene``
     - Constructor
     - Open another scene: ``{"path": ...}``. Returns ``202``, or ``409`` while a world is being
       replaced.
   * - ``GET /roots``, ``GET /browse?path=...``
     - Public
     - Content browser roots and directory listings (``show_hidden``, ``dirs_only``).
   * - ``POST /content/{mkdir,rename,delete,copy,move}``
     - Constructor
     - Content browser writes. Returns ``503`` with ``content_writes=False``.
   * - ``GET /viewport-sources``
     - Public
     - Viewport sources that clients can open.
   * - ``GET /managed-viewports``, ``POST /managed-viewports/{open,...}``
     - Session
     - :ref:`Viewport subscriptions <isaacsim-application-host-heterogeneous-viewports-and-visualizers>`.
   * - ``GET /visualizer``, ``POST /visualizer/{put,...}``
     - Session, Constructor
     - Debug objects and their edits.
   * - ``GET /viewport``, ``POST /viewport``
     - Session
     - Render size, renderer, and cameras of ``?view=N``; ``{"camera": path | null}`` binds a
       camera.
   * - ``POST /pick``, ``POST /selection``
     - Session
     - Pick prims in a view, and replace the session's selection (``{"paths": [...]}``).
   * - ``GET /renderer``, ``POST /renderer``
     - Session, Operator
     - Read or switch the renderer of a view.
   * - ``GET /rendervars``, ``POST /rendervars``
     - Session
     - List and select the displayed RenderVar (``{"result_id": ...}``).
   * - ``GET /streams``, ``GET /frame``, ``GET /stream``
     - Session
     - :ref:`Image delivery <isaacsim-application-host-deliver-frames>`.
   * - ``GET /presentation/stats``, ``POST /presentation/{offer,close}``,
       ``POST /presentation/gpu/{open,close}``
     - Session
     - :ref:`WebRTC and native GPU presentation
       <isaacsim-application-host-deliver-frames>`, when available.

The routes from ``/viewport`` to ``/presentation`` exist only on a host with ``viewports`` or a
``viewport_factory``. The client uses
``source/libraries/isaacsim/application/client/renderer/api.ts`` and
``source/libraries/isaacsim/application/client/renderer/host-client.ts`` for requests, and
``source/libraries/isaacsim/application/client/renderer/panes/viewport-stream.ts`` for streaming.

.. _isaacsim-application-host-selection:

Share selection across clients
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Each session owns its selection. Stage-tree highlighting, property inspection, and gizmos use the
selection of each client. OVRTX and Vulkan draw orange outlines that show the union of the
selected paths of all clients in every rendered view, including authored sensor outputs. When a client clears its
selection or disconnects, only its contribution disappears. All active products render in one
batch, because alternating selection batches would discard OVRTX sensor rendering history. OpenGL
has no rendered outlines.

Each client's gizmo uses its selected prim and the calibration that matches the image. Inactive
viewer products skip calibration.

The host keeps selections on a reset of the same scene and clears them when a different scene
opens. Selecting a scene camera changes only the binding of that client. If you unlock and move
that camera, you edit the shared scene. For this edit, you must have authoring rights.

.. _isaacsim-application-host-heterogeneous-viewports-and-visualizers:

Add viewports and visualizers
-----------------------------

``AppHost`` uses the standalone ``isaacsim-viewports`` distribution:

- ``AppHost.viewport_manager`` is the ``ViewportManager``. It owns source registration and
  viewport subscriptions.
- ``AppHost.visualizers`` is the ``VisualizerManager``. It owns debug objects, backend adapters,
  and edit transactions.
- ``AppHost.viewports`` is the ``ViewportSet`` of renderer viewports, or ``None`` without
  ``viewports`` and ``viewport_factory``.

See :doc:`the viewports library </libraries/isaacsim-viewports/index>` and
:doc:`the viewport manager </libraries/isaacsim-viewports/isaacsim-viewports-manager/index>` for
shared connections, demand, subscription leases, and adapters. See
:ref:`the visualizers library <isaacsim-viewports-visualizers>` for debug objects and edit
transactions. The supported renderers are OVRTX, OpenGL, and Vulkan; see
:ref:`isaacsim-rendering-compare` for what each one supports.

Renderer viewports
~~~~~~~~~~~~~~~~~~

Supply ``AppHost(viewport_factory=...)`` to allocate a unique camera and product specification for
each renderer pane. ``attach_viewports(viewport_template=...)`` gives the world
``create_viewport`` and ``remove_viewport`` hooks. They clone the template's ``Camera`` and
``Product`` children and publish them through the capture participant. Each open operation
allocates an independent output, so one client can have several Perspective panes. ``/connect``
allocates no viewport resources, and ``/capabilities`` reports ``view_capacity: null``.

Without a ``viewport_factory``, the static specifications stay available through
``AppHost.viewports``, but ``/capabilities`` reports ``view_capacity: 0`` and discovery does not
advertise a renderer source. When a pane closes, the host removes its source, publisher, media
peers, and runtime camera and product. The host does not rebuild the world.

Visible panes activate their renderer output. Pane sizes only scale the displayed image; they never
change a RenderProduct's authored ``resolution``. Inactive slots publish no stream.

If you write a client, poll ``GET /managed-viewports`` while it has open panes, including while a
scene or renderer loads. This renews the session's viewport subscriptions. A pane expires after
60 seconds without renewal, even if the client keeps polling simulation state.

Visualizers
~~~~~~~~~~~

Before you start the host, register an existing local viewer:

.. literalinclude:: snippets/visualizers.py
   :language: python
   :start-after: # [start-visualizer]
   :end-before: # [end-visualizer]

This embeds the viewer's own UI. It does not install its SDK, start its server, or translate
managed objects into its scene. To forward managed objects, pass ``replace_scene`` and ``close``
callbacks to ``EmbeddedVisualizer`` or supply a ``VisualizerBackend``.

``bind_property(name, object_id, path=..., attribute=...)`` maps an object's ``value`` to a
simulation property. On a host with ``stage_writes=True``, a commit of a bound object writes that
property with a generation check. After a scene reload, bind the properties again. See
:ref:`property bindings <isaacsim-viewports-visualizers-bind>`.

The visualizer routes are:

.. list-table:: Viewport and visualizer routes
   :header-rows: 1
   :widths: 40 15 45

   * - Route
     - Access
     - Body and purpose
   * - ``GET /viewport-sources``
     - Public
     - Output ids, labels, provider capabilities, and declared clock identity.
   * - ``GET /managed-viewports``
     - Session
     - List and renew the session's own subscriptions.
   * - ``POST /managed-viewports/open``
     - Session
     - ``{source, id?}``. A client-supplied ``id`` makes retries idempotent.
   * - ``POST /managed-viewports/update``
     - Session
     - ``{id, visible, width, height}`` for an owned subscription.
   * - ``POST /managed-viewports/close``
     - Session
     - ``{id}`` for an owned subscription.
   * - ``POST /managed-viewports/pick``
     - Session
     - ``{id, request}``. Pick in an owned subscription.
   * - ``POST /managed-viewports/picking-capabilities``
     - Session
     - ``{id}``. Supported pick operations of an owned subscription.
   * - ``GET /visualizer?name=...``
     - Session
     - The authoritative debug objects and revision.
   * - ``POST /visualizer/put``, ``/visualizer/remove``
     - Constructor
     - ``{name, object, value}`` or ``{name, object}``.
   * - ``POST /visualizer/begin``
     - Constructor
     - ``{name, object}``. Returns ``{"edit": id}``.
   * - ``POST /visualizer/update``, ``/commit``, ``/cancel``
     - Constructor
     - ``{name, edit, value}`` for updates; ``{name, edit}`` otherwise.

External iframes receive neither the session nor the application's authoring token. A trusted
client presenter can use ``api.editVisualizer`` to forward authorized interactions. An arbitrary
iframe message does not authorize scene edits.

Client presentation
~~~~~~~~~~~~~~~~~~~

The built-in presentation descriptors are ``{type: "renderer", renderer: "full.rtx" | "lite.vk" |
"lite.gl", view: N}``, ``{type: "image", url: ...}``, and ``{type: "embedded", url: ...}``. Image URLs must serve
images that browsers can display. Media URLs must be ``http://127.0.0.1`` URLs. Embedded viewers
run in sandboxed iframes on a different origin from the application. Trusted application
JavaScript can register more presenters with ``registerViewportPresenter``.

The viewer draws the calibrated gizmo handles of the authoring library over the displayed frame.
Depth-aware compositing and camera or time synchronization across sources are not available.

.. _isaacsim-application-host-ov-sim-control-http-operations:

Control the simulation
----------------------

The host implements discovery, status, pause, and resume from the OV Sim Control Plane REST API v2
for its current execution. It does not implement creation, deletion, execution history, or
component results, and it does not serve an OpenAPI document. Step and Stop are host extensions.

.. list-table:: Simulation control operations
   :header-rows: 1
   :widths: 40 60

   * - Endpoint
     - Behavior
   * - ``GET /simulations``
     - List the current execution. Supports ``status``, ``limit`` (1--100, default 10), and
       ``offset`` (default 0). ``total`` counts matches before pagination.
   * - ``GET /simulations/{id}``
     - Read the status and UTC lifecycle timestamps. A failed execution includes a host error
       record.
   * - ``POST /simulations/{id}:pause``
     - Finish the current host step, suspend simulation participants, and cancel pending steps.
       Returns an empty ``204``.
   * - ``POST /simulations/{id}:resume``
     - Resume simulation participants and paced playback. Returns an empty ``204``. Resuming a
       running execution has no effect.
   * - ``POST /simulations/{id}:step``
     - Host extension. Schedule ``count`` simulation frames (1--1000, default 1) and keep playback
       paused. Returns an empty ``202``.
   * - ``POST /simulations/{id}:stop``
     - Host extension. Open a new world from the current scene, at time zero with playback
       stopped. Returns an empty ``202``.

The collection is empty before the first world starts to load and contains at most one record
after that. World-state requests use the same simulation ID. ``GET /prim/metadata`` also reports
it. The ID belongs to one process and world generation: a reset, a scene change, and the rebuild
that applies stopped authoring edits make it invalid. After a ``404 NOT_FOUND``, discover the ID
again.

Loading and replacement report ``CREATED``, playback reports ``RUNNING``, and suspended playback
reports ``PAUSED``. A stopped world also reports ``PAUSED``; a pause keeps it in stopped authoring
mode. Presentation can continue while physics is paused. A failed execution reports ``FAILED`` and
cannot resume; Stop opens a new world. This host does not report ``COMPLETED``.

Control actions need an operator or constructor session (``?session=<id>``). Send an empty body or
``{}``; Step also accepts ``{"count": N}``. The ``202`` responses of Step and Stop acknowledge
scheduling, not completed frames or scene loading. Read simulation time to follow step progress,
and discover the new simulation ID after Stop. Control actions go through the host command queue
in order with earlier commands.

.. list-table:: Control errors
   :header-rows: 1
   :widths: 30 70

   * - Status
     - Cause
   * - ``400 INVALID_ARGUMENT``
     - Unexpected body fields or a step count out of range.
   * - ``400 PRECONDITION_FAILED``
     - Pause, Resume, or Step of a failed execution.
   * - ``401 UNAUTHENTICATED``, ``403 PERMISSION_DENIED``
     - No session, or an observer session.
   * - ``401 unknown_session``
     - The ``?session=`` value names no session.
   * - ``404 NOT_FOUND``
     - An unknown ID, an ID of a replaced world, or a request before the first world.
   * - ``500 INTERNAL``
     - The native playback transition failed.
   * - ``503 UNAVAILABLE``
     - The world is loading or being replaced.
   * - ``504 DEADLINE_EXCEEDED``
     - The loop did not accept the action within ten seconds. The action can still apply, so read
       the status before you try again.

.. _isaacsim-application-host-ov-sim-data-http-operations:

Read simulation data and submit edits
-------------------------------------

Discover the simulation ID with ``GET /simulations``. The host provides these OV Sim Data
operations:

.. list-table::
   :header-rows: 1
   :widths: 55 45

   * - Endpoint
     - Behavior
   * - ``POST /simulations/{id}/world-state:read``
     - Read typed attribute columns of prims that ``usd-path IN`` or ``HAS`` predicates select.
       Result sets carry publication times. Missing values are omitted.
   * - ``POST /simulations/{id}/world-state:read-simulation-time``
     - Read the time of the latest complete time step, the global sealed data watermark.
   * - ``POST /simulations/{id}/world-state:write``
     - Publish an untimed batch of updates to existing attributes.

``/state`` reports the resource description in ``data_api``: ``schema_version``, the upstream OV Sim
Data schema version that ``isaacsim.application.host.WORLD_STATE_SCHEMA_VERSION`` holds; the
``operations`` list; ``conformant: false``; ``write_timing: next-activation``; ``history: latest-value``;
and ``hidden_roots``.

The browser and Electron client use these reads for the hierarchy and property values, and
``world-state:write`` for property edits, including visibility. ``GET /prim/metadata`` supplies
editor descriptions. ``/prim/inspection`` supplies derived world poses and live physics
velocities. ``/manipulation`` handles transform gestures, and ``/authoring`` saves the scene's
edits.

Read limits and timestamps
~~~~~~~~~~~~~~~~~~~~~~~~~~

Data timestamps use the nanosecond timeline of the orchestration owner. Presentation and edits can
advance this timeline while paused. The physics clock in ``/state`` does not advance while paused.

For a live view, omit ``simulation_time_range`` or its end field ``simulation_time_ns`` from
``world-state:read``. The host selects the latest sealed time during the read and returns it in
``read_watermark_ns``. Each result set still carries its own publication time. To read a specific
step, supply ``simulation_time_range.simulation_time_ns``.

Each publication time applies to one value on one prim. If attributes on the same prim changed at
different times, the host can return them in separate result sets. For derived hierarchy
attributes (``usd-path``, ``usd-parent``, and ``usd-children``), the host reports the requested
time.

Section 2.8 of the OV Sim Data API specifies the exact time of the last write to each value. If
the native store cannot identify that time, the host reports an upper bound. This time can be
later than the write, but never later than the requested time.

For writes older than the recent change history, the exact time can be unknown if the store did
not track the writer. Examples include a native engine such as physics, authoring or populating a
stage while the simulation is stopped, and sealing a time without naming the writers.

Even within the recent history, the store can miss a change. Examples include a native
participant's initialization output, an output without range history (such as a USD animation
sample), or a writer that advances the history floor without recording a change. For earlier
values of that attribute, the upper bound can be as late as the newest change to the attribute on
any prim.

A publication time can precede the oldest state you can still read. If the same attribute changed
later on another prim, a read at that publication time returns ``416 OUT_OF_RANGE``.

The native store keeps only the latest value. Requests for discarded values or delta history
return ``416 OUT_OF_RANGE``. Reads at future times that the simulation has yet to seal return
``412 PRECONDITION_FAILED``. The host returns each response in one page.

The host supports numeric, text, vector, quaternion, matrix, and array columns. Arrays can have a
different length on each prim. The JavaScript client preserves large int64 and uint64 values as
``BigInt``.

For a multi-array value, the host either omits the value or returns ``501 NOT_SUPPORTED``. It also
returns ``501 NOT_SUPPORTED`` for opaque values, per-attribute watermarks, delta coalescing, and
filters other than ``HAS`` and ``usd-path IN``.

Until the simulation completes its first time step, ``read-simulation-time`` and a read without
an end time answer ``416 OUT_OF_RANGE``; a latest read of the browser data client retries once.
Select attributes by name: a ``select`` of ``"*"`` answers ``501 NOT_SUPPORTED``, and a name pattern
such as ``"siz*"``, in ``select`` or under ``HAS``, answers ``400 INVALID_ARGUMENT``. Which status a
request with several errors gets is not specified.

How the server answers reads
~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The host reads through the ``SimulationServer`` of its world, in its own process, as an OV Sim
client reads over gRPC:

- Result sets are grouped per publication time, attribute and packed type, in the server's prim
  order. A prim without any of the selected values is left out; a ``select`` of ``usd-path`` alone
  lists the matching prims. An empty ``select`` answers no sets, after any predicates are checked.
- Schema fallbacks are served. A prim that has only its schema's fallback can be left out when it is
  read together with prims that store the attribute; read it alone to get the fallback.
- Engine data that is not published at the requested time, such as a rigid body's
  ``physics:velocity``, is left out. ``rigid-body:transforms`` is derived at the requested time,
  also for prims that are not bodies.
- ``HAS`` is the server's predicate: it selects prims by their current membership, also at an
  earlier time, and typeless prims match too. A ``HAS`` on a computed name, such as
  ``rigid-body:masses``, ``rigid-body:transforms``, ``xform:world:position`` or an
  ``articulation:`` name, answers ``501 NOT_SUPPORTED``. ``HAS usd-children`` matches prims that
  have children, ``HAS usd-active`` and ``HAS usd-prim-type-hierarchy`` match every prim, typeless
  ones included, and ``HAS usd-schemas-hierarchy`` answers ``501 NOT_SUPPORTED``.
- Each value is labelled with its stored type (packed kinds): the authoring session's declaration,
  else the server's wire type. So a token reads ``packed_token``, ``usd-metadata:upAxis`` included,
  and an unauthored ``float[3]`` reads ``packed_float_array``. Without an authoring session, prims
  that store one name with different 4-component roles, such as a ``float4`` beside a ``quatf``,
  read ``packed_float_array``; read such prims separately to learn each kind.
- Text that the runtime holds as interned identifiers is decoded where the authoring session
  declares it; without one, such text, and ``usd-parent``, read as ``packed_uint64`` identifiers.
  A value JSON cannot represent, such as an infinite float, is left out with its path.
- A read waits at most 2 seconds for the context and for its time step; a read that misses this
  deadline, or meets a server that is stopping or already shut down by the world's close, answers
  ``503 UNAVAILABLE``. The host closes a world only after its reads have finished. The rest of the read,
  including its encoding, is not bounded, as before. A reload requested while a read encodes waits
  for that read, which answers with the old world's data under the old ID; the old ID then answers
  ``404``. Host shutdown stops the simulation before it waits for reads, and its 30-second join can
  return with the world still open.

Submit an external write
~~~~~~~~~~~~~~~~~~~~~~~~

Send a typed batch to ``POST /simulations/{id}/world-state:write?session={session_id}``. Omit
``simulation_time_ns``. ``ExternalClientParticipant`` selects the next available activation and
publishes all columns of the batch together. For example:

.. code-block:: json

   {
     "write": [{
       "update": {
         "keys": {"packed_string": {"values": ["/World/Cube"]}},
         "attributes": ["visibility"],
         "columns": [{"packed_token": {"values": ["invisible"]}}]
       }
     }]
   }

This untimed form extends the timestamped OV Sim Data write contract. It updates existing
attributes only. The host checks all columns and targets before it stages output. Each column must
carry the packed kind a read reports for each target, its stored type; where the host knows no stored
type, such as an engine value it has never published or when it cannot look the type up, the value's
own type decides, and it can differ from the read's kind: an undeclared ``double3[]`` of length 3
is then taken for a ``matrix3d``. Without an authoring session, a ``uint64`` scalar, interned text
included, reads as ``packed_uint64`` while the host stores it as ``uint64_array``, so its write
must carry ``packed_uint64_array``. A ``string`` the
authoring session declares stays ``packed_string``, even where the runtime names its text a token.

The string attributes that Isaac's schemas declare, such as ``isaac:description`` and
``omni:sensor:modelName``, read as text (``packed_string`` or ``packed_string_array``) and are
read-only: property metadata marks them not writable, and a batch that names one fails with
``INVALID_ARGUMENT`` before any of its columns is written. A ``uint64`` authored under one of these
names that is a string id, or zero, reads as text, which its numeric column cannot carry, so a read
leaves that value out; a nonzero value that names no string fails the whole request with
``INVALID_ARGUMENT``.

.. list-table:: Write responses
   :header-rows: 1
   :widths: 35 65

   * - Status
     - Cause
   * - ``200 {}``
     - The batch is published.
   * - ``400 INVALID_ARGUMENT``
     - A malformed value, a value of the wrong type, or more than 4096 prim/attribute pairs.
   * - ``401 UNAUTHENTICATED``
     - No session, or the session disconnected.
   * - ``401 unknown_session``
     - The ``?session=`` value names no session.
   * - ``403 PERMISSION_DENIED``
     - Not a constructor, a hidden viewer root, or a read-only host (``details.reason:
       read_only``).
   * - ``404 NOT_FOUND``
     - An unknown ID or an ID of a replaced world.
   * - ``408 TIMEOUT``
     - Publication is not confirmed. The write can still apply.
   * - ``409 WRITE_CONFLICT``
     - The batch repeats a prim/attribute pair, or reuses a ``command_id`` with a different payload.
   * - ``412 PRECONDITION_FAILED``
     - An active authoring gesture, an unavailable ``camera_view`` (``details.reason:
       viewport_unavailable``), or another state that refuses the write.
   * - ``501 NOT_SUPPORTED``
     - Explicit timestamps, insertion, deletion, or watermark advances.
   * - ``503 UNAVAILABLE``
     - The world is loading or being replaced.

After a timeout, read back the values before you decide to submit again. The client never retries a
write automatically or sends it to a replacement simulation. The HTTP worker waits outside the
simulation access gate, so simulation stepping continues during the request. An unexpected
publication failure stops the simulation, so that other participants never consume partial state.

The external participant stays active during Pause. An edit wakes the host and advances the
presentation timeline, while physics time stays fixed. While the simulation is stopped, on hosts
with an authoring session, property edits are durable and transform operations recompose the
rendered pose in the same activation. During Play and Pause, property writes change only runtime
state and a reset discards them; physics can overwrite simulated values on its next step. Hosts
without an authoring session always change runtime values only.

``GET /prim/metadata`` names each attribute's packed type in ``kind``, the type a write must carry;
targets of different kinds are not edited together. The property pane edits a value that the read
leaves out on every selected prim, such as a body's velocity, with that type. A component edit of
such an engine-owned value keeps the stored input value in its other components, not the value the
engine moved it to.

.. _isaacsim-application-host-recover-uncertain-response:

Recover from an uncertain response
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Add ``command_id`` (1--64 UTF-8 bytes) as a query parameter of ``world-state:write``. After an
uncertain response, query ``/prim/command?id=...&generation=...&source=external`` with the same
constructor session; do not submit the edit again. A request with the same identifier and payload
returns the original receipt. Receipts report ``pending``, ``applied``, ``failed``, or ``unknown``.
The host keeps a bounded history in the current process and world only, so an ``unknown`` receipt
requires a new read, not a retry.

Every target is validated before mutation. USD opinions roll back together. A partial runtime write
failure stops the simulation and requires a reset; runtime writes already made do not roll back.
Transform attributes and their composed matrix change in one activation. The built-in property
editor serializes edits to the same attribute, including the reads that prepare them.

.. _isaacsim-application-host-editing-capabilities:

Edit one or more selected prims
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

``GET /prim/metadata`` reports ``compatible``, ``writable``, and ``write_reason`` for each
attribute that the selected prims share. The property editor reads typed columns, then writes the
replacement values for every selected prim in one ``world-state:write`` batch.

To edit one component, add ``component=<index>`` to a single-column write. The body still contains
complete values. For example, ``component=0`` applies only the first component of each row; the
activation reads and keeps the other components, so concurrent edits to them are not lost. A
component edit follows the stored value's shape: a scalar, a Boolean or text has component ``0``
alone, which replaces the whole value; a vector, a quaternion or a one-dimensional numeric or Boolean
array, such as ``float[]``, has one component per element. Matrices, arrays of vectors and text arrays
do not support component edits.

``GET /editing`` accepts repeated ``path`` parameters and reports these fields. All boolean fields
are always present.

- ``generation``: the current integer world generation. Include it in ``/manipulation`` commands.
  A reset or scene change makes commands for the previous generation invalid.
- ``paths`` and ``roots``: the selected paths and the effective transform roots.
- ``pivot_key`` and ``world_matrix``: the selection pivot identity and the inspection matrix, or
  ``null`` when unavailable.
- ``authoring``: true only while stopped, with an authoring session and permission to edit.
- ``transform``: true only while stopped, with permission to edit and a selection that supports
  authored transforms.
- ``live``: whether every effective selection member supports live manipulation during Play and
  Pause.
- ``reason``: guidance, or the restriction that prevents manipulation.

The renderer block also always reports all ``pick_capabilities`` booleans.

.. _isaacsim-application-host-authoring-commands:

Submit transform gestures
~~~~~~~~~~~~~~~~~~~~~~~~~

``POST /manipulation`` accepts these fields:

- ``action``: ``begin``, ``update``, ``heartbeat``, ``end``, or ``cancel``.
- ``paths`` (required): 1 to 128 prim paths, and ``space``: ``Local`` (default) or ``World``.
- ``gesture`` and ``command_id``: owner-scoped identifiers of 1 to 64 characters.
- ``sequence``: a nonnegative integer that increases for each command of a gesture.
- ``generation``: the world generation from ``GET /editing``.
- ``at_ns``: ``null``, for the earliest achievable simulation activation.
- ``authoring``: ``true`` for a gesture while stopped; omit it during Play and Pause.
- ``position`` (world, three values) and ``orientation`` (unit quaternion, xyzw) on ``update``.
  ``scale`` is accepted only with ``authoring: true``.

Stopped gestures execute on the capture participant. Live gestures execute on the manipulation
participant before physics. If the command completes within 50 ms, the response is ``200`` with
``state: applied`` or ``state: failed``. Otherwise, it is ``202``; read the receipt from
``GET /manipulation/command?id=...&generation=...`` (add ``&authoring=true`` for a stopped
gesture). Receipts report the activation time, simulation time, and pose. A live gesture's receipt
also reports ``scheduled``, which describes scheduling only: ``next_step`` during Play, where physics
applies the pose at its next step, and ``on_resume`` during Pause. While paused, physics is suspended:
the pose is displayed at once, and the world files each held body's latest pose and velocities as it
resumes, so physics applies them before its first resumed step. Until that step, a read of the body's
physics state still shows its pose before the drag. During Play, a gesture that begins before physics
applied an earlier gesture's pose, as when physics runs slower than the world, starts from that pose,
and a cancel restores it; a group gesture's pivot comes from those poses too. An invalid command
returns ``409 manipulation_rejected``.

While the host keeps a receipt, a retry with the same identifier never repeats the command. The
host orders commands and never combines them. Only one gesture can hold a body. A three-second
wall-clock lease releases disconnected clients. Closing the viewport or changing the selection
cancels the gesture. A world replacement makes all leases invalid.

``POST /authoring`` saves the scene's edits:
``{"action": "save", "path": ..., "command_id": ..., "generation": ..., "at_ns": null}``. It
returns ``202``. The save applies only while stopped. Read the receipt from
``GET /authoring/command?id=...``.

``AuthoringSession`` owns USD edits, gesture cancellation, and export. ``AuthoringSync`` publishes
authored transforms and invalidates attached cameras during the capture activation. The physics
pose backend finds the bodies that support live manipulation; it does not restrict stopped
authoring. A native visualizer adapter can submit gestures to the same participant queue without
an HTTP request. See :ref:`scene authoring <isaacsim-viewports-authoring>` for the native
controllers and Python adapters.

Participant positions must be distinct; the native scheduler rejects collisions, including the
external participant at ``capture_position + 1``. External writes and manipulation run at different
positions in serialized activations, so they never write a body's ``omni:xform`` concurrently. The
native writer also refuses two writes to the same prim and attribute at the same timestamp, so
custom participants that share an output must coordinate ownership.

Navigate cameras
~~~~~~~~~~~~~~~~

``GET /viewport?view=N&session=...`` reports the active camera path in ``cameras.active``, the
viewport's spectator camera in ``cameras.free``, the orbit up axis in ``cameras.world_up``, the
render size, and the renderer state. ``/state`` lists the scene cameras of each view in
``cameras.available``. ``POST /viewport`` with ``{"camera": path}`` binds a scene camera, and
``{"camera": null}`` returns to the spectator camera.

Clients compute camera poses and publish them through ``world-state:write``. They read poses and the
root's ``usd-metadata:metersPerUnit`` through the data API, orbit around ``cameras.world_up``, and
keep orbit state and navigation locks locally. The host does not enforce these locks.

Spectator navigation writes exactly three columns for the session's own spectator camera:
``omni:xform`` (``packed_matrix4d``, the world pose), ``focusDistance`` (``packed_float``, the orbit
radius in stage units), and ``omni:resetXformStack`` (``packed_bool``, true). Any session can write
its own spectator camera.

To move a bound scene camera, add ``camera_view=N`` and write one ``omni:xform`` matrix in the
camera's existing transform space: parent space, or world space when its
``omni:resetXformStack`` is true. The host checks ownership, binding, and authoring rights again
before it publishes. If the session disconnected, the viewport closed, or the binding changed, the
host rejects the request without changing the camera. A failure after publication starts stops the
simulation. Navigation changes runtime state only; it does not author USD or change lens
attributes.

.. _isaacsim-application-host-deliver-frames:

Deliver frames
--------------

``GET /stream?id=<product>:<var>`` sends length-prefixed JPEG or PNG records
(``application/x-isaacsim-frames``). Each record has an eight-byte header (the big-endian unsigned
byte lengths of the JSON metadata and of the image), the UTF-8 metadata, and then the encoded image.
The stream is newest-wins: a newer frame replaces an older unsent frame. Use ``max_rate_hz`` to
limit the rate. ``GET /frame`` returns one image, with ``newer_than`` and ``timeout_s`` (at most 30)
for long polling. ``GET /streams`` lists the stream IDs.

The client draws each image and publishes its metadata together. The capture identity includes
the source, world generation, renderer sequence, and available orchestration ordinals. IDs and
nanosecond times are decimal strings. Camera calibration is optional and describes that capture
only. A missing camera does not mean that the current interactive camera is valid.

The host encodes frames only for image consumers, with libjpeg-turbo or libpng from the native
presentation library. PNG keeps RGBA values. Publishers skip duplicate reads while the world does
not progress, and a paused image is not sent again.

WebRTC video
~~~~~~~~~~~~

The optional WebRTC presenter shows H.264 or VP8 video in a video element.
``POST /presentation/offer`` returns the selected codec, which stays fixed for the session. An offer
can set ``encoder: "cpu"`` to force VP8. ``GET /presentation/stats`` reports the codec, encoder, and
fallback reason. The host limits the session count and releases peers on disconnect or shutdown.
See the :ref:`WebRTC presentation guide <isaacsim-viewports-stream-video>` for encoder selection.

The WebRTC ``captures`` data channel associates capture metadata with the RTP timestamp of each
frame. The client matches that timestamp to the displayed video frame. Missing metadata leaves the
frame uncalibrated. The client accepts late metadata only while it shows that frame. This channel
does not deliver depth pixels.

Native GPU presentation
~~~~~~~~~~~~~~~~~~~~~~~

On Linux, OVRTX, OpenGL, and Vulkan participants can supply native images to the Electron client
when their GPU presentation configuration is enabled. ``/presentation/gpu/open`` and ``/presentation/gpu/close``
manage the session's texture consumer. Native delivery scopes identities by source and world
generation, keeps image storage until the consumer releases it, and publishes capture metadata with
the completed draw. A viewport lease prevents frames of a closed presentation from painting into
its replacement. The host retires abandoned allocations, so a disconnect cannot cause storage reuse
while Chromium still samples it. See :ref:`renderer GPU presentation <renderer-local-gpu-presentation>`
for synchronization, fallback, and resource lifetime.

Attached viewers
~~~~~~~~~~~~~~~~

The :doc:`attached viewer </libraries/isaacsim-viewer/index>`
uses ``ApplicationHost``, ``ViewportRoutes``, and ``ManagedFrames`` from this library without a
simulation. ``ManagedFrames`` adds the ``/managed-frame``, ``/managed-frame/presented``,
``/managed-camera``, and ``/managed-output`` routes. ``AppHost`` does not serve these routes.

.. _isaacsim-application-host-integration-limits:

Integration limits
------------------

- Without an authoring session, ``StageAccess`` probes a fixed set of common attributes and
  transform operations. Applications with an authoring session, including the viewer, list USD
  attributes and metadata.
- Orthographic standard views and reads at past times are not supported.
- Picks return prim paths, answered by the renderer's next frame of the product. OpenGL picks points
  only and returns the nearest prim; OVRTX and Vulkan also pick rectangles. No renderer picks
  historical captures.
- When its epoch changes, a physics participant must reload its state, because the stage can
  change while it is suspended.

For validation, see :ref:`the shared testing guide <isaacsim-libraries-development-testing>`. Host
tests include real HTTP tests over a CPU world and a Node client-to-host round trip in
``source/libraries/isaacsim/application/host/tests/python/test_worldstate.py``.

.. _isaacsim-application-host-architecture:

.. _isaacsim-application-host-simulation-and-host:

Understand simulation scheduling
--------------------------------

.. figure:: images/app_host_scheduling.svg
   :alt: HTTP threads pass requests to routes. Scene edits queue writes in SceneCommands, and the command inbox
         submits verbs to the SimulationHost run loop, which activates the queue and steps the simulation. World
         State and context reads happen at any time. In the world, the clock, physics and renderer run in
         pipeline order.
   :align: center
   :width: 100%

   Requests queue work; the run loop owns the simulation and applies queued edits in its activations.

Reset and replace worlds
~~~~~~~~~~~~~~~~~~~~~~~~

The world owns a finalized ``LocalContext`` with its runtime stage and physics access. It also
owns these objects:

- The ``Simulation`` that borrows that stage.
- The native participants that an app attaches, such as physics and the renderer.
- The capture participant.
- The simulation clock.

The orchestration cannot reset, and a stopped simulation cannot restart. As a result, *stop* and
*open scene* replace the complete world: one scene file yields a new world for every reset.

Keep simulation time separate from presentation
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Owner time advances whenever any participant runs, so it cannot be the time that the app shows.
The ``SimulationClock`` is a fixed-rate application participant at the frame rate, at position 50
between the capture participant and the renderer. Its own timeline is simulation time: ``N``
simulated frames read ``N`` periods.

The clock and every native participant attached with ``NativeParticipant(..., simulation=True)``
are *simulation participants*. The host suspends them with the orchestration's
``suspend_participant`` while the app is paused, and resumes them together with
``resume_participant`` while it runs. The capture participant and the renderer are presentation
participants. The host never suspends them.

When the host resumes a participant after owner time has already reached its next activation, the
scheduler runs that activation at the next unsealed nanosecond (confirmed owner time + 1). The
participant epoch increases, so its timeline continues where it stopped. The clock predicts this
offset, so the host knows the owner time of its next activation. The host checks each stepped frame
against the index and epoch that the clock observed.

``/state`` reports ``sim_time_ns`` from the clock, ``presentation_time_ns`` (the owner time), and
``sim_epoch``. Frames and picks carry simulation time.

Queue edits at an activation boundary
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

``SceneCommands`` owns queued edits, readers, and publication receipts. Its ``capture`` is a
``PythonParticipant`` at a position below the renderer. The scheduler supplies its
``SimulationView`` and owns its worker. The queue does not create a simulation or start a thread.

HTTP handlers never write the stage directly. They queue writes: property edits, camera poses, pick
requests, and render sizes. On each activation, the participant applies the writes through
``view.write`` at its own time. A renderer at a later position sees the writes in the same frame.
Then the participant runs registered readers and publishes a snapshot of the activation, time, and
reader values.

Each write returns a future. After publication succeeds, the future resolves with the activation
time. Otherwise, it resolves with the write's error. A refused write fails alone. Worker exit
cancels queued and unpublished requests, including when another participant or publication fails.

A native view can write each ``(prim path, attribute)`` pair once per activation. Separate writes to
the same attribute on disjoint prim paths are allowed, including groups with different storage
dtypes. Each pair also needs a strictly increasing physical output timestamp across participants;
different scheduler positions do not permit two writes of the same pair at the same timestamp.

``SceneCommands`` uses a more conservative queue policy: commands that share an attribute wait for
separate activations, even when their prim paths are different. One command can still publish
disjoint dtype groups in its activation. For single-property submissions, a newer value for the
same ``(path, attribute)`` replaces the queued value; command submissions keep every accepted batch.

Play, pause, step, and stop
~~~~~~~~~~~~~~~~~~~~~~~~~~~

``SimulationHost`` runs the owner thread. Virtual time is not paced against the wall clock, so
``play()`` would run as fast as possible. As a result, the host never calls ``play()``. It steps one
frame at a time:

+------------------+---------------------------------------------------------------------------------------+
| State            | Behavior                                                                              |
+==================+=======================================================================================+
| playing          | Simulation participants run. The owner steps one simulation frame per wall-time frame |
|                  | interval, to the clock's next activation. A step runs the activations at its target.  |
|                  | After a late step, the next step starts immediately. The owner discards missed        |
|                  | intervals. It never replays them in a burst.                                          |
+------------------+---------------------------------------------------------------------------------------+
| paused / stopped | The host suspends simulation participants. If the capture participant has queued      |
|                  | writes or the host has a redraw request, the host steps one presentation frame. This  |
|                  | renders the camera move, edit, or pick. Simulation time does not move.                |
+------------------+---------------------------------------------------------------------------------------+
| ``step``         | The host advances simulation time by exactly ``count`` frames (default 1). Each frame |
|                  | steps to the clock's next activation. Then the host suspends simulation participants  |
|                  | again and sets the run state to *paused*, also from stopped. Play and pause cancel    |
|                  | pending steps. Exactness follows the clock. A simulation participant at another rate  |
|                  | runs for each of its own activations within each frame.                               |
+------------------+---------------------------------------------------------------------------------------+
| ``stop``         | The host opens a new world from the same scene. Simulation time restarts at zero,     |
|                  | suspended.                                                                            |
+------------------+---------------------------------------------------------------------------------------+

Play, pause, and stop are exclusive in the command inbox, so two transitions never share a loop
iteration. A command's ``at_ns`` is in simulation time. The command applies at the first loop
iteration whose simulation time reaches ``at_ns``. A command is late only if its target was before
the previous iteration. When the world resets, the host rejects commands that still wait for an
``at_ns``. ``commands.last_rejected`` in ``/state`` reports the latest rejection.

Shutdown stops the simulation first, which ends a step in progress. Shutdown then joins the loop
and closes the world.

Read safely during scene changes
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

HTTP requests run on ``ThreadingHTTPServer`` threads. The run loop has its own thread. The capture
participant runs on its worker. Each viewport has one frame publisher. HTTP reads of the tree and
prims read the World State the simulation published, which keeps publication times and omits values
never published; ``world-state:read`` reads it through the world's ``SimulationServer``. Renderer frame attributes (through a cached
``ContextOutput``) and ``read_pick(world.local_context, ...)`` read the runtime stage's context. Both are
thread-safe and work while paused. Readers hold
``SimulationHost.reading()``, a readers-writer gate that gives a rebuild exclusive access. The
``/state`` route does not wait for a rebuild. Edits and picks wait for their activation and then for
a completed step after it (``wait_for_time``), so the answer includes the change.
