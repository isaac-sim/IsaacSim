.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-rendering-manager:

Renderer participant
====================

The ``isaacsim-rendering`` distribution (CMake group ``isaacsim_rendering``) provides
``isaacsim.rendering.manager``. Use it to render an OVStage scene within your simulation schedule
with any library that implements the OVRTX C ABI. It supplies a native C++ API and Python bindings.
One participant renders multiple RenderProducts at its configured rate or when selected producers
publish. Camera and scene changes become visible according to the participant's position in the
simulation schedule.

Install a renderer library separately. Set ``RendererConfig.provider_config`` to a
:ref:`ProviderConfig <isaacsim-rendering-registration>` or a subclass instance that identifies the
library and its settings. For example, install :ref:`isaacsim-rendering-full-rtx` and use its
``RtxConfig`` to render with RTX.

.. _isaacsim-rendering-manager-attach-the-renderer:

Attach the renderer
-------------------

Import the renderer library's Python module before you create or populate the first OVStage stage.
Each library's guide says when it registers its renderer schemas: importing the RTX library
registers them, and Vulkan registers them when one of its renderers first attaches to a stage.
Native callers call ``registerRendererSchemas()`` with the library's configuration before the first
stage.

This integration fragment assumes ``stage_id`` identifies an open, populated OVStage stage
containing the RenderProduct ``/Render/Product`` and color RenderVar ``/Render/Product/LdrColor``.
Before you create that stage, import ``ovrtx``. For scene creation and a complete runnable example,
see :ref:`the orchestrated viewport example
<isaacsim-libraries-example-viewer.viewport_orchestrated>`:

.. literalinclude:: snippets/render_frame.py
   :language: python
   :start-after: # [start-render]
   :end-before: # [end-render]

Keep the stage open until the simulation closes. ``make_renderer()`` constructs the participant and
raises for a configuration without a provider. It does not load the library. The library loads and
the GPU renderer initializes when the simulation starts. First-use shader initialization can take
longer than subsequent runs. Configure ``startup_timeout_ns`` on ``make_simulation()`` for workloads
with longer startup times; the example raises it and ``activation_timeout_ns``.

.. _isaacsim-rendering-manager-scene-changes:

Read scene changes
------------------

By default, a simulation's stage records at each seal which writes since a renderer's previous frame a read of
only their changes may miss: the
:ref:`stage input record <isaacsim-usd-ovstage-api-cpp-stage-input-record>`. OpenGL and Vulkan,
for the renderer participant and for the rendered sensors of ``isaacsim.sensors.rendered`` alike,
read only a frame's changes unless a write since the previous frame may have changed the stage's
structure, such as a clone or a removal, or escaped OVStage range history, such as a USD animation's
population update. Such a frame reads the complete stage. A frame that only the physics engine's
transform journal wrote takes the journal without proving its changes: it poses the bodies that
reset their transform stack from the journal and reads only the bodies that keep it, such as a
kinematic body, and the prims with a transform below a body, such as a camera riding a body. It
proves its changes first when a body has a ``localMatrix`` of its own, when a prim below a body has
no canonical world matrix, or when a hierarchy composes the renderer's transforms while a prim lies
below a body. RTX reads the stage without the record.

A frame also reads the complete stage when its changes reach back past the change history OVStage
retains. OVStage keeps that history for a limited number of seals, and every participant that writes
seals at least once per activation, so a renderer behind several writing participants, or one that
renders less often than they write, may read the complete stage for every frame that holds an edit.
Its frames are the same either way.

The record holds only while every write to the stage during a run goes through Isaac Sim, as the
record's writer contract states; a write that bypasses it may leave frames stale.

.. _isaacsim-rendering-manager-render-directly:

Render without a simulation
---------------------------

``StageRenderer`` renders an application-stepped stage when the application asks, with no
simulation schedule. It takes the same ``RendererConfig``, so it renders with any renderer library,
and it publishes the same frames and answers the same picks as the participant. Viewports read its
frames the same way.

.. literalinclude:: snippets/stage_renderer.py
   :language: python
   :start-after: # [start-direct]
   :end-before: # [end-direct]

Creating it creates the renderer and attaches it to the stage, which stays open until the renderer
closes. Each ``render()`` renders the stage as of its latest sealed ordinal and publishes the frames
at the next ordinal; ``capture_id`` reports the ordinal of the latest publication. Like the
participant, it keeps the first failure of a render and raises it from every later ``render()``;
make a new one to render again. ``request_pick()`` writes a pick request; the next ``render()`` of
the product answers the latest request, and ``read_pick()`` reads the answer. A request with an
already answered id is ignored. By default the first frame is at time zero and each later one
follows the previous by the time that passed between the calls; pass ``time`` for an explicit,
increasing frame time. ``renderer`` is the participant it drives, for products, settings and
selection outlines; do not attach it to a simulation. Creating it, rendering and pick requests fail
while a simulation that has stepped owns the stage; attach a participant to that simulation instead.
Native applications use ``makeStageRenderer()``.

.. _isaacsim-rendering-manager-render-on-events:

Render on events
----------------

Use reactive scheduling to render only when selected producers publish:

.. literalinclude:: snippets/reactive.py
   :language: python
   :start-after: # [start-reactive]
   :end-before: # [end-reactive]

To request a frame, the detector writes through its simulation view and completes its activation.
The renderer then reads the published scene at that simulation time. Initialization prepares the GPU
without producing a frame. The unconditional activation at time zero does not render, but a selected
producer's publication at time zero does. There are no periodic renderer activations between
requests. ``config.rate`` controls only fixed-rate attachments. Renderer construction validates this
rate.

To consume completed frames, attach a reactive capture participant after the renderer with
``trigger_producers=["renderer"]``. An activation without output does not wake capture. Inspect each
publication before you read pixels. Frame failures produce error rows. Pick answers also count as
publications. Disabled products remain suppressed even when a request arrives. For fixed-rate
rendering too, an activation with all products disabled and no pick answer or error does not wake
reactive consumers.

The first request can compile shaders. To give sufficient activation time, pass
``activation_timeout_ns=420_000_000_000`` to ``make_simulation()``. Also set a sufficient startup
timeout.

.. _isaacsim-rendering-manager-consume-frames-and-selection:

Read rendered frames
--------------------

Each RenderVar exposes product-qualified runtime buffers under ``frame_attribute(product)``. The
context's ``read`` returns retained CPU or CUDA arrays and publication metadata. Holding a buffer
preserves its storage across later renders and renderer shutdown. No process-local descriptor lookup
is part of the client API.

To display a product, wrap ``RenderProductSource(context, product)`` in an
``isaacsim.viewports.Viewport`` and show it with an :ref:`attached viewer
<isaacsim-viewer>`. The renderer produces frames, and the viewport layer owns
subscriptions and presentation. :ref:`The orchestrated viewport example
<isaacsim-libraries-example-viewer.viewport_orchestrated>` shows a complete scene, and :ref:`the
multiple viewport example <isaacsim-libraries-example-viewer.viewport_multiple>` shows an OVRTX
viewport beside an OpenGL viewport.

.. _isaacsim-rendering-manager-joined:

Render in another process
-------------------------

To render in a separate process, join the host simulation with ``isaacsim.context.remote``
and author the same scene. Attach the renderer with the same settings as the host,
including an initialization activation.

At initialization, the renderer lists prims with ``PhysicsRigidBodyAPI``, including articulation
links and kinematic bodies. It skips bodies with ``physics:rigidBodyEnabled`` set to false
because physics never writes their transforms. If the renderer cannot read one Boolean flag
per body, it warns you and keeps all bodies. It does not add bodies the host creates later.

Before each frame, the joined simulation reads the bodies' local transforms
(``omni:xform``, ``omni:resetXformStack``) from the host at the frame time. Physics can run
faster than the renderer. Static prims, including cameras, keep their original values.

To receive other changes, such as ``visibility``, lights, or materials, add
``(paths, attribute)`` pairs to ``config.inputs``. A renderer in the host process ignores
these inputs. Supply absolute prim paths. ``make_renderer()`` rejects an empty path list,
an empty path, or a path that does not start with ``/``. It also rejects an empty attribute
name or one that contains ``*`` or starts with ``_`` or ``usd-``.

For more than 1024 prims, a read fails if some prims lack the attribute and the host cannot
list which prims have it. See :ref:`the joined simulation <isaacsim-context-remote-joined>`.

Frames stay in the renderer's process. Read them through a context on the renderer's stage
with ``make_local_context(context.stage_id, Backend.OVSTAGE)``.

Pick and highlight prims
------------------------

``request_pick()`` submits a region to a RenderProduct. The participant answers at its next frame.
``read_pick()`` returns the hit prim paths. In reactive mode, the renderer processes a pending pick
only when a selected trigger producer publishes. Writes through a context or an unselected
participant do not wake it. Include the pick-writing participant in
``trigger_producers``, or publish a render request after submitting the pick.

``supports_selection_outline`` and ``set_selection_outline()`` expose renderer-wide selection
highlighting. Selection outlines do not modify scene attributes. A library whose configuration
reports ``supports_selection_outline`` false draws none, and ``set_selection_outline()`` raises.

.. _isaacsim-rendering-manager-local-gpu-presentation:

Display local GPU images
------------------------

Use :ref:`renderer GPU presentation <renderer-local-gpu-presentation>` to display frames in a local
native client. That guide covers configuration, consumer demand, image/video fallback, and resource
lifetime.

With ``gpu_presentation``, a renderer library that exports DMA-BUF images supplies them itself, and
frames stay in the configured device. A library built from the renderer source without DMA-BUF
export, such as OpenGL and Vulkan outside Linux, also keeps the configured device and presents host
pixels. For any other library, such as the RTX renderer, frames are stored in CUDA memory and copied
into DMA-BUF images. The choice is made when the participant is initialized. A library loaded by a
custom path presents CPU frames natively only if it offers ``isaacsim.rendering.dma_buf_output.v1``
(``isaacsim/rendering/registration/DmaBufOutput.h``, the contract for other renderer libraries),
the renderer source's ``ovrtx.raster.dma_buf_output.v2``, or answers ``ovrtx.raster.provider``. A
library that offers ``ovrtx.raster.dma_buf_output.v2`` is always driven through DMA-BUF export, so
use CPU frame storage with it, or offer ``isaacsim.rendering.dma_buf_output.v1`` instead. Set
``cpu_readback`` False to publish exported images without host pixels:

.. literalinclude:: snippets/native_output.py
   :language: python
   :start-after: # [start-native-output]
   :end-before: # [end-native-output]

CUDA frame publication is asynchronous, including when native export is disabled. Use the :ref:`CUDA
read synchronization contract <renderer-cuda-readiness>` before accessing pixels.

.. _isaacsim-rendering-manager-release-resources:

Release resources
-----------------

``remove_product()`` unregisters demand immediately. It releases retained frames and GPU resources
on the next render or close, without scheduling a reactive activation. To release them while a
renderer with no pending activations remains open, publish through a selected trigger producer.
Arrays already held by readers remain valid. Cleanup during rendering runs under the activation's
stage lease. Closing the renderer releases its retained frames and product resources after the
scheduling worker stops; the native renderer itself can stay idle, as described next.

A closed renderer detaches from its stage and stays idle for the next renderer to take over, so a
world that replaces another, such as after a reset, does not create one again. The process keeps at
most one idle renderer of each renderer library, with its GPU memory and any state it keeps from its
last stage, until another renderer of that library takes it over or the renderer systems are
released.

Each renderer library attaches one renderer to an OVStage stage at a time, as OVRTX documents for
``ovrtx_attach_ovstage``; the RTX library, Vulkan and OpenGL all follow it. For multiple views of
one library, use several RenderProducts within one participant. Renderers of different libraries
can render the same stage at once.

Choose the renderer library
---------------------------

Set ``RendererConfig.provider_config`` to a ``ProviderConfig`` that names a library, or to a
configuration that derives from it and adds that library's settings. Renderers of different
libraries render in one process, each library with its own renderer system. Each library loads once
and stays loaded. A configuration's settings apply when its renderer is created, before the first
frame.

``Renderer.set_provider_config()`` replaces the settings of a running renderer. It waits for a
render in progress, applies the new settings before the next one, and raises without changing them
if the library rejects them; it then applies the current settings again, setting back anything the
failed replacement changed. If that also fails, the error says so, and the renderer's settings are
unspecified until a later replacement succeeds. The replacement must have the type of the current
settings, since settings of another type would not reset what the current ones set. It must also
name the library of the current settings: the same name, with absolute paths resolved, or another
name of the loaded file the renderer uses, as the platform loader finds it, such as a file name that
matches the library's SONAME on Linux. Checking loads nothing. ``Renderer.provider_config`` reports
the settings last set.

A renderer that a closed participant left idle keeps its settings. The next participant of the
library takes it over only when its settings have the same type, and otherwise creates a renderer,
which costs about as much as replacing a world. Configurations set every setting they own.

Close simulations and renderers and release retained frames before you call
``releaseRendererSystem()`` in C++ or ``release_renderer_system()`` in Python. This is final
shutdown: no renderer system can restart in the same process. Python registers an exit handler,
but native applications must release the systems before process teardown.
