.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-rendering:

isaacsim-rendering
==================

Use ``isaacsim-rendering`` (CMake group ``isaacsim_rendering``) to render a scene during a
simulation. The :ref:`renderer participant <isaacsim-rendering-manager>`
(``isaacsim.rendering.manager``) can use any library that implements the OVRTX C ABI. Select the
library with a :ref:`renderer configuration <isaacsim-rendering-registration>` from
``isaacsim.rendering.registration``.

Isaac Sim offers three renderer libraries in two tiers.

- The full tier, ``isaacsim.rendering.full.rtx`` (distribution ``isaacsim-rendering-full-rtx``), renders
  with RTX. It has the full feature set: every camera output, path tracing, and the lidar, radar, and
  acoustic sensors.
- The lite tier holds lightweight raster camera renderers: ``isaacsim.rendering.lite.gl``
  (``isaacsim-rendering-lite-gl``) renders with OpenGL, and ``isaacsim.rendering.lite.vk``
  (``isaacsim-rendering-lite-vk``) renders with Vulkan. They render color and depth only.

See :ref:`isaacsim-rendering-compare` to choose a renderer. Python can find the
``isaacsim.rendering.lite`` or ``isaacsim.rendering.full`` namespace only if you install a library
from that tier. For example, if you have no lite renderer,
``importlib.util.find_spec("isaacsim.rendering.lite.vk")`` raises ``ModuleNotFoundError`` instead
of returning ``None``.

Use :ref:`isaacsim.viewer <isaacsim-viewer>` to display the rendered outputs in Electron or a
browser.

Choose ``RtxConfig``, ``GlConfig``, or ``VkConfig`` to select the library for the ``Renderer``
participant. Attach the participant to your simulation. Then register its outputs with a viewport
manager. A shared array owner keeps the mapped frame memory available.

A renderer instance can produce several render products. Subscriptions do not own the simulation and
must not stop independent acquisition. External visualizers can instead expose their own embedded
presentation.

For native GPU images, see :ref:`native-presentation-lifecycle` and
:ref:`renderer-local-gpu-presentation`.

.. _isaacsim-rendering-compare:

Compare the renderers
---------------------

``full.rtx`` renders every camera output, in real-time and path-traced modes, and the lidar, radar,
and acoustic sensors. ``lite.gl`` and ``lite.vk`` are rasterizers: they render color and depth, skip
RTX's first-use shader compilation, and need no CUDA interop. For lidars, radars, and path tracing,
use ``full.rtx``. All three render through the same renderer
participant, so you change renderer by changing the provider config.

.. The output rows match RASTERIZER_SUPPORT in the isaacsim.sensors.rendered tests and the support
   table in the isaacsim.sensors.outputs docs; keep the three in step.

.. list-table::
   :header-rows: 1
   :stub-columns: 1
   :widths: 22 26 26 26

   * - Feature
     - ``full.rtx`` (RTX)
     - ``lite.gl`` (OpenGL)
     - ``lite.vk`` (Vulkan)
   * - Tier
     - Full: every feature
     - Lite: lightweight camera rendering
     - Lite: lightweight camera rendering
   * - Rendering
     - Real-time and path-traced RTX rendering, chosen per RenderProduct with ``omni:rtx:rendermode``
     - Rasterization with 4x multisample anti-aliasing (MSAA)
     - Rasterization; needs a Vulkan 1.3 driver
   * - Camera outputs
     - Every camera output, in each render mode, and annotators: bounding boxes, ID and instance maps,
       ``CameraParams``
     - ``LdrColor``, ``LdrColorSD``, and ``DistanceToImagePlaneSD``
     - ``LdrColor``, ``LdrColorSD``, and ``DistanceToImagePlaneSD``
   * - Lidar, radar, and acoustic sensors
     - Yes
     - No
     - No
   * - Materials
     - RTX materials
     - ``UsdPreviewSurface``; MDL materials through their parameter names; MaterialX
       ``standard_surface`` and ``open_pbr_surface`` constants, without node graphs
     - ``UsdPreviewSurface``; MDL materials, compiled by the bundled MDL SDK; MaterialX
       ``standard_surface`` and ``open_pbr_surface`` constants, without node graphs
   * - Lighting
     - RTX lighting, shadows, and reflections
     - Distant, rect, and sphere lights and a dome environment; shadows from up to four lights;
       screen-space ambient occlusion on by default
     - Global illumination, shadows, and reflections in Lit shading; screen-space ambient occlusion
       off by default
   * - Settings
     - ``RtxConfig`` has none; set the render mode on the RenderProduct
     - ``GlConfig``: ambient occlusion and ground grid
     - ``VkConfig``: Lit, Unlit, Diffuse, or Flat Diffuse shading; global illumination, shadow,
       and reflection switches; ambient occlusion
   * - Picking
     - Every prim in the region
     - The nearest prim at the center of the region
     - Every prim in the region
   * - Selection outlines
     - Yes
     - No
     - Yes
   * - Frame memory
     - Host or CUDA
     - Host
     - Host
   * - Native presentation (``gpu_presentation``)
     - Linux: CUDA frames copied to DMA-BUF images
     - Linux: DMA-BUF images, without CUDA
     - Linux: DMA-BUF images, without CUDA
   * - Without a GPU
     - Not supported
     - Linux: Mesa's software rasterizer (llvmpipe)
     - Not qualified
   * - Platforms
     - Linux x86-64 and aarch64, Windows x86-64
     - Linux x86-64 and aarch64, Windows x86-64
     - Linux x86-64 and aarch64; Windows x86-64 builds, but GPU rendering is not qualified there
   * - Install
     - ``isaacsim-rendering[full-rtx]``; installs the OVRTX runtime
     - ``isaacsim-rendering[lite-gl]``
     - ``isaacsim-rendering[lite-vk]``

A RenderVar that a renderer does not produce publishes invalid frames, so request only the outputs in
its column. RTX compiles its shaders on first use, which can take minutes on a cold machine; allow for
it in activation timeouts. Each library attaches one renderer to a stage, and one renderer renders
any number of RenderProducts. Renderers of different libraries can render the same stage at once,
each with its own RenderProducts.

For each renderer's details, see :ref:`isaacsim-rendering-full-rtx`, :ref:`isaacsim-rendering-lite-gl`,
and :ref:`isaacsim-rendering-lite-vk`. For sensor outputs, see :ref:`isaacsim-sensors-outputs`.

Install a renderer
------------------

When you install the Python distribution, select a rendering capability:

.. code-block:: console

   pip install "isaacsim-rendering[lite-gl]"
   pip install "isaacsim-rendering[lite-vk]"
   pip install "isaacsim-rendering[full-rtx]"
   pip install "isaacsim-rendering[lite-gl,full-rtx]"

Each renderer library has one extra, named after it: ``lite-gl`` installs
``isaacsim-rendering-lite-gl``, ``lite-vk`` installs ``isaacsim-rendering-lite-vk``, and ``full-rtx``
installs ``isaacsim-rendering-full-rtx`` and the OVRTX runtime it depends on. A bare
``isaacsim-rendering`` installation contains the renderer participant but no renderer library. On
Linux,
it contains the shared presentation library. On Windows, each wheel with native bindings
carries its own copy of that library. Each backend wheel contains only its own integration code and
bundled native dependencies.

You can also install a backend directly:

.. code-block:: console

   pip install isaacsim-rendering-lite-gl
   pip install isaacsim-rendering-lite-vk
   pip install isaacsim-rendering-full-rtx

``isaacsim-rendering-lite-vk`` is built for Linux x86-64, Linux aarch64 and Windows x86-64.

Applications can request the same capabilities through ``isaacsim-application[lite-gl]``,
``isaacsim-application[lite-vk]`` or ``isaacsim-application[full-rtx]``. Extras install
dependencies. Select the renderer explicitly in the application's configuration. Installing a
lite-tier extra into an existing environment does not remove an installed OVRTX runtime.

Installing the OVRTX backend installs its runtime dependency. Importing
``isaacsim.rendering.full.rtx`` registers renderer schemas before stage creation. If the runtime is
removed manually, access to ``RtxConfig`` raises an error with the installation command. Native
initialization failures stay visible.

These extras select Python runtime dependencies. OVRTX SDK headers used by OpenGL's attached-stage API
are still necessary for source builds and native SDK consumers.

.. _native-presentation-lifecycle:

Native presentation lifecycle
-----------------------------

``isaacsim.rendering.presentation`` supplies shared image lifetime and completion handling for
renderer backends. OpenGL and OVRTX use it to publish native GPU images through
``common.frames.NativeImage``. It is a C++ library with no CUDA or EGL dependency. Each backend
supplies its own completion operations and manages its graphics context, allocation pool, and worker
scheduling. Pixel transfer and compression are outside this library.

Publish a native image
~~~~~~~~~~~~~~~~~~~~~~

Create a ``DmaBufImage``. Transfer an owned Linux DMA-BUF descriptor into it. Before publication,
set its dimensions and layout. Install a shared ``Completion`` containing the backend's wait
callback and optional poll callback. Its source owner keeps any input allocation alive while the
producer uses it. The callbacks keep their backend event resources until completion resolves.

When you describe the image, the call waits for successful completion before it exposes the borrowed
descriptor. The consumer must retain the image until its GPU completes its read. If a consumer
disappears and does not confirm its last GPU read, retire the image. Retirement prevents allocation
reuse. The descriptor stays open until the image is destroyed, even if the renderer has closed.

Complete and release producer work
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

``Completion::wait()`` serializes consumers, calls the backend wait once, and caches success or
failure. A false result or exception marks the completion failed. A failure does not show that GPU
work stopped. As a result, the source and callback resources stay retained for the process lifetime,
including after the completion is destroyed. Failed images describe as null and become ineligible
for reuse. If backends cannot confirm completion before cleanup, they must also retain destination
allocations and contexts.

``isReadyInProducerContext()`` polls without waiting for GPU completion or a consumer's active wait.
If another thread is resolving completion, it reports pending. The caller must establish any context
necessary for the backend callback. A false poll retains the source. A successful poll releases it.
Poll exceptions propagate and leave the source pending for a later wait or destruction. Without a
poll callback, completion stays pending until a consumer waits. When an unfinished completion is
destroyed, it waits and releases its resources only on success.

If an image owner has exclusive allocation access and previous GPU work is complete, it can install
a new completion. Descriptor reads and completion access are synchronized. Image dimensions and
layout stay immutable while the image is published.

Resolve an image later
~~~~~~~~~~~~~~~~~~~~~~

If the native image does not exist at publication time, use ``DeferredImage``. Its ``describe()``
waits until the producer calls ``complete(image)``. If native export is unavailable, complete with
null. Complete every publication once, including failures and shutdown, so descriptor readers can
finish. If retirement occurs before resolution, ``DeferredImage`` retires the resolved image.

JPEG/PNG and WebRTC delivery remain in the image/video and application layers. They consume the same
retained frame pixels and follow Array readiness independently of native-image completion.

.. _renderer-local-gpu-presentation:

Renderer local GPU presentation
-------------------------------

Set ``RendererConfig.gpu_presentation = True`` (C++: ``gpuPresentation``) of
``isaacsim.rendering.manager`` to publish optional Linux native images alongside RGBA8 frames. The
renderer library decides how the images are made. The participant loads the library when it is
initialized, and makes the choice then:

- A library that exports DMA-BUF images itself, through the ``isaacsim.rendering.dma_buf_output.v1``
  extension of ``isaacsim/rendering/registration/DmaBufOutput.h`` or the renderer source's
  ``ovrtx.raster.dma_buf_output.v2`` extension, leases each RGBA8 output as an image. Frames stay in
  the configured ``device``, so a CPU renderer, such as the OpenGL or Vulkan library, presents
  without CUDA. If a lease fails, that frame publishes pixels without a native image. A library
  that offers both uses the first.
- A library built from the renderer source, which answers ``ovrtx.raster.provider``, has no CUDA
  output. Without a DMA-BUF extension, as OpenGL and Vulkan outside Linux, its frames also stay in
  the configured ``device`` and present host pixels without native images. This needs CPU frame
  storage, since such a library cannot map its frames to CUDA.
- For any other library, such as the RTX renderer, the participant stores frames in CUDA memory,
  even when the configured device has its default CPU value. A background worker waits for the SDK
  producer event. Then it copies the completed image into an EGL texture on the same GPU with its
  own nonblocking CUDA stream. The worker exports the texture as a DMA-BUF for local desktop
  consumers, without CPU pixel downloads or image compression.

The configuration keeps its configured ``device`` in every case. A renderer library loaded by a
custom path presents CPU frames natively only if it offers one of the two DMA-BUF extensions or
answers ``ovrtx.raster.provider``.

Set ``RendererConfig.cpu_readback = False`` (C++: ``cpuReadback``) to skip pixel readback of
outputs that the library exported. Their frames carry an empty pixel array and the native image.
When every product of a render presents natively, the participant then selects
``ISAACSIM_DMA_BUF_OUTPUT_EXPORT_ONLY``, so a library with the
``isaacsim.rendering.dma_buf_output.v1`` extension may skip producing host pixels of that render;
the renderer source's extension is only told to export, and keeps them. Otherwise, while any
product presents natively, it selects ``ISAACSIM_DMA_BUF_OUTPUT_EXPORT``, and with no product
presenting natively it disables the export. It selects again only when the
choice changes. Outputs without a native image, including CUDA copies, still publish pixels. If the
library skipped an output's host pixels and did not export it, the output publishes an error row for
that frame and rendering continues.

If the library rejects a selection, the participant logs a warning once, exports nothing for that
render, and selects again at the next one. Until the library accepts a selection, an output that
the library does not map publishes an error row. ``make_renderer()``
rejects ``cpu_readback`` False without ``gpu_presentation``. Keep CPU readback for browser display,
recording and screenshots.

For the CUDA copy, an EGL driver with DMA-BUF export support is necessary. The presentation bridge
loads ``libEGL.so.1`` only when it tries native export. Unsupported formats or unavailable interop
preserve image/video fallback. The application host offers this path to compatible local Electron
clients in ``auto`` and ``gpu`` presentation modes. Import validation and image/video consumers can
still request CPU pixels. Native presentation does not remove those downloads.

A ``ContextOutput`` frame owner's ``texture_info`` describes the borrowed DMA-BUF handle. Keep the
frame alive until the consumer completes its image read. If the consumer disappears and does not
acknowledge completion, retire the image. The consumer must validate its GPU's import capability.

.. _renderer-cuda-readiness:

Read asynchronous CUDA frames
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

On Linux, the renderer can publish CUDA frames before the GPU producer completes its writes. This
also applies to ``FrameDevice.CUDA`` without native export. At pixel access, managed Array reads and
image/video fallback wait for producer readiness. Metadata queries are available immediately. Python
exports release the interpreter lock during readiness waits.

C++ consumers must use ``isaacsim::common::array::acquireRead(pixels, stream)`` and keep the
returned access alive while they submit their reads, or explicitly establish equivalent
producer-readiness and consumer-completion ordering. ``Array::data()`` returns a raw
pointer without a wait. Do not rely on implicit producer readiness on the default CUDA stream.

Renderer frame conversion to Python retains managed read access on the legacy default CUDA stream.
Before you release its frame, finish reads on a custom nonblocking consumer stream. Alternatively,
explicitly join that stream to the default stream. SDK unmapping also waits for the legacy default
stream. It cannot discover unrelated consumer streams.

Queue work and retain frames
~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Each queued frame keeps its capture identity and source pixels. The worker accepts at most 32 queued
mappings plus its current mapping. If the queue is full, the render thread waits for that output's
producer readiness. Then it publishes the pixels at the requested ordinal. It skips only the
optional native texture copy. This preserves pixel acquisition whether or not native export is
enabled. Saturation logs a warning once per renderer instance. Another simulation step is not
necessary for completion. One worker serves all products in queue order, so a slow producer can
delay subsequent products. Native consumers also wait for their copy to finish before they import
its descriptor. In normal operation, these CPU waits occur outside simulation steps. A full queue
applies backpressure through the render-thread readiness wait. Completion synchronization is still
necessary for asynchronous presentation.

Each product/RenderVar pool holds at most sixteen textures. Each texture is registered with CUDA
once. For steady-state copies, graphics map/unmap and an OpenGL context switch are not necessary.
Before texture reuse, work must complete and all publication and consumer references must be
released. Pending copies keep their source mappings even when publications are dropped. Each copy
polls all texture pools to release completed mappings, including frames no consumer describes. When
you describe an image or shut down presentation, the call releases its remaining completed mappings.

Shutdown drains queued work and GPU copies. Then it detaches the renderer and releases interop
resources. Retained frames stay valid after renderer and public stage closure. Their owners retain
the native stage until SDK mappings and renderer resources are released. Consumer-held DMA-BUF
descriptors also remain valid after renderer shutdown.

An exception in native allocation, copying, or pool cleanup disables native export for that renderer
instance and logs a warning. Image/video fallback stays available. Rebuilding the renderer retries
native presentation. The worker does not retry a partially failed interop bridge on subsequent
frames. If the bridge cannot confirm GPU completion, it keeps the affected source, destination, and
context resources until process exit. It does not free memory that GPU work can still use.

Enable export only for active consumers
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Select ``FrameDevice.CUDA`` with ``gpu_presentation`` false, or keep CPU frames with a library that
exports DMA-BUF images. When a native consumer opens, call
``set_product_gpu_presentation(product, True)``. When the last native consumer closes, pass
``False``. This changes only texture export. Independent sensor acquisition does not change. New
products inherit the configuration's initial export setting. A library that exports DMA-BUF images
makes its outputs exportable only while a product presents natively.

Enabling a product raises ``ValueError`` for a renderer that cannot export: CPU frames without
``gpu_presentation``, from a library that exports no DMA-BUF images or does not load. For such a
renderer, enabling loads the library to check. A library that offers its DMA-BUF output only once
its renderer system is initialized counts as not exporting until a renderer of it was created. An
initialized participant answers with the output it selected when it was initialized; a retry can
succeed only before initialization or after re-initialization. A library built from the renderer
source without a DMA-BUF extension, such as OpenGL and Vulkan outside Linux, passes this check; its
frames publish pixels without native images. With ``gpu_presentation``, enabling always succeeds and
loads nothing.

The native integration test accepts ``ISAACSIM_REQUIRE_NATIVE_TEXTURE=1`` to make export mandatory
instead of optional fallback on drivers without DMA-BUF support.
