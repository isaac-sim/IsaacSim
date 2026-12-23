.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-rendering-lite-gl:

OpenGL renderer library (lite tier)
===================================

Use ``isaacsim.rendering.lite.gl`` to render color and depth with OpenGL. For lidar, radar, and
path tracing, use :ref:`isaacsim.rendering.full.rtx <isaacsim-rendering-full-rtx>`. See
:ref:`isaacsim-rendering-compare`.

Install ``isaacsim-rendering-lite-gl`` (CMake group ``isaacsim_rendering_lite_gl``) directly or
select the ``lite-gl`` extra of ``isaacsim-rendering``.

OpenGL requires neither CUDA nor the RTX runtime.

The OpenGL renderer implements the OVRTX C ABI. Use the :ref:`renderer participant
<isaacsim-rendering-manager>` from ``isaacsim.rendering.manager`` or render directly with
``StageRenderer``. The ``GlConfig`` object identifies the library installed beside this module and
specifies its settings. The native CMake target is ``isaacsim::rendering-lite-gl``.

Render with OpenGL
------------------

Set ``RendererConfig.provider_config`` to a ``GlConfig``. Import ``isaacsim.rendering.lite.gl``
before you create the stage:

.. literalinclude:: snippets/render.py
   :language: python
   :start-after: # [start-render]
   :end-before: # [end-render]

Read frames with ``read(var, frame_attribute(product))`` on a context or use ``ContextOutput``.
For picking, use ``request_pick()`` and ``read_pick()``. The instructions for native images,
scheduling, reactive rendering, products, and cleanup in the
:ref:`renderer participant guide <isaacsim-rendering-manager>` also apply to OpenGL.

Each stage supports one OpenGL renderer at a time. To render multiple views, use several
RenderProducts with one participant. You can also use renderers from other libraries on the same
stage.

``RENDERER_ID``, ``"lite.gl"`` (C++ ``isaacsim::rendering::lite::gl::g_kRendererId``), keys this
renderer's render provider in a :ref:`sensor participant <isaacsim-sensors-rendered>`, so a sensor
whose provider token is ``RENDERER_ID`` renders with OpenGL.

Settings
--------

``GlConfig`` sets every OpenGL setting when a renderer is created, and again when
``Renderer.set_provider_config()`` replaces them:

- ``ambient_occlusion``, ``ambient_occlusion_radius``, ``ambient_occlusion_bias``,
  ``ambient_occlusion_intensity`` and ``ambient_occlusion_strength`` control screen-space ambient
  occlusion of ambient light. The radius is in stage units: 0.6 suits a scene in meters, and a
  scene in centimeters wants about 60. Values out of range are rejected before any setting
  changes.
- ``grid_overlay`` draws the ground grid and axes.

What OpenGL renders
-------------------

OpenGL renders ``LdrColor`` and ``LdrColorSD`` as RGBA uint8, and ``DistanceToImagePlaneSD`` as
float32 depth with one channel, into host memory. Other RenderVars are skipped, and each publishes
an error instead of a frame. Vulkan renders the same outputs; see :ref:`isaacsim-rendering-compare`.
Rasterization does not reproduce RTX materials, lighting, shadows or temporal accumulation exactly.

A pick is answered at the product's next frame with the nearest prim at the center of the
requested region; OpenGL does not return every prim in a region. OpenGL draws no selection outlines,
so the renderer participant reports ``supports_selection_outline`` as false and its
``set_selection_outline()`` raises.

With ``gpu_presentation`` on Linux, OpenGL exports color as DMA-BUF images through the renderer
source's ``ovrtx.raster.dma_buf_output.v2`` extension, without copying pixels and without CUDA. With
``cpu_readback`` off, frames it exported carry no host pixels. Hosts where export is unavailable,
including every host outside Linux, get host pixels instead.

The library
-----------

The renderer library, ``libisaacsim-rendering-lite-gl-provider.so`` or
``isaacsim-rendering-lite-gl-provider.dll``, exports exactly the OVRTX C ABI functions and binds its
own calls to its own functions, so it renders beside the RTX library in one process. Each renderer
owns a worker thread that owns its OpenGL context; calls from any thread run there, and every
operation completes before its call returns. Functions OpenGL cannot serve fail with an error that
names them: those of a renderer-owned USD stage (``ovrtx_open_usd_from_file`` and the like, and
``ovrtx_step``), attribute access, ``ovrtx_query_prims`` and data providers. The C ABI's pickability,
selection-outline and ``ovrtx_reset`` calls succeed, though nothing is outlined. Host memory is
the only mapping target; CUDA mappings fail.

Hosts without a GPU
-------------------

On Linux, OpenGL selects an NVIDIA EGL device first, then another hardware EGL device. Without
either, it uses Mesa's software EGL device (llvmpipe, from Ubuntu's ``libegl-mesa0`` package). That
device renders on the CPU at lower frame rates, and OpenGL skips 4x MSAA on it. Keep
``cpu_readback`` enabled there. To test this path on a GPU host, set ``ISAACSIM_LITE_GL_FORCE_SOFTWARE=1``
before the process creates its first renderer.

On Windows, OpenGL renders in a hidden window through the GPU driver's OpenGL 4.1 context and has no
software fallback, so it needs a GPU with an OpenGL 4.1 driver.

Measure large-scene rendering
-----------------------------

OpenGL keeps unchanged mesh constants, light data, and draw batches between frames. Camera
visibility uses cached bounds and a bounding-box hierarchy for larger scenes. Small moving
scenes use a linear bounds test. Scene membership and parent relationships are still checked;
these checks can run concurrently without treating a physics update as proof that nothing else changed.

Set these variables before you create a renderer to compare individual paths. When a new renderer
takes over an idle OpenGL renderer, the idle renderer re-reads the ``ISAACSIM_LITE_GL_*`` variables in this table,
``ISAACSIM_LITE_GL_BACKFACE_CULL``, and ``ISAACSIM_LITE_GL_FLOOR_CHECKER`` from the environment at that moment:

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Variable
     - Effect
   * - ``OVR_SCENE_PROOF_OPTIMIZATIONS=0``
     - Run membership and parent checks sequentially and use ordinary metadata-ID collection.
   * - ``ISAACSIM_LITE_GL_RETAINED_SCENE=0``
     - Upload mesh and light data each frame and use the ordinary shadow-cache invalidation.
   * - ``ISAACSIM_LITE_GL_RETAINED_BATCHES=0``
     - Use ordinary draw runs and material-index binding instead of retained batches and equivalent-material reuse.
   * - ``ISAACSIM_LITE_GL_SPATIAL_CULLING=0``
     - Test each mesh against the camera each frame, without the visibility cache or hierarchy.

``ISAACSIM_LITE_GL_PROFILE=1`` reports draw counts, mesh uploads, gathered slots, and retained batching.
It adds synchronization and logging overhead. Use separate unprofiled runs to measure throughput;
its synchronized host timings are not pure GPU execution times.

.. toctree::
   :maxdepth: 1

   api_cpp
