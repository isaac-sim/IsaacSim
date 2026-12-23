.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-rendering-lite-vk:

Vulkan renderer library (lite tier)
===================================

Use ``isaacsim.rendering.lite.vk`` to render color and depth with Vulkan. For lidar, radar, and
path tracing, use :ref:`isaacsim.rendering.full.rtx <isaacsim-rendering-full-rtx>`. See
:ref:`isaacsim-rendering-compare`.

Install ``isaacsim-rendering-lite-vk`` (CMake group ``isaacsim_rendering_lite_vk``) directly or
select the ``lite-vk`` extra of ``isaacsim-rendering``.

You need a Vulkan 1.3 driver with the ``fragmentStoresAndAtomics`` feature, which desktop GPUs
have. You can render without ray-tracing hardware or CUDA interoperability. The package includes
the Vulkan renderer and the MDL SDK runtime. For scenes with MDL materials, this runtime must load
the NVIDIA driver's CUDA library (``libcuda.so.1`` on Linux or ``nvcuda.dll`` on Windows). Scenes
without MDL materials can render without this library.

The Vulkan renderer implements the OVRTX C ABI. Use the :ref:`renderer participant
<isaacsim-rendering-manager>` from ``isaacsim.rendering.manager`` or render directly with
``StageRenderer``. The participant guide describes scheduling, frames, and picking.

Frames are published in host memory. On Linux, ``gpu_presentation`` also publishes DMA-BUF images
for local desktop display. Set ``cpu_readback`` False to omit host pixels for exported images when
only native presentation needs them; see :ref:`renderer-local-gpu-presentation`. This build has no
CUDA interop, so ``FrameDevice.CUDA`` is unavailable.

Render with Vulkan
------------------

Set ``RendererConfig.provider_config`` to a ``VkConfig``, which names the bundled provider
and carries its settings, and attach the renderer to a simulation as a participant. Import
``isaacsim.rendering.lite.vk`` before you create the first renderer; on Windows the import names
the bundled MDL runtime:

.. literalinclude:: snippets/render.py
   :language: python
   :start-after: # [start-render]
   :end-before: # [end-render]

The provider loads once per process and renders beside renderers of other libraries, such as RTX,
including on the same stage, so different viewports can use different renderers. When one of its
renderers first attaches to a stage, the provider prepares USD's environment and registers any
renderer schemas in its package. It keeps a MaterialX standard-library path that another library already
named. It adds the MDL builtin modules that another library has not already listed after that library's list,
unless the combined list would be longer than 32,766 characters, the most an environment variable holds on
Windows; the limit applies on every platform. The provider library ships separately from the settings
module and is installed in a ``lite_vk_provider`` directory beside the ``isaacsim.rendering.lite.vk`` native
module, so Windows, which finds a loaded DLL by its file name, never mistakes it for the RTX library. On
Linux it is linked without a SONAME and with ``-Bsymbolic-functions``, so its calls bind to its own copy
of the OVRTX C ABI names.

``RENDERER_ID``, ``"lite.vk"`` (C++ ``isaacsim::rendering::lite::vk::g_kRendererId``), keys this
renderer's render provider in a :ref:`sensor participant <isaacsim-sensors-rendered>`, so a sensor
whose provider token is ``RENDERER_ID`` renders with Vulkan.

Settings
--------

``ShadingSettings`` selects the shading mode and switches effects. ``ShadingMode.LIT`` shades
materials with lights, shadows, reflections and global illumination. ``DIFFUSE`` shades base color
with direct Lambert lighting and an approximate dome tint, which is the fastest lit mode.
``FLAT_DIFFUSE`` shades each triangle with its geometric normal. ``UNLIT`` shows base color only.
The ``global_illumination``, ``shadows`` and ``reflections`` switches apply to ``LIT``; the other
modes override them without changing them, so switching back to ``LIT`` restores them.

``AmbientOcclusionSettings`` controls screen-space ambient occlusion: whether it applies, and its
radius, bias, intensity and strength. It is disabled by default; set ``enabled=True`` to turn it on.
A configuration rejects values outside their ranges with ``ValueError``. Because it sets ambient
occlusion explicitly, the provider's ``OVR_SSAO`` environment variable has no effect.

Every setting applies when the renderer is created, and again whenever
``Renderer.set_provider_config()`` replaces the configuration; each takes effect at the next
frame without reopening the stage. A configuration is immutable and compares and hashes by value,
so build a new one to change a setting. Without a ``library``, a ``VkConfig`` names the
provider in that directory, in Python and in native applications alike; ``provider_library()``
returns that path.

Some renderer effects are off by default and are switched with environment variables. When the
provider loads, it sets each of these variables in the process environment unless the variable
already has a non-empty value, so a value you set always wins:

- ``OVR_INDIRECT_LIGHTING=environment``: Lit frames take indirect light from the dome.
  ``scene_probes`` or ``scene_probes_fast`` selects scene-probe global illumination.
- ``OVR_EDGE_AA=0``: no edge anti-aliasing of the final color. ``1`` enables it.
- ``OVR_DIFFUSE_SKY_VISIBILITY=0``: no ray-traced sky visibility, which shadows dome light in
  ``LIT`` but stays grainy while the camera or scene moves. ``1`` enables it.
- ``OVR_IES_NORMALIZE=0``: IES profiles follow the UsdLux ``shaping:ies:normalize`` attribute.
  ``1`` normalizes every profile as RTX does.
- ``OVR_MDL_URL_MIRROR=0``: MDL modules named by URL are not mapped to local copies. ``1`` uses
  the copy a collected stage carries.
- ``OVR_MDL_STATIC_STATE=0``: materials whose expressions read the normal, tangent frame or
  animation time fall back to the general material approximation. ``1`` bakes those expressions
  in the canonical tangent frame.

Set a variable before the process creates its first Vulkan renderer; some are read only once per
process. The provider sets the defaults with ``setenv`` while it loads; before glibc 2.41, that is not
safe against another thread reading the environment at the same time, as for the variables the
provider sets when a renderer first attaches to a stage. Child processes inherit the values the provider set. Python's ``os.environ`` does not show
them; assign a non-empty value there to change one.
Screen-space reflections are also off unless ``OVR_SCREEN_REFLECTIONS=1``.

Build from source
-----------------

Linux x86-64, Linux aarch64 and Windows x86-64 library builds compile the provider as targets of the
library build itself, from the unmodified renderer source in this module's ``source`` directory.
The build applies the Isaac Sim patches listed in ``patches/series`` to a copy in the build tree;
``excluded.txt`` lists the files ``source`` leaves out. The CMake files in this module's
``cmake`` directory describe the targets. Configure with
``-DISAACSIM_BUILD_LITE_VK=OFF`` to leave this distribution out. A wheelhouse built that way has no
``isaacsim-rendering-lite-vk`` wheel, so the ``lite-vk`` extra cannot be installed from it. The provider builds against the
OVRTX and OVStage SDKs and the OmniClient headers the libraries already pin. Everything else comes
from the ``build-driver`` Pixi environment: ``glslangValidator``, ``spirv-val`` and the Vulkan
headers; glslang, SPIRV-Tools, SPIRV-Headers, meshoptimizer, libpng and zlib from conda-forge; and
TinyEXR, meshoptimizer's cluster LOD header, the LTC tables and the official MDL SDK release from
recipes in ``deps/recipes``. The build downloads nothing itself.

The provider's ``lite_vk_provider`` directory holds private copies of the shared libraries it links, except the
``isaacsim_common`` libraries, which it finds in the parent directory, and the MDL SDK runtime in an ``mdl``
directory; the provider embeds its other data. SPIRV-Tools and
meshoptimizer have unversioned library names, so a process that has already loaded another release
of either binds the provider to that release. The MDL SDK library loads the CUDA driver
library. On Linux the provider loads that runtime from the ``mdl`` directory. On Windows, importing
``isaacsim.rendering.lite.vk`` sets ``OVR_MDL_LIBRARY``, ``OVR_MDL_DISTILLER`` and
``OVR_MDL_IMAGE_PLUGIN`` to the bundled DLLs unless they are already set to a non-empty value;
native Windows applications set them themselves. Vulkan has not qualified Windows GPU rendering.
