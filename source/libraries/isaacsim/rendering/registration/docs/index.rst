.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-rendering-registration:

Renderer library configuration
==============================

``isaacsim.rendering.registration``, in the ``isaacsim-rendering`` distribution, defines
``ProviderConfig``. A ``ProviderConfig`` names a library that implements the OVRTX C ABI, and
renderer library packages derive their settings from it. The
:ref:`renderer participant <isaacsim-rendering-manager>` loads the library that its
``RendererConfig.provider_config`` names. A renderer library's native configuration depends only
on this module, not on the participant. Each renderer library's guide says when its schemas are
registered: on import of its Python module, or when one of its renderers first attaches to a stage.

Name a library
--------------

``ProviderConfig(library)`` takes the absolute path of a library, or a file name that the
configuration resolves. Renderers reject an empty name. Each library loads once per process and
stays loaded; absolute paths that name one file share that library however they are spelled.

Every library exports the same OVRTX C ABI names. The base configuration opens its library with
local symbols, so the library must bind calls to its own functions. On Linux, link it, for example,
with ``-Bsymbolic-functions`` and give it no SONAME that matches another library's file name. On
Windows, where modules are found by file name, give each library its own file name.

Add library settings
--------------------

In C++, a library's settings derive from ``ProviderConfig`` and override these methods:

- ``apply()`` sets the settings on a renderer. It runs once the renderer is created and before it
  renders, and again for each replacement. It looks up the library's extension tables through
  ``ProviderExtensions::queryExtension()``. A renderer keeps the settings applied to it and is
  reused or reconfigured only by settings of the same type, so ``apply()`` sets every setting the
  configuration owns. When a replacement fails, the renderer applies the current settings again to
  set back anything the failed replacement changed; if that also fails, the settings are unspecified
  until a later replacement succeeds. Check values before changing any setting where possible. An
  exception counts as a failure.
- ``clone()`` copies the configuration with its settings. ``copy()`` calls it and raises
  ``std::invalid_argument`` when the copy would lose the derived type.
- ``openLibrary()``, optionally, opens the library differently, for example with global symbols or
  by sharing a copy that another component already loaded.
- ``supportsSelectionOutline()``, optionally, returns false for a library whose selection functions
  fail, so a renderer reports that it draws no selection outlines before it loads the library.

The Python bindings keep a C++ copy, made with ``copy()``, of every configuration assigned from
Python, so renderers never hold Python objects, and return a copy whenever Python reads one, so
Python never changes the settings a renderer uses. They raise ``ValueError`` for a configuration whose
``clone()`` would lose its settings. A Python subclass of a configuration keeps only its C++
settings.

Export DMA-BUF images
---------------------

``isaacsim/rendering/registration/DmaBufOutput.h`` is a C header that defines the
``isaacsim.rendering.dma_buf_output.v1`` extension. A renderer library that returns its table from
``ovrtx_query_extension()`` lets the renderer participant present its RGBA8 outputs locally on
Linux without copying pixels: the participant enables the output before a step, leases each image
as a DMA-BUF, and publishes it beside or instead of host pixels. The participant prefers this
extension, and also presents through the renderer source's ``ovrtx.raster.dma_buf_output.v2``,
which the Isaac Sim OpenGL and Vulkan libraries offer on Linux. A lease owns its allocation until it
is released once, after every consumer finished its GPU reads, across result destruction and
renderer shutdown. Its descriptor is borrowed. ``copy_to_host()`` reads packed RGBA8 pixels from a
lease whose output kept its host pixels or whose allocation is linear, and may fail for a tiled
allocation without host pixels. ``abandon()`` keeps the library from reusing an
allocation that a consumer may still read. The header uses the OVRTX C ABI types, so it requires
the OVRTX headers of the ovrtx distribution.
