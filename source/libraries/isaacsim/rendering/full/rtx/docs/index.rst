.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-rendering-full-rtx:

RTX renderer library (full tier)
================================

Use ``isaacsim.rendering.full.rtx`` for all camera outputs in real-time and path-traced modes, and
for lidar, radar, and acoustic sensors. See :ref:`isaacsim-rendering-compare`.

The ``isaacsim-rendering-full-rtx`` package (CMake group ``isaacsim_rendering_full_rtx``) makes
the RTX renderer from ``ovrtx`` available to the :ref:`renderer participant
<isaacsim-rendering-manager>` and the :ref:`direct stage renderer
<isaacsim-rendering-manager-render-directly>`. Install the package directly or select the
``full-rtx`` extra of ``isaacsim-rendering``.

.. _isaacsim-rendering-full-rtx-install:

Install the runtime
-------------------

Install the package and its required runtime with
``pip install "isaacsim-rendering[full-rtx]"``.
For OpenGL and RTX, use ``isaacsim-rendering[lite-gl,full-rtx]``. A bare ``isaacsim-rendering``
installation contains no renderer library. Installing ``isaacsim-rendering-full-rtx`` directly also
installs the runtime.

Render with RTX
---------------

Import ``isaacsim.rendering.full.rtx`` before you create or populate the first OVStage stage. The
import loads the runtime and registers its renderer schemas. Then assign an ``RtxConfig`` to the
configuration of a participant or of a ``StageRenderer``:

.. literalinclude:: snippets/configure.py
   :language: python
   :start-after: # [start-configure]
   :end-before: # [end-configure]

``RtxConfig`` has no settings of its own. Renderers use the copy of the runtime's
``libovrtx-dynamic`` library that the process already loaded, such as the one the Python import
loads. Without one, they use the library that the ``ISAACSIM_FULL_RTX_LIBRARY`` environment variable
names when that is set and not empty, and otherwise ``libovrtx-dynamic`` on the library search
path. The library opens with global symbols, as its plugins require.

Native applications include ``isaacsim/rendering/full/rtx/RtxConfig.hpp``. Before the first stage,
they call ``isaacsim::rendering::manager::registerRendererSchemas(RtxConfig())``. They set
``ISAACSIM_FULL_RTX_LIBRARY`` to the absolute path of the runtime's library, or put the library on the
library search path.

``RENDERER_ID``, ``"full.rtx"`` (C++ ``isaacsim::rendering::full::rtx::g_kRendererId``), keys this
renderer's render provider in a :ref:`sensor participant <isaacsim-sensors-rendered>`, and the
rendered sensors author it as their provider token by default. The constant needs no runtime package.

Without the runtime package, for example after ``--no-deps``, the module still imports, and using
``RtxConfig`` raises ``ModuleNotFoundError`` that names the missing package.
