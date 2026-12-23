..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

isaacsim-viewports
==================

Use ``isaacsim-viewports`` to share rendering outputs between independently owned viewports,
deliver frames to local and remote clients, and edit scenes through interactive visualizers. The
library does not need Kit or Electron. The managers and presentation providers have C++ APIs with
optional Python bindings. Importing the managers does not load a renderer SDK.

Use the common Python types directly from ``isaacsim.viewports``:

- ``Viewport`` owns a source and its optional camera navigation.
- ``RenderProductSource`` reads rendered outputs from a context, and ``RenderVarDescription``
  describes one of them.
- ``CallbackSource`` supplies images from an application callback, and ``DemandCallback`` is the
  type of its optional demand callback.
- ``CameraNavigation`` sets the camera path and initial view.
- ``ViewportFrame`` holds a captured image and its metadata.

For example, import the viewport with ``from isaacsim.viewports import Viewport``.
These are the same types exported by ``adapters`` and ``manager``. Importing the package alone
does not load those submodules. The specialized APIs remain in the modules below.

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Module
     - Purpose
   * - ``isaacsim.viewports.manager``
     - ``ViewportManager`` shares one connection per source between owner-scoped viewports.
       ``ViewportFrame`` keeps an image with its capture metadata. See
       :ref:`isaacsim-viewports-manager`.
   * - ``isaacsim.viewports.adapters``
     - ``Viewport`` shows a RenderProduct or callback frames, with camera navigation and click
       rays. Lower-level adapters read context frames and embed loopback web viewers. See
       :ref:`isaacsim-viewports-adapters`.
   * - ``isaacsim.viewports.visualizers``
     - ``VisualizerManager`` keeps debug scenes and transactional edits. ``CommandLedger`` keeps
       scene-command receipts. See :ref:`isaacsim-viewports-visualizers`.
   * - ``isaacsim.viewports.presentation``
     - Presentation negotiation, shared frame buffers, local texture transfer, and image codecs.
       See :ref:`isaacsim-viewports-presentation`.
   * - ``isaacsim.viewports.video``
     - ``WebRtcSession`` streams frames to browsers as H.264 or VP8 video, and ``VideoEncoder``
       encodes frames for other transports. See :ref:`isaacsim-viewports-video`.
   * - ``isaacsim.viewports.authoring``
     - Orbit navigation, live manipulation, property inspection, and persistent USD edits. See
       :ref:`isaacsim-viewports-authoring`.

To show a simulation in a desktop or browser window, use ``isaacsim.viewer``, which
combines these modules. See :ref:`isaacsim-viewer`.

All viewports of a source share one connection, and each viewport has an owner lease. See
:ref:`isaacsim-viewports-manager-subscription-lifetime`. Visualizer edits stay private previews
until a commit writes them to your scene. See :ref:`isaacsim-viewports-visualizers-bind` and
:ref:`isaacsim-viewports-visualizers-command-ledger`. Owner identifiers are not credentials, so the
application must authenticate callers and authorize edits.

.. _isaacsim-viewports-adapters-and-dependencies:

Adapters and dependencies
-------------------------

``ViewportConnection`` is the protocol for rendering outputs; ``ImageConnection`` adds frame reads
and ``PickingConnection`` adds picking. ``VisualizerBackend`` is the protocol for interactive debug
scenes. The managers accept compatible adapters from this library or from
separately distributed packages.

``isaacsim.viewports.adapters.ContextOutput`` reads frames that a renderer participant (OVRTX, OpenGL,
or Vulkan) or a sensor publishes into a data context, without importing a renderer.
``EmbeddedVisualizer`` describes an existing loopback HTTP viewer and can forward debug objects to a
callback. It does not start a Viser or Rerun server. This library does not include dedicated Viser,
Rerun, or OVSensors SDK adapters.

``isaacsim.viewports.video`` calls NVENC and libvpx directly, and libdatachannel manages WebRTC.
FFmpeg, aiortc, and PyAV are not runtime dependencies. See :ref:`isaacsim-viewports-stream-video`.

The application supplies HTTP routes, permissions, scene writes, and browser presentation. For
renderer-side GPU export and image retirement, see :ref:`native-presentation-lifecycle`.

.. _isaacsim-viewports-cpp:

Use the stack from C++
----------------------

Link the installed CMake targets ``isaacsim::viewports-manager``,
``isaacsim::viewports-visualizers``, and the adapters or presenters that you use. Include their
public headers under ``isaacsim/viewports``. Native applications do not initialize Python.

1. Register a source with ``ViewportManager::registerSource`` and a native connection factory.
2. Open a consumer subscription and pass its retained frames to a presenter.
3. To read frames that a renderer participant or ``StageRenderer`` publishes as context
   attributes, use ``adapters::ContextOutput``. Close the producer before you release the borrowed
   stage.
4. Before you destroy resources that connection factories use, call ``stop`` and then
   ``waitStopped``, and destroy them only when it returns ``true``. After a timeout, call
   ``waitStopped`` again later.

Frames keep ``common::array::Array`` storage and optional native image handles. Keep a frame until
the consumer's last device use completes, and call its ``FrameStorage::waitReady`` operation before
that use. Call ``manager::readPixels`` only when you need CPU pixels.

Each module's C++ guide shows its native API:

- :ref:`isaacsim-libraries-isaacsim-viewports-adapters-api-cpp` for frame outputs, embedded
  viewers, and gizmo overlays.
- :ref:`isaacsim-libraries-isaacsim-viewports-presentation-api-cpp` for route negotiation, shared
  frame buffers, texture descriptors, and image encoders.
- :ref:`isaacsim-libraries-isaacsim-viewports-video-api-cpp` for video encoders and WebRTC
  sessions.
