.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-rendering-presentation:

Native presentation lifecycle
=============================

Use ``isaacsim.rendering.presentation`` for a renderer that publishes native GPU images. It keeps
image storage alive until consumers finish with it and supplies the shared synchronization and
cleanup contract used by OpenGL and OVRTX.

Your backend owns its graphics contexts, allocations, and GPU submission. The shared library
supplies completion signals, DMA-BUF ownership, deferred publication, and resource retirement. The
library has no CUDA or EGL dependency. JPEG/PNG and WebRTC stay in the image/video and application
layers.

See the :ref:`native presentation guide <native-presentation-lifecycle>` for the publication and
lifetime contract, including ``Completion``, ``DmaBufImage``, and ``DeferredImage``.
