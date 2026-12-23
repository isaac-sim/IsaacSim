.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-common-frames:

Read rendered arrays through a context
======================================

``isaacsim.common.frames`` defines the attribute convention shared by renderers and consumers.
``frame_attribute(product)`` identifies a product's output on a RenderVar, including when several
products share that variable. Pixel allocations use ``Array``. There is no separate buffer value
type.

Read an output using the ordinary context interface:

.. literalinclude:: snippets/read_output.py
   :language: python
   :start-after: # [start-read]
   :end-before: # [end-read]

The four arrays contain publication metadata, retained pixels, a UTF-8 error message
(empty on success), and an opaque native image reference (empty when unavailable).

Use ``decode_frame_metadata`` to inspect the metadata row. The row stores four unsigned
64-bit values. These represent the generation (the producer's stage ID), input ordinal,
output ordinal, and simulation time in nanoseconds. The time uses the bit pattern of a
signed 64-bit integer. The output ordinal identifies the capture.

An output-specific failure has empty pixels and a nonempty error message. Other outputs stay usable.
Producers report a failed render this way and keep stepping, so a later ordinal can publish a
recovered frame.

A GPU-only publication, with CPU readback disabled, has empty pixels and an empty error. Its image
is available through the reference in the same publication. ``ContextOutput`` resolves it without a
renderer callback.

The sibling ``:metadata`` attribute contains only the small metadata array. Producers write both
attributes as ordinary multi-array values at the same ordinal. A consumer can poll metadata without
a pixel transfer.

If the context supports timestamped reads, read metadata with ``read_with_timestamps``. Then read
the payload at that publication time.

Always validate the returned identity. If the publication expired, historical reads can report
out-of-range. Exact capture must not substitute a newer image.

The local OVStage backend keeps four recent multi-array publications, plus any pending writes
necessary to preserve the latest sealed value. Single-prim reads share the retained allocations.
Multi-prim reads assemble arrays in requested path order. An Array keeps its allocation alive
after replacement or writer shutdown. Producers must not mutate published allocations.

A native-image reference contains an opaque transport endpoint and resource identity, never a
pointer or file descriptor. Its local array storage keeps the image. Retained frames keep it
alive across replacement and renderer shutdown.

The local resolver rejects foreign endpoints. DMA-BUF descriptors are resolved locally and
transferred through the presentation broker.

A future remote context must supply transport and lease handling or request pixel arrays. A copy of
the reference integers does not transfer the GPU resource. This library does not implement a network
transport.

Configure renderer output
--------------------------

When you construct the renderer, select the output in its ``RendererConfig``, which the renderer
participant and ``StageRenderer`` share. The ``gpu_presentation`` setting enables optional native
textures. The ``cpu_readback`` setting enables CPU pixels.

CPU output is enabled by default. You must enable at least one output.

The ``isaacsim.rendering.manager`` renderer has the same two settings. Its native textures come
from the renderer library when the library exports DMA-BUF images. A library built from the renderer
source without DMA-BUF export presents host pixels instead. Otherwise they are copied from
CUDA frames, so ``gpu_presentation`` then publishes pixels in CUDA memory, and those frames keep
their pixels even with ``cpu_readback=False``. See :ref:`renderer-local-gpu-presentation`.

Render cadence is independent of readers. Viewports read the latest publication. They do not
register requests, change output configuration, render another frame, or advance simulation. Local
readers share retained storage. Slow readers can skip publications without creating a render
backlog.

Enable CPU output for browser display, recording and screenshots.

For desktop-only OpenGL, use ``gpu_presentation=True, cpu_readback=False`` to avoid CPU readback.
Unsupported native export falls back to pixels. A client-side import failure cannot enable missing
CPU output.

For browser fallback, applications must configure CPU output explicitly. Closing a reader never
changes the output of another reader.

For C++, include ``isaacsim/common/frames/Frame.hpp``. Link ``isaacsim::common-frames``. The
``frameValues`` function packs ``Values::ArrayList``. The ``decodeFrameMetadata`` function validates
the metadata identity row. ``publishFrame`` publishes payload and metadata together and cancels
incomplete publications.

.. toctree::
   :maxdepth: 1

   api_cpp
   api_python
