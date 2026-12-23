.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-common-frames-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Include ``isaacsim/common/frames/Frame.hpp`` and link ``isaacsim::common-frames``.
The helpers exchange render output through ``isaacsim::common::interfaces::Values``
without depending on a renderer implementation.

Build and publish a frame
=========================

``frameValues`` packs four arrays: publication metadata, pixels, an error message,
and an optional native-image reference. Metadata has shape ``(1, 4)`` and dtype
``uint64``. Its fields are generation, input ordinal, output ordinal, and simulation
time in nanoseconds (represented by its 64-bit pattern). Pixels gain a leading
publication dimension of one. Contiguous input pixels share their storage with the
read-only publication; a strided input may be compacted during reshaping.

.. code-block:: cpp

   #include <isaacsim/common/frames/Frame.hpp>

   namespace frames = isaacsim::common::frames;
   namespace array = isaacsim::common::array;

   const array::Array pixels(std::vector<uint8_t>{ 255, 0, 0, 255 });
   const auto publication = frames::frameValues(pixels.reshape({ 1, 1, 4 }), 1, 2, 3, 0);
   const auto decoded = frames::decodeFramePixels(publication);

``publishFrame`` accepts a world that supplies ``write`` and ``cancelArrays``.
It writes the full payload and the separately readable metadata attribute. If a
write fails, it cancels values written by that attempt, including a failed write
that reports ``mutation_started``. The caller assigns and seals ordinals and checks
the returned ``Result<void>``. Use ``publishFrameError`` to publish a failure for a
RenderVar, and ``orderedRenderVars`` to find the variables a product requests.

Read retained output
====================

``decodeFrameMetadata`` validates the identity row. ``decodeFramePixels`` removes
the leading publication dimension and returns a retained array. The pixels remain
valid while a reader retains that array. A producer error raises ``StatusError``
with ``eInternalError`` and the producer's message; malformed publications raise
``std::invalid_argument``.

``decodeFrameImage`` resolves an optional ``NativeImage`` in the current process.
The publication's reference storage retains the image, and a decoded shared pointer
can extend that lifetime. A foreign-process or expired reference returns null.
``NativeImage::describe`` exposes borrowed descriptors; transfer handles through an
OS broker before using them elsewhere. Call ``retire`` when a consumer disappears
without confirming completion of GPU reads, so the producer prevents resource reuse.
