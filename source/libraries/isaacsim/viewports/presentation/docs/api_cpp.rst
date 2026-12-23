..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

   Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

   http://www.apache.org/licenses/LICENSE-2.0

   Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.

.. _isaacsim-viewports-presentation-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

All declarations are in the ``isaacsim::viewports::presentation`` namespace. Native hosts use the
same negotiation, shared buffers, texture transport, and encoders as Python, without a Python
interpreter. Frames are ``manager::ViewportFrame`` values and pixels are ``common::array::Array``
values.

.. code-block:: cpp

    #include <isaacsim/viewports/presentation/FrameEncoder.hpp>
    #include <isaacsim/viewports/presentation/LocalTextureServer.hpp>
    #include <isaacsim/viewports/presentation/NvJpegEncoder.hpp>
    #include <isaacsim/viewports/presentation/Presentation.hpp>
    #include <isaacsim/viewports/presentation/SharedFrameBuffer.hpp>

    namespace vm = isaacsim::viewports::manager;
    namespace vp = isaacsim::viewports::presentation;

.. _isaacsim-viewports-presentation-api-cpp-negotiate:

Routes
======

``negotiate`` returns the index of the preferred producer offer that the consumer also lists and
that meets the request. It applies the deployment's transport order and then the codec order that
:ref:`isaacsim-viewports-presentation-negotiate` describes. A ``PresentationRegistry`` keeps one
factory per offer and runs only the selected factory, with the options that you pass to ``open``:

.. code-block:: cpp

    class Stream final : public vp::PresentationSession
    {
    public:
        void close() override { /* stop delivery and release resources */ }
    };

Register a provider for each offer, then open the session that negotiation selects:

.. code-block:: cpp

    const vp::PresentationOffer jpeg{ "http", "jpeg", "cpu", false, false };
    const vp::PresentationOffer png{ "http", "png" };
    vp::PresentationRegistry registry;
    registry.registerProvider(jpeg, [](const vm::Metadata& options) { return std::make_shared<Stream>(); });
    registry.registerProvider(png, [](const vm::Metadata& options) { return std::make_shared<Stream>(); });

    vp::PresentationRequest lossless;
    lossless.lossless = true;
    auto [offer, session] = registry.open({ jpeg, png }, vp::Deployment::eRemote, lossless, { { "width", 1280 } });
    // offer.codec == "png"
    session->close();

    const size_t index = vp::negotiate({ jpeg, png }, { jpeg, png }, vp::Deployment::eRemote); // 0, jpeg

``negotiate`` and ``open`` throw ``std::invalid_argument`` when no offer qualifies or the deployment
is not a ``Deployment`` enumerator. ``registerProvider`` throws ``std::invalid_argument`` for an
empty factory or an offer that is already registered. ``open`` throws ``std::runtime_error`` when
the factory returns no session, and exceptions from the factory propagate unchanged.

.. _isaacsim-viewports-presentation-api-cpp-shared-buffer:

Shared frame buffers
====================

A ``SharedFrameBuffer`` holds 2 to 16 slots of 1 byte to 512 MiB each in anonymous shared memory.
Another process attaches with handles that you duplicate into it, for example with ``SCM_RIGHTS``
on Linux. ``getHandles`` returns borrowed handles that stay valid while the buffer exists, and the
attaching constructor duplicates the handles that it receives:

.. code-block:: cpp

    vp::SharedFrameBuffer producer(1280 * 720 * 4);
    vp::SharedFrameBuffer consumer(producer.getHandles()); // Normally in the receiving process.

    vm::ViewportFrame frame;
    frame.storage.pixels = pixels; // (720, 1280, 4) uint8
    frame.frameId = 1;
    const bool stored = producer.publish(frame);

    if (const auto latest = consumer.readFrame())
    {
        // latest->storage.pixels aliases the slot, which stays leased while any copy of the array lives.
    }

``publish`` copies color, and optional float32 CPU depth, into a slot that no reader leases, and
returns ``false`` when every other slot is leased. ``readFrame`` returns ``std::nullopt`` before the
first publication. Out-of-range sizes, unsupported layouts, metadata larger than 4096 bytes, and
handles of another mapping throw ``std::invalid_argument``. Operating-system failures throw
``std::system_error``.

.. _isaacsim-viewports-presentation-api-cpp-local-textures:

Texture descriptors
===================

On Linux, a ``LocalTextureServer`` answers requests from processes of the same user on a private
Unix socket. The reader runs on the server's thread and returns metadata, the descriptors to send,
and an owner that keeps the exported storage alive until they are sent:

.. code-block:: cpp

    vp::LocalTextureServer server(
        [&](const vm::Metadata& request)
        {
            // Authenticate the request first.
            return vp::TextureResponse{ { { "width", 1280 }, { "height", 720 } }, { descriptor }, exportOwner };
        });
    const std::string path = server.getPath(); // Give this path to the consumer.
    server.close();

An exception from the reader, a request that is not a JSON object, and a response over 8192 bytes
of metadata or four descriptors are sent to the client as an ``{"error": ...}`` reply. The
constructor throws ``std::invalid_argument`` for an empty reader or an over-long socket path, and
``std::runtime_error`` on other platforms or when the runtime directory is not private.

.. _isaacsim-viewports-presentation-api-cpp-images:

Image encoders
==============

``FrameEncoder`` encodes CPU RGBA8 arrays with libjpeg-turbo and libpng. ``"auto"`` falls back to
PNG after a JPEG failure and records the reason in ``getJpegError``; ``"jpeg"`` and ``"png"`` use
only that codec. The second constructor takes an external JPEG provider, such as an
``NvJpegEncoder``, and a cleanup callback that the first ``close`` runs:

.. code-block:: cpp

    vp::FrameEncoder encoder("auto", 90);
    const vp::EncodedImage image = encoder.encode(pixels); // image.encoding is "jpeg" or "png"
    const std::vector<uint8_t> pngBytes = vp::encodePng(pixels);

    auto nvjpeg = std::make_shared<vp::NvJpegEncoder>(std::vector<std::string>{}, std::vector<std::string>{}, 90, 0);
    vp::FrameEncoder gpu([nvjpeg](const isaacsim::common::array::Array& rgba) { return nvjpeg->encode(rgba); },
                         std::nullopt, [nvjpeg] { nvjpeg->close(); });

``NvJpegEncoder`` loads nvJPEG and the CUDA runtime when you construct it. Empty candidate lists
search the ``ISAACSIM_NVJPEG_LIBRARY`` and ``ISAACSIM_CUDART_LIBRARY`` overrides and then the
platform library names. It throws ``std::invalid_argument`` for a quality outside 1 to 100 or a
negative device before it loads anything, and ``std::runtime_error`` when a library or one of its
functions is missing, the CUDA device cannot be selected, including a device that does not exist, or
initialization fails. CUDA failures are reported as ``std::runtime_error``, not as
``CudaRuntimeError``. Encoders throw ``std::invalid_argument`` for pixels of another shape, type, or
device.
