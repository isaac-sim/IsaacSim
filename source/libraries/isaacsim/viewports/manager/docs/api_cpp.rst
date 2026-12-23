..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

.. _isaacsim-viewports-manager-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

All declarations are in the ``isaacsim::viewports::manager`` namespace. Native producers and hosts
use the same manager as Python, without a Python interpreter.

.. code-block:: cpp

    #include <isaacsim/viewports/manager/Frame.hpp>
    #include <isaacsim/viewports/manager/ViewportManager.hpp>

    namespace vm = isaacsim::viewports::manager;

.. _isaacsim-viewports-manager-api-cpp-connection:

Connections and sources
=======================

A native producer implements ``ViewportConnection``. ``describe``, ``setDemand``, and ``close`` are
required. Override ``readFrame`` for an image connection, and ``pickingCapabilities`` and ``pick``
to support picking. By default, ``readFrame`` throws ``std::logic_error``, ``pickingCapabilities``
reports every operation as unsupported, and ``pick`` throws ``std::invalid_argument``. The manager
serializes the calls on one connection:

.. code-block:: cpp

    class Camera final : public vm::ViewportConnection
    {
    public:
        vm::Metadata describe() const override { return { { "type", "image" } }; }
        void setDemand(bool visible, uint32_t width, uint32_t height) override { /* resize */ }
        std::optional<vm::ViewportFrame> readFrame() override { return m_latest; }
        void close() override { /* release this subscription */ }

    private:
        std::optional<vm::ViewportFrame> m_latest;
    };

Register a ``ViewportSource`` whose ``connect`` factory creates the connection. The manager calls
it on a background thread when the first viewport opens:

.. code-block:: cpp

    vm::ViewportManager manager;
    auto connect = [] { return std::make_shared<Camera>(); };
    manager.registerSource({ "camera", "Camera", "native", connect });
    const auto id = manager.open("camera", "session-1").at("id").get<std::string>();
    manager.update(id, "session-1", /*visible=*/true, 1280, 720);
    if (auto frame = manager.readFrame(id, "session-1"))
    {
        auto pixels = vm::readPixels(*frame); // CPU copy only when the pixels are on a device
    }
    manager.close(id, "session-1");

State, source, and pick results are ``Metadata`` values, which are ``nlohmann::json`` objects. An
unknown viewport or source throws ``ResourceNotFound``, another owner's viewport throws
``PermissionError``, and an invalid argument throws ``std::invalid_argument``. After ``stop()``,
``registerSource`` and ``open`` throw ``std::runtime_error``. Closing an unknown viewport does
nothing.

``stop()`` closes every viewport and returns without waiting. Call ``waitStopped`` before you
unload anything that a connection factory or connection uses. It returns ``false`` when callbacks
are still running at the timeout; keep everything they use loaded in that case, and call
``waitStopped`` again later:

.. code-block:: cpp

    manager.stop();
    if (manager.waitStopped(std::chrono::seconds(5)))
    {
        // No callback is running; unload the connection factories and their resources here.
    }

.. _isaacsim-viewports-manager-api-cpp-frames:

Frames
======

``ViewportFrame`` retains pixels in ``FrameStorage`` with the capture identity, an optional
``CameraSnapshot``, and an optional ``DepthAttachment``. ``describeFrame`` serializes the metadata
without reading pixels, and ``restoreFrame`` rebuilds a frame from that metadata and received
storage. ``toRgba8`` converts CPU RGB or RGBA color to 8-bit RGBA for encoding:

.. code-block:: cpp

    const auto metadata = vm::describeFrame(frame);
    const auto restored = vm::restoreFrame(metadata, std::move(received));
    const auto rgba = vm::toRgba8(vm::readPixels(restored));

The headers under ``isaacsim/viewports/manager/nanobind/`` are shared by the Python bindings of
the ``isaacsim.viewports`` modules. They are not a supported API for other libraries.
