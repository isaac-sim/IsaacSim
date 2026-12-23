..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

.. _isaacsim-viewports-visualizers-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

All declarations are in the ``isaacsim::viewports::visualizers`` namespace. Native backends and
hosts use the same manager as Python, without a Python interpreter.

.. code-block:: cpp

    #include <isaacsim/viewports/visualizers/CommandLedger.hpp>
    #include <isaacsim/viewports/visualizers/VisualizerManager.hpp>

    namespace vm = isaacsim::viewports::manager;
    namespace vz = isaacsim::viewports::visualizers;

.. _isaacsim-viewports-visualizers-api-cpp-backends:

Backends
========

A native backend implements ``VisualizerBackend``, a ``manager::ViewportConnection`` that also
receives the complete debug scene. ``replaceScene`` gets a JSON object that maps each object
identifier to its value. Override ``readFrame``, ``pickingCapabilities``, and ``pick`` as for any
viewport connection when the backend provides frames or picking:

.. code-block:: cpp

    class SceneLog final : public vz::VisualizerBackend
    {
    public:
        vm::Metadata describe() const override { return { { "type", "embedded" } }; }
        void setDemand(bool visible, uint32_t width, uint32_t height) override { /* resize the viewer */ }
        void replaceScene(const vm::Metadata& objects) override { m_objects = objects; /* draw them */ }
        void close() override { /* release this subscription */ }

    private:
        vm::Metadata m_objects;
    };

.. _isaacsim-viewports-visualizers-api-cpp-scenes:

Scenes and edits
================

``VisualizerManager`` registers each visualizer as a source of a ``manager::ViewportManager``. The
factory runs each time the source connects, when its first viewport opens after all earlier
viewports closed, and the backend then receives each complete scene, except one that another
backend replaced from inside ``replaceScene`` before the delivery reached it. A ``PropertyWriter``
receives the bound prim path, the attribute, the edit's value, and the scene generation in which
the edit began. It must apply the value only while that generation is current:

.. code-block:: cpp

    auto viewports = std::make_shared<vm::ViewportManager>();
    uint64_t generation = 1;
    auto write = [&](const std::string& path, const std::string& attribute, const vm::Metadata& value,
                     uint64_t editGeneration) -> vm::Metadata
    {
        const bool current = editGeneration == generation;
        // When current, write value to the attribute of the prim at path.
        return { { "applied", current } };
    };
    vz::VisualizerManager visualizers(viewports, [&] { return generation; }, write);
    visualizers.registerVisualizer("debug", [] { return std::make_shared<SceneLog>(); }, "Debug", "native");
    visualizers.putObject("debug", "marker", { { "value", { 0.0, 0.0, 1.0 } } });
    visualizers.bindProperty("debug", "marker", "/World/Marker", "xformOp:translate");

    const auto edit = visualizers.beginEdit("debug", "marker", "session-1");
    visualizers.updateEdit("debug", edit, { 0.0, 0.5, 1.0 }, "session-1");
    const auto receipt = visualizers.commitEdit("debug", edit, "session-1"); // {"applied": true}

Scenes, previews, and receipts are ``manager::Metadata`` values, which are ``nlohmann::json``
objects. An unknown visualizer, object, or edit throws ``manager::ResourceNotFound``, except in
``cancelEdit``, which ignores an unknown edit. Another owner's edit throws
``manager::PermissionError``, and an invalid argument or a conflicting change throws
``std::invalid_argument``. Exceptions from the property writer propagate, and the edit is
consumed. Every connected backend receives each scene. When a backend's ``replaceScene`` throws,
the other backends still receive the scene, ``putObject`` and ``removeObject`` keep the change and
rethrow the first exception, and ``commitEdit`` reports it in the receipt's ``presentation_error``
instead. A backend's ``replaceScene`` can change the scene itself; the backends after it then
receive only the newer scene, and the first exception of all the nested deliveries is still
reported. An edit expires after 60 seconds without an update, and a visualizer holds at most 128
live edits, 16 per owner.

Create the manager with ``std::make_shared`` when native code keeps a ``std::weak_ptr`` to it.
Before you unload a backend, stop the viewport manager. ``waitStopped`` returns ``false`` when
callbacks are still running at the timeout; keep the backend loaded in that case, and call
``waitStopped`` again later:

.. code-block:: cpp

    viewports->stop();
    if (viewports->waitStopped(std::chrono::seconds(5)))
    {
        // No backend callback is running; unload the backend here.
    }

.. _isaacsim-viewports-visualizers-api-cpp-command-ledger:

Command ledger
==============

``CommandLedger`` deduplicates scene commands by identifier. ``reserve`` returns a
``CommandReservation``: the command's ``CommandReceipt``, whether this call reserved it first, and
the identifier of a completed command that it evicted to make room. Only the first caller runs the
command and completes the receipt:

.. code-block:: cpp

    vz::CommandLedger ledger(256);
    const auto reservation = ledger.reserve("command-1", R"({"action": "move"})");
    if (reservation.first)
    {
        reservation.receipt->resolve({ { "moved", true } });
    }
    // A retry with the same identifier and signature receives the same receipt.
    if (reservation.receipt->wait(std::chrono::seconds(5)))
    {
        const auto status = ledger.status("command-1"); // {"state": "applied", "result": {"moved": true}}
    }

Identifiers have 1 to 128 bytes. ``reserve`` throws ``std::invalid_argument`` for an identifier
of the wrong length, a repeated identifier with a different signature, or a ledger full of pending
commands. A full ledger evicts its oldest completed command, and ``status`` then reports
``"unknown"`` for it. Resolving or rejecting a receipt twice throws ``std::logic_error``.
