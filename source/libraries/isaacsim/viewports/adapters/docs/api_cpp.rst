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

.. _isaacsim-viewports-adapters-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

All declarations are in the ``isaacsim::viewports::adapters`` namespace. Native hosts use the same
outputs, embedded viewers, and overlays as Python, without a Python interpreter. Outputs are
``manager::ViewportConnection`` implementations that a ``manager::ViewportManager`` reads, and
backends are ``visualizers::VisualizerBackend`` implementations that a
``visualizers::VisualizerManager`` creates. ``Viewport``, ``RenderProductSource``,
``CallbackSource``, and ``CameraNavigation`` are Python only.

.. code-block:: cpp

    #include <isaacsim/viewports/adapters/EmbeddedVisualizer.hpp>
    #include <isaacsim/viewports/adapters/GizmoOverlay.hpp>
    #include <isaacsim/viewports/adapters/RendererOutput.hpp>

    namespace va = isaacsim::viewports::adapters;
    namespace vm = isaacsim::viewports::manager;
    namespace vz = isaacsim::viewports::visualizers;

.. _isaacsim-viewports-adapters-api-cpp-outputs:

Outputs
=======

A ``ContextOutput`` reads the frames that a renderer publishes for one RenderVar of a product into a
borrowed ``common::interfaces::IData`` context. It never creates or stops a renderer. A
``RendererOutput`` makes an output from application callbacks, and a ``CameraOutput`` attaches the
camera of each capture to the frames of another output:

.. code-block:: cpp

    const std::string product = "/Camera/RenderProduct";
    auto output = std::make_shared<va::ContextOutput>(context, product + "/LdrColor", product);
    std::optional<vm::ViewportFrame> frame = output->readFrame(); // std::nullopt before the first publication
    output->selectRenderVar(product + "/DistanceToImagePlaneSD"); // from the next read on

    auto drawn = std::make_shared<va::RendererOutput>(
        [&]() -> std::optional<vm::ViewportFrame> { return latestFrame(); }, // std::nullopt when none is ready
        [&](bool visible, uint32_t width, uint32_t height) { resize(visible, width, height); });

    // cameraOf returns the std::optional<vm::CameraSnapshot> recorded for a capture.
    va::CameraOutput calibrated(drawn, [&](const vm::ViewportFrame& frame) { return cameraOf(frame.frameId); });
    calibrated.close(); // Also closes drawn.

``ContextOutput`` returns the same retained frame until the context publishes a new identity, and
``std::nullopt`` when nothing is published, the payload is no longer retained, or the context
advanced between the reads of the identity and the payload. Its constructor throws
``std::invalid_argument`` for a null context or an empty path, and
``common::interfaces::StatusError`` when the RenderVar's ``sourceName`` or the product's
``resolution`` cannot be read. ``readFrame`` throws ``StatusError`` for other read failures and for
a render error that the producer reported in the payload, and
``std::invalid_argument`` for a malformed publication.

``setDemand`` throws ``std::invalid_argument`` for a dimension outside [1, 8192]. ``close`` sends one
hidden demand at the last requested size, and later reads return ``std::nullopt``. ``CameraOutput``
validates each frame with ``manager::validateFrame`` after it attaches the camera.
``RendererOutput::describePreview`` and ``RendererOutput::previewPixels`` are static, and convert
depth, distance, and normal outputs to float32 RGB for display.

.. _isaacsim-viewports-adapters-api-cpp-backends:

Visualizer backends
===================

An ``EmbeddedVisualizer`` describes an existing ``http://127.0.0.1`` viewer and forwards each scene
to an optional writer. A ``GizmoOverlay`` draws the handles of one scene over captured images and
turns pointer events into edits of the visualizer manager, which it does not keep alive:

.. code-block:: cpp

    auto viewer = std::make_shared<va::EmbeddedVisualizer>(
        "http://127.0.0.1:8080", [&](const vm::Metadata& objects) { sendScene(objects); }, [&] { stopServer(); });

    auto overlay = std::make_shared<va::GizmoOverlay>(visualizers, "handles");
    visualizers->registerVisualizer("handles", [overlay] { return overlay; }, "Handles", "overlay");
    if (frame) // the frame read above, with its CPU RGBA8 (height, width, 4) pixels
    {
        auto image = overlay->compose(*frame, pixels); // a copy of the pixels with the handles drawn
    }
    if (overlay->pointer("down", 0.5, 0.5)) // true: navigation ignores the event
    {
        overlay->pointer("move", 0.6, 0.6);
        overlay->pointer("up", 0.6, 0.6); // commits through the manager's property writer
    }

``EmbeddedVisualizer`` throws ``std::invalid_argument`` for another URL, and ``close`` runs the
cleanup once. ``GizmoOverlay::pointer`` throws ``std::invalid_argument`` for an event other than
``"down"``, ``"move"``, ``"up"``, or ``"cancel"``, a coordinate that is not finite, or a world-space
drag without a captured camera. Once the visualizer manager is released, ``compose`` and a pointer
event that begins, updates, or commits an edit throw ``std::runtime_error``. ``compose`` throws
``manager::ResourceNotFound`` when the scene is not registered.
