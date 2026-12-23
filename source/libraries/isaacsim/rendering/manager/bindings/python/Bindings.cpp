// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/nanobind/Checked.hpp>
#include <isaacsim/common/interfaces/nanobind/InterfaceBindings.hpp>
#include <isaacsim/rendering/manager/Frame.hpp>
#include <isaacsim/rendering/manager/Renderer.hpp>
#include <isaacsim/rendering/manager/StageRenderer.hpp>
#include <isaacsim/rendering/registration/ProviderConfig.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace nb = nanobind;

namespace
{

namespace interfaces = isaacsim::common::interfaces;
namespace manager = isaacsim::rendering::manager;
namespace registration = isaacsim::rendering::registration;

using isaacsim::common::interfaces::bindings::checked;

/** @brief Run a native call without the GIL, then return its value or raise StatusError. */
template <class Call>
auto released(Call&& call)
{
    std::optional<decltype(call())> result;
    {
        nb::gil_scoped_release release;
        result.emplace(call());
    }
    return checked(std::move(*result));
}

/**
 * @brief A separate copy of settings, so Python and renderers never share one configuration object.
 * @details Settings assigned from Python are copied so that no renderer thread releases a Python object; settings
 * returned to Python are copied so that Python cannot change the settings a renderer uses.
 */
std::shared_ptr<const registration::ProviderConfig> owned(const registration::ProviderConfig* config)
{
    return config ? config->copy() : nullptr;
}

} // namespace

NB_MODULE(_bindings, module)
{
    module.doc() = "Renderer participant that renders an OVStage simulation, and access to the frames it publishes.";
    // The participant base and rate types are registered by the common interface bindings, as is the
    // data access base, and the renderer library configuration by the registration bindings.
    nb::module_::import_("isaacsim.common.interfaces");
    nb::module_::import_("isaacsim.rendering.registration");

    module.attr("PICK_REQUEST_ATTRIBUTE") = std::string(manager::g_kPickRequestAttribute);
    module.attr("PICK_RESULT_ATTRIBUTE") = std::string(manager::g_kPickResultAttribute);

    nb::enum_<manager::FrameDevice>(module, "FrameDevice", "Memory that rendered frames are published in.")
        .value("CPU", manager::FrameDevice::eCpu, "Host memory.")
        .value("CUDA", manager::FrameDevice::eCuda,
               "Memory of the rendering CUDA device; managed Array access enforces producer readiness.");

    nb::class_<manager::RendererConfig>(
        module, "RendererConfig", "Renderer library, rate, render products, and frame memory of a Renderer participant.")
        .def(nb::init<>(), "Create the default configuration: 60 Hz, CPU frames, no products, and no renderer library.")
        .def_rw("rate", &manager::RendererConfig::rate, "Exact frame rate as a RationalRate.")
        .def_rw("render_products", &manager::RendererConfig::renderProducts,
                "Paths of the RenderProduct prims to render, each listed once; may be empty when products are added at "
                "runtime with add_product().")
        .def_rw("device", &manager::RendererConfig::device,
                "Memory that frames are published in, unless gpu_presentation needs CUDA frames.")
        .def_rw("gpu_presentation", &manager::RendererConfig::gpuPresentation,
                R"doc(Publish RGBA8 outputs with a DMA-BUF image for local desktop presentation on Linux, when supported.

A renderer library that exports DMA-BUF images itself supplies them in either frame memory. A library built from the
renderer source without DMA-BUF export, such as OpenGL and Vulkan outside Linux, keeps ``device`` and publishes host
pixels, which needs CPU frames, since such a library cannot map its frames to CUDA. For any other library, such as the
RTX renderer, the participant copies CUDA frames into DMA-BUF images, so it stores frames in CUDA memory regardless of
``device``. The choice is made when the participant is initialized and loads its library. Frames keep their pixels for
image/video consumers unless ``cpu_readback`` is False.

Example:

.. code-block:: python

    >>> from isaacsim.rendering import manager

    >>> config = manager.RendererConfig()
    >>> config.gpu_presentation = True)doc")
        .def_rw("cpu_readback", &manager::RendererConfig::cpuReadback,
                R"doc(Publish pixels beside native images, for browser display, recording and screenshots; True by default.

When False, outputs that the renderer library exported as DMA-BUF images publish an empty pixel array with the native
image. When every product of a render presents natively, the library may also skip producing host pixels. Outputs
without such an image, including images copied from CUDA frames and outputs whose export failed, still publish pixels;
an output whose host pixels the library skipped publishes an error row for that frame instead, as does one rendered
after the library rejected an export selection. ``make_renderer()`` rejects False without ``gpu_presentation``.

Example:

.. code-block:: python

    >>> from isaacsim.rendering import manager

    >>> config = manager.RendererConfig()
    >>> config.gpu_presentation = True
    >>> config.cpu_readback = False
    >>> config.cpu_readback
    False)doc")
        .def_prop_rw(
            "inputs",
            [](const manager::RendererConfig& self)
            {
                std::vector<std::pair<std::vector<std::string>, std::string>> inputs;
                for (const auto& input : self.inputs)
                {
                    inputs.emplace_back(input.paths, input.attribute);
                }
                return inputs;
            },
            [](manager::RendererConfig& self, const std::vector<std::pair<std::vector<std::string>, std::string>>& inputs)
            {
                self.inputs.clear();
                for (const auto& [paths, attribute] : inputs)
                {
                    self.inputs.push_back({ paths, attribute });
                }
            },
            R"doc(Inputs, as ``(paths, attribute)`` pairs, beyond the physics bodies' transforms, to read when joined.

A renderer in a process that joins another's simulation (``isaacsim.context.remote``) reads ``omni:xform`` and
``omni:resetXformStack`` of the physics bodies of its stage from the host before each frame. Add inputs the host's run
changes, such as light or material inputs, or ``visibility``. A renderer in the host's process ignores them.
``make_renderer()`` rejects an input with no prims, a prim path that is not absolute, and an attribute name that is
empty, contains ``*`` or starts with ``_`` or ``usd-``. The getter returns a copy: assign a new list to change the inputs.

Example:

.. code-block:: python

    >>> from isaacsim.rendering import manager

    >>> config = manager.RendererConfig()
    >>> config.inputs = [(["/World/Light"], "inputs:intensity")]
    >>> config.inputs
    [(['/World/Light'], 'inputs:intensity')])doc")
        .def_prop_rw(
            "provider_config", [](const manager::RendererConfig& self) { return owned(self.providerConfig.get()); },
            [](manager::RendererConfig& self, const registration::ProviderConfig* config)
            { self.providerConfig = owned(config); },
            nb::for_getter(nb::sig("def provider_config(self, /) -> "
                                   "isaacsim.rendering.registration.bindings._bindings.ProviderConfig | None")),
            nb::for_setter(nb::arg("config").none()),
            R"doc(The renderer library and its settings, such as the RTX renderer's RtxConfig; required by make_renderer().

Assigning and reading each make a copy.

Example:

.. code-block:: python

    >>> from isaacsim.rendering import manager
    >>> from isaacsim.rendering.full import rtx

    >>> config = manager.RendererConfig()
    >>> config.provider_config = rtx.RtxConfig()
    >>> config.provider_config.library  # doctest: +SKIP
    'libovrtx-dynamic.so')doc");

    nb::class_<manager::Renderer, interfaces::IParticipant>(module, "Renderer",
                                                            R"doc(Simulation participant that renders RenderProducts.

Attach it to a simulation over an OVStage stage with ``attach_participant``. Each frame renders the stage as of the
frame's input, including camera and scene changes written by other participants, and publishes one frame per
RenderVar. Read buffers through ``context.read(var, frame_attribute(product))``.)doc")
        .def("add_product", &manager::Renderer::addProduct, nb::arg("product"),
             R"doc(Register a runtime render product, initially disabled.

Thread-safe; registering an already registered product has no effect.

Args:
    product: Absolute RenderProduct path.

Raises:
    ValueError: If the path is not absolute or contains a NUL character.)doc")
        .def("remove_product", &manager::Renderer::removeProduct, nb::arg("product"),
             R"doc(Unregister a render product and release its retained output on the next render or close.

Args:
    product: RenderProduct path; an unregistered path is accepted.)doc")
        .def("set_product_enabled", &manager::Renderer::setProductEnabled, nb::arg("product"), nb::arg("enabled"),
             R"doc(Enable or suspend a registered product at the next render.

Args:
    product: Registered RenderProduct path.
    enabled: True to render the product, False to suspend it.

Raises:
    ValueError: If the product is not registered.)doc")
        .def("set_product_gpu_presentation", &manager::Renderer::setProductGpuPresentation, nb::arg("product"),
             nb::arg("enabled"), nb::call_guard<nb::gil_scoped_release>(),
             R"doc(Enable or disable native texture export for a product at the next render.

Rendering demand is unchanged. Without ``cpu_readback``, outputs the renderer library exports skip pixel readback while
export is enabled. Export needs CUDA frames, ``gpu_presentation``, or a renderer library that exports DMA-BUF images;
for a renderer with neither of the first two, enabling loads the library to check. A library that offers its DMA-BUF
output only once its renderer system is initialized is reported as not exporting until a renderer of it was created.
An initialized participant answers with the output it selected when it was initialized; a retry can succeed only
before initialization or after re-initialization. A library built from the renderer source without DMA-BUF export, such
as OpenGL and Vulkan outside Linux, passes this check; its frames then publish pixels without native images.

Args:
    product: Registered RenderProduct path.
    enabled: True to export native textures, False to stop exporting them.

Raises:
    ValueError: If the product is not registered, or when enabling export on a renderer that cannot export: CPU
        frames without gpu_presentation, from a library that exports no DMA-BUF images or does not load.)doc")
        .def_prop_ro("supports_selection_outline", &manager::Renderer::supportsSelectionOutline,
                     "Whether the renderer library draws selection outlines, as its provider config reports.")
        .def(
            "set_selection_outline",
            [](manager::Renderer& self, const std::vector<std::string>& paths)
            { checked(self.setSelectionOutline(paths)); },
            nb::arg("paths"), R"doc(Queue renderer-wide selection for the next presentation frame; thread-safe.

Scene attributes are never modified.

Args:
    paths: Absolute prim paths. An empty list clears selection; duplicates have no effect.

Raises:
    StatusError: If the renderer library draws no selection outlines, or a path is invalid.)doc")
        .def(
            "set_provider_config",
            [](manager::Renderer& self, const registration::ProviderConfig& config)
            {
                auto copy = owned(&config);
                released([&] { return self.setProviderConfig(std::move(copy)); });
            },
            nb::arg("config"), R"doc(Replace the settings of the renderer library; thread-safe.

An attached renderer applies them before its next render, waiting for a render in progress; otherwise they are applied
when the renderer is created. The renderer keeps a copy. The configuration the participant was created with is
unchanged.

Args:
    config: Settings of the current settings' type that name their library: the same name, with absolute paths
        resolved, or another name of the loaded file the renderer uses, as the platform loader finds it. Settings of
        another type are rejected, since they would not reset what the current settings set. Nothing is loaded to
        check.

Raises:
    StatusError: If the settings have another type or name another library, or the library rejects them. The current
        settings stay and are applied again; if that also fails, the error says so and the renderer's settings are
        unspecified until a later replacement succeeds.

Example:

.. code-block:: python

    >>> from isaacsim.rendering.full import rtx

    >>> renderer.set_provider_config(rtx.RtxConfig())  # doctest: +SKIP
    >>> renderer.provider_config.library  # doctest: +SKIP
    'libovrtx-dynamic.so')doc")
        .def_prop_ro(
            "provider_config",
            [](const manager::Renderer& self)
            {
                std::shared_ptr<const registration::ProviderConfig> config;
                {
                    nb::gil_scoped_release release;
                    config = self.getProviderConfig();
                }
                return owned(config.get());
            },
            R"doc(A copy of the settings of the renderer library last set.

Example:

.. code-block:: python

    >>> renderer.provider_config.library  # doctest: +SKIP
    'libovrtx-dynamic.so')doc")
        .def("get_rate", &manager::Renderer::getRate, "Return the frame rate, reduced to lowest terms.")
        .def_prop_ro(
            "render_products", [](const manager::Renderer& self) { return self.getRenderProducts(); },
            "Paths of currently registered RenderProduct prims, including disabled products.");

    nb::class_<manager::StageRenderer>(module, "StageRenderer",
                                       R"doc(Render an application-stepped OVStage stage when the application asks.

The direct counterpart of the Renderer participant, for stages that no simulation schedule owns. It renders with the
library its configuration names, publishes the same frames, and answers the same picks, so viewports read them as
they read a participant's. Each ``render()`` renders the stage as of its latest sealed ordinal and publishes the
frames at the next ordinal. Creating it creates and attaches the renderer. It keeps the stage open until it closes;
use it as a context manager to close it. Like the participant, it keeps the first failure of a render and raises it
from every later ``render()``; make a new one to render again.

Args:
    stage_id: Identifier of an open OVStage stage, such as the ``stage_id`` of a simulation context.
    config: Renderer library, render products, and frame memory; the rate must be valid but does not pace rendering.

Raises:
    StatusError: If the configuration is invalid or names no renderer library, the stage is not open
        (INVALID_ARGUMENT), the library cannot be loaded (NOT_FOUND), a simulation that has stepped owns the stage,
        or the renderer cannot attach.

Example:

.. code-block:: python

    >>> from isaacsim.rendering import manager
    >>> from isaacsim.rendering.full import rtx

    >>> config = manager.RendererConfig()
    >>> config.render_products = ["/Render/Product"]
    >>> config.provider_config = rtx.RtxConfig()
    >>> with manager.StageRenderer(context.stage_id, config) as renderer:  # doctest: +SKIP
    ...     renderer.render()
    ...     renderer.capture_id > 0
    True)doc")
        .def(nb::new_(
                 [](int64_t stageId, const manager::RendererConfig& config)
                 {
                     // Copied with the GIL held, since Python may change the configuration meanwhile.
                     const manager::RendererConfig copy = config;
                     return released([&] { return manager::makeStageRenderer(stageId, copy); });
                 }),
             nb::arg("stage_id"), nb::arg("config"))
        .def(
            "render",
            [](manager::StageRenderer& self, std::optional<interfaces::Timestamp> time)
            { released([&] { return self.render(time); }); },
            nb::kw_only(), nb::arg("time") = nb::none(),
            R"doc(Render the stage as of its latest sealed ordinal and publish the frames at the next ordinal.

Args:
    time: Time of the frame in nanoseconds, zero for the first frame and increasing after it. None places the first
        frame at zero and each later one after the previous by the time that passed between the calls.

Raises:
    StatusError: If the time does not increase (INVALID_ARGUMENT), the default time would overflow (OUT_OF_RANGE), the
        renderer is closed (PRECONDITION_FAILED), a simulation that has stepped owns the stage, or rendering fails;
        a rendering failure is kept and raised again by every later call.

Example:

.. code-block:: python

    >>> renderer.render()  # doctest: +SKIP
    >>> renderer.capture_id > 0  # doctest: +SKIP
    True)doc")
        .def(
            "request_pick",
            // The request is taken by value so it is copied with the GIL held, since Python may change it meanwhile.
            [](manager::StageRenderer& self, const std::string& product, manager::PickRequest request)
            { released([&] { return self.requestPick(product, request); }); },
            nb::arg("product"), nb::arg("request"), R"doc(Write a pick request of a product.

The next ``render()`` of the product answers the latest request; a request with an already answered id is ignored.
The request takes exclusive use of the stage and publishes at the next ordinal, as ``render()`` does.

Args:
    product: RenderProduct path the renderer renders.
    request: Region and identifier of the request.

Raises:
    StatusError: If the region or identifier is invalid (INVALID_ARGUMENT), the renderer is closed
        (PRECONDITION_FAILED), a simulation that has stepped owns the stage, or the write fails.

Example:

.. code-block:: python

    >>> from isaacsim.rendering import manager

    >>> renderer.request_pick("/Render/Product", manager.PickRequest(1, 0.4, 0.4, 0.6, 0.6))  # doctest: +SKIP
    >>> renderer.render()  # doctest: +SKIP
    >>> renderer.read_pick("/Render/Product").id  # doctest: +SKIP
    1)doc")
        .def(
            "read_pick",
            [](const manager::StageRenderer& self, const std::string& product)
            { return released([&] { return self.readPick(product); }); },
            nb::arg("product"), R"doc(Read the answer to the latest answered pick request of a product.

Args:
    product: RenderProduct path the renderer renders.

Returns:
    The answer, with the request identifier and the paths of the prims hit.

Raises:
    StatusError: If no request was answered yet or the answer is malformed, the renderer is closed
        (PRECONDITION_FAILED), or the read fails.

Example:

.. code-block:: python

    >>> renderer.read_pick("/Render/Product").paths  # doctest: +SKIP
    ['/World/Cube'])doc")
        .def_prop_ro("capture_id", &manager::StageRenderer::getCaptureId, nb::call_guard<nb::gil_scoped_release>(),
                     R"doc(Ordinal of the latest publication of frames or pick answers, or zero before the first.

Example:

.. code-block:: python

    >>> renderer.capture_id  # doctest: +SKIP
    0)doc")
        .def_prop_ro("renderer", &manager::StageRenderer::getRenderer,
                     R"doc(The participant this renderer drives, for products, settings and selection outlines.

Do not attach it to a simulation; the stage renderer initializes and activates it.

Example:

.. code-block:: python

    >>> renderer.renderer.render_products  # doctest: +SKIP
    ['/Render/Product'])doc")
        .def(
            "close", [](manager::StageRenderer& self) { released([&] { return self.close(); }); },
            R"doc(Close the renderer and release the stage; later calls have no effect.

Raises:
    StatusError: If the renderer fails to close; the stage stays held open.

Example:

.. code-block:: python

    >>> renderer.close()  # doctest: +SKIP)doc")
        .def(
            "__enter__", [](nb::object self) { return self; }, "Return this renderer.")
        .def(
            "__exit__", [](manager::StageRenderer& self, nb::args) { released([&] { return self.close(); }); },
            "Close the renderer.");

    module.def(
        "make_renderer", [](const manager::RendererConfig& config) { return checked(manager::makeRenderer(config)); },
        nb::arg("config"),
        R"doc(Create a Renderer participant.

The renderer is created when the participant is initialized, so creation needs neither a GPU nor the renderer library.

Args:
    config: Renderer library, rate, render products, and frame memory.

Returns:
    The participant, ready to attach to a simulation before its first start.

Raises:
    StatusError: If the configuration is invalid or names no renderer library (INVALID_ARGUMENT).

Example:

.. code-block:: python

    >>> from isaacsim.rendering import manager
    >>> from isaacsim.rendering.full import rtx
    >>> config = manager.RendererConfig()
    >>> config.render_products = ["/Render/ViewportProduct"]
    >>> config.provider_config = rtx.RtxConfig()
    >>> renderer = manager.make_renderer(config)
    >>> renderer.render_products
    ['/Render/ViewportProduct'])doc");

    module.def(
        "register_renderer_schemas",
        [](const registration::ProviderConfig& library) { checked(manager::registerRendererSchemas(library)); },
        nb::arg("library"), R"doc(Register the USD schemas of a renderer library before the first stage reads them.

The Python module of each renderer library calls this when imported. A call after the first OVStage stage of the
process was created has no effect.

Args:
    library: Configuration that names the renderer library.

Raises:
    StatusError: If the library is not named (INVALID_ARGUMENT) or cannot be loaded (NOT_FOUND).

Example:

.. code-block:: python

    >>> from isaacsim.rendering import manager
    >>> from isaacsim.rendering.registration import ProviderConfig

    >>> manager.register_renderer_schemas(ProviderConfig("/opt/renderers/librenderer.so"))  # doctest: +SKIP)doc");

    module.def(
        "release_renderer_system",
        []
        {
            nb::gil_scoped_release release;
            manager::releaseRendererSystem();
        },
        R"doc(Release the renderer systems the process keeps once a Renderer created a renderer.

This also destroys the renderers that closed Renderers left idle for the next one. The module registers this to run
when the interpreter exits. Call it earlier only after every Renderer is closed and its frames are released; renderers
initialized afterwards fail, since the systems cannot start again in the process. This holds even when no renderer was
created yet, so an early call disables renderers of every library for the rest of the process.)doc");

    nb::class_<manager::PickRequest>(
        module, "PickRequest", "A request to find the prims visible in a region of a RenderProduct.")
        .def(nb::init<>(), "Create a request for the whole product with id 1.")
        .def(
            "__init__",
            [](manager::PickRequest* self, uint64_t id, double left, double top, double right, double bottom) {
                new (self) manager::PickRequest{ id, left, top, right, bottom };
            },
            nb::arg("id"), nb::arg("left"), nb::arg("top"), nb::arg("right"), nb::arg("bottom"),
            "Create a request; edges are normalized to [0, 1] from the top left, right and bottom exclusive.")
        .def_rw("id", &manager::PickRequest::id, "Caller-chosen identifier, a positive integer below 2^53.")
        .def_rw("left", &manager::PickRequest::left, "Left edge, normalized.")
        .def_rw("top", &manager::PickRequest::top, "Top edge, normalized.")
        .def_rw("right", &manager::PickRequest::right, "Right edge, just past the last included column.")
        .def_rw("bottom", &manager::PickRequest::bottom, "Bottom edge, just past the last included row.");

    nb::class_<manager::PickResult>(module, "PickResult", "The answer to a pick request.")
        .def_ro("id", &manager::PickResult::id, "Identifier of the answered request.")
        .def_ro("paths", &manager::PickResult::paths, "Paths of the prims hit, nearest first.");

    module.def(
        "request_pick",
        // The request is taken by value so it is copied with the GIL held, since Python may change it meanwhile.
        [](interfaces::IContext& context, const std::string& renderProductPath, manager::PickRequest request)
        {
            interfaces::IData& data = interfaces::bindings::requireData(context);
            released([&] { return manager::requestPick(data, renderProductPath, request); });
        },
        nb::arg("data"), nb::arg("render_product_path"), nb::arg("request"),
        R"doc(Write a pick request that the Renderer rendering the product answers at its next frame.

Args:
    data: Context with data access, such as a stage context or a simulation view.
    render_product_path: Path of the RenderProduct prim.
    request: Region and identifier of the request.

Raises:
    StatusError: If the context has no data access (NOT_SUPPORTED), the region or identifier is invalid
        (INVALID_ARGUMENT), or the write is rejected.

Example:

.. code-block:: python

    >>> from isaacsim.rendering import manager
    >>> manager.request_pick(view, "/Render/ViewportProduct", manager.PickRequest(1, 0.4, 0.4, 0.6, 0.6)))doc");

    module.def(
        "read_pick",
        [](const interfaces::IContext& context, const std::string& renderProductPath, std::optional<int64_t> time)
        {
            const interfaces::IData& data = interfaces::bindings::requireData(context);
            return released([&] { return manager::readPick(data, renderProductPath, time); });
        },
        nb::arg("data"), nb::arg("render_product_path"), nb::arg("time") = nb::none(),
        R"doc(Read the answer to the latest answered pick request of a RenderProduct.

Args:
    data: Context with data access, such as a context over the simulated stage or a simulation view.
    render_product_path: Path of the RenderProduct prim.
    time: Simulation time in nanoseconds to read at. None reads at the access's default time.

Returns:
    The answer, with the request identifier and the paths of the prims hit.

Raises:
    StatusError: If no request was answered yet or the stored answer is malformed (INVALID_ARGUMENT), or the read
        fails.

Example:

.. code-block:: python

    >>> from isaacsim.rendering import manager
    >>> answer = manager.read_pick(view, "/Render/ViewportProduct")
    >>> answer.id
    1)doc");
}
