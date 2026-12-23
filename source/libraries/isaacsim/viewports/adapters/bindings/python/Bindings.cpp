// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/frames/Frame.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/nanobind/InterfaceBindings.hpp>
#include <isaacsim/viewports/adapters/EmbeddedVisualizer.hpp>
#include <isaacsim/viewports/adapters/GizmoOverlay.hpp>
#include <isaacsim/viewports/adapters/RendererOutput.hpp>
#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/manager/ViewportManager.hpp>
#include <isaacsim/viewports/manager/nanobind/ConnectionCaster.hpp>
#include <isaacsim/viewports/visualizers/VisualizerManager.hpp>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/shared_ptr.h>

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
namespace nb = nanobind;
using namespace nb::literals;
namespace va = isaacsim::viewports::adapters;
namespace vm = isaacsim::viewports::manager;
namespace bridge = vm::bindings;
namespace interfaces = isaacsim::common::interfaces;
namespace frames = isaacsim::common::frames;
// Callback parameters are nb::callable, so nanobind rejects other objects, and None unless optional, with TypeError.
NB_MODULE(_bindings, module)
{
    module.doc() = "Native viewport adapters: embedded viewers, gizmo overlays and renderer outputs.";
    nb::module_::import_("isaacsim.common.interfaces");
    nb::module_::import_("isaacsim.viewports.manager");
    nb::module_::import_("isaacsim.viewports.visualizers");
    module.def(
        "read_publication",
        [](const interfaces::IContext& context, const std::string& renderVar,
           const std::string& metadataAttribute) -> std::pair<uint64_t, uint64_t>
        {
            auto result = interfaces::bindings::requireData(context).read(renderVar, metadataAttribute);
            if (!result)
            {
                const auto& error = result.getError();
                if (interfaces::details::isAbsent(error) || error.code == interfaces::StatusCode::eOutOfRange)
                {
                    return { 0, 0 };
                }
                throw interfaces::StatusError(error);
            }
            const auto* arrays = std::get_if<interfaces::Values::ArrayList>(&result.getValue().getStorage());
            if (!arrays || arrays->size() != 1)
            {
                throw std::invalid_argument("Expected exactly one frame publication metadata array");
            }
            const auto identity = frames::decodeFrameMetadata(arrays->front());
            return { identity.generation, identity.outputOrdinal };
        },
        "reader"_a, "render_var"_a, "metadata_attribute"_a, nb::call_guard<nb::gil_scoped_release>(),
        R"doc(Read the publication identity visible to a simulation reader.

The reader is borrowed for this call. Reading and decoding release the GIL.
An active simulation view preserves its participant's ordered visibility.

Args:
    reader: Simulation context or active participant view to read from.
    render_var: Absolute render variable prim path.
    metadata_attribute: Product-qualified frame metadata attribute.

Returns:
    Producer generation and output ordinal, or two zeros when no publication is available.

Raises:
    StatusError: Reading fails for a reason other than missing or unavailable data.
    ValueError: Publication metadata does not contain exactly one valid metadata array.
)doc");
    nb::class_<va::EmbeddedVisualizer, isaacsim::viewports::visualizers::VisualizerBackend>(
        module, "EmbeddedVisualizer", "Visualizer backend that embeds an independently owned loopback HTTP viewer.")
        .def(
            "__init__",
            [](va::EmbeddedVisualizer* self, std::string url, std::optional<nb::callable> replace,
               std::optional<nb::callable> close)
            {
                va::EmbeddedVisualizer::SceneWriter writer;
                std::function<void()> cleanup;
                if (replace)
                {
                    auto callback = bridge::retain(*replace);
                    writer = [callback](const vm::Metadata& objects)
                    { bridge::invokePython([&] { (*callback)(bridge::toPython(objects)); }); };
                }
                if (close)
                {
                    auto callback = bridge::retain(*close);
                    cleanup = [callback] { bridge::invokePython([&] { (*callback)(); }); };
                }
                new (self) va::EmbeddedVisualizer(std::move(url), std::move(writer), std::move(cleanup));
            },
            "url"_a, nb::kw_only(), "replace_scene"_a = nb::none(), "close"_a = nb::none(),
            nb::sig("def __init__(self, url: str, *, replace_scene: collections.abc.Callable[[dict[str, typing.Any]], "
                    "None] | None = None, close: collections.abc.Callable[[], None] | None = None) -> None"),
            R"doc(Create a backend for a loopback viewer.

Args:
    url: ``http://127.0.0.1`` URL, with an optional port, and no control characters or backslashes.
    replace_scene: Callable that receives each complete scene dictionary, or None when the viewer takes no scene
        updates.
    close: Callable run once by the first ``close``, or None.

Raises:
    TypeError: ``replace_scene`` or ``close`` is neither callable nor None.
    ValueError: ``url`` is not an allowed loopback URL.
)doc")
        .def("replace_scene", &va::EmbeddedVisualizer::replaceScene, "objects"_a,
             nb::call_guard<nb::gil_scoped_release>(),
             nb::sig("def replace_scene(self, objects: dict[str, typing.Any]) -> None"),
             R"doc(Forward the complete scene dictionary to the viewer. Does nothing after ``close``. Releases the GIL.

Args:
    objects: Complete scene, keyed by object identifier.

Raises:
    ValueError: The viewer takes no scene updates and ``objects`` is not empty.
    RuntimeError: The ``replace_scene`` callback raised.
)doc");
    nb::class_<va::GizmoOverlay, isaacsim::viewports::visualizers::VisualizerBackend>(
        module, "GizmoOverlay", R"doc(Translation handles drawn over captured images.

Screen-space objects use normalized coordinates; world-space objects require the frame's captured camera. Dragging
keeps the initial clip depth. Handles are not occluded by scene depth.
)doc")
        .def(nb::init<std::shared_ptr<isaacsim::viewports::visualizers::VisualizerManager>, std::string, std::string>(),
             "visualizers"_a, "scene"_a, nb::kw_only(), "owner"_a = "debug",
             R"doc(Create an overlay for one visualizer scene.

Args:
    visualizers: ``VisualizerManager`` that owns the scene; the overlay does not keep it alive.
    scene: Visualizer name.
    owner: Session identifier used for edits.

Raises:
    TypeError: ``visualizers`` is not a ``VisualizerManager``.
    ValueError: ``scene`` or ``owner`` is empty.
)doc")
        .def("replace_scene", &va::GizmoOverlay::replaceScene, "objects"_a, nb::call_guard<nb::gil_scoped_release>(),
             nb::sig("def replace_scene(self, objects: dict[str, typing.Any]) -> None"),
             R"doc(Ignore scene updates; ``compose`` reads the scene from the visualizer manager.

Args:
    objects: Complete scene, keyed by object identifier; ignored.
)doc")
        .def("pointer", &va::GizmoOverlay::pointer, "event"_a, "x"_a, "y"_a, nb::call_guard<nb::gil_scoped_release>(),
             R"doc(Handle a pointer event and return whether navigation should ignore it. Releases the GIL.

``"down"`` within 12 pixels of a handle drawn by the last ``compose`` begins an edit; ``"move"`` updates its
preview; ``"up"`` commits it; ``"cancel"`` cancels it. Errors from the visualizer manager's ``begin_edit``,
``update_edit`` and ``commit_edit`` propagate unchanged.

Args:
    event: ``"down"``, ``"move"``, ``"up"`` or ``"cancel"``.
    x: Normalized horizontal coordinate, 0 at the left edge and 1 at the right edge.
    y: Normalized vertical coordinate, 0 at the top edge and 1 at the bottom edge.

Returns:
    True when an edit is active or was started, ended or canceled by this event, False otherwise.

Raises:
    ValueError: ``event`` is not one of the four events, a coordinate is not finite, or a world-space drag has no
        captured camera or cannot be unprojected.
    RuntimeError: The visualizer manager has been released.
)doc")
        .def("cancel", &va::GizmoOverlay::cancel, nb::call_guard<nb::gil_scoped_release>(),
             "Cancel an unfinished edit without writing scene properties.")
        .def("handles", &va::GizmoOverlay::getHandles, nb::call_guard<nb::gil_scoped_release>(),
             nb::sig("def handles(self) -> dict[str, typing.Any]"),
             R"doc(Describe the objects drawn by the last ``compose``.

Returns:
    Dictionary mapping each drawn object identifier to its normalized ``position`` and its scene ``object``.
)doc")
        .def(
            "compose",
            [](va::GizmoOverlay& overlay, nb::handle frame, nb::handle value)
            {
                const auto pixels = bridge::readArray(value);
                auto native = bridge::readFrame(frame);
                std::optional<isaacsim::common::array::Array> image;
                {
                    nb::gil_scoped_release guard;
                    image = overlay.compose(native, pixels);
                }
                return bridge::exportArray(*image);
            },
            "frame"_a, "pixels"_a,
            nb::sig("def compose(self, frame: isaacsim.viewports.manager.ViewportFrame, pixels: numpy.typing.ArrayLike) "
                    "-> numpy.ndarray"),
            R"doc(Draw the scene's handles into a copy of an image. Releases the GIL while drawing.

Args:
    frame: Frame that supplies the camera; world-space objects are drawn only when it has one.
    pixels: CPU RGBA8 array of shape (height, width, 4), with each dimension from 1 to 16384; it is not modified.

Returns:
    Read-only RGBA8 array with the handles drawn.

Raises:
    ValueError: The array has another shape, dtype or device, or the frame metadata is invalid.
    KeyError: The scene is not registered.
    RuntimeError: The visualizer manager has been released.
)doc");
    nb::class_<va::RendererOutput, vm::ViewportConnection>(
        module, "RendererOutput", "Borrowed image subscription; closing it never stops the simulation that produces it.")
        .def(
            "__init__",
            [](va::RendererOutput* self, nb::callable read, std::optional<nb::callable> demand, const std::string& memory)
            {
                auto callback = bridge::retain(read);
                va::RendererOutput::DemandWriter writer;
                if (demand)
                {
                    auto handler = bridge::retain(*demand);
                    writer = [handler](bool visible, uint32_t width, uint32_t height) {
                        bridge::invokePython(
                            [&] { (*handler)("visible"_a = visible, "width"_a = width, "height"_a = height); });
                    };
                }
                new (self) va::RendererOutput(
                    [callback]() -> std::optional<vm::ViewportFrame>
                    {
                        return bridge::invokePython(
                            [&]() -> std::optional<vm::ViewportFrame>
                            {
                                auto frame = (*callback)();
                                return frame.is_none() ? std::nullopt :
                                                         std::optional<vm::ViewportFrame>(bridge::readFrame(frame));
                            });
                    },
                    std::move(writer), memory);
            },
            "read"_a, nb::kw_only(), "demand"_a = nb::none(), "memory"_a = "cpu",
            nb::sig("def __init__(self, read: collections.abc.Callable[[], isaacsim.viewports.manager.ViewportFrame | "
                    "None], *, demand: collections.abc.Callable[..., None] | None = None, memory: str = 'cpu') -> None"),
            R"doc(Create a subscription over application callbacks.

Args:
    read: Callable that returns the newest ``ViewportFrame``, or None when none is available.
    demand: Callable that receives ``visible``, ``width`` and ``height`` keyword arguments, or None. ``close`` calls
        it once with ``visible=False``.
    memory: Memory domain that ``describe`` reports before the first frame, such as ``"cpu"`` or ``"cuda"``. It is
        not validated; each frame read replaces it with the frame's own domain.

Raises:
    TypeError: ``read`` is not callable, or ``demand`` is neither callable nor None.
)doc")
        .def_prop_ro("closed", &va::RendererOutput::isClosed,
                     "Whether ``close()`` has taken effect; never waits for a running read or demand callback.")
        .def_static("describe_preview", &va::RendererOutput::describePreview, "source_name"_a, "source_type"_a = "raw",
                    nb::sig("def describe_preview(source_name: str, source_type: str = 'raw') -> dict[str, typing.Any]"),
                    R"doc(Describe the display preview for a render variable; needs no output instance.

Args:
    source_name: Render variable source name.
    source_type: Render variable source type.

Returns:
    Dictionary with ``data_type`` and ``description`` for raw depth, distance and normal outputs, or an empty
    dictionary when frames are displayed unmodified.
)doc")
        .def_static(
            "preview_pixels",
            [](nb::handle frame, const std::string& source, const std::string& type)
            {
                auto native = bridge::readFrame(frame);
                auto pixels = [&]
                {
                    nb::gil_scoped_release guard;
                    return va::RendererOutput::previewPixels(native, source, type);
                }();
                return bridge::exportArray(pixels);
            },
            "frame"_a, "source_name"_a, "source_type"_a = "raw",
            nb::sig("def preview_pixels(frame: isaacsim.viewports.manager.ViewportFrame, source_name: str, "
                    "source_type: str = 'raw') -> numpy.ndarray"),
            R"doc(Convert a frame for display without modifying its pixels; needs no output instance. Releases the GIL
while converting.

Depth and distance outputs become grayscale scaled to the frame's positive finite range; normals are mapped from
[-1, 1] to RGB. Other outputs are returned as CPU pixels.

Args:
    frame: ``ViewportFrame`` to convert.
    source_name: Render variable source name.
    source_type: Render variable source type.

Returns:
    Read-only CPU array; previews are float32 of shape (height, width, 3).

Raises:
    ValueError: The pixel shape does not match the preview, or the frame metadata is invalid.
    RuntimeError: The frame has no pixel array.
)doc");

    nb::class_<va::ContextOutput, va::RendererOutput>(
        module, "ContextOutput",
        "Read retained frame attributes without owning a renderer. Closing releases demand and borrowed context "
        "references.")
        .def(
            "__init__",
            [](va::ContextOutput* self, const std::shared_ptr<isaacsim::common::interfaces::IContext>& context,
               std::string renderVar, std::string product)
            {
                auto data = isaacsim::common::interfaces::bindings::requireData(context);
                // Construction reads the context, which can wait for a simulation step that needs the GIL, such as
                // when a viewport manager worker connects a pane while the owner steps.
                nb::gil_scoped_release release;
                new (self) va::ContextOutput(std::move(data), std::move(renderVar), std::move(product));
            },
            "context"_a, "render_var"_a, "product"_a,
            R"doc(Create an output over a context.

Args:
    context: Context to read from, such as a stage context, a context over the simulated stage or a simulation view.
    render_var: Absolute render variable prim path.
    product: Absolute render product prim path.

Raises:
    TypeError: ``context`` is not a context.
    ValueError: ``render_var`` or ``product`` is empty.
    StatusError: The context has no data access (NOT_SUPPORTED), or the render variable's ``sourceName`` or the
        product's ``resolution`` cannot be read.
)doc")
        .def("select_render_var", &va::ContextOutput::selectRenderVar, "render_var"_a,
             nb::call_guard<nb::gil_scoped_release>(),
             R"doc(Read another render variable of the same product from the next read on.

Waits for a running read. The caller validates the path; this does not read the context. The retained frame is
dropped, since every render variable of a product publishes at the same ordinals.

Args:
    render_var: Absolute render variable prim path.

Raises:
    ValueError: ``render_var`` is empty.
)doc");

    nb::class_<va::CameraOutput, va::RendererOutput>(
        module, "CameraOutput", "Attach camera calibration resolved for each exact capture to another output.")
        .def(
            "__init__",
            [](va::CameraOutput* self, nb::handle output, nb::callable camera)
            {
                auto callback = bridge::retain(camera);
                new (self) va::CameraOutput(
                    bridge::readConnection(output),
                    [callback](const vm::ViewportFrame& frame)
                    {
                        return bridge::invokePython(
                            [&]() -> std::optional<vm::CameraSnapshot>
                            {
                                auto camera = (*callback)(bridge::exportFrame(frame));
                                return camera.is_none() ? std::nullopt :
                                                          std::optional<vm::CameraSnapshot>(bridge::readCamera(camera));
                            });
                    });
            },
            "output"_a, "camera_for_frame"_a,
            nb::sig("def __init__(self, output: isaacsim.viewports.manager.ViewportConnection, camera_for_frame: "
                    "collections.abc.Callable[[isaacsim.viewports.manager.ViewportFrame], "
                    "isaacsim.viewports.manager.CameraSnapshot | None]) -> None"),
            R"doc(Wrap an output; closing this output also closes ``output``.

Args:
    output: Native or Python viewport connection that supplies frames, demand and picking.
    camera_for_frame: Callable that receives each ``ViewportFrame`` and returns its ``CameraSnapshot``, or None.
        It runs on the reading thread for every frame; ``read_frame`` validates the frame with the snapshot attached.

Raises:
    TypeError: ``camera_for_frame`` is not callable.
)doc");
}
