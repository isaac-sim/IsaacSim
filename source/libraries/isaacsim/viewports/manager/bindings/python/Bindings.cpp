// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <isaacsim/common/array/nanobind/ArrayCaster.hpp>
#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/manager/ViewportManager.hpp>
#include <isaacsim/viewports/manager/nanobind/ConnectionCaster.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace nb = nanobind;
using namespace nb::literals;
namespace vm = isaacsim::viewports::manager;

namespace
{
// Python callbacks are optional adapters. Native producers never enter these functions.
using vm::bindings::exportFrame;
using vm::bindings::invokePython;
using vm::bindings::readFrame;
using vm::bindings::retain;
using vm::bindings::toDouble;
using vm::bindings::toInteger;
using vm::bindings::toPython;
// Convert missing or mistyped source fields to TypeError; a getter's own exception propagates unchanged.
nb::object readAttribute(nb::handle source, const char* name)
{
    auto value = vm::bindings::findAttribute(source, name);
    if (!value.is_valid())
    {
        throw nb::type_error((std::string("A source requires a ") + name + " attribute").c_str());
    }
    return value;
}
template <typename T>
T readField(nb::handle source, const char* name)
{
    try
    {
        return nb::cast<T>(readAttribute(source, name));
    }
    catch (const nb::cast_error&)
    {
        throw nb::type_error((std::string("A source's ") + name + " has the wrong type").c_str());
    }
}
vm::ViewportSource readSource(nb::handle source)
{
    auto callback = retain(readAttribute(source, "connect"));
    if (!PyCallable_Check(callback->ptr()))
    {
        throw nb::type_error("A source's connect must be callable");
    }
    return { readField<std::string>(source, "source_id"),
             readField<std::string>(source, "label"),
             readField<std::string>(source, "provider"),
             [callback] { return invokePython([&] { return vm::bindings::readConnection((*callback)()); }); },
             readField<std::vector<std::string>>(source, "capabilities"),
             readField<std::optional<std::string>>(source, "clock") };
}
}

NB_MODULE(_bindings, module)
{
    module.doc() = "Native viewport manager, frame metadata and pixel conversion bindings.";
    nb::exception<vm::ResourceNotFound>(module, "ResourceNotFound", PyExc_KeyError);
    nb::exception<vm::PermissionError>(module, "ViewportPermissionError", PyExc_PermissionError);
    module.def(
        "describe_frame", [](nb::handle frame) { return toPython(vm::describeFrame(readFrame(frame, false))); },
        "frame"_a,
        nb::sig("def describe_frame(frame: isaacsim.viewports.manager.ViewportFrame) -> dict[str, typing.Any]"),
        R"doc(Serialize a frame's capture metadata without reading its pixels.

Args:
    frame: Frame to describe.

Returns:
    JSON-compatible dictionary; 64-bit identities are decimal strings.

Raises:
    ValueError: The frame's transforms, camera or depth identity are invalid.
)doc");
    module.def(
        "validate_camera",
        [](nb::handle camera)
        {
            vm::CameraSnapshot native;
            try
            {
                native = vm::bindings::readCamera(camera);
            }
            catch (const nb::cast_error&)
            {
                throw nb::value_error(
                    "Camera matrices must be 4 by 4, width and height positive 32-bit integers, and meters_per_unit a "
                    "positive number");
            }
            vm::validateCamera(native);
        },
        "camera"_a, nb::sig("def validate_camera(camera: isaacsim.viewports.manager.CameraSnapshot) -> None"),
        R"doc(Check a camera against the native calibration rules.

Args:
    camera: Calibration to check.

Raises:
    ValueError: A matrix is not a finite 4 by 4 matrix, the width or height is not a positive 32-bit integer, or the
        unit scale is not finite and positive.
)doc");
    module.def(
        "validate_frame",
        [](nb::handle frame)
        {
            try
            {
                static_cast<void>(readFrame(frame, false));
            }
            catch (const nb::cast_error&)
            {
                throw nb::value_error(
                    "Frame sequence, generation, ordinals and capture identities must be nonnegative 64-bit integers, "
                    "time_ns a 64-bit integer, and source and timeline strings");
            }
        },
        "frame"_a, nb::sig("def validate_frame(frame: isaacsim.viewports.manager.ViewportFrame) -> None"),
        R"doc(Check a frame's capture metadata against the native frame rules, without reading its pixels.

Args:
    frame: Frame to check.

Raises:
    ValueError: An identity does not fit its native type, a captured transform is not finite, the camera is invalid,
        or the depth source, generation or capture differs from the frame's.
)doc");
    module.def(
        "to_rgba8",
        [](nb::handle value)
        {
            const auto pixels = vm::bindings::readArray(value);
            auto rgba = [&]
            {
                nb::gil_scoped_release guard;
                return vm::toRgba8(pixels);
            }();
            return vm::bindings::exportArray(rgba);
        },
        "pixels"_a, nb::sig("def to_rgba8(pixels: numpy.typing.ArrayLike) -> numpy.ndarray"),
        R"doc(Convert CPU RGB or RGBA color to contiguous RGBA8. Releases the GIL during conversion.

Float values are clamped to [0, 1] and rounded; a NaN channel becomes 0. RGB input gets an alpha of 255.

Args:
    pixels: CPU array of shape (height, width, 3 or 4) with uint8 or float32/float64 values.

Returns:
    Read-only uint8 array of shape (height, width, 4).

Raises:
    ValueError: The array is not on the CPU, is empty, has another channel count, or has another dtype.
)doc");
    module.def(
        "read_pixels",
        [](nb::handle frame)
        {
            auto native = readFrame(frame);
            auto pixels = [&]
            {
                nb::gil_scoped_release guard;
                return vm::readPixels(native);
            }();
            return vm::bindings::exportArray(pixels);
        },
        "frame"_a, nb::sig("def read_pixels(frame: isaacsim.viewports.manager.ViewportFrame) -> numpy.ndarray"),
        R"doc(Wait for a frame's pixels and copy them to CPU memory when needed. Releases the GIL while waiting.

Args:
    frame: Frame whose pixels to read.

Returns:
    Read-only CPU array with the frame pixels.

Raises:
    RuntimeError: The frame has no pixel array.
    ValueError: The frame's transforms, camera or depth identity are invalid.
)doc");
    module.def(
        "restore_frame",
        [](nb::handle pixels, nb::handle metadata, nb::handle owner, nb::handle depth)
        {
            // Convert here, not with the Metadata caster, whose failure is nanobind's argument TypeError: malformed
            // metadata, such as a NaN or a value JSON cannot hold, is a ValueError like every other malformed input.
            vm::Metadata native;
            try
            {
                native = vm::bindings::fromPython(metadata);
            }
            catch (nb::python_error& error)
            {
                if (!error.matches(PyExc_ValueError) && !error.matches(PyExc_TypeError))
                {
                    throw;
                }
                throw nb::value_error((std::string("Malformed capture metadata: ") + error.what()).c_str());
            }
            catch (const vm::Metadata::exception& error)
            {
                // json.dumps output the native parser rejects, such as a lone surrogate or an integer beyond a double.
                throw nb::value_error((std::string("Malformed capture metadata: ") + error.what()).c_str());
            }
            const auto storage = [&](nb::handle array)
            {
                vm::FrameStorage result;
                if (!array.is_none())
                {
                    result.pixels = vm::bindings::readArray(array);
                }
                result.owner = retain(owner);
                return result;
            };
            return exportFrame(
                vm::restoreFrame(native, storage(pixels),
                                 depth.is_none() ? std::nullopt : std::optional<vm::FrameStorage>(storage(depth))));
        },
        "pixels"_a.none(), "metadata"_a, "owner"_a.none(), "depth"_a.none(),
        nb::sig("def restore_frame(pixels: object | None, metadata: dict[str, typing.Any], owner: object | None, "
                "depth: object | None) -> isaacsim.viewports.manager.ViewportFrame"),
        R"doc(Rebuild a frame from metadata produced by ``describe_frame`` and retained storage.

Args:
    pixels: Color array, or None.
    metadata: Capture metadata dictionary.
    owner: Object kept alive with the restored storage, or None.
    depth: Depth array, or None; required exactly when the metadata has depth.

Returns:
    The restored ``ViewportFrame``.

Raises:
    ValueError: A required key is missing or has the wrong type, an identity or timestamp is malformed or does not
        fit in 64 bits, the camera or depth metadata is unsupported, the depth metadata and array are not supplied
        together, or the restored frame is invalid.
)doc");
    nb::class_<vm::ViewportFrame>(module, "NativeFrameLease", "Retained native frame that owns its storage.")
        .def_prop_ro(
            "texture_info",
            [](const vm::ViewportFrame& frame) -> vm::Metadata
            { return frame.storage.image ? frame.storage.image->describe() : vm::Metadata(nullptr); },
            nb::call_guard<nb::gil_scoped_release>(), "Platform texture description, or None without a texture.")
        .def(
            "retire_texture",
            [](const vm::ViewportFrame& frame)
            {
                if (frame.storage.image)
                {
                    frame.storage.image->retire();
                }
            },
            nb::call_guard<nb::gil_scoped_release>(), "Retire the platform texture, if any. Releases the GIL.");
    nb::class_<vm::ViewportConnection>(module, "NativeViewportConnection", "Native producer subscription.")
        .def("describe", &vm::ViewportConnection::describe, nb::call_guard<nb::gil_scoped_release>(),
             "Return the presentation descriptor, a dictionary with a string type. Releases the GIL.")
        .def("set_demand", &vm::ViewportConnection::setDemand, nb::kw_only(), "visible"_a, "width"_a, "height"_a,
             nb::call_guard<nb::gil_scoped_release>(),
             "Apply visible demand and the requested size in pixels. Releases the GIL.")
        .def("picking_capabilities", &vm::ViewportConnection::pickingCapabilities,
             nb::call_guard<nb::gil_scoped_release>(),
             "Describe supported picking operations; unavailable operations are false.")
        .def("pick", &vm::ViewportConnection::pick, "request"_a, nb::call_guard<nb::gil_scoped_release>(),
             "Pick a normalized point or region; return source-local object identifiers.")
        .def("close", &vm::ViewportConnection::close, nb::call_guard<nb::gil_scoped_release>(),
             "Release this subscription. Releases the GIL.")
        .def(
            "read_frame",
            [](vm::ViewportConnection& connection)
            {
                std::optional<vm::ViewportFrame> frame;
                {
                    nb::gil_scoped_release guard;
                    frame = connection.readFrame();
                }
                return frame ? exportFrame(*frame) : nb::none();
            },
            nb::sig("def read_frame(self) -> isaacsim.viewports.manager.ViewportFrame | None"),
            R"doc(Return the latest retained frame. Releases the GIL while reading.

Returns:
    ``ViewportFrame``, or None when no frame is available.

Raises:
    RuntimeError: The source provides no image frames.
)doc");
    nb::class_<vm::ViewportManager>(module, "ViewportManager",
                                    R"doc(Owner-scoped viewport subscriptions over shared sources.

Sources connect lazily in the background when their first viewport opens, and are released when their last viewport
closes. Every viewport belongs to one owner; calls with another owner raise ``PermissionError``. Subscriptions that
their owner does not renew for 60 seconds are closed.
)doc")
        .def(nb::init<>(), "Create an empty manager and start its inactivity timer.")
        .def(
            "register",
            [](vm::ViewportManager& manager, nb::handle source)
            {
                auto native = readSource(source);
                nb::gil_scoped_release guard;
                manager.registerSource(std::move(native));
            },
            "source"_a, nb::sig("def register(self, source: isaacsim.viewports.manager.ViewportSource) -> None"),
            R"doc(Register a source without connecting it.

``connect`` runs on a background thread when the first viewport opens; its errors are reported in the viewport
state.

Args:
    source: Source with ``source_id``, ``label``, ``provider``, ``connect``, ``capabilities`` and ``clock``.

Raises:
    TypeError: ``source`` lacks a field, ``connect`` is not callable, or another field has the wrong type.
    ValueError: A required field is empty, or the identifier is already registered.
    RuntimeError: The manager has stopped.
)doc")
        .def("unregister", &vm::ViewportManager::unregisterSource, "source_id"_a,
             nb::call_guard<nb::gil_scoped_release>(),
             R"doc(Remove a source when it has no open viewports.

Args:
    source_id: Identifier of the source to remove.

Raises:
    ValueError: The source has open viewports.
    KeyError: The source is not registered.
)doc")
        .def("has_subscription", &vm::ViewportManager::hasSubscription, "viewport_id"_a, nb::kw_only(), "owner"_a,
             "source_id"_a, nb::call_guard<nb::gil_scoped_release>(),
             R"doc(Check a subscription without renewing its inactivity lease.

Args:
    viewport_id: Viewport to check.
    owner: Expected owner of the viewport.
    source_id: Expected source of the viewport.

Returns:
    True if the viewport exists and matches both owner and source, even when hidden.
)doc")
        .def("is_visible", &vm::ViewportManager::isVisible, "source_id"_a, nb::call_guard<nb::gil_scoped_release>(),
             "Return whether any open, visible viewport displays the source.")
        .def("sources", &vm::ViewportManager::listSources, nb::call_guard<nb::gil_scoped_release>(),
             "Return a list of dictionaries describing the registered sources, without connecting them.")
        .def(
            "open",
            [](vm::ViewportManager& manager, const std::string& source, const std::string& owner,
               std::optional<std::string> id) { return manager.open(source, owner, id.value_or("")); },
            "source_id"_a, nb::kw_only(), "owner"_a, "viewport_id"_a = nb::none(),
            nb::call_guard<nb::gil_scoped_release>(),
            R"doc(Open a viewport on a source; the source connects in the background.

Opening an existing viewport identifier again with the same owner and source returns its state.

Args:
    source_id: Registered source to display.
    owner: Non-empty session identifier that owns the viewport.
    viewport_id: Identifier of at most 128 characters, or None to generate one.

Returns:
    Viewport state dictionary with ``id``, ``source``, ``phase``, ``error``, ``visible``, ``width``, ``height`` and
    ``presentation``.

Raises:
    ValueError: The owner is empty, the identifier is too long or bound to another source, or the subscription
        limit (1024 in total, 128 per owner) is reached.
    RuntimeError: The manager has stopped.
    PermissionError: The identifier belongs to another owner.
    KeyError: The source is not registered.
)doc")
        .def(
            "state",
            [](vm::ViewportManager& manager, const std::string& id, const std::string& owner)
            { return manager.getState(id, owner); },
            "viewport_id"_a, nb::kw_only(), "owner"_a, nb::call_guard<nb::gil_scoped_release>(),
            R"doc(Read a viewport's state and renew the owner's lease.

Args:
    viewport_id: Viewport to read.
    owner: Owner of the viewport.

Returns:
    Viewport state dictionary with ``id``, ``source``, ``phase``, ``error``, ``visible``, ``width``, ``height`` and
    ``presentation``.

Raises:
    KeyError: The viewport does not exist.
    PermissionError: The viewport belongs to another owner.
)doc")
        .def(
            "states", [](vm::ViewportManager& manager, const std::string& owner) { return manager.listStates(owner); },
            nb::kw_only(), "owner"_a, nb::call_guard<nb::gil_scoped_release>(),
            "Return the state dictionaries of the owner's viewports and renew their leases.")
        .def(
            "update",
            [](vm::ViewportManager& manager, const std::string& id, const std::string& owner, nb::handle visible,
               nb::handle width, nb::handle height)
            {
                if (!PyBool_Check(visible.ptr()))
                {
                    throw nb::type_error(("visible must be a bool, got " + vm::bindings::typeName(visible)).c_str());
                }
                constexpr auto limit = vm::ViewportManager::s_kMaxViewportDimension;
                const auto w = toInteger<uint32_t>(width, "width", 1, limit);
                const auto h = toInteger<uint32_t>(height, "height", 1, limit);
                const auto show = nb::cast<bool>(visible);
                nb::gil_scoped_release guard;
                return manager.update(id, owner, show, w, h);
            },
            "viewport_id"_a, nb::kw_only(), "owner"_a, "visible"_a, "width"_a, "height"_a,
            nb::sig("def update(self, viewport_id: str, *, owner: str, visible: bool, width: typing.SupportsIndex, "
                    "height: typing.SupportsIndex) -> "
                    "dict[str, typing.Any]"),
            R"doc(Set a viewport's visibility and size, and renew the owner's lease. Releases the GIL.

The source receives the aggregate demand of its viewports in the background: visible when any viewport is visible,
with the size of the largest visible area.

Args:
    viewport_id: Viewport to update.
    owner: Owner of the viewport.
    visible: Whether the viewport is visible.
    width: Width in pixels, from 1 to 8192.
    height: Height in pixels, from 1 to 8192.

Returns:
    Viewport state dictionary with ``id``, ``source``, ``phase``, ``error``, ``visible``, ``width``, ``height`` and
    ``presentation``.

Raises:
    TypeError: ``visible`` is not a bool, or a dimension is a bool or not an integer, such as an ``int`` or
        ``numpy.int64``.
    ValueError: A dimension is not from 1 to 8192.
    KeyError: The viewport does not exist.
    PermissionError: The viewport belongs to another owner.
)doc")
        .def(
            "read_frame",
            [](vm::ViewportManager& manager, const std::string& id, const std::string& owner)
            {
                std::optional<vm::ViewportFrame> frame;
                {
                    nb::gil_scoped_release guard;
                    frame = manager.readFrame(id, owner);
                }
                return frame ? exportFrame(*frame) : nb::none();
            },
            "viewport_id"_a, nb::kw_only(), "owner"_a,
            nb::sig("def read_frame(self, viewport_id: str, *, owner: str) -> "
                    "isaacsim.viewports.manager.ViewportFrame | None"),
            R"doc(Read the latest frame, stamped with the manager's source and generation.

Releases the GIL while reading.

Args:
    viewport_id: Viewport to read.
    owner: Owner of the viewport.

Returns:
    ``ViewportFrame``, or None before the source connects or while it has no frame.

Raises:
    KeyError: The viewport does not exist, or it is closed or replaced during the read.
    PermissionError: The viewport belongs to another owner.
    ValueError: The source returned a frame with invalid metadata.
    RuntimeError: The source provides no image frames, or a Python source raised.
)doc")
        .def("picking_capabilities", &vm::ViewportManager::pickingCapabilities, "viewport_id"_a, nb::kw_only(),
             "owner"_a, nb::call_guard<nb::gil_scoped_release>(),
             R"doc(Return the source's picking capabilities and renew the owner's lease.

Args:
    viewport_id: Viewport to query.
    owner: Owner of the viewport.

Returns:
    Dictionary of boolean ``point``, ``region``, ``multiple_hits``, ``exact_capture`` and ``native_events`` flags,
    or an empty dictionary before the source connects.

Raises:
    KeyError: The viewport does not exist.
    PermissionError: The viewport belongs to another owner.
)doc")
        .def("pick", &vm::ViewportManager::pick, "viewport_id"_a, nb::kw_only(), "owner"_a, "request"_a,
             nb::call_guard<nb::gil_scoped_release>(),
             R"doc(Authorize and route a pick to the source, serialized with updates and close. Return hit records.

Exceptions raised by a Python source's ``pick`` propagate unchanged.

Args:
    viewport_id: Viewport to pick in.
    owner: Owner of the viewport.
    request: JSON-compatible dictionary with normalized ``x`` and ``y`` for a point, or ``left``, ``top``, ``right``
        and ``bottom`` for a region; optional ``maximum_hits`` from 1 to 4096; and an optional ``capture`` identity.

Returns:
    Dictionary whose ``hits`` list contains dictionaries with a string ``object_id``.

Raises:
    TypeError: The request is not JSON-compatible, for example because it contains NaN.
    ValueError: The request is malformed, mixes a point and a region, has coordinates outside [0, 1] or an empty
        region, asks for an operation the source does not support, names an obsolete capture, or the source
        returned an invalid result.
    KeyError: The viewport does not exist, the source is not connected yet, or the viewport is closed or replaced
        during the pick.
    PermissionError: The viewport belongs to another owner.
)doc")
        .def("close", &vm::ViewportManager::close, "viewport_id"_a, nb::kw_only(), "owner"_a,
             nb::call_guard<nb::gil_scoped_release>(),
             R"doc(Close a viewport; closing an unknown or already closed viewport does nothing.

The source is released in the background when its last viewport closes.

Args:
    viewport_id: Viewport to close.
    owner: Owner of the viewport.

Raises:
    PermissionError: The viewport belongs to another owner.
)doc")
        .def(
            "expire",
            [](vm::ViewportManager& manager, nb::handle idleSeconds)
            {
                const double seconds = toDouble(idleSeconds, "idle_seconds");
                nb::gil_scoped_release guard;
                manager.expire(seconds);
            },
            nb::kw_only(), "idle_seconds"_a = 60.0,
            nb::sig("def expire(self, *, idle_seconds: typing.SupportsFloat = 60.0) -> None"),
            R"doc(Close every viewport whose owner has not renewed it for at least ``idle_seconds``.

Args:
    idle_seconds: Inactivity interval in seconds, measured on a monotonic clock.

Raises:
    TypeError: ``idle_seconds`` is a bool or not a real number.
    ValueError: ``idle_seconds`` is negative or not finite.
)doc")
        .def("stop", &vm::ViewportManager::stop, nb::call_guard<nb::gil_scoped_release>(),
             R"doc(Stop the manager without blocking.

Closes every viewport, unregisters every source, releases connected sources in the background, and stops the
inactivity timer. Later ``register`` and ``open`` calls raise ``RuntimeError``. Call ``wait_stopped`` before you
release anything that callbacks use.
)doc")
        .def(
            "wait_stopped",
            [](vm::ViewportManager& manager, nb::handle timeout)
            {
                const double seconds = toDouble(timeout, "timeout");
                if (!std::isfinite(seconds) || seconds < 0 ||
                    seconds >= double(std::numeric_limits<int64_t>::max()) / 1000)
                {
                    throw std::invalid_argument("Timeout must be finite, nonnegative, and representable in milliseconds");
                }
                nb::gil_scoped_release guard;
                return manager.waitStopped(std::chrono::milliseconds(static_cast<int64_t>(seconds * 1000)));
            },
            "timeout"_a = 5.0, nb::sig("def wait_stopped(self, timeout: typing.SupportsFloat = 5.0) -> bool"),
            R"doc(Wait for background work to finish after ``stop``. Releases the GIL while waiting.

After a timeout, callbacks can still run: keep everything they use alive and call this method again.

Args:
    timeout: Maximum wait in seconds.

Returns:
    True when the manager has stopped and no background work remains, False on timeout.

Raises:
    TypeError: ``timeout`` is a bool or not a real number.
    ValueError: ``timeout`` is negative, not finite, or too large to express in milliseconds.
)doc");
}
