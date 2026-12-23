// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/manager/nanobind/FrameCaster.hpp>
#include <isaacsim/viewports/manager/nanobind/MetadataCaster.hpp>
#include <isaacsim/viewports/presentation/FrameEncoder.hpp>
#include <isaacsim/viewports/presentation/LocalTextureServer.hpp>
#include <isaacsim/viewports/presentation/NvJpegEncoder.hpp>
#include <isaacsim/viewports/presentation/Presentation.hpp>
#include <isaacsim/viewports/presentation/SharedFrameBuffer.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/unique_ptr.h>
#include <nanobind/stl/vector.h>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace nb = nanobind;
using namespace nb::literals;
namespace vp = isaacsim::viewports::presentation;
namespace vm = isaacsim::viewports::manager;
namespace bridge = vm::bindings;
namespace ca = isaacsim::common::array;

namespace
{
using bridge::toInteger;
using bridge::typeName;
// Offers and requests cross the boundary as plain tuples in field order; the Python package wraps them in its
// PresentationOffer and PresentationRequest dataclasses.
using OfferFields = std::tuple<std::string, std::string, std::string, bool, bool>;
using RequestFields = std::tuple<std::string, std::string, bool, bool>;
vp::PresentationOffer toOffer(const OfferFields& fields)
{
    return { std::get<0>(fields), std::get<1>(fields), std::get<2>(fields), std::get<3>(fields), std::get<4>(fields) };
}
std::vector<vp::PresentationOffer> toOffers(const std::vector<OfferFields>& values)
{
    std::vector<vp::PresentationOffer> result;
    result.reserve(values.size());
    for (const auto& value : values)
    {
        result.push_back(toOffer(value));
    }
    return result;
}
OfferFields fromOffer(const vp::PresentationOffer& offer)
{
    return { offer.transport, offer.codec, offer.memory, offer.lossless, offer.alpha };
}
vp::PresentationRequest toRequest(const RequestFields& fields)
{
    return { std::get<0>(fields), std::get<1>(fields), std::get<2>(fields), std::get<3>(fields) };
}
vp::Deployment toDeployment(const std::string& value)
{
    if (value == "in_process")
    {
        return vp::Deployment::eInProcess;
    }
    if (value == "local")
    {
        return vp::Deployment::eLocal;
    }
    if (value == "remote")
    {
        return vp::Deployment::eRemote;
    }
    throw std::invalid_argument("Deployment must be in_process, local or remote, got " + value);
}
// Library candidates may be any iterable of str, including a one-shot generator; a single str or bytes is rejected so
// that it is not split into characters.
std::vector<std::string> toStrings(nb::handle value, const std::string& name)
{
    const auto notIterable = [&]
    { return nb::type_error((name + " must be an iterable of str, got " + typeName(value)).c_str()); };
    // Only an object without the iteration protocol gets the argument message; any exception the iterable raises
    // itself, from __iter__ or __next__ and including a TypeError, propagates unchanged.
    if (PyUnicode_Check(value.ptr()) || PyBytes_Check(value.ptr()) ||
        (!PyType_GetSlot(Py_TYPE(value.ptr()), Py_tp_iter) && !PySequence_Check(value.ptr())))
    {
        throw notIterable();
    }
    const nb::object iterator = nb::steal(PyObject_GetIter(value.ptr()));
    if (!iterator.is_valid())
    {
        throw nb::python_error();
    }
    std::vector<std::string> result;
    while (true)
    {
        const nb::object item = nb::steal(PyIter_Next(iterator.ptr()));
        if (!item.is_valid())
        {
            if (PyErr_Occurred())
            {
                throw nb::python_error();
            }
            return result;
        }
        const auto index = name + "[" + std::to_string(result.size()) + "]";
        if (!PyUnicode_Check(item.ptr()))
        {
            throw nb::type_error((index + " must be a str, got " + typeName(item)).c_str());
        }
        // A str with a lone surrogate, such as os.fsdecode of a non-UTF-8 POSIX path, has no UTF-8 form.
        Py_ssize_t size = 0;
        const char* text = PyUnicode_AsUTF8AndSize(item.ptr(), &size);
        if (!text)
        {
            PyErr_Clear();
            throw nb::type_error(
                (index + " must be a str that UTF-8 can encode, got " + nb::cast<std::string>(nb::repr(item))).c_str());
        }
        result.emplace_back(text, static_cast<size_t>(size));
    }
}
// Keeps a factory's Python session for the native registry. open() hands the Python object itself to the caller, who
// closes it directly; close() implements the PresentationSession interface.
class PythonSession final : public vp::PresentationSession
{
public:
    explicit PythonSession(nb::handle value) : object(bridge::retain(value))
    {
        if (!nb::hasattr(value, "close") || !PyCallable_Check(value.attr("close").ptr()))
        {
            throw nb::type_error(
                ("A presentation factory must return a session with a callable close(), got " + typeName(value)).c_str());
        }
    }
    void close() override
    {
        bridge::invokePython([&] { object->attr("close")(); });
    }
    std::shared_ptr<nb::object> object;
};
nb::bytes toBytes(const std::vector<uint8_t>& bytes)
{
    return nb::bytes(bytes.data(), bytes.size());
}
// Callback parameters are nb::callable, so nanobind rejects other objects, and None unless optional, with TypeError.
using TextureReader =
    nb::typed<nb::callable,
              nb::typed<nb::tuple, nb::typed<nb::dict, nb::str, nb::any>, nb::typed<nb::sequence, nb::int_>, nb::object>(
                  nb::typed<nb::dict, nb::str, nb::any>)>;
}

NB_MODULE(_bindings, module)
{
    module.doc() = "Native image encoders, shared frame buffers, texture transport and presentation negotiation.";
    nb::module_::import_("isaacsim.viewports.manager");
    nb::class_<vp::NvJpegEncoder>(module, "NvJpegEncoder", R"doc(Optional nvJPEG encoder on one CUDA device.

Prefer ``load_nvjpeg_encoder``, which also searches the installed CUDA toolkit wheels and returns why the encoder is
unavailable instead of raising.
)doc")
        .def(
            "__init__",
            [](vp::NvJpegEncoder* self, nb::handle nvjpeg, nb::handle cudart, nb::handle quality, nb::handle device)
            {
                auto nvjpegNames = toStrings(nvjpeg, "nvjpeg");
                auto cudartNames = toStrings(cudart, "cudart");
                const auto level = toInteger<int>(quality, "NvJpegEncoder quality", 1, 100);
                const auto ordinal = toInteger<int>(device, "NvJpegEncoder device", 0, INT32_MAX);
                new (self) vp::NvJpegEncoder(std::move(nvjpegNames), std::move(cudartNames), level, ordinal);
            },
            "nvjpeg"_a.none() = nb::tuple(), "cudart"_a.none() = nb::tuple(), nb::kw_only(), "quality"_a.none() = 90,
            "device"_a.none() = 0,
            nb::sig("def __init__(self, nvjpeg: collections.abc.Iterable[str] = (), cudart: "
                    "collections.abc.Iterable[str] = (), *, quality: int = 90, device: int = 0) -> None"),
            R"doc(Load nvJPEG and the CUDA runtime and create the encoder.

Args:
    nvjpeg: nvJPEG library names or paths to try in order, in any iterable of ``str`` such as a list or generator.
        When empty, the ``ISAACSIM_NVJPEG_LIBRARY`` override and the platform library names are tried.
    cudart: CUDA runtime library names or paths to try in order, in any iterable of ``str``. When empty, the
        ``ISAACSIM_CUDART_LIBRARY`` override and the platform library names are tried.
    quality: JPEG quality from 1 to 100.
    device: CUDA device ordinal that encodes, from 0 to 2147483647.

Raises:
    TypeError: ``nvjpeg`` or ``cudart`` is a single ``str`` or ``bytes``, is not iterable, or has an item that is not
        a ``str``; or ``quality`` or ``device`` is not an integer, such as an ``int`` or ``numpy.int64`` (a bool is
        rejected too).
    ValueError: ``quality`` is outside 1 to 100 or ``device`` is outside 0 to 2147483647; checked before any library
        is loaded.
    RuntimeError: A library cannot be loaded, a required function is missing, the CUDA device cannot be selected,
        including a device that does not exist, or nvJPEG initialization fails.
)doc")
        .def(
            "encode",
            [](vp::NvJpegEncoder& encoder, nb::handle value)
            {
                const auto pixels = bridge::readArray(value);
                std::vector<uint8_t> bytes;
                {
                    nb::gil_scoped_release guard;
                    bytes = encoder.encode(pixels);
                }
                return toBytes(bytes);
            },
            "pixels"_a, nb::sig("def encode(self, pixels: numpy.typing.ArrayLike) -> bytes"),
            R"doc(Encode CPU RGB8 or RGBA8 pixels as JPEG without chroma subsampling. Releases the GIL while encoding.

Alpha is discarded.

Args:
    pixels: CPU uint8 array of shape (height, width, 3 or 4), with each dimension from 1 to 16384.

Returns:
    Complete JPEG file bytes.

Raises:
    ValueError: ``pixels`` does not have that shape, dtype or device.
    RuntimeError: The encoder is closed, the CUDA device cannot be selected, or a CUDA or nvJPEG call fails.
)doc")
        .def("close", &vp::NvJpegEncoder::close, nb::call_guard<nb::gil_scoped_release>(),
             R"doc(Release GPU allocations and encoder state; repeated closes are harmless. Releases the GIL.

Raises:
    RuntimeError: The CUDA device cannot be selected; the encoder's destructor then retries the release.
)doc");
    nb::class_<vp::SharedFrameBuffer>(
        module, "SharedFrameBuffer", "Bounded anonymous shared-memory image transport with retained reader leases.")
        .def(
            "__init__",
            [](vp::SharedFrameBuffer* self, nb::handle capacity, nb::handle slots)
            {
                const auto bytes = toInteger<size_t>(capacity, "SharedFrameBuffer capacity", 1, 512 * 1024 * 1024);
                const auto count = toInteger<size_t>(slots, "SharedFrameBuffer slots", 2, 16);
                new (self) vp::SharedFrameBuffer(bytes, count);
            },
            "capacity"_a.none(), "slots"_a.none() = 3,
            nb::sig("def __init__(self, capacity: int, slots: int = 3) -> None"),
            R"doc(Allocate an anonymous mapping.

Use the exported ``isaacsim.viewports.presentation.SharedFrameBuffer``, which transfers the buffer to spawned
processes.

Args:
    capacity: Bytes per slot, from 1 to 512 MiB.
    slots: Number of slots, from 2 to 16.

Raises:
    TypeError: ``capacity`` or ``slots`` is not an integer, such as an ``int`` or ``numpy.int64``; a bool is
        rejected too.
    ValueError: ``capacity`` or ``slots`` is out of range.
    RuntimeError: The operating system cannot create the mapping or its mutex.
)doc")
        .def_static(
            "attach",
            [](int64_t memory, int64_t synchronization) {
                return std::make_unique<vp::SharedFrameBuffer>(vp::SharedBufferHandles{ memory, synchronization });
            },
            "memory"_a, "synchronization"_a = -1,
            R"doc(Attach to handles exported by ``handles`` by duplicating them.

The caller keeps ownership of the handles it passes.

Args:
    memory: POSIX descriptor or Windows mapping handle.
    synchronization: Windows mutex handle; ignored on POSIX.

Returns:
    A buffer that shares the exporter's slots.

Raises:
    ValueError: A handle is invalid or the mapping has an unexpected size, format or layout.
    RuntimeError: The operating system cannot duplicate, query or map the handles.
)doc")
        .def_prop_ro(
            "handles",
            [](const vp::SharedFrameBuffer& buffer)
            {
                const auto handles = buffer.getHandles();
                return std::make_tuple(handles.memory, handles.synchronization);
            },
            "Borrowed (memory, synchronization) handles; they are valid only while this buffer exists.")
        .def(
            "publish",
            [](vp::SharedFrameBuffer& buffer, nb::handle value)
            {
                auto frame = bridge::readFrame(value);
                nb::gil_scoped_release guard;
                return buffer.publish(frame);
            },
            "frame"_a, nb::sig("def publish(self, frame: isaacsim.viewports.manager.ViewportFrame) -> bool"),
            R"doc(Copy an RGBA8 frame and optional float32 CPU depth into a free slot. Releases the GIL while copying.

Args:
    frame: Frame with (height, width, 4) uint8 pixels.

Returns:
    True when the frame was stored, False when it was dropped because every slot except the newest is leased.

Raises:
    ValueError: The frame metadata is invalid or exceeds 4096 bytes, the color or depth layout is unsupported, or
        the image does not fit in a slot.
    RuntimeError: The frame has no pixel array or the shared lock is unusable.
)doc")
        .def(
            "read_frame",
            [](const vp::SharedFrameBuffer& buffer)
            {
                std::optional<vm::ViewportFrame> frame;
                {
                    nb::gil_scoped_release guard;
                    frame = buffer.readFrame();
                }
                return frame ? bridge::exportFrame(*frame) : nb::none();
            },
            nb::sig("def read_frame(self) -> isaacsim.viewports.manager.ViewportFrame | None"),
            R"doc(Return the newest frame without copying pixels. Releases the GIL while reading.

The returned arrays alias shared memory; their slot is not reused while any of them is alive.

Returns:
    The newest frame, or None before the first publication.

Raises:
    RuntimeError: The shared header is corrupt or the shared lock is unusable.
)doc");
    nb::class_<vp::LocalTextureServer>(
        module, "LocalTextureServer", "Linux same-user GPU texture descriptor broker over a private Unix socket.")
        .def(
            "__init__",
            [](vp::LocalTextureServer* self, TextureReader read)
            {
                auto callback = bridge::retain(read);
                new (self) vp::LocalTextureServer(
                    [callback](const vm::Metadata& request)
                    {
                        return bridge::invokePython(
                            [&]
                            {
                                auto result = (*callback)(bridge::toPython(request));
                                if (!nb::isinstance<nb::tuple>(result))
                                {
                                    throw std::invalid_argument(
                                        "A texture reader must return a (metadata, descriptors, owner) tuple, got " +
                                        typeName(result));
                                }
                                if (nb::len(result) != 3)
                                {
                                    throw std::invalid_argument(
                                        "A texture reader must return a (metadata, descriptors, owner) tuple, got " +
                                        std::to_string(nb::len(result)) + " items");
                                }
                                auto response = nb::borrow<nb::tuple>(result);
                                return vp::TextureResponse{ bridge::fromPython(response[0]),
                                                            nb::cast<std::vector<int>>(response[1]),
                                                            bridge::retain(response[2]) };
                            });
                    });
            },
            "read"_a,
            R"doc(Start the broker on a background thread.

Args:
    read: Callable that receives each request dictionary and returns a (metadata, descriptors, owner) tuple;
        ``owner`` is kept alive until the descriptors are sent. It runs on the broker thread, and an exception or
        malformed result is sent to the client as an ``error`` reply.

Raises:
    TypeError: ``read`` is not callable.
    ValueError: The socket path is too long.
    RuntimeError: The platform is not Linux, the runtime or home directory is not owned by the current user or is
        writable by group or others, the socket directory is not private and owned by the current user, or the
        socket cannot be created.
)doc")
        .def_prop_ro("path", &vp::LocalTextureServer::getPath, "Filesystem path of the private Unix socket.")
        .def("close", &vp::LocalTextureServer::close, nb::call_guard<nb::gil_scoped_release>(),
             "Stop accepting requests and wait at most two seconds for callbacks to finish. Releases the GIL.");
    module.def(
        "negotiate",
        [](const std::vector<OfferFields>& offers, const std::vector<OfferFields>& consumer,
           const std::string& deployment, const RequestFields& request)
        { return vp::negotiate(toOffers(offers), toOffers(consumer), toDeployment(deployment), toRequest(request)); },
        "offers"_a, "consumer"_a, "deployment"_a, "request"_a,
        R"doc(Select the preferred producer offer that the consumer also supports.

Use ``isaacsim.viewports.presentation.negotiate``, which takes ``PresentationOffer`` and ``PresentationRequest``
values.

Args:
    offers: Producer offers as (transport, codec, memory, lossless, alpha) tuples.
    consumer: Consumer offers in the same form.
    deployment: ``"in_process"``, ``"local"`` or ``"remote"``.
    request: Required (transport, codec, lossless, alpha).

Returns:
    Index of the selected offer in ``offers``.

Raises:
    ValueError: The deployment is unknown or no offer satisfies the request.
)doc");
    nb::class_<vp::PresentationRegistry>(
        module, "PresentationRegistry", "Registry of installed presentation providers, keyed by offer tuples.")
        .def(nb::init<>(), "Create an empty registry.")
        .def(
            "register",
            [](vp::PresentationRegistry& registry, const OfferFields& offer, nb::callable factory)
            {
                auto callback = bridge::retain(factory);
                registry.registerProvider(toOffer(offer),
                                          [callback](const vm::Metadata& options)
                                          {
                                              return bridge::invokePython(
                                                  [&]() -> std::shared_ptr<vp::PresentationSession> {
                                                      return std::make_shared<PythonSession>(
                                                          (*callback)(**nb::cast<nb::dict>(bridge::toPython(options))));
                                                  });
                                          });
            },
            "offer"_a, "factory"_a,
            nb::sig("def register(self, offer: tuple[str, str, str, bool, bool], factory: "
                    "collections.abc.Callable[..., typing.Any]) -> None"),
            R"doc(Register a unique route; the C++ name is ``registerProvider``.

Args:
    offer: Route as a (transport, codec, memory, lossless, alpha) tuple.
    factory: Callable that receives the open options as keyword arguments and returns a session with ``close()``.

Raises:
    TypeError: ``factory`` is not callable.
    ValueError: An identical offer is already registered.
)doc")
        .def_prop_ro(
            "offers",
            [](const vp::PresentationRegistry& registry)
            {
                std::vector<OfferFields> result;
                for (const auto& offer : registry.getOffers())
                {
                    result.push_back(fromOffer(offer));
                }
                return result;
            },
            "Registered offers as (transport, codec, memory, lossless, alpha) tuples in registration order.")
        .def(
            "open",
            [](const vp::PresentationRegistry& registry, const std::vector<OfferFields>& consumer,
               const std::string& deployment, const RequestFields& request, nb::dict options)
            {
                const auto result = registry.open(
                    toOffers(consumer), toDeployment(deployment), toRequest(request), bridge::fromPython(options));
                return nb::make_tuple(
                    fromOffer(result.first), *std::static_pointer_cast<PythonSession>(result.second)->object);
            },
            "consumer"_a, "deployment"_a, "request"_a, "options"_a,
            nb::sig("def open(self, consumer: collections.abc.Sequence[tuple[str, str, str, bool, bool]], deployment: "
                    "str, request: tuple[str, str, bool, bool], options: dict[str, typing.Any]) -> "
                    "tuple[tuple[str, str, str, bool, bool], typing.Any]"),
            R"doc(Negotiate a route and open a session from its factory.

Use ``isaacsim.viewports.presentation.PresentationRegistry``, which takes ``PresentationOffer`` values.

Args:
    consumer: Consumer offers as (transport, codec, memory, lossless, alpha) tuples.
    deployment: ``"in_process"``, ``"local"`` or ``"remote"``.
    request: Required (transport, codec, lossless, alpha).
    options: JSON-compatible options passed to the selected factory as keyword arguments.

Returns:
    Tuple of the selected offer tuple and the session returned by its factory.

Raises:
    TypeError: The factory returned an object without a callable ``close``.
    ValueError: The deployment is unknown or no offer satisfies the request.
    RuntimeError: The factory raised.
)doc");
    module.def(
        "encode_png",
        [](nb::handle value)
        {
            const auto pixels = bridge::readArray(value);
            std::vector<uint8_t> bytes;
            {
                nb::gil_scoped_release guard;
                bytes = vp::encodePng(pixels);
            }
            return toBytes(bytes);
        },
        "pixels"_a, nb::sig("def encode_png(pixels: numpy.typing.ArrayLike) -> bytes"),
        R"doc(Encode an exact, unfiltered RGBA8 PNG. Releases the GIL while encoding.

Args:
    pixels: Nonempty CPU uint8 array of shape (height, width, 4).

Returns:
    Complete PNG file bytes.

Raises:
    ValueError: ``pixels`` does not have that shape, dtype or device.
    RuntimeError: libpng fails.
)doc");
    // Final: from_provider is a static factory that returns a FrameEncoder, so a subclass would silently lose its
    // overrides through it.
    nb::class_<vp::FrameEncoder>(module, "FrameEncoder",
                                 "Encode CPU RGBA8 pixels as JPEG with optional PNG fallback, using the native "
                                 "libjpeg-turbo and libpng codecs. It cannot be subclassed.",
                                 nb::is_final())
        .def(
            "__init__",
            [](vp::FrameEncoder* self, std::string codec, nb::handle quality)
            {
                const auto level = toInteger<int>(quality, "FrameEncoder quality", 1, 100);
                new (self) vp::FrameEncoder(std::move(codec), level);
            },
            "codec"_a = "auto", nb::kw_only(), "quality"_a.none() = 90,
            nb::sig("def __init__(self, codec: str = 'auto', *, quality: int = 90) -> None"),
            R"doc(Create an encoder with the native libjpeg-turbo and libpng codecs.

Args:
    codec: ``"auto"`` prefers JPEG and falls back to PNG; ``"jpeg"`` and ``"png"`` use only that codec.
    quality: JPEG quality from 1 to 100.

Raises:
    TypeError: ``codec`` is not a ``str``, or ``quality`` is not an integer, such as an ``int`` or ``numpy.int64``;
        a bool is rejected too.
    ValueError: ``codec`` is unknown or ``quality`` is out of range.
    RuntimeError: The native JPEG encoder cannot be initialized.
)doc")
        .def_static(
            "from_provider",
            [](std::optional<nb::callable> jpeg, std::optional<std::string> reason, std::optional<nb::callable> close,
               bool strict)
            {
                vp::FrameEncoder::EncodeFunction encode;
                std::function<void()> cleanup;
                if (jpeg)
                {
                    auto callback = bridge::retain(*jpeg);
                    encode = [callback](const ca::Array& pixels)
                    {
                        return bridge::invokePython(
                            [&]
                            {
                                auto bytes = nb::cast<nb::bytes>((*callback)(bridge::exportArray(pixels)));
                                auto data = reinterpret_cast<const uint8_t*>(bytes.c_str());
                                return std::vector<uint8_t>(data, data + bytes.size());
                            });
                    };
                }
                if (close)
                {
                    auto callback = bridge::retain(*close);
                    cleanup = [callback] { bridge::invokePython([&] { (*callback)(); }); };
                }
                return std::make_unique<vp::FrameEncoder>(
                    std::move(encode), std::move(reason), std::move(cleanup), strict);
            },
            "jpeg"_a = nb::none(), "reason"_a = nb::none(), nb::kw_only(), "close"_a = nb::none(), "strict"_a = false,
            nb::sig("def from_provider(jpeg: collections.abc.Callable[[numpy.ndarray], bytes] | None = None, "
                    "reason: str | None = None, *, close: collections.abc.Callable[[], None] | None = None, "
                    "strict: bool = False) -> FrameEncoder"),
            R"doc(Create an encoder around an optional external JPEG provider, such as an ``NvJpegEncoder``.

Args:
    jpeg: Callable that receives a read-only RGBA8 array and returns JPEG bytes, or None to encode PNG.
    reason: Initial ``jpeg_error`` value, for example why no provider is available.
    close: Callable run once by the first ``close``, or None.
    strict: Whether a provider failure raises from ``encode`` instead of switching to PNG.

Returns:
    The new encoder.

Raises:
    TypeError: ``jpeg`` or ``close`` is neither callable nor None.
)doc")
        .def_prop_ro("encoding", &vp::FrameEncoder::getEncoding, nb::call_guard<nb::gil_scoped_release>(),
                     "Selected codec, ``\"jpeg\"`` or ``\"png\"``; ``\"png\"`` after closing or JPEG fallback.")
        .def_prop_ro("jpeg_error", &vp::FrameEncoder::getJpegError, nb::call_guard<nb::gil_scoped_release>(),
                     "Why JPEG became unavailable, or None.")
        .def(
            "encode",
            [](vp::FrameEncoder& encoder, nb::handle value)
            {
                const auto pixels = bridge::readArray(value);
                vp::EncodedImage result;
                {
                    nb::gil_scoped_release guard;
                    result = encoder.encode(pixels);
                }
                return std::make_tuple(toBytes(result.bytes), result.encoding);
            },
            "pixels"_a, nb::sig("def encode(self, pixels: numpy.typing.ArrayLike) -> tuple[bytes, str]"),
            R"doc(Encode one CPU RGBA8 image. Releases the GIL while encoding.

When the encoder is not strict and JPEG encoding fails, the error is stored in ``jpeg_error`` and this and every
later call encode PNG.

Args:
    pixels: Nonempty CPU uint8 array of shape (height, width, 4).

Returns:
    Tuple of the encoded bytes and the codec used, ``"jpeg"`` or ``"png"``.

Raises:
    ValueError: ``pixels`` does not have that shape, dtype or device.
    RuntimeError: The encoder is closed, PNG encoding fails, or JPEG encoding fails in strict mode.
)doc")
        .def("close", &vp::FrameEncoder::close, nb::call_guard<nb::gil_scoped_release>(),
             R"doc(Wait for in-flight work and release resources; repeated closes are harmless. Releases the GIL.

Raises:
    RuntimeError: The ``close`` callback raised.
)doc");
}
