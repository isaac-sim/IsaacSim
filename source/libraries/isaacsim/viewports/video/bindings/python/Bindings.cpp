// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/manager/nanobind/FrameCaster.hpp>
#include <isaacsim/viewports/manager/nanobind/MetadataCaster.hpp>
#include <isaacsim/viewports/video/VideoEncoder.hpp>
#include <isaacsim/viewports/video/WebRtcSession.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>
namespace nb = nanobind;
using namespace nb::literals;
namespace vv = isaacsim::viewports::video;
namespace vm = isaacsim::viewports::manager;
namespace bridge = vm::bindings;
using bridge::rangeError;
using bridge::toDouble;
using bridge::toInteger;
using bridge::typeName;
namespace
{
// Native destruction drains a worker that can still be entering a Python reader.
class PythonWebRtcSession : public vv::WebRtcSession
{
public:
    using vv::WebRtcSession::WebRtcSession;
    ~PythonWebRtcSession()
    {
        nb::gil_scoped_release guard;
        close();
    }
};
// Python passes ICE servers as mappings with the IceServer field names; unknown keys are rejected so that a misspelt
// credential is not silently dropped.
std::vector<vv::IceServer> readIceServers(nb::handle servers)
{
    if (nb::isinstance<nb::str>(servers) || nb::isinstance<nb::bytes>(servers) || !PySequence_Check(servers.ptr()))
    {
        throw nb::type_error(("ice_servers must be a sequence of mappings, got " + typeName(servers)).c_str());
    }
    const nb::object mapping = nb::module_::import_("collections.abc").attr("Mapping");
    std::vector<vv::IceServer> result;
    size_t index = 0;
    for (nb::handle entry : servers)
    {
        const std::string name = "ice_servers[" + std::to_string(index++) + "]";
        if (!nb::isinstance(entry, mapping))
        {
            throw nb::type_error((name + " must be a mapping, got " + typeName(entry)).c_str());
        }
        vv::IceServer server;
        bool hasUrl = false;
        for (nb::handle key : entry)
        {
            if (!nb::isinstance<nb::str>(key))
            {
                throw nb::type_error((name + " keys must be strings, got " + typeName(key)).c_str());
            }
            const auto field = nb::cast<std::string>(key);
            std::string* target = field == "url"        ? &server.url :
                                  field == "username"   ? &server.username :
                                  field == "credential" ? &server.credential :
                                                          nullptr;
            if (!target)
            {
                throw nb::value_error(
                    (name + " has unknown key '" + field + "'; expected url, username or credential").c_str());
            }
            const nb::object value = entry[key];
            if (!nb::isinstance<nb::str>(value))
            {
                throw nb::type_error((name + "['" + field + "'] must be a string, got " + typeName(value)).c_str());
            }
            *target = nb::cast<std::string>(value);
            hasUrl = hasUrl || field == "url";
        }
        if (!hasUrl)
        {
            throw nb::value_error((name + " has no 'url'").c_str());
        }
        result.push_back(std::move(server));
    }
    return result;
}
// A maximum frame rate in (0, 240].
double toFrameRate(nb::handle value, const std::string& name)
{
    const double rate = toDouble(value, name);
    if (!(rate > 0 && rate <= 240))
    {
        throw rangeError(name, "(0, 240]", value);
    }
    return rate;
}
constexpr int64_t g_kMaxDimension = 16384;
constexpr int64_t g_kMaxDevice = std::numeric_limits<int>::max();
// Seconds cross the boundary as a number in (0, 86400], checked here so that the message names the caller's value, and
// are rounded up to milliseconds; WebRtcSession::answer checks the same range for C++ callers.
std::chrono::milliseconds toTimeout(nb::handle value)
{
    constexpr double kMaxSeconds = 86400;
    const double seconds = toDouble(value, "WebRtcSession.answer timeout", "a number of seconds");
    if (!(seconds > 0 && seconds <= kMaxSeconds))
    {
        throw rangeError("WebRtcSession.answer timeout", "(0, 86400] seconds", value);
    }
    return std::chrono::milliseconds(static_cast<std::chrono::milliseconds::rep>(std::ceil(seconds * 1000)));
}
}
NB_MODULE(_bindings, module)
{
    module.doc() = "Native video encoding and WebRTC viewport streaming.";
    nb::class_<vv::VideoEncoder>(module, "VideoEncoder", "Low-latency H.264 or VP8 encoder with a fixed codec.")
        .def(
            "__init__",
            [](vv::VideoEncoder* self, nb::handle maxFps, const std::string& encoder)
            { new (self) vv::VideoEncoder(toFrameRate(maxFps, "VideoEncoder max_fps"), encoder); },
            "max_fps"_a.none() = 60.0, "encoder"_a = "auto",
            nb::sig("def __init__(self, max_fps: float = 60.0, encoder: str = 'auto') -> None"),
            R"doc(Configure hardware preference and frame rate.

Args:
    max_fps: Maximum frame rate, greater than 0 and at most 240.
    encoder: ``"auto"`` prefers NVENC H.264 and falls back to VP8; ``"cpu"`` requires VP8.

Raises:
    TypeError: ``max_fps`` is not a number, such as an ``int``, ``float`` or ``numpy.float32``; a bool is rejected
        too.
    ValueError: ``max_fps`` is out of range or ``encoder`` is unknown.
)doc")
        .def(
            "select_codec",
            [](vv::VideoEncoder& encoder, bool allowH264, bool allowVp8, nb::handle width, nb::handle height,
               nb::handle device)
            {
                const auto columns = toInteger<uint32_t>(width, "VideoEncoder.select_codec width", 1, g_kMaxDimension);
                const auto rows = toInteger<uint32_t>(height, "VideoEncoder.select_codec height", 1, g_kMaxDimension);
                const auto ordinal = toInteger<int>(device, "VideoEncoder.select_codec device", 0, g_kMaxDevice);
                nb::gil_scoped_release guard;
                return encoder.selectCodec(allowH264, allowVp8, columns, rows, ordinal);
            },
            "allow_h264"_a = true, "allow_vp8"_a = true, "width"_a.none() = 1280, "height"_a.none() = 720,
            "device"_a.none() = 0,
            nb::sig("def select_codec(self, allow_h264: bool = True, allow_vp8: bool = True, width: int = 1280, "
                    "height: int = 720, device: int = 0) -> str"),
            R"doc(Probe encoder availability and lock the codec before negotiating a stream. Releases the GIL.

Args:
    allow_h264: Whether the peer accepts H.264.
    allow_vp8: Whether the peer accepts VP8.
    width: Initial capture width in pixels, from 1 to 16384, rounded up to an even encoded size.
    height: Initial capture height in pixels, from 1 to 16384, rounded up to an even encoded size.
    device: CUDA device ordinal of the initial capture, from 0 to 2147483647; CPU captures use 0.

Returns:
    ``"h264"`` or ``"vp8"``.

Raises:
    TypeError: ``width``, ``height`` or ``device`` is not an integer, such as an ``int`` or ``numpy.int64``; a bool
        is rejected too.
    ValueError: A dimension is outside [1, 16384], ``device`` is outside [0, 2147483647], or this call selects VP8
        and an even-rounded dimension exceeds 16383.
    RuntimeError: No available encoder matches, or the codec already selected is excluded.
)doc")
        .def(
            "encode",
            [](vv::VideoEncoder& encoder, nb::handle frame, nb::handle timestamp, bool keyframe, nb::handle bitrate)
            {
                const auto time = toInteger<int64_t>(
                    timestamp, "VideoEncoder.encode timestamp", 0, std::numeric_limits<int64_t>::max());
                const auto rate = toInteger<uint32_t>(bitrate, "VideoEncoder.encode bitrate", 100000, 100000000);
                auto native = bridge::readFrame(frame);
                std::vector<uint8_t> bytes;
                {
                    nb::gil_scoped_release guard;
                    bytes = encoder.encode(native, time, keyframe, rate);
                }
                return nb::bytes(bytes.data(), bytes.size());
            },
            "frame"_a, "timestamp"_a.none(), "keyframe"_a = false, "bitrate"_a.none() = 3000000,
            nb::sig("def encode(self, frame: isaacsim.viewports.manager.ViewportFrame, timestamp: int, "
                    "keyframe: bool = False, bitrate: int = 3000000) -> bytes"),
            R"doc(Encode one capture, scaling odd dimensions up to the next even dimensions.

Releases the GIL while encoding.

Args:
    frame: Frame with RGB8 or RGBA8 pixels.
    timestamp: Strictly increasing nonnegative timestamp on a 90 kHz clock.
    keyframe: Whether to force a keyframe.
    bitrate: Target bitrate in bits per second, from 100000 to 100000000.

Returns:
    Annex B H.264 or a raw VP8 frame, according to the selected codec. When ``select_codec`` was never called, the
    first call selects the codec for the frame's dimensions and device, preferring H.264 under ``"auto"``.

Raises:
    TypeError: ``timestamp`` or ``bitrate`` is not an integer, such as an ``int`` or ``numpy.int64``; a bool is
        rejected too.
    ValueError: The frame metadata, dimensions or format is invalid, ``timestamp`` is negative or not greater than
        the previous timestamp, or ``bitrate`` is outside [100000, 100000000].
    RuntimeError: Encoding fails. On first use the codec falls back to VP8 when hardware H.264 is unavailable, and
        a codec selected on first use stays selected even if that encode fails.
)doc")
        .def("statistics", &vv::VideoEncoder::statistics, nb::call_guard<nb::gil_scoped_release>(),
             nb::sig("def statistics(self) -> dict[str, typing.Any]"),
             R"doc(Describe the selected encoder and any hardware fallback reason.

Returns:
    Dictionary of the selected codec and encoder, with the keys below.

    - ``codec``: ``"h264"``, ``"vp8"``, or ``""`` before a codec is selected.
    - ``encoder``: ``"nvenc"`` (CPU input), ``"nvenc-cuda"`` (CUDA input), ``"vp8"``, or ``"pending"`` before a
      codec is selected.
    - ``encoder_fallback``: why hardware H.264 was unavailable, or ``""`` when it was not probed or succeeded.
    - ``gpu_staging``: whether the last prepared capture was staged from CUDA memory.
)doc");
    nb::class_<PythonWebRtcSession>(module, "WebRtcSession", R"doc(WebRTC sender that streams the newest capture.

Authentication and signaling transport belong to the application. The frame reader runs on a media worker and must
return promptly. Call ``close`` before unloading the reader's code.
)doc")
        .def(
            "__init__",
            [](PythonWebRtcSession* self, nb::callable read, nb::handle maxFps, nb::handle servers,
               const std::string& encoder)
            {
                const double rate = toFrameRate(maxFps, "WebRtcSession max_fps");
                auto ice = readIceServers(servers);
                auto callback = bridge::retain(read);
                auto reader = [callback]() -> std::optional<vm::ViewportFrame>
                {
                    return bridge::invokePython(
                        [&]() -> std::optional<vm::ViewportFrame>
                        {
                            auto frame = (*callback)();
                            return frame.is_none() ? std::nullopt :
                                                     std::optional<vm::ViewportFrame>(bridge::readFrame(frame));
                        });
                };
                nb::gil_scoped_release guard;
                new (self) PythonWebRtcSession(std::move(reader), rate, std::move(ice), encoder);
            },
            "read"_a, "max_fps"_a.none() = 60.0, "ice_servers"_a = nb::tuple(), "encoder"_a = "auto",
            nb::sig("def __init__(self, read: collections.abc.Callable[[], isaacsim.viewports.manager.ViewportFrame | "
                    "None], max_fps: float = 60.0, ice_servers: collections.abc.Sequence[collections.abc.Mapping[str, "
                    "str]] = (), encoder: str = 'auto') -> None"),
            R"doc(Create a session without network negotiation or encoder initialization.

Args:
    read: Callable that returns the newest frame, or None when none is available. When it raises during
        ``answer``, ``answer`` raises ``RuntimeError`` with its message; on the media worker, the session's
        ``state`` becomes ``"failed"`` and ``error`` holds the message.
    max_fps: Maximum frame rate, greater than 0 and at most 240.
    ice_servers: ICE servers, each a mapping with a ``url`` and optional ``username`` and ``credential``
        strings; the native API takes ``IceServer`` structures with the same fields.
    encoder: ``"auto"`` prefers NVENC H.264 and falls back to VP8; ``"cpu"`` requires VP8.

Raises:
    TypeError: ``read`` is not callable, ``max_fps`` is not a number (a bool is rejected too), or ``ice_servers``
        is not a sequence of mappings of strings.
    ValueError: ``max_fps`` is out of range, ``encoder`` is unknown, or an ``ice_servers`` entry has no ``url``,
        has a key other than ``url``, ``username`` and ``credential``, or has a ``url`` that libdatachannel
        rejects: empty, malformed (such as ``"stun:"``), or with a scheme other than ``stun``, ``stuns``, ``turn``
        and ``turns``.
)doc")
        .def(
            "answer",
            [](PythonWebRtcSession& session, const std::string& offer, nb::handle timeout)
            {
                const auto limit = toTimeout(timeout);
                nb::gil_scoped_release guard;
                return session.answer(offer, limit);
            },
            "offer"_a, nb::kw_only(), "timeout"_a.none() = 15.0,
            nb::sig("def answer(self, offer: str, *, timeout: float = 15.0) -> str"),
            R"doc(Answer an SDP offer and start streaming. Releases the GIL.

Reads the initial capture, selects an offered codec, and waits up to ``timeout`` for local ICE gathering. Bound the
frame reader's blocking time in the reader itself; ``timeout`` does not cover it. A session accepts one offer. Once
a call passes the size, timeout and single-offer checks, any later failure closes the session; an offer larger than
1 MiB, an invalid ``timeout``, or a call after an earlier offer or after ``close`` leaves the session unchanged.

Args:
    offer: SDP offer of at most 1 MiB with a receiving VP8 or H.264 Baseline (``packetization-mode=1``) video
        track.
    timeout: Seconds to wait for ICE gathering, greater than 0 and at most 86400, rounded up to milliseconds. An
        integer too large for a float is out of range.

Returns:
    SDP answer that sends one video track with the selected codec.

Raises:
    TypeError: ``timeout`` is not a number, such as an ``int``, ``float`` or ``numpy.float64``; a bool or
        ``numpy.bool_`` is rejected too.
    ValueError: The offer is larger than 1 MiB or malformed, ``timeout`` is NaN or out of range, the offer has no
        usable video track, the initial capture has invalid dimensions, or the selected codec rejects them.
    RuntimeError: An offer was already accepted or the session is closed, no encoder matches the offered codecs,
        ICE gathering times out or fails, no answer is produced, or the frame reader raised.
)doc")
        .def(
            "statistics", [](PythonWebRtcSession& session) { return session.statistics(); },
            nb::call_guard<nb::gil_scoped_release>(), nb::sig("def statistics(self) -> dict[str, typing.Any]"),
            R"doc(Return the connection state, media counters, and encoder diagnostics.

Returns:
    Dictionary of the ``VideoEncoder.statistics`` keys plus the keys below.

    - ``state``: ``"new"`` before ``answer``, then the peer connection state (``"connecting"``, ``"connected"``,
      ``"disconnected"``, ``"failed"`` or ``"closed"``). It is also ``"failed"`` after a media worker error, which
      later connection changes do not replace, and ``"closed"`` after ``close``.
    - ``bitrate``: Target bitrate in bits per second; 3000000 until the receiver's bandwidth estimate (REMB) sets
      it, clamped to [100000, 100000000]. The estimate is the value as libdatachannel 0.23.2 decodes it, mantissa
      times the exponent squared instead of mantissa times two to the exponent, which is wrong for exponents other
      than 2 and 4.
    - ``frames_submitted``, ``bytes_sent``, ``packets_sent``: Frames sent, RTP payload bytes, and RTP packets.
    - ``error``: The media worker's failure message, or ``""`` when the worker has not failed.
)doc")
        .def(
            "close", [](PythonWebRtcSession& session) { session.close(); }, nb::call_guard<nb::gil_scoped_release>(),
            "Stop media, close network resources, wait for the frame reader to return, and release it. Idempotent.\n\n"
            "The reader is released after the session's locks, so a reader whose finalizer calls ``close`` does not "
            "deadlock.");
}
