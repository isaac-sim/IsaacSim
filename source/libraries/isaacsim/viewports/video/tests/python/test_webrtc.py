# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Verify native codec selection, decoded pixels, and WebRTC interoperability over real sockets."""

import asyncio
import gc
import math
import subprocess
import sys
import textwrap
import threading
import weakref

import numpy as np
import pytest
from isaacsim.viewports.manager import ViewportFrame
from isaacsim.viewports.video import VideoEncoder, WebRtcSession

_FINGERPRINT = ":".join(["AB"] * 32)


def _offer(*media: str) -> str:
    """Build an SDP offer around one video section; local ICE gathering completes without a remote peer.

    Args:
        *media: Lines of the video media section.

    Returns:
        The SDP offer text.
    """
    lines = [
        "v=0",
        "o=- 1 1 IN IP4 127.0.0.1",
        "s=-",
        "t=0 0",
        "a=group:BUNDLE 0",
        "a=ice-ufrag:abcd",
        "a=ice-pwd:abcdefghijklmnopqrstuvwx",
        f"a=fingerprint:sha-256 {_FINGERPRINT}",
        "a=setup:actpass",
        *media,
    ]
    return "\r\n".join(lines) + "\r\n"


def _video(direction: str, *codecs: str) -> str:
    """Build an offer with one video section in the given direction and codec lines.

    Args:
        direction: SDP direction attribute such as ``recvonly``.
        *codecs: ``rtpmap`` and ``fmtp`` lines for payload type 96.

    Returns:
        The SDP offer text.
    """
    return _offer(
        "m=video 9 UDP/TLS/RTP/SAVPF 96", "c=IN IP4 0.0.0.0", "a=mid:0", f"a={direction}", "a=rtcp-mux", *codecs
    )


_VP8_OFFER = _video("recvonly", "a=rtpmap:96 VP8/90000")


@pytest.mark.parametrize("pooled", [False, True])
@pytest.mark.parametrize("implementation", ["auto", "cpu"])
def test_native_video_accepts_cuda_allocations(pooled: bool, implementation: str) -> None:
    """Decode CUDA inputs across resizes, preserving geometry and hardware encoding when available.

    Args:
        pooled: Whether the producer uses stream-ordered CUDA allocation.
        implementation: Automatic hardware selection or forced software fallback.
    """
    av = pytest.importorskip("av")
    warp = pytest.importorskip("warp")

    warp.init()
    if not warp.is_cuda_available():
        pytest.skip("CUDA device unavailable")
    encoder = VideoEncoder(60, implementation)
    decoder = av.CodecContext.create(encoder.select_codec(), "r")
    initial_encoder = None
    for index, (height, width) in enumerate(
        [(720, 1280), (719, 1279), (720, 1279), (719, 1280), (641, 961), (720, 1280)]
    ):
        image = np.zeros((height, width, 4), np.uint8)
        image[:, :, 3] = 255
        image[: height // 2, : width // 2, 0] = 255
        image[: height // 2, width // 2 :, 1] = 255
        image[height // 2 :, : width // 2, 2] = 255
        image[height // 2 :, width // 2 :, :3] = 255
        image[:, :, :3] = np.roll(image[:, :, :3], index % 3, axis=2)
        with warp.ScopedMempool("cuda:0", pooled):
            pixels = warp.array(image, dtype=warp.uint8, device="cuda:0")
        encoded = encoder.encode(ViewportFrame(pixels, index + 1, memory="cuda"), index * 1500, True)
        frames = decoder.decode(av.Packet(encoded))
        assert len(frames) == 1
        decoded = frames[0].to_ndarray(format="rgb24")
        assert decoded.shape == (height + height % 2, width + width % 2, 3)
        for row, column, color in [
            (1, 1, (255, 0, 0)),
            (1, 3, (0, 255, 0)),
            (3, 1, (0, 0, 255)),
            (3, 3, (255, 255, 255)),
        ]:
            np.testing.assert_allclose(
                decoded[row * height // 4, column * width // 4], np.roll(color, index % 3), atol=15, rtol=0
            )
        selected = encoder.statistics()["encoder"]
        if initial_encoder is None:
            initial_encoder = selected
        assert selected in ("nvenc-cuda", "nvenc", "vp8")
        if initial_encoder == "nvenc-cuda":
            assert selected == "nvenc-cuda"
        if implementation == "cpu":
            assert selected == "vp8"


@pytest.mark.parametrize("height,width", [(64, 96), (65, 97), (720, 1280)])
@pytest.mark.parametrize("implementation", ["auto", "cpu"])
def test_webrtc_receives_and_decodes_video(height: int, width: int, implementation: str) -> None:
    """Verify negotiated decoding with even and odd source dimensions.

    Args:
        height: Source image height.
        width: Source image width.
        implementation: Automatic hardware selection or forced VP8 software encoding.
    """
    aiortc = pytest.importorskip("aiortc")

    async def exercise() -> None:
        pixels = np.zeros((height, width, 4), dtype=np.uint8)
        pixels[:, :, (0, 3)] = 255
        producer = WebRtcSession(lambda: ViewportFrame(pixels, 1), max_fps=30, encoder=implementation)
        metadata_ready = asyncio.get_running_loop().create_future()
        consumer = aiortc.RTCPeerConnection(aiortc.RTCConfiguration(iceServers=[]))
        track_ready = asyncio.get_running_loop().create_future()

        @consumer.on("track")
        def on_track(track: object) -> None:
            track_ready.set_result(track)

        channel = consumer.createDataChannel("captures", ordered=False, maxRetransmits=0)

        @channel.on("message")
        def on_metadata(message: str) -> None:
            import json

            if not metadata_ready.done():
                metadata_ready.set_result(json.loads(message))

        try:
            consumer.addTransceiver("video", direction="recvonly")
            await consumer.setLocalDescription(await consumer.createOffer())
            answer = await asyncio.to_thread(producer.answer, consumer.localDescription.sdp)
            codec = producer.statistics()["codec"]
            assert codec.upper() in answer
            if implementation == "cpu":
                assert codec == "vp8"
            await consumer.setRemoteDescription(aiortc.RTCSessionDescription(sdp=answer, type="answer"))
            track = await asyncio.wait_for(track_ready, 10)
            received = await asyncio.wait_for(track.recv(), 10)
            decoded = received.to_ndarray(format="rgb24")
            assert decoded.shape == (height + height % 2, width + width % 2, 3)
            assert decoded[:, :, 0].mean() > 240
            assert decoded[:, :, 1:].mean() < 10
            metadata = await asyncio.wait_for(metadata_ready, 10)
            assert metadata["capture"]["sequence"] == "1"
            assert 0 <= metadata["rtp_timestamp"] < 2**32
            statistics = producer.statistics()
            assert statistics["encoder"] in ("vp8", "nvenc")
            assert statistics["frames_submitted"] >= 1
        finally:
            await consumer.close()
            await asyncio.to_thread(producer.close)
        assert producer.statistics()["state"] == "closed"

    asyncio.run(exercise())


def test_webrtc_skips_unchanged_capture_and_accepts_new_generation() -> None:
    """Bound idle transmission and publish replacement generations over real RTP."""
    aiortc = pytest.importorskip("aiortc")

    async def exercise() -> None:
        pixels = np.zeros((64, 96, 4), dtype=np.uint8)
        current = ViewportFrame(pixels, 1, source="camera")
        producer = WebRtcSession(lambda: current, encoder="cpu")
        consumer = aiortc.RTCPeerConnection(aiortc.RTCConfiguration(iceServers=[]))
        try:
            consumer.addTransceiver("video", direction="recvonly")
            await consumer.setLocalDescription(await consumer.createOffer())
            answer = await asyncio.to_thread(producer.answer, consumer.localDescription.sdp)
            await consumer.setRemoteDescription(aiortc.RTCSessionDescription(sdp=answer, type="answer"))

            async def wait_count(minimum: int) -> dict:
                async with asyncio.timeout(10):
                    while True:
                        stats = producer.statistics()
                        assert stats["state"] != "failed", stats
                        if stats["frames_submitted"] >= minimum:
                            return stats
                        await asyncio.sleep(0.01)

            await wait_count(1)
            await asyncio.sleep(0.2)
            assert producer.statistics()["frames_submitted"] == 1
            current = ViewportFrame(pixels, 1, source="camera", generation=1)
            await wait_count(2)
            current = ViewportFrame(pixels, 2, source="camera", generation=1)
            await wait_count(3)
            await asyncio.sleep(0.2)
            assert producer.statistics()["frames_submitted"] == 3
        finally:
            await consumer.close()
            await asyncio.to_thread(producer.close)

    asyncio.run(exercise())


@pytest.mark.parametrize("channels", [3, 4])
def test_webrtc_conversion_retains_pixels_across_resize(channels: int) -> None:
    """Convert strided input without retaining mutable producer storage.

    Args:
        channels: RGB or RGBA input channel count.
    """
    av = pytest.importorskip("av")

    producer = VideoEncoder(60, "cpu")
    decoder = av.CodecContext.create("vp8", "r")
    pixels = np.zeros((65, 97, channels), dtype=np.uint8)
    pixels[:, :, 0] = 255
    first = producer.encode(ViewportFrame(pixels[::-1], 1), 0, True)
    pixels[:] = 0
    second = producer.encode(ViewportFrame(pixels[:32, :48], 2), 1500, True)
    decoded = decoder.decode(av.Packet(first))
    assert len(decoded) == 1
    assert (decoded[0].width, decoded[0].height) == (98, 66)
    assert decoded[0].to_ndarray(format="rgb24")[:, :, 0].mean() > 240
    decoded = decoder.decode(av.Packet(second))
    assert len(decoded) == 1
    assert (decoded[0].width, decoded[0].height) == (48, 32)
    assert decoded[0].to_ndarray(format="rgb24").max() < 10


@pytest.mark.parametrize("implementation", ["auto", "cpu"])
def test_vp8_only_offer_fragments_and_decodes(implementation: str) -> None:
    """A peer offering only VP8 must work even on hosts with usable NVENC.

    Args:
        implementation: Automatic or CPU encoder selection.
    """
    aiortc = pytest.importorskip("aiortc")

    async def exercise() -> None:
        # Incompressible input forces the encoded frame to span many RTP packets.
        pixels = np.random.default_rng(17).integers(0, 256, (240, 320, 3), dtype=np.uint8)
        producer = WebRtcSession(lambda: ViewportFrame(pixels, 1), encoder=implementation)
        consumer = aiortc.RTCPeerConnection(aiortc.RTCConfiguration(iceServers=[]))
        ready = asyncio.get_running_loop().create_future()

        @consumer.on("track")
        def on_track(track: object) -> None:
            ready.set_result(track)

        try:
            transceiver = consumer.addTransceiver("video", direction="recvonly")
            transceiver.setCodecPreferences(
                [
                    codec
                    for codec in aiortc.RTCRtpReceiver.getCapabilities("video").codecs
                    if codec.mimeType == "video/VP8"
                ]
            )
            await consumer.setLocalDescription(await consumer.createOffer())
            answer = await asyncio.to_thread(producer.answer, consumer.localDescription.sdp)
            assert "VP8/90000" in answer and "H264/90000" not in answer
            await consumer.setRemoteDescription(aiortc.RTCSessionDescription(sdp=answer, type="answer"))
            track = await asyncio.wait_for(ready, 10)
            frame = await asyncio.wait_for(track.recv(), 10)
            assert (frame.width, frame.height) == (320, 240)
            stats = producer.statistics()
            assert stats["codec"] == "vp8"
            assert stats["packets_sent"] > stats["frames_submitted"]
        finally:
            await consumer.close()
            await asyncio.to_thread(producer.close)

    asyncio.run(exercise())


def test_cpu_rejects_h264_only_offer() -> None:
    """Reject an unsupported codec before producing an SDP answer."""
    aiortc = pytest.importorskip("aiortc")

    async def exercise() -> None:
        producer = WebRtcSession(lambda: None, encoder="cpu")
        consumer = aiortc.RTCPeerConnection(aiortc.RTCConfiguration(iceServers=[]))
        try:
            transceiver = consumer.addTransceiver("video", direction="recvonly")
            transceiver.setCodecPreferences(
                [
                    codec
                    for codec in aiortc.RTCRtpReceiver.getCapabilities("video").codecs
                    if codec.mimeType == "video/H264"
                ]
            )
            await consumer.setLocalDescription(await consumer.createOffer())
            with pytest.raises(RuntimeError, match="No available video encoder"):
                await asyncio.to_thread(producer.answer, consumer.localDescription.sdp)
            assert producer.statistics()["state"] == "closed"
        finally:
            await consumer.close()
            await asyncio.to_thread(producer.close)

    asyncio.run(exercise())


def test_vp8_keyframes_bitrate_and_timestamp_validation() -> None:
    """Forced keyframes decode independently, and invalid timestamps leave the encoder usable."""
    av = pytest.importorskip("av")

    encoder = VideoEncoder(30, "cpu")
    assert encoder.select_codec() == "vp8"
    with pytest.raises(RuntimeError, match="vp8 is not among the allowed codecs"):
        encoder.select_codec(allow_vp8=False)
    frame = ViewportFrame(np.full((64, 96, 3), 127, dtype=np.uint8), 1)
    first = encoder.encode(frame, 0, True)
    assert len(av.CodecContext.create("vp8", "r").decode(av.Packet(first))) == 1
    with pytest.raises(ValueError, match="previous timestamp 0"):
        encoder.encode(frame, 0)
    second = encoder.encode(frame, 3000, True, 500000)
    assert len(av.CodecContext.create("vp8", "r").decode(av.Packet(second))) == 1
    assert encoder.statistics()["codec"] == "vp8"


@pytest.mark.parametrize(
    "width,height,message",
    [(0, 720, "width .* got 0"), (1280, 0, "height .* got 0"), (16385, 720, "width .* got 16385")],
)
def test_codec_selection_rejects_invalid_dimensions(width: int, height: int, message: str) -> None:
    """Reject dimensions before hardware initialization or allocation.

    Args:
        width: Invalid or valid probe width.
        height: Invalid or valid probe height.
        message: Expected message fragment.
    """
    with pytest.raises(ValueError, match=rf"select_codec {message}$"):
        VideoEncoder().select_codec(width=width, height=height)


def test_codec_selection_probes_requested_cuda_device() -> None:
    """An unavailable capture GPU must trigger VP8 even when GPU 0 has NVENC."""
    encoder = VideoEncoder()
    assert encoder.select_codec(device=2**31 - 1) == "vp8"
    assert encoder.statistics()["encoder_fallback"]
    with pytest.raises(ValueError, match="got -1"):
        VideoEncoder().select_codec(device=-1)


def _rgba(height: int = 8, width: int = 8, frame_id: int = 1) -> ViewportFrame:
    """Return a black RGBA frame.

    Args:
        height: Image height.
        width: Image width.
        frame_id: Frame sequence.

    Returns:
        The frame.
    """
    return ViewportFrame(np.zeros((height, width, 4), np.uint8), frame_id)


@pytest.mark.parametrize(
    "arguments,message",
    [((0,), "got 0"), ((240.5,), "got 240.5"), ((math.nan,), "got nan"), ((60, "gpu"), 'got "gpu"')],
)
def test_encoder_rejects_invalid_construction(arguments: tuple, message: str) -> None:
    """Out-of-range frame rates and unknown encoders raise ValueError naming the value.

    Args:
        arguments: Positional constructor arguments.
        message: Expected message fragment.
    """
    with pytest.raises(ValueError, match=message):
        VideoEncoder(*arguments)


def test_encoder_validates_each_capture_without_losing_state() -> None:
    """Invalid captures, timestamps and bitrates raise ValueError and leave the encoder usable."""
    encoder = VideoEncoder(30, "cpu")
    for frame, timestamp, bitrate, message in [
        (_rgba(), -1, 3000000, r"\[0, 9223372036854775807\], got -1"),
        (_rgba(), 0, 99999, "got 99999"),
        (_rgba(), 0, 100000001, "got 100000001"),
        (ViewportFrame(np.zeros((8, 8, 4), np.float32), 1), 0, 3000000, r"got float32 \(8, 8, 4\)"),
        (ViewportFrame(np.zeros((8, 8, 2), np.uint8), 1), 0, 3000000, r"got uint8 \(8, 8, 2\)"),
        (ViewportFrame(np.zeros((8, 8), np.uint8), 1), 0, 3000000, r"got uint8 \(8, 8\)"),
    ]:
        with pytest.raises(ValueError, match=message):
            encoder.encode(frame, timestamp, bitrate=bitrate)
    assert encoder.statistics()["codec"] == ""
    assert encoder.encode(_rgba(), 10)
    with pytest.raises(ValueError, match="10 must be greater than the previous timestamp 10"):
        encoder.encode(_rgba(frame_id=2), 10)
    # VP8 is selected; a 16384-pixel width passes frame validation but exceeds VP8's encodable size.
    with pytest.raises(ValueError, match="16383 pixels, got 16384x2"):
        encoder.encode(ViewportFrame(np.zeros((2, 16384, 3), np.uint8), 3), 20)
    assert encoder.encode(_rgba(frame_id=4), 30)


def test_cpu_selection_rejects_vp8_beyond_its_limit() -> None:
    """Selecting VP8 for a 16384-pixel dimension fails before a codec is locked."""
    encoder = VideoEncoder(encoder="cpu")
    with pytest.raises(ValueError, match="got 16384x2"):
        encoder.select_codec(width=16384, height=2)
    with pytest.raises(RuntimeError, match="No available video encoder"):
        encoder.select_codec(allow_vp8=False)
    assert encoder.statistics() == {"codec": "", "encoder": "pending", "encoder_fallback": "", "gpu_staging": False}


@pytest.mark.parametrize("read", [None, 1, "reader"])
def test_session_requires_a_callable_reader(read: object) -> None:
    """A reader that is not callable raises TypeError before the session exists.

    Args:
        read: Value passed as the reader.
    """
    with pytest.raises(TypeError, match="incompatible function arguments"):
        WebRtcSession(read)


@pytest.mark.parametrize(
    "servers,error,message",
    [
        ("stun:stun.example.com", TypeError, "sequence of mappings, got str"),
        (5, TypeError, "sequence of mappings, got int"),
        (["stun:stun.example.com"], TypeError, r"ice_servers\[0\] must be a mapping, got str"),
        ([{"url": "stun:a.example.com"}, {"url": 1}], TypeError, r"ice_servers\[1\]\['url'\] must be a string"),
        ([{1: "stun:a.example.com"}], TypeError, r"ice_servers\[0\] keys must be strings, got int"),
        ([{"username": "user"}], ValueError, r"ice_servers\[0\] has no 'url'"),
        ([{"urls": "stun:a.example.com"}], ValueError, r"unknown key 'urls'"),
        ([{"url": ""}], ValueError, "Invalid ICE server URL"),
        ([{"url": "stun:"}], ValueError, "Invalid ICE server URL: stun:"),
        ([{"url": "not a url ::"}], ValueError, "Invalid ICE server URL: not a url ::"),
        ([{"url": "ftp://x"}], ValueError, "Unknown ICE server protocol: ftp"),
    ],
)
def test_session_validates_ice_servers(servers: object, error: type, message: str) -> None:
    """ICE server entries are mappings of url, username and credential strings.

    Args:
        servers: Value passed as ``ice_servers``.
        error: Expected exception type.
        message: Expected message fragment.
    """
    with pytest.raises(error, match=message):
        WebRtcSession(lambda: None, ice_servers=servers)


def test_session_statistics_before_answer_omit_credentials() -> None:
    """A new session reports every statistics key and never its ICE credentials."""
    session = WebRtcSession(
        lambda: None,
        ice_servers=[
            {"url": "stun:stun.example.com:3478"},
            {"url": "turn:turn.example.com:3478", "username": "user", "credential": "secret-credential"},
        ],
        encoder="cpu",
    )
    statistics = session.statistics()
    assert statistics == {
        "codec": "",
        "encoder": "pending",
        "encoder_fallback": "",
        "gpu_staging": False,
        "state": "new",
        "bitrate": 3000000,
        "frames_submitted": 0,
        "bytes_sent": 0,
        "packets_sent": 0,
        "error": "",
    }
    assert "secret-credential" not in repr(statistics)
    session.close()


@pytest.mark.parametrize(
    "offer,timeout,message",
    [
        ("v" * (1024 * 1024 + 1), 15.0, "1048577 bytes"),
        (_VP8_OFFER, 0.0, r"WebRtcSession.answer timeout must be in \(0, 86400\] seconds, got 0.0$"),
        (_VP8_OFFER, -1.0, "got -1.0$"),
        (_VP8_OFFER, math.inf, "got inf$"),
        (_VP8_OFFER, -math.inf, "got -inf$"),
        (_VP8_OFFER, 1e300, "got 1e[+]300$"),
        (_VP8_OFFER, math.nan, "got nan$"),
        (_VP8_OFFER, 86400.0005, "got 86400.0005$"),
    ],
    # Short IDs: pytest exports the test ID in PYTEST_CURRENT_TEST, which Windows limits to 32767 characters.
    ids=["oversized-offer", "zero", "negative", "inf", "negative-inf", "huge", "nan", "above-one-day"],
)
def test_answer_guards_leave_session_unchanged(offer: str, timeout: float, message: str) -> None:
    """An oversized offer or an invalid timeout raises ValueError before the reader runs or the session changes.

    Args:
        offer: SDP offer text.
        timeout: Negotiation timeout in seconds.
        message: Expected message fragment.
    """
    reads = []
    session = WebRtcSession(lambda: reads.append(1), encoder="cpu")
    with pytest.raises(ValueError, match=message):
        session.answer(offer, timeout=timeout)
    assert session.statistics()["state"] == "new"
    assert not reads
    session.close()


@pytest.mark.parametrize(
    "timeout,message", [(10**400, "got 1" + "0" * 400 + "$"), (-(10**400), "got -1" + "0" * 400 + "$")]
)
def test_answer_reports_an_integer_too_large_for_a_float_as_out_of_range(timeout: int, message: str) -> None:
    """An integer timeout beyond the float range raises ValueError naming the value, not TypeError.

    Args:
        timeout: Integer timeout in seconds.
        message: Expected message fragment.
    """
    session = WebRtcSession(lambda: None, encoder="cpu")
    with pytest.raises(ValueError, match=message):
        session.answer(_VP8_OFFER, timeout=timeout)
    assert session.statistics()["state"] == "new"
    session.close()


@pytest.mark.parametrize("timeout", [True, np.True_, "10", None])
def test_answer_rejects_a_timeout_that_is_not_a_number(timeout: object) -> None:
    """A bool, numpy.bool_, string or None timeout raises TypeError before the reader runs.

    Args:
        timeout: Value of the wrong type.
    """
    reads = []
    session = WebRtcSession(lambda: reads.append(1), encoder="cpu")
    with pytest.raises(TypeError, match="WebRtcSession.answer timeout must be a number of seconds"):
        session.answer(_VP8_OFFER, timeout=timeout)
    assert session.statistics()["state"] == "new"
    assert not reads
    session.close()


def test_session_accepts_one_offer_and_rejects_offers_after_close() -> None:
    """A second offer and an offer after close raise RuntimeError; close is idempotent."""
    session = WebRtcSession(lambda: _rgba(64, 96), encoder="cpu")
    # The longest timeout is accepted; gathering completes long before it.
    answer = session.answer(offer=_VP8_OFFER, timeout=86400)
    assert "VP8/90000" in answer and "a=sendonly" in answer
    assert session.statistics()["codec"] == "vp8"
    with pytest.raises(RuntimeError, match="already accepted an offer"):
        session.answer(_VP8_OFFER)
    assert session.statistics()["state"] != "closed"
    session.close()
    session.close()
    assert session.statistics()["state"] == "closed"
    with pytest.raises(RuntimeError, match="session is closed"):
        session.answer(_VP8_OFFER)


def test_answer_accepts_a_numpy_timeout() -> None:
    """A NumPy float timeout is a number of seconds."""
    session = WebRtcSession(lambda: _rgba(64, 96), encoder="cpu")
    assert "VP8/90000" in session.answer(_VP8_OFFER, timeout=np.float32(30))
    session.close()


_NUMBER_TYPE_ERRORS = [True, np.True_, "60", None]


@pytest.mark.parametrize("value", _NUMBER_TYPE_ERRORS)
@pytest.mark.parametrize("owner", ["VideoEncoder", "WebRtcSession"])
def test_max_fps_rejects_values_that_are_not_numbers(owner: str, value: object) -> None:
    """A bool, numpy.bool_, string or None frame rate raises TypeError naming the parameter.

    Args:
        owner: Class that takes ``max_fps``.
        value: Value of the wrong type.
    """
    with pytest.raises(TypeError, match=f"{owner} max_fps must be a number, got"):
        if owner == "VideoEncoder":
            VideoEncoder(max_fps=value, encoder="cpu")
        else:
            WebRtcSession(lambda: None, max_fps=value, encoder="cpu")


@pytest.mark.parametrize(
    "value,message",
    [(0, "got 0$"), (np.float32(240.5), "got 240.5$"), (10**400, f"got {10**400}$"), (-(10**400), "got -1000")],
)
@pytest.mark.parametrize("owner", ["VideoEncoder", "WebRtcSession"])
def test_max_fps_rejects_numbers_out_of_range(owner: str, value: object, message: str) -> None:
    """A frame rate outside (0, 240], including an integer too large for a float, raises ValueError naming it.

    Args:
        owner: Class that takes ``max_fps``.
        value: Out-of-range frame rate.
        message: Expected message fragment.
    """
    with pytest.raises(ValueError, match=rf"{owner} max_fps must be in \(0, 240\], {message}"):
        if owner == "VideoEncoder":
            VideoEncoder(max_fps=value, encoder="cpu")
        else:
            WebRtcSession(lambda: None, max_fps=value, encoder="cpu")


@pytest.mark.parametrize("value", [30, 30.0, np.int64(30), np.float32(30)])
def test_max_fps_accepts_python_and_numpy_numbers(value: object) -> None:
    """Python and NumPy integers and floats are frame rates.

    Args:
        value: Frame rate.
    """
    assert VideoEncoder(max_fps=value, encoder="cpu").select_codec() == "vp8"
    WebRtcSession(lambda: None, max_fps=value, encoder="cpu").close()


@pytest.mark.parametrize("value", [*_NUMBER_TYPE_ERRORS, 64.0, np.float64(64)])
@pytest.mark.parametrize("parameter", ["width", "height", "device"])
def test_codec_selection_rejects_values_that_are_not_integers(parameter: str, value: object) -> None:
    """A bool, numpy.bool_, string, None or float dimension or device raises TypeError naming the parameter.

    Args:
        parameter: ``select_codec`` parameter.
        value: Value of the wrong type.
    """
    encoder = VideoEncoder(encoder="cpu")
    with pytest.raises(TypeError, match=f"VideoEncoder.select_codec {parameter} must be an integer, got"):
        encoder.select_codec(**{parameter: value})
    assert encoder.statistics()["codec"] == ""


@pytest.mark.parametrize(
    "parameter,value,message",
    [
        ("width", 2**40, r"\[1, 16384\], got 1099511627776"),
        ("height", 2**64, rf"\[1, 16384\], got {2**64}"),
        ("width", np.uint64(2**63), rf"\[1, 16384\], got {2**63}"),
        ("device", 2**31, r"\[0, 2147483647\], got 2147483648"),
        ("device", -(2**40), r"\[0, 2147483647\], got -1099511627776"),
    ],
)
def test_codec_selection_rejects_integers_the_native_type_cannot_hold(parameter: str, value: int, message: str) -> None:
    """An integer beyond the native parameter type raises ValueError naming it, as an in-type out-of-range value does.

    Args:
        parameter: ``select_codec`` parameter.
        value: Out-of-range integer.
        message: Expected message fragment.
    """
    with pytest.raises(ValueError, match=f"VideoEncoder.select_codec {parameter} must be in {message}"):
        VideoEncoder(encoder="cpu").select_codec(**{parameter: value})


def test_codec_selection_accepts_numpy_integers() -> None:
    """NumPy integers are dimensions and device ordinals."""
    encoder = VideoEncoder(encoder="cpu")
    assert encoder.select_codec(width=np.int64(64), height=np.uint16(48), device=np.int8(0)) == "vp8"


@pytest.mark.parametrize("value", [*_NUMBER_TYPE_ERRORS, 1.0])
@pytest.mark.parametrize("parameter", ["timestamp", "bitrate"])
def test_encode_rejects_values_that_are_not_integers(parameter: str, value: object) -> None:
    """A bool, numpy.bool_, string, None or float timestamp or bitrate raises TypeError naming the parameter.

    Args:
        parameter: ``encode`` parameter.
        value: Value of the wrong type.
    """
    arguments = {"timestamp": 0, "bitrate": 3000000, parameter: value}
    with pytest.raises(TypeError, match=f"VideoEncoder.encode {parameter} must be an integer, got"):
        VideoEncoder(encoder="cpu").encode(_rgba(), **arguments)


@pytest.mark.parametrize(
    "parameter,value,message",
    [
        ("timestamp", 2**63, rf"\[0, 9223372036854775807\], got {2**63}"),
        ("timestamp", -1, r"\[0, 9223372036854775807\], got -1"),
        ("bitrate", 2**32, rf"\[100000, 100000000\], got {2**32}"),
        ("bitrate", -1, r"\[100000, 100000000\], got -1"),
    ],
)
def test_encode_rejects_integers_out_of_range(parameter: str, value: int, message: str) -> None:
    """A timestamp or bitrate outside its range, including one the native type cannot hold, raises ValueError.

    Args:
        parameter: ``encode`` parameter.
        value: Out-of-range integer.
        message: Expected message fragment.
    """
    arguments = {"timestamp": 0, "bitrate": 3000000, parameter: value}
    with pytest.raises(ValueError, match=f"VideoEncoder.encode {parameter} must be in {message}"):
        VideoEncoder(encoder="cpu").encode(_rgba(), **arguments)


def test_encode_accepts_numpy_integers() -> None:
    """NumPy integers are timestamps and bitrates."""
    assert VideoEncoder(encoder="cpu").encode(_rgba(), np.int64(0), bitrate=np.uint32(500000))


def test_close_from_the_reader_finalizer_does_not_deadlock() -> None:
    """A reader whose finalizer closes its own session is released after close gives up its locks.

    The scenario runs in a subprocess so that a deadlock fails the test after a timeout instead of hanging it.
    """
    script = textwrap.dedent("""
        from isaacsim.viewports.video import WebRtcSession

        holder = []

        class Reader:
            def __call__(self):
                return None

            def __del__(self):
                holder[0].close()
                print("inner close returned", flush=True)

        holder.append(WebRtcSession(Reader(), encoder="cpu"))
        holder[0].close()
        print("outer close returned", flush=True)
        """)
    try:
        result = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True, timeout=60)
    except subprocess.TimeoutExpired as error:
        pytest.fail(f"close() from the reader finalizer deadlocked; output: {error.stdout!r}")
    assert result.returncode == 0, result.stderr
    assert result.stdout.splitlines() == ["inner close returned", "outer close returned"]


def test_close_from_the_initial_capture_finalizer_does_not_deadlock() -> None:
    """Pixels of the initial capture whose finalizer closes their session are released after close gives up its locks.

    Without a remote peer the track never opens, so the answered session still holds its initial capture at close.
    The scenario runs in a subprocess so that a deadlock fails the test after a timeout instead of hanging it.
    """
    script = textwrap.dedent(f"""
        import numpy as np
        from isaacsim.viewports.manager import ViewportFrame
        from isaacsim.viewports.video import WebRtcSession

        holder = []

        class Pixels(np.ndarray):
            def __del__(self):
                if holder:
                    holder[0].close()
                    print("inner close returned", flush=True)

        def read():
            return ViewportFrame(np.zeros((16, 16, 4), np.uint8).view(Pixels), 1)

        holder.append(WebRtcSession(read, encoder="cpu"))
        holder[0].answer({_VP8_OFFER!r})
        holder[0].close()
        print("outer close returned", flush=True)
        """)
    try:
        result = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True, timeout=60)
    except subprocess.TimeoutExpired as error:
        pytest.fail(f"close() from the initial capture finalizer deadlocked; output: {error.stdout!r}")
    assert result.returncode == 0, result.stderr
    assert result.stdout.splitlines()[-1] == "outer close returned"
    assert "inner close returned" in result.stdout.splitlines()


def test_close_releases_a_reader_that_refers_to_its_session() -> None:
    """A reader that keeps its session alive is released by close, so garbage collection frees both."""

    def make() -> weakref.ref:
        holder = {}

        def read() -> None:
            return holder and None

        holder["session"] = WebRtcSession(read, encoder="cpu")
        holder["session"].answer(_VP8_OFFER)
        holder["session"].close()
        return weakref.ref(read)

    reader = make()
    gc.collect()
    assert reader() is None


@pytest.mark.parametrize(
    "offer",
    [
        _video("sendonly", "a=rtpmap:96 VP8/90000"),
        _video("recvonly", "a=rtpmap:96 VP8/48000"),
        _video("recvonly", "a=rtpmap:96 H264/90000", "a=fmtp:96 profile-level-id=42e01f;packetization-mode=0"),
        _video("recvonly", "a=rtpmap:96 H264/90000", "a=fmtp:96 baseline;packetization-mode=1"),
    ],
    ids=["sendonly", "other-clock", "h264-mode-0", "h264-no-profile"],
)
def test_answer_rejects_offers_without_a_usable_track(offer: str) -> None:
    """Offers without a receiving VP8 or Baseline H.264 track raise ValueError and close the session.

    Args:
        offer: SDP offer text.
    """
    reads = []
    session = WebRtcSession(lambda: reads.append(1), encoder="auto")
    with pytest.raises(ValueError, match="no receiving VP8 or H.264"):
        session.answer(offer)
    assert not reads
    assert session.statistics()["state"] == "closed"


def test_answer_reports_reader_failures_and_closes() -> None:
    """A reader that raises during answer surfaces as RuntimeError with its message, and the session closes."""

    def read() -> ViewportFrame:
        raise LookupError("viewport is gone")

    session = WebRtcSession(read, encoder="cpu")
    with pytest.raises(RuntimeError, match="viewport is gone"):
        session.answer(_VP8_OFFER)
    assert session.statistics()["state"] == "closed"


def test_answer_rejects_an_initial_capture_with_invalid_dimensions() -> None:
    """The initial capture must be an image of at most 16384 pixels on a side."""
    session = WebRtcSession(lambda: ViewportFrame(np.zeros((4, 4), np.uint8), 1), encoder="cpu")
    with pytest.raises(ValueError, match=r"got \(4, 4\)"):
        session.answer(_VP8_OFFER)
    assert session.statistics()["state"] == "closed"


def test_answer_probes_the_device_of_a_cuda_capture() -> None:
    """A CUDA initial capture selects a codec for its device, and the answer names that codec."""
    warp = pytest.importorskip("warp")
    warp.init()
    if not warp.is_cuda_available():
        pytest.skip("CUDA device unavailable")
    pixels = warp.zeros((48, 64, 4), dtype=warp.uint8, device="cuda:0")
    reads = threading.Semaphore(0)

    def read() -> ViewportFrame:
        reads.release()
        return ViewportFrame(pixels, 1, memory="cuda")

    offer = _video(
        "recvonly",
        "a=rtpmap:96 VP8/90000",
        "a=rtpmap:97 H264/90000",
        "a=fmtp:97 profile-level-id=42e01f;packetization-mode=1",
    ).replace("SAVPF 96", "SAVPF 96 97")
    session = WebRtcSession(read)
    try:
        answer = session.answer(offer)
        assert reads.acquire(timeout=0)
        statistics = session.statistics()
        assert statistics["codec"] in ("h264", "vp8")
        assert f"{statistics['codec'].upper()}/90000" in answer
        if statistics["codec"] == "vp8":
            assert statistics["encoder_fallback"]
    finally:
        session.close()
