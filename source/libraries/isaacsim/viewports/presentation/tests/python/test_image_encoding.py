# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Frame encoding: the stdlib PNG encoder, the JPEG-to-PNG fallback, and the optional nvJPEG encoder."""

from __future__ import annotations

import ctypes
import io
import os
import re
import struct
import sys
import threading
import zlib
from collections.abc import Callable, Iterable, Iterator
from pathlib import Path

import numpy as np
import pytest
from isaacsim.viewports.presentation import FrameEncoder, NvJpegEncoder, encode_png, load_nvjpeg_encoder


def decode_png(data: bytes) -> np.ndarray:
    """Decode an unfiltered 8-bit RGBA PNG, as the encoder writes them.

    Args:
        data: PNG bytes emitted by the unfiltered encoder.

    Returns:
        Decoded RGBA8 pixels.
    """
    assert data[:8] == b"\x89PNG\r\n\x1a\n"
    offset, chunks = 8, {}
    while offset < len(data):
        (length,) = struct.unpack(">I", data[offset : offset + 4])
        tag = data[offset + 4 : offset + 8]
        body = data[offset + 8 : offset + 8 + length]
        assert struct.unpack(">I", data[offset + 8 + length : offset + 12 + length])[0] == zlib.crc32(tag + body)
        chunks[tag] = chunks.get(tag, b"") + body
        offset += 12 + length
    width, height, depth, color, _, _, _ = struct.unpack(">IIBBBBB", chunks[b"IHDR"])
    assert (depth, color) == (8, 6) and b"IEND" in chunks
    rows = np.frombuffer(zlib.decompress(chunks[b"IDAT"]), dtype=np.uint8).reshape(height, width * 4 + 1)
    assert not rows[:, 0].any()
    return rows[:, 1:].reshape(height, width, 4)


def test_png_round_trips_pixels() -> None:
    """Verify png round trips pixels."""
    pixels = np.random.default_rng(1).integers(0, 256, size=(7, 5, 4), dtype=np.uint8)
    assert np.array_equal(decode_png(encode_png(pixels)), pixels)


@pytest.mark.parametrize(
    "pixels, described",
    [
        (np.zeros((4, 4, 3), np.uint8), "(4, 4, 3) uint8"),
        (np.zeros((4, 4, 4), np.float32), "(4, 4, 4) float32"),
        (np.zeros(4), "(4) float64"),
    ],
)
def test_png_refuses_anything_but_rgba8(pixels: np.ndarray, described: str) -> None:
    """Reject other layouts with a message that describes the rejected array.

    Args:
        pixels: Invalid image shape or dtype to reject.
        described: Expected description of the array in the message.
    """
    with pytest.raises(ValueError, match="got shape " + re.escape(described)):
        encode_png(pixels)


def test_native_codecs_follow_the_requested_codec() -> None:
    """Encode with the requested native codec and reject unknown codecs and quality by value."""
    pixels = np.arange(64, dtype=np.uint8).reshape(4, 4, 4)
    png = FrameEncoder("png")
    payload, codec = png.encode(pixels)
    assert codec == "png" and png.encoding == "png" and np.array_equal(decode_png(payload), pixels)
    jpeg = FrameEncoder("jpeg", quality=50)
    assert jpeg.encoding == "jpeg" and jpeg.encode(pixels)[0][:2] == b"\xff\xd8"
    assert FrameEncoder().encoding == "jpeg"
    with pytest.raises(ValueError, match="got made-up"):
        FrameEncoder("made-up")
    for quality in (0, 101):
        with pytest.raises(ValueError, match=f"got {quality}"):
            FrameEncoder(quality=quality)
    with pytest.raises(TypeError):
        FrameEncoder("jpeg", quality="high")


def test_without_a_jpeg_encoder_frames_are_png() -> None:
    """Verify without a jpeg encoder frames are png."""
    encoder = FrameEncoder.from_provider(None, "no nvjpeg here")
    assert encoder.encoding == "png" and encoder.jpeg_error == "no nvjpeg here"
    payload, encoding = encoder.encode(np.zeros((2, 2, 4), np.uint8))
    assert encoding == "png" and payload.startswith(b"\x89PNG")


def test_a_failing_jpeg_encoder_falls_back_to_png_for_good() -> None:
    """Verify a failing jpeg encoder falls back to png for good."""
    calls: list[int] = []

    def broken(pixels: np.ndarray) -> bytes:
        calls.append(1)
        raise RuntimeError("nvjpeg encode image failed")

    encoder = FrameEncoder.from_provider(broken)
    assert encoder.encoding == "jpeg"
    assert encoder.encode(np.zeros((2, 2, 4), np.uint8))[1] == "png"
    assert encoder.encode(np.zeros((2, 2, 4), np.uint8))[1] == "png"
    assert calls == [1] and encoder.encoding == "png" and "nvjpeg" in encoder.jpeg_error


def test_a_strict_provider_failure_raises_and_keeps_jpeg() -> None:
    """An explicit provider never silently degrades: each failure raises, and JPEG stays selected."""
    calls: list[int] = []

    def broken(pixels: np.ndarray) -> bytes:
        calls.append(1)
        raise ValueError("provider rejected the frame")

    encoder = FrameEncoder.from_provider(broken, strict=True)
    for _ in range(2):
        with pytest.raises(RuntimeError, match="provider rejected the frame"):
            encoder.encode(np.zeros((2, 2, 4), np.uint8))
    assert calls == [1, 1] and encoder.encoding == "jpeg" and encoder.jpeg_error is None


def test_a_working_jpeg_encoder_is_used() -> None:
    """Verify a working jpeg encoder is used."""
    received: list[np.ndarray] = []

    def provider(pixels: np.ndarray) -> bytes:
        received.append(pixels)
        return b"\xff\xd8jpeg"

    encoder = FrameEncoder.from_provider(provider)
    assert encoder.encode(np.full((2, 3, 4), 9, np.uint8)) == (b"\xff\xd8jpeg", "jpeg")
    assert received[0].shape == (2, 3, 4) and not received[0].flags.writeable and np.all(received[0] == 9)


def test_provider_callbacks_must_be_callable() -> None:
    """Reject providers and cleanup callbacks that are neither callable nor None."""
    with pytest.raises(TypeError):
        FrameEncoder.from_provider(b"jpeg")
    with pytest.raises(TypeError):
        FrameEncoder.from_provider(None, close="close")


def test_close_reports_a_failing_cleanup_once() -> None:
    """The first close runs the cleanup and raises its error; later closes do nothing."""
    calls: list[int] = []

    def cleanup() -> None:
        calls.append(1)
        raise OSError("device lost")

    encoder = FrameEncoder.from_provider(lambda pixels: b"jpeg", close=cleanup)
    with pytest.raises(RuntimeError, match="device lost"):
        encoder.close()
    encoder.close()
    assert calls == [1] and encoder.encoding == "png"


def test_a_missing_library_is_reported_not_raised(tmp_path: Path) -> None:
    """Report an unloadable library as the reason instead of raising.

    Args:
        tmp_path: Temporary directory for missing-library candidates.
    """
    missing = str(tmp_path / "libnvjpeg-missing.so")
    encoder, reason = load_nvjpeg_encoder(nvjpeg=[missing], cudart=[missing])
    assert encoder is None and "nvJPEG library is not loadable" in reason and missing in reason


def test_the_default_search_tries_the_override_first(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """Search ``ISAACSIM_NVJPEG_LIBRARY`` and the toolkit candidates when no library is given.

    Args:
        monkeypatch: Fixture for isolated environment overrides.
        tmp_path: Temporary directory for the missing override.
    """
    override = str(tmp_path / "libnvjpeg-override.so")
    monkeypatch.setenv("ISAACSIM_NVJPEG_LIBRARY", override)
    encoder, reason = load_nvjpeg_encoder()
    if encoder is not None:
        encoder.close()
        pytest.skip("nvJPEG loaded from a later candidate, so the override's failure is not reported")
    assert override in reason


@pytest.mark.skipif(sys.platform != "linux", reason="Uses the C library as a library without nvJPEG functions")
def test_a_library_without_nvjpeg_functions_is_reported() -> None:
    """Report a loadable library that lacks the encoder functions."""
    encoder, reason = load_nvjpeg_encoder(nvjpeg=["libc.so.6"], cudart=["libc.so.6"])
    assert encoder is None and "nvjpegCreateSimple" in reason


def test_nvjpeg_validates_quality_and_device_before_loading() -> None:
    """Raise for out-of-range arguments instead of reporting them as an unavailable library."""
    with pytest.raises(ValueError, match="got 0"):
        load_nvjpeg_encoder(quality=0, nvjpeg=["missing"], cudart=["missing"])
    with pytest.raises(ValueError, match="got -1"):
        NvJpegEncoder(["missing"], ["missing"], device=-1)
    with pytest.raises(TypeError):
        NvJpegEncoder(["missing"], ["missing"], quality="high")
    with pytest.raises(RuntimeError, match="not loadable"):
        NvJpegEncoder(["missing"], ["missing"], quality=100)


@pytest.mark.parametrize("value", ["50", True, 50.0, None])
def test_integer_arguments_reject_other_types(value: object) -> None:
    """Reject strings, bools, floats and None with the argument's own message, not a generic overload error.

    Args:
        value: Argument of the wrong type.
    """
    with pytest.raises(TypeError, match="FrameEncoder quality must be an integer"):
        FrameEncoder("jpeg", quality=value)
    with pytest.raises(TypeError, match="NvJpegEncoder quality must be an integer"):
        NvJpegEncoder(["missing"], ["missing"], quality=value)
    with pytest.raises(TypeError, match="NvJpegEncoder device must be an integer"):
        load_nvjpeg_encoder(device=value, nvjpeg=["missing"], cudart=["missing"])


def test_integer_arguments_accept_numpy_integers() -> None:
    """Accept NumPy integers for quality and device."""
    assert FrameEncoder("jpeg", quality=np.int64(50)).encoding == "jpeg"
    # The library check follows the argument checks, so reaching it shows that the arguments were accepted.
    with pytest.raises(RuntimeError, match="not loadable"):
        NvJpegEncoder(["missing"], ["missing"], quality=np.int64(50), device=np.uint8(0))


@pytest.mark.parametrize("value", [0, 101, 2**31, -(2**63)])
def test_quality_outside_its_range_has_one_message(value: int) -> None:
    """A quality outside 1 to 100 names the range and the value, whether or not a native ``int`` can hold it.

    Args:
        value: Out-of-range quality.
    """
    with pytest.raises(ValueError, match=rf"^FrameEncoder quality must be in \[1, 100\], got {value}$"):
        FrameEncoder("jpeg", quality=value)
    with pytest.raises(ValueError, match=rf"^NvJpegEncoder quality must be in \[1, 100\], got {value}$"):
        NvJpegEncoder(["missing"], ["missing"], quality=value)


@pytest.mark.parametrize("value", [-1, 2**31])
def test_device_outside_its_range_has_one_message(value: int) -> None:
    """A device outside 0 to 2147483647 names the range and the value, whether or not a native ``int`` can hold it.

    Args:
        value: Out-of-range device ordinal.
    """
    with pytest.raises(ValueError, match=rf"^NvJpegEncoder device must be in \[0, 2147483647\], got {value}$"):
        load_nvjpeg_encoder(device=value, nvjpeg=["missing"], cudart=["missing"])


@pytest.mark.parametrize("make", [lambda names: (name for name in names), iter], ids=["generator", "iterator"])
def test_nvjpeg_library_candidates_accept_any_iterable_of_strings(make: Callable[[list[str]], Iterable[str]]) -> None:
    """One-shot iterables of candidates are tried like lists; nvJPEG loads first, so its candidate is reported.

    Args:
        make: Builds a one-shot iterable from a list of names.
    """
    encoder, reason = load_nvjpeg_encoder(nvjpeg=make(["missing-nvjpeg"]), cudart=make(["missing-cudart"]))
    assert encoder is None and "missing-nvjpeg" in reason
    with pytest.raises(RuntimeError, match="missing-nvjpeg"):
        NvJpegEncoder(make(["missing-nvjpeg"]), make(["missing-cudart"]))


@pytest.mark.parametrize(
    "value,message",
    [
        ("missing", " must be an iterable of str, got str"),
        (b"missing", " must be an iterable of str, got bytes"),
        (5, " must be an iterable of str, got int"),
        (["missing", 5], r"\[1\] must be a str, got int"),
        ((b"missing",), r"\[0\] must be a str, got bytes"),
        (["missing", "lib\udcffnvjpeg.so"], r"\[1\] must be a str that UTF-8 can encode, got 'lib\\udcffnvjpeg.so'"),
    ],
)
@pytest.mark.parametrize("parameter", ["nvjpeg", "cudart"])
def test_nvjpeg_library_candidates_reject_other_types(parameter: str, value: object, message: str) -> None:
    """A single string, a non-iterable, or an item that is not a string raises TypeError naming the argument.

    Args:
        parameter: Candidate list that gets the wrong value.
        value: Value of the wrong type.
        message: Expected message after the argument name.
    """
    arguments = {"nvjpeg": ["missing"], "cudart": ["missing"], parameter: value}
    with pytest.raises(TypeError, match=f"^{parameter}{message}"):
        load_nvjpeg_encoder(**arguments)
    with pytest.raises(TypeError, match=f"^{parameter}{message}"):
        NvJpegEncoder(**arguments)


class _CandidateError(Exception):
    """Raised by a library candidate iterable."""


class _BrokenIterable:
    """Iterable whose ``__iter__`` raises."""

    def __init__(self, error: Exception) -> None:
        self.error = error

    def __iter__(self) -> Iterator[str]:
        raise self.error


def _broken_generator(error: Exception) -> Iterator[str]:
    yield "missing"
    raise error


@pytest.mark.parametrize("error", [_CandidateError, TypeError])
@pytest.mark.parametrize("make", [_BrokenIterable, _broken_generator], ids=["iter", "next"])
@pytest.mark.parametrize("parameter", ["nvjpeg", "cudart"])
def test_nvjpeg_library_candidate_errors_propagate(
    parameter: str, make: Callable[[Exception], Iterable[str]], error: type[Exception]
) -> None:
    """An exception that a candidate iterable raises, from ``__iter__`` or ``__next__``, propagates unchanged.

    A ``TypeError`` too: only an object that is not iterable at all gets the argument's own message.

    Args:
        parameter: Candidate list that raises.
        make: Builds an iterable that raises the error when iterated or advanced.
        error: Exception type the iterable raises.
    """
    arguments = {"nvjpeg": ["missing"], "cudart": ["missing"], parameter: make(error("candidate failure"))}
    with pytest.raises(error, match="^candidate failure$"):
        NvJpegEncoder(**arguments)


def test_nvjpeg_library_candidates_reject_none() -> None:
    """None reaches the candidate check and gets the argument's own message."""
    for parameter in ("nvjpeg", "cudart"):
        with pytest.raises(TypeError, match=f"^{parameter} must be an iterable of str, got NoneType$"):
            NvJpegEncoder(**{"nvjpeg": ["missing"], "cudart": ["missing"], parameter: None})


def test_frame_encoder_cannot_be_subclassed() -> None:
    """FrameEncoder is final, so from_provider never returns a base encoder in place of a subclass."""
    with pytest.raises(TypeError):
        type("CustomEncoder", (FrameEncoder,), {})


def test_nvjpeg_with_a_stand_in_library_uses_the_quality_and_device() -> None:
    """Pass the quality to nvJPEG and report a device that does not exist instead of raising.

    The stand-in library replaces nvJPEG and the CUDA runtime, and records the quality the encoder sets. The device is
    selected through the real CUDA runtime. Importing ``isaacsim.common.exceptions`` registers its exception types, so
    a CUDA error that escaped as one of them would not be a ``RuntimeError``.
    """
    import isaacsim.common.exceptions  # noqa: F401

    fake = os.environ.get("ISAACSIM_TEST_FAKE_NVJPEG_LIBRARY")
    if not fake:
        pytest.skip("The build tree's stand-in nvJPEG library is not configured")
    with pytest.raises(RuntimeError):
        NvJpegEncoder([fake], [fake], device=4096)
    encoder, reason = load_nvjpeg_encoder(nvjpeg=[fake], cudart=[fake], device=4096)
    assert encoder is None and reason

    encoder, reason = load_nvjpeg_encoder(quality=37, nvjpeg=[fake], cudart=[fake], device=0)
    if encoder is None:
        pytest.skip(f"CUDA device 0 is unavailable: {reason}")
    try:
        assert ctypes.CDLL(fake).fakeNvJpegQuality() == 37
        assert encoder.encode(np.zeros((2, 2, 3), np.uint8)) == b""
    finally:
        encoder.close()


def test_nvjpeg_encodes_a_decodable_jpeg_when_available() -> None:
    """Verify nvjpeg encodes a decodable jpeg when available."""
    encoder, reason = load_nvjpeg_encoder(quality=75)
    if encoder is None:
        pytest.skip(f"nvJPEG is unavailable: {reason}")
    try:
        pixels = np.zeros((48, 64, 4), np.uint8)
        pixels[..., 0] = 200
        data = encoder.encode(pixels)
        assert data[:2] == b"\xff\xd8" and data[-2:] == b"\xff\xd9"
        # The frame header (SOF0) carries the size.
        start = data.index(b"\xff\xc0")
        height, width = struct.unpack(">HH", data[start + 5 : start + 9])
        assert (width, height) == (64, 48)
        with pytest.raises(ValueError):
            encoder.encode(np.zeros((4, 4), np.uint8))
        frames = FrameEncoder.from_provider(encoder.encode, close=encoder.close)
        assert frames.encode(pixels)[1] == "jpeg"
        frames.close()
        with pytest.raises(RuntimeError, match="closed"):
            encoder.encode(pixels)
    finally:
        encoder.close()
        encoder.close()


def test_cpu_jpeg_decodes_and_does_not_modify_input() -> None:
    """Verify cpu jpeg decodes and does not modify input."""
    image = pytest.importorskip("PIL.Image")
    pixels = np.zeros((16, 32, 4), dtype=np.uint8)
    pixels[:, :, 0] = 220
    saved = pixels.copy()
    encoder = FrameEncoder("jpeg")
    payload, encoding = encoder.encode(pixels)
    decoded = np.asarray(image.open(io.BytesIO(payload)))
    assert encoding == "jpeg" and decoded.shape == (16, 32, 3)
    assert decoded[:, :, 0].mean() > 215
    np.testing.assert_array_equal(pixels, saved)


def test_close_waits_for_encoding_before_freeing_resources() -> None:
    """Verify close waits for encoding before freeing resources."""
    entered, finish, released = threading.Event(), threading.Event(), threading.Event()

    def encode(pixels: np.ndarray) -> bytes:
        entered.set()
        assert finish.wait(5)
        assert not released.is_set()
        return b"jpeg"

    encoder = FrameEncoder.from_provider(encode, close=released.set)
    results: list[tuple[bytes, str]] = []
    worker = threading.Thread(target=lambda: results.append(encoder.encode(np.zeros((2, 2, 4), dtype=np.uint8))))
    worker.start()
    assert entered.wait(5)
    closer = threading.Thread(target=encoder.close)
    closer.start()
    assert not released.wait(0.05)
    finish.set()
    worker.join(5)
    closer.join(5)
    assert results == [(b"jpeg", "jpeg")]
    assert released.is_set()
    assert encoder.encoding == "png"


@pytest.mark.parametrize("codec", ["jpeg", "png"])
def test_closed_encoder_rejects_frames(codec: str) -> None:
    """Reject use after close without silently changing the requested codec.

    Args:
        codec: Explicit image encoding to close.
    """
    encoder = (
        FrameEncoder.from_provider(lambda pixels: b"jpeg", strict=True) if codec == "jpeg" else FrameEncoder("png")
    )
    encoder.close()
    encoder.close()
    with pytest.raises(RuntimeError, match="closed"):
        encoder.encode(np.zeros((2, 2, 4), np.uint8))
