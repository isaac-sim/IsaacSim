# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check the native output extensions' C ABI and argument validation without a renderer.

The rendering manager presents the provider's frames through the renderer's ovrtx.raster.dma_buf_output.v2 table on
Linux, and through its ovrtx.raster.provider identity elsewhere. OpenGL's TestProvider.cpp covers a real renderer's
exports.
"""

import contextlib
import ctypes
import os
import sys

import isaacsim.rendering.lite.vk as vk
import pytest


class _Result(ctypes.Structure):
    """Synchronous OVRTX result containing one API status."""

    _fields_ = [("status", ctypes.c_int)]


class _Timeout(ctypes.Structure):
    """OVRTX timeout in nanoseconds."""

    _fields_ = [("nanoseconds", ctypes.c_size_t)]


class _Identity(ctypes.Structure):
    """Provider identity record of ovrtx.raster.provider."""

    _fields_ = [("version", ctypes.c_uint32), ("backend", ctypes.c_char_p)]


class _Image(ctypes.Structure):
    """The renderer's DMA-BUF image record, ovr_dma_buf_output_v1."""

    _fields_ = [
        ("lease", ctypes.c_void_p),
        ("fd", ctypes.c_int32),
        ("width", ctypes.c_uint32),
        ("height", ctypes.c_uint32),
        ("row_pitch_bytes", ctypes.c_uint32),
        ("drm_format", ctypes.c_uint32),
        ("modifier", ctypes.c_uint64),
        ("allocation_bytes", ctypes.c_uint64),
        ("device_uuid", ctypes.c_uint8 * 16),
    ]


class _Extension(ctypes.Structure):
    """The renderer's version-two DMA-BUF output table, ovr_dma_buf_output_extension_v2."""

    _fields_ = [
        ("version", ctypes.c_uint32),
        ("set_enabled", ctypes.CFUNCTYPE(_Result, ctypes.c_void_p, ctypes.c_int)),
        (
            "acquire",
            ctypes.CFUNCTYPE(
                _Result,
                ctypes.c_void_p,
                ctypes.c_uint64,
                _Timeout,
                ctypes.POINTER(_Image),
            ),
        ),
        ("release", ctypes.CFUNCTYPE(None, ctypes.c_void_p)),
        (
            "copy_to_host",
            ctypes.CFUNCTYPE(_Result, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_uint64),
        ),
        (
            "acquire_deferred",
            ctypes.CFUNCTYPE(_Result, ctypes.c_void_p, ctypes.c_uint64, ctypes.POINTER(_Image)),
        ),
        ("wait", ctypes.CFUNCTYPE(_Result, ctypes.c_void_p, _Timeout)),
        ("abandon", ctypes.CFUNCTYPE(_Result, ctypes.c_void_p)),
    ]


def _query():
    """Load the provider and return its ovrtx_query_extension."""
    provider = vk.provider_library()
    # Loading resolves the provider's imports, so its directory is searched only during the load.
    search = os.add_dll_directory(str(provider.parent)) if sys.platform == "win32" else contextlib.nullcontext()
    with search:
        library = ctypes.CDLL(str(provider))
    query = library.ovrtx_query_extension
    query.argtypes = [ctypes.c_char_p, ctypes.POINTER(ctypes.c_void_p)]
    query.restype = _Result
    return query


def _offered(query, name: bytes) -> ctypes.c_void_p | None:
    """Return the table the provider offers for a name, or None."""
    table = ctypes.c_void_p()
    if query(name, ctypes.byref(table)).status != 0:
        return None
    assert table.value
    return table


def test_provider_identifies_its_backend_and_offers_dma_buf_output_only_on_linux() -> None:
    """The manager selects the provider's DMA-BUF output, or its host pixels, from these answers."""
    query = _query()
    identity = _offered(query, b"ovrtx.raster.provider")
    assert identity is not None
    record = ctypes.cast(identity, ctypes.POINTER(_Identity)).contents
    assert record.version == 1
    assert record.backend == b"vulkan"
    # Isaac Sim's own table is the manager's to adapt, not the provider's to offer.
    assert _offered(query, b"isaacsim.rendering.dma_buf_output.v1") is None
    linux = sys.platform.startswith("linux")
    for name in (
        b"ovrtx.raster.dma_buf_output.v1",
        b"ovrtx.raster.dma_buf_output.v2",
        b"ovrtx.raster.vulkan_output.v1",
    ):
        assert (_offered(query, name) is not None) == linux, name


@pytest.mark.skipif(
    not sys.platform.startswith("linux"),
    reason="DMA-BUF output is offered on Linux only",
)
def test_dma_buf_output_resets_failed_outputs_and_rejects_invalid_inputs() -> None:
    """Both acquisition paths clear stale descriptors and leases on invalid renderer handles."""
    table = _offered(_query(), b"ovrtx.raster.dma_buf_output.v2")
    assert table is not None
    extension = ctypes.cast(table, ctypes.POINTER(_Extension)).contents
    assert extension.version == 2
    assert ctypes.sizeof(_Image) == 64
    for field in _Extension._fields_[1:]:
        assert bool(getattr(extension, field[0]))
    assert extension.set_enabled(None, 1).status != 0
    for deferred in (False, True):
        image = _Image()
        ctypes.memset(ctypes.byref(image), 0xFF, ctypes.sizeof(image))
        image.fd = 123
        if deferred:
            result = extension.acquire_deferred(None, 0, ctypes.byref(image))
            assert extension.acquire_deferred(None, 0, None).status != 0
        else:
            result = extension.acquire(None, 0, _Timeout(0), ctypes.byref(image))
            assert extension.acquire(None, 0, _Timeout(0), None).status != 0
        assert result.status != 0
        assert image.fd == -1
        assert image.lease is None
        assert image.width == image.height == image.row_pitch_bytes == image.drm_format == 0
        assert image.modifier == image.allocation_bytes == 0
        assert bytes(image.device_uuid) == bytes(16)
    assert extension.copy_to_host(None, None, 0).status != 0
    assert extension.wait(None, _Timeout(0)).status != 0
    assert extension.abandon(None).status != 0
    extension.release(None)
