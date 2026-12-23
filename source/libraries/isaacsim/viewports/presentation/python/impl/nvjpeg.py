# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Optional native nvJPEG encoding with Python wheel-library discovery."""

from __future__ import annotations

from collections.abc import Iterable

from isaacsim.common.cuda import ToolkitLibrary, get_toolkit_library_candidates
from isaacsim.viewports.presentation.bindings._bindings import NvJpegEncoder

__all__ = ["NvJpegEncoder", "load_nvjpeg_encoder"]


def load_nvjpeg_encoder(
    *,
    quality: int = 90,
    device: int = 0,
    nvjpeg: Iterable[str] | None = None,
    cudart: Iterable[str] | None = None,
) -> tuple[NvJpegEncoder | None, str | None]:
    """Create the nvJPEG encoder, or report why it is unavailable so the caller can fall back.

    Args:
        quality: JPEG quality from 1 to 100.
        device: CUDA device ordinal that encodes, from 0 to 2147483647.
        nvjpeg: nvJPEG library names or paths to try in order, in any iterable of ``str`` such as a list or
            generator, or None for the ``ISAACSIM_NVJPEG_LIBRARY`` override, the installed CUDA toolkit wheels and
            the platform library names.
        cudart: CUDA runtime library names or paths to try in order, in any iterable of ``str``, or None for the
            ``ISAACSIM_CUDART_LIBRARY`` override, the installed CUDA toolkit wheels and the platform library names.

    Returns:
        The encoder and None, or None and the reason that a library could not be loaded or initialized.

    Raises:
        TypeError: ``nvjpeg`` or ``cudart`` is a single ``str`` or ``bytes``, is not iterable, or has an item that is
            not a ``str``; or ``quality`` or ``device`` is not an integer, such as an ``int`` or ``numpy.int64`` (a
            bool is rejected too).
        ValueError: ``quality`` is outside 1 to 100 or ``device`` is outside 0 to 2147483647.
    """
    if nvjpeg is None:
        nvjpeg = get_toolkit_library_candidates(ToolkitLibrary.NVJPEG)
    if cudart is None:
        cudart = get_toolkit_library_candidates(ToolkitLibrary.RUNTIME)
    try:
        return NvJpegEncoder(nvjpeg, cudart, quality=quality, device=device), None
    except RuntimeError as error:
        return None, str(error)
