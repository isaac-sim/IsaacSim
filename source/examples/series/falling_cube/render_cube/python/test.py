# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check the falling cube and the PNG frames saved by the Python example."""

from __future__ import annotations

import math
import struct
import tempfile
import zlib
from pathlib import Path

import main as example
import numpy as np

# Keep these acceptance thresholds identical in the C++ and Python variants of this example.
_WIDTH, _HEIGHT = 480, 320
_CAPTURE_INTERVAL = 15
_INITIAL_HEIGHT = 2.0
_GROUND_HEIGHT = 0.5
_GROUND_TOLERANCE = 0.05
_MIN_CHANNEL_RANGE = 10


def _read_png(path: Path) -> bytes:
    """Validate a saved RGBA8 PNG and return its RGB pixels.

    Args:
        path: Captured PNG file.

    Returns:
        RGB bytes from a complete image with visible scene detail.

    Raises:
        AssertionError: The file is not a complete PNG of the expected size, or shows no scene detail.
    """
    data = path.read_bytes()
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise AssertionError("Capture is not a PNG file")
    offset = 8
    compressed = bytearray()
    chunks = []
    while offset < len(data):
        size = struct.unpack_from(">I", data, offset)[0]
        tag = data[offset + 4 : offset + 8]
        payload = data[offset + 8 : offset + 8 + size]
        checksum = struct.unpack_from(">I", data, offset + 8 + size)[0]
        if zlib.crc32(tag + payload) != checksum:
            raise AssertionError("Capture has an invalid PNG checksum")
        chunks.append(tag)
        if tag == b"IHDR" and struct.unpack(">IIBBBBB", payload) != (_WIDTH, _HEIGHT, 8, 6, 0, 0, 0):
            raise AssertionError(f"Capture is not a {_WIDTH} by {_HEIGHT} RGBA8 PNG")
        if tag == b"IDAT":
            compressed.extend(payload)
        offset += size + 12
    if offset != len(data) or not chunks or chunks[0] != b"IHDR" or chunks[-1] != b"IEND":
        raise AssertionError("Capture has an incomplete PNG structure")
    # The example's PNG writer uses the unfiltered scanline format.
    rows = np.frombuffer(zlib.decompress(compressed), dtype=np.uint8).reshape(_HEIGHT, _WIDTH * 4 + 1)
    if np.any(rows[:, 0] != 0):
        raise AssertionError("Capture has an unexpected PNG scanline filter")
    rgb = rows[:, 1:].reshape(-1, 4)[:, :3]
    if np.ptp(rgb, axis=0).max() < _MIN_CHANNEL_RANGE:
        raise AssertionError("Captured image has no visible scene detail")
    return rgb.tobytes()


def main() -> None:
    """Run the example and verify falling, settling, sampling and saved image content.

    Raises:
        AssertionError: The cube does not fall and settle, or the saved frames are missing or blank.
    """
    with tempfile.TemporaryDirectory(prefix="render_cube_test_") as directory:
        output = Path(directory)
        result = example.main(output)
        if not all(math.isfinite(height) for height in (result.initial_height, result.final_height)):
            raise AssertionError("Physics produced a non-finite cube height")
        if not result.final_height < result.initial_height or abs(result.initial_height - _INITIAL_HEIGHT) > 1e-5:
            raise AssertionError("The cube did not fall from its authored height")
        if not result.settled or abs(result.final_height - _GROUND_HEIGHT) > _GROUND_TOLERANCE:
            raise AssertionError("The cube did not settle on the ground")
        print("The cube fell.")
        # The camera renders no frame at time zero, so the first frame is that of the first sampled step.
        captured_steps = list(range(_CAPTURE_INTERVAL, result.steps + 1, _CAPTURE_INTERVAL))
        if result.steps % _CAPTURE_INTERVAL:
            captured_steps.append(result.steps)
        if list(result.captured_steps) != captured_steps:
            raise AssertionError(f"The example sampled steps {result.captured_steps}, not {captured_steps}")
        paths = [output / f"frame_{step:04d}.png" for step in captured_steps]
        if len(paths) < 2 or sorted(output.glob("*.png")) != paths:
            raise AssertionError("The example did not save the expected sampled frames")
        images = [_read_png(path) for path in paths]
        if images[0] == images[-1]:
            raise AssertionError("Saved images did not follow the falling cube")
        print("The render followed the simulation.")


if __name__ == "__main__":
    main()
