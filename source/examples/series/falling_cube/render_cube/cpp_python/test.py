# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check the falling cube and the PPM frames saved by the C++ example."""

from __future__ import annotations

import math
import tempfile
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


def _read_ppm(path: Path) -> bytes:
    """Validate a saved binary PPM and return its RGB pixels.

    Args:
        path: Captured PPM file.

    Returns:
        RGB bytes from a complete image with visible scene detail.

    Raises:
        AssertionError: The file is not a complete PPM of the expected size, or shows no scene detail.
    """
    magic, dimensions, maximum, pixels = path.read_bytes().split(b"\n", 3)
    header = (magic, dimensions, maximum)
    if header != (b"P6", f"{_WIDTH} {_HEIGHT}".encode(), b"255") or len(pixels) != _WIDTH * _HEIGHT * 3:
        raise AssertionError(f"Capture is not a complete {_WIDTH} by {_HEIGHT} RGB8 PPM")
    rgb = np.frombuffer(pixels, dtype=np.uint8).reshape(-1, 3)
    if np.ptp(rgb, axis=0).max() < _MIN_CHANNEL_RANGE:
        raise AssertionError("Captured image has no visible scene detail")
    return pixels


def main() -> None:
    """Run the example and verify falling, settling, sampling and saved image content.

    Raises:
        AssertionError: The cube does not fall and settle, or the saved frames are missing or blank.
    """
    with tempfile.TemporaryDirectory(prefix="render_cube_cpp_test_") as directory:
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
        paths = [output / f"frame_{step:04d}.ppm" for step in captured_steps]
        if len(paths) < 2 or sorted(output.glob("*.ppm")) != paths:
            raise AssertionError("The example did not save the expected sampled frames")
        images = [_read_ppm(path) for path in paths]
        if images[0] == images[-1]:
            raise AssertionError("Saved images did not follow the falling cube")
        print("The render followed the simulation.")


if __name__ == "__main__":
    main()
