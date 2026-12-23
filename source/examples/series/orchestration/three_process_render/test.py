# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Verify that the renderer's process renders, at 30 Hz, the cube that the host's physics moves."""

from __future__ import annotations

import argparse
import tempfile
import zlib
from pathlib import Path

import main as example
import numpy as np
from scene import DURATION_NS, FRAME_HEIGHT, FRAME_WIDTH, RENDER_HZ


def read_png(path: Path) -> np.ndarray:
    """Read the RGBA8 pixels of a PNG that the renderer's process wrote.

    Args:
        path: PNG file.

    Returns:
        The pixels, of shape (height, width, 4).

    Raises:
        RuntimeError: The file is not a PNG.
    """
    data = path.read_bytes()
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise RuntimeError(f"{path.name} is not a PNG file.")
    offset, image_data = 8, bytearray()
    while offset < len(data):
        size = int.from_bytes(data[offset : offset + 4], "big")
        if data[offset + 4 : offset + 8] == b"IDAT":
            image_data.extend(data[offset + 8 : offset + 8 + size])
        offset += 12 + size
    # The renderer's PNG writer stores unfiltered scanlines: one zero filter byte, then the row.
    rows = np.frombuffer(zlib.decompress(image_data), dtype=np.uint8).reshape(FRAME_HEIGHT, FRAME_WIDTH * 4 + 1)
    return rows[:, 1:].reshape(FRAME_HEIGHT, FRAME_WIDTH, 4)


def main() -> None:
    """Run the three processes and check the frames' times, the cube's motion in them, and the host's physics.

    Raises:
        RuntimeError: Fewer than two frames, a frame off the renderer's 30 Hz, no frame at the end of the run, a blank
            frame, no motion, or no fall.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=("lite.gl", "full.rtx"), default="lite.gl")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="three_process_render_test_") as temporary:
        result = example.main(Path(temporary), backend=args.backend)
        times = [int(path.stem.removeprefix("frame_")) for path in result.frames]
        # Frame times are k/30 s, rounded to the nearest nanosecond with ties rounded up.
        frame_times = {
            (2 * index * 1_000_000_000 + RENDER_HZ) // (2 * RENDER_HZ)
            for index in range(DURATION_NS * RENDER_HZ // 1_000_000_000 + 1)
        }
        if len(times) < 2 or not set(times) <= frame_times:
            raise RuntimeError(f"Expected frames at the renderer's 30 Hz, got times {times}.")
        # The renderer saves the frame published as the run ends, at the time the controller ran to.
        if times[-1] != DURATION_NS:
            raise RuntimeError(f"Expected the last frame at {DURATION_NS} ns, got {times[-1]} ns.")
        first, last = read_png(result.frames[0]), read_png(result.frames[-1])
        if np.ptp(last[..., :3].reshape(-1, 3).astype(np.int16), axis=0).max() < 10:
            raise RuntimeError("The last frame is blank.")
        # The falling cube and its shadow change a few percent of the image strongly (about 5% with OpenGL); a path
        # tracer's noise changes many pixels, but only slightly.
        change = np.abs(first[..., :3].astype(np.int16) - last[..., :3].astype(np.int16)).max(axis=-1)
        if np.mean(change > 32) < 0.01:
            raise RuntimeError("The cube did not move between the first and the last frame.")
        if not result.cube_height < 1.0:
            raise RuntimeError(f"The host's physics did not drop the cube: height {result.cube_height:.3f}.")
        print(f"Saved {len(times)} frames at times {times[0]} to {times[-1]} ns.")
    print("Three-process render test passed.")


if __name__ == "__main__":
    main()
