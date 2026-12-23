# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Verify event timing and the rendered image from the falling cube capture."""

from __future__ import annotations

import argparse
import struct
import tempfile
import zlib
from pathlib import Path

import main as example
import numpy as np


def _check_png(path: Path) -> None:
    """Validate the PNG chunks and check that the image contains visible detail.

    Args:
        path: Captured PNG file.

    Raises:
        RuntimeError: The file is not a complete RGBA8 PNG of the configured size, or the image is blank.
    """
    data = path.read_bytes()
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise RuntimeError("Capture is not a PNG file.")
    offset = 8
    image_data = bytearray()
    chunk_types = []
    while offset < len(data):
        size = struct.unpack_from(">I", data, offset)[0]
        tag = data[offset + 4 : offset + 8]
        payload = data[offset + 8 : offset + 8 + size]
        checksum = struct.unpack_from(">I", data, offset + 8 + size)[0]
        if zlib.crc32(tag + payload) & 0xFFFFFFFF != checksum:
            raise RuntimeError(f"Invalid PNG checksum for {tag!r}.")
        chunk_types.append(tag)
        if tag == b"IHDR":
            if struct.unpack(">IIBBBBB", payload) != (example.FRAME_WIDTH, example.FRAME_HEIGHT, 8, 6, 0, 0, 0):
                raise RuntimeError("Capture does not match the configured RGBA8 image dimensions.")
        elif tag == b"IDAT":
            image_data.extend(payload)
        offset += 12 + size
    if offset != len(data) or chunk_types[0] != b"IHDR" or chunk_types[-1] != b"IEND":
        raise RuntimeError("Capture has an incomplete PNG structure.")
    # The example's PNG writer uses the unfiltered scanline format.
    rows = np.frombuffer(zlib.decompress(image_data), dtype=np.uint8).reshape(
        example.FRAME_HEIGHT, example.FRAME_WIDTH * 4 + 1
    )
    if np.any(rows[:, 0] != 0):
        raise RuntimeError("Unexpected PNG scanline filter.")
    rgb = rows[:, 1:].reshape(example.FRAME_HEIGHT, example.FRAME_WIDTH, 4)[:, :, :3]
    if np.ptp(rgb.reshape(-1, 3).astype(np.int16), axis=0).max() < 10:
        raise RuntimeError("Rendered image is blank or has no visible detail.")


def main() -> None:
    """Capture one event and verify its timing, scene state, and output image.

    Raises:
        RuntimeError: The capture output, frame time, event time, ground contact, or cube height differs from the
            expectation.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--after-frames", type=int)
    parser.add_argument("--backend", choices=("full.rtx", "lite.gl", "lite.vk"), default="full.rtx")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="event_capture_test_") as temporary:
        output = Path(temporary)
        result = example.main(output, after_frames=args.after_frames, backend=args.backend)
        expected_name = "contact.png" if args.after_frames is None else f"frame_{args.after_frames:04d}.png"
        if result.path != output / expected_name or list(output.glob("*.png")) != [result.path]:
            raise RuntimeError("The event did not produce exactly one PNG with the expected name.")
        if result.frame_time_ns != result.time_ns:
            raise RuntimeError("The rendered frame does not belong to the triggering event.")
        # Step times round to the nearest nanosecond, ties to the later one.
        rate = example.PHYSICS_RATE_HZ
        if result.time_ns != (2 * result.step * 1_000_000_000 + rate) // (2 * rate):
            raise RuntimeError("The event time does not match its completed physics step.")
        if args.after_frames is None:
            if result.reason != "contact" or not 20 <= result.step <= 50:
                raise RuntimeError(f"Unexpected ground contact event: {result}.")
            if not 0.4 <= result.height <= 0.65:
                raise RuntimeError(f"Cube was not at ground contact: height {result.height:.3f}.")
        else:
            if result.reason != "frames" or result.step != args.after_frames:
                raise RuntimeError(f"Capture did not occur on frame {args.after_frames}: {result}.")
            if not result.height < 2.0:
                raise RuntimeError("The frame-count capture still shows the initial cube height.")
            # Semi-implicit gravity integration uses the updated velocity for each completed physics step.
            steps = args.after_frames
            expected_height = max(0.5, 2.0 - 0.5 * 9.81 * steps * (steps + 1) / example.PHYSICS_RATE_HZ**2)
            if abs(result.height - expected_height) > 0.03:
                raise RuntimeError(f"Unexpected falling cube height on frame {result.step}: {result.height:.3f}.")
        _check_png(result.path)
    print("Event capture test passed.")


if __name__ == "__main__":
    main()
