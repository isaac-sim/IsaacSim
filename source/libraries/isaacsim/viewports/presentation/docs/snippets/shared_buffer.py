# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Publish a frame to a SharedFrameBuffer and read it in a spawned child process."""

# [start-shared]
import multiprocessing

import numpy as np
from isaacsim.viewports.manager import ViewportFrame
from isaacsim.viewports.presentation import SharedFrameBuffer


def consume(buffer: SharedFrameBuffer) -> None:
    """Read the latest frame in the child process and print its id and shape."""
    frame = buffer.read_frame()  # None before the first publication
    print(frame.frame_id, frame.pixels.shape)


if __name__ == "__main__":
    buffer = SharedFrameBuffer(1280 * 720 * 4)  # Bytes per slot; 3 slots by default.
    buffer.publish(ViewportFrame(np.zeros((720, 1280, 4), np.uint8), 1))
    child = multiprocessing.get_context("spawn").Process(target=consume, args=(buffer,))
    child.start()
    child.join()
    # [end-shared]

    # consume() raises, and the child fails, when it cannot read the published frame.
    assert child.exitcode == 0, f"The consumer exited with {child.exitcode}"
    frame = buffer.read_frame()
    assert frame.frame_id == 1 and frame.pixels.shape == (720, 1280, 4)
