# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""The renderer's process: join the host's simulation, render its run at 30 Hz, and save the frames as PNGs."""

from __future__ import annotations

import argparse
import os
import struct
import time
import zlib
from contextlib import closing
from pathlib import Path

import numpy as np
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.common.interfaces import SimulationState
from isaacsim.context.remote import make_remote_context
from isaacsim.sensors.outputs import OutputFrameStatus, read_output_frames
from isaacsim.sensors.participant import make_participant
from isaacsim.sensors.rendered import make_render_provider
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig
from scene import (
    COLOR,
    FRAME_HEIGHT,
    FRAME_WIDTH,
    RENDER_RATE,
    SIMULATION_ID,
    TIMEOUT_NS,
    TOKEN_VARIABLE,
    author_scene,
)


def write_png(path: Path, pixels: np.ndarray) -> None:
    """Write an RGBA8 image with the standard library.

    Args:
        path: Destination PNG file.
        pixels: RGBA8 pixels of the configured frame size.

    Raises:
        RuntimeError: The pixels have an unexpected shape or data type.
    """
    if pixels.dtype != np.uint8 or pixels.shape != (FRAME_HEIGHT, FRAME_WIDTH, 4):
        raise RuntimeError(f"Unexpected rendered image: {pixels.shape}, {pixels.dtype}.")

    def chunk(tag: bytes, payload: bytes) -> bytes:
        return struct.pack(">I", len(payload)) + tag + payload + struct.pack(">I", zlib.crc32(tag + payload))

    # Each scanline starts with filter byte zero: no filter.
    scanlines = b"".join(b"\x00" + row.tobytes() for row in pixels)
    path.write_bytes(
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", FRAME_WIDTH, FRAME_HEIGHT, 8, 6, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(scanlines))
        + chunk(b"IEND", b"")
    )


def main() -> None:
    """Author the host's scene, join its simulation, render it at 30 Hz, and save each frame until the run ends.

    Raises:
        RuntimeError: A frame is invalid.
        StatusError: Reading a frame failed other than for want of a state to read.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("address", metavar="HOST:PORT", help="Address of the host's simulation server.")
    parser.add_argument("--output", type=Path, required=True, help="Directory for the PNGs.")
    parser.add_argument("--backend", choices=("lite.gl", "full.rtx"), default="lite.gl", help="Renderer to use.")
    arguments = parser.parse_args()

    # Import the renderer library before creating a stage so its schemas are registered.
    if arguments.backend == "lite.gl":
        from isaacsim.rendering.lite.gl import RENDERER_ID  # noqa: PLC0415
        from isaacsim.rendering.lite.gl import GlConfig as ProviderConfig  # noqa: PLC0415
    else:
        from isaacsim.rendering.full.rtx import RENDERER_ID  # noqa: PLC0415
        from isaacsim.rendering.full.rtx import RtxConfig as ProviderConfig  # noqa: PLC0415

    connection = GrpcConnection.create(GrpcConnectionConfig(arguments.address))
    context = make_remote_context(connection, SIMULATION_ID, access_token=os.environ[TOKEN_VARIABLE])
    context.create()
    with closing(context):
        author_scene(context, RENDERER_ID)
        # The renderer runs on the OVStage stage that finalize() makes in this process.
        context.finalize()
        simulation = context.simulation
        simulation.create()
        # A sensor participant renders the camera with its own renderer. Attached as the host attached its slot, it
        # declares the transforms of its stage's physics bodies, here the cube, as its inputs, so before each frame this
        # process reads them from the host at the frame's time. A joined process does not learn the host's activation
        # limit, so the camera's first frame is given three quarters of it, as a participant of the host would be.
        camera = make_participant(
            context=context,
            rate=RENDER_RATE,
            name="three_process_render.camera",
            providers={RENDERER_ID: make_render_provider(ProviderConfig())},
            first_step_deadline=TIMEOUT_NS * 0.75e-9,
        )
        simulation.attach_participant("renderer", camera, position=2)

        # The camera's frames are sensor outputs, which the host's simulation holds like any other output, so this
        # process, or any other that joins, reads them there through its context: during the run, the state the host
        # last published, and once the run ended, its final state. This polls, so a frame the camera replaces before
        # the next poll is not saved.
        seen = None
        while True:
            # Take the state before reading, so a frame published as the run ends is still saved below.
            ended = simulation.state in (SimulationState.COMPLETED, SimulationState.FAILED)
            try:
                frame = read_output_frames(context, [COLOR]).frames[0]
            except StatusError as failure:
                # A read of the state the host's run published can fail (OUT_OF_RANGE) when a step replaces that
                # state during the read: poll again.
                if failure.code != StatusCode.OUT_OF_RANGE:
                    raise
                frame = None
            if frame is not None and frame.status != OutputFrameStatus.UNPUBLISHED and frame.frame_id != seen:
                seen = frame.frame_id
                if not frame.valid:
                    raise RuntimeError(f"Rendering failed: frame {frame.frame_id} is {frame.status.name.lower()}")
                # Named by the simulation time the frame shows, so the files sort in time order.
                time_ns = frame.end_time
                write_png(arguments.output / f"frame_{time_ns:012d}.png", frame.field().numpy())
            if ended:
                break
            time.sleep(0.002)
        simulation.wait()
    print("Renderer process finished.", flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
