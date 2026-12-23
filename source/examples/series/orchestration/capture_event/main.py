# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Trigger a rendered image on ground contact or after a chosen number of physics frames."""

from __future__ import annotations

import argparse
import struct
import sys
import tempfile
import zlib
from collections.abc import Iterator
from contextlib import ExitStack
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

import isaacsim.physics_engines.physx  # noqa: F401
import numpy as np
from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.lights import DistantLight
from isaacsim.client.prims.physics import ColliderBody, RigidBody
from isaacsim.client.prims.physics_scenes import PhysxScene
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.client.prims.shapes import Cube
from isaacsim.client.stage import Stage
from isaacsim.common.interfaces import ISimulationView
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.physics.manager import PhysicsConfig, create_entity, make_physics
from isaacsim.sensors.outputs import read_output_frames
from isaacsim.sensors.participant import make_participant
from isaacsim.sensors.rendered import make_render_provider
from isaacsim.simulation import Period, PythonParticipant, RationalRate, make_simulation

_CUBE = "/World/Cube"
_EVENT = "/World/CaptureEvent"
_PRODUCT = "/Render/Product"
_COLOR = f"{_PRODUCT}/LdrColor"
FRAME_WIDTH = 480
FRAME_HEIGHT = 320
PHYSICS_RATE_HZ = 60
_RATE = RationalRate(PHYSICS_RATE_HZ)


@dataclass(frozen=True)
class CaptureResult:
    """Image location and the simulation state that triggered its capture."""

    path: Path
    time_ns: int
    step: int
    height: float
    reason: str
    frame_time_ns: int


def _author_stage(context: LocalContext, provider: str) -> None:
    """Create the falling cube, ground, camera, and render product.

    Args:
        context: Open local context in which to author the scene.
        provider: Token of the provider that renders the camera: its renderer's ID.
    """
    Stage(context).define_prim("/World")
    Stage(context).define_prim(_EVENT)
    GroundPlane.define(context, "/World/Ground", sizes=10.0)
    Cube.define(context, _CUBE, sizes=1.0).set_local_poses(translations=[0.0, 0.0, 2.0])
    scene = PhysxScene.define(context, "/World/PhysicsScene")
    scene.set_enabled_gpu_dynamics(False)
    scene.set_broadphase_types("MBP")
    ColliderBody.apply(context, _CUBE)
    RigidBody.apply(context, _CUBE)
    # Request contact forces for this cube. In this scene its only possible contact is the ground.
    context.apply_api(_CUBE, "PhysxContactReportAPI")
    context.write(_CUBE, "physxContactReport:threshold", [0.0])

    light = DistantLight.define(context, "/World/Light")
    light.set_intensities([4000.0])
    light.set_angles([1.0])
    light.set_local_poses(orientations=[0.4545, 0.0801, 0.1540, 0.8733])
    # A camera sensor. At the physics rate, every event step is a sample time.
    sensor = CameraSensor.define(
        context, "/World/Camera", product_paths=[_PRODUCT], provider=provider, frame_rate=_RATE
    )
    sensor.get_render_products().set_resolutions([FRAME_WIDTH, FRAME_HEIGHT])
    camera = sensor.get_cameras()
    camera.set_focal_lengths([2.4])
    camera.set_local_poses(translations=[7.0, -7.0, 5.0], orientations=[0.5166, 0.2140, 0.3171, 0.7658])


def _write_png(path: Path, pixels: np.ndarray) -> None:
    """Write an RGBA8 image with the standard library.

    Args:
        path: Destination PNG file.
        pixels: RGBA8 pixels matching the configured frame dimensions.

    Raises:
        RuntimeError: The pixels have an unexpected shape or data type.
    """
    if pixels.dtype != np.uint8 or pixels.shape != (FRAME_HEIGHT, FRAME_WIDTH, 4):
        raise RuntimeError(f"Unexpected rendered image: {pixels.shape}, {pixels.dtype}.")

    def chunk(tag: bytes, payload: bytes) -> bytes:
        """Encode a PNG chunk with its length and checksum.

        Args:
            tag: Four-byte PNG chunk identifier.
            payload: Chunk contents.

        Returns:
            Encoded chunk ready to append to the PNG stream.
        """
        return struct.pack(">I", len(payload)) + tag + payload + struct.pack(">I", zlib.crc32(tag + payload))

    scanlines = b"".join(b"\x00" + row.tobytes() for row in pixels)
    path.write_bytes(
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", FRAME_WIDTH, FRAME_HEIGHT, 8, 6, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(scanlines))
        + chunk(b"IEND", b"")
    )


def main(
    output: Path, *, after_frames: int | None = None, backend: Literal["full.rtx", "lite.gl", "lite.vk"] = "full.rtx"
) -> CaptureResult:
    """Run a bounded simulation and save exactly one event-triggered image.

    Args:
        output: Directory for the PNG.
        after_frames: Capture after this many completed physics steps instead of ground contact.
        backend: Renderer to activate on the event: full.rtx, lite.gl or lite.vk.

    Returns:
        The capture location, event state, and rendered simulation timestamp.

    Raises:
        ValueError: ``after_frames`` is not positive.
        RuntimeError: Rendering failed or the run did not capture exactly one image.
    """
    if after_frames is not None and after_frames < 1:
        raise ValueError("after_frames must be positive")
    # Import the chosen renderer library before creating a stage so its schemas are registered.
    if backend == "full.rtx":
        from isaacsim.rendering.full.rtx import RENDERER_ID
        from isaacsim.rendering.full.rtx import RtxConfig as ProviderConfig
    elif backend == "lite.gl":
        from isaacsim.rendering.lite.gl import RENDERER_ID
        from isaacsim.rendering.lite.gl import GlConfig as ProviderConfig
    elif backend == "lite.vk":
        from isaacsim.rendering.lite.vk import RENDERER_ID
        from isaacsim.rendering.lite.vk import VkConfig as ProviderConfig
    else:
        raise ValueError(f"Unknown renderer: {backend}")
    output.mkdir(parents=True, exist_ok=True)
    captures: list[CaptureResult] = []
    with ExitStack() as cleanup:
        context = make_local_context()
        context.create()
        cleanup.callback(context.close)
        _author_stage(context, RENDERER_ID)
        context.finalize()
        # The sensor participant renders the camera with the library the configuration names, through a renderer of
        # its own, and publishes the image as a sensor output.
        camera = make_participant(
            context=context,
            rate=None,  # attached reactively, triggered by the detector
            name="capture_event.camera",
            providers={RENDERER_ID: make_render_provider(ProviderConfig())},
        )
        # Allow seven minutes for cold GPU/shader initialization on slower machines. Shader compilation can be
        # deferred to the event's first render, so the same allowance applies during an activation.
        simulation = make_simulation(
            context.stage_id,
            startup_timeout_ns=420_000_000_000,
            activation_timeout_ns=420_000_000_000,
        )
        cleanup.enter_context(simulation)
        simulation.create()

        def detect(view: ISimulationView) -> Iterator[None]:
            """Publish one capture event when contact or the requested physics step occurs.

            Args:
                view: Activation-scoped view used to publish the event's step and cube height.

            Yields:
                Control after each completed detector activation.
            """
            # These physics APIs use `context` and engine tensors rather than `view`. The detector runs after
            # physics at the same rate, and the scheduler prevents physics advancing during this activation.
            cube = RigidBody(context, _CUBE)
            contacts = create_entity("physx", "rigid-contact", [_CUBE]) if after_frames is None else None
            step = 0
            fired = False
            while True:
                # Time zero publishes the initial pose; subsequent activations each complete one physics step.
                if step > 0 and not fired:
                    triggered = (
                        step == after_frames
                        if after_frames is not None
                        else bool(np.any(contacts.get_data("net-contact-forces").numpy()))
                    )
                    if triggered:
                        positions, _ = cube.get_world_poses()
                        view.write(_EVENT, "step", [step])
                        view.write(_EVENT, "height", [float(positions.numpy()[0, 2])])
                        fired = True
                step += 1
                # Only the trigger activation writes data, so it alone requests a render.
                yield

        def capture(view: ISimulationView) -> Iterator[None]:
            """Save the event's rendered frame and disable further rendering.

            Args:
                view: Activation-scoped view used to read the event and matching rendered pixels.

            Yields:
                Control at startup and after each completed capture activation.

            Raises:
                RuntimeError: Rendering fails.
            """
            # Reactive participants start at time zero, before any capture event has fired.
            yield
            while True:
                time_ns = capture_participant.activation.time
                step = int(view.read(_EVENT, "step").numpy()[0])
                height = float(view.read(_EVENT, "height").numpy()[0])
                # One read takes the frame's validity, time and pixels from the same state.
                frame = read_output_frames(view, [_COLOR]).frames[0]
                if not frame.valid:
                    raise RuntimeError(f"Rendering failed: the color frame is {frame.status.name.lower()}")
                frame_time = frame.end_time
                reason = "contact" if after_frames is None else "frames"
                path = output / ("contact.png" if after_frames is None else f"frame_{step:04d}.png")
                _write_png(path, frame.field().numpy())
                captures.append(CaptureResult(path, time_ns, step, height, reason, frame_time))
                yield

        physics_config = PhysicsConfig()
        physics_config.rate = _RATE
        simulation.attach_participant("physics", make_physics(physics_config), position=1)
        simulation.attach_participant("detector", PythonParticipant(detect, rate=_RATE), position=2)
        simulation.attach_participant("camera", camera, position=3, reactive=True, trigger_producers=["detector"])
        capture_participant = PythonParticipant(capture)
        simulation.attach_participant(
            "capture", capture_participant, position=4, reactive=True, trigger_producers=["camera"]
        )
        try:
            # Continue beyond the event to demonstrate that persistent contact does not retrigger capture.
            duration = 2_000_000_000 if after_frames is None else Period(_RATE).time_at(after_frames + 5)
            simulation.step(duration)
        finally:
            simulation.stop()

    if len(captures) != 1:
        raise RuntimeError(f"Expected one capture, received {len(captures)}.")
    result = captures[0]
    print(
        f"Captured {result.reason} at physics step {result.step}, "
        f"t = {result.time_ns / 1e9:.3f} s, cube height {result.height:.3f}: {result.path}"
    )
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, help="PNG output directory; defaults to a new temporary directory.")
    parser.add_argument("--after-frames", type=int, help="Capture after N physics steps instead of on ground contact.")
    parser.add_argument(
        "--backend",
        choices=("full.rtx", "lite.gl", "lite.vk"),
        default="full.rtx",
        help="Renderer used for the capture.",
    )
    args = parser.parse_args()
    if args.after_frames is not None and args.after_frames < 1:
        parser.error("--after-frames must be positive")
    try:
        main(
            args.output or Path(tempfile.mkdtemp(prefix="capture_event_")),
            after_frames=args.after_frames,
            backend=args.backend,
        )
    except KeyboardInterrupt:
        print("Capture interrupted.", file=sys.stderr)
        raise SystemExit(130) from None
