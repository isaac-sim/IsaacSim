# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Render sampled frames of a cube falling onto a ground plane."""

from __future__ import annotations

import argparse
import struct
import tempfile
import zlib
from collections.abc import Generator
from pathlib import Path
from typing import TYPE_CHECKING, NamedTuple

import numpy as np

if TYPE_CHECKING:
    from isaacsim.common.interfaces import ISimulationView
    from isaacsim.context.local import LocalContext

_CAMERA_PATH = "/Environment/Camera"
_LIGHT_PATH = "/Environment/Light"
_CAPTURE_PATH = "/World/Capture"
_RENDER_PRODUCT_PATH = "/Render/Product"
_RENDER_VAR_NAME = "LdrColor"
_RENDER_VAR_PATH = f"{_RENDER_PRODUCT_PATH}/{_RENDER_VAR_NAME}"
_RATE_HZ = 60
_CAPTURE_INTERVAL = 15
# Stop after the height stays nearly constant. The step budget bounds the run if it never settles.
_MAX_SIMULATION_STEPS = 300
_REST_TRAVEL = 1.0e-3
_REST_STEPS = 3


class RenderResult(NamedTuple):
    """Scene state at the end of a sampled rendering run."""

    #: Cube height before physics advances.
    initial_height: float
    #: Cube height after the last physics step.
    final_height: float
    #: Number of completed physics steps.
    steps: int
    #: Whether the cube stopped moving within the step budget.
    settled: bool
    #: Physics steps whose frames were requested.
    captured_steps: tuple[int, ...]


def _author_stage(context: LocalContext) -> None:
    """Author the simulated and rendered scene.

    Args:
        context: Local context in its authoring phase.

    """
    from isaacsim.client.prims.composites import GroundPlane
    from isaacsim.client.prims.lights import DistantLight
    from isaacsim.client.prims.physics import ColliderBody, RigidBody
    from isaacsim.client.prims.physics_scenes import PhysxScene
    from isaacsim.client.prims.sensors.rendered import CameraSensor
    from isaacsim.client.prims.shapes import Cube
    from isaacsim.client.stage import Stage
    from isaacsim.common.interfaces import RationalRate

    context.create()
    Stage(context).define_prim("/World")
    Stage(context).define_prim(_CAPTURE_PATH)
    GroundPlane.define(context, "/World/Ground", sizes=10.0)
    Cube.define(context, "/World/Cube", sizes=1.0).set_local_poses(translations=[0.0, 0.0, 2.0])

    scene = PhysxScene.define(context, "/World/PhysicsScene")
    scene.set_enabled_gpu_dynamics(False)
    scene.set_broadphase_types("MBP")
    ColliderBody.apply(context, "/World/Cube")
    RigidBody.apply(context, "/World/Cube")

    light = DistantLight.define(context, _LIGHT_PATH)
    light.set_angles([1.0])
    light.set_intensities([4000.0])
    light.set_local_poses(orientations=[0.4545, 0.0801, 0.1540, 0.8733])

    # The camera samples at the physics rate, so every captured step is a sample time.
    sensor = CameraSensor.define(
        context,
        _CAMERA_PATH,
        product_paths=[_RENDER_PRODUCT_PATH],
        outputs=[_RENDER_VAR_NAME],
        frame_rate=RationalRate(_RATE_HZ),
    )
    camera = sensor.get_cameras()
    # Camera lengths use scene units; 2.4 authors the USD focalLength value 24.
    camera.set_focal_lengths([2.4])
    camera.set_local_poses(translations=[7.0, -7.0, 5.0], orientations=[0.5166, 0.2140, 0.3171, 0.7658])

    sensor.get_render_products().set_resolutions([480, 320])


def _write_png(path: Path, pixels: np.ndarray) -> None:
    """Write an RGBA image to an uncompressed-filter PNG file.

    Args:
        path: Destination file.
        pixels: Image of shape ``(height, width, 4)`` and dtype ``uint8``.

    """
    height, width = pixels.shape[0], pixels.shape[1]
    scanlines = b"".join(b"\x00" + pixels[row].tobytes() for row in range(height))

    def chunk(tag: bytes, payload: bytes) -> bytes:
        checksum = zlib.crc32(tag + payload) & 0xFFFFFFFF
        return struct.pack(">I", len(payload)) + tag + payload + struct.pack(">I", checksum)

    path.write_bytes(
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 6, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(scanlines, 6))
        + chunk(b"IEND", b"")
    )


def _parse_arguments() -> argparse.Namespace:
    """Parse the command line.

    Returns:
        Parsed arguments.

    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output",
        type=Path,
        default=None,
        help="Directory for the captured frames. Defaults to a new temporary directory.",
    )
    return parser.parse_args()


def main(output: Path | None = None) -> RenderResult:
    """Simulate a falling cube and save sampled frames.

    Args:
        output: Frame directory; defaults to a new temporary directory.

    Returns:
        Initial height, final height, completed physics steps, whether the cube stopped moving, and the saved steps.

    Raises:
        RuntimeError: The saved frames are not the requested ones.
    """
    output_directory = output or Path(tempfile.mkdtemp(prefix="render_falling_cube_"))
    output_directory.mkdir(parents=True, exist_ok=True)

    import isaacsim.physics_engines.physx  # noqa: F401
    from isaacsim.client.prims.physics import RigidBody
    from isaacsim.context.local import make_local_context
    from isaacsim.physics.manager import PhysicsConfig, make_physics

    # Import the renderer library before creating a stage so its schemas are registered.
    from isaacsim.rendering.full.rtx import RENDERER_ID, RtxConfig
    from isaacsim.sensors.outputs import read_output_frames
    from isaacsim.sensors.participant import make_participant
    from isaacsim.sensors.rendered import make_render_provider
    from isaacsim.simulation import FrameClock, PythonParticipant, RationalRate, make_simulation

    rate = RationalRate(_RATE_HZ)
    physics_config = PhysicsConfig()
    physics_config.rate = rate

    def run(context: LocalContext, view: ISimulationView) -> Generator[None, None, RenderResult]:
        """Follow the cube until it settles, and request a frame at each sampled step.

        Physics runs first at each time and publishes the cube pose. A request is a write, which triggers the
        camera at the same time, so each frame shows the state of the step that just completed. The camera cannot
        render time zero, where no simulation time has elapsed, so the first frame is that of the first sampled step.

        Args:
            context: Local context that provides the physics clients.
            view: Activation-scoped view used to request frames.

        Returns:
            Start and end cube heights, the number of steps run, whether the cube settled, and the requested steps.
        """
        simulated_cube = RigidBody(context, "/World/Cube")

        def cube_height() -> float:
            """Return the current simulated cube height."""
            positions, _ = simulated_cube.get_world_poses()
            return float(positions.numpy()[0, 2])

        initial_height = cube_height()
        captured_steps = []
        height = initial_height
        resting_steps = 0
        step = 0
        while True:
            yield
            step += 1
            previous_height, height = height, cube_height()
            resting_steps = resting_steps + 1 if abs(height - previous_height) < _REST_TRAVEL else 0
            finished = resting_steps >= _REST_STEPS or step >= _MAX_SIMULATION_STEPS
            # Save the final pose even when the last step is between scheduled captures.
            if step % _CAPTURE_INTERVAL == 0 or finished:
                view.write(_CAPTURE_PATH, "step", [step])
                captured_steps.append(step)
            if finished:
                break

        print(f"Cube height: {initial_height:.3f} -> {height:.3f} over {step} steps.")
        return RenderResult(initial_height, height, step, resting_steps >= _REST_STEPS, tuple(captured_steps))

    saved: list[int] = []

    def save(view: ISimulationView) -> Generator[None, None, None]:
        """Save each frame the camera publishes, named by the step that requested it.

        Args:
            view: Activation-scoped view used to read the request and the matching rendered pixels.

        Yields:
            Control at time zero and after each camera publication.

        Raises:
            RuntimeError: The frame is invalid or is not at the requested step's time.
        """
        # Reactive participants start at time zero, before any frame is requested.
        yield
        while True:
            step = int(view.read(_CAPTURE_PATH, "step").numpy()[0])
            # One read takes the frame's validity, time and pixels from the same state.
            frame = read_output_frames(view, [_RENDER_VAR_PATH]).frames[0]
            if not frame.valid:
                raise RuntimeError(f"Rendering failed: the color frame is {frame.status.name.lower()}.")
            if frame.end_time != view.current_time:
                raise RuntimeError(f"Expected a frame at {view.current_time} ns, received one at {frame.end_time} ns.")
            _write_png(output_directory / f"frame_{step:04d}.png", frame.field().numpy())
            saved.append(step)
            yield

    context = make_local_context()
    try:
        _author_stage(context)
        # The physics engine and the camera's renderer share the OVStage stage that finalize moves the scene to:
        # the engine reads the scene it simulates from the stage, and publishes the poses the renderer reads.
        context.finalize()
        # The sensor participant renders the camera through a renderer of its own, with the library the
        # configuration names, and publishes the image as the camera's LdrColor sensor output.
        camera = make_participant(
            context=context,
            rate=None,  # attached reactively, triggered by the control participant's requests
            name="render_cube.camera",
            providers={RENDERER_ID: make_render_provider(RtxConfig())},
        )

        # The first render compiles the renderer's shaders inside an activation, which takes minutes against a
        # cold cache, so both startup and activations get the longer limit.
        with make_simulation(
            context.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
        ) as simulation:
            simulation.create()
            control = PythonParticipant(lambda view: run(context, view), rate=rate)
            simulation.attach_participant("physics", make_physics(physics_config), position=1)
            simulation.attach_participant("control", control, position=2)
            # Only the control's requests write, so the camera renders the sampled steps alone.
            simulation.attach_participant("camera", camera, position=3, reactive=True, trigger_producers=["control"])
            simulation.attach_participant(
                "save", PythonParticipant(save), position=4, reactive=True, trigger_producers=["camera"]
            )

            clock = FrameClock(rate)
            while not control.done:
                simulation.step(clock.next_interval_ns())
    finally:
        if context.stage_id != -1:
            context.close()

    result = control.result
    if tuple(saved) != result.captured_steps:
        raise RuntimeError(f"Requested frames at steps {result.captured_steps}, saved {tuple(saved)}.")
    print(f"Rendered {len(saved)} frames to {output_directory}.")
    return result


if __name__ == "__main__":
    try:
        arguments = _parse_arguments()
        main(arguments.output)
    except KeyboardInterrupt:
        pass
