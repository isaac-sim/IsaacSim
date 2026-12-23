# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Capture RGB when an IMU's specific-force magnitude first crosses above a threshold.

Run the IMU reactively after each physics publication so it samples the newly completed physics state at the same
simulation time. Specific force is acceleration minus gravity, near zero in free fall and rising on landing. A
detector publishes the first crossing, a camera sensor renders that time, and the RGB image is saved with the
triggering measurement.
"""

from __future__ import annotations

import argparse
import json
import math
import tempfile
from collections.abc import Iterator
from pathlib import Path

import isaacsim.physics_engines.physx  # noqa: F401
import numpy as np
from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.lights import DomeLight
from isaacsim.client.prims.physics import ColliderBody, RigidBody
from isaacsim.client.prims.physics_scenes import PhysxScene
from isaacsim.client.prims.sensors.physics import ImuSensor
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.client.prims.shapes import Cube
from isaacsim.client.stage import Stage
from isaacsim.common.interfaces import ISimulationView
from isaacsim.common.system import output_directory
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.sensors.outputs import read_output_frames
from isaacsim.sensors.participant import make_participant
from isaacsim.sensors.physics.sensor import PROVIDER_TOKEN, Imu, make_physics_provider
from isaacsim.sensors.rendered import make_render_provider
from isaacsim.simulation import Period, PythonParticipant, RationalRate, make_simulation
from ovannotators import BasicWriter, BasicWriterConfig, DiskBackend, DiskBackendConfig
from pxr import Gf

PHYSICS_HZ = 120
MAX_DURATION_S = 2.0
IMU_PATH = "/World/Box/Imu"
CAMERA_PATH = "/World/Camera"
EVENT_PATH = "/World/ImuEvent"
PRODUCT = "/Render/Product"
# Each sensor participant serves the enabled products of its host: the IMU's has the default host, 0, and the camera's
# product names the camera participant's.
CAMERA_HOST = 1
RENDER_VARS = ["LdrColor"]


def _author_scene(context: LocalContext) -> str:
    """Author a falling box with an IMU, a camera sensor, and the prim that carries the capture event.

    Args:
        context: Local context in its authoring phase.

    Returns:
        The IMU RenderProduct path.
    """
    context.create()
    Stage(context).define_prim("/World")
    Stage(context).define_prim(EVENT_PATH)
    GroundPlane.define(context, "/World/Ground", sizes=12.0)
    body_path = "/World/Box"
    Cube.define(context, body_path, sizes=0.6, colors=[(0.9, 0.25, 0.1)]).set_local_poses(translations=[0.0, 0.0, 2.0])
    ColliderBody.apply(context, body_path)
    RigidBody.apply(context, body_path)
    imu = ImuSensor.define(context, IMU_PATH, outputs=[ImuSensor.SPECIFIC_FORCE], frame_rate=RationalRate(PHYSICS_HZ))
    product = imu.get_render_products().paths[0]
    scene = PhysxScene.define(context, "/World/PhysicsScene")
    scene.set_enabled_gpu_dynamics(False)
    scene.set_broadphase_types("MBP")
    DomeLight.define(context, "/World/Light").set_intensities([800.0])
    # A camera sensor on the camera participant's host. It samples at the physics rate, so every IMU sample time is
    # also a camera sample time.
    camera = CameraSensor.define(
        context,
        CAMERA_PATH,
        product_paths=[PRODUCT],
        outputs=RENDER_VARS,
        host=CAMERA_HOST,
        frame_rate=RationalRate(PHYSICS_HZ),
    )
    eye = Gf.Vec3d(5.0, 5.0, 5.0)
    view = Gf.Matrix4d().SetLookAt(eye, Gf.Vec3d(0.0), Gf.Vec3d(0.0, 0.0, 1.0))
    orientation = view.GetInverse().ExtractRotationQuat()
    camera.set_local_poses(translations=list(eye), orientations=[*orientation.GetImaginary(), orientation.GetReal()])
    return product


def main() -> None:
    """Run the example in a dedicated output directory."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--threshold", type=float, default=5.0, help="Specific-force magnitude threshold in m/s^2.")
    parser.add_argument("--output", type=Path, default=None, help="Dataset directory. Defaults to a new temporary one.")
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Delete all files in this example's output directory before writing. No backup is made.",
    )
    args = parser.parse_args()
    if not math.isfinite(args.threshold) or args.threshold <= 0:
        parser.error("--threshold must be finite and positive.")
    destination = args.output or Path(tempfile.mkdtemp(prefix="events_imu_"))
    try:
        with output_directory(destination, owner="sdg.events_imu", overwrite=args.overwrite) as output:
            _write(output, args)
    except FileExistsError as error:
        parser.error(str(error))
    print(f"Output directory: {destination.resolve()}")


def _write(output: Path, args: argparse.Namespace) -> None:
    """Capture RGB when the published specific-force magnitude first crosses above the threshold.

    Args:
        output: Directory for this run.
        args: Parsed example options.

    Raises:
        RuntimeError: An IMU sample is invalid or stale, rendering fails, or no event occurs before the deadline.
    """
    # Import the renderer library before creating a stage so its schemas are registered.
    from isaacsim.rendering.full.rtx import RENDERER_ID, RtxConfig

    backend = DiskBackend(DiskBackendConfig(root_dir=output))
    writer = BasicWriter(BasicWriterConfig(render_vars=RENDER_VARS))
    context = make_local_context()
    simulation = None
    events: list[dict] = []
    try:
        imu_product = _author_scene(context)
        context.finalize()
        rate = RationalRate(PHYSICS_HZ)
        period = Period(rate)
        config = PhysicsConfig()
        config.rate = rate
        # The first render compiles the renderer's shaders inside an activation, which takes minutes against a
        # cold cache, so both startup and activations get the longer limit.
        simulation = make_simulation(
            context.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
        )
        simulation.create()

        def detect(view: ISimulationView) -> Iterator[None]:
            """Publish the first IMU sample whose specific-force magnitude crosses above the threshold.

            Args:
                view: Activation-scoped view used to read the IMU and publish the event.

            Yields:
                Control after each activation.

            Raises:
                RuntimeError: An IMU sample is invalid or stale.
            """
            # Reactive participants start at time zero, before physics has completed a step.
            yield
            previous_magnitude = 0.0
            fired = False
            while True:
                time_ns = view.current_time
                force = ImuSensor.SPECIFIC_FORCE
                frame = read_output_frames(view, [f"{imu_product}/{force}"]).frames[0]
                if not frame.valid:
                    raise RuntimeError("The IMU has no valid sample.")
                sample_time_ns = frame.end_time
                if sample_time_ns != time_ns:
                    raise RuntimeError(f"Expected an IMU sample at {time_ns}, received {sample_time_ns}.")
                magnitude = float(np.linalg.norm(frame.field().numpy().reshape(-1)))
                # Specific force is near zero in free fall and rises when the ground supports the box.
                if not fired and previous_magnitude <= args.threshold < magnitude:
                    # Only this activation writes, so it alone triggers the camera.
                    view.write(EVENT_PATH, "magnitude", [magnitude])
                    fired = True
                previous_magnitude = magnitude
                yield

        def capture(view: ISimulationView) -> Iterator[None]:
            """Save the camera's frame of the event with the triggering measurement.

            Args:
                view: Activation-scoped view used to read the event and the matching rendered pixels.

            Yields:
                Control at time zero and after each camera publication.

            Raises:
                RuntimeError: The camera frame is invalid or is not at the event time.
            """
            yield
            while True:
                time_ns = view.current_time
                magnitude = float(view.read(EVENT_PATH, "magnitude").numpy()[0])
                # One read takes the frame's validity, time and pixels from the same state.
                frame = read_output_frames(view, [f"{PRODUCT}/LdrColor"]).frames[0]
                if not frame.valid:
                    raise RuntimeError(f"Rendering failed: the color frame is {frame.status.name.lower()}.")
                if frame.end_time != time_ns:
                    raise RuntimeError(f"Expected a color frame at {time_ns} ns, received {frame.end_time} ns.")
                writer.write_frame(0, {"LdrColor": frame.field().numpy()}, backend)
                events.append(
                    {
                        "frame_id": 0,
                        "time_s": time_ns / 1e9,
                        "event": "specific_force",
                        "sources": [IMU_PATH],
                        "values": [magnitude],
                        "unit": "m/s^2",
                    }
                )
                yield

        simulation.attach_participant("physics", make_physics(config), position=1)
        # Physics triggers the IMU after publishing, so SpecificForce uses that completed step at the same time.
        simulation.attach_participant(
            "imu",
            make_participant(
                context=context,
                rate=None,  # attached reactively, triggered by physics
                name="isaacsim.examples.events_imu",
                providers={PROVIDER_TOKEN: make_physics_provider(models=[Imu()])},
            ),
            position=2,
            reactive=True,
            trigger_producers=["physics"],
        )
        simulation.attach_participant(
            "detector", PythonParticipant(detect), position=3, reactive=True, trigger_producers=["imu"]
        )
        # The camera renders only when the detector publishes an event, through a renderer of its own.
        camera = make_participant(
            context=context,
            rate=None,  # attached reactively, triggered by the detector
            name="isaacsim.examples.events_imu.camera",
            host=CAMERA_HOST,
            providers={RENDERER_ID: make_render_provider(RtxConfig())},
        )
        simulation.attach_participant("camera", camera, position=4, reactive=True, trigger_producers=["detector"])
        simulation.attach_participant(
            "capture", PythonParticipant(capture), position=5, reactive=True, trigger_producers=["camera"]
        )
        for step in range(1, round(PHYSICS_HZ * MAX_DURATION_S) + 1):
            simulation.step_to(period.time_at(step))
            if events:
                break
        if not events:
            raise RuntimeError(f"No IMU threshold crossing occurred within {MAX_DURATION_S} s.")
        writer.finalize(backend)
        backend.write("events.jsonl", (json.dumps(events[0]) + "\n").encode())
    finally:
        if simulation is not None:
            simulation.close()
        if context.stage_id != -1:
            context.close()
    print("Wrote the IMU-triggered RGB capture and events.jsonl.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
