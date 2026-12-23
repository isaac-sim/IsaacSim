# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""After advancing physics, cast upward rays from the ground at sensor sampling times to measure object distances.

Capture RGB and object annotations when an object enters the near range, and record the triggering distance. Allow
another capture only after the ray misses or the distance exceeds the threshold plus the hysteresis margin.
"""

from __future__ import annotations

import argparse
import json
import math
import tempfile
from collections.abc import Iterator
from pathlib import Path
from typing import Any

import isaacsim.physics_engines.physx  # noqa: F401
from isaacsim.client.prims import Camera
from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.lights import DomeLight
from isaacsim.client.prims.physics import ColliderBody, RigidBody
from isaacsim.client.prims.physics_scenes import PhysxScene
from isaacsim.client.prims.render import RenderProduct
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.client.prims.shapes import Cube, Sphere
from isaacsim.client.stage import Stage
from isaacsim.client.utils.semantics import add_labels
from isaacsim.common.interfaces import ISimulationView
from isaacsim.common.system import output_directory
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.physics.manager import PhysicsConfig, make_physics, raycast_closest
from isaacsim.physics.registration import Float3
from isaacsim.rendering.full.rtx import RENDERER_ID, RtxConfig
from isaacsim.sensors.outputs import SIMPLE_FIELD, OutputSelection, read_output_frames
from isaacsim.sensors.participant import make_participant
from isaacsim.sensors.rendered import make_render_provider
from isaacsim.simulation import Period, PythonParticipant, RationalRate, make_simulation
from ovannotators import BasicWriter, BasicWriterConfig, DiskBackend, DiskBackendConfig
from pxr import Gf

PHYSICS_HZ = 120
DURATION_S = 2.0
CAMERA_PATH = "/World/Camera"
PRODUCT = "/Render/Product"
RENDER_VARS = ["LdrColor", "SemanticBoundingBox2DTight", "SemanticIdMap"]
# The fields of the composite outputs. The sensor participant publishes each field of a composite output on its own.
COMPOSITE_FIELDS = {
    "SemanticBoundingBox2DTight": ["id", "semantic_id", "extent", "valid_count"],
    "SemanticIdMap": ["id", "label_offsets", "label_data"],
}
EVENT_PATH = "/World/CaptureEvent"
# Each sensor sits on the ground below one object and casts its ray upward.
SENSOR_ORIGINS = (Float3(-0.8, 0.0, 0.05), Float3(0.8, 0.0, 0.05))
SENSOR_RANGE_M = 5.0


def _author_scene(context: LocalContext) -> None:
    """Author a labelled cube and sphere above a ground plane.

    Args:
        context: Local context in its authoring phase.
    """
    context.create()
    Stage(context).define_prim("/World")
    Stage(context).define_prim(EVENT_PATH)
    GroundPlane.define(context, "/World/Ground", sizes=12.0)
    cube = Cube.define(context, "/World/Cube", sizes=0.8, colors=[(0.9, 0.25, 0.1)])
    cube.set_local_poses(translations=[-0.8, 0.0, 2.0])
    sphere = Sphere.define(context, "/World/Sphere", radii=0.35, colors=[(0.1, 0.35, 0.9)])
    sphere.set_local_poses(translations=[0.8, 0.0, 2.6])
    for path, label in (("/World/Cube", "cube"), ("/World/Sphere", "sphere")):
        ColliderBody.apply(context, path)
        RigidBody.apply(context, path)
        add_labels(context, path, labels=label)
    scene = PhysxScene.define(context, "/World/PhysicsScene")
    scene.set_enabled_gpu_dynamics(False)
    scene.set_broadphase_types("MBP")
    DomeLight.define(context, "/World/Light").set_intensities([800.0])
    camera = Camera.define(context, CAMERA_PATH)
    # CameraSensor.define authors only the camera outputs it catalogs, not these annotator RenderVars, so the camera
    # and its product are authored here, and wrapped as a camera sensor for its frame rate.
    context.apply_api(CAMERA_PATH, "OmniSensorAPI")
    # Keep the falling objects visible with the default lens.
    eye = Gf.Vec3d(12.0, 12.0, 12.0)
    view = Gf.Matrix4d().SetLookAt(eye, Gf.Vec3d(0.0), Gf.Vec3d(0.0, 0.0, 1.0))
    orientation = view.GetInverse().ExtractRotationQuat()
    camera.set_local_poses(translations=list(eye), orientations=[*orientation.GetImaginary(), orientation.GetReal()])
    product = RenderProduct.define(context, PRODUCT, source_names=RENDER_VARS)
    product.set_resolutions([640, 480])
    product.set_camera_paths(CAMERA_PATH)
    product.set_publication(provider=RENDERER_ID)
    # The camera samples at the physics rate, so every physics step is a sample time.
    CameraSensor(context, CAMERA_PATH, product_paths=[PRODUCT]).set_frame_rates(RationalRate(PHYSICS_HZ))


def _writer_inputs(view: ISimulationView) -> dict[str, Any]:
    """Read the product's frame of each RenderVar in the form BasicWriter takes.

    A simple output is its array. A composite output is its named tensors, the form ``OvrtxOutput`` returns without
    decoding, which BasicWriter decodes.

    Args:
        view: Activation-scoped view of the participant that reads the frame.

    Returns:
        The frame's RenderVars by source name.

    Raises:
        RuntimeError: A RenderVar has no valid frame at the activation time.
    """
    selections = [
        OutputSelection(f"{PRODUCT}/{name}", COMPOSITE_FIELDS.get(name, [SIMPLE_FIELD])) for name in RENDER_VARS
    ]
    inputs: dict[str, Any] = {}
    # One read takes every RenderVar's validity, time and values from the same state.
    for name, frame in zip(RENDER_VARS, read_output_frames(view, selections).frames, strict=True):
        if not frame.valid:
            raise RuntimeError(f"Rendering failed: {name} is {frame.status.name.lower()}.")
        if frame.end_time != view.current_time:
            raise RuntimeError(f"Expected {name} at {view.current_time} ns, received a frame at {frame.end_time} ns.")
        if name in COMPOSITE_FIELDS:
            inputs[name] = {"tensors": {field: frame.field(field).numpy() for field in COMPOSITE_FIELDS[name]}}
        else:
            inputs[name] = frame.field().numpy()
    return inputs


def main() -> None:
    """Run the example in a dedicated output directory."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sensor-hz", type=int, default=30, help="Sensor sampling rate. Must divide 120.")
    parser.add_argument("--threshold", type=float, default=0.6, help="Near-range threshold in metres.")
    parser.add_argument("--hysteresis", type=float, default=0.1, help="Rearming margin in metres.")
    parser.add_argument("--output", type=Path, default=None, help="Dataset directory. Defaults to a new temporary one.")
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Delete all files in this example's output directory before writing. No backup is made.",
    )
    args = parser.parse_args()
    if args.sensor_hz <= 0 or PHYSICS_HZ % args.sensor_hz:
        parser.error("--sensor-hz must be a positive integer divisor of 120.")
    if any(not math.isfinite(value) or value <= 0 for value in (args.threshold, args.hysteresis)):
        parser.error("--threshold and --hysteresis must be finite and positive.")
    destination = args.output or Path(tempfile.mkdtemp(prefix="events_proximity_"))
    try:
        with output_directory(destination, owner="sdg.events_proximity", overwrite=args.overwrite) as output:
            _write(output, args)
    except FileExistsError as error:
        parser.error(str(error))
    print(f"Output directory: {destination.resolve()}")


def _write(output: Path, args: argparse.Namespace) -> None:
    """Sample raycast distances after physics and save RGB, 2D boxes, and labels on near-range entry.

    Args:
        output: Directory for this run.
        args: Parsed example options.

    Raises:
        RuntimeError: No proximity events occur within the capture duration.
    """
    sample_interval = PHYSICS_HZ // args.sensor_hz
    backend = DiskBackend(DiskBackendConfig(root_dir=output))
    writer = BasicWriter(BasicWriterConfig(render_vars=RENDER_VARS))

    context = make_local_context()
    simulation = None
    events: list[dict] = []
    pending: list[dict] = []
    try:
        _author_scene(context)
        # The physics engine and the camera's renderer share the OVStage stage that `finalize()` creates.
        context.finalize()
        rate = RationalRate(PHYSICS_HZ)
        physics_config = PhysicsConfig()
        physics_config.rate = rate
        period = Period(rate)
        simulation = make_simulation(
            context.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
        )
        simulation.create()

        def detect(view: ISimulationView) -> Iterator[None]:
            """Sample the range sensors at their rate and publish a capture event on near-range entry.

            Args:
                view: Activation-scoped view used to publish the event.

            Yields:
                Control after each activation.
            """
            armed = [True] * len(SENSOR_ORIGINS)
            # Time zero publishes the initial state; later activations each follow one physics step.
            yield
            physics_step = 0
            while True:
                physics_step += 1
                triggered = []
                if physics_step % sample_interval == 0:
                    # Trigger at or below the threshold; rearm on a missed ray or a distance above the hysteresis.
                    for index, origin in enumerate(SENSOR_ORIGINS):
                        has_hit, hit = raycast_closest(origin, Float3(0.0, 0.0, 1.0), SENSOR_RANGE_M, False)
                        if not has_hit or hit.distance > args.threshold + args.hysteresis:
                            armed[index] = True
                        elif armed[index] and hit.distance <= args.threshold:
                            armed[index] = False
                            triggered.append((f"range_sensor_{index}", hit.distance))
                if triggered:
                    pending.append(
                        {
                            "time_s": round(view.current_time / 1e9, 4),
                            "event": "proximity",
                            "sources": [name for name, _ in triggered],
                            "values": [round(distance, 3) for _, distance in triggered],
                            "unit": "m",
                        }
                    )
                    # Only an activation that writes triggers the camera.
                    view.write(EVENT_PATH, "count", [len(pending)])
                yield

        def capture(view: ISimulationView) -> Iterator[None]:
            """Write the camera's RGB, 2D boxes, and labels of each event, and record the event.

            Args:
                view: Activation-scoped view used to read the rendered frame.

            Yields:
                Control at time zero and after each camera publication.
            """
            yield
            while True:
                writer.write_frame(len(events), _writer_inputs(view), backend)
                event = {"frame_id": len(events), **pending[len(events)]}
                events.append(event)
                print(
                    f"Capture {event['frame_id']} at {event['time_s']:.3f} s: {', '.join(event['sources'])} in range."
                )
                yield

        simulation.attach_participant("physics", make_physics(physics_config), position=1)
        simulation.attach_participant("detector", PythonParticipant(detect, rate=rate), position=2)
        # The camera renders only when the detector publishes an event, through a renderer of its own.
        camera = make_participant(
            context=context,
            rate=None,  # attached reactively, triggered by the detector
            name="isaacsim.examples.events_proximity.camera",
            providers={RENDERER_ID: make_render_provider(RtxConfig())},
        )
        simulation.attach_participant("camera", camera, position=3, reactive=True, trigger_producers=["detector"])
        simulation.attach_participant(
            "capture", PythonParticipant(capture), position=4, reactive=True, trigger_producers=["camera"]
        )
        simulation.step_to(period.time_at(round(PHYSICS_HZ * DURATION_S)))
        if not events:
            raise RuntimeError(f"No sensor events occurred within {DURATION_S} s.")
        writer.finalize(backend)
        backend.write("events.jsonl", "".join(json.dumps(event) + "\n" for event in events).encode())
    finally:
        if simulation is not None:
            simulation.close()
        if context.stage_id != -1:
            context.close()
    print(f"Wrote {len(events)} annotated captures and events.jsonl.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
