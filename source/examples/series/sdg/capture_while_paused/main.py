# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Capture temporary color variants while physics is paused during a cube drop."""

from __future__ import annotations

import argparse
import json
import tempfile
from contextlib import ExitStack
from pathlib import Path

import isaacsim.physics_engines.physx  # noqa: F401
import numpy as np
import ovrtx
from isaacsim.client.prims import Camera
from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.lights import DomeLight
from isaacsim.client.prims.physics import ColliderBody, RigidBody
from isaacsim.client.prims.physics_scenes import PhysxScene
from isaacsim.client.prims.render import RenderProduct
from isaacsim.client.prims.shapes import Cube
from isaacsim.client.stage import Stage
from isaacsim.common.system import output_directory
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.physics.manager import PhysicsConfig, create_entity, make_physics
from isaacsim.simulation import Period, RationalRate, Simulation, make_simulation
from isaacsim.usd.ovstage import borrow_stage
from ovannotators import BasicWriter, BasicWriterConfig, DiskBackend, DiskBackendConfig, OvrtxOutput
from pxr import Gf

CUBE = "/World/Cube"
CAMERA = "/World/Camera"
PRODUCT = "/Render/Product"
BODY_COLOR = (0.85, 0.12, 0.08)
COLORS = (BODY_COLOR, (0.10, 0.75, 0.18), (0.10, 0.25, 0.85))
PHYSICS_HZ = 120
MIDAIR_STEP = 36
MAX_STEPS = 2 * PHYSICS_HZ


def _author_scene(context: LocalContext) -> Cube:
    """Author the scene to copy into the simulation stage."""
    Stage(context).define_prim("/World")
    GroundPlane.define(context, "/World/Ground", sizes=8.0)
    DomeLight.define(context, "/World/Light").set_intensities([800.0])
    cube = Cube.define(context, CUBE, sizes=0.4, colors=[BODY_COLOR])
    cube.set_local_poses(translations=[0.0, 0.0, 1.5])

    camera = Camera.define(context, CAMERA)
    eye = Gf.Vec3d(3.2, -5.76, 3.35)
    view = Gf.Matrix4d().SetLookAt(eye, Gf.Vec3d(0.0, 0.0, 0.85), Gf.Vec3d(0.0, 0.0, 1.0))
    orientation = view.GetInverse().ExtractRotationQuat()
    camera.set_local_poses(translations=list(eye), orientations=[*orientation.GetImaginary(), orientation.GetReal()])
    product = RenderProduct.define(context, PRODUCT, source_names=["LdrColor"])
    product.set_resolutions([640, 480])
    product.set_camera_paths(CAMERA)
    return cube


def _step_until_contact(simulation: Simulation, period: Period) -> float:
    """Step physics from the current checkpoint until the cube first touches the floor.

    Args:
        simulation: Simulation paused before floor contact.
        period: Physics step period.

    Returns:
        The net contact force on the cube in newtons at the first contact step.

    Raises:
        RuntimeError: If the cube does not contact the floor by the step limit.
    """
    contacts = create_entity("physx", "rigid-contact", [CUBE])
    next_step = period.index_at_or_after(simulation.inspect_timing().current_time + 1)
    for step in range(next_step, MAX_STEPS + 1):
        simulation.step_to(period.time_at(step))
        force = float(np.linalg.norm(contacts.get_data("net-contact-forces").numpy()))
        if force > 0.01:
            return force
    raise RuntimeError(f"The cube did not reach the floor by simulation time {period.time_at(MAX_STEPS) / 1e9:g} s.")


def _read_body_state(body: RigidBody) -> dict[str, list[float]]:
    """Read the world pose and velocities of one rigid body as capture record fields."""
    positions, orientations = body.get_world_poses()
    linear_velocities, angular_velocities = body.get_velocities()
    return {
        "cube_position": positions.numpy()[0].tolist(),
        "cube_orientation_xyzw": orientations.numpy()[0].tolist(),
        "cube_linear_velocity": linear_velocities.numpy()[0].tolist(),
        "cube_angular_velocity": angular_velocities.numpy()[0].tolist(),
    }


def _write_rgb(
    renderer: ovrtx.Renderer, ordinal: int, writer: BasicWriter, backend: DiskBackend, frame_id: int
) -> None:
    """Render and save one independent RGB image at renderer time zero.

    The frame buffers belong to the renderer. They are released when this function returns.

    Args:
        renderer: Renderer attached to the separate render stage.
        ordinal: Committed render stage revision to capture.
        writer: Writer configured to save RGB images.
        backend: Writer destination.
        frame_id: Unique dataset frame identifier.

    Raises:
        RuntimeError: If OVRTX does not return exactly one frame at time zero.
    """
    renderer.clear_history([PRODUCT], first_frame_quality=True)
    result = renderer.step(render_products={PRODUCT}, delta_time=0.0, ordinal=ordinal)
    frames = result[PRODUCT].frames
    if len(frames) != 1 or frames[0].start_time != 0.0 or frames[0].end_time != 0.0:
        raise RuntimeError(f"Expected one zero-duration RGB frame for capture {frame_id}.")
    pixels = OvrtxOutput().extract(frames[0], "LdrColor", device="cpu")
    writer.write_frame(frame_id, {"LdrColor": pixels}, backend)


def main() -> None:
    """Run the example in a dedicated output directory."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, help="Dataset directory. Defaults to a new temporary directory.")
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Delete all files in this example's output directory before writing. No backup is made.",
    )
    args = parser.parse_args()
    destination = args.output or Path(tempfile.mkdtemp(prefix="capture_while_paused_"))
    try:
        with output_directory(destination, owner="sdg.capture_while_paused", overwrite=args.overwrite) as output:
            _write(output)
    except FileExistsError as error:
        parser.error(str(error))
    print(f"Output directory: {destination.resolve()}")


def _write(output: Path) -> None:
    """Save the original appearance and color variants at each frozen simulation checkpoint.

    Args:
        output: Directory for this run.

    Raises:
        RuntimeError: If the cube does not contact the floor by the step limit, a capture does not return one
            zero-duration frame, or capture changes the simulation time or the rigid-body state.
    """
    backend = DiskBackend(DiskBackendConfig(root_dir=output))
    writer = BasicWriter(BasicWriterConfig(render_vars=["LdrColor"]))
    captures = []

    with ExitStack() as cleanup:
        render_context = make_local_context()
        render_context.create()
        cleanup.callback(render_context.close)
        render_cube = _author_scene(render_context)
        physics_context = make_local_context()
        physics_context.create_from_string(render_context.export_to_string())
        cleanup.callback(physics_context.close)

        # Only the simulation stage receives the dynamic body and contact reporting.
        ColliderBody.apply(physics_context, CUBE)
        body = RigidBody.apply(physics_context, CUBE)
        physics_context.apply_api(CUBE, "PhysxContactReportAPI")
        physics_context.write(CUBE, "physxContactReport:threshold", [0.0])
        scene = PhysxScene.define(physics_context, "/World/PhysicsScene")
        scene.set_enabled_gpu_dynamics(False)
        scene.set_broadphase_types("MBP")
        physics_context.finalize()
        render_context.finalize()

        simulation = make_simulation(physics_context.stage_id)
        simulation.create()
        cleanup.callback(simulation.close)
        config = PhysicsConfig()
        config.rate = RationalRate(PHYSICS_HZ)
        simulation.attach_participant("physics", make_physics(config), position=1)
        period = Period(config.rate)

        render_stage = borrow_stage(render_context.stage_pointer)
        renderer = ovrtx.Renderer()
        cleanup.callback(renderer.destroy)
        renderer.attach_ovstage(render_stage)
        cleanup.callback(renderer.detach_ovstage)

        def capture_batch(checkpoint: str, contact_force: float | None = None) -> None:
            """Render the cube in each color at its current simulated pose.

            Args:
                checkpoint: Checkpoint name to record.
                contact_force: Net contact force in newtons, or ``None`` before contact.

            Raises:
                RuntimeError: If capture changes the simulation time or the rigid-body state.
            """
            time_ns = simulation.inspect_timing().current_time
            state = _read_body_state(body)
            render_cube.set_world_poses(positions=state["cube_position"], orientations=state["cube_orientation_xyzw"])
            for color in COLORS:
                render_cube.set_display_colors([color])
                with render_stage.get_attribute_write_floor() as query:
                    ordinal = query.fetch()
                frame_id = len(captures)
                _write_rgb(renderer, ordinal, writer, backend, frame_id)
                captures.append(
                    {
                        "frame_id": frame_id,
                        "checkpoint": checkpoint,
                        "simulation_time_s": time_ns / 1e9,
                        **state,
                        "cube_color": color,
                        "contact_force_n": contact_force,
                    }
                )
            if simulation.inspect_timing().current_time != time_ns or _read_body_state(body) != state:
                raise RuntimeError(f"Capture changed the live simulation at the {checkpoint} checkpoint.")

        # Capture the authored pose before the first step initializes the physics engine.
        capture_batch("initial")
        simulation.step_to(period.time_at(MIDAIR_STEP))
        capture_batch("midair")
        capture_batch("floor_contact", _step_until_contact(simulation, period))
        writer.finalize(backend)

    backend.write("captures.jsonl", "".join(json.dumps(capture) + "\n" for capture in captures).encode("utf-8"))
    checkpoint_count = len({capture["checkpoint"] for capture in captures})
    print(f"Saved {len(captures)} RGB captures across {checkpoint_count} paused checkpoints.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
