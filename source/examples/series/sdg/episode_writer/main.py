# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Record falling objects as LeRobot v2 episodes with RGB video, poses, velocities, and simulation timestamps.

Render a camera sensor through the sensor participant, include whether physics advanced for each sample, and save the
scene so the recorded motion can be replayed.
"""

from __future__ import annotations

import argparse
import json
import tempfile
from pathlib import Path

import isaacsim.physics_engines.physx  # noqa: F401
import numpy as np
from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.lights import DomeLight
from isaacsim.client.prims.physics import ColliderBody, RigidBody
from isaacsim.client.prims.physics_scenes import PhysxScene
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.client.prims.shapes import Cube, Sphere
from isaacsim.client.stage import Stage
from isaacsim.common.system import output_directory
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.rendering.full.rtx import RENDERER_ID, RtxConfig
from isaacsim.sensors.outputs import read_output_frames
from isaacsim.sensors.participant import make_participant
from isaacsim.sensors.rendered import make_render_provider
from isaacsim.simulation import Period, RationalRate, make_simulation
from ovannotators import (
    Backend,
    DiskBackend,
    DiskBackendConfig,
    EpisodeEnvelope,
    GrootActionModality,
    GrootLeRobotV2WriterConfig,
    GrootNormalizationConfig,
    GrootStateModality,
    GrootVideoModality,
    NamedTensor,
    ProfileWriter,
    ProfileWriterRegistry,
    SampleEnvelope,
    StreamDescriptor,
)
from pxr import Gf

FPS = 30
PHYSICS_STEPS_PER_FRAME = 4
RESOLUTION = (480, 320)
BODY_NAMES = ("cube", "sphere")
BODY_PATHS = ("/World/Cube", "/World/Sphere")
BODY_COLORS = ((0.9, 0.25, 0.1), (0.1, 0.35, 0.9))
COMPONENTS = (
    "position.x",
    "position.y",
    "position.z",
    "orientation.x",
    "orientation.y",
    "orientation.z",
    "orientation.w",
    "linear_velocity.x",
    "linear_velocity.y",
    "linear_velocity.z",
    "angular_velocity.x",
    "angular_velocity.y",
    "angular_velocity.z",
)
BODY_UNITS = ("m",) * 3 + ("1",) * 4 + ("m/s",) * 3 + ("rad/s",) * 3
STATE_NAMES = tuple(f"{body}.{component}" for body in BODY_NAMES for component in COMPONENTS)
STATE_UNITS = BODY_UNITS * len(BODY_NAMES)
ACTION_NAMES = ("simulation.running",)
EMBODIMENT = "falling_rigid_objects"
CAMERA_PATH = "/World/Camera"
PRODUCT = "/Render/Product"


def _create_writer() -> ProfileWriter:
    """Configure the episode-aware LeRobot v2 profile with explicit object-state units.

    Returns:
        Writer accepting RGB, object poses and velocities, and a flag indicating whether physics advanced.
    """
    config = GrootLeRobotV2WriterConfig(
        embodiment=EMBODIMENT,
        video_modalities=(GrootVideoModality("front", "camera.front"),),
        state_signal="observation.state",
        state_modalities=tuple(
            GrootStateModality(
                name, index * 13, (index + 1) * 13, STATE_NAMES[index * 13 : (index + 1) * 13], BODY_UNITS
            )
            for index, name in enumerate(BODY_NAMES)
        ),
        action_signal="action",
        action_modalities=(
            GrootActionModality("release", 0, 1, ACTION_NAMES, ("1",), "absolute", "non_eef", "default"),
        ),
        action_horizon=1,
        normalization=GrootNormalizationConfig(
            state=(("cube", "min_max"), ("sphere", "min_max")),
            action=(("release", "min_max"),),
            use_percentiles=False,
            clip_outliers=False,
        ),
        relative_action_policy="disabled",
        fps=FPS,
    )
    return ProfileWriterRegistry.create("groot_lerobot_v2", config)


def _author_scene(context: LocalContext, episode_index: int) -> None:
    """Author a lit drop scene with different initial heights for each episode.

    Args:
        context: Local context in its authoring phase.
        episode_index: Index selecting the initial drop heights.
    """
    context.create()
    Stage(context).define_prim("/World")
    GroundPlane.define(context, "/World/Ground", sizes=12.0)
    cube = Cube.define(context, BODY_PATHS[0], sizes=0.8, colors=[BODY_COLORS[0]])
    cube.set_local_poses(translations=[-0.8, 0.0, 2.0 + 0.4 * episode_index])
    sphere = Sphere.define(context, BODY_PATHS[1], radii=0.35, colors=[BODY_COLORS[1]])
    sphere.set_local_poses(translations=[0.8, 0.0, 2.6 + 0.4 * episode_index])
    ColliderBody.apply(context, list(BODY_PATHS))
    RigidBody.apply(context, list(BODY_PATHS))
    scene = PhysxScene.define(context, "/World/PhysicsScene")
    scene.set_enabled_gpu_dynamics(False)
    scene.set_broadphase_types("MBP")
    DomeLight.define(context, "/World/Light").set_intensities([800.0])
    # A camera sensor at the episode's frame rate.
    sensor = CameraSensor.define(
        context, CAMERA_PATH, product_paths=[PRODUCT], provider=RENDERER_ID, frame_rate=RationalRate(FPS)
    )
    sensor.get_render_products().set_resolutions([list(RESOLUTION)])
    camera = sensor.get_cameras()
    # Keep the full drop visible with the default lens.
    eye = Gf.Vec3d(12.0, 12.0, 12.0)
    view = Gf.Matrix4d().SetLookAt(eye, Gf.Vec3d(0.0), Gf.Vec3d(0.0, 0.0, 1.0))
    orientation = view.GetInverse().ExtractRotationQuat()
    camera.set_local_poses(translations=list(eye), orientations=[*orientation.GetImaginary(), orientation.GetReal()])


def _create_episode(index: int) -> EpisodeEnvelope:
    """Declare RGB, object-state, and action streams whose clock starts at each drop's first frame.

    The camera renders no frame at time zero, so the first sample is at the first frame time, 1 / FPS, which is the
    origin of the episode's ``timestamp``; ``timestamp_ns`` keeps the simulation time.

    Args:
        index: Episode index.

    Returns:
        Episode identity, task, and stream schema.
    """
    return EpisodeEnvelope(
        dataset_id="falling-objects",
        sequence_id=f"drop-{index:03d}",
        episode_id=f"episode-{index:03d}",
        task="Release a cube and sphere and observe them settle on the ground.",
        embodiment=EMBODIMENT,
        source_clock="simulation",
        source_origin_ns=Period(RationalRate(FPS)).time_at(1),
        nominal_rate_hz=FPS,
        streams=(
            StreamDescriptor("camera.front", "rgb", "simulation", FPS, "uint8", (RESOLUTION[1], RESOLUTION[0], 3)),
            StreamDescriptor("observation.state", "state", "simulation", FPS, "float32", (len(STATE_NAMES),)),
            StreamDescriptor("action", "action", "simulation", FPS, "float32", (len(ACTION_NAMES),)),
        ),
    )


def _record_drop(
    context: LocalContext,
    episode: EpisodeEnvelope,
    writer: ProfileWriter,
    backend: Backend,
    max_frames: int,
) -> int:
    """Record RGB, object poses and velocities, and a physics-advance flag at each frame time.

    The camera renders no frame at time zero, so the first sample is the first frame after it, at 1 / FPS. Each sample
    pairs that frame with the state physics published at the frame's time.

    Args:
        context: Local context with the authored episode scene. The drop finalizes it; the caller closes it.
        episode: Metadata for the active episode.
        writer: Episode writer that has already received ``begin_episode``.
        backend: Dataset storage backend.
        max_frames: Maximum captured frames before reporting a failure to settle.

    Returns:
        Number of recorded samples.

    Raises:
        RuntimeError: If physics, rendering, or settling fails.
    """
    simulation = None
    resting_frames = 0
    try:
        # The physics engine and the camera's renderer share the OVStage stage that `finalize()` creates.
        context.finalize()
        physics_config = PhysicsConfig()
        physics_config.rate = RationalRate(FPS * PHYSICS_STEPS_PER_FRAME)
        frame_rate = RationalRate(FPS)
        frames = Period(frame_rate)
        simulation = make_simulation(
            context.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
        )
        simulation.create()
        # The camera reads transforms once per frame, so physics publishes at the frame rate.
        simulation.attach_participant("physics", make_physics(physics_config), position=1, output_rate=frame_rate)
        # After physics, the camera renders the pose of each frame time through a renderer of its own.
        camera = make_participant(
            context=context,
            rate=frame_rate,
            name="isaacsim.examples.episode_writer.camera",
            providers={RENDERER_ID: make_render_provider(RtxConfig())},
        )
        simulation.attach_participant("camera", camera, position=2)
        # Initialize physics and publish its time-zero state, so the bodies read the engine's state from then on.
        simulation.step(1)
        bodies = RigidBody(context, list(BODY_PATHS))
        for frame_id in range(max_frames):
            time_ns = frames.time_at(frame_id + 1)
            simulation.step_to(time_ns)
            positions, orientations = bodies.get_world_poses()
            linear, angular = bodies.get_velocities()
            position_values = positions.numpy()
            linear_values = linear.numpy()
            angular_values = angular.numpy()
            state = np.concatenate((position_values, orientations.numpy(), linear_values, angular_values), axis=1)
            # One read takes the frame's validity, time and pixels from the same state.
            frame = read_output_frames(context, [f"{PRODUCT}/LdrColor"]).frames[0]
            if not frame.valid:
                raise RuntimeError(f"Rendering failed: the frame is {frame.status.name.lower()}.")
            if frame.end_time != time_ns:
                raise RuntimeError(f"Expected a frame at {time_ns} ns, received one at {frame.end_time} ns.")
            # Copy the RGB channels so buffered video frames outlive the published output.
            pixels = frame.field().numpy()[..., :3].copy()
            writer.write_sample(
                SampleEnvelope(
                    episode_id=episode.episode_id,
                    sample_id=f"{episode.episode_id}-{frame_id:04d}",
                    frame_id=frame_id,
                    timestamp_ns=time_ns,
                    observations={
                        "camera.front": NamedTensor(pixels, representation="rgb8", coordinate_frame="front"),
                        "observation.state": NamedTensor(
                            state.reshape(-1).astype(np.float32),
                            STATE_NAMES,
                            STATE_UNITS,
                            "world_pose_xyzw_and_twist",
                            "world",
                        ),
                    },
                    # Every sample follows physics steps: the first frame is one frame time after the release.
                    policy_signals={
                        "action": NamedTensor(np.array([1.0], dtype=np.float32), ACTION_NAMES, ("1",), "absolute"),
                    },
                ),
                backend,
            )
            settled = (
                frame_id >= FPS
                and np.all(position_values[:, 2] < 0.5)
                and np.all(np.linalg.norm(linear_values, axis=1) < 0.02)
                and np.all(np.linalg.norm(angular_values, axis=1) < 0.05)
            )
            resting_frames = resting_frames + 1 if settled else 0
            if resting_frames >= 8:
                print(f"{episode.episode_id}: recorded {frame_id + 1} samples; all objects settled.")
                return frame_id + 1
    finally:
        if simulation is not None:
            simulation.close()
    raise RuntimeError(f"All objects must settle within {max_frames} capture frames.")


def _positive_int(value: str) -> int:
    """Parse a positive command-line count.

    Args:
        value: Command-line value.

    Returns:
        Positive count.

    Raises:
        argparse.ArgumentTypeError: If the count is not positive.
    """
    count = int(value)
    if count <= 0:
        raise argparse.ArgumentTypeError("The count must be positive.")
    return count


def main() -> None:
    """Run the example in a dedicated output directory."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--num-episodes", type=_positive_int, default=2, help="Number of recorded drops.")
    parser.add_argument("--max-frames", type=_positive_int, default=120, help="Maximum frames per drop before failing.")
    parser.add_argument(
        "--output", type=Path, default=None, help="Recording directory. Defaults to a new temporary one."
    )
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Delete all files in this example's output directory before writing. No backup is made.",
    )
    args = parser.parse_args()
    destination = args.output or Path(tempfile.mkdtemp(prefix="episode_writer_"))
    try:
        with output_directory(destination, owner="sdg.episode_writer", overwrite=args.overwrite) as output:
            _write(output, args)
    except FileExistsError as error:
        parser.error(str(error))
    print(f"Output directory: {destination.resolve()}")


def _write(output: Path, args: argparse.Namespace) -> None:
    """Write drop episodes as RGB video and object-state samples, and export the scene for pose replay.

    Args:
        output: Directory for this run.
        args: Parsed example options.

    Raises:
        RuntimeError: The episode dataset fails serialization or structural validation.
    """
    backend = DiskBackend(DiskBackendConfig(root_dir=output / "dataset"))
    replay_backend = DiskBackend(DiskBackendConfig(root_dir=output / "replay"))
    writer = _create_writer()

    for index in range(args.num_episodes):
        context = make_local_context()
        try:
            _author_scene(context, index)
            # Export the USD scene so replay can restore the geometry, camera, and lighting before applying poses.
            replay_backend.write(f"episode_{index:06d}.usda", context.export_to_string().encode())
            episode = _create_episode(index)
            writer.begin_episode(episode, backend)
            _record_drop(context, episode, writer, backend, args.max_frames)
            writer.end_episode(backend)
        finally:
            if context.stage_id != -1:
                context.close()
    writer.finalize(backend)
    result = writer.validate(backend)
    if result.serialization != "passed" or result.structural != "passed":
        raise RuntimeError(f"Episode dataset validation failed: {result.messages}")

    info = json.loads(backend.read("meta/info.json"))
    replay = {
        "version": 1,
        "dataset_path": "dataset",
        "fps": info["fps"],
        "render_product": PRODUCT,
        "bodies": [{"name": name, "prim_path": path} for name, path in zip(BODY_NAMES, BODY_PATHS, strict=True)],
        "episodes": [
            {
                "episode_index": index,
                "scene": f"replay/episode_{index:06d}.usda",
                "data": "dataset/"
                + info["data_path"].format(episode_chunk=index // info["chunks_size"], episode_index=index),
                "video": "dataset/"
                + info["video_path"].format(
                    episode_chunk=index // info["chunks_size"],
                    episode_index=index,
                    video_key="observation.images.front",
                ),
            }
            for index in range(args.num_episodes)
        ],
    }
    replay_backend.write("manifest.json", json.dumps(replay, indent=2).encode())
    print(f"Wrote {args.num_episodes} falling-object episodes.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
