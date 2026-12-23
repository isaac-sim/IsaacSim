# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Load the scene saved by ``episode_writer`` and apply recorded object positions and orientations in timestamp order.

Render these poses with a camera sensor, without running physics, and save the replay as RGB images and a video.
"""

from __future__ import annotations

import argparse
import json
import tempfile
from pathlib import Path

import numpy as np
import pyarrow.parquet as pq
from isaacsim.client.prims import Xform
from isaacsim.client.prims.render import RenderProduct
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.common.system import output_directory
from isaacsim.context.local import make_local_context
from isaacsim.sensors.outputs import read_output_frames
from isaacsim.sensors.participant import make_participant
from isaacsim.sensors.rendered import make_render_provider
from isaacsim.simulation import Period, RationalRate, make_simulation
from ovannotators import BasicWriter, BasicWriterConfig, DiskBackend, DiskBackendConfig


def _load_episode(recording: Path, episode_index: int) -> tuple[dict, dict, list[str], list[dict]]:
    """Load the replay manifest, named state features, and timestamped samples from the episode Parquet file.

    Args:
        recording: Output root from the episode-recording example.
        episode_index: Recorded episode index to select.

    Returns:
        Replay manifest, selected episode, state feature names, and sample rows.

    Raises:
        ValueError: If replay metadata or source samples are invalid.
    """
    manifest_path = recording / "replay/manifest.json"
    if not manifest_path.is_file():
        raise ValueError(f"{manifest_path} is missing. Pass an output directory from sdg.episode_writer.")
    manifest = json.loads(manifest_path.read_text())
    if manifest["version"] != 1 or manifest["fps"] <= 0 or not manifest["bodies"]:
        raise ValueError("Unsupported replay manifest or invalid camera/body configuration.")
    episodes = [episode for episode in manifest["episodes"] if episode["episode_index"] == episode_index]
    if len(episodes) != 1:
        raise ValueError(f"Episode index {episode_index} must identify exactly one recorded episode.")
    episode = episodes[0]
    info = json.loads((recording / manifest["dataset_path"] / "meta/info.json").read_text())
    features = info["features"]["observation.state"]["names"]
    rows = pq.read_table(recording / episode["data"]).to_pylist()
    if not rows or [row["frame_index"] for row in rows] != list(range(len(rows))):
        raise ValueError("An episode must contain contiguous, zero-based samples.")
    if any(row["episode_index"] != episode_index for row in rows):
        raise ValueError("The selected data file contains samples from another episode.")
    # The camera renders at the episode's frame rate after time zero, so each sample must be one of its frame times.
    period = Period(RationalRate(manifest["fps"]))
    times = [row["timestamp_ns"] for row in rows]
    if any(current <= previous for previous, current in zip(times, times[1:], strict=False)):
        raise ValueError("Recorded timestamps must be strictly increasing.")
    if any(time <= 0 or period.time_at(round(time * manifest["fps"] / 1e9)) != time for time in times):
        raise ValueError(f"Recorded timestamps must be frame times of the episode's {manifest['fps']} fps after zero.")
    for row in rows:
        state = np.asarray(row["observation.state"], dtype=np.float32)
        if state.shape != (len(features),) or not np.isfinite(state).all():
            raise ValueError("The recorded state must contain one finite value per named feature.")
        row["observation.state"] = state

    return manifest, episode, features, rows


def main() -> None:
    """Run the example in a dedicated output directory."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recording", type=Path, required=True, help="Output directory from sdg.episode_writer.")
    parser.add_argument("--episode", type=int, default=0, help="Recorded episode index to replay.")
    parser.add_argument("--output", type=Path, default=None, help="Replay directory. Defaults to a new temporary one.")
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Delete all files in this example's output directory before writing. No backup is made.",
    )
    args = parser.parse_args()
    recording = args.recording.resolve()
    if args.output is not None:
        output_root = args.output.resolve()
        # A bind mount can give the same directory two different absolute paths.
        if recording.is_relative_to(output_root) or (
            output_root.is_dir()
            and recording.is_dir()
            and any(output_root.samefile(path) for path in (recording, *recording.parents))
        ):
            parser.error("Choose an --output directory that does not contain the recording.")
    try:
        replay = _load_episode(recording, args.episode)
        scene = (recording / replay[1]["scene"]).read_text()
    except (ValueError, OSError) as error:
        parser.error(str(error))
    destination = args.output or Path(tempfile.mkdtemp(prefix="episode_replay_"))
    try:
        with output_directory(destination, owner="sdg.episode_replay", overwrite=args.overwrite) as output:
            _write(output, scene, replay)
    except FileExistsError as error:
        parser.error(str(error))
    print(f"Output directory: {destination.resolve()}")


def _write(output: Path, scene: str, replay: tuple[dict, dict, list[str], list[dict]]) -> None:
    """Load a captured scene and render its saved poses without advancing physics.

    Args:
        output: Directory for this run.
        scene: Text of the saved scene.
        replay: Manifest, selected episode, state feature names and samples from the recording.

    Raises:
        ValueError: A required position or orientation feature is missing.
        RuntimeError: The camera returns an invalid or mistimed replay frame.
    """
    # Import the renderer library before creating a stage so its schemas are registered.
    from isaacsim.rendering.full.rtx import RENDERER_ID, RtxConfig

    manifest, episode, features, rows = replay
    backend = DiskBackend(DiskBackendConfig(root_dir=output))
    writer = BasicWriter(BasicWriterConfig(render_vars=["LdrColor"], video=True, video_fps=manifest["fps"]))
    product = manifest["render_product"]
    rate = RationalRate(manifest["fps"])
    position_columns = [
        [features.index(f"{body['name']}.position.{axis}") for axis in "xyz"] for body in manifest["bodies"]
    ]
    orientation_columns = [
        [features.index(f"{body['name']}.orientation.{axis}") for axis in "xyzw"] for body in manifest["bodies"]
    ]
    context = make_local_context()
    simulation = objects = None
    try:
        context.create_from_string(scene)
        # The recorded camera, already in the scene, wrapped as a camera sensor at the episode's frame rate.
        camera_path = RenderProduct(context, product).get_camera_paths()[0]
        context.apply_api(camera_path, "OmniSensorAPI")
        camera = CameraSensor(context, camera_path, product_paths=[product])
        camera.set_frame_rates(rate)
        camera.get_render_products().set_publication(provider=RENDERER_ID)
        context.finalize()
        objects = Xform(context, [body["prim_path"] for body in manifest["bodies"]])

        # The first render compiles the renderer's shaders inside an activation, which takes minutes against a
        # cold cache, so both startup and activations get the longer limit.
        simulation = make_simulation(
            context.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
        )
        simulation.create()
        # The camera renders at each frame time, through a renderer of its own.
        camera = make_participant(
            context=context,
            rate=rate,
            name="isaacsim.examples.episode_replay.camera",
            providers={RENDERER_ID: make_render_provider(RtxConfig())},
        )
        simulation.attach_participant("camera", camera, position=1)
        simulation.step(1)
        for row in rows:
            state = row["observation.state"]
            # The saved state supplies the world poses, so replay starts no physics engine. The poses are written
            # between steps, so the camera renders them at the sample's recorded time.
            objects.set_world_poses(positions=state[position_columns], orientations=state[orientation_columns])
            simulation.step_to(row["timestamp_ns"])
            # One read takes the frame's validity, time and pixels from the same state.
            frame = read_output_frames(context, [f"{product}/LdrColor"]).frames[0]
            if not frame.valid:
                raise RuntimeError(f"Rendering failed: the replay frame is {frame.status.name.lower()}.")
            if frame.end_time != row["timestamp_ns"]:
                raise RuntimeError(f"Expected a frame at {row['timestamp_ns']} ns, not at {frame.end_time} ns.")
            writer.write_frame(row["frame_index"], {"LdrColor": frame.field().numpy()}, backend)
        writer.finalize(backend)
    finally:
        objects = None
        if simulation is not None:
            simulation.close()
        if context.stage_id != -1:
            context.close()

    playback = {
        "mode": "recorded_world_poses",
        "source_episode": episode["episode_index"],
        "fps": manifest["fps"],
        "samples": [{"frame_index": row["frame_index"], "timestamp_ns": row["timestamp_ns"]} for row in rows],
    }
    backend.write("playback.json", json.dumps(playback, indent=2).encode())
    print(f"Replayed episode {episode['episode_index']}: {len(rows)} recorded samples.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
