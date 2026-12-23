# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test standalone pose playback and optionally compare it with real recorded videos."""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import av
import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
from PIL import Image


def _create_fixture(root: Path) -> None:
    """Write a small scene and saved trajectories without importing the recorder.

    Args:
        root: Temporary recording bundle directory.
    """
    from isaacsim.client.prims import Camera
    from isaacsim.client.prims.lights import DomeLight
    from isaacsim.client.prims.render import RenderProduct, RenderVar
    from isaacsim.client.prims.shapes import Cube, Sphere
    from isaacsim.client.stage import Stage
    from isaacsim.context.local import make_local_context
    from pxr import Gf

    context = make_local_context()
    context.create()
    try:
        Stage(context).define_prim("/World")
        Cube.define(context, "/World/Cube", sizes=0.8, colors=[[0.9, 0.25, 0.1]])
        Sphere.define(context, "/World/Sphere", radii=0.35, colors=[[0.1, 0.35, 0.9]])
        Cube.define(context, "/World/Ground", sizes=1.0).set_local_scales([12.0, 12.0, 0.1])
        DomeLight.define(context, "/World/Light").set_intensities([800.0])
        camera = Camera.define(context, "/World/Camera")
        eye = Gf.Vec3d(12.0, 12.0, 12.0)
        view = Gf.Matrix4d().SetLookAt(eye, Gf.Vec3d(0.0), Gf.Vec3d(0.0, 0.0, 1.0))
        orientation = view.GetInverse().ExtractRotationQuat()
        camera.set_local_poses(
            translations=list(eye), orientations=[*orientation.GetImaginary(), orientation.GetReal()]
        )
        product = RenderProduct.define(context, "/Render/Product", source_names=["LdrColor"])
        product.set_resolutions([480, 320])
        product.set_camera_paths("/World/Camera")
        RenderVar(context, "/Render/Product/LdrColor").set_data_types("color4f")
        scene_text = context.export_to_string()
    finally:
        context.close()
    components = (
        "position.x",
        "position.y",
        "position.z",
        "orientation.x",
        "orientation.y",
        "orientation.z",
        "orientation.w",
    )
    features = [f"{body}.{component}" for body in ("cube", "sphere") for component in components]
    metadata = root / "dataset/meta"
    metadata.mkdir(parents=True)
    (metadata / "info.json").write_text(json.dumps({"features": {"observation.state": {"names": features}}}))
    (root / "replay").mkdir()
    episodes = []
    for index in range(2):
        scene_path = f"replay/episode_{index:06d}.usda"
        (root / scene_path).write_text(scene_text)
        rows = []
        for frame_index, heights in enumerate(((2.0 + 0.4 * index, 2.6 + 0.4 * index), (1.2, 1.5), (0.4, 0.35))):
            state = [-0.8, 0.0, heights[0], 0.0, 0.0, 0.0, 1.0, 0.8, 0.0, heights[1], 0.0, 0.0, 0.0, 1.0]
            rows.append(
                {
                    "frame_index": frame_index,
                    "episode_index": index,
                    # As sdg.episode_writer records them: the first sample is the first frame after time zero.
                    "timestamp_ns": round((frame_index + 1) * 1e9 / 30),
                    "observation.state": state,
                }
            )
        data_path = f"dataset/data/episode_{index:06d}.parquet"
        (root / data_path).parent.mkdir(exist_ok=True)
        pq.write_table(pa.Table.from_pylist(rows), root / data_path)
        episodes.append({"episode_index": index, "scene": scene_path, "data": data_path})
    manifest = {
        "version": 1,
        "dataset_path": "dataset",
        "fps": 30,
        "render_product": "/Render/Product",
        "bodies": [{"name": "cube", "prim_path": "/World/Cube"}, {"name": "sphere", "prim_path": "/World/Sphere"}],
        "episodes": episodes,
    }
    (root / "replay/manifest.json").write_text(json.dumps(manifest))


def _color_center(image: np.ndarray, body: str) -> np.ndarray:
    """Find an object's image-space center from its distinctive display color.

    Args:
        image: Rendered RGB pixels.
        body: Cube or sphere name.

    Returns:
        Horizontal and vertical pixel coordinates.
    """
    pixels = image.astype(np.int16)
    mask = (pixels[..., 0] > pixels[..., 2] + 30) if body == "cube" else (pixels[..., 2] > pixels[..., 0] + 30)
    assert mask.sum() > 50
    y, x = np.where(mask)
    return np.array([x.mean(), y.mean()])


def main() -> None:
    """Run the normal playback entry point against a fixture or a recorded bundle."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recording", type=Path, default=None)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="replay_test_") as directory:
        root = Path(directory)
        recording = args.recording or root / "recording"
        output = root / "replay"
        command = [sys.executable, str(Path(__file__).with_name("main.py")), "--recording", str(recording)]
        if args.recording is None:
            _create_fixture(recording)
            for target in (root, recording):
                rejected = subprocess.run(
                    [*command, "--output", str(target), "--overwrite"],
                    capture_output=True,
                    text=True,
                    timeout=60,
                )
                assert rejected.returncode == 2 and "does not contain the recording" in rejected.stderr
            rejected = subprocess.run(
                [*command, "--episode", "5", "--output", str(output)],
                capture_output=True,
                text=True,
                timeout=60,
            )
            assert rejected.returncode == 2 and "Episode index 5" in rejected.stderr
            assert not output.exists()
        manifest = json.loads((recording / "replay/manifest.json").read_text())
        for run, episode in enumerate(manifest["episodes"]):
            replay = [*command, "--episode", str(episode["episode_index"]), "--output", str(output)]
            if run:
                (output / "stale").touch()
                replay.append("--overwrite")
            result = subprocess.run(
                replay,
                stdout=subprocess.PIPE,
                text=True,
                check=True,
                timeout=550 if run == 0 else 250,
            )
            print(result.stdout, end="")
            assert not (output / "stale").exists()
            assert f"Output directory: {output.resolve()}" in result.stdout.splitlines()
            rows = pq.read_table(recording / episode["data"]).to_pylist()
            playback = json.loads((output / "playback.json").read_text())
            assert playback["mode"] == "recorded_world_poses"
            assert playback["source_episode"] == episode["episode_index"]
            assert playback["samples"] == [
                {"frame_index": row["frame_index"], "timestamp_ns": row["timestamp_ns"]} for row in rows
            ]
            assert len(list(output.glob("*/ldr_color.png"))) == len(rows)
            images = []
            for index in (0, len(rows) // 2, len(rows) - 1):
                with Image.open(output / f"{index:04d}/ldr_color.png") as image:
                    assert image.size == (480, 320)
                    images.append(np.array(image.convert("RGB")))
            for body in ("cube", "sphere"):
                assert _color_center(images[-1], body)[1] > _color_center(images[0], body)[1] + 10
            with av.open(str(output / "videos/ldr_color.mp4")) as container:
                assert float(container.streams.video[0].average_rate) == manifest["fps"]
                frames = list(container.decode(video=0))
                assert len(frames) == len(rows)
            # Real recordings also allow a comparison with the original encoded camera stream.
            if "video" in episode:
                with av.open(str(recording / episode["video"])) as container:
                    original = list(container.decode(video=0))
                assert len(original) == len(rows)
                for image, index in zip(images, (0, len(rows) // 2, len(rows) - 1), strict=True):
                    reference = original[index].to_ndarray(format="rgb24")
                    for body in ("cube", "sphere"):
                        np.testing.assert_allclose(_color_center(image, body), _color_center(reference, body), atol=2.0)
                    assert np.abs(image.astype(float) - reference).mean() < 5.0
    print("Episode replay validation passed.")


if __name__ == "__main__":
    main()
