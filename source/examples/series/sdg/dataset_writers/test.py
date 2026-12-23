# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Run the example's command line and validate its persisted dataset."""

from __future__ import annotations

import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

import av
import numpy as np
import pyarrow.parquet as pq
from isaacsim.common.system import output_directory
from ovannotators import WriterRegistry
from PIL import Image

NUM_FRAMES = 4
ARGUMENTS = ["--num-frames", str(NUM_FRAMES)]


def main() -> None:
    """Run the normal entry point and check its generated images and annotations."""
    with tempfile.TemporaryDirectory(prefix="sdg_test_") as directory:
        output = Path(directory) / "dataset"
        with output_directory(output, owner="sdg.dataset_writers") as folder:
            (folder / "stale").touch()
        subprocess.run(
            [
                sys.executable,
                str(Path(__file__).with_name("main.py")),
                "--output",
                str(output),
                "--overwrite",
                *ARGUMENTS,
            ],
            check=True,
            timeout=550,
        )
        assert not (output / "stale").exists()
        assert {path.name for path in output.iterdir()} == set(WriterRegistry.list_names()) | {".isaacsim-output"}
        files = [path for path in output.rglob("*") if path.is_file()]
        assert files and all(path.stat().st_size for path in files), "Dataset files must not be empty."
        for path in files:
            if path.suffix in (".png", ".jpg"):
                with Image.open(path) as image:
                    image.verify()
            elif path.suffix == ".json":
                json.loads(path.read_text())
        basic = output / "basic"
        assert sorted(path.name for path in basic.iterdir()) == [f"{index:04d}" for index in range(NUM_FRAMES)]
        assert len(list(basic.glob("*/ldr_color.png"))) == NUM_FRAMES
        bop = output / "bop/000000"
        cameras = json.loads((bop / "scene_camera.json").read_text())
        poses = json.loads((bop / "scene_gt.json").read_text())
        visibility = json.loads((bop / "scene_gt_info.json").read_text())
        assert json.loads((bop / "mask_layout.json").read_text()) == {"mask_suffix": "gt_index"}
        assert set(cameras) == set(poses) == set(visibility) == {str(index) for index in range(NUM_FRAMES)}
        for index in range(NUM_FRAMES):
            assert cameras[str(index)]["depth_scale"] == 1.0
            assert cameras[str(index)]["cam_K"][0] > 0
            rotation = np.asarray(cameras[str(index)]["cam_R_w2c"]).reshape(3, 3)
            translation = np.asarray(cameras[str(index)]["cam_t_w2c"]) / 1000.0
            # The authored camera must map to the camera origin, including its translation.
            np.testing.assert_allclose(rotation @ [5.0, 5.0, 5.0] + translation, 0.0, atol=1e-4)
            centers = {1: [0.6, 0.0, 0.4], 2: [-0.6, 0.0, 0.4]}
            for pose in poses[str(index)]:
                expected = rotation @ centers[pose["obj_id"]] + translation
                np.testing.assert_allclose(np.asarray(pose["cam_t_m2c"]) / 1000.0, expected, atol=1e-4)
            assert {pose["obj_id"] for pose in poses[str(index)]} == {1, 2}
            assert all(item["px_count_visib"] > 0 for item in visibility[str(index)])
            with Image.open(bop / f"depth/{index:06d}.png") as depth:
                assert depth.size == (640, 480)
                assert depth.mode in ("I;16", "I")
            # Mask suffixes are each object's position in the frame's scene_gt list.
            for gt_index in range(len(poses[str(index)])):
                for folder in ("mask", "mask_visib"):
                    with Image.open(bop / folder / f"{index:06d}_{gt_index:06d}.png") as mask:
                        assert mask.getextrema() == (0, 255)
        assert len(list((bop / "rgb").glob("*.png"))) == NUM_FRAMES
        coco = output / "coco"
        annotations = json.loads((coco / "annotations/instances_train.json").read_text())
        assert len(annotations["images"]) == NUM_FRAMES
        assert len(annotations["annotations"]) == 2 * NUM_FRAMES
        assert {item["name"] for item in annotations["categories"]} == {"cube", "sphere"}
        assert all((coco / "images" / image["file_name"]).is_file() for image in annotations["images"])
        assert all(box["bbox"][2] > 0 and box["bbox"][3] > 0 for box in annotations["annotations"])
        yolo = output / "yolo"
        assert (yolo / "data.yaml").is_file()
        labels = sorted((yolo / "labels").rglob("*.txt"))
        assert len(labels) == len(list((yolo / "images").rglob("*.jpg"))) == NUM_FRAMES
        for label in labels:
            rows = [line.split() for line in label.read_text().splitlines()]
            assert len(rows) == 2
            assert all(len(row) == 5 and all(0 <= float(value) <= 1 for value in row[1:]) for row in rows)
        kitti = output / "kitti"
        for folder, extension in (("image_2", "png"), ("label_2", "txt"), ("calib", "txt")):
            assert len(list((kitti / folder).glob(f"*.{extension}"))) == NUM_FRAMES
        for label in (kitti / "label_2").glob("*.txt"):
            rows = [line.split() for line in label.read_text().splitlines()]
            assert len(rows) == 2 and all(len(row) == 15 for row in rows)
        openlabel = output / "openlabel"
        labels = list((openlabel / "labels").glob("*.json"))
        assert len(labels) == len(list((openlabel / "data").glob("*.png"))) == NUM_FRAMES
        for label in labels:
            data = json.loads(label.read_text())["openlabel"]
            assert data["metadata"]["schema_version"] == "1.0.0"
            assert len(data["objects"]) == 2
        lerobot = output / "lerobot"
        info = json.loads((lerobot / "meta/info.json").read_text())
        assert info["total_frames"] == NUM_FRAMES and info["total_episodes"] == 1
        assert info["fps"] == 24 and info["total_videos"] == 1
        rows = pq.read_table(lerobot / "data/chunk-000/episode_000000.parquet").to_pylist()
        assert [row["frame_index"] for row in rows] == list(range(NUM_FRAMES))
        assert all(math.isclose(row["timestamp"], index / 24) for index, row in enumerate(rows))
        cosmos = output / "cosmos_transfer"
        manifest = json.loads((cosmos / "manifest.json").read_text())
        assert len(manifest["clips"]) == 1
        clip = manifest["clips"][0]
        assert clip["num_frames"] == NUM_FRAMES and clip["fps"] == 24
        assert clip["resolution"] == [640, 480]
        assert set(clip["conditioning"]) == {"canny", "depth", "segmentation"}
        assert (cosmos / clip["rgb_video"]).is_file() and (cosmos / clip["thumbnail"]).is_file()
        assert all((cosmos / path).is_file() for path in clip["conditioning"].values())
        for writer_name, label_key in (("centerpose", "label"), ("dope", "class")):
            annotations = sorted((output / writer_name).glob("*.json"))
            assert len(annotations) == NUM_FRAMES
            for annotation in annotations:
                data = json.loads(annotation.read_text())
                assert {obj[label_key] for obj in data["objects"]} == {"cube", "sphere"}
                view = np.asarray(data["camera_data"]["camera_view_matrix"])
                world_positions = {"cube": [0.6, 0.0, 0.4, 1.0], "sphere": [-0.6, 0.0, 0.4, 1.0]}
                for obj in data["objects"]:
                    # These formats use the USD camera frame, looking down negative Z.
                    expected = np.asarray(world_positions[obj[label_key]]) @ view
                    np.testing.assert_allclose(obj["location"], expected[:3], atol=1e-4)
                    assert obj["location"][2] < 0
                    points = np.asarray(obj["projected_cuboid"])
                    assert points.shape == (9, 2) and np.isfinite(points).all()
                    assert np.all((points >= [0, 0]) & (points <= [640, 480]))
        ycb = output / "ycb_video/data/YCB_Video/data/0000"
        for index in range(NUM_FRAMES):
            stem = ycb / f"{index:06d}"
            assert stem.with_name(stem.name + "-meta.mat").read_bytes().startswith(b"MATLAB 5.0 MAT-file")
            lines = stem.with_name(stem.name + "-box.txt").read_text().splitlines()
            assert {line.split()[0] for line in lines} == {"cube", "sphere"}
            with Image.open(stem.with_name(stem.name + "-label.png")) as labels:
                assert set(np.unique(np.asarray(labels))) == {0, 1, 2}
            with Image.open(stem.with_name(stem.name + "-depth.png")) as depth:
                assert depth.size == (640, 480) and depth.getextrema()[1] > 0
        lerobot_videos = set(lerobot.rglob("*.mp4"))
        assert len(lerobot_videos) == info["total_videos"]
        cosmos_videos = {cosmos / path for path in (clip["rgb_video"], *clip["conditioning"].values())}
        videos = lerobot_videos | cosmos_videos
        assert set(output.rglob("*.mp4")) == videos
        for path in sorted(videos):
            with av.open(str(path)) as container:
                assert float(container.streams.video[0].average_rate) == 24
                frames = list(container.decode(video=0))
                assert len(frames) == NUM_FRAMES, path
                for index in {0, len(frames) // 2, len(frames) - 1}:
                    frame = frames[index]
                    assert (frame.width, frame.height) == (640, 480), path
                    pixels = frame.to_ndarray(format="rgb24")
                    assert int(pixels.max()) - int(pixels.min()) > 20, path
    print(f"All {len(WriterRegistry.list_names())} frame-writer formats validated.")
    print("SDG output validation passed.")


if __name__ == "__main__":
    main()
