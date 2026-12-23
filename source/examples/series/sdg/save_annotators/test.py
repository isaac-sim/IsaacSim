# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Run the example's command line and validate its persisted dataset."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
import OpenEXR
from isaacsim.common.system import output_directory
from PIL import Image

ARGUMENTS = ["--num-frames", "2"]


def main() -> None:
    """Run the normal entry point and check its generated images and annotations."""
    with tempfile.TemporaryDirectory(prefix="sdg_test_") as directory:
        output = Path(directory) / "dataset"
        with output_directory(output, owner="sdg.save_annotators") as folder:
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
        files = [path for path in output.rglob("*") if path.is_file()]
        assert files and all(path.stat().st_size for path in files), "Dataset files must not be empty."
        for path in files:
            if path.suffix in (".png", ".jpg"):
                with Image.open(path) as image:
                    image.verify()
            elif path.suffix == ".json":
                json.loads(path.read_text())
        frames = sorted(path for path in output.iterdir() if path.is_dir())
        assert [path.name for path in frames] == ["0000", "0001"]
        for frame in frames:
            assert len(list(frame.iterdir())) == 23, "Every annotator output and preview must be written."
            with Image.open(frame / "ldr_color.png") as image:
                assert image.size == (640, 480)
                assert max(high - low for low, high in image.convert("RGB").getextrema()) > 20
            boxes = json.loads((frame / "bbox_2d_tight.json").read_text())
            assert {box["label"] for box in boxes} == {"cube", "sphere"}
            assert all(0 <= box["x_min"] < box["x_max"] <= 640 for box in boxes)
            assert all(0 <= box["y_min"] < box["y_max"] <= 480 for box in boxes)
            assert len(json.loads((frame / "bbox_3d.json").read_text())) == 2
            for path in frame.glob("*.npy"):
                segmentation = np.load(path, allow_pickle=False)
                assert segmentation.shape[:2] == (480, 640)
                assert len(np.unique(segmentation)) > 1
            with OpenEXR.File(str(frame / "distance_to_camera.exr")) as depth_file:
                depth = next(iter(depth_file.channels().values())).pixels
                assert depth.shape[:2] == (480, 640)
                assert np.any(np.isfinite(depth) & (depth > 0))
    print("SDG output validation passed.")


if __name__ == "__main__":
    main()
