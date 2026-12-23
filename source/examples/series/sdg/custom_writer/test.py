# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Run the example's command line and validate its persisted dataset."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
from pathlib import Path

import main as example
from ovannotators import DiskBackend, DiskBackendConfig
from PIL import Image

ARGUMENTS = ["--num-frames", "2"]


def main() -> None:
    """Run the normal entry point and check its generated images and annotations."""
    with tempfile.TemporaryDirectory(prefix="sdg_test_") as directory:
        # Writer finalization must be idempotent with the default non-overwriting backend.
        backend = DiskBackend(DiskBackendConfig(root_dir=Path(directory) / "finalization"))
        writer = example.SceneSummaryWriter()
        writer.finalize(backend)
        summary = backend.read("scene_summary.jsonl")
        writer.finalize(backend)
        assert backend.read("scene_summary.jsonl") == summary
        output = Path(directory) / "dataset"
        command = [sys.executable, str(Path(__file__).with_name("main.py")), "--output", str(output)]
        subprocess.run([*command, "--num-frames", "5"], check=True, timeout=550)
        (output / "stale.txt").touch()
        subprocess.run([*command, "--overwrite", *ARGUMENTS], check=True, timeout=270)
        assert not (output / "stale.txt").exists()
        assert not list(output.parent.glob(".dataset.previous-*"))
        files = [path for path in output.rglob("*") if path.is_file()]
        assert files and all(path.stat().st_size for path in files), "Dataset files must not be empty."
        for path in files:
            if path.suffix in (".png", ".jpg"):
                with Image.open(path) as image:
                    image.verify()
            elif path.suffix == ".json":
                json.loads(path.read_text())
        records = [json.loads(line) for line in (output / "scene_summary.jsonl").read_text().splitlines()]
        assert [record["frame_id"] for record in records] == [0, 1]
        for record in records:
            assert record["num_objects"] == 2
            assert any("cube" in label for label in record["labels"])
            assert any("sphere" in label for label in record["labels"])
            assert 0 < record["min_depth_m"] <= record["mean_depth_m"]
        coco = json.loads((output / "annotations/instances_train.json").read_text())
        images = sorted(path.name for path in (output / "images").iterdir())
        assert images == sorted(image["file_name"] for image in coco["images"]) == ["000000.jpg", "000001.jpg"]
        assert len(coco["images"]) == len(records)
        assert len(coco["annotations"]) == 4
    print("SDG output validation passed.")


if __name__ == "__main__":
    main()
