# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Validate the frozen checkpoints and persisted color variants."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
from itertools import groupby
from pathlib import Path

import numpy as np
from isaacsim.common.system import output_directory
from PIL import Image


def main() -> None:
    """Check the cube drops to the floor and each paused batch shows color variants of the same pose."""
    with tempfile.TemporaryDirectory(prefix="capture_while_paused_test_") as directory:
        output = Path(directory) / "dataset"
        with output_directory(output, owner="sdg.capture_while_paused") as folder:
            (folder / "stale").touch()
        result = subprocess.run(
            [sys.executable, str(Path(__file__).with_name("main.py")), "--output", str(output), "--overwrite"],
            stdout=subprocess.PIPE,
            text=True,
            check=True,
            timeout=550,
        )
        assert not (output / "stale").exists()
        captures = [json.loads(line) for line in (output / "captures.jsonl").read_text(encoding="utf-8").splitlines()]
        assert [capture["frame_id"] for capture in captures] == list(range(len(captures)))

        checkpoints = {}
        palette = [capture["cube_color"] for capture in captures if capture["checkpoint"] == "initial"]
        assert len(set(map(tuple, palette))) == len(palette) > 1
        for name, group in groupby(captures, key=lambda capture: capture["checkpoint"]):
            batch = list(group)
            first = batch[0]
            assert name not in checkpoints, f"Checkpoint {name} is split across batches."
            checkpoints[name] = first
            assert [capture["cube_color"] for capture in batch] == palette
            for key in ("simulation_time_s", "cube_position", "cube_orientation_xyzw", "cube_linear_velocity"):
                assert all(capture[key] == first[key] for capture in batch)

            centers = []
            rendered_colors = []
            for capture in batch:
                with Image.open(output / f"{capture['frame_id']:04d}" / "ldr_color.png") as image:
                    assert image.size == (640, 480)
                    rgb = np.asarray(image.convert("RGB"))
                # The cube is the only saturated object on the neutral floor.
                mask = np.ptp(rgb, axis=-1) > 40
                assert np.count_nonzero(mask) > 100
                assert not (mask[0].any() or mask[-1].any() or mask[:, 0].any() or mask[:, -1].any())
                mean_color = rgb[mask].mean(axis=0)
                assert mean_color.argmax() == np.argmax(capture["cube_color"])
                rendered_colors.append(tuple(mean_color))
                centers.append(np.argwhere(mask).mean(axis=0))
            assert all(np.linalg.norm(center - centers[0]) < 12 for center in centers[1:])
            assert len(set(rendered_colors)) == len(palette)

        initial, midair, contact = (checkpoints[name] for name in ("initial", "midair", "floor_contact"))
        assert initial["simulation_time_s"] == 0 < midair["simulation_time_s"] < contact["simulation_time_s"]
        assert initial["cube_position"][2] > midair["cube_position"][2] > contact["cube_position"][2]
        assert abs(contact["cube_position"][2] - 0.2) < 0.05
        assert contact["contact_force_n"] > 0.01
        print(result.stdout, end="")
        assert f"Saved {len(captures)} RGB captures across {len(checkpoints)} paused checkpoints." in result.stdout
    print("Paused capture validation passed.")


if __name__ == "__main__":
    main()
