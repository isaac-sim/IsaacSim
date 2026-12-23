# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check that scene edits produce distinct RGB captures while scene time stays at zero."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from isaacsim.common.system import output_directory
from PIL import Image


def main() -> None:
    """Run the example and inspect the persisted captures."""
    with tempfile.TemporaryDirectory(prefix="capture_without_simulation_test_") as directory:
        output = Path(directory) / "dataset"
        with output_directory(output, owner="sdg.capture_without_simulation") as folder:
            (folder / "stale").touch()
        subprocess.run(
            [
                sys.executable,
                str(Path(__file__).with_name("main.py")),
                "--output",
                str(output),
                "--overwrite",
                "--num-variants",
                "2",
            ],
            check=True,
            timeout=550,
        )
        assert not (output / "stale").exists()
        captures = [json.loads(line) for line in (output / "captures.jsonl").read_text(encoding="utf-8").splitlines()]
        assert [capture["frame_id"] for capture in captures] == [0, 1, 2]
        assert captures[0]["cube_position"] == [0.0, 0.0, 0.2]
        assert all(capture["time_s"] == 0.0 for capture in captures)
        assert all(abs(value) <= 0.5 for capture in captures for value in capture["cube_position"][:2])
        assert np.all(np.diff([capture["stage_ordinal"] for capture in captures]) > 0)

        centers, colors = [], []
        for index in range(len(captures)):
            with Image.open(output / f"{index:04d}" / "ldr_color.png") as image:
                assert image.size == (640, 480)
                pixels = np.asarray(image.convert("RGB"))
            # The ground and lighting are neutral. Saturated pixels identify the colored cube.
            mask = np.ptp(pixels, axis=-1) > 25
            assert np.count_nonzero(mask) > 100, "The colored cube must be visible."
            assert not (mask[0].any() or mask[-1].any() or mask[:, 0].any() or mask[:, -1].any())
            centers.append(np.argwhere(mask).mean(axis=0))
            colors.append(pixels[mask].mean(axis=0))
        assert max(np.linalg.norm(center - centers[0]) for center in centers[1:]) > 5
        assert max(np.linalg.norm(color - colors[0]) for color in colors[1:]) > 20
    print("Capture without simulation validation passed.")


if __name__ == "__main__":
    main()
