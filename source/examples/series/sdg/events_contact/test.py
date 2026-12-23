# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check the first-contact event records and their annotated captures."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
from pathlib import Path

from PIL import Image


def main() -> None:
    """Run the drops and verify one annotated capture per first contact."""
    with tempfile.TemporaryDirectory(prefix="events_contact_test_") as directory:
        output = Path(directory) / "dataset"
        subprocess.run(
            [sys.executable, str(Path(__file__).with_name("main.py")), "--output", str(output)],
            check=True,
            timeout=550,
        )
        events = [json.loads(line) for line in (output / "events.jsonl").read_text().splitlines()]
        # The boxes start at increasing heights, so they land in order, one per capture.
        assert [event["frame_id"] for event in events] == list(range(4))
        assert [event["sources"] for event in events] == [[f"/World/Box_{index}"] for index in range(4)]
        assert all(event["event"] == "first_contact" and event["unit"] == "N" for event in events)
        assert all(value > 0.01 for event in events for value in event["values"])
        times = [event["time_s"] for event in events]
        assert 0.25 < times[0] < 0.35
        assert all(0.05 < later - earlier < 0.15 for earlier, later in zip(times, times[1:], strict=False))
        frames = sorted(path for path in output.iterdir() if path.is_dir())
        assert [frame.name for frame in frames] == [f"{index:04d}" for index in range(4)]
        for frame in frames:
            with Image.open(frame / "ldr_color.png") as image:
                assert image.size == (640, 480)
                assert max(high - low for low, high in image.convert("RGB").getextrema()) > 30
            boxes = json.loads((frame / "bbox_2d_tight.json").read_text())
            assert len(boxes) == 4 and {box["label"] for box in boxes} == {"box"}

        subprocess.run(
            [
                sys.executable,
                str(Path(__file__).with_name("main.py")),
                "--output",
                str(output),
                "--num-boxes",
                "2",
                "--overwrite",
            ],
            check=True,
            timeout=270,
        )
        assert len((output / "events.jsonl").read_text().splitlines()) == 2
        assert sorted(path.name for path in output.iterdir() if path.is_dir()) == ["0000", "0001"]
    print("Event capture validation passed.")


if __name__ == "__main__":
    main()
