# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check proximity-triggered captures, simultaneous events, and their event records."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
from pathlib import Path

from PIL import Image

# The default threshold triggers each sensor separately. A wide threshold triggers all sensors on the first sample.
CASES = (
    (0.6, [["range_sensor_0"], ["range_sensor_1"]]),
    (3.0, [["range_sensor_0", "range_sensor_1"]]),
)


def main() -> None:
    """Check separate threshold crossings and a capture shared by simultaneous triggers."""
    with tempfile.TemporaryDirectory(prefix="events_proximity_test_") as directory:
        output = Path(directory) / "dataset"
        for run, (threshold, expected_sources) in enumerate(CASES):
            command = [sys.executable, str(Path(__file__).with_name("main.py")), "--threshold", str(threshold)]
            if run:
                command.append("--overwrite")
            subprocess.run([*command, "--output", str(output)], check=True, timeout=270 if run else 550)
            events = [json.loads(line) for line in (output / "events.jsonl").read_text().splitlines()]
            assert [event["sources"] for event in events] == expected_sources
            assert [event["frame_id"] for event in events] == list(range(len(events)))
            assert all(event["event"] == "proximity" and event["unit"] == "m" for event in events)
            assert all(0 <= value <= threshold for event in events for value in event["values"])
            # Sensors sample at 30 Hz, so every capture falls on a sample tick.
            times = [event["time_s"] for event in events]
            assert all(abs(time_s * 30 - round(time_s * 30)) < 0.02 for time_s in times)
            if len(events) == 2:
                assert 0.4 < times[0] < times[1] < 0.7
            else:
                assert 0.03 < times[0] < 0.04
            frames = sorted(path for path in output.iterdir() if path.is_dir())
            assert [frame.name for frame in frames] == [f"{index:04d}" for index in range(len(events))]
            for frame in frames:
                with Image.open(frame / "ldr_color.png") as image:
                    assert image.size == (640, 480)
                    assert max(high - low for low, high in image.convert("RGB").getextrema()) > 30
                boxes = json.loads((frame / "bbox_2d_tight.json").read_text())
                assert {box["label"] for box in boxes} == {"cube", "sphere"}
    print("Event capture validation passed.")


if __name__ == "__main__":
    main()
