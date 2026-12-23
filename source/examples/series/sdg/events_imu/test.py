# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check that a published IMU measurement triggers one RGB capture."""

from __future__ import annotations

import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

from isaacsim.common.system import output_directory
from PIL import Image


def main() -> None:
    """Run the drop and verify the IMU event and corresponding RGB image."""
    with tempfile.TemporaryDirectory(prefix="events_imu_test_") as directory:
        output = Path(directory) / "dataset"
        with output_directory(output, owner="sdg.events_imu") as folder:
            (folder / "stale").touch()
        subprocess.run(
            [sys.executable, str(Path(__file__).with_name("main.py")), "--output", str(output), "--overwrite"],
            check=True,
            timeout=550,
        )
        assert not (output / "stale").exists()
        events = [json.loads(line) for line in (output / "events.jsonl").read_text().splitlines()]
        assert len(events) == 1
        event = events[0]
        assert event["frame_id"] == 0 and event["event"] == "specific_force"
        assert event["sources"] == ["/World/Box/Imu"] and event["unit"] == "m/s^2"
        assert 0.4 < event["time_s"] < 1.0
        assert len(event["values"]) == 1 and math.isfinite(event["values"][0]) and event["values"][0] > 5.0
        assert len(list(output.glob("*/ldr_color.png"))) == 1
        with Image.open(output / "0000/ldr_color.png") as image:
            assert image.size == (640, 480)
            assert max(high - low for low, high in image.convert("RGB").getextrema()) > 30
    print("IMU event validation passed.")


if __name__ == "__main__":
    main()
