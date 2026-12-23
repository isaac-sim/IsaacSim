# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check the CI-length trajectory through its installed command-line entry point."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
from pathlib import Path


def main() -> None:
    """Verify validation, robot count, retained sample count, and default simulation timestep.

    Raises:
        AssertionError: The benchmark result is invalid or does not report two robots, the expected sample
            count, or simulated time per frame.
    """
    with tempfile.TemporaryDirectory() as directory:
        output = Path(directory) / "result.json"
        subprocess.run(
            [
                sys.executable,
                str(Path(__file__).with_name("main.py")),
                "--num-robots",
                "2",
                "--output",
                str(output),
                "--measured-frames",
                "1000",
            ],
            check=True,
        )
        result = json.loads(output.read_text())
        if not result["status"]["valid"]:
            raise AssertionError(result["status"])
        if result["benchmark"]["parameters"]["num_robots"] != 2:
            raise AssertionError("Expected two robots")
        if len(result["metrics"]["duration_ms"]["samples"]) != 1000:
            raise AssertionError("Unexpected measured sample count")
        if [sample["value"] for sample in result["metrics"]["simulated_time_s"]["samples"]] != [0.005] * 1000:
            raise AssertionError("Unexpected simulated time per frame")
    print("Benchmark smoke test passed.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
