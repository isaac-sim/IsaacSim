# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Validate the benchmark's measurement path."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
from pathlib import Path


def main() -> None:
    """Check validation, sample count and simulation timestep.

    Raises:
        AssertionError: The benchmark result is invalid or does not report the expected time step, sample count, or
            simulated time per frame.
    """
    with tempfile.TemporaryDirectory() as directory:
        output = Path(directory) / "result.json"
        script = Path(__file__).with_name("main.py")
        command = [sys.executable, script, "--output", output, "--measured-frames", "20", "--warmup-frames", "2"]
        subprocess.run(command, check=True)
        result = json.loads(output.read_text())
        if not result["status"]["valid"]:
            raise AssertionError(result["status"])
        parameters = result["benchmark"]["parameters"]
        if parameters["time_step"] != 0.005:
            raise AssertionError("Expected a 0.005 s physics timestep")
        if len(result["metrics"]["duration_ms"]["samples"]) != 20:
            raise AssertionError("Unexpected measured sample count")
        if [sample["value"] for sample in result["metrics"]["simulated_time_s"]["samples"]] != [0.005] * 20:
            raise AssertionError("Unexpected simulated time per frame")
    print("Benchmark smoke test passed.")


if __name__ == "__main__":
    main()
