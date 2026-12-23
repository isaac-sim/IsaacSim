# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check a short benchmark through its installed command-line entry point."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
from pathlib import Path


def run_benchmark(directory: Path, name: str, options: list[str], measured_frames: int) -> dict:
    """Run the benchmark with two environments and return its result.

    Args:
        directory: Directory for the result file.
        name: Stem of the result file name.
        options: Extra command-line options.
        measured_frames: Number of measured frames.

    Returns:
        The parsed benchmark result.

    Raises:
        AssertionError: The benchmark result is invalid or does not report two environments, the expected sample
            count, or simulated time per frame.
    """
    output = directory / f"{name}.json"
    subprocess.run(
        [
            sys.executable,
            str(Path(__file__).with_name("main.py")),
            "--num-envs",
            "2",
            *options,
            "--output",
            str(output),
            "--measured-frames",
            str(measured_frames),
        ],
        check=True,
    )
    result = json.loads(output.read_text())
    if not result["status"]["valid"]:
        raise AssertionError(result["status"])
    if result["benchmark"]["parameters"]["num_envs"] != 2:
        raise AssertionError("Expected two environments")
    if len(result["metrics"]["duration_ms"]["samples"]) != measured_frames:
        raise AssertionError("Unexpected measured sample count")
    if [sample["value"] for sample in result["metrics"]["simulated_time_s"]["samples"]] != [0.005] * measured_frames:
        raise AssertionError("Unexpected simulated time per frame")
    return result


def main() -> None:
    """Verify the default and physics-only runs, environment count, retained sample count, and default timestep.

    Raises:
        AssertionError: A benchmark result is invalid or reports unexpected parameters, sample count, or
            simulated time per frame.
    """
    with tempfile.TemporaryDirectory() as directory:
        default = run_benchmark(Path(directory), "default", [], 5)
        if default["benchmark"]["parameters"]["record_stage_inputs"] is not True:
            raise AssertionError("Expected stage input recording to be enabled by default")
        physics_only = run_benchmark(Path(directory), "physics_only", ["--no-record-stage-inputs"], 20)
        if physics_only["benchmark"]["parameters"]["record_stage_inputs"] is not False:
            raise AssertionError("Expected stage input recording to be disabled")
    print("Benchmark smoke test passed.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
