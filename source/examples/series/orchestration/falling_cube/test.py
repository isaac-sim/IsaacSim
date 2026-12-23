# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Test the orchestrated falling cube."""

from __future__ import annotations

import argparse
import math
import subprocess
import sys

import main as example


def main(engine: str = "physx", device: str = "cpu") -> None:
    """Verify falling, settling, monitoring cadence, and published poses.

    Args:
        engine: Physics backend to exercise.
        device: Warp device for Newton.

    Raises:
        RuntimeError: The monitor cadence, cube heights, or published poses differ from the expectation.
    """
    heights, final_height = example.main(engine=engine, device=device)
    # A 30 Hz monitor over 2 s activates at every 1/30 s from time zero through 2 s.
    if len(heights) != 61:
        raise RuntimeError(f"The monitor ran {len(heights)} times instead of 61.")
    times = [time_ns for time_ns, _ in heights]
    # Each activation time is the exact multiple of 1/30 s, rounded to the nearest nanosecond.
    if times != [(2 * index * 1_000_000_000 + 30) // 60 for index in range(61)]:
        raise RuntimeError("The monitor did not activate at 30 Hz from time zero through 2 s.")
    if not all(math.isfinite(height) for _, height in heights) or not math.isfinite(final_height):
        raise RuntimeError("Physics produced a non-finite cube height.")
    first, last = heights[0][1], heights[-1][1]
    if abs(first - 2.0) > 1e-5:
        raise RuntimeError(f"The monitor did not start at the authored height: {first:.3f}.")
    if not first > last:
        raise RuntimeError(f"The cube did not fall: {first:.3f} -> {last:.3f}.")
    # The unit cube rests with its center half a unit above the ground; the margin covers the contact offset.
    for name, height in (("published", final_height), ("monitored", last)):
        if abs(height - 0.5) > 0.05:
            raise RuntimeError(f"The {name} cube height is not on the ground: {height:.3f}.")
    if abs(final_height - last) > 0.01:
        raise RuntimeError(f"Published and monitored settled heights differ: {final_height:.3f} vs {last:.3f}.")
    print("Orchestrated falling cube test passed.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--engine", choices=("physx", "newton"), default="physx")
    parser.add_argument("--device", default="cpu")
    parser.add_argument(
        "--after-other-engine",
        action="store_true",
        help="First run the other engine in this process before the selected one.",
    )
    parser.add_argument(
        "--repeat",
        action="store_true",
        help="Run the selected engine a second time in this process to check that cleanup allows a rerun.",
    )
    args = parser.parse_args()
    if args.engine == "newton" and not args.repeat:
        # A bad device must fail before physics starts, without leaking native objects on shutdown.
        invalid = subprocess.run(
            [sys.executable, example.__file__, "--engine", "newton", "--device", "invalid-device"],
            capture_output=True,
            text=True,
            timeout=60,
        )
        output = invalid.stdout + invalid.stderr
        if (
            invalid.returncode != 2
            or "--device:" not in invalid.stderr
            or "Traceback" in output
            or "nanobind: leaked" in output
        ):
            raise RuntimeError(f"Unexpected invalid-device exit {invalid.returncode}: {output}")
    if args.after_other_engine:
        main(engine="newton" if args.engine == "physx" else "physx", device=args.device)
    main(engine=args.engine, device=args.device)
    if args.repeat:
        main(engine=args.engine, device=args.device)
