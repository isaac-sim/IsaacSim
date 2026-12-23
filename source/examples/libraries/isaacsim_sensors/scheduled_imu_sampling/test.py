# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check the Newton IMU example after interpreter shutdown."""

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--engine", choices=["newton"], required=True)
    args = parser.parse_args()

    # Nanobind reports leaked objects only when the interpreter exits.
    result = subprocess.run(
        [sys.executable, str(Path(__file__).with_name("main.py")), "--engine", args.engine],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        timeout=840,
    )
    # Keep the sample times and acceleration readings visible to the manifest checks.
    print(result.stdout, end="")
    if result.returncode or "nanobind: leaked" in result.stdout:
        raise RuntimeError(f"Newton IMU example failed or leaked bindings at shutdown (exit {result.returncode}).")
