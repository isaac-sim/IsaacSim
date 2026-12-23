# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check the native multirate example's completed run."""

from __future__ import annotations

import subprocess
import sys


def main() -> None:
    """Run the built executable and verify publication order and activation counts.

    Raises:
        RuntimeError: The output is missing an expected publication or activation count.
    """
    completed = subprocess.run(sys.argv[1:], check=False, capture_output=True, text=True)
    print(completed.stdout, end="")
    print(completed.stderr, end="", file=sys.stderr)
    completed.check_returncode()
    expected = (
        "final command=70",
        "producer=7 activations, controller=5 activations, reporter=4 activations",
        "16666667 ns producer: NoOutput",
        "83333333 ns producer: NoOutput",
        "0 ns controller: command=10",
        "33333333 ns controller: command=30",
        "50000000 ns controller: command=40",
        "66666667 ns controller: command=50",
        "100000000 ns controller: command=70",
        "0 ns reporter: command=10",
        "33333333 ns reporter: command=30",
        "66666667 ns reporter: command=50",
        "100000000 ns reporter: command=70",
    )
    lines = completed.stdout.splitlines()
    for line in expected:
        if line not in lines:
            raise RuntimeError(f"Missing result: {line}\n{completed.stdout}")
    print("Native multirate orchestration test passed.")


if __name__ == "__main__":
    main()
