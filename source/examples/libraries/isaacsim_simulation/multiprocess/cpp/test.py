# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check the native multiprocess example's completed run."""

from __future__ import annotations

import subprocess
import sys


def main() -> None:
    """Run the built executable and verify the remote controller's commands and both processes' activation counts.

    Raises:
        RuntimeError: The output is missing an expected command or activation count.
        subprocess.TimeoutExpired: The run did not finish in time; its partial output is printed first.
    """
    try:
        completed = subprocess.run(sys.argv[1:], check=False, capture_output=True, text=True, timeout=50)
    except subprocess.TimeoutExpired as error:
        # The partial output of a timed-out run is bytes, even for a text run.
        for output, stream in ((error.stdout, sys.stdout), (error.stderr, sys.stderr)):
            if output:
                print(output.decode(errors="replace") if isinstance(output, bytes) else output, end="", file=stream)
        raise
    print(completed.stdout, end="")
    print(completed.stderr, end="", file=sys.stderr)
    completed.check_returncode()
    expected = (
        "0 ns controller: command=10",
        "33333333 ns controller: command=30",
        "66666667 ns controller: command=50",
        "100000000 ns controller: command=70",
        "controller=4 activations",
        "final command=70",
        "producer=7 activations",
    )
    lines = completed.stdout.splitlines()
    for line in expected:
        if line not in lines:
            raise RuntimeError(f"Missing result: {line}\n{completed.stdout}")
    print("Native multiprocess orchestration test passed.")


if __name__ == "__main__":
    main()
