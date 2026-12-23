# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test the multiple transports example."""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path


def main() -> None:
    """Run the example's three processes and verify the controller's commands and the run the other process stepped.

    Raises:
        RuntimeError: The output is missing an expected command, activation count or run-control result.
        subprocess.TimeoutExpired: The run did not finish in time; its partial output is printed first.
    """
    command = [sys.executable, str(Path(__file__).with_name("main.py"))]
    # The example's processes share this output pipe. Unbuffered output, which PYTHONUNBUFFERED asks for, writes a
    # line's text and its newline separately, so another process's line could land between them. Buffered output
    # writes each flushed line whole.
    environment = {name: value for name, value in os.environ.items() if name != "PYTHONUNBUFFERED"}
    try:
        completed = subprocess.run(command, check=False, capture_output=True, text=True, env=environment, timeout=50)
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
        "run control: stepped to 100000000 ns",
        "run control: stopped the run",
        "final command=70",
        "producer=7 activations",
    )
    lines = completed.stdout.splitlines()
    for line in expected:
        if line not in lines:
            raise RuntimeError(f"Missing result: {line}\n{completed.stdout}")
    print("Python multiple transports test passed.")


if __name__ == "__main__":
    main()
