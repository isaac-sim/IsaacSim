# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check the native borrowed stage example's output."""

from __future__ import annotations

import subprocess
import sys


def main() -> None:
    """Run the built executable and verify both owners keep their stages with the borrowed authoring.

    Raises:
        RuntimeError: The output is missing an expected line.
    """
    completed = subprocess.run(sys.argv[1:], check=False, capture_output=True, text=True)
    print(completed.stdout, end="")
    print(completed.stderr, end="", file=sys.stderr)
    completed.check_returncode()
    expected = (
        "editor reads [Cube, Sphere] while the context authors",
        "context simulating=true, own stage=true, reads [Cube, Sphere]",
        "editor still reads [Cube, Sphere]",
        "shared stage simulating=true, same stage=true",
        "runtime still reads [Cube, Sphere]",
    )
    lines = completed.stdout.splitlines()
    for line in expected:
        if line not in lines:
            raise RuntimeError(f"Missing result: {line}\n{completed.stdout}")
    print("Native borrowed stage test passed.")


if __name__ == "__main__":
    main()
