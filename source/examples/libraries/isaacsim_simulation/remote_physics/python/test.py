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

"""Test the remote physics example."""

from __future__ import annotations

import itertools
import os
import re
import subprocess
import sys
from pathlib import Path


def main() -> None:
    """Run the example's two processes and verify the cube falls as free fall predicts.

    Raises:
        RuntimeError: The output is missing a height, or the cube does not fall as expected.
        subprocess.TimeoutExpired: The run did not finish in time; its partial output is printed first.
    """
    command = [sys.executable, str(Path(__file__).with_name("main.py"))]
    # The example's processes share this output pipe. Unbuffered output, which PYTHONUNBUFFERED asks for, writes a
    # line's text and its newline separately, so another process's line could land between them. Buffered output
    # writes each flushed line whole.
    environment = {name: value for name, value in os.environ.items() if name != "PYTHONUNBUFFERED"}
    try:
        completed = subprocess.run(command, check=False, capture_output=True, text=True, env=environment, timeout=110)
    except subprocess.TimeoutExpired as error:
        # The partial output of a timed-out run is bytes, even for a text run.
        for output, stream in ((error.stdout, sys.stdout), (error.stderr, sys.stderr)):
            if output:
                print(output.decode(errors="replace") if isinstance(output, bytes) else output, end="", file=stream)
        raise
    print(completed.stdout, end="")
    print(completed.stderr, end="", file=sys.stderr)
    completed.check_returncode()
    heights = [float(value) for value in re.findall(r"^\d+ ms: cube height=(-?[\d.]+) m$", completed.stdout, re.M)]
    if len(heights) != 5 or "Physics process finished." not in completed.stdout.splitlines():
        raise RuntimeError(f"Missing results\n{completed.stdout}")
    if any(later >= earlier for earlier, later in itertools.pairwise(heights)):
        raise RuntimeError(f"The cube does not fall: {heights}")
    # Free fall from 2 m for 0.5 s, within the integration error of 60 Hz steps.
    if abs(heights[-1] - (2.0 - 0.5 * 9.81 * 0.5**2)) > 0.08:
        raise RuntimeError(f"Unexpected height after 500 ms: {heights[-1]}")
    print("Python remote physics test passed.")


if __name__ == "__main__":
    main()
