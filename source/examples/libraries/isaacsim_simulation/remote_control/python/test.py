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

"""Test the remote control example: the controller's code runs against a server and, in local.py, in one process."""

from __future__ import annotations

import os
import re
import subprocess
import sys
from pathlib import Path

LABELS = ["step 100 ms", "step_to 250 ms", "run_until 350 ms"]
TIMES_NS = [100_000_000, 250_000_000, 350_000_000]


def run(script: str, *arguments: str) -> str:
    """Run a script of the example and return its output.

    Args:
        script: File name of the script.
        *arguments: Its command-line arguments.

    Returns:
        Its standard output.

    Raises:
        subprocess.CalledProcessError: The script failed.
        subprocess.TimeoutExpired: The script did not finish in time; its partial output is printed first.
    """
    command = [sys.executable, str(Path(__file__).with_name(script)), *arguments]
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
    return completed.stdout


def check_controller(output: str) -> tuple[list[str], int]:
    """Check the controller's output of one run.

    Args:
        output: Standard output of the run.

    Returns:
        The report lines, and the time the run paused at after `play`, in nanoseconds.

    Raises:
        RuntimeError: A line is missing, a report is not at the time the controller asked for, or the cube is not
            where free fall puts it.
    """
    lines = output.splitlines()
    reports = [line for line in lines if line.startswith("REPORT ")]
    paused = re.search(r"^Paused after play at (\d+) ns\.$", output, re.M)
    if "Data edits verified." not in lines or "Controller finished." not in lines or not paused:
        raise RuntimeError(f"Missing results\n{output}")
    parsed = [re.fullmatch(r"REPORT (.+): (\d+) ns, cube height=(-?[\d.]+) m", line) for line in reports]
    if not all(parsed) or [match[1] for match in parsed] != LABELS:
        raise RuntimeError(f"Unexpected reports: {reports}")
    for match, expected in zip(parsed, TIMES_NS, strict=True):
        time_ns, height = int(match[2]), float(match[3])
        if time_ns != expected:
            raise RuntimeError(f"Report {match[1]!r} at {time_ns} ns, not {expected} ns")
        seconds = time_ns / 1e9
        # Free fall from 2 m, within the integration error of 60 Hz steps, which grows with the time fallen.
        if abs(height - (2.0 - 0.5 * 9.81 * seconds**2)) > 0.08 + 0.2 * seconds:
            raise RuntimeError(f"Unexpected height {height} m after {time_ns} ns ({match[1]})")
    # On a loaded machine `play` may confirm no progress before `pause`, which then holds the run where it was.
    if int(paused[1]) < TIMES_NS[-1]:
        raise RuntimeError(f"Paused after play at {paused[1]} ns, before {TIMES_NS[-1]} ns")
    return reports, int(paused[1])


def main() -> None:
    """Run the controller against the server and in one process, and compare their reports.

    Raises:
        RuntimeError: Either run's output is wrong, the server did not end where the controller stopped it, or the two
            runs report different values.
    """
    remote_output = run("main.py")
    remote_reports, remote_paused = check_controller(remote_output)
    finished = re.search(r"^Physics server finished at (\d+) ns: (\w+)\.$", remote_output, re.M)
    if not finished or int(finished[1]) != remote_paused or finished[2] != "COMPLETED":
        raise RuntimeError(f"The server did not complete where the controller stopped it\n{remote_output}")

    local_reports, _ = check_controller(run("local.py"))
    if local_reports != remote_reports:
        raise RuntimeError(f"Local and remote reports differ:\n{local_reports}\n{remote_reports}")
    print("Python remote control test passed.")


if __name__ == "__main__":
    main()
