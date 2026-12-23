# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Report where a slow test's renderer spent its time, from the OVRTX log, when CI asks for it.

OVRTX logs every message with the milliseconds since its first renderer was created, to ``ovrtx_<start>.log`` beside its
library. Set ``ISAACSIM_SENSORS_REPORT_SLOW_TESTS_S`` to a number of seconds, and each test that takes longer prints the
longest pauses between the messages OVRTX logged during the test, past pytest's output capture. OVRTX logs at its
default level only while the first renderer of a process starts, so the first OVRTX test of the suite reports the most.
"""

import os
import re
import time
from collections.abc import Iterator
from datetime import datetime
from pathlib import Path

import pytest

THRESHOLD_VARIABLE = "ISAACSIM_SENSORS_REPORT_SLOW_TESTS_S"
# Number of pauses reported for each slow test.
PAUSES = 8
# Each message starts with its UTC time to the second, and the milliseconds since OVRTX started logging, with thousands
# separators: ``2026-11-18T18:57:02Z [73,465ms]``.
TIMESTAMP = re.compile(r"(\S+Z) \[([\d,]+)ms\]")


def _log_directory() -> Path | None:
    """Get the directory that OVRTX writes its logs to, or None when OVRTX is not installed."""
    try:
        from isaacsim.rendering.full.rtx import RtxConfig
        from isaacsim.sensors.rendered import renderer_library

        return Path(renderer_library(RtxConfig())).parent
    except (ImportError, RuntimeError):
        return None


def _log_sizes(directory: Path) -> dict[Path, int]:
    """Get the size of each OVRTX log in ``directory``."""
    return {path: path.stat().st_size for path in directory.glob("ovrtx_*.log")}


def _wall_time(stamp: str) -> float:
    """Get the POSIX time of an OVRTX message's UTC timestamp, such as ``2026-11-18T18:54:07Z``."""
    return datetime.fromisoformat(stamp.replace("Z", "+00:00")).timestamp()


def _report(name: str, started: float, ended: float, directory: Path, before: dict[Path, int]) -> None:
    """Print the longest pauses between the messages OVRTX logged since ``before``.

    Args:
        name: Test that was slow.
        started: POSIX time the test started.
        ended: POSIX time the test ended.
        directory: Directory of the OVRTX logs.
        before: Size of each log when the test started.
    """
    print(f"\n[slow test] {name} took {ended - started:.0f} s")
    for path, size in sorted(_log_sizes(directory).items()):
        start = before.get(path, 0)
        if size <= start:
            continue
        with path.open("rb") as log:
            log.seek(start)
            lines = log.read().decode(errors="replace").splitlines()
        matches = [(match, line) for line in lines if (match := TIMESTAMP.match(line))]
        entries = [(int(match.group(2).replace(",", "")), line) for match, line in matches]
        print(f"[slow test] {path.name}: {len(entries)} messages during the test")
        if not entries:
            continue
        # A stall before the first message or after the last one is no pause between messages, so report those spans.
        first = max(_wall_time(matches[0][0].group(1)) - started, 0.0)
        last = max(ended - _wall_time(matches[-1][0].group(1)), 0.0)
        print(f"[slow test]   first, about {first:.0f} s into the test: {entries[0][1][:300]}")
        print(f"[slow test]   last, about {last:.0f} s before the test ended: {entries[-1][1][:300]}")
        pauses = sorted(
            (
                (after[0] - previous[0], previous[1], after[1])
                for previous, after in zip(entries, entries[1:], strict=False)
            ),
            key=lambda pause: pause[0],
            reverse=True,
        )
        for milliseconds, previous, after in pauses[:PAUSES]:
            print(f"[slow test]   {milliseconds / 1000:.1f} s pause after: {previous[:300]}")
            print(f"[slow test]     until: {after[:300]}")


@pytest.fixture(autouse=True)
def report_slow_tests(request: pytest.FixtureRequest) -> Iterator[None]:
    """Report where a test that took longer than ``ISAACSIM_SENSORS_REPORT_SLOW_TESTS_S`` spent its renderer's time.

    Args:
        request: The running test.

    Yields:
        Control to the test.
    """
    threshold = os.environ.get(THRESHOLD_VARIABLE)
    directory = _log_directory() if threshold else None
    if directory is None:
        yield
        return
    before = _log_sizes(directory)
    started = time.time()
    yield
    ended = time.time()
    if ended - started > float(threshold):
        # Print past pytest's capture, so CI shows the report even when the test passes.
        with request.config.pluginmanager.getplugin("capturemanager").global_and_fixture_disabled():
            _report(request.node.nodeid, started, ended, directory, before)
