# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check that the rollout test stops the benchmark it started when the benchmark does not end."""

from __future__ import annotations

import runpy
import shutil
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

# The rollout test sits beside the benchmark, one directory above these unit tests.
_ROLLOUT = Path(__file__).resolve().parents[1] / "test.py"
# Stands in for the benchmark: a process that reports that it is alive and does not end within the test.
_STAND_IN = (
    "import pathlib, time\n"
    "heartbeat = pathlib.Path(__file__).with_name('heartbeat')\n"
    "for _ in range(6000):\n"
    "    heartbeat.write_text(str(time.time()))\n"
    "    time.sleep(0.05)\n"
)


class TestRolloutTimeLimit(unittest.TestCase):
    """A runner that stops the rollout test does not stop the benchmark, so the test bounds it itself."""

    def test_a_benchmark_that_does_not_end_is_stopped_at_the_deadline(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            rollout = Path(shutil.copy(_ROLLOUT, directory))
            rollout.with_name("main.py").write_text(_STAND_IN, encoding="utf-8")
            heartbeat = rollout.with_name("heartbeat")
            check_case = runpy.run_path(str(rollout))["_check_case"]
            # A loaded machine takes longer to start the process, so the limit grows until it ran.
            for limit in (2, 10, 60):
                with self.assertRaises(subprocess.TimeoutExpired):
                    check_case(
                        Path(directory),
                        runtime="warp-nn",
                        device="cpu",
                        num_robots=1,
                        profile_components=False,
                        deadline=time.monotonic() + limit,
                    )
                if heartbeat.exists():
                    break
            self.assertTrue(heartbeat.exists(), "The stand-in did not start, so this run shows nothing.")
            last = heartbeat.read_text(encoding="utf-8")
            time.sleep(0.5)
            self.assertEqual(heartbeat.read_text(encoding="utf-8"), last, "The benchmark is still running.")

    def test_the_runs_of_one_test_share_one_deadline(self) -> None:
        namespace = runpy.run_path(str(_ROLLOUT))
        main = namespace["main"]
        deadlines = []
        started = time.monotonic()
        with (
            mock.patch.dict(main.__globals__, {"_check_case": lambda *_, deadline, **__: deadlines.append(deadline)}),
            mock.patch.object(sys, "argv", ["test.py"]),
            mock.patch("builtins.print"),
        ):
            main()
        self.assertEqual(len(deadlines), 3)
        self.assertEqual(len(set(deadlines)), 1)
        # The whole test ends within its limit, whatever number of runs it makes.
        self.assertAlmostEqual(deadlines[0] - started, namespace["_TIME_LIMIT_S"], delta=5.0)
