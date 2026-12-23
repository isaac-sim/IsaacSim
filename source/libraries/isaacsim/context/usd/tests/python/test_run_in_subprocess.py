# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""The shared test helper that runs a function in a fresh process reports a hang before its timeout."""

import subprocess
import time

import isaacsim_test
import pytest


def _wait_forever() -> None:
    """Block until the process is ended."""
    time.sleep(3600)


def test_a_short_timeout_dumps_the_threads_before_it_expires(capfd: pytest.CaptureFixture[str]) -> None:
    """Check a timeout of 10 seconds or less still dumps the waiting thread's traceback, instead of failing to arm it."""
    with pytest.raises(subprocess.CalledProcessError):
        isaacsim_test.run_in_subprocess(__file__, "_wait_forever", timeout=10)
    error = capfd.readouterr().err
    assert "Timeout (" in error
    assert "_wait_forever" in error


@pytest.mark.parametrize("timeout", [0, -1])
def test_a_timeout_that_is_not_positive_is_rejected(timeout: float) -> None:
    """Check the helper refuses a timeout that leaves no time to run."""
    with pytest.raises(ValueError, match="positive"):
        isaacsim_test.run_in_subprocess(__file__, "_wait_forever", timeout=timeout)
