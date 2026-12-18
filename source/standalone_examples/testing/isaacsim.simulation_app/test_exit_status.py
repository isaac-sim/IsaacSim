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

"""Check SimulationApp shutdown with real subprocess exit codes."""

from __future__ import annotations

import code
import signal
import subprocess
import sys
from pathlib import Path
from types import FrameType, TracebackType

_STARTUP_FAILURE = "Injected failure after Kit startup"
_SCRIPT_FAILURE = "Injected uncaught script failure"
# Printed by SimulationApp.close() only on the path that runs the stage and profiler cleanup.
_GRACEFUL_CLOSE = "Simulation App Shutting Down"


def _custom_sigint_handler(_signum: int, _frame: FrameType | None) -> None:
    """Exit with the application handler's distinct status.

    Args:
        _signum: The interrupt signal number.
        _frame: The interrupted Python frame.
    """
    print("Application SIGINT handler ran", flush=True)
    sys.exit(3)


def _custom_exception_hook(
    exc_type: type[BaseException], exc_value: BaseException, exc_traceback: TracebackType | None
) -> None:
    """Mark that the application exception hook ran and print the traceback.

    Args:
        exc_type: The reported exception type.
        exc_value: The reported exception.
        exc_traceback: The reported traceback, if available.
    """
    print("Application exception hook ran", flush=True)
    sys.__excepthook__(exc_type, exc_value, exc_traceback)


def _run_child(scenario: str) -> None:
    """Launch SimulationApp and exercise the selected shutdown path.

    Args:
        scenario: The child process scenario to run.
    """
    if scenario == "default-sigint":
        # Don't inherit SIG_IGN from a launcher that started this test in the background.
        signal.signal(signal.SIGINT, signal.default_int_handler)
    elif scenario == "custom-sigint":
        signal.signal(signal.SIGINT, _custom_sigint_handler)
    elif scenario == "ignored-sigint":
        signal.signal(signal.SIGINT, signal.SIG_IGN)
    elif scenario in ("uncaught-exception", "caught-exception-hook", "caught-console-exception"):
        sys.excepthook = _custom_exception_hook

    from isaacsim import SimulationApp

    config = {"headless": True, "fast_shutdown": True, "enable_crashreporter": False}
    if scenario == "constructor-exception":

        class StartupFailureApp(SimulationApp):
            """Inject an exception during setup after the Kit application starts."""

            def _prepare_ui(self) -> None:
                """Fail after confirming that the Kit application is running."""
                assert self.is_running(), "Kit must start before injecting the constructor failure"
                raise RuntimeError(_STARTUP_FAILURE)

        StartupFailureApp(config)
        raise AssertionError("SimulationApp construction unexpectedly succeeded")

    app = SimulationApp(config)
    print("SimulationApp constructed", flush=True)
    if scenario == "late-exception-hook":
        sys.excepthook = _custom_exception_hook
    if scenario in ("uncaught-exception", "late-exception-hook"):
        raise RuntimeError(_SCRIPT_FAILURE)
    if scenario == "caught-exception-hook":
        try:
            raise RuntimeError(_SCRIPT_FAILURE)
        except RuntimeError as exc:
            sys.excepthook(type(exc), exc, exc.__traceback__)
        print("Application continued after reporting a caught exception", flush=True)
        return
    if scenario == "caught-console-exception":
        code.InteractiveInterpreter().runsource("1 / 0")
        print("Application continued after a console exception", flush=True)
        return

    signal.raise_signal(signal.SIGINT)
    if scenario != "ignored-sigint":
        raise AssertionError("The SIGINT handler unexpectedly returned")
    print("Application continued after ignored SIGINT", flush=True)
    app.close()


def _check_exit_statuses() -> None:
    """Run one Kit process at a time and check its status and output."""
    # Each scenario: name, expected exit status, required output, output that must be absent.
    scenarios = (
        ("default-sigint", 128 + signal.SIGINT, ("SimulationApp constructed",), ()),
        ("custom-sigint", 3, ("Application SIGINT handler ran",), ()),
        ("ignored-sigint", 0, ("Application continued after ignored SIGINT",), ()),
        (
            "uncaught-exception",
            1,
            ("Application exception hook ran", f"RuntimeError: {_SCRIPT_FAILURE}", _GRACEFUL_CLOSE),
            (),
        ),
        (
            "late-exception-hook",
            1,
            ("Application exception hook ran", f"RuntimeError: {_SCRIPT_FAILURE}", _GRACEFUL_CLOSE),
            (),
        ),
        # A partly constructed app closes without cleanup.
        ("constructor-exception", 1, (f"RuntimeError: {_STARTUP_FAILURE}",), (_GRACEFUL_CLOSE,)),
        (
            "caught-exception-hook",
            0,
            ("Application exception hook ran", "Application continued after reporting a caught exception"),
            (),
        ),
        (
            "caught-console-exception",
            0,
            ("Application exception hook ran", "ZeroDivisionError", "Application continued after a console exception"),
            (),
        ),
    )
    for scenario, expected_status, markers, absent_markers in scenarios:
        # Inherit the launcher's runtime environment and bypass the shell wrapper,
        # which maps all nonzero statuses to 1.
        try:
            result = subprocess.run(
                [sys.executable, str(Path(__file__).resolve()), "--exit-status-child", scenario, *sys.argv[1:]],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                encoding="utf-8",
                errors="replace",
                timeout=120,
                check=False,
            )
        except subprocess.TimeoutExpired as exc:
            output = exc.stdout or ""
            if isinstance(output, bytes):
                # On Windows the output has already been decoded.
                output = output.decode("utf-8", errors="replace")
            raise AssertionError(f"{scenario}: child timed out. Last child output:\n{output[-6000:]}") from exc
        assert (
            result.returncode == expected_status
            and all(marker in result.stdout for marker in markers)
            and not any(marker in result.stdout for marker in absent_markers)
        ), (
            f"{scenario}: expected exit status {expected_status}, output {markers} and no {absent_markers}, "
            f"got exit status {result.returncode}. Last child output:\n{result.stdout[-6000:]}"
        )
        print(f"{scenario}: exit status {result.returncode}", flush=True)


if __name__ == "__main__":
    if sys.argv[1:2] == ["--exit-status-child"]:
        scenario = sys.argv[2]
        del sys.argv[1:3]
        _run_child(scenario)
    else:
        _check_exit_statuses()
