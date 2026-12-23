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

"""Pin the readiness policy that build, run, and test share between the CLI and the TUI."""

from __future__ import annotations

import asyncio
import contextlib
from collections.abc import Callable, Iterator

import pytest
from isaacsim_cli import main as cli
from isaacsim_cli.core.models import BackendError, Catalog, Example, Readiness
from isaacsim_cli.tui.app import ExamplesApp

EXAMPLE = Example("demo", "Demo", "A demo", "libraries/demo", "none", "python", tests=("smoke",))

BLOCKED = Readiness(False, "Blocked", "Install the SDK.", "details", can_prepare=False)
READY_BUILT = Readiness(True, runnable_examples=frozenset({"demo"}))
READY_UNBUILT = Readiness(True)
UNPREPARED = Readiness(False, "Needs preparation", can_prepare=True)


class Recorder:
    """Record every backend call made by one action.

    Args:
        start: Readiness reported before any operation.
        prepare_builds: Whether preparation also builds the example.
    """

    label = "Recorder"

    def __init__(self, start: Readiness, *, prepare_builds: bool = False) -> None:
        self.readiness, self.prepare_builds = start, prepare_builds
        self.calls: list[str] = []

    async def discover(self) -> Catalog:
        """Return a fixed catalog with one example.

        Returns:
            Catalog containing a single demo example.
        """
        return Catalog((EXAMPLE,), ())

    def capabilities(self, example: Example) -> frozenset[str]:
        """Return the set of supported actions.

        Args:
            example: The example to query.

        Returns:
            Set of action names.
        """
        return frozenset({"build", "run", "test"})

    @contextlib.contextmanager
    def operation(self) -> Iterator[None]:
        """Provide a no-op operation context."""
        yield

    async def acquire(self, example_id: str, emit: Callable[[str], None], *, on_phase: object = None) -> None:
        """Record an acquire call.

        Args:
            example_id: Example identifier.
            emit: Output callback.
            on_phase: Optional phase callback.
        """
        self.calls.append("acquire")

    async def validate_action(self, action: str, example_id: str) -> None:
        """Record a validation call.

        Args:
            action: Action name to validate.
            example_id: Example identifier.
        """
        self.calls.append(f"validate {action}")

    async def check_ready(self, example_id: str | None = None) -> Readiness:
        """Record a readiness check and return current state.

        Args:
            example_id: Optional example identifier.

        Returns:
            Current readiness state.
        """
        self.calls.append("check")
        return self.readiness

    async def prepare(
        self, emit: Callable[[str], None], example_id: str | None = None, *, on_phase: object = None
    ) -> int:
        """Record a prepare call and update readiness.

        Args:
            emit: Output callback.
            example_id: Optional example identifier.
            on_phase: Optional phase callback.

        Returns:
            Exit code.
        """
        self.calls.append("prepare")
        self.readiness = Readiness(True, runnable_examples=frozenset({"demo"}) if self.prepare_builds else frozenset())
        return 0

    async def execute(self, action: str, example_id: str, emit: Callable[[str], None]) -> int:
        """Record an action execution and update state for builds.

        Args:
            action: Action name to execute.
            example_id: Example identifier.
            emit: Output callback.

        Returns:
            Exit code.
        """
        self.calls.append(action)
        if action == "build":
            self.readiness = Readiness(True, runnable_examples=frozenset({"demo"}))
        return 0

    async def run(self, example_id: str, arguments: tuple[str, ...], emit: Callable[[str], None]) -> int:
        """Record a run call.

        Args:
            example_id: Example identifier.
            arguments: Command-line arguments.
            emit: Output callback.

        Returns:
            Exit code.
        """
        self.calls.append("run")
        return 0


STATES = {
    "built": (READY_BUILT, False),
    "unbuilt": (READY_UNBUILT, False),
    "prepare_builds": (UNPREPARED, True),
    "prepare_only": (UNPREPARED, False),
}


def run_cli(backend: Recorder, action: str) -> None:
    """Run one command through the terminal path.

    Args:
        backend: Backend under test.
        action: Command to run.
    """
    asyncio.run(cli._run_command(backend, action, "demo"))


async def run_tui(backend: Recorder, action: str) -> None:
    """Run one action through the TUI worker.

    Args:
        backend: Backend under test.
        action: Action to run.
    """
    app = ExamplesApp(backend)
    async with app.run_test() as pilot:
        await app._operation_worker.wait()
        async with asyncio.timeout(3):
            while app.selected is None:
                await pilot.pause()
        await pilot.pause()
        backend.calls.clear()
        app.action_operate(action)
        await app._operation_worker.wait()
        await pilot.pause()


CLI_POLICY = {
    # The CLI validates the action, prepares only when needed, and never builds explicitly for test.
    ("built", "build"): "acquire validate_build check build",
    ("built", "run"): "acquire validate_run check run",
    ("built", "test"): "acquire validate_test check test",
    ("unbuilt", "build"): "acquire validate_build check build",
    ("unbuilt", "run"): "acquire validate_run check build run",
    ("unbuilt", "test"): "acquire validate_test check test",
    ("prepare_builds", "build"): "acquire validate_build check prepare check",
    ("prepare_builds", "run"): "acquire validate_run check prepare check run",
    ("prepare_builds", "test"): "acquire validate_test check prepare check test",
    ("prepare_only", "build"): "acquire validate_build check prepare check build",
    ("prepare_only", "run"): "acquire validate_run check prepare check build run",
    ("prepare_only", "test"): "acquire validate_test check prepare check test",
}
TUI_POLICY = {
    # The TUI follows the CLI policy, then refreshes readiness after any build or test.
    ("built", "build"): "acquire validate_build check build check",
    ("built", "run"): "acquire validate_run check run",
    ("built", "test"): "acquire validate_test check test check",
    ("unbuilt", "build"): "acquire validate_build check build check",
    ("unbuilt", "run"): "acquire validate_run check build run check",
    ("unbuilt", "test"): "acquire validate_test check test check",
    ("prepare_builds", "build"): "acquire validate_build check prepare check check",
    ("prepare_builds", "run"): "acquire validate_run check prepare check run check",
    ("prepare_builds", "test"): "acquire validate_test check prepare check test check",
    ("prepare_only", "build"): "acquire validate_build check prepare check build check",
    ("prepare_only", "run"): "acquire validate_run check prepare check build run check",
    ("prepare_only", "test"): "acquire validate_test check prepare check test check",
}


def recorded(backend: Recorder) -> str:
    """Return the call sequence in the policy tables' format.

    Args:
        backend: Backend that served one action.

    Returns:
        Space-separated calls, with the validated action joined to its call.
    """
    return " ".join(call.replace(" ", "_") for call in backend.calls)


@pytest.mark.parametrize(("state", "action"), list(CLI_POLICY))
def test_cli_readiness_policy(state: str, action: str) -> None:
    """Pin the current CLI policy for every readiness state.

    Args:
        state: Name of the starting readiness state.
        action: Command under test.
    """
    backend = Recorder(STATES[state][0], prepare_builds=STATES[state][1])
    run_cli(backend, action)
    assert recorded(backend) == CLI_POLICY[state, action]


@pytest.mark.parametrize(("state", "action"), list(TUI_POLICY))
async def test_tui_readiness_policy(state: str, action: str) -> None:
    """Pin the current TUI policy for every readiness state.

    Args:
        state: Name of the starting readiness state.
        action: Action under test.
    """
    backend = Recorder(STATES[state][0], prepare_builds=STATES[state][1])
    await run_tui(backend, action)
    assert recorded(backend) == TUI_POLICY[state, action]


@pytest.mark.parametrize("action", ["build", "run", "test"])
def test_cli_stops_when_setup_cannot_be_prepared(action: str) -> None:
    """An unpreparable selection fails before any build with the backend's details.

    Args:
        action: Command under test.
    """
    backend = Recorder(BLOCKED)
    with pytest.raises(BackendError, match="details"):
        run_cli(backend, action)
    assert recorded(backend) == f"acquire validate_{action} check"


@pytest.mark.parametrize("action", ["build", "run", "test"])
async def test_tui_shows_setup_instructions_when_setup_cannot_be_prepared(action: str) -> None:
    """The TUI opens the setup screen instead of failing.

    Args:
        action: Action under test.
    """
    from isaacsim_cli.tui.screens import SetupScreen

    backend = Recorder(BLOCKED)
    app = ExamplesApp(backend)
    async with app.run_test() as pilot:
        await app._operation_worker.wait()
        async with asyncio.timeout(3):
            while app.selected is None:
                await pilot.pause()
        await pilot.pause()
        backend.calls.clear()
        app.action_operate(action)
        await app._operation_worker.wait()
        await pilot.pause()
        assert recorded(backend) == f"acquire validate_{action} check"
        assert isinstance(app.screen, SetupScreen)
