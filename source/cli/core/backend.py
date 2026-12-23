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

"""Backend contract and local checkout adapter using the example request worker."""

from __future__ import annotations

import asyncio
import contextlib
import json
import os
import signal
import subprocess
import sys
import tempfile
from collections.abc import Callable, Sequence
from dataclasses import replace
from pathlib import Path
from typing import IO

from isaacsim_cli.core.arguments import ACTIONS, validate_request
from isaacsim_cli.core.contract import request_file
from isaacsim_cli.core.models import (
    BackendError,
    Catalog,
    Example,
    ExampleError,
    ExampleRequest,
    Readiness,
    decode_catalog,
)
from isaacsim_cli.core.process import PosixProcess, Process, start_process, stop_process, stream_process

_CONFIGURATIONS = frozenset({"Debug", "Release"})
WORKER = "source/cli/core/_worker.py"
_METADATA_OPERATIONS = frozenset({"list", "requirements", "packaging", "catalog"})
_JSON_TIMEOUT_SECONDS = 30


def emit_terminal(text: str) -> None:
    """Print status text and select inherited subprocess output when used as a callback.

    Args:
        text: Literal text to display.
    """
    print(text, end="", flush=True)


def find_checkout_root(package_directory: Path) -> Path | None:
    """Detect checkout ownership only when the CLI runs from checkout sources.

    Args:
        package_directory: Directory containing the CLI package.

    Returns:
        Owning checkout root, or None for an installed package.
    """
    root = package_directory.parent.parent
    if root / "source/cli" == package_directory and (root / WORKER).is_file():
        return root
    return None


def run_in_checkout(root: Path, request: ExampleRequest, python: str | None = None) -> int:
    """Execute a request with the worker of the selected checkout and the caller's terminal streams.

    Metadata operations and an explicit interpreter start the worker directly. Other operations start it directly
    inside this checkout's locked examples-runner environment or with its validated developer Python. Otherwise
    the Pixi dispatcher prepares the examples-runner environment first. The worker starts in the checkout root,
    so relative request paths resolve there. The request file exists until the worker and any environment restart
    finish. On POSIX the worker shares the caller's process group, so terminal signals reach it directly. SIGTERM
    and SIGHUP sent to the caller alone are forwarded to the worker. Explicit installed DATA roots containing
    source/examples but no source/cli use the invoking CLI's worker and active interpreter. An authored source/cli
    tree must provide its own current worker; installed mode never substitutes host code for a broken checkout.

    Args:
        root: Checkout or snapshot root providing the worker.
        request: Validated example request.
        python: Interpreter that runs the worker, or None to select one.

    Returns:
        Worker exit code, or 128 plus the signal number when a signal ended the worker.

    Raises:
        BackendError: The checkout has no current worker or Pixi launcher, or the worker cannot be started.
    """
    worker = root / WORKER
    if (
        request.environment == "installed"
        and not os.path.lexists(root / "source/cli")
        and (root / "source/examples").is_dir()
    ):
        worker = Path(__file__).with_name("_worker.py")
        python = python or sys.executable
    if not worker.is_file():
        raise BackendError(f"No examples worker at {worker}. Select a current Isaac Sim checkout with --source-root.")
    environment = root / ".pixi/envs/examples-runner"
    if python is None and (
        request.operation in _METADATA_OPERATIONS
        or os.environ.get("PIXI_ENVIRONMENT_NAME") == "examples-runner"
        and Path(sys.prefix).resolve() == environment.resolve()
    ):
        python = sys.executable
    if python is None and request.environment != "installed":
        from isaacsim_cli.core.build import _check_developer_build

        try:
            _, developer_build = _check_developer_build(root, request.config, validate_sources=False)
        except (ExampleError, OSError):
            developer_build = None
        if developer_build is not None and Path(sys.executable).resolve() == developer_build.python.resolve():
            python = sys.executable
    pixi = root / ("tools/pixi.bat" if os.name == "nt" else "tools/pixi.sh")
    if python is None and not pixi.is_file():
        raise BackendError(f"No Pixi launcher at {pixi}. Select an Isaac Sim checkout with --source-root.")
    with request_file(request) as path:
        if python is None:
            command = [str(pixi), "run", "--locked", "-e", "examples-runner", "--", "python", "-B", "-u", str(worker)]
            command.append(str(path))
        else:
            command = [python, "-B", "-u", str(worker), str(path)]
        try:
            if os.name == "nt":
                return subprocess.call(command, cwd=root)
            process = subprocess.Popen(command, cwd=root)
        except OSError as error:
            raise BackendError(f"Cannot start examples worker: {error}") from error

        def forward(signum: int, _frame: object) -> None:
            with contextlib.suppress(ProcessLookupError):
                process.send_signal(signum)

        previous = {sig: signal.signal(sig, forward) for sig in (signal.SIGTERM, signal.SIGHUP)}
        try:
            status = process.wait()
        finally:
            for sig, handler in previous.items():
                signal.signal(sig, handler)
    return 128 - status if status < 0 else status


class LocalBackend:
    """Use a selected checkout and its request worker without importing workspace code.

    Args:
        root: Isaac Sim source checkout selected by the caller.
        python: Interpreter path relative to the caller, or a command on PATH, with worker dependencies installed.
        config: Existing developer build configuration, such as Release or Debug.
        require_worker: Require the worker of the checkout when opening the backend.
        build_root: Absolute example build root, or None for the worker default.
        overrides: Explicit Python dependency requirements for example requests.
        allow_incompatible: Whether overrides may violate dependency metadata.
    """

    def __init__(
        self,
        root: Path,
        python: str = sys.executable,
        config: str = "Release",
        *,
        require_worker: bool = True,
        build_root: Path | None = None,
        overrides: Sequence[str] = (),
        allow_incompatible: bool = False,
    ) -> None:
        config = config.capitalize()
        if config not in _CONFIGURATIONS:
            raise BackendError(f"Unsupported build configuration: {config}")
        self.root = root.expanduser().resolve()
        # Resolve caller-relative paths before changing cwd; preserve venv symlinks.
        interpreter = Path(python).expanduser()
        self.python = str(interpreter.absolute()) if os.path.dirname(python) or interpreter != Path(python) else python
        self.config = config
        self.build_root = build_root
        self.overrides = tuple(overrides)
        self.allow_incompatible = allow_incompatible
        self.worker = self.root / WORKER
        if require_worker and not self.worker.is_file():
            raise BackendError(
                f"No examples worker at {self.worker}. Select a current Isaac Sim checkout with --source-root."
            )
        self.label = f"Local checkout · {self.root} · {config}"

    def capabilities(self, example: Example) -> frozenset[str]:
        """Offer tests only for examples that declare test cases.

        Args:
            example: Example whose supported actions are requested.

        Returns:
            Supported action names for the example.
        """
        return frozenset({"build", "run", "test"} if example.tests else {"build", "run"})

    def _request(self, operation: str, selectors: Sequence[str] = (), **values: object) -> ExampleRequest:
        """Create the validated request of one operation in the developer environment of the checkout.

        Args:
            operation: Example operation to execute.
            selectors: Example or series selectors.
            **values: Other request fields.

        Returns:
            Validated example request.

        Raises:
            BackendError: The operation requires an example ID and none is given, or the request is invalid.
        """
        if operation in ACTIONS and not selectors:
            raise BackendError("Unsupported example action or ID")
        request = ExampleRequest(
            operation,
            str(self.root),
            self.config,
            environment="dev",
            build_root=self.build_root and str(self.build_root),
            python_overrides=self.overrides,
            allow_incompatible_dependencies=self.allow_incompatible,
            no_build=operation == "run",
            selectors=tuple(selectors),
        )
        request = replace(request, **values)
        try:
            validate_request(request)
        except ValueError as error:
            raise BackendError(str(error)) from error
        return request

    def _command(self, request: ExampleRequest, request_path: Path) -> list[str]:
        """Return the worker command line of a request file.

        Args:
            request: Example request.
            request_path: File containing the request.

        Returns:
            Executable and worker arguments.
        """
        return [self.python, "-u", str(self.worker), str(request_path)]

    def _environment(self) -> dict[str, str]:
        """Return the environment inherited by owned subprocesses."""
        return {**os.environ, "PYTHONDONTWRITEBYTECODE": "1", "PYTHONUNBUFFERED": "1", "PYTHONIOENCODING": "utf-8"}

    async def _start(self, command: list[str], *, capture: bool = True, stderr: IO[bytes] | None = None) -> Process:
        return await start_process(command, self.root, self._environment(), capture=capture, stderr=stderr)

    async def _read_json(self, request: ExampleRequest) -> object:
        """Read one bounded-time machine-readable response from the worker.

        Args:
            request: Example request.

        Returns:
            Decoded JSON document.

        Raises:
            BackendError: The worker fails or times out, or returns an unsupported or invalid JSON document.
        """
        operation = request.operation
        with request_file(request) as path, tempfile.TemporaryFile() as errors:
            process = await self._start(self._command(request, path), stderr=errors)
            try:
                output, _ = await asyncio.wait_for(process.communicate(), timeout=_JSON_TIMEOUT_SECONDS)
            except BaseException as error:
                await stop_process(process)
                if isinstance(error, asyncio.TimeoutError):
                    raise BackendError(
                        f"Examples {operation} timed out after {_JSON_TIMEOUT_SECONDS} seconds."
                    ) from error
                raise
            finally:
                if isinstance(process, PosixProcess):
                    process.reap()
            errors.seek(0)
            diagnostics = errors.read()
        if process.returncode:
            details = (output + diagnostics).decode("utf-8", errors="replace")[-8000:].strip()
            raise BackendError(details or f"Examples {operation} failed with exit code {process.returncode}.")
        try:
            document = json.loads(output)
            if operation == "requirements" and (not isinstance(document, dict) or document.get("schema_version") != 2):
                raise BackendError("Unsupported requirements response. Update isaacsim-cli and the selected checkout.")
            return document
        except ValueError as error:
            raise BackendError("Worker did not return a valid JSON listing. Update the selected checkout.") from error

    async def discover(self) -> Catalog:
        """Read validated metadata without requiring a developer build.

        Returns:
            Examples and series available from the selected sources.
        """
        return decode_catalog(await self._read_json(self._request("list")))

    async def check_ready(self, example_id: str | None = None) -> Readiness:
        """Ask the worker for shared prerequisites and runnable example IDs.

        Args:
            example_id: Example or series selector, or None for shared prerequisites.

        Returns:
            Prerequisite status and runnable example IDs.

        Raises:
            BackendError: The readiness response is unsupported or invalid.
        """
        document = await self._read_json(self._request("check"))
        if not isinstance(document, dict) or document.get("schema_version") != 1:
            raise BackendError("Unsupported readiness response. Update the selected checkout.")
        if not isinstance(document.get("ready"), bool) or any(
            not isinstance(document.get(key), str) for key in ("message", "instructions", "details")
        ):
            raise BackendError("Invalid readiness response from the examples worker.")
        runnable = document.get("runnable_examples")
        if not isinstance(runnable, list) or any(not isinstance(item, str) for item in runnable):
            raise BackendError("Invalid runnable examples in readiness response.")
        return Readiness(
            document["ready"],
            document["message"],
            document["instructions"],
            document["details"],
            can_prepare=not document["ready"],
            runnable_examples=frozenset(runnable),
        )

    def operation(self) -> contextlib.AbstractContextManager:
        """Hold no lock; a checkout is not changed by other CLI processes.

        Returns:
            A context manager that does nothing.
        """
        return contextlib.nullcontext()

    async def acquire(
        self, example_id: str, emit: Callable[[str], None], *, on_phase: Callable[[str], None] | None = None
    ) -> None:
        """Do nothing because a checkout already contains its sources.

        Args:
            example_id: Example or series selector.
            emit: Callback receiving literal output chunks.
            on_phase: Unused progress callback.
        """

    async def validate_action(self, action: str, example_id: str) -> None:
        """Accept every action because the worker rejects unsupported ones when it executes.

        Args:
            action: Example action to validate.
            example_id: Example or series selector.
        """

    async def prepare(
        self,
        emit: Callable[[str], None],
        example_id: str | None = None,
        *,
        on_phase: Callable[[str], None] | None = None,
    ) -> int:
        """Use the same build driver as root build.sh libraries and build.bat libraries.

        Args:
            emit: Callback receiving literal output chunks.
            example_id: Example or series selector, or None for shared prerequisites.
            on_phase: Unused progress callback.

        Returns:
            Preparation exit code.

        Raises:
            BackendError: The checkout has no library build driver.
        """
        driver = self.root / "tools/pixi_run.py"
        if not driver.is_file():
            raise BackendError(f"No library build driver at {driver}")
        flag = "-d" if self.config == "Debug" else "-r"
        return await self._stream_command([self.python, "-u", str(driver), "libraries", "--", flag], emit)

    async def execute(self, action: str, example_id: str, emit: Callable[[str], None]) -> int:
        """Stream bounded output chunks and clean up the process tree on cancellation.

        Args:
            action: Example action to execute.
            example_id: Example or series selector for the operation.
            emit: Callback receiving literal output chunks.

        Returns:
            Exit code from the selected action.

        Raises:
            BackendError: The action is not ``build`` or ``test``.
        """
        if action not in {"build", "test"}:
            raise BackendError("Use the streaming run operation for Run.")
        return await self._stream_request(self._request(action, [example_id] if example_id else []), emit)

    async def _stream_request(self, request: ExampleRequest, emit: Callable[[str], None]) -> int:
        """Stream the worker of a request whose file exists until the worker exits."""
        with request_file(request) as path:
            return await self._stream_command(self._command(request, path), emit)

    async def _stream_command(self, command: list[str], emit: Callable[[str], None]) -> int:
        """Stream an owned subprocess and reap its process tree on cancellation."""
        process = await self._start(command, capture=emit is not emit_terminal)
        return await stream_process(process, emit)

    async def run(self, example_id: str, arguments: tuple[str, ...], emit: Callable[[str], None]) -> int:
        """Stream a run through the same owned process lifecycle as builds and tests.

        Args:
            example_id: Example or series selector for the operation.
            arguments: Literal arguments forwarded to the selected command.
            emit: Callback receiving literal output chunks.

        Returns:
            Example process exit code.
        """
        request = self._request("run", [example_id] if example_id else [], arguments=arguments)
        return await self._stream_request(request, emit)
