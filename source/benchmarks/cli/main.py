# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Measure installed CLI subprocesses against a disposable offline release."""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import tempfile
from pathlib import Path

from fixture import _release
from isaacsim.performance.benchmarking import benchmark


def _state(workspace: Path) -> bytes:
    """Read a workspace's ready state.

    Args:
        workspace: Workspace directory.

    Returns:
        Raw saved state.

    Raises:
        RuntimeError: The saved state is not ready.
    """
    state = (workspace / ".isaacsim/active.json").read_bytes()
    if json.loads(state).get("ready") is not True:
        raise RuntimeError(f"Workspace is not ready: {workspace}")
    return state


def _environment(python: Path, root: Path) -> dict[str, str]:
    """Isolate measured children from user configuration and the harness's source paths."""
    return {
        "PATH": os.pathsep.join((str(python.parent), os.defpath)),
        "HOME": str(root),
        "LANG": "C.UTF-8",
        "LC_ALL": "C.UTF-8",
        "PYTHONDONTWRITEBYTECODE": "1",
        "PIP_CONFIG_FILE": os.devnull,
        "GIT_CONFIG_NOSYSTEM": "1",
        "GIT_CONFIG_GLOBAL": os.devnull,
    }


class Workload:
    """Run fresh installed CLI processes with fixture preparation outside each sample.

    Args:
        scenario: Benchmark scenario: startup, first-use, or ready-run.
        cli: Path to the installed CLI launcher.
        python: Path to the interpreter named by the launcher.
        packaging_wheel: Path to the wheel used by the first-use and ready-run fixtures.
        timeout: Timeout in seconds for each installed CLI command and interpreter check.
        identity_output: Path to the identity report. An empty path skips the report.

    Example:

        .. code-block:: python

            from isaacsim.performance.benchmarking import benchmark
            from main import Workload

            target = benchmark.subsystem("cli_startup", warmup_samples=0, measured_samples=1)(Workload)
            result = benchmark.run(
                target,
                parameters={"scenario": "startup", "cli": "/venv/bin/isaacsim-cli", "python": "/venv/bin/python"},
                save=False,
            )
            assert result["status"]["valid"]
    """

    def __init__(
        self,
        scenario: str = "ready-run",
        cli: str = "",
        python: str = "",
        packaging_wheel: str = "",
        timeout: float = 300.0,
        identity_output: str = "",
    ) -> None:
        self.scenario = scenario
        self.cli, self.python = Path(cli).absolute(), Path(python).absolute()
        self.packaging_wheel = Path(packaging_wheel)
        self.timeout, self.identity_output = timeout, identity_output
        self.temporary: tempfile.TemporaryDirectory | None = None
        self.number = 0

    def setup(self) -> None:
        """Check the launcher interpreter and prepare an isolated local release.

        Raises:
            RuntimeError: The launcher fails validation, a command fails, or the workspace is not ready.
            OSError: The launcher or fixture files cannot be accessed, or a process cannot start.
            subprocess.CalledProcessError: A fixture command exits unsuccessfully.
            subprocess.TimeoutExpired: An interpreter check or workspace preparation command times out.
            json.JSONDecodeError: Interpreter metadata or ready workspace state is not valid JSON.
        """
        self.temporary = tempfile.TemporaryDirectory(prefix="isaacsim-cli-benchmark-")
        self.root = Path(self.temporary.name)
        self.env = _environment(self.python, self.root)
        with self.cli.open("rb") as launcher:
            if launcher.readline().rstrip(b"\r\n") != f"#!{self.python}".encode():
                raise RuntimeError("The CLI launcher must use the specified installed interpreter")
        identity = json.loads(
            self._call(
                [
                    str(self.python),
                    "-I",
                    "-c",
                    "import importlib.metadata as m,json,sys; from isaacsim_cli import __version__; "
                    "print(json.dumps({'python_version':sys.version,'cli_version':__version__,"
                    "'packages':{n:m.version(n) for n in ('isaacsim-cli','packaging','pip')}}))",
                ]
            ).stdout
        )
        self.expected = identity["cli_version"]
        self.command = [str(self.cli), "--version"]
        if self.scenario != "startup":
            self.release = _release(self.root, self.packaging_wheel.resolve())
            if self.scenario == "ready-run":
                self.workspace = self.root / "ready"
                self._download()
                self._call(self._build())
                self.ready_state = _state(self.workspace)
                self.command = [str(self.cli), "run", "alpha", "--workspace", str(self.workspace)]
        identity.update(
            {
                "cli_launcher": str(self.cli),
                "python_executable": str(self.python),
            }
        )
        if self.identity_output:
            Path(self.identity_output).write_text(json.dumps(identity, indent=2) + "\n", encoding="utf-8")

    def prepare_sample(self) -> None:
        """Download a fresh workspace outside the first-use build measurement.

        Raises:
            RuntimeError: The download fails or the workspace already contains an environment.
            OSError: The download process cannot start.
            subprocess.TimeoutExpired: The download times out.
        """
        if self.scenario == "first-use":
            self.workspace = self.root / f"workspace-{self.number}"
            self.number += 1
            self._download()
            if (self.workspace / ".isaacsim/active.json").exists():
                raise RuntimeError("Fresh workspace already has an environment")
            self.command = self._build()

    def run(self) -> None:
        """Measure process exit and output capture, then validate the result.

        Raises:
            RuntimeError: The command fails, or its output or workspace state fails validation.
            OSError: The process cannot start or the workspace state cannot be read.
            subprocess.TimeoutExpired: The command times out.
            json.JSONDecodeError: The ready state is not valid JSON.
        """
        with benchmark.measure("process"):
            result = self._call(self.command)
        if self.scenario == "startup" and result.stdout != f"isaacsim-cli {self.expected}\n":
            raise RuntimeError(f"Unexpected CLI version: {result.stdout!r}")
        if self.scenario == "first-use":
            _state(self.workspace)
        if self.scenario == "ready-run":
            if result.stdout != "Run\nVALUE 42\n":
                raise RuntimeError(f"Unexpected ready output: {result.stdout!r}")
            if _state(self.workspace) != self.ready_state:
                raise RuntimeError("Ready workspace state changed during execution")

    def teardown(self) -> None:
        """Remove temporary fixtures, including after failed setup or measurement.

        Raises:
            OSError: The fixture directory cannot be removed.
        """
        if self.temporary is not None:
            self.temporary.cleanup()

    def _call(self, command: list[str]) -> subprocess.CompletedProcess[str]:
        """Run a command with the workload's environment and timeout.

        Args:
            command: Executable and arguments.

        Returns:
            Completed process with captured text output.

        Raises:
            RuntimeError: The command exits unsuccessfully.
        """
        try:
            return subprocess.run(
                command, cwd=self.root, env=self.env, capture_output=True, text=True, timeout=self.timeout, check=True
            )
        except subprocess.CalledProcessError as error:
            raise RuntimeError(f"{error}\n{(error.stderr or error.stdout or '').strip()}") from error

    def _download(self) -> None:
        """Acquire the local fixture without timing its checkout."""
        self._call(
            [
                str(self.cli),
                "download",
                "alpha",
                "--release-url",
                self.release.as_uri(),
                "--output",
                str(self.workspace),
                "--yes",
            ]
        )

    def _build(self) -> list[str]:
        """Return the installed CLI build command for the current workspace."""
        return [str(self.cli), "build", "alpha", "--workspace", str(self.workspace), "--yes"]


def main() -> int:
    """Run one installed CLI scenario and save its standard benchmark report.

    Returns:
        Zero for a valid report and one for an invalid report.

    Raises:
        SystemExit: The command line requests help or contains invalid arguments.
        OSError: The output directory or report cannot be written.

    Example:

        .. code-block:: python

            # Run from the benchmark directory with the required command-line arguments.
            from main import main

            raise SystemExit(main())
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=("startup", "first-use", "ready-run"), default="ready-run")
    for name in ("cli", "python", "packaging-wheel"):
        parser.add_argument("--" + name, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--samples", type=int, default=20)
    parser.add_argument("--timeout", type=float, default=300.0)
    args = parser.parse_args()
    if args.samples < 1 or not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("Samples and timeout must be positive and finite")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    workload = benchmark.subsystem(
        "benchmarks.cli." + args.scenario.replace("-", "_"),
        warmup_samples=1,
        measured_samples=args.samples,
    )(Workload)
    parameters = {key: value for key, value in vars(args).items() if key not in {"samples", "output"}}
    parameters["identity_output"] = str(args.output.with_suffix(".identity.json"))
    result = benchmark.run(workload, parameters=parameters, output=args.output)
    return 0 if result["status"]["valid"] else 1


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130) from None
