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

"""Run selected Linux tutorial workflows through a configured checkout or an installed CLI."""

from __future__ import annotations

import argparse
import contextlib
import ctypes
import json
import lzma
import math
import os
import re
import shutil
import signal
import sys
import tempfile
import time
import zipfile
import zlib
from pathlib import Path
from typing import NamedTuple

from packaging.metadata import parse_email
from packaging.requirements import Requirement
from packaging.utils import parse_wheel_filename

from source.cli.core import pixi_bootstrap
from source.cli.core.build import _check_developer_build, _developer_environment_lock
from source.cli.core.output import _JUnitReport
from source.cli.core.process import _interrupt_on_termination, _is_redirected_directory, _run_captured
from source.libraries.testing.examples.run_examples_test import _copy_authored_tree
from tools.isaacsim_libraries.docs.page_code import named_code_blocks, read_registry

_ROOT = Path(__file__).resolve().parents[4]
_CHILDREN = Path("/proc/thread-self/children")
_BUILD = Path("_build/isaacsim-libraries-release")
_AUTHOR = "falling_cube.author_cube"
_SIMULATE = "falling_cube.simulate_cube"
_NEWTON = "orchestration.falling_cube"
_DRIVE = "motion_generation.differential_drive"
_IMU = "physics_sensors.imu_sensor"
_TUTORIALS = {
    "falling-cube-workflow": (_AUTHOR, _SIMULATE, _NEWTON),
    "mobile-robot-drive": (_DRIVE,),
    "physics-sensor-readings": (_IMU,),
}
# Only the reviewed examples accept passthrough arguments.
_OPTIONS = {_NEWTON: ("--", "--engine", "newton", "--device", "cpu")}


class _Step(NamedTuple):
    """One reviewed tutorial command and its source location."""

    origin: str
    action: str
    example: str
    arguments: tuple[str, ...]


def _steps(root: Path, tutorial: str, route: str) -> list[_Step]:
    """Validate every selected command before starting a workflow.

    Args:
        root: Repository checkout.
        tutorial: Selected tutorial stem.
        route: Source checkout or installed CLI route.

    Returns:
        Commands in page order, excluding the launcher.

    Raises:
        ValueError: A block is absent, ambiguous, out of order or outside the supported command grammar.
    """
    page = f"docs/isaacsim_libraries/tutorials/{tutorial}.rst"
    if page not in read_registry(root)[1]:
        raise ValueError(f"{page}: register this tutorial in inline_snippets.toml")
    blocks = named_code_blocks(root, page)
    if route == "source":
        language, launcher, actions = "bash", "./isaacsim-cli.sh", ("build", "run")
    else:
        language, launcher, actions = "console", "isaacsim-cli", ("run",)
    steps = []
    previous = 0
    for example in _TUTORIALS[tutorial]:
        slug = example.replace(".", "-").replace("_", "-")
        name = f"tutorial-{slug}-{route}"
        if name not in blocks:
            raise ValueError(f"{page}: missing :name: {name}")
        block = blocks[name]
        lines = block.text.split("\n")
        if (
            block.page != root / page
            or block.kind != "code-block"
            or block.language != language
            or block.line <= previous
            or len(lines) != len(actions)
        ):
            raise ValueError(f"{block.page}:{block.line}: expected {name} in order with {language} {actions}")
        previous = block.line
        for offset, (action, line) in enumerate(zip(actions, lines, strict=True)):
            origin = f"{page}:{block.text_line + offset}"
            words = line.split()
            options = _OPTIONS.get(example, ()) if action == "run" else ()
            if (
                not line.isascii()
                or not line.isprintable()
                or words[:3] != [launcher, action, example]
                or tuple(words[3:]) != options
            ):
                raise ValueError(f"{origin}: unexpected {route} command for {action} {example}: {line!r}")
            steps.append(_Step(origin, words[1], words[2], tuple(words[3:])))
    return steps


_NUMBER = r"(-?\d+\.\d+)"
_VECTOR = rf"\[ *{_NUMBER}, *{_NUMBER}, *{_NUMBER}\]"


def _reading(output: str, label: str, pattern: str) -> tuple[float, ...]:
    """Read a complete measurement line, including units.

    Args:
        output: Command output or one IMU sample.
        label: Required line prefix.
        pattern: Full format of the value and units.

    Returns:
        Numeric fields in display order.

    Raises:
        ValueError: The reading is missing, duplicated or malformed.
    """
    lines = [line for line in output.splitlines() if line.startswith(label)]
    if len(lines) != 1 or not (match := re.fullmatch(pattern, lines[0].removeprefix(label).strip())):
        raise ValueError(f"Expected one reading for {label!r}, got {lines}")
    print(lines[0], flush=True)
    return tuple(map(float, match.groups()))


def _verify_imu(output: str) -> None:
    """Check that each timestamp has the angular velocity and specific force of its phase.

    Args:
        output: Combined IMU command output.

    Raises:
        ValueError: A phase, sample time, unit or measured vector is incorrect.
    """
    prefix = "[isaacsim.examples.physics_sensors.imu_sensor]"
    samples = "\n".join(line.removeprefix(prefix).strip() for line in output.splitlines() if line.startswith(prefix))
    phases = re.split(r"^(Free fall|At rest) at t = ", samples, flags=re.MULTILINE)
    if phases[1::2] != ["Free fall", "At rest"]:
        raise ValueError("Expected free fall followed by rest")
    previous = 0.0
    for phase, sample, spin, gravity in zip(phases[1::2], phases[2::2], (3.0, 0.0), (0.0, 9.81), strict=True):
        stamp = re.fullmatch(rf"{_NUMBER} s:", sample.splitlines()[0] if sample else "")
        if not stamp or not previous < float(stamp[1]) < math.inf:
            raise ValueError(f"Expected increasing positive times in seconds at {phase}")
        print(f"{phase} at t = {stamp[1]} s", flush=True)
        previous = float(stamp[1])
        velocity = _reading(sample, "sensor angular velocity", rf"{_VECTOR} rad/s")
        force = _reading(sample, "sensor specific force", rf"{_VECTOR} m/s\^2")
        if math.dist(velocity, (0, 0, spin)) > 0.2 or math.dist(force, (0, 0, gravity)) > 0.1:
            raise ValueError(f"{phase}: unexpected angular velocity {velocity} rad/s or specific force {force} m/s^2")


def _verify(example: str, output: str, *, reverse: bool = False) -> None:
    """Check measured outcomes even when the launcher reports success.

    Args:
        example: Reviewed example ID.
        output: Combined command output.
        reverse: Whether the documented yaw edit has been made.

    Raises:
        ValueError: A reading is missing, malformed or outside its tolerance.
    """
    if example == _IMU:
        _verify_imu(output)
    elif example == _DRIVE:
        (y,) = _reading(output, "Robot displacement along Y:", rf"{_NUMBER} m\.")
        if not math.isfinite(y) or (y >= -0.05 if reverse else y <= 0.05):
            raise ValueError(f"Expected a {'right' if reverse else 'left'} turn, got Y displacement {y} m")
    elif example == _AUTHOR:
        position = _reading(output, "Authored /World/Cube at", rf"\({_NUMBER}, {_NUMBER}, {_NUMBER}\)\.")
        if position != (0, 0, 2):
            raise ValueError(f"Expected cube at (0, 0, 2), got {position}")
    elif example == _SIMULATE:
        start, end = _reading(output, "Cube height:", rf"{_NUMBER} -> {_NUMBER}\.")
        if abs(start - 2) > 0.01 or abs(end - 0.5) > 0.05:
            raise ValueError(f"Expected the cube to fall from 2 to 0.5 m, got {start} to {end}")
    elif example == _NEWTON:
        _reading(output, "Newton model device:", "cpu")
        (height,) = _reading(output, "Published cube height after 2.0 s:", rf"{_NUMBER}\.")
        if abs(height - 0.5) > 0.05:
            raise ValueError(f"Expected a published height near 0.5 m, got {height}")
    else:
        raise ValueError(f"Unsupported tutorial example {example}")


def _reap_workers() -> None:
    """Reap detached CLI workers adopted by this dedicated Linux subreaper.

    Raises:
        RuntimeError: A worker survived forced cleanup.
    """
    # The installed CLI can start a worker in a new session. A process-group signal cannot reach it.
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline + 5:
        try:
            pid, _ = os.waitpid(-1, os.WNOHANG)
        except ChildProcessError:
            return
        if not pid:
            if time.monotonic() >= deadline:
                for child in _CHILDREN.read_text(encoding="ascii").split():
                    with contextlib.suppress(ProcessLookupError):
                        os.kill(int(child), signal.SIGKILL)
            time.sleep(0.05)
    raise RuntimeError("Tutorial workers did not stop")


def _run(command: list[str], cwd: Path, timeout: int) -> str:
    """Run a reviewed command without inheriting package credentials or a checkout's Python path.

    Args:
        command: Validated argv with an absolute launcher path.
        cwd: Isolated working directory.
        timeout: Time limit in seconds.

    Returns:
        Standard output and standard error.

    Raises:
        RuntimeError: The command failed or exceeded the time limit.
    """
    keep = ("HOME", "PATH", "DISPLAY", "XAUTHORITY", "XDG_RUNTIME_DIR", "CUDA_VISIBLE_DEVICES", "ISAACSIM_ASSET_ROOT")
    environment = {name: os.environ[name] for name in keep if name in os.environ}
    environment.update(
        PYTHONNOUSERSITE="1",
        PYTHONDONTWRITEBYTECODE="1",
        PIP_CONFIG_FILE=os.devnull,
        PIXI_OFFLINE="true",
        PIXI_NO_INSTALL="true",
        PIP_NO_INDEX="1",
        PIP_DISABLE_PIP_VERSION_CHECK="1",
    )
    try:
        result = _run_captured(command, cwd, environment, timeout)
    finally:
        # A termination request during the grace period must not strand the detached worker.
        previous = signal.pthread_sigmask(signal.SIG_BLOCK, {signal.SIGTERM, signal.SIGHUP, signal.SIGINT})
        try:
            _reap_workers()
        finally:
            signal.pthread_sigmask(signal.SIG_SETMASK, previous)
    output = result.stdout + "\n" + result.stderr
    if result.timed_out or result.returncode:
        status = f"timed out after {timeout}s" if result.timed_out else f"exited {result.returncode}"
        raise RuntimeError(f"{command[1]} {status}\n{output[-2000:]}")
    return output


def _check_pixi() -> None:
    """Require the pinned Pixi and a provisioned examples environment before running the shell launcher.

    Raises:
        RuntimeError: The checkout is missing the verified executable or runner environment.
    """
    platform = pixi_bootstrap._detect_platform()
    release = pixi_bootstrap._load_release(_ROOT / "source/cli/core" / pixi_bootstrap.BOOTSTRAP_METADATA, platform)
    binary = _ROOT / pixi_bootstrap.CACHE_DIRECTORY / release.version / platform / "pixi"
    python = _ROOT / ".pixi/envs/examples-runner/bin/python"
    if (
        not os.access(python, os.X_OK)
        or not os.access(binary, os.X_OK)
        or pixi_bootstrap._compute_sha256(binary) != release.sha256
    ):
        raise RuntimeError("Prepare the pinned Pixi and examples environment with ./isaacsim-cli.sh --version first")


def _checkout(root: Path) -> Path:
    """Copy developer inputs and select an already built Release environment.

    Args:
        root: Disposable checkout containing the authored examples.

    Returns:
        Resolved developer environment directory.

    Raises:
        ValueError: A configure input is redirected or the Release build is stale.
    """
    _check_pixi()
    build = root / _BUILD
    build.mkdir(parents=True)
    for filename in ("CMakeCache.txt", "artifact-state.json"):
        shutil.copy2(_ROOT / _BUILD / filename, build / filename)
    artifact = json.loads((build / "artifact-state.json").read_text(encoding="utf-8"))
    if not isinstance(artifact, dict) or not isinstance(artifact.get("inputs"), dict):
        raise ValueError("Invalid Release build inputs in artifact-state.json. Run ./build.sh libraries -r")
    # Keep the source validation cache and other writable metadata private. Only the already
    # installed runtime directories are shared, under the checkout's developer environment lock.
    environment = build / "developer-environment"
    environment.mkdir()
    runtime = _ROOT / _BUILD / "developer-environment"
    if not runtime.is_dir() or _is_redirected_directory(runtime):
        raise ValueError(f"Developer environment is missing or redirected: {runtime}")
    for entry in runtime.iterdir():
        (environment / entry.name).symlink_to(entry)
    _copy_authored_tree(_ROOT / "source/libraries", root / "source/libraries")
    _copy_authored_tree(_ROOT / "source/cli", root / "source/cli")
    for name in artifact["inputs"]:
        path = Path(name)
        if path.is_absolute() or ".." in path.parts or (_ROOT / path).resolve() != _ROOT / path:
            raise ValueError(f"Unexpected build input {path}")
        if not (root / path).exists():
            (root / path).parent.mkdir(exist_ok=True, parents=True)
            shutil.copy2(_ROOT / path, root / path)
    # The CLI recognizes developer checkouts by .git and the library build driver.
    (root / ".git").mkdir()
    (root / ".pixi").symlink_to(_ROOT / ".pixi")
    status, developer = _check_developer_build(root, "Release")
    if developer is None:
        raise ValueError(f"{status['message']} Run ./build.sh libraries -r in {_ROOT}")
    return runtime.resolve()


def _check_wheels(directory: Path) -> None:
    """Reject source distributions and direct dependencies that can bypass an empty package index.

    Args:
        directory: Local wheelhouse for the installed CLI.

    Raises:
        ValueError: An input is missing, malformed or contains a direct dependency.
    """
    wheels = list(directory.iterdir())
    if not wheels:
        raise ValueError(f"Empty wheel directory: {directory}")
    for wheel in wheels:
        if not wheel.is_file() or wheel.suffix != ".whl":
            raise ValueError(f"Expected only wheel files in {directory}, found {wheel.name}")
        try:
            parse_wheel_filename(wheel.name)
            with zipfile.ZipFile(wheel) as archive:
                # Vendored packages may have their own nested metadata.
                (path,) = (name for name in archive.namelist() if re.fullmatch(r"[^/]+\.dist-info/METADATA", name))
                metadata, invalid = parse_email(archive.read(path))
            if invalid.get("requires-dist") or not metadata.get("name") or not metadata.get("version"):
                raise ValueError("Invalid metadata")
            direct = any(Requirement(spec).url for spec in metadata.get("requires_dist", []))
        except (ValueError, EOFError, zipfile.BadZipFile, zlib.error, lzma.LZMAError) as error:
            raise ValueError(f"Invalid wheel metadata: {wheel.name}") from error
        if direct:
            raise ValueError(f"Direct dependency in {wheel.name}. Supply wheels with index-based requirements.")


def _installed(root: Path, workspace: Path, args: argparse.Namespace) -> Path:
    """Bind an installed CLI to the copied collection and a copy of the release with an empty file index.

    Args:
        root: Copied example collection root.
        workspace: Empty workspace for the installed CLI.
        args: Local release and wheel paths, CLI executable and timeout.

    Returns:
        Directory for the installed Python environments.

    Raises:
        ValueError: The release is malformed or the workspace source or version differs.
    """
    if not args.release.is_file():
        raise ValueError(f"Expected a regular release catalog at {args.release}")
    release = json.loads(args.release.read_text(encoding="utf-8"))
    if not isinstance(release, dict) or not isinstance(release.get("version"), str) or not release["version"]:
        raise ValueError("Expected a release catalog with a version")
    _check_wheels(args.wheels)
    # The installed CLI uses isolated pip, which ignores PIP_NO_INDEX. Even a local index can
    # contain remote links. Leave the wheel directory as the only source of packages.
    index = root / "empty-index"
    index.mkdir()
    release.update(index_url=index.as_uri(), extra_index_urls=[])
    catalog = root / "release.json"
    catalog.write_text(json.dumps(release), encoding="utf-8")
    requirements = Path("source/libraries/system_requirements.toml")
    (root / requirements).parent.mkdir()
    shutil.copy2(_ROOT / requirements, root / requirements)
    _run(
        [
            str(args.cli),
            "init",
            "--source-root",
            str(root),
            "--workspace",
            str(workspace),
            "--wheels",
            str(args.wheels),
            "--release-url",
            catalog.as_uri(),
            "--yes",
        ],
        workspace,
        args.timeout,
    )
    saved = json.loads((workspace / "workspace.json").read_text(encoding="utf-8"))
    if not isinstance(saved, dict) or saved.get("version") != release["version"]:
        raise ValueError(f"Installed wheels do not match release {release['version']}")
    if saved.get("source") != {"kind": "local", "path": str(root)}:
        raise ValueError(f"Installed CLI did not bind the tutorial copy at {root}")
    return workspace / ".isaacsim/envs"


def _script(root: Path, example: str) -> Path:
    """Locate a regular script in the disposable copy without following redirects.

    Args:
        root: Disposable checkout.
        example: Reviewed series example ID.

    Returns:
        Absolute entry point path.

    Raises:
        ValueError: The script is missing or redirected.
    """
    script = root / "source/examples/series" / Path(*example.split(".")) / "main.py"
    if not script.is_file() or script.resolve() != script:
        raise ValueError(f"Expected a regular tutorial script at {script}")
    return script


def _reverse_turn(root: Path) -> None:
    """Perform the documented edit only on the copied robot example.

    Args:
        root: Disposable checkout.

    Raises:
        ValueError: The documented assignment is missing or ambiguous.
    """
    script = _script(root, _DRIVE)
    edited, count = re.subn(
        r"^YAW_RATE = 1\.0(?= *(?:#|$))", "YAW_RATE = -1.0", script.read_text(encoding="utf-8"), flags=re.MULTILINE
    )
    if count != 1:
        raise ValueError(f"{script}: expected one default YAW_RATE = 1.0")
    script.write_text(edited, encoding="utf-8")


def _lock_runtime(resources: contextlib.ExitStack, timeout: int) -> None:
    """Bound the wait for an in-progress library build in this Linux command-line process.

    Args:
        resources: Holds the shared developer lock through the tutorial.
        timeout: Maximum lock wait in seconds.

    Raises:
        TimeoutError: The developer environment remained busy.
    """

    def expired(_number: int, _frame: object) -> None:
        raise TimeoutError(f"Timed out after {timeout}s waiting for the developer environment lock")

    previous = signal.signal(signal.SIGALRM, expired)
    try:
        signal.alarm(timeout)
        resources.enter_context(_developer_environment_lock(_ROOT / _BUILD, exclusive=False))
    finally:
        signal.alarm(0)
        signal.signal(signal.SIGALRM, previous)


def _workflow(
    tutorial: str, args: argparse.Namespace, report: _JUnitReport, workspace: Path, resources: contextlib.ExitStack
) -> None:
    """Run one tutorial with shared state across its steps and an isolated example build.

    Args:
        tutorial: Registered pilot tutorial stem.
        args: Launch settings.
        report: Progress and JUnit writer.
        workspace: Temporary directory dedicated to this workflow.
        resources: Cleanup scope for the workflow.

    Raises:
        ValueError: The runtime came from a different installation or a measurement failed.
        RuntimeError: A command failed or timed out.
    """
    route = "installed" if args.cli else "source"
    root = workspace / "checkout"
    workspace = workspace / "workspace"
    workspace.mkdir()
    with report.case(tutorial, f"{route} preparation"):
        if not args.cli:
            _lock_runtime(resources, args.timeout)
        steps = _steps(_ROOT, tutorial, route)
        _copy_authored_tree(_ROOT / "source/examples", root / "source/examples")
        # Record provenance after the authored program finishes, only in its disposable copy.
        for example in _TUTORIALS[tutorial]:
            with _script(root, example).open("a", encoding="utf-8") as stream:
                stream.write(
                    '\nimport sys\nprint("Tutorial runtime:", sys.modules["isaacsim.context.local"].__file__)\n'
                )
        if args.cli:
            runtime = _installed(root, workspace, args)
            options = []
            launcher = args.cli
        else:
            runtime = _checkout(root)
            options = ["--source-root", str(root), "--build-root", str(workspace / "build")]
            launcher = _ROOT / "isaacsim-cli.sh"
    for reverse in ((False, True) if tutorial == "mobile-robot-drive" else (False,)):
        if reverse:
            with report.case(tutorial, f"{route} change YAW_RATE to -1.0"):
                _reverse_turn(root)
        for step in steps:
            detail = f"{route} {step.action} {step.example} {step.origin}"
            with report.case(tutorial, detail + (" negative yaw" if reverse else "")):
                command = [str(launcher), step.action, *options, step.example, *step.arguments]
                if step.action == "run" and step.example == _DRIVE:
                    command.extend(["--", "--headless"])
                output = _run(command, workspace, args.timeout)
                if step.action == "run":
                    paths = re.findall(r"^Tutorial runtime: (.+)$", output, re.MULTILINE)
                    if len(paths) != 1 or not Path(paths[0]).resolve().is_relative_to(runtime):
                        raise ValueError(f"Expected one local context from {runtime}, got {paths}")
                    print(f"Loaded {paths[0]}", flush=True)
                    _verify(step.example, output, reverse=reverse)


def main() -> int:
    """Run the selected Linux workflows and stop at the first failure.

    Returns:
        Zero on success, one on failure or 130 on interruption.
    """  # noqa: DOC501
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tutorial", choices=_TUTORIALS, help="Run one tutorial (default: all)")
    parser.add_argument("--cli", type=lambda value: Path(value).absolute(), help="Installed isaacsim-cli executable")
    parser.add_argument(
        "--wheels", type=lambda value: Path(value).absolute(), help="Local wheelhouse including dependencies"
    )
    parser.add_argument(
        "--release",
        type=lambda value: Path(value).absolute(),
        help="Matching release.json (package indexes are disabled)",
    )
    parser.add_argument("--timeout", type=int, default=600, help="Seconds per command")
    parser.add_argument("--junit-output", type=Path)
    args = parser.parse_args()
    if sys.platform != "linux" or not 0 < args.timeout <= 2**31 - 1:
        parser.error("Linux and a positive 32-bit timeout are required")
    if sum(bool(option) for option in (args.cli, args.wheels, args.release)) not in (0, 3):
        parser.error("Specify --cli, --release and --wheels together")
    try:
        # Check Linux CONFIG_PROC_CHILDREN support before a worker could become detached.
        _CHILDREN.read_text(encoding="ascii")
        if ctypes.CDLL(None).prctl(36, 1, 0, 0, 0) != 0:  # PR_SET_CHILD_SUBREAPER
            raise RuntimeError("Cannot supervise detached CLI workers")
        _interrupt_on_termination()
        report = _JUnitReport(args.junit_output, "tutorials")
        for tutorial in ([args.tutorial] if args.tutorial else _TUTORIALS):
            with tempfile.TemporaryDirectory(prefix="tutorial-") as directory, contextlib.ExitStack() as resources:
                _workflow(tutorial, args, report, Path(directory).resolve(), resources)
    except (OSError, RuntimeError, ValueError, KeyError) as error:
        print(f"Tutorial failed: {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
