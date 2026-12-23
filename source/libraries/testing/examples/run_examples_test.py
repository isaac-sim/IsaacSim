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

"""Materialize and test the examples through the public CLI of this checkout."""

from __future__ import annotations

import argparse
import base64
import contextlib
import contextvars
import functools
import hashlib
import importlib.util
import json
import os
import runpy
import shutil
import stat
import subprocess
import sys
import textwrap
import threading
import time
import tomllib
import zipfile
from collections import deque
from collections.abc import Callable, Iterator
from pathlib import Path
from types import ModuleType
from typing import Any

_MANIFEST_CONTRACT_PATH = Path(__file__).resolve().parents[2] / "package_manifest.py"
_MANIFEST_CONTRACT_SPEC = importlib.util.spec_from_file_location("isaacsim_package_manifest", _MANIFEST_CONTRACT_PATH)
if _MANIFEST_CONTRACT_SPEC is None or _MANIFEST_CONTRACT_SPEC.loader is None:
    raise RuntimeError(f"Cannot load package manifest contract: {_MANIFEST_CONTRACT_PATH}")
_MANIFEST_CONTRACT = importlib.util.module_from_spec(_MANIFEST_CONTRACT_SPEC)
_MANIFEST_CONTRACT_SPEC.loader.exec_module(_MANIFEST_CONTRACT)

_BUILD_RESOURCES_PATH = Path(__file__).resolve().parents[2] / "build_resources.py"
_BUILD_RESOURCES_SPEC = importlib.util.spec_from_file_location("isaacsim_build_resources", _BUILD_RESOURCES_PATH)
if _BUILD_RESOURCES_SPEC is None or _BUILD_RESOURCES_SPEC.loader is None:
    raise RuntimeError(f"Cannot load build resources from {_BUILD_RESOURCES_PATH}")
_BUILD_RESOURCES = importlib.util.module_from_spec(_BUILD_RESOURCES_SPEC)
_BUILD_RESOURCES_SPEC.loader.exec_module(_BUILD_RESOURCES)

# Windows can retain renderer working-directory locks after the process exits.
_REMOVE_TIMEOUT_SECONDS = 60 if os.name == "nt" else 0

TRANSIENT_SOURCE_DIRECTORIES = (
    "__pycache__",
    ".mypy_cache",
    ".pytest_cache",
    ".ruff_cache",
)
DEPENDENCY_PROBE_DISTRIBUTION = "example-external-dependency-probe"
DEPENDENCY_PROBE_IMPORT = "isaacsim_example_dependency_probe"
DEPENDENCY_PROBE_VERSION = "1.0.0"
_PHASE_REPORT: contextvars.ContextVar[Any] = contextvars.ContextVar("examples_phase_report", default=None)


class _ChildGroup:
    """Streamed children of one overlapped operation, so an interrupt can stop them from another thread."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.children: set[subprocess.Popen[str]] = set()
        self.stopping = False

    def add(self, process: subprocess.Popen[str]) -> None:
        """Track a child, killing it at once if the group is already stopping."""
        with self._lock:
            self.children.add(process)
            if self.stopping:
                process.kill()

    def discard(self, process: subprocess.Popen[str]) -> None:
        """Stop tracking a finished child."""
        with self._lock:
            self.children.discard(process)

    def stop(self) -> None:
        """Kill the tracked children and any that start afterwards."""
        with self._lock:
            self.stopping = True
            for process in self.children:
                process.kill()


_CHILD_GROUP: contextvars.ContextVar[_ChildGroup | None] = contextvars.ContextVar("examples_child_group", default=None)
# After an interrupt, how long to let the background finish once its children are killed. Grandchildren can keep the
# output pipe open after their parent dies, so an interrupted run returns without waiting for them.
_INTERRUPT_GRACE_SECONDS = 10.0


class _CommandError(RuntimeError):
    """Retain a failed child command's exit code in the phase report.

    Args:
        message: Command failure and captured diagnostics.
        returncode: Child process exit code.
    """

    def __init__(self, message: str, returncode: int) -> None:
        super().__init__(message)
        self.returncode = returncode


def _remove_test_tree(path: Path) -> None:
    """Remove integration output, including legacy read-only dependency trees.

    Args:
        path: Integration output path to remove.

    Raises:
        PermissionError: The tree cannot be removed before the removal timeout expires.
    """
    if path.is_symlink():
        path.unlink()
        return
    is_junction = getattr(path, "is_junction", None)
    if is_junction is not None and is_junction():
        os.rmdir(path)
        return
    if not path.is_dir():
        path.unlink()
        return

    def make_writable(function: Callable[[str], object], failed_path: str, _: object) -> None:
        target = Path(failed_path)
        is_target_junction = getattr(target, "is_junction", None)
        if not target.is_symlink() and not (is_target_junction is not None and is_target_junction()):
            target.chmod(stat.S_IMODE(target.stat().st_mode) | stat.S_IWUSR)
        target.parent.chmod(stat.S_IMODE(target.parent.stat().st_mode) | stat.S_IWUSR)
        function(failed_path)

    deadline = time.monotonic() + _REMOVE_TIMEOUT_SECONDS
    reported_lock = False
    while True:
        try:
            shutil.rmtree(path, onerror=make_writable)
            return
        except PermissionError as error:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise
            if not reported_lock:
                print(f"Waiting for Windows to release integration workspace: {error}", flush=True)
                reported_lock = True
            time.sleep(min(1, remaining))


def _copy_authored_tree(source: Path, destination: Path) -> None:
    """Copy authored example files without ignored tool caches.

    Args:
        source: Source path.
        destination: Destination path.
    """
    shutil.copytree(
        source,
        destination,
        symlinks=True,
        dirs_exist_ok=True,
        ignore=lambda directory, names: {
            name
            for name in names
            if name in TRANSIENT_SOURCE_DIRECTORIES
            or ((source / "isaacsim.toml").is_file() and (Path(directory) / name / "isaacsim.toml").is_file())
        },
    )


def _parse_arguments() -> argparse.Namespace:
    """Parse CTest-provided integration settings.

    Returns:
        Parsed integration settings.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cmake", type=Path, required=True)
    parser.add_argument("--library-build-dir", type=Path, required=True)
    parser.add_argument("--examples-dir", type=Path, required=True)
    parser.add_argument("--system-requirements-file", type=Path, required=True)
    parser.add_argument("--test-root", type=Path, required=True)
    parser.add_argument("--python", type=Path, required=True)
    parser.add_argument("--python-install-dir", required=True)
    parser.add_argument("--python-runtime-deps-dir", type=Path, required=True)
    parser.add_argument("--target-deps-dir", type=Path, required=True)
    parser.add_argument("--readelf", default="")
    parser.add_argument("--package-group", action="append", default=[])
    parser.add_argument("--generator", required=True)
    parser.add_argument("--generator-platform", default="")
    parser.add_argument("--generator-toolset", default="")
    parser.add_argument("--make-program", default="")
    parser.add_argument("--config", default="Release")
    parser.add_argument("--metrics-output", type=Path)
    parser.add_argument("--junit-output", type=Path)
    return parser.parse_args()


@contextlib.contextmanager
def _measure_phase(description: str) -> Iterator[None]:
    """Show phase progress and write a duration when reporting is enabled.

    Args:
        description: Operation being measured.

    Yields:
        Control to the operation.
    """
    report = _PHASE_REPORT.get()
    if report is not None:
        names = {case.get("name") for case in report.suite}
        name = description
        occurrence = 2
        while name in names:
            name = f"{description} ({occurrence})"
            occurrence += 1
        with report.case("examples.integration", name):
            yield
    else:
        started = time.perf_counter()
        print(f"Starting {description}", flush=True)
        try:
            yield
        finally:
            print(
                f"Finished {description} ({time.perf_counter() - started:.2f}s)",
                flush=True,
            )


def _run_streamed(
    command: list[str],
    environment: dict[str, str] | None,
    working_directory: Path | None,
) -> subprocess.CompletedProcess[str]:
    """Stream child output while retaining it for integration assertions.

    Args:
        command: Command and arguments.
        environment: Optional process environment.
        working_directory: Optional working directory.

    Returns:
        Completed command with combined stdout and stderr.

    Raises:
        RuntimeError: The child process exposes no output stream.
    """
    child_environment = dict(os.environ if environment is None else environment)
    child_environment["PYTHONUNBUFFERED"] = "1"
    output = []
    with subprocess.Popen(
        command,
        cwd=working_directory,
        env=child_environment,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    ) as process:
        if process.stdout is None:
            raise RuntimeError("Missing subprocess output stream")
        group = _CHILD_GROUP.get()
        try:
            if group is not None:
                group.add(process)
            for line in process.stdout:
                if group is not None and group.stopping:
                    # Grandchildren can outlive a killed child; stop echoing them, so an abandoned daemon thread
                    # never holds stdout while the interpreter shuts down.
                    break
                print(line, end="", flush=True)
                output.append(line)
            returncode = process.wait()
        except BaseException:
            process.kill()
            process.wait()
            raise
        finally:
            if group is not None:
                group.discard(process)
    return subprocess.CompletedProcess(command, returncode, "".join(output), "")


def _directory_storage(path: Path) -> dict[str, int]:
    """Measure unique regular files in a directory tree.

    Args:
        path: Directory to measure.

    Returns:
        Logical size, allocated disk size, and unique file count.
    """
    logical_size = 0
    disk_size = 0
    file_count = 0
    seen_files: set[tuple[int, int]] = set()
    for candidate in path.rglob("*"):
        if not candidate.is_file() or candidate.is_symlink():
            continue
        file_stat = candidate.stat()
        identity = (file_stat.st_dev, file_stat.st_ino)
        if identity in seen_files:
            continue
        seen_files.add(identity)
        logical_size += file_stat.st_size
        disk_size += getattr(file_stat, "st_blocks", 0) * 512 or file_stat.st_size
        file_count += 1
    return {
        "logical_size_bytes": logical_size,
        "disk_size_bytes": disk_size,
        "file_count": file_count,
    }


def _write_metrics(path: Path, metrics: dict[str, object]) -> None:
    """Write a metrics document atomically.

    Args:
        path: Output JSON path.
        metrics: Metrics document.
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(f"{path.suffix}.tmp")
    temporary.write_text(json.dumps(metrics, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    temporary.replace(path)


def _run_checked(
    description: str,
    command: list[str],
    environment: dict[str, str] | None = None,
    working_directory: Path | None = None,
) -> str:
    """Run a command and return stdout or raise with captured diagnostics.

    Args:
        description: User-facing operation description.
        command: Command and arguments.
        environment: Optional process environment.
        working_directory: Optional command working directory.

    Returns:
        Captured command output, including standard error.

    Raises:
        _CommandError: The command exits with a nonzero status.
    """
    with _measure_phase(description):
        result = _run_streamed(command, environment, working_directory)
        if result.returncode != 0:
            rendered_command = subprocess.list2cmdline(command)
            raise _CommandError(
                f"{description} failed ({result.returncode})\nCommand: {rendered_command}\n{result.stdout}\n{result.stderr}",
                result.returncode,
            )
    return result.stdout


def _run_expect_failure(
    description: str,
    command: list[str],
    expected_text: str,
    environment: dict[str, str] | None = None,
    working_directory: Path | None = None,
) -> None:
    """Run a command and require a failure with an expected diagnostic.

    Args:
        description: User-facing operation description.
        command: Command and arguments.
        expected_text: Diagnostic text required in captured output.
        environment: Optional process environment.
        working_directory: Optional command working directory.

    Raises:
        RuntimeError: The command succeeds or its output does not contain the expected text.
    """
    with _measure_phase(description):
        result = _run_streamed(command, environment, working_directory)
        output = result.stdout + result.stderr
        if result.returncode == 0 or expected_text not in output:
            rendered_command = subprocess.list2cmdline(command)
            raise RuntimeError(
                f"{description} did not fail as expected\nCommand: {rendered_command}\n"
                f"Expected diagnostic: {expected_text}\n{output}"
            )


def _read_example_paths(examples_dir: Path) -> tuple[str, ...]:
    """Discover published example paths needed for materialization checks.

    Args:
        examples_dir: Root of the examples collection.

    Returns:
        Published relative example paths in deterministic path order.

    Raises:
        ValueError: A manifest ``published`` value is not a boolean, or no published examples exist.
    """
    paths: list[str] = []
    for manifest_path in sorted(
        [*examples_dir.rglob("isaacsim.toml"), *(examples_dir.parent / "benchmarks").rglob("isaacsim.toml")]
    ):
        manifest = tomllib.loads(manifest_path.read_text(encoding="utf-8"))
        published = manifest.get("published", True)
        if type(published) is not bool:
            raise ValueError(f"{manifest_path}.published must be a boolean")
        if published:
            paths.append(Path(os.path.relpath(manifest_path.parent, examples_dir)).as_posix())
    if not paths:
        raise ValueError(f"{examples_dir} has no published examples")
    return tuple(paths)


def _load_cli_module(name: str) -> ModuleType:
    """Load a core module through this checkout's existing CLI source loader."""
    previous = sys.dont_write_bytecode
    try:
        runpy.run_path(str(Path(__file__).resolve().parents[3] / "cli/_run.py"))["load_package"]()
        return importlib.import_module(f"isaacsim_cli.core.{name}")
    finally:
        sys.dont_write_bytecode = previous


def _read_required_surfaces(examples_dir: Path, selectors: list[str] | None = None) -> dict[str, set[str]]:
    """Read module surfaces across the selected targets' dependency closure.

    Args:
        examples_dir: Root of the examples collection.
        selectors: Optional example IDs whose requirements should be installed.

    Returns:
        Required surfaces indexed by module distribution.

    """
    if selectors is None:
        selectors = [
            tomllib.loads((examples_dir / path / "isaacsim.toml").read_text(encoding="utf-8"))["id"]
            for path in _read_example_paths(examples_dir)
        ]
    requirements = _load_cli_module("catalog")._serialize_requirements(
        examples_dir, selectors, allow_partial_series=True
    )
    return {module["name"]: set(module["surfaces"]) for module in requirements["modules"]}


def _install_component(arguments: argparse.Namespace, prefix: Path, component: str) -> None:
    """Install one staged module component into an isolated prefix.

    Args:
        arguments: CTest-provided integration settings.
        prefix: Isolated installation prefix.
        component: CMake install component.
    """
    _run_checked(
        f"Install {component}",
        [
            str(arguments.cmake),
            "--install",
            str(arguments.library_build_dir),
            "--prefix",
            str(prefix),
            "--component",
            component,
            "--config",
            arguments.config,
        ],
    )


def _read_install_components(manifest: dict[str, object], manifest_path: Path) -> dict[str, str]:
    """Read the install components used by examples from a package manifest.

    Args:
        manifest: Validated package manifest.
        manifest_path: Source path for diagnostics.

    Returns:
        Runtime, development, and Python install components indexed by surface.

    Raises:
        RuntimeError: The package manifest contains invalid install components.
    """
    components = manifest.get("components")
    required_surfaces = ("runtime", "development", "python")
    if not isinstance(components, dict) or any(
        not isinstance(components.get(surface), str) or not components[surface] for surface in required_surfaces
    ):
        raise RuntimeError(f"Package manifest contains invalid install components: {manifest_path}")
    return {surface: components[surface] for surface in required_surfaces}


def _resolve_required_packages(
    arguments: argparse.Namespace,
    examples_dir: Path,
    selectors: list[str] | None = None,
) -> tuple[dict[str, set[str]], dict[str, dict[str, str]], tuple[str, ...]]:
    """Resolve direct example requirements through internal package dependencies.

    Args:
        arguments: CTest-provided integration settings.
        examples_dir: Root of the examples collection.
        selectors: Optional example IDs whose requirements should be installed.

    Returns:
        Required surfaces, install components, and dependency-first package order.

    Raises:
        ValueError: An example requires an unavailable module group, or a package dependency is unavailable.
    """
    direct_requirements = _read_required_surfaces(examples_dir, selectors)
    available_groups = set(arguments.package_group)
    unavailable_groups = direct_requirements.keys() - available_groups
    if unavailable_groups:
        raise ValueError(f"Examples require unavailable module groups: {', '.join(sorted(unavailable_groups))}")

    dependencies: dict[str, tuple[str, ...]] = {}
    install_components: dict[str, dict[str, str]] = {}
    versions: dict[str, str] = {}
    visit_states: dict[str, str] = {}
    visit_stack: list[str] = []
    package_order: list[str] = []

    def visit(package_name: str, expected_version: str | None = None) -> None:
        state = visit_states.get(package_name)
        if state == "visiting":
            cycle_start = visit_stack.index(package_name)
            cycle = [*visit_stack[cycle_start:], package_name]
            raise RuntimeError(f"Package dependency cycle detected: {' -> '.join(cycle)}")
        if state == "complete":
            if expected_version is not None and versions[package_name] != expected_version:
                raise RuntimeError(
                    f"Package manifest version {versions[package_name]!r} does not match {expected_version!r}: "
                    f"{arguments.library_build_dir / 'packages' / package_name / 'package.json'}"
                )
            return

        manifest_path = arguments.library_build_dir / "packages" / package_name / "package.json"
        manifest = _MANIFEST_CONTRACT.load_package_manifest(
            manifest_path,
            package_name,
            expected_version=expected_version,
        )
        package_dependencies = tuple(sorted(manifest["dependencies"]))
        dependencies[package_name] = package_dependencies
        install_components[package_name] = _read_install_components(manifest, manifest_path)
        versions[package_name] = manifest["version"]
        visit_states[package_name] = "visiting"
        visit_stack.append(package_name)
        for dependency_name in package_dependencies:
            if dependency_name not in available_groups:
                raise ValueError(f"Package dependency is unavailable: {package_name} -> {dependency_name}")
            dependency_specifier = manifest["dependencies"][dependency_name]
            visit(dependency_name, dependency_specifier.removeprefix("=="))
        visit_stack.pop()
        visit_states[package_name] = "complete"
        package_order.append(package_name)

    for package_name in sorted(direct_requirements):
        visit(package_name)

    requirements = {package_name: set(surfaces) for package_name, surfaces in direct_requirements.items()}
    pending_packages = deque(sorted(direct_requirements))
    while pending_packages:
        package_name = pending_packages.popleft()
        package_surfaces = requirements[package_name]
        for dependency_name in dependencies[package_name]:
            dependency_surfaces = requirements.setdefault(dependency_name, set())
            added_surfaces = package_surfaces - dependency_surfaces
            if added_surfaces:
                dependency_surfaces.update(added_surfaces)
                pending_packages.append(dependency_name)

    return requirements, install_components, tuple(package_order)


def _install_declared_requirements(
    arguments: argparse.Namespace,
    examples_dir: Path,
    sdk_prefix: Path,
    python_prefix: Path,
    selectors: list[str] | None = None,
) -> None:
    """Install direct example surfaces and their internal package dependencies.

    Args:
        arguments: CTest-provided integration settings.
        examples_dir: Root of the examples collection.
        sdk_prefix: Isolated native SDK prefix.
        python_prefix: Isolated Python distribution prefix.
        selectors: Optional example IDs whose requirements should be installed.
    """
    requirements, install_components, package_order = _resolve_required_packages(arguments, examples_dir, selectors)
    installed_components: set[tuple[Path, str]] = set()
    for module_name in package_order:
        surfaces = requirements[module_name]
        components = install_components[module_name]
        requested_components = [(sdk_prefix, components["runtime"])]
        if "native_sdk" in surfaces:
            requested_components.append((sdk_prefix, components["development"]))
        if "python" in surfaces:
            requested_components.append((python_prefix, components["python"]))
        for prefix, component in requested_components:
            request = (prefix, component)
            if request not in installed_components:
                _install_component(arguments, prefix, component)
                installed_components.add(request)


def _reject_installed_build_paths(
    arguments: argparse.Namespace,
    sdk_prefix: Path,
    python_prefix: Path,
) -> None:
    """Reject Isaac Sim binaries that encode the build dependency directory.

    Args:
        arguments: CTest-provided integration settings.
        sdk_prefix: Isolated native SDK prefix.
        python_prefix: Isolated Python distribution prefix.

    Raises:
        RuntimeError: An installed binary has a build dependency ``RPATH`` or ``RUNPATH``.
    """
    if os.name == "nt" or not arguments.readelf:
        return

    forbidden_prefix = str(arguments.target_deps_dir.resolve())
    candidates = [
        *sdk_prefix.glob("lib/libisaacsim*.so*"),
        *python_prefix.rglob("libisaacsim*.so*"),
        *python_prefix.rglob("_bindings*.so"),
    ]
    checked_files: set[Path] = set()
    for candidate in candidates:
        resolved_candidate = candidate.resolve()
        if resolved_candidate in checked_files or not resolved_candidate.is_file():
            continue
        checked_files.add(resolved_candidate)
        dynamic_section = _run_checked(
            f"Inspect installed binary {candidate}",
            [arguments.readelf, "-d", str(resolved_candidate)],
        )
        for line in dynamic_section.splitlines():
            if ("RPATH" in line or "RUNPATH" in line) and forbidden_prefix in line:
                raise RuntimeError(f"Installed binary contains a build dependency RUNPATH: {candidate}")


# Loads the authored CLI under the selected Python and calls its public entry point with private fixture facts:
# the fixture source tree replaces the checkout's own examples, and the selected Python runs the worker directly.
_CLI_ADAPTER = """
import importlib.util
import sys
from pathlib import Path

spec = importlib.util.spec_from_file_location("_isaacsim_cli_run", sys.argv[1])
adapter = importlib.util.module_from_spec(spec)
spec.loader.exec_module(adapter)
adapter.load_package()
from isaacsim_cli.main import main

raise SystemExit(main(sys.argv[3:], _data_root=Path(sys.argv[2]), _python=sys.executable))
"""


def _cli_command(arguments: argparse.Namespace, repository: Path, *argv: str) -> list[str]:
    """Create the command that runs the authored CLI against another source tree.

    Args:
        arguments: CTest-provided integration settings.
        repository: Source tree that contains source/examples.
        *argv: CLI arguments, starting with the command.

    Returns:
        Interpreter, adapter, source tree, and CLI arguments.
    """
    adapter = arguments.examples_dir.parent / "cli" / "_run.py"
    return [str(arguments.python), "-c", _CLI_ADAPTER, str(adapter), str(repository), *argv]


def _build_options(arguments: argparse.Namespace, build_root: Path) -> list[str]:
    """Create the CMake options of an example command.

    Args:
        arguments: CTest-provided integration settings.
        build_root: Isolated example build root.

    Returns:
        Build root and CMake options.
    """
    result = [
        "--build-root",
        str(build_root),
        "--cmake",
        str(arguments.cmake),
        "--config",
        arguments.config,
        "--generator",
        arguments.generator,
    ]
    if arguments.generator_platform:
        result.extend(["--generator-platform", arguments.generator_platform])
    if arguments.generator_toolset:
        result.extend(["--generator-toolset", arguments.generator_toolset])
    if arguments.make_program:
        result.extend(["--make-program", arguments.make_program])
    return result


def _runtime_environment(
    arguments: argparse.Namespace,
    sdk_prefix: Path,
    python_prefix: Path,
    *,
    python_dependency_dir: Path | None = None,
) -> dict[str, str]:
    """Create the installed-component environment consumed by examples.

    Args:
        arguments: CTest-provided integration settings.
        sdk_prefix: Installed native SDK prefix.
        python_prefix: Installed Python distribution prefix.
        python_dependency_dir: Runner-owned external Python dependencies, prepared before example builds.

    Returns:
        Runtime environment for the materialized examples.
    """
    environment = os.environ.copy()
    # Some third-party runtime distributions ship a CMake package inside the Python
    # distribution, so an example that links one finds it where the environment installed
    # it. The SDK prefix comes first, so an installed Isaac Sim package always wins over a
    # same-named dependency package. Prefer the runner's declared dependency installation over
    # ambient runtime packages so C++ and Python examples use the same renderer payload and cache.
    cmake_prefixes = [sdk_prefix]
    if python_dependency_dir is not None:
        cmake_prefixes.append(python_dependency_dir)
    cmake_prefixes.append(arguments.python_runtime_deps_dir)
    environment["CMAKE_PREFIX_PATH"] = os.pathsep.join(map(str, cmake_prefixes))
    environment["PATH"] = os.pathsep.join((str(sdk_prefix / "bin"), environment.get("PATH", "")))
    if os.name != "nt":
        python_library_dir = arguments.python.parent.parent / "lib"
        library_paths = [str(python_library_dir), str(sdk_prefix / "lib")]
        # Some wheels ship native libraries inside the package instead of a directory the
        # loader already searches, so an import that links them fails without help. The
        # NVIDIA CUDA wheels use the nvidia/<component>/lib layout; ovui's native _ui
        # extension links libcudart from nvidia-cuda-runtime-cu12 this way.
        library_paths.extend(str(path) for path in sorted(arguments.python_runtime_deps_dir.glob("nvidia/*/lib")))
        inherited_library_path = environment.get("LD_LIBRARY_PATH")
        if inherited_library_path:
            library_paths.append(inherited_library_path)
        environment["LD_LIBRARY_PATH"] = os.pathsep.join(library_paths)
    environment["PYTHONPATH"] = os.pathsep.join(
        (
            str(python_prefix / arguments.python_install_dir),
            str(arguments.python_runtime_deps_dir),
        )
    )
    if coverage_tools := environment.get("ISAACSIM_PYTHON_COVERAGE_DIR"):
        startup = Path(__file__).resolve().parents[1] / "coverage"
        environment["PYTHONPATH"] += os.pathsep + os.pathsep.join((coverage_tools, str(startup)))
    environment["PYTHONDONTWRITEBYTECODE"] = "1"
    return environment


def _validate_materialized_roots(examples_dir: Path) -> None:
    """Validate each published leaf as an independent installer payload.

    Args:
        examples_dir: Root of the materialized examples collection.

    Raises:
        ValueError: An example root or its ``README.md`` is missing, or the README contains collection-only text.
    """
    for relative_path in _read_example_paths(examples_dir):
        example_root = examples_dir / relative_path
        if not example_root.is_dir():
            raise ValueError(f"Example root does not exist: {example_root}")
        readme = example_root / "README.md"
        if not readme.is_file():
            raise ValueError(f"Example root has no README.md: {example_root}")
        readme_text = readme.read_text(encoding="utf-8")
        for forbidden_text in ("source/examples", "_build/examples", "../../README.md"):
            if forbidden_text in readme_text:
                raise ValueError(f"{readme} contains collection-only text: {forbidden_text}")


def _copy_target_dependencies(source_examples: Path, destination_examples: Path) -> None:
    """Copy declared target dependencies into an isolated source workspace.

    Args:
        source_examples: Authored examples directory beside the CLI and applications.
        destination_examples: Examples directory containing the explicitly selected targets.
    """
    # The manifest and source file paths below are resolved; a checkout can be reached through a symbolic link.
    source_examples = source_examples.resolve()
    manifest = _load_cli_module("manifest")
    examples, _ = manifest._load_collection(source_examples, validate_package_union=False, allow_partial_series=True)
    selected = tuple(
        example
        for example in examples
        if (destination_examples.parent / example.root.relative_to(source_examples.parent) / "isaacsim.toml").is_file()
    )
    catalog = _load_cli_module("catalog")
    closure = manifest.expand_targets(examples, selected)
    files = set().union(*(catalog._target_source_files(example) for example in closure))
    # A partial series retains its declaration, but does not acquire unrelated sibling steps.
    for example in closure:
        for directory in example.root.parents:
            if directory == source_examples:
                break
            if (directory / "series.toml").is_file():
                files.update((directory / "series.toml", directory / "README.md"))
    for source in sorted(files):
        destination = destination_examples.parent / source.relative_to(source_examples.parent)
        if source.resolve() != destination.resolve():
            destination.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, destination)


def _materialize_selected_workspace(
    source_examples: Path,
    system_requirements_file: Path,
    destination_examples: Path,
    example_paths: tuple[str, ...],
    series_paths: tuple[str, ...] = (),
) -> None:
    """Create the minimal selected workspace defined by the Installer SDD.

    Args:
        source_examples: Validated source examples collection.
        system_requirements_file: Release-wide system requirements to materialize.
        destination_examples: Destination `source/examples` directory.
        example_paths: Example roots to include in the selected workspace.
        series_paths: Complete series roots to include in the selected workspace.
    """
    destination_examples.mkdir(parents=True)
    destination_libraries = destination_examples.parent / "libraries"
    destination_libraries.mkdir()
    shutil.copy2(system_requirements_file, destination_libraries / system_requirements_file.name)
    shutil.copy2(source_examples / "README.md", destination_examples / "README.md")
    for relative_path in series_paths:
        _copy_authored_tree(source_examples / relative_path, destination_examples / relative_path)
    for relative_path in example_paths:
        _copy_authored_tree(source_examples / relative_path, destination_examples / relative_path)
    _copy_target_dependencies(source_examples, destination_examples)


def _create_dependency_probe_index(root: Path) -> Path:
    """Create a local wheel index for shared external dependency tests.

    Args:
        root: Directory that owns integration scratch data.

    Returns:
        Directory containing the generated wheel.
    """
    index = root / "python-package-index"
    index.mkdir()
    wheel_distribution = DEPENDENCY_PROBE_DISTRIBUTION.replace("-", "_")
    wheel = index / f"{wheel_distribution}-{DEPENDENCY_PROBE_VERSION}-py3-none-any.whl"
    dist_info = f"{wheel_distribution}-{DEPENDENCY_PROBE_VERSION}.dist-info"
    files = {
        f"{DEPENDENCY_PROBE_IMPORT}/__init__.py": b'VALUE = "shared"\n',
        f"{dist_info}/METADATA": (
            f"Metadata-Version: 2.1\nName: {DEPENDENCY_PROBE_DISTRIBUTION}\nVersion: {DEPENDENCY_PROBE_VERSION}\n"
        ).encode(),
        f"{dist_info}/WHEEL": (
            "Wheel-Version: 1.0\nGenerator: isaacsim-examples-test\nRoot-Is-Purelib: true\nTag: py3-none-any\n"
        ).encode(),
    }
    record_path = f"{dist_info}/RECORD"
    record = []
    for path, content in files.items():
        digest = base64.urlsafe_b64encode(hashlib.sha256(content).digest()).rstrip(b"=").decode()
        record.append(f"{path},sha256={digest},{len(content)}")
    record.append(f"{record_path},,")
    with zipfile.ZipFile(wheel, "w") as archive:
        for path, content in files.items():
            archive.writestr(path, content)
        archive.writestr(record_path, "\n".join(record) + "\n")
    return index


def _add_series_fixture(examples_dir: Path) -> None:
    """Add a materialized-only series that exercises ordering and level validation.

    Args:
        examples_dir: Root of the materialized examples collection.
    """
    series_root = examples_dir / "series" / "runner_smoke"
    step_root = series_root / "introduction"
    no_test_root = series_root / "independent_practice"
    step_root.mkdir(parents=True)
    no_test_root.mkdir()
    (series_root / "README.md").write_text("# Runner smoke series\n", encoding="utf-8")
    (series_root / "series.toml").write_text(
        textwrap.dedent("""\
            id = "runner_smoke"
            title = "Runner Smoke"
            summary = "Exercise the series manifest contract."
            kind = "sequence"

            [[step]]
            example = "runner_smoke.introduction"
            level = "beginner"

            [[step]]
            example = "runner_smoke.independent_practice"
            level = "expert"
            """),
        encoding="utf-8",
    )
    (step_root / "README.md").write_text("# Runner smoke introduction\n", encoding="utf-8")
    (step_root / "main.py").write_text(
        textwrap.dedent("""\
            import os
            import sys

            from isaacsim_example_dependency_probe import VALUE

            valid_arguments = (
                ["--include", "normal", "--include", "normal", ""],
                ["--include", "first", "--include", "second", ""],
            )
            if sys.argv[1:] not in valid_arguments:
                raise SystemExit(f"Unexpected arguments: {sys.argv[1:]}")
            if os.environ.get("ISAACSIM_RUNNER_SMOKE") != "enabled":
                raise SystemExit("Missing test environment overlay")
            if VALUE != "shared":
                raise SystemExit("External dependency returned an unexpected value")
            print("Runner smoke series passed.")
            """),
        encoding="utf-8",
    )
    (step_root / "isaacsim.toml").write_text(
        textwrap.dedent("""\
            id = "runner_smoke.introduction"
            title = "Runner Smoke Introduction"
            summary = "Exercise a co-located series step."
            owners = ["isaacsim.common.logging"]
            topics = ["testing"]

            [build]
            adapter = "none"

            [run]
            adapter = "python"
            path = "main.py"
            arguments = ["--include", "normal", "--include", "normal", ""]

            [requirements]
            system = ["python"]
            python_packages = ["example-external-dependency-probe==1.0.0"]

            [[requirements.modules]]
            name = "isaacsim_common"
            surfaces = ["python"]

            [[test]]
            name = "inherited"
            stdout_contains = ["Runner smoke series passed."]

            [test.environment]
            ISAACSIM_RUNNER_SMOKE = "enabled"

            [[test]]
            name = "override"
            arguments = ["--include", "first", "--include", "second", ""]
            stdout_contains = ["Runner smoke series passed."]

            [test.environment]
            ISAACSIM_RUNNER_SMOKE = "enabled"
            """),
        encoding="utf-8",
    )
    (no_test_root / "README.md").write_text("# Runner smoke independent practice\n", encoding="utf-8")
    (no_test_root / "main.py").write_text(
        textwrap.dedent("""\
            import os
            import sys

            if os.environ.get("ISAACSIM_SERIES_SMOKE") == "enabled":
                from isaacsim_example_dependency_probe import VALUE

                if VALUE != "shared":
                    raise SystemExit("Series dependency returned an unexpected value")

            print(f"Arguments: {sys.argv[1:]!r}")
            """),
        encoding="utf-8",
    )
    (no_test_root / "isaacsim.toml").write_text(
        textwrap.dedent("""\
            id = "runner_smoke.independent_practice"
            title = "Runner Smoke Independent Practice"
            summary = "Exercise a series step without automated test configuration."
            owners = ["isaacsim.common.logging"]
            topics = ["testing"]

            [build]
            adapter = "none"

            [run]
            adapter = "python"
            path = "main.py"

            [requirements]
            system = ["python"]

            [[requirements.modules]]
            name = "isaacsim_common"
            surfaces = ["python"]
            """),
        encoding="utf-8",
    )


def _add_external_dependency_fixtures(examples_dir: Path) -> None:
    """Add examples that prove shared external dependency installation.

    Args:
        examples_dir: Root of the materialized examples collection.
    """
    for name in ("declared", "consumer"):
        example_root = examples_dir / "libraries" / "runner_external" / name
        example_root.mkdir(parents=True)
        (example_root / "README.md").write_text(f"# External dependency {name}\n", encoding="utf-8")
        package_declaration = (
            f'python_packages = ["{DEPENDENCY_PROBE_DISTRIBUTION}=={DEPENDENCY_PROBE_VERSION}"]\n'
            if name == "declared"
            else ""
        )
        (example_root / "isaacsim.toml").write_text(
            textwrap.dedent(f"""\
                id = "runner_external.{name}"
                title = "External Dependency {name.title()}"
                summary = "Exercise shared external Python dependencies."
                owners = ["isaacsim.common.logging"]
                topics = ["testing"]

                [build]
                adapter = "none"

                [run]
                adapter = "python"
                path = "main.py"

                [requirements]
                system = ["python"]
                {package_declaration}
                [[requirements.modules]]
                name = "isaacsim_common"
                surfaces = ["python"]

                [[test]]
                name = "default"
                stdout_contains = ["External dependency {name} passed."]
                """),
            encoding="utf-8",
        )

    declared_root = examples_dir / "libraries" / "runner_external" / "declared"
    (declared_root / "main.py").write_text(
        textwrap.dedent(f"""\
            from {DEPENDENCY_PROBE_IMPORT} import VALUE

            if VALUE != "shared":
                raise SystemExit("External dependency returned an unexpected value")
            print("External dependency declared passed.")
            """),
        encoding="utf-8",
    )
    consumer_root = examples_dir / "libraries" / "runner_external" / "consumer"
    (consumer_root / "main.py").write_text(
        textwrap.dedent(f"""\
            from {DEPENDENCY_PROBE_IMPORT} import VALUE

            if VALUE != "shared":
                raise SystemExit("Shared external dependency returned an unexpected value")
            print("External dependency consumer passed.")
            """),
        encoding="utf-8",
    )


def _add_failure_fixture(examples_dir: Path) -> None:
    """Add tests that intentionally fail through assertions and timeout handling.

    Args:
        examples_dir: Root of the materialized examples collection.
    """
    example_root = examples_dir / "libraries" / "runner_failure"
    example_root.mkdir(parents=True)
    (example_root / "README.md").write_text("# Runner failure fixture\n", encoding="utf-8")
    (example_root / "main.py").write_text(
        textwrap.dedent("""\
            import subprocess
            import sys
            import time

            if sys.argv[1:] == ["--spawn-child"]:
                subprocess.Popen(
                    [
                        sys.executable,
                        "-c",
                        "import signal,time;"
                        "signal.signal(signal.SIGTERM, signal.SIG_IGN);"
                        "time.sleep(30)",
                    ]
                )
                time.sleep(30)
            print("Actual output.")
            """),
        encoding="utf-8",
    )
    (example_root / "isaacsim.toml").write_text(
        textwrap.dedent("""\
            id = "runner_failure"
            title = "Runner Failure"
            summary = "Exercise runner failure reporting."
            owners = ["isaacsim.common.logging"]
            topics = ["testing"]

            [build]
            adapter = "none"

            [run]
            adapter = "python"
            path = "main.py"

            [requirements]
            system = ["python"]

            [[requirements.modules]]
            name = "isaacsim_common"
            surfaces = ["python"]

            [[test]]
            name = "assertion_failure"
            stdout_contains = ["Missing output."]

            [[test]]
            name = "timeout"
            arguments = ["--spawn-child"]
            timeout_seconds = 1
            """),
        encoding="utf-8",
    )

    unpublished_root = examples_dir / "libraries" / "runner_unpublished"
    unpublished_root.mkdir()
    (unpublished_root / "isaacsim.toml").write_text("published = false\n", encoding="utf-8")


def _exercise_invalid_source_rejections(
    arguments: argparse.Namespace,
    environment: dict[str, str],
) -> None:
    """Exercise fail-closed validation with isolated malformed source copies.

    Args:
        arguments: CTest-provided integration settings.
        environment: Runtime environment for CLI subprocesses.

    Raises:
        RuntimeError: A validation fixture cannot be prepared because the text to replace is missing.
    """
    invalid_root = arguments.test_root / "invalid-source"
    for name in ("published", "target", "requirement", "environment", "generated", "symlink"):
        libraries = invalid_root / name / "source" / "libraries"
        libraries.mkdir(parents=True)
        shutil.copy2(arguments.system_requirements_file, libraries / arguments.system_requirements_file.name)
    cases: list[tuple[str, str, str]] = [
        (
            "published",
            'id = "hello_world.c"',
            'published = "yes"\nid = "hello_world.c"',
        ),
        ("target", 'targets = ["hello_world_c"]', 'targets = ["--clean-first"]'),
        ("requirement", 'surfaces = ["native_sdk"]', 'surfaces = ["python"]'),
    ]
    for name, old_text, new_text in cases:
        fixture = invalid_root / name / "source" / "examples"
        _copy_authored_tree(arguments.examples_dir, fixture)
        path = fixture / "libraries" / "isaacsim_common" / "logging" / "hello_world" / "c" / "isaacsim.toml"
        text = path.read_text(encoding="utf-8")
        if old_text not in text:
            raise RuntimeError(f"Cannot prepare {name} validation fixture")
        path.write_text(text.replace(old_text, new_text, 1), encoding="utf-8")
        expected_text_by_name = {
            "published": "published must be a boolean",
            "target": "targets contains an invalid CMake target",
            "requirement": "CMake adapter but declares no native_sdk",
        }
        _run_expect_failure(
            f"Reject invalid {name} source",
            [
                *_cli_command(arguments, fixture.parents[1], "build"),
                "--build-root",
                str(arguments.test_root / "invalid-build" / name),
                "hello_world.python",
            ],
            expected_text_by_name[name],
            environment,
            arguments.test_root,
        )

    environment_fixture = invalid_root / "environment" / "source" / "examples"
    _copy_authored_tree(arguments.examples_dir, environment_fixture)
    environment_manifest = (
        environment_fixture / "libraries" / "isaacsim_common" / "logging" / "hello_world" / "python" / "isaacsim.toml"
    )
    environment_manifest.write_text(
        environment_manifest.read_text(encoding="utf-8") + '\n[test.environment]\n"BAD=KEY" = "value"\n',
        encoding="utf-8",
    )
    _run_expect_failure(
        "Reject a non-portable environment variable name",
        [
            *_cli_command(arguments, environment_fixture.parents[1], "test"),
            "--build-root",
            str(arguments.test_root / "invalid-build" / "environment"),
            "hello_world.python",
        ],
        "environment must contain portable variable names",
        environment,
        arguments.test_root,
    )

    generated_fixture = invalid_root / "generated" / "source" / "examples"
    _copy_authored_tree(arguments.examples_dir, generated_fixture)
    (generated_fixture / ".ruff_cache").mkdir()
    _run_expect_failure(
        "Reject generated source output",
        [
            *_cli_command(arguments, generated_fixture.parents[1], "build"),
            "--build-root",
            str(arguments.test_root / "invalid-build" / "generated"),
            "hello_world.python",
        ],
        "Example source contains generated output",
        environment,
        arguments.test_root,
    )

    if os.name != "nt":
        symlink_fixture = invalid_root / "symlink" / "source" / "examples"
        _copy_authored_tree(arguments.examples_dir, symlink_fixture)
        symlink_path = symlink_fixture / "linked_main.py"
        symlink_path.symlink_to(
            symlink_fixture / "libraries" / "isaacsim_common" / "logging" / "hello_world" / "python" / "main.py"
        )
        _run_expect_failure(
            "Reject a source symlink after materialization",
            [
                *_cli_command(arguments, symlink_fixture.parents[1], "build"),
                "--build-root",
                str(arguments.test_root / "invalid-build" / "symlink"),
                "hello_world.python",
            ],
            "Example source must not contain symlinks",
            environment,
            arguments.test_root,
        )


def _select_test_group(examples_dir: Path, group: str) -> list[str]:
    """Partition published examples by their first declared library owner.

    Args:
        examples_dir: Root of the examples collection.
        group: Examples test group to select.

    Returns:
        Selected example identifiers.

    Raises:
        ValueError: The group is unknown or contains no published examples.
    """
    if group not in {"asset", "simulation", "robot_motion", "rendering", "other", "integration"}:
        raise ValueError(f"Unknown examples test group: {group}")
    selected = []
    for manifest in sorted(
        [*examples_dir.rglob("isaacsim.toml"), *(examples_dir.parent / "benchmarks").rglob("isaacsim.toml")]
    ):
        data = tomllib.loads(manifest.read_text(encoding="utf-8"))
        if not data.get("published", True):
            continue
        owner = data["owners"][0].split(".")[1]
        if owner == "asset":
            owner_group = "asset"
        elif owner == "robot_motion":
            owner_group = "robot_motion"
        elif owner in {"client", "simulation", "physics", "physics_engines"}:
            owner_group = "simulation"
        elif owner in {"rendering", "viewports"}:
            owner_group = "rendering"
        else:
            owner_group = "other"
        if owner_group == group:
            selected.append(data["id"])
    if not selected and group != "integration":
        raise ValueError(f"No published examples in test group: {group}")
    return selected


def _read_test_jobs() -> int:
    """Read how many tests that do not use OVRTX may run at once.

    Returns:
        ``ISAACSIM_EXAMPLES_TEST_JOBS``, or one so that every test runs in order.

    Raises:
        ValueError: If the setting is not a positive integer.
    """
    value = os.environ.get("ISAACSIM_EXAMPLES_TEST_JOBS")
    if value is None:
        return 1
    try:
        test_jobs = int(value)
    except ValueError as error:
        raise ValueError(f"ISAACSIM_EXAMPLES_TEST_JOBS must be a positive integer, got {value!r}") from error
    if test_jobs < 1:
        raise ValueError(f"ISAACSIM_EXAMPLES_TEST_JOBS must be a positive integer, got {value!r}")
    return test_jobs


def _read_example_parallelism() -> tuple[int, int]:
    """Bound concurrent examples and each compiler pool by one CPU allocation.

    Returns:
        Maximum example builds and compiler processes per example.

    Raises:
        ValueError: If an explicit example worker setting is not a positive integer.
    """
    budget = _BUILD_RESOURCES.available_cpu_count()
    requested = {}
    for name in ("ISAACSIM_EXAMPLES_BUILD_JOBS", "ISAACSIM_EXAMPLES_COMPILE_JOBS"):
        value = os.environ.get(name)
        if value is not None:
            try:
                requested[name] = int(value)
            except ValueError as error:
                raise ValueError(f"{name} must be a positive integer, got {value!r}") from error
            if requested[name] < 1:
                raise ValueError(f"{name} must be a positive integer, got {value!r}")
    build_jobs = min(budget, requested.get("ISAACSIM_EXAMPLES_BUILD_JOBS", 1))
    compile_budget = max(1, budget // build_jobs)
    compile_jobs = min(compile_budget, requested.get("ISAACSIM_EXAMPLES_COMPILE_JOBS", compile_budget))
    return build_jobs, compile_jobs


def _run_alongside(background: Callable[[], None], foreground: Callable[[], None]) -> None:
    """Run ``background`` in a thread while ``foreground`` runs, and wait for both.

    The thread sees the caller's context variables, so its phases join the same report.

    Args:
        background: Operation to overlap with ``foreground``.
        foreground: Operation run on the calling thread.

    Raises:
        BaseException: The ``foreground`` failure, noting any ``background`` failure, or otherwise the
            ``background`` failure.
    """
    failures: list[BaseException] = []
    finished = threading.Event()

    def run_background() -> None:
        try:
            background()
        except BaseException as error:
            failures.append(error)
        finally:
            finished.set()

    def wait_for_background(timeout: float | None = None) -> None:
        # Poll in short steps; a single blocking wait does not see Ctrl+C on Windows.
        deadline = None if timeout is None else time.monotonic() + timeout
        while not finished.wait(0.5) and (deadline is None or time.monotonic() < deadline):
            pass

    children = _ChildGroup()
    context = contextvars.copy_context()
    context.run(_CHILD_GROUP.set, children)
    # A daemon thread, so an interrupted run can return without waiting for grandchildren of its killed children.
    thread = threading.Thread(target=context.run, args=(run_background,), daemon=True)
    thread.start()
    foreground_error = None
    try:
        try:
            foreground()
        except Exception as error:
            foreground_error = error
        wait_for_background()
    except BaseException as interrupt:
        # On an interrupt while running or waiting, stop the background's children, including any it starts later.
        children.stop()
        wait_for_background(_INTERRUPT_GRACE_SECONDS)
        _note_overlapped_failures(interrupt, failures)
        raise
    if foreground_error is not None:
        _note_overlapped_failures(foreground_error, failures)
        raise foreground_error
    if failures:
        raise failures[0]


def _note_overlapped_failures(error: BaseException, failures: list[BaseException]) -> None:
    """Add the first line of each overlapped failure to ``error``, whose output was already streamed."""
    for failure in failures:
        summary = next((line for line in str(failure).splitlines() if line), type(failure).__name__)
        error.add_note(f"The overlapped operation also failed: {summary}")


def _run_policy_provider_tests(
    arguments: argparse.Namespace,
    environment: dict[str, str],
    examples_root: Path,
    build_root: Path,
    *,
    selectors: list[str] | None = None,
) -> None:
    """Validate independent optional executors without the default example dependency overlay.

    Args:
        arguments: CTest-provided source, interpreter, and report settings.
        environment: Installed SDK and runtime dependency environment.
        examples_root: Materialized examples collection, not the source checkout.
        build_root: Example builds whose default dependency overlay must be excluded.
        selectors: Selected example IDs, or None for all published examples.

    Raises:
        FileNotFoundError: The selected H1 example or benchmark has no materialized rollout script.
    """
    isolated = environment.copy()
    overlay = (build_root / "python-dependencies").resolve()
    isolated["PYTHONPATH"] = os.pathsep.join(
        path for path in environment["PYTHONPATH"].split(os.pathsep) if path and Path(path).resolve() != overlay
    )
    command = [
        str(arguments.python),
        str(arguments.examples_dir.parent / "libraries/isaacsim/robot_motion/policy/tests/run_isolated_providers.py"),
        "--dependencies-dir",
        str(arguments.test_root / "policy-providers"),
    ]
    for h1, flag, label in (
        (examples_root / "series/robot_policy/locomotion", "--h1-rollout", "example"),
        (examples_root.parent / "benchmarks/robot_motion/policy/h1", "--h1-benchmark-rollout", "benchmark"),
    ):
        manifest_path = h1 / "isaacsim.toml"
        if manifest_path.is_file():
            manifest = tomllib.loads(manifest_path.read_text(encoding="utf-8"))
            if manifest.get("published", True) and (selectors is None or manifest["id"] in selectors):
                rollout = h1 / "test.py"
                if not rollout.is_file():
                    raise FileNotFoundError(f"Selected H1 {label} is missing its rollout test: {rollout}")
                command += [flag, str(rollout.resolve())]
    if arguments.junit_output is not None:
        command += [
            "--junit-output",
            str(arguments.junit_output.with_name(arguments.junit_output.stem + "-providers.xml")),
        ]
    _run_checked("Test isolated policy providers", command, isolated, examples_root)


def _run_full_integration(arguments: argparse.Namespace) -> None:
    """Validate and execute every materialized example in one job.

    Args:
        arguments: CTest-provided integration settings.

    Raises:
        RuntimeError: Runtime dependency validation creates a Python dependency target, the default-all run does not
            report the unconfigured example as skipped, or passthrough arguments are not preserved.
    """
    group = os.environ.get("ISAACSIM_EXAMPLES_TEST_GROUP", "")
    # CTest runs this suite serially, so its examples can share the full allocation. The policy provider checks
    # overlap them, preparing and testing their environments at once. Optional H1 rollouts run only when selected.
    build_jobs, compile_jobs = _read_example_parallelism()
    test_jobs = _read_test_jobs()
    selectors = _select_test_group(arguments.examples_dir, group) if group else []
    if arguments.test_root.exists():
        _remove_test_tree(arguments.test_root)
    test_root_libraries = arguments.test_root / "source" / "libraries"
    test_root_libraries.mkdir(parents=True)
    shutil.copy2(
        arguments.system_requirements_file,
        test_root_libraries / arguments.system_requirements_file.name,
    )
    sdk_prefix = arguments.test_root / "sdk"
    python_prefix = arguments.test_root / "python-package"
    materialized_repository = arguments.test_root / "materialized"
    materialized_examples = materialized_repository / "source" / "examples"
    build_root = materialized_repository / "_build" / "examples"
    _install_declared_requirements(
        arguments,
        arguments.examples_dir,
        sdk_prefix,
        python_prefix,
        selectors=selectors or None,
    )
    _reject_installed_build_paths(arguments, sdk_prefix, python_prefix)

    environment = _runtime_environment(
        arguments,
        sdk_prefix,
        python_prefix,
        python_dependency_dir=build_root / "python-dependencies",
    )
    if not group or group == "integration":
        selected_repository = arguments.test_root / "selected-example"
        selected_examples = selected_repository / "source" / "examples"
        _materialize_selected_workspace(
            arguments.examples_dir,
            arguments.system_requirements_file,
            selected_examples,
            ("libraries/isaacsim_common/logging/hello_world/python",),
        )
        selected_sdk_prefix = arguments.test_root / "selected-example-sdk"
        selected_python_prefix = arguments.test_root / "selected-example-python-package"
        _install_declared_requirements(
            arguments,
            selected_examples,
            selected_sdk_prefix,
            selected_python_prefix,
        )
        selected_environment = _runtime_environment(arguments, selected_sdk_prefix, selected_python_prefix)
        _run_checked(
            "Test a minimal installer-selected example workspace",
            [
                *_cli_command(arguments, selected_repository, "test"),
                *_build_options(arguments, selected_repository / "_build" / "examples"),
            ],
            selected_environment,
            selected_repository,
        )

    _copy_authored_tree(arguments.examples_dir, materialized_examples)
    _copy_authored_tree(arguments.examples_dir.parent / "benchmarks", materialized_examples.parent / "benchmarks")
    _copy_target_dependencies(arguments.examples_dir, materialized_examples)
    materialized_libraries = materialized_repository / "source" / "libraries"
    materialized_libraries.mkdir()
    shutil.copy2(
        arguments.system_requirements_file,
        materialized_libraries / arguments.system_requirements_file.name,
    )

    def test_examples() -> None:
        _run_checked(
            "Validate the untouched examples collection and test its examples",
            [
                *_cli_command(arguments, materialized_repository, "test"),
                *_build_options(arguments, build_root),
                "--refresh-python-dependencies",
                "--build-jobs",
                str(build_jobs),
                "--compile-jobs",
                str(compile_jobs),
                "--test-jobs",
                str(test_jobs),
                *selectors,
                *(
                    [
                        "--junit-output",
                        str(arguments.junit_output.with_name("source-libraries-examples-cases.xml")),
                    ]
                    if getattr(arguments, "junit_output", None)
                    else []
                ),
            ],
            environment,
            materialized_repository,
        )

    if not group or group == "robot_motion":
        # Provider checks belong to the robot_motion shard regardless of its example IDs.
        # They use independent library fixtures and isolated environments,
        # so they overlap the example run instead of preceding it.
        providers = functools.partial(
            _run_policy_provider_tests,
            arguments,
            environment,
            materialized_examples,
            build_root,
            selectors=selectors or None,
        )
        _run_alongside(providers, test_examples)
    elif group != "integration":
        test_examples()
    _validate_materialized_roots(materialized_examples)
    if arguments.metrics_output is not None:
        metrics = {
            "schema_version": 1,
            **_directory_storage(build_root),
        }
        _write_metrics(arguments.metrics_output.resolve(), metrics)
        print(f"Source examples build: {metrics['disk_size_bytes'] / (1024 * 1024 * 1024):.2f} GiB on disk")
    if group and group != "integration":
        return
    dependency_index = _create_dependency_probe_index(arguments.test_root)
    environment["PIP_FIND_LINKS"] = str(dependency_index)
    _add_series_fixture(materialized_examples)
    _add_external_dependency_fixtures(materialized_examples)

    selected_external_repository = arguments.test_root / "selected-external"
    selected_external_examples = selected_external_repository / "source" / "examples"
    _materialize_selected_workspace(
        materialized_examples,
        arguments.system_requirements_file,
        selected_external_examples,
        (
            "libraries/runner_external/declared",
            "libraries/runner_external/consumer",
        ),
    )
    selected_external_sdk_prefix = arguments.test_root / "selected-external-sdk"
    selected_external_python_prefix = arguments.test_root / "selected-external-python-package"
    _install_declared_requirements(
        arguments,
        selected_external_examples,
        selected_external_sdk_prefix,
        selected_external_python_prefix,
    )
    selected_external_environment = _runtime_environment(
        arguments,
        selected_external_sdk_prefix,
        selected_external_python_prefix,
    )
    selected_external_environment["PIP_NO_INDEX"] = "1"
    selected_external_environment["PIP_FIND_LINKS"] = str(dependency_index)
    selected_external_build_root = selected_external_repository / "_build" / "examples"
    _run_expect_failure(
        "Require external dependencies to be built before runtime",
        [
            *_cli_command(arguments, selected_external_examples.parents[1], "run"),
            *_build_options(arguments, selected_external_build_root),
            "runner_external.declared",
        ],
        "Shared Python dependencies are not built.",
        selected_external_environment,
        selected_external_repository,
    )
    _run_expect_failure(
        "Require external dependencies to be built before no-build tests",
        [
            *_cli_command(arguments, selected_external_examples.parents[1], "test"),
            *_build_options(arguments, selected_external_build_root),
            "--no-build",
        ],
        "Shared Python dependencies are not built.",
        selected_external_environment,
        selected_external_repository,
    )
    if (selected_external_build_root / "python-dependencies").exists():
        raise RuntimeError("Runtime dependency validation created a Python dependency target")
    _run_checked(
        "Test a minimal installer-selected external dependency workspace",
        [
            *_cli_command(arguments, selected_external_examples.parents[1], "test"),
            *_build_options(arguments, selected_external_build_root),
        ],
        selected_external_environment,
        selected_external_repository,
    )

    selected_series_repository = arguments.test_root / "selected-series"
    selected_series_examples = selected_series_repository / "source" / "examples"
    _materialize_selected_workspace(
        materialized_examples,
        arguments.system_requirements_file,
        selected_series_examples,
        (
            "series/runner_smoke/introduction",
            "series/runner_smoke/independent_practice",
        ),
        ("series/runner_smoke",),
    )
    selected_series_sdk_prefix = arguments.test_root / "selected-series-sdk"
    selected_series_python_prefix = arguments.test_root / "selected-series-python-package"
    _install_declared_requirements(
        arguments,
        selected_series_examples,
        selected_series_sdk_prefix,
        selected_series_python_prefix,
    )
    selected_series_environment = _runtime_environment(
        arguments,
        selected_series_sdk_prefix,
        selected_series_python_prefix,
    )
    selected_series_environment["PIP_NO_INDEX"] = "1"
    selected_series_environment["PIP_FIND_LINKS"] = str(dependency_index)
    selected_series_output = _run_checked(
        "Test a minimal installer-selected series workspace",
        [
            *_cli_command(arguments, selected_series_examples.parents[1], "test"),
            *_build_options(arguments, selected_series_repository / "_build" / "examples"),
        ],
        selected_series_environment,
        selected_series_repository,
    )
    if "runner_smoke.independent_practice: skipped" not in selected_series_output:
        raise RuntimeError(
            f"Default-all test did not report the unconfigured example as skipped\n{selected_series_output}"
        )
    selected_series_environment["ISAACSIM_SERIES_SMOKE"] = "enabled"
    _run_checked(
        "Run a series step through the shared external dependency environment",
        [
            *_cli_command(arguments, selected_series_examples.parents[1], "run"),
            *_build_options(arguments, selected_series_repository / "_build" / "examples"),
            "runner_smoke.independent_practice",
        ],
        selected_series_environment,
        selected_series_repository,
    )
    # These control-flow contracts need only the synthetic series and its tiny dependency probe.
    # Keep rebuilding through the public CLI; the real collection was exercised above.
    fixture_root = selected_series_examples.parents[1]
    fixture_options = _build_options(arguments, selected_series_repository / "_build" / "examples")
    _run_checked(
        "Run one named test configuration with an explicit installed environment",
        [
            *_cli_command(arguments, fixture_root, "test", *fixture_options),
            "--installed",
            "runner_smoke.introduction:override",
        ],
        selected_series_environment,
        selected_series_repository,
    )
    _run_expect_failure(
        "Reject developer mode outside a source checkout",
        [*_cli_command(arguments, fixture_root, "run", *fixture_options), "--dev", "runner_smoke.independent_practice"],
        "--dev requires an Isaac Sim source checkout",
        selected_series_environment,
        selected_series_repository,
    )
    _run_expect_failure(
        "Reject conflicting environment overrides",
        [
            *_cli_command(arguments, fixture_root, "run", *fixture_options),
            "--dev",
            "--installed",
            "runner_smoke.independent_practice",
        ],
        "argument --installed: not allowed with argument --dev",
        selected_series_environment,
        selected_series_repository,
    )
    passthrough_output = _run_checked(
        "Run one example with argument passthrough",
        [
            *_cli_command(arguments, fixture_root, "run", *fixture_options),
            "runner_smoke.independent_practice",
            "--",
            "--integration-smoke",
            "two words",
        ],
        selected_series_environment,
        selected_series_repository,
    )
    if "Arguments: ['--integration-smoke', 'two words']" not in passthrough_output:
        raise RuntimeError(f"Run did not preserve passthrough arguments\n{passthrough_output}")
    script_path_output = _run_checked(
        "Run one example by its declared Python script path",
        [
            *_cli_command(arguments, fixture_root, "run", *fixture_options),
            "series/runner_smoke/independent_practice/main.py",
            "--",
            "--integration-smoke",
            "two words",
        ],
        selected_series_environment,
        selected_series_repository,
    )
    if "Arguments: ['--integration-smoke', 'two words']" not in script_path_output:
        raise RuntimeError(f"Script-path run did not preserve passthrough arguments\n{script_path_output}")
    _add_failure_fixture(selected_series_examples)
    _run_expect_failure(
        "Report a failed output assertion",
        [*_cli_command(arguments, fixture_root, "test", *fixture_options), "runner_failure:assertion_failure"],
        "stdout does not contain: Missing output.",
        selected_series_environment,
        selected_series_repository,
    )
    _run_expect_failure(
        "Terminate a timed-out test",
        [*_cli_command(arguments, fixture_root, "test", *fixture_options), "runner_failure:timeout"],
        "timed out after 1 seconds",
        selected_series_environment,
        selected_series_repository,
    )
    _run_expect_failure(
        "Exclude an unpublished example",
        [*_cli_command(arguments, fixture_root, "test", *fixture_options), "runner_unpublished"],
        "Unknown example ID: runner_unpublished",
        selected_series_environment,
        selected_series_repository,
    )
    _run_expect_failure(
        "Reject a build root inside source/examples",
        [
            *_cli_command(arguments, materialized_repository, "build"),
            "--build-root",
            str(materialized_examples / "generated_output"),
            "hello_world.python",
        ],
        "Build root must remain outside source/examples",
        environment,
        materialized_repository,
    )
    _exercise_invalid_source_rejections(arguments, environment)


def main() -> int:
    """Run the examples integration test.

    Returns:
        Process exit code.
    """
    arguments = _parse_arguments()
    token = None
    if getattr(arguments, "junit_output", None) is not None:
        # A setup failure must not leave a previous run's example cases in the report directory.
        for name in ("source-libraries-examples-cases.xml", "source-libraries-examples-cases-preparation.xml"):
            arguments.junit_output.with_name(name).unlink(missing_ok=True)
        package = sys.modules["isaacsim_examples_reporting"] = ModuleType("isaacsim_examples_reporting")
        package.__path__ = [str(arguments.examples_dir.parent / "cli")]
        previous_bytecode_setting = sys.dont_write_bytecode
        try:
            sys.dont_write_bytecode = True
            output = importlib.import_module(f"{package.__name__}.core.output")
        finally:
            sys.dont_write_bytecode = previous_bytecode_setting
        token = _PHASE_REPORT.set(output._JUnitReport(arguments.junit_output, "examples.integration"))
    try:
        _run_full_integration(arguments)
        # CI keeps the example builds so clang-tidy can reuse their compilation databases.
        if arguments.test_root.exists() and os.environ.get("ISAACSIM_EXAMPLES_KEEP_TEST_ROOT") != "1":
            with _measure_phase("Clean successful integration workspace"):
                _remove_test_tree(arguments.test_root)
    finally:
        if token is not None:
            _PHASE_REPORT.reset(token)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
