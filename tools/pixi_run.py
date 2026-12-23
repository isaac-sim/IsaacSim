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

"""Run the standalone library build and the full build with isolated Pixi environments.

Run this module in a Pixi environment through ``tools/pixi.sh`` or ``tools/pixi.bat``. They download and verify
the pinned Pixi release.
"""

from __future__ import annotations

import argparse
import contextlib
import hashlib
import importlib.util
import os
import platform
import re
import signal
import subprocess
import sys
import time
from collections.abc import Sequence
from pathlib import Path
from typing import Any

from pixi_licenses import PixiLicenseError, collect_python_licenses

_WINDOWS_DIAGNOSTICS_SPEC = importlib.util.spec_from_file_location(
    "isaacsim_windows_diagnostics", Path(__file__).resolve().parents[1] / "source/libraries/windows_diagnostics.py"
)
if _WINDOWS_DIAGNOSTICS_SPEC is None or _WINDOWS_DIAGNOSTICS_SPEC.loader is None:
    raise RuntimeError("Cannot load Windows build diagnostics")
_WINDOWS_DIAGNOSTICS = importlib.util.module_from_spec(_WINDOWS_DIAGNOSTICS_SPEC)
_WINDOWS_DIAGNOSTICS_SPEC.loader.exec_module(_WINDOWS_DIAGNOSTICS)
log_windows_diagnostics = _WINDOWS_DIAGNOSTICS.log_windows_diagnostics
log_dependency_activation = _WINDOWS_DIAGNOSTICS.log_dependency_activation

PIXI_LICENSE_DIRECTORY = Path("_build") / "PACKAGE-LICENSES"
PIXI_LICENSE_FILENAME = "isaacsim-libraries-PIP-LICENSES.txt"
PIXI_LICENSE_FILE_VARIABLE = "ISAACSIM_PIXI_LICENSE_FILE"
SCRUBBED_BUILD_VARIABLES = frozenset(
    {
        "CC",
        "CXX",
        "CUDAHOSTCXX",
        "CMAKE_PREFIX_PATH",
        "CPATH",
        "CPLUS_INCLUDE_PATH",
        "INCLUDE",
        "LD_LIBRARY_PATH",
        "LIB",
        "LIBPATH",
        "LIBRARY_PATH",
        "PKG_CONFIG_PATH",
        "PYTHONHOME",
        "PYTHONPATH",
    }
)


class PixiBootstrapError(RuntimeError):
    """Error raised when the pinned Pixi executable cannot be used safely."""


def _repository_root() -> Path:
    """Return the repository root containing this launcher."""
    return Path(__file__).resolve().parents[1]


def _detect_platform() -> str:
    """Return the supported platform identifier for the current host.

    Returns:
        Platform identifier such as ``linux-x86_64``.

    Raises:
        PixiBootstrapError: If the host operating system or architecture is unsupported.
    """
    machine = platform.machine().lower()
    if sys.platform == "win32" and machine in {"amd64", "x86_64"}:
        return "windows-x86_64"
    if sys.platform.startswith("linux") and machine in {"amd64", "x86_64"}:
        return "linux-x86_64"
    if sys.platform.startswith("linux") and machine in {"aarch64", "arm64"}:
        return "linux-aarch64"
    raise PixiBootstrapError(f"Unsupported Pixi host: {sys.platform}/{machine}")


def ensure_pixi(*, repository_root: Path | None = None) -> Path:
    """Return the Pixi executable that runs this checkout.

    Inside ``pixi run`` for this checkout, return ``PIXI_EXE``. Otherwise, ask ``tools/pixi.sh`` or
    ``tools/pixi.bat`` to download and verify the pinned release.

    Args:
        repository_root: Repository root override used by tests.

    Returns:
        Path to the verified executable.

    Raises:
        PixiBootstrapError: The bootstrap script fails.
    """
    root = (repository_root or _repository_root()).resolve()
    executable = os.environ.get("PIXI_EXE")
    project = os.environ.get("PIXI_PROJECT_ROOT")
    if executable and project and Path(project).resolve() == root:
        return Path(executable)
    script = root / "tools" / ("pixi.bat" if os.name == "nt" else "pixi.sh")
    result = subprocess.run([str(script), "--path"], capture_output=True, text=True, check=False)
    if result.returncode != 0:
        raise PixiBootstrapError(f"{script} failed (exit code {result.returncode}):\n{result.stderr.strip()}")
    return Path(result.stdout.strip().splitlines()[-1])


def normalize_windows_path(environment: dict[str, str]) -> None:
    """Remove PATH quotes that break Visual Studio batch activation."""
    for name, value in environment.items():
        if name.casefold() == "path":
            # A quote can enclose several semicolon-separated directories on CI runners.
            environment[name] = value.replace('"', "")


def _create_pixi_environment() -> dict[str, str]:
    """Create the controlled environment for standalone Pixi invocations."""
    environment = os.environ.copy()
    for variable in SCRUBBED_BUILD_VARIABLES:
        environment.pop(variable, None)
    environment["PIXI_NO_CONFIG"] = "1"
    environment["PIXI_TLS_ROOT_CERTS"] = "webpki"
    if os.name == "nt":
        normalize_windows_path(environment)
        # The CPU build pool has a stale NVIDIA driver whose nvcuda64.dll crashes during Rattler's host probes. Explicit
        # values are required: empty overrides are not preserved reliably by every Windows process launcher.
        environment["CONDA_OVERRIDE_CUDA"] = "0"
        environment["CONDA_OVERRIDE_CUDA_ARCH"] = "0.0"
    environment["PYTHONDONTWRITEBYTECODE"] = "1"
    return environment


def _run_foreground(command: Sequence[str], **options: Any) -> int:
    """Run a command in the caller's process group and forward SIGTERM and SIGHUP to it.

    Terminal signals already reach the child through the shared foreground process group.
    Other senders signal only this launcher, so forward the signal to let the child tear
    down its own descendants. Pixi forwards it to the task it runs.

    Args:
        command: Command and arguments to run.
        **options: Keyword arguments for ``subprocess.run`` and ``subprocess.Popen``.

    Returns:
        Exit status of the child, negative when it died from a signal.
    """
    if os.name == "nt":
        return subprocess.run(command, **options, check=False).returncode
    process = subprocess.Popen(command, **options)

    def forward(signum: int, _frame: Any) -> None:
        with contextlib.suppress(ProcessLookupError):
            process.send_signal(signum)

    previous = {sig: signal.signal(sig, forward) for sig in (signal.SIGTERM, signal.SIGHUP)}
    try:
        return process.wait()
    except BaseException:
        process.kill()
        raise
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)


def _run_pixi(
    executable: Path,
    arguments: Sequence[str],
    *,
    repository_root: Path,
    environment: dict[str, str] | None = None,
) -> int:
    """Run the verified Pixi executable with repository-controlled configuration.

    Args:
        executable: Verified Pixi executable.
        arguments: Pixi subcommand and arguments.
        repository_root: Repository root.
        environment: Environment for Pixi, or ``None`` for the default.

    Returns:
        Exit status of Pixi.

    Raises:
        PixiBootstrapError: ``arguments`` is empty.
        OSError: The Pixi executable cannot be launched.
    """
    if not arguments:
        raise PixiBootstrapError("Pixi arguments must include a subcommand")
    command = [str(executable), arguments[0], "--manifest-path", str(repository_root / "pixi.toml"), *arguments[1:]]
    options = {
        "cwd": repository_root,
        "env": environment if environment is not None else _create_pixi_environment(),
    }
    if os.name == "nt" and arguments[0] == "install":
        log_windows_diagnostics(repository_root, "pixi-install-before", options["env"])
    started = time.time()
    try:
        status = _run_foreground(command, **options)
    except OSError as error:
        if os.name == "nt":
            log_windows_diagnostics(
                repository_root,
                "pixi-launch-failed",
                options["env"],
                context={"error": type(error).__name__, "winerror": getattr(error, "winerror", None)},
                force=True,
            )
        raise
    if os.name == "nt" and status:
        log_windows_diagnostics(
            repository_root, "pixi-failed", options["env"], context={"returncode": status}, force=True
        )
        if arguments[0] == "install":
            log_dependency_activation(repository_root, options["env"], since=started)
    return status


def _read_option(arguments: Sequence[str], name: str, default: str) -> str:
    """Read the last exact command-line option in split or assignment form.

    The library build uses ``argparse``'s last-value-wins behavior for repeated
    scalar options. Environment selection must make the same choice before the
    build starts. Abbreviated selectors are rejected here because accepting an
    abbreviation downstream can otherwise select a different dependency
    environment in this launcher.

    Args:
        arguments: Command-line arguments.
        name: Option name.
        default: Value returned when the option is absent.

    Returns:
        The option value.

    Raises:
        PixiBootstrapError: The option is abbreviated or has no value.
    """
    value = default
    for index, argument in enumerate(arguments):
        option_name = argument.partition("=")[0]
        is_abbreviated = (
            len(option_name) > 2
            and option_name.startswith("--")
            and option_name != name
            and name.startswith(option_name)
        )
        if is_abbreviated:
            raise PixiBootstrapError(f"Abbreviated option {option_name!r} is not supported; use {name}")
        if argument == name:
            if index + 1 >= len(arguments) or arguments[index + 1].startswith("-"):
                raise PixiBootstrapError(f"{name} requires a value")
            value = arguments[index + 1]
        if argument.startswith(f"{name}="):
            value = argument.partition("=")[2]
            if not value:
                raise PixiBootstrapError(f"{name} requires a value")
    return value


def _has_option(arguments: Sequence[str], *names: str) -> bool:
    """Return whether command arguments contain one of the named options."""
    return any(argument in names or any(argument.startswith(f"{name}=") for name in names) for argument in arguments)


def _select_library_environments(arguments: Sequence[str]) -> tuple[str, ...]:
    """Select the isolated dependency environments for a library command.

    Args:
        arguments: Library command arguments.

    Returns:
        Names of the dependency environments to use.

    Raises:
        PixiBootstrapError: The dependency profile is ``latest``.
    """
    if _has_option(arguments, "--pull-only"):
        return (
            "examples-runner",
            "build-driver",
            "native-runtime",
            "runtime",
            "schema-build",
            "test",
            "wheel-build",
            "minimum-runtime",
            "minimum-test",
            "minimum-wheel-build",
        )
    profile = _read_option(arguments, "--profile", "standard")
    dependency_profile = _read_option(arguments, "--dependency-profile", "locked")
    if dependency_profile == "latest":
        raise PixiBootstrapError(
            "--dependency-profile latest is not reproducible; update pixi.lock in the dependency-update workflow"
        )
    python_enabled = profile in {"standard", "python-modules", "werror"}
    minimum = dependency_profile == "minimum"
    runtime_environment = "minimum-runtime" if minimum else "runtime"
    test_environment = "minimum-test" if minimum else "test"
    wheel_environment = "minimum-wheel-build" if minimum else "wheel-build"
    if _has_option(arguments, "--test-only"):
        if _read_option(arguments, "--test-regex", "") == "^tests-examples$" and python_enabled:
            # Example installation copies native USD schemas from this isolated payload.
            return ("build-driver", "native-runtime", runtime_environment)
        return (
            ("build-driver", "native-runtime", runtime_environment, test_environment)
            if python_enabled
            else ("build-driver", "native-runtime")
        )
    selected = ["build-driver", "native-runtime"]
    if python_enabled:
        selected.extend((runtime_environment, "schema-build", test_environment))
    else:
        selected.append("schema-build")
    if _has_option(arguments, "--wheel"):
        selected.append(wheel_environment)
    return tuple(selected)


def _pixi_environment_prefix(repository_root: Path, environment_name: str) -> Path:
    """Return the installed prefix for a named Pixi environment."""
    return repository_root / ".pixi" / "envs" / environment_name


def _python_site_packages(prefix: Path) -> Path:
    """Return the site-packages directory in a Pixi environment prefix.

    Args:
        prefix: Pixi environment prefix.

    Returns:
        The ``site-packages`` directory.

    Raises:
        PixiBootstrapError: The site-packages directory is missing or ambiguous.
    """
    if os.name == "nt":
        site_packages = prefix / "Lib" / "site-packages"
    else:
        python_directories = (
            path
            for path in (prefix / "lib").iterdir()
            if path.is_dir() and not path.is_symlink() and re.fullmatch(r"python[0-9]+\.[0-9]+", path.name)
        )
        candidates = sorted(path / "site-packages" for path in python_directories if (path / "site-packages").is_dir())
        if len(candidates) != 1:
            raise PixiBootstrapError(f"Pixi environment has an ambiguous site-packages layout: {prefix}")
        site_packages = candidates[0]
    if not site_packages.is_dir():
        raise PixiBootstrapError(f"Pixi environment site-packages is missing: {site_packages}")
    return site_packages


def _license_output_path(repository_root: Path) -> Path:
    """Return a lock- and platform-specific native-runtime aggregate path.

    Args:
        repository_root: Repository root.

    Returns:
        Path of the license aggregate.

    Raises:
        PixiBootstrapError: The Pixi lock file cannot be read.
    """
    digest = hashlib.sha256()
    try:
        digest.update((repository_root / "pixi.lock").read_bytes())
    except OSError as error:
        raise PixiBootstrapError(f"Cannot read the Pixi lock file: {repository_root / 'pixi.lock'}") from error
    digest.update(b"\0")
    digest.update(_detect_platform().encode("utf-8"))
    selection_key = digest.hexdigest()[:24]
    return repository_root / PIXI_LICENSE_DIRECTORY / selection_key / PIXI_LICENSE_FILENAME


def _collect_native_runtime_licenses(prefix: Path, output_path: Path) -> None:
    """Collect notices for the locked Python payload redistributed by native modules.

    Args:
        prefix: Pixi environment prefix.
        output_path: Path of the license aggregate to write.

    Raises:
        PixiBootstrapError: The Python license collection fails.
    """
    try:
        collect_python_licenses([_python_site_packages(prefix)], output_path)
    except PixiLicenseError as error:
        raise PixiBootstrapError(str(error)) from error


def _install_locked_environment(
    executable: Path,
    repository_root: Path,
    environment_name: str,
    *,
    offline: bool,
) -> None:
    """Install one named environment without permitting lock-file changes.

    Args:
        executable: Verified Pixi executable.
        repository_root: Repository root.
        environment_name: Environment to install.
        offline: Whether to forbid network access.

    Raises:
        PixiBootstrapError: The Pixi install exits with a nonzero status.
    """
    command = [
        "install",
        "--locked",
        "--environment",
        environment_name,
    ]
    if offline:
        command.append("--offline")
    status = _run_pixi(executable, command, repository_root=repository_root)
    if status != 0:
        raise PixiBootstrapError(
            f"Pixi failed to install the locked {environment_name!r} environment (exit code {status})"
        )


def _run_libraries(arguments: Sequence[str]) -> int:
    """Run the library build with isolated Pixi dependency prefixes.

    Args:
        arguments: Library command arguments.

    Returns:
        Exit status of the library build.

    Raises:
        PixiBootstrapError: The OVRTX schema resources cannot be prepared.
    """
    repository_root = _repository_root()
    if _has_option(arguments, "-h", "--help", "-c", "--clean"):
        environment = os.environ.copy()
        environment["PYTHONDONTWRITEBYTECODE"] = "1"
        return subprocess.run(
            [
                sys.executable,
                str(repository_root / "source" / "libraries" / "tools" / "build.py"),
                *arguments,
            ],
            cwd=repository_root,
            env=environment,
            check=False,
        ).returncode
    executable = ensure_pixi(repository_root=repository_root)
    selected_environments = _select_library_environments(arguments)
    driver_environment = "build-driver"
    offline = _has_option(arguments, "--no-pull")
    for environment_name in selected_environments:
        _install_locked_environment(executable, repository_root, environment_name, offline=offline)
    if not _has_option(arguments, "--test-only", "--validate-wheelhouse"):
        status = _run_pixi(
            executable,
            [
                "run",
                "--locked",
                "--no-install",
                "--environment",
                driver_environment,
                "prepare-ovrtx-schemas",
                *(["--offline"] if offline else []),
            ],
            repository_root=repository_root,
        )
        if status != 0:
            raise PixiBootstrapError("Could not prepare the OVRTX schema resources")
    prefixes = {name: _pixi_environment_prefix(repository_root, name) for name in selected_environments}
    license_output = None
    if not _has_option(arguments, "--pull-only", "--test-only", "--validate-wheelhouse"):
        license_output = _license_output_path(repository_root)
        _collect_native_runtime_licenses(prefixes["native-runtime"], license_output)
    environment = _create_pixi_environment()
    environment["ISAACSIM_PIXI_BUILD_PREFIX"] = str(prefixes[driver_environment])
    if os.name != "nt":
        environment["LD_LIBRARY_PATH"] = str(prefixes[driver_environment] / "lib")
    environment["ISAACSIM_PIXI_NATIVE_RUNTIME_DEPS"] = str(_python_site_packages(prefixes["native-runtime"]))
    if license_output is not None:
        environment[PIXI_LICENSE_FILE_VARIABLE] = str(license_output)
    if "schema-build" in selected_environments:
        environment["ISAACSIM_PIXI_SCHEMA_BUILD_DEPS"] = str(_python_site_packages(prefixes["schema-build"]))
    dependency_profile = _read_option(arguments, "--dependency-profile", "locked")
    if dependency_profile == "minimum":
        runtime_name = "minimum-runtime"
        test_name = "minimum-test"
        wheel_name = "minimum-wheel-build"
    else:
        runtime_name = "runtime"
        test_name = "test"
        wheel_name = "wheel-build"
    for variable, environment_name in (
        ("ISAACSIM_PIXI_RUNTIME_DEPS", runtime_name),
        ("ISAACSIM_PIXI_TEST_DEPS", test_name),
        ("ISAACSIM_PIXI_WHEEL_BUILD_DEPS", wheel_name),
    ):
        if environment_name in selected_environments:
            environment[variable] = str(_python_site_packages(prefixes[environment_name]))
    return _run_pixi(
        executable,
        [
            "run",
            "--locked",
            "--no-install",
            "--environment",
            driver_environment,
            "--",
            "python",
            str(repository_root / "source" / "libraries" / "tools" / "build.py"),
            *arguments,
        ],
        repository_root=repository_root,
        environment=environment,
    )


def _run_installer(arguments: Sequence[str]) -> int:
    """Build or test the CLI package in its locked installer environment."""
    root = _repository_root()
    return _run_pixi(
        ensure_pixi(repository_root=root),
        ["run", "--locked", "-e", "installer-build", "--", "python", str(root / "source/cli/build.py"), *arguments],
        repository_root=root,
    )


def _run_all(arguments: Sequence[str]) -> int:
    """Build libraries and examples, or run the selected root build target."""
    if arguments and arguments[0] == "libraries":
        return _run_libraries(arguments[1:])
    if arguments and arguments[0] == "cli":
        return _run_installer(arguments[1:])
    parser = argparse.ArgumentParser(
        prog="build.bat" if os.name == "nt" else "build.sh",
        description="Build all standalone libraries and source examples.",
        epilog="Use 'libraries --help' for library options or 'cli --help' for CLI packaging options.",
    )
    parser.add_argument("-r", "--release", action="store_true", help="Build Release (the default).")
    parser.add_argument("-d", "--debug", action="store_true", help="Build Debug.")
    parser.add_argument("-j", "--jobs", type=int, help="Maximum parallel library build jobs.")
    parser.add_argument("-x", "--rebuild", action="store_true", help="Rebuild the libraries before building examples.")
    parser.add_argument("--test", action="store_true", help="Also run the library CTest suites.")
    parser.add_argument("--wheel", action="store_true", help="Also package library wheels.")
    parser.add_argument("--coverage", action="store_true", help="Instrument native libraries for coverage.")
    parser.add_argument("--no-pull", action="store_true", help="Use cached library dependencies.")
    options = parser.parse_args(arguments)
    status = _run_libraries(arguments)
    if status:
        return status
    configurations = []
    if options.release or not options.debug:
        configurations.append("Release")
    if options.debug:
        configurations.append("Debug")
    root = _repository_root()
    cli = [sys.executable, "-B", str(root / "source" / "cli" / "_run.py"), "build", "--source-root", str(root)]
    execution: dict[str, Any] = {"cwd": root}
    if options.no_pull:
        environment = _create_pixi_environment()
        environment.update(
            PIXI_OFFLINE="true",
            PIXI_EXE=str(ensure_pixi(repository_root=root)),
            PIP_NO_INDEX="1",
            PIP_CONFIG_FILE=os.devnull,
        )
        environment.pop("PIP_FIND_LINKS", None)
        execution["env"] = environment
    for configuration in configurations:
        status = _run_foreground([*cli, "--config", configuration], **execution)
        if status:
            return status
    return 0


def _run_cli(arguments: Sequence[str]) -> int:
    """Run the checkout CLI in the caller's directory without a batch file reparsing its arguments.

    Args:
        arguments: CLI arguments.

    Returns:
        Exit status of the CLI.
    """
    repository_root = _repository_root()
    command = [
        str(ensure_pixi(repository_root=repository_root)),
        "run",
        "--manifest-path",
        str(repository_root / "pixi.toml"),
        "--locked",
        "--environment",
        "examples-runner",
        "--",
        "python",
        "-B",
        str(repository_root / "source" / "cli" / "_run.py"),
        *arguments,
    ]
    return _run_foreground(command, cwd=Path.cwd(), env=_create_pixi_environment())


def _main() -> int:
    """Run the ``libraries``, ``all``, or ``cli`` workflow."""
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)
    for name, description in (
        ("all", "Build all libraries and source examples."),
        ("libraries", "Run the standalone library build."),
        ("cli", "Run isaacsim-cli from this checkout; the Windows completion adapter uses it."),
    ):
        subparsers.add_parser(name, help=description).add_argument("arguments", nargs=argparse.REMAINDER)
    arguments = parser.parse_args()
    command = list(arguments.arguments)
    if command[:1] == ["--"]:
        command = command[1:]
    if arguments.command == "all":
        return _run_all(command)
    if arguments.command == "cli":
        return _run_cli(command)
    return _run_libraries(command)


if __name__ == "__main__":
    try:
        status = _main()
        raise SystemExit(128 - status if status < 0 else status)
    except KeyboardInterrupt:
        raise SystemExit(130) from None
    except PixiBootstrapError as error:
        print(f"Error: {error}", file=sys.stderr)
        raise SystemExit(1) from error
