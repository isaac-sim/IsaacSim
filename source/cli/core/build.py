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


"""Build examples and find the examples that are ready to run."""

from __future__ import annotations

import concurrent.futures
import contextlib
import errno
import hashlib
import importlib.machinery
import importlib.metadata
import io
import json
import os
import re
import runpy
import shutil
import stat
import sys
import sysconfig
import tempfile
import time
from collections.abc import Callable
from contextvars import copy_context
from dataclasses import replace
from pathlib import Path
from typing import Any

from .catalog import _expand_series_selectors, _select_examples
from .contract import SYSTEM_REQUIREMENTS
from .dependencies import (
    _dependency_lock,
    _python_generation,
    _remove_dependency_tree,
    _require_cpp_dependencies,
    _require_python_dependencies,
    _validate_installed_python_dependencies,
    _wrap_cpp_dependency_command,
)
from .manifest import (
    _collect_cpp_packages,
    _collect_python_packages,
    _DependencyConfig,
    _Example,
    _load_collection,
    _raise_walk_error,
    _read_toml,
    _supported_examples,
    _SystemRequirements,
)
from .models import (
    CPP_DEPENDENCY_DIRECTORY,
    DEVELOPER_ENVIRONMENT_DIRECTORY,
    DEVELOPER_ENVIRONMENT_LOCK_SUFFIX,
    DEVELOPER_ENVIRONMENT_VARIABLE,
    PYTHON_DEPENDENCY_DIRECTORY,
    ExampleError,
    ExampleRequest,
    _CppDependencyEnvironment,
    _DeveloperBuild,
    _RuntimeContext,
)
from .output import _BUILD_OUTPUT, BuildOutput, _JUnitReport, _report_build_stage
from .process import (
    _is_redirected_directory,
    _path_lock,
    _prefix_native_runtime_paths,
    _prepend_environment_path,
    _restart_in_environment,
    _run_checked,
)
from .targets import expand_targets


def _read_cmake_cache(path: Path) -> dict[str, str]:
    """Read string values from a configured CMake cache.

    Args:
        path: CMake cache file.

    Returns:
        Cache values indexed by variable name.

    Raises:
        ExampleError: The cache cannot be read.
    """
    try:
        lines = path.read_text(encoding="utf-8").splitlines()
    except OSError as error:
        raise ExampleError(f"Cannot read the configured library build {path}: {error}") from error

    values: dict[str, str] = {}
    for line in lines:
        if not line or line.startswith(("#", "//")) or "=" not in line or ":" not in line.partition("=")[0]:
            continue
        key_and_type, _, value = line.partition("=")
        key, _, _ = key_and_type.partition(":")
        values[key] = value
    return values


def _source_digest(root: Path) -> str:
    """Fingerprint a source tree, excluding generated directories."""
    excluded = frozenset(
        {
            "__pycache__",
            ".isaacsim",
            ".mypy_cache",
            ".pytest_cache",
            ".ruff_cache",
            "dist",
            "node_modules",
        }
    )
    digest = hashlib.sha256()
    root_depth = len(root.parts)
    paths = []
    for directory, directories, files in os.walk(root, onerror=_raise_walk_error):
        directories[:] = [name for name in directories if name not in excluded]
        paths += (Path(directory, name) for name in files)
    for path in sorted(paths):
        relative_parts = path.parts[root_depth:]
        if any(part in excluded for part in relative_parts) or not path.is_file():
            continue
        digest.update("/".join(relative_parts).encode())
        digest.update(b"\0")
        with path.open("rb") as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                digest.update(chunk)
    return digest.hexdigest()


def _cached_source_digest(root: Path, cache_path: Path) -> str:
    """Reuse a tree digest only while every file's identity and change time match.

    Linux change times detect same-size edits even when modification times are restored.
    Other hosts use the full digest because their stat change-time semantics differ.

    Args:
        root: Source tree to fingerprint.
        cache_path: File storing the cached digest and metadata signature.

    Returns:
        The same content digest as an uncached source-tree validation.

    Raises:
        ExampleError: The library sources changed while the digest was computed.
        OSError: A source file cannot be inspected.
    """
    if sys.platform != "linux":
        return _source_digest(root)

    def signature() -> tuple[str, int]:
        """Fingerprint file metadata and return the latest observed change time.

        Returns:
            Metadata digest and latest change time in nanoseconds.

        Raises:
            OSError: A source file cannot be inspected.
        """
        excluded = {
            "__pycache__",
            ".mypy_cache",
            ".pytest_cache",
            ".ruff_cache",
            "dist",
        }
        digest = hashlib.sha256(str(root.resolve()).encode())
        latest_change = 0
        for directory, directories, files in os.walk(root, onerror=_raise_walk_error):
            directories[:] = sorted(name for name in directories if name not in excluded)
            relative_directory = os.path.relpath(directory, root)
            for name in sorted(files):
                if name in excluded:
                    continue
                try:
                    info = os.stat(os.path.join(directory, name))
                except OSError as error:
                    if error.errno not in (
                        errno.ENOENT,
                        errno.ENOTDIR,
                        errno.EBADF,
                        errno.ELOOP,
                    ):
                        raise
                    # Match `Path.is_file()` in the content digest for unresolved links.
                    continue
                if not stat.S_ISREG(info.st_mode):
                    continue
                latest_change = max(latest_change, info.st_mtime_ns, info.st_ctime_ns)
                digest.update(os.path.join(relative_directory, name).encode())
                digest.update(
                    f"\0{info.st_dev}:{info.st_ino}:{info.st_size}:{info.st_mtime_ns}:{info.st_ctime_ns}\0".encode()
                )
        return digest.hexdigest(), latest_change

    before, latest_change = signature()
    try:
        cached = json.loads(cache_path.read_text(encoding="utf-8"))
        # Filesystems can assign identical timestamps to rapid consecutive writes.
        # Never trust a snapshot taken within the timestamp-granularity window.
        validated_at = cached.get("validated_at_ns", 0)
        if (
            latest_change < validated_at - 2_000_000_000
            and validated_at <= time.time_ns()
            and cached.get("signature") == before
            and re.fullmatch(r"[0-9a-f]{64}", cached.get("digest", ""))
        ):
            return cached["digest"]
    except (OSError, ValueError, TypeError, AttributeError):
        pass
    digest = _source_digest(root)
    if signature()[0] != before:
        raise ExampleError("Library sources changed during validation; retry the command")
    temporary: Path | None = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", dir=cache_path.parent, delete=False, encoding="utf-8") as stream:
            temporary = Path(stream.name)
            json.dump(
                {
                    "signature": before,
                    "digest": digest,
                    "validated_at_ns": time.time_ns(),
                },
                stream,
            )
        temporary.replace(cache_path)
    except OSError:
        # A read-only build remains usable; the next invocation hashes it again.
        pass
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)
    return digest


def _artifact_state_digest(path: Path) -> str:
    """Fingerprint validated artifact state without its build timestamp."""
    state = json.loads(path.read_text(encoding="utf-8"))
    state.pop("completed_at", None)
    serialized = json.dumps(state, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(serialized).hexdigest()


def _validate_developer_artifact_state(
    repository_root: Path,
    library_build_dir: Path,
    config: str,
    *,
    validate_sources: bool = True,
) -> Path:
    """Validate successful full-build state and return its developer environment.

    Args:
        repository_root: Source checkout root.
        library_build_dir: Configured library build directory.
        config: Requested build configuration.
        validate_sources: Whether to verify the recorded source digest.

    Returns:
        Developer environment directory.

    Raises:
        ExampleError: The recorded build state, configure inputs, library sources, or developer environment are invalid.
    """
    artifact_path = library_build_dir / "artifact-state.json"
    try:
        artifact_state = json.loads(artifact_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise ExampleError(
            f"Developer artifacts are not current at {library_build_dir}; "
            f"run the library build before examples: {error}"
        ) from error
    if not isinstance(artifact_state, dict):
        raise ExampleError(f"Developer build state is invalid at {library_build_dir}")
    if (
        artifact_state.get("schema_version") != 1
        or artifact_state.get("configuration") != config
        or artifact_state.get("profile") != "standard"
        or artifact_state.get("dependency_profile") != "locked"
        or artifact_state.get("targets") != ["all"]
    ):
        raise ExampleError(f"Developer artifacts are stale or partial at {library_build_dir}; rebuild source/libraries")
    inputs = artifact_state.get("inputs")
    if not isinstance(inputs, dict) or not inputs:
        raise ExampleError(f"Developer artifact inputs are invalid at {artifact_path}")
    for relative_name, expected_digest in inputs.items():
        if not isinstance(relative_name, str) or not isinstance(expected_digest, str):
            raise ExampleError(f"Developer artifact inputs are invalid at {artifact_path}")
        relative_path = Path(relative_name)
        candidate = (repository_root / relative_path).resolve()
        if (
            relative_path.is_absolute()
            or not candidate.is_relative_to(repository_root.resolve())
            or not candidate.is_file()
        ):
            raise ExampleError(f"Developer configure input is unsafe or missing: {relative_name}")
        digest = hashlib.sha256(candidate.read_bytes()).hexdigest()
        if digest != expected_digest:
            raise ExampleError(f"Developer configure input changed since the build: {relative_name}")
    expected_source_digest = artifact_state.get("source_digest")
    source_root = repository_root / "source" / "libraries"
    if (
        not isinstance(expected_source_digest, str)
        or re.fullmatch(r"[0-9a-f]{64}", expected_source_digest) is None
        or (
            validate_sources
            and _cached_source_digest(source_root, library_build_dir / ".source-validation-cache.json")
            != expected_source_digest
        )
    ):
        raise ExampleError("Developer library sources changed since the build; rebuild source/libraries")
    developer_environment = artifact_state.get("developer_environment")
    if not isinstance(developer_environment, dict) or set(developer_environment) != {
        "components",
        "path",
    }:
        raise ExampleError("Developer environment state is missing; rebuild source/libraries")
    relative_path = developer_environment["path"]
    components = developer_environment["components"]
    if (
        relative_path != DEVELOPER_ENVIRONMENT_DIRECTORY
        or not isinstance(components, list)
        or not components
        or any(not isinstance(component, str) or not component for component in components)
    ):
        raise ExampleError("Developer environment state is invalid; rebuild source/libraries")
    environment_path = library_build_dir / relative_path
    if not environment_path.is_dir() or _is_redirected_directory(environment_path):
        raise ExampleError(f"Developer environment is missing or redirected: {environment_path}")
    return environment_path


def _developer_environment_lock(build_directory: Path, *, exclusive: bool) -> contextlib.AbstractContextManager[None]:
    """Coordinate developer-environment readers with replacement and cleanup."""
    lock_path = build_directory.parent / f".{build_directory.name}-{DEVELOPER_ENVIRONMENT_LOCK_SUFFIX}"
    return _path_lock(lock_path, exclusive=exclusive)


def _library_build_dir(repository_root: Path, config: str) -> Path:
    """Return the CMake build directory of the developer libraries."""
    return repository_root / "_build" / f"isaacsim-libraries-{config.lower()}"


def _developer_environment_is_active(developer_build: _DeveloperBuild) -> bool:
    """Return whether this process already runs in the developer environment."""
    return (
        os.environ.get(DEVELOPER_ENVIRONMENT_VARIABLE) == str(developer_build.library_build_dir.resolve())
        and Path(sys.executable).resolve() == developer_build.python.resolve()
    )


def _read_developer_build(repository_root: Path, config: str, *, validate_sources: bool = True) -> _DeveloperBuild:
    """Read the configured library build selected for developer execution.

    Args:
        repository_root: Source checkout root.
        config: Requested build configuration.
        validate_sources: Whether to verify the recorded source digest.

    Returns:
        Configured build tools and paths.

    Raises:
        ExampleError: The configured build is missing, incompatible, incomplete, or invalid.
    """
    library_build_dir = _library_build_dir(repository_root, config)
    cache_path = library_build_dir / "CMakeCache.txt"
    if not cache_path.is_file():
        build_command = ".\\build.bat libraries" if os.name == "nt" else "./build.sh libraries"
        raise ExampleError(
            f"Developer mode requires a configured {config} library build at {library_build_dir}. "
            f"Run {build_command} {'-d' if config.lower() == 'debug' else '-r'} first."
        )
    cache = _read_cmake_cache(cache_path)
    configured_type = cache.get("CMAKE_BUILD_TYPE", "")
    if configured_type.lower() != config.lower():
        raise ExampleError(
            f"Developer build {library_build_dir} is configured as {configured_type or 'an unknown configuration'}, "
            f"not {config}."
        )

    required_values = (
        "CMAKE_COMMAND",
        "CMAKE_GENERATOR",
        "ISAACSIM_PYTHON_INSTALL_DIR",
        "ISAACSIM_PYTHON_RUNTIME_DEPS_DIR",
        "Python_EXECUTABLE",
    )
    missing_values = [name for name in required_values if not cache.get(name)]
    if missing_values:
        raise ExampleError(f"Developer build cache is missing values: {', '.join(missing_values)}")

    cmake = Path(cache["CMAKE_COMMAND"])
    python = Path(cache["Python_EXECUTABLE"])
    python_runtime_dependencies = Path(cache["ISAACSIM_PYTHON_RUNTIME_DEPS_DIR"])
    python_install_dir = Path(cache["ISAACSIM_PYTHON_INSTALL_DIR"])
    if python_install_dir.is_absolute() or any(part in {".", ".."} for part in python_install_dir.parts):
        raise ExampleError("Developer build cache has an invalid ISAACSIM_PYTHON_INSTALL_DIR")
    missing_paths = [path for path in (cmake, python) if not path.is_file()]
    if not python_runtime_dependencies.is_dir():
        missing_paths.append(python_runtime_dependencies)
    if missing_paths:
        raise ExampleError(
            "Developer build dependencies are incomplete; rebuild source/libraries. Missing: "
            + ", ".join(str(path) for path in missing_paths)
        )

    developer_environment = _validate_developer_artifact_state(
        repository_root, library_build_dir, config, validate_sources=validate_sources
    )
    artifact_digest = _artifact_state_digest(library_build_dir / "artifact-state.json")
    for required_directory in (
        developer_environment / "lib" / "cmake",
        developer_environment / python_install_dir,
    ):
        if not required_directory.is_dir():
            raise ExampleError(f"Developer environment is incomplete; rebuild source/libraries: {required_directory}")

    return _DeveloperBuild(
        library_build_dir=library_build_dir,
        cmake=cmake,
        python=python,
        python_install_dir=str(python_install_dir),
        python_runtime_dependencies=python_runtime_dependencies,
        developer_environment=developer_environment,
        artifact_digest=artifact_digest,
        generator=cache["CMAKE_GENERATOR"],
        generator_platform=cache.get("CMAKE_GENERATOR_PLATFORM") or None,
        generator_toolset=cache.get("CMAKE_GENERATOR_TOOLSET") or None,
        make_program=cache.get("CMAKE_MAKE_PROGRAM") or None,
    )


def _check_developer_build(
    repository_root: Path, config: str, *, validate_sources: bool = True
) -> tuple[dict[str, Any], _DeveloperBuild | None]:
    """Report developer readiness without building or preparing dependencies.

    Args:
        repository_root: Source checkout root.
        config: Requested build configuration.
        validate_sources: Whether to verify the recorded source digest.

    Returns:
        Readiness report and valid build description, or None when prerequisites need a build.

    Raises:
        OSError: A build file cannot be inspected.
        ExampleError: The configured build cannot be read or its cache values are invalid.
    """
    command = ".\\build.bat libraries" if os.name == "nt" else "./build.sh libraries"
    command += " -d" if config.lower() == "debug" else " -r"
    try:
        developer_build = _read_developer_build(repository_root, config, validate_sources=validate_sources)
    except (ExampleError, OSError) as error:
        # Unreadable build files are operational failures that a library rebuild cannot fix.
        cause = error.__cause__ if isinstance(error, ExampleError) else error
        if isinstance(cause, OSError) and not isinstance(cause, FileNotFoundError):
            raise
        return {
            "schema_version": 1,
            "ready": False,
            "message": f"The {config} SDK build is not ready for this checkout.",
            "instructions": f"From {repository_root}, run:\n\n{command}\n\nWhen the build finishes, retry your action.",
            "details": str(error),
        }, None
    return (
        {
            "schema_version": 1,
            "ready": True,
            "message": "SDK build ready.",
            "instructions": "",
            "details": "",
        },
        developer_build,
    )


def _create_developer_environment(
    developer_build: _DeveloperBuild,
) -> dict[str, str]:
    """Create the isolated environment for developer example execution."""
    prefix = developer_build.developer_environment
    environment = os.environ.copy()
    environment[DEVELOPER_ENVIRONMENT_VARIABLE] = str(developer_build.library_build_dir.resolve())
    environment["CMAKE_COMMAND"] = str(developer_build.cmake)
    environment["PYTHONDONTWRITEBYTECODE"] = "1"
    runtime_dependencies = Path(developer_build.python_runtime_dependencies)
    # Some third-party runtime distributions ship a CMake package inside the Python
    # distribution, so an example that links one finds it where the environment installed
    # it. The Isaac Sim prefix comes first, so an installed Isaac Sim package always wins
    # over a same-named dependency package.
    environment["CMAKE_PREFIX_PATH"] = os.pathsep.join((str(prefix), str(runtime_dependencies)))
    # Keep the developer environment isolated from incompatible Isaac Sim packages in the caller's Python path.
    environment["PYTHONPATH"] = os.pathsep.join(
        (
            str(prefix / developer_build.python_install_dir),
            str(runtime_dependencies),
        )
    )
    native_runtime_paths = _prefix_native_runtime_paths(prefix)
    if os.name == "nt":
        native_runtime_paths.extend(
            (
                developer_build.python.parent,
                developer_build.python_runtime_dependencies / "usd_exchange.libs",
            )
        )
    _prepend_environment_path(environment, "PATH", native_runtime_paths)
    if os.name != "nt":
        python_library_dir = developer_build.python.parent.parent / "lib"
        library_paths = [python_library_dir, prefix / "lib"]
        # Some wheels ship native libraries inside the package instead of a directory the
        # loader already searches, so an import that links them fails without help. The
        # NVIDIA CUDA wheels use the nvidia/<component>/lib layout; ovui's native _ui
        # extension links libcudart from nvidia-cuda-runtime-cu12 this way.
        library_paths.extend(sorted(runtime_dependencies.glob("nvidia/*/lib")))
        _prepend_environment_path(environment, "LD_LIBRARY_PATH", library_paths)
    return environment


def _initialize_windows_native_toolchain(repository_root: Path | None = None) -> None:
    """Initialize MSVC for native examples in an Isaac Sim source checkout.

    Args:
        repository_root: Source checkout root, or None when no checkout is available.

    Raises:
        ExampleError: The source library build tool cannot initialize MSVC.
    """
    if sys.platform != "win32":
        return

    repository_root = repository_root or Path(__file__).resolve().parents[3]
    build_tool_path = repository_root / "source/libraries/tools/build.py"
    if not build_tool_path.is_file():
        return
    output = _BUILD_OUTPUT.get()
    diagnostics = io.StringIO()
    try:
        with contextlib.ExitStack() as resources:
            if output is not None:
                resources.enter_context(contextlib.redirect_stdout(diagnostics))
                resources.enter_context(contextlib.redirect_stderr(diagnostics))
            build_tool = runpy.run_path(str(build_tool_path))
            build_tool["ensure_windows_msvc_environment"]()
    except Exception as error:
        raise ExampleError(f"Cannot initialize the Windows C++ toolchain: {error}") from error
    finally:
        if output is not None and diagnostics.getvalue():
            output.diagnostic(diagnostics.getvalue())


_STATE_FILE = ".example-build-state.json"


def _create_runtime_environment(
    example: _Example,
    build_dir: Path,
    python_dependency_dir: Path | None = None,
    overrides: dict[str, str] | None = None,
    *,
    python_roots: tuple[Path, ...] = (),
) -> dict[str, str]:
    """Create the inherited runtime environment with declared source roots."""
    environment = os.environ.copy()
    if overrides is not None:
        environment.update(overrides)
    # OpenUSD frames each setting override with banners as wide as the value (the entire MDL path list).
    # Set this before loading USD and leave explicit diagnostic settings intact.
    environment.setdefault("TF_ENV_SETTING_ALERTS_ENABLED", "0")
    environment["PYTHONDONTWRITEBYTECODE"] = "1"
    environment["PYTHONNOUSERSITE"] = "1"
    prefix_paths = [Path(value) for value in environment.get("CMAKE_PREFIX_PATH", "").split(os.pathsep) if value]
    native_runtime_paths = [path for prefix in prefix_paths for path in _prefix_native_runtime_paths(prefix)]
    if os.name == "nt":
        native_runtime_paths.append(Path(sys.executable).parent)
        for python_path in environment.get("PYTHONPATH", "").split(os.pathsep):
            if python_path:
                native_runtime_paths.append(Path(python_path) / "usd_exchange.libs")
    _prepend_environment_path(environment, "PATH", native_runtime_paths)
    if os.name != "nt":
        python_library_dir = Path(sys.executable).parent.parent / "lib"
        library_paths = [
            python_library_dir,
            *(prefix / "lib" for prefix in prefix_paths),
        ]
        _prepend_environment_path(environment, "LD_LIBRARY_PATH", library_paths)
    if example.run.adapter == "python" and example.build.adapter == "cmake":
        _prepend_environment_path(environment, "PYTHONPATH", [build_dir / "python"])
    if python_dependency_dir is not None:
        _prepend_environment_path(environment, "PYTHONPATH", [python_dependency_dir])
    _prepend_environment_path(environment, "PYTHONPATH", list(python_roots))
    # PYTHONPATH does not process cmeel.pth. Expose Pinocchio's nested packages in
    # both developer runtimes and installed example dependency directories.
    python_paths = []
    for entry in filter(None, environment.get("PYTHONPATH", "").split(os.pathsep)):
        python_paths.append(entry)
        python_paths.extend(str(path) for path in sorted(Path(entry).glob("cmeel.prefix/lib/python*/site-packages")))
    environment["PYTHONPATH"] = os.pathsep.join(dict.fromkeys(python_paths))
    return environment


def _create_run_command(
    example: _Example,
    build_dir: Path,
    arguments: tuple[str, ...],
    *,
    python_path: Path | None = None,
    environment: dict[str, str] | None = None,
) -> list[str]:
    """Create the command for an example run adapter.

    Args:
        example: Example to run.
        build_dir: Example's isolated build directory.
        arguments: Literal command-line arguments.
        python_path: Optional Python test script. Executable tests receive the built target before workload arguments.
        environment: Prepared runtime environment, or None for the current environment.

    Returns:
        Executable command and arguments.

    Raises:
        ExampleError: The adapter configuration is incomplete or incompatible, or the command or executable is missing.
    """
    if example.run.adapter == "python":
        return [sys.executable, str(python_path or example.run.path), *arguments]
    if example.run.adapter == "command":
        search_path = (os.environ if environment is None else environment).get("PATH", os.defpath)
        executable = shutil.which(example.run.command, path=search_path)
        if executable is None:
            raise ExampleError(
                f"Command {example.run.command!r} is unavailable in the prepared environment for {example.id}. "
                "Build or install the example's required library components."
            )
        return [str(Path(executable).absolute()), *arguments]
    executable = build_dir / "bin" / example.run.target
    if os.name == "nt":
        executable = executable.with_suffix(".exe")
    if not executable.is_file():
        raise ExampleError(f"Built executable does not exist: {executable}")
    if python_path is not None:
        return [sys.executable, str(python_path), str(executable), *arguments]
    return [str(executable), *arguments]


def _python_roots(example: _Example, targets: tuple[_Example, ...]) -> tuple[Path, ...]:
    """Return the authored directories of one consumer's target dependencies.

    Args:
        example: Consumer to run or test.
        targets: Available authored targets.

    Returns:
        Dependency-first absolute import directories.

    Raises:
        ExampleError: A dependency directory is missing or cannot be represented in a search path.
    """
    roots = tuple(item.root for item in expand_targets(targets, (example,)) if item.id != example.id) if targets else ()
    for root in roots:
        if not root.is_dir() or os.pathsep in str(root):
            raise ExampleError(f"Invalid dependency import directory: {root}")
    return roots


def _cpp_consumer(example: _Example, targets: tuple[_Example, ...]) -> _Example:
    """Select a closure member requiring the prepared C++ environment."""
    closure = expand_targets(targets, (example,)) if targets else (example,)
    return next((item for item in closure if item.requirements.cpp_packages), example)


def _source_dependencies(example: _Example, targets: tuple[_Example, ...]) -> dict[str, dict[str, str]]:
    """Fingerprint dependency directories exposed to a consumer's CMake project."""
    closure = expand_targets(targets, (example,)) if targets else ()
    return {
        item.id: {"path": item.root.resolve().as_posix(), "digest": _source_digest(item.root)}
        for item in closure
        if item.id != example.id
    }


def _build_state(
    example: _Example, config: str, source_digest: str, sdk_digest: str | None, generation: str | None = None
) -> dict[str, object]:
    """Return the record of a current npm or CMake build."""
    if example.build.adapter == "npm":
        return {"source_digest": source_digest, "sdk_digest": sdk_digest}
    state = {"config": config.lower(), "source_digest": source_digest}
    if sdk_digest is not None:
        state["sdk_digest"] = sdk_digest
    if generation is not None:
        state["python_generation"] = generation
    return state


def _find_runnable_examples(
    examples: tuple[_Example, ...],
    build_root: Path,
    config: str,
    sdk_digest: str | None = None,
    *,
    selected_examples: tuple[_Example, ...] | None = None,
    active_python_dependencies: bool = False,
    dependency_config: _DependencyConfig = _DependencyConfig(),
) -> list[str]:
    """Find examples with current outputs and shared dependencies."""
    python_dependency_dir = None
    try:
        if active_python_dependencies:
            _validate_installed_python_dependencies(
                _collect_python_packages(examples, dependency_config.python_overrides),
                None,
            )
        elif not dependency_config.reuse_environment:
            python_dependency_dir = _require_python_dependencies(examples, build_root, dependency_config)
        _require_cpp_dependencies(examples, build_root)
    except (ExampleError, OSError):
        return []
    selected = examples if selected_examples is None else selected_examples
    checked = expand_targets(examples, selected)
    runnable = []
    for example in checked:
        if any(dependency not in runnable for dependency in example.requirements.depends):
            continue
        build_dir = build_root / example.id
        try:
            if dependency_config.reuse_environment:
                python_dependency_dir = _require_python_dependencies(
                    expand_targets(examples, (example,)), build_root, dependency_config
                )
            _create_run_command(example, build_dir, ())
            _python_roots(example, examples)
            if example.build.adapter == "none":
                if example.run.path is not None and example.run.path.is_file():
                    runnable.append(example.id)
                continue
            if example.build.adapter == "cmake":
                cache = _read_cmake_cache(build_dir / "CMakeCache.txt")
                if cache.get("CMAKE_BUILD_TYPE", "").lower() != config.lower():
                    continue
                source_directory = cache.get("CMAKE_HOME_DIRECTORY")
                if not source_directory or Path(source_directory).resolve() != example.root.resolve():
                    continue
                # _create_run_command checked the built executable. Python entry points can import an
                # extension or launch a native executable (for example, `viewports.render_compare`).
                if example.run.adapter != "executable" and not all(
                    (build_dir / "bin" / f"{target}{'.exe' if os.name == 'nt' else ''}").is_file()
                    or any(
                        (build_dir / "python" / f"{target}{suffix}").is_file()
                        for suffix in importlib.machinery.EXTENSION_SUFFIXES
                    )
                    for target in example.build.targets
                ):
                    continue
            try:
                state = json.loads((build_dir / _STATE_FILE).read_text(encoding="utf-8"))
            except ValueError:
                continue
            expected = _build_state(
                example, config, _source_digest(example.root), sdk_digest, _python_generation(python_dependency_dir)
            )
            if example.build.adapter == "cmake":
                sources = _source_dependencies(example, examples)
                if sources:
                    expected["sources"] = sources
            if state == expected:
                runnable.append(example.id)
        except (ExampleError, OSError):
            continue
    return [example.id for example in selected if example.id in runnable]


def _build_npm_example(example: _Example, pixi: _CppDependencyEnvironment | None, dependencies: dict[str, str]) -> None:
    """Install the npm dependencies and build with the prepared pinned Node environment.

    Args:
        example: Application with an npm build configuration.
        pixi: Prepared Pixi environment containing Node.
        dependencies: npm package versions or local package references.

    Raises:
        ExampleError: The Pixi environment is unavailable or a command fails.
    """
    package = example.build.path
    environment = os.environ.copy()
    npm = _wrap_cpp_dependency_command(example, pixi, ["npm", "install", "--no-audit", "--no-fund"], environment)
    manifest = {"type": "module", "dependencies": dependencies}
    (package / "package.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    _run_checked(npm, package, environment)
    _run_checked(_wrap_cpp_dependency_command(example, pixi, ["node", "build.mjs"], environment), package, environment)


def _build_example(
    example: _Example,
    runtime: _RuntimeContext,
    system_requirements: _SystemRequirements,
    build_root: Path,
    cmake: str,
    config: str,
    generator: str | None,
    generator_platform: str | None,
    generator_toolset: str | None,
    make_program: str | None,
    developer_build: _DeveloperBuild | None = None,
    compile_jobs: int | None = None,
) -> Path:
    """Build one example incrementally and return its build directory.

    The caller must initialize the Windows native toolchain before building native examples.

    Args:
        example: Example to build.
        runtime: Shared external dependency environment.
        system_requirements: Release-wide toolchain requirements.
        build_root: Root for isolated builds.
        cmake: CMake executable.
        config: Requested build configuration.
        generator: CMake generator override.
        generator_platform: CMake generator platform override.
        generator_toolset: CMake generator toolset override.
        make_program: CMake build program override.
        developer_build: Configured source build, or None for installed libraries.
        compile_jobs: Maximum concurrent compiler jobs, or None for the default.

    Returns:
        Isolated example build directory.

    Raises:
        ExampleError: The npm environment is unavailable or a build command fails.
    """
    build_dir = build_root / example.id
    if example.build.adapter == "none":
        _report_build_stage(f"Build {example.id}: no build required")
        return build_dir

    if example.build.adapter == "npm":
        dependencies = dict(example.requirements.npm_packages)
        if developer_build is None:
            # Installed wheels ship the npm packages of their npm surface; source builds use the repository workspace.
            manifests = [
                Path(file.locate())
                for module in example.requirements.modules
                if "npm" in module.surfaces
                for file in importlib.metadata.files(module.name) or ()
                if file.name == "package.json"
            ]
            for manifest in manifests:
                dependencies[json.loads(manifest.read_text(encoding="utf-8"))["name"]] = f"file:{manifest.parent}"
        _build_npm_example(example, runtime.cpp_dependencies, dependencies)
        build_dir.mkdir(parents=True, exist_ok=True)
        sdk_digest = developer_build and developer_build.artifact_digest
        state = _build_state(example, config, _source_digest(example.root), sdk_digest)
        (build_dir / _STATE_FILE).write_text(json.dumps(state) + "\n", encoding="utf-8")
        return build_dir

    dependency_dir = runtime.python_dependencies.get(example.id)
    generation = _python_generation(dependency_dir)
    state_path = build_dir / _STATE_FILE
    previous_generation = previous_sources = previous_source_paths = None
    with contextlib.suppress(OSError, ValueError, AttributeError, TypeError, KeyError):
        previous_state = json.loads(state_path.read_text(encoding="utf-8")) if state_path.is_file() else {}
        previous_generation = previous_state.get("python_generation")
        previous_sources = previous_state.get("sources", {})
        previous_source_paths = {name: item["path"] for name, item in previous_sources.items()}
    if previous_generation != generation and (build_dir.exists() or build_dir.is_symlink()):
        _remove_dependency_tree(build_dir)
        previous_sources = {}
    build_dir.mkdir(parents=True, exist_ok=True)
    source_digest = _source_digest(example.root)
    sources = _source_dependencies(example, runtime.targets)
    source_paths = {name: item["path"] for name, item in sources.items()}
    # Objects compiled from another dependency directory can be stale. CMake tracks edits in place,
    # and a tree without recorded dependencies holds no dependency objects.
    sources_moved = previous_sources != {} and previous_source_paths != source_paths
    # Keep an invalid record on failure, rather than trusting legacy output
    # timestamps after an incomplete build. Capture inputs before compilation.
    # The record names the dependency directories of the objects. They stay unknown, so that the
    # next attempt also cleans, until a pending clean build succeeds. The generation stays in it,
    # so a retry after a failure reuses the incremental build.
    record = {"python_generation": generation}
    recorded_sources = None if sources_moved else sources
    if recorded_sources != {}:
        record["sources"] = recorded_sources
    state_path.write_text(json.dumps(record) + "\n", encoding="utf-8")
    environment = os.environ.copy()
    prefixes = (
        environment.get("CMAKE_PREFIX_PATH"),
        dependency_dir,
        sysconfig.get_paths()["purelib"],
    )
    environment["CMAKE_PREFIX_PATH"] = os.pathsep.join(str(path) for path in prefixes if path)
    if dependency_dir is not None:
        _prepend_environment_path(environment, "PYTHONPATH", [dependency_dir])
    cpp_consumer = _cpp_consumer(example, runtime.targets)
    configure_command = [
        cmake,
        "-S",
        str(example.root),
        "-B",
        str(build_dir),
        f"-DCMAKE_BUILD_TYPE={config}",
        "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON",
        f"-DISAACSIM_CMAKE_MINIMUM_VERSION={system_requirements.cmake_minimum_version}",
        f"-DISAACSIM_CMAKE_POLICY_MAXIMUM_VERSION={system_requirements.cmake_policy_maximum_version}",
    ]
    configure_command.append("-UISAACSIM_TARGET_SOURCE_DIR_*")
    configure_command.extend(
        f"-DISAACSIM_TARGET_SOURCE_DIR_{name}:PATH={item['path']}" for name, item in sources.items()
    )
    cache_path = build_dir / "CMakeCache.txt"
    cache = _read_cmake_cache(cache_path) if cache_path.is_file() else {}
    cache_directory = cache.get("CMAKE_CACHEFILE_DIR")
    reset_cache = sources_moved or bool(cache_directory and Path(cache_directory).resolve() != build_dir.resolve())
    if "c" in example.requirements.system:
        configure_command.append(f"-DISAACSIM_C_STANDARD={system_requirements.c_standard}")
    if "cpp" in example.requirements.system:
        configure_command.append(f"-DISAACSIM_CXX_STANDARD={system_requirements.cpp_standard}")
    if developer_build is not None and sys.platform == "linux":
        library_cache = _read_cmake_cache(developer_build.library_build_dir / "CMakeCache.txt")
        compilers = {
            name: library_cache[name]
            for requirement, name in (
                ("c", "CMAKE_C_COMPILER"),
                ("cpp", "CMAKE_CXX_COMPILER"),
            )
            if requirement in example.requirements.system
        }
        for name, compiler in compilers.items():
            configure_command.append(f"-D{name}={compiler}")
        reset_cache |= any(cache.get(name) and cache[name] != compiler for name, compiler in compilers.items())
    if "python" in example.requirements.system or "python_development" in example.requirements.system:
        configure_command.append(f"-DISAACSIM_PYTHON_VERSION={system_requirements.python_version}")
        configure_command.append(f"-DPython_EXECUTABLE={sys.executable}")
    for flag, value in (
        ("-G", generator),
        ("-A", generator_platform),
        ("-T", generator_toolset),
    ):
        if value:
            configure_command.extend([flag, value])
    if make_program:
        configure_command.append(f"-DCMAKE_MAKE_PROGRAM={make_program}")
    if reset_cache:
        cache_path.unlink(missing_ok=True)
        if (cmake_files := build_dir / "CMakeFiles").is_dir():
            shutil.rmtree(cmake_files)
    _report_build_stage(f"Configure {example.id}")
    _run_checked(
        _wrap_cpp_dependency_command(cpp_consumer, runtime.cpp_dependencies, configure_command, environment),
        example.root,
        environment,
    )
    _report_build_stage(f"Build {example.id}")
    # A bare `--parallel` overrides CMake's inherited worker limit.
    parallel_arguments = []
    if compile_jobs is not None:
        parallel_arguments = ["--parallel", str(compile_jobs)]
    elif "CMAKE_BUILD_PARALLEL_LEVEL" not in environment:
        parallel_arguments = ["--parallel"]
    _run_checked(
        _wrap_cpp_dependency_command(
            cpp_consumer,
            runtime.cpp_dependencies,
            [
                cmake,
                "--build",
                str(build_dir),
                "--config",
                config,
                "--target",
                *example.build.targets,
                *(["--clean-first"] if sources_moved else []),
                *parallel_arguments,
            ],
            environment,
        ),
        example.root,
        environment,
    )
    if _source_digest(example.root) == source_digest:
        state = _build_state(
            example,
            config,
            source_digest,
            developer_build and developer_build.artifact_digest,
            generation,
        )
        if sources:
            state["sources"] = sources
        state_path.write_text(json.dumps(state) + "\n", encoding="utf-8")
    return build_dir


def _build_examples(
    examples: tuple[_Example, ...],
    build_one: Callable[[_Example], Path],
    jobs: int,
    report: _JUnitReport | None = None,
    repository_root: Path | None = None,
) -> dict[str, Path]:
    """Build isolated examples after shared dependencies are ready.

    Initialize the native toolchain before starting builds. Concurrent builds retain
    separate logs when a build output context is active. Exceptions from a build
    propagate after active workers finish.
    """
    if any(example.build.adapter == "cmake" for example in examples):
        _initialize_windows_native_toolchain(repository_root)
    output = _BUILD_OUTPUT.get()

    def build(example: _Example) -> tuple[str, Path]:
        """Build and report one example with its own diagnostic context."""
        with contextlib.ExitStack() as resources:
            if jobs > 1 and output is not None:
                worker_output = resources.enter_context(
                    BuildOutput(
                        output.log_dir / example.id,
                        "verbose" if output.mode == "verbose" else "plain",
                        show_steps=output.show_steps,
                    )
                )
                token = _BUILD_OUTPUT.set(worker_output)
                resources.callback(_BUILD_OUTPUT.reset, token)
            if report is not None:
                resources.enter_context(report.case(example.id, "Build example"))
            return example.id, build_one(example)

    if jobs == 1:
        return dict(build(example) for example in examples)
    # Stop the shared progress renderer before workers create independent logs.
    if output is not None:
        output.finish()
    from graphlib import TopologicalSorter

    by_id = {example.id: example for example in examples}
    order = TopologicalSorter({example.id: example.requirements.depends for example in examples})
    order.prepare()
    results = {}
    with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as executor:
        while order.is_active():
            ready = order.get_ready()
            futures = [executor.submit(copy_context().run, build, by_id[name]) for name in ready]
            try:
                results.update(future.result() for future in futures)
            finally:
                for future in futures:
                    future.cancel()
            order.done(*ready)
    return results


def _enter_developer_environment(
    repository_root: Path, config: str, resources: contextlib.ExitStack
) -> tuple[Path, bool]:
    """Hold the shared developer-environment lock in ``resources``.

    Sources are hashed only in the final developer environment while this lock is held. Metadata and path checks
    still run before the restart that selects that environment.

    Args:
        repository_root: Source checkout containing the library build.
        config: Library build configuration.
        resources: Stack that holds the shared developer-environment lock.

    Returns:
        Library build directory and whether this process runs in its developer environment.
    """
    library_build_dir = _library_build_dir(repository_root, config)
    resources.enter_context(_developer_environment_lock(library_build_dir, exclusive=False))
    return library_build_dir, os.environ.get(DEVELOPER_ENVIRONMENT_VARIABLE) == str(library_build_dir.resolve())


def _check_installed(
    request: ExampleRequest, examples_dir: Path, build_root: Path, dependency_config: _DependencyConfig
) -> int:
    """Print which selected examples can run in the active environment."""
    active = request.active_python_dependencies
    examples, series = _load_collection(
        examples_dir,
        validate_package_union=not active,
        allow_partial_series=request.allow_partial_series,
        python_overrides=dependency_config.python_overrides,
        standalone=request.standalone,
    )
    selected = _supported_examples(
        _select_examples(examples, _expand_series_selectors(series, list(request.selectors))), examples
    )
    runnable = _find_runnable_examples(
        expand_targets(examples, selected) if active else _supported_examples(examples),
        build_root,
        request.config,
        selected_examples=selected,
        active_python_dependencies=active,
        dependency_config=dependency_config,
    )
    status = {
        "schema_version": 1,
        "ready": True,
        "message": "Installed environment ready.",
        "instructions": "",
        "details": "",
        "runnable_examples": runnable,
    }
    print(json.dumps(status, sort_keys=True))
    return 0


def _source_diagnostics(repository_root: Path, library_build_dir: Path) -> dict[str, Any]:
    """Collect source requirements and the tool paths configured for the library build."""
    cache_path = library_build_dir / "CMakeCache.txt"
    cache = _read_cmake_cache(cache_path) if cache_path.is_file() else {}
    return {
        "build_configured": cache_path.is_file(),
        "system_requirements": _read_toml(repository_root / SYSTEM_REQUIREMENTS),
        "platforms": [
            item if isinstance(item, dict) else {"platform": item}
            for item in _read_toml(repository_root / "pixi.toml")["workspace"]["platforms"]
        ],
        "tools": {
            tool: cache[key]
            for tool, key in (
                ("python", "Python_EXECUTABLE"),
                ("cmake", "CMAKE_COMMAND"),
                ("c", "CMAKE_C_COMPILER"),
                ("cpp", "CMAKE_CXX_COMPILER"),
            )
            if cache.get(key)
        },
    }


def _developer_dependency_config(
    repository_root: Path, config: _DependencyConfig, examples: tuple[_Example, ...]
) -> _DependencyConfig:
    """Reuse the developer environment, with the checkout's SDK extra indexes and the direct pins of its examples."""
    cli = repository_root / "source/cli"
    return replace(
        config,
        reuse_environment=True,
        extra_index_urls=tuple(runpy.run_path(str(cli / "sdk_config.py"))["load_sdk_config"](cli)["extra_index_urls"]),
        python_constraints=_collect_python_packages(examples, config.python_overrides),
    )


def _check_developer(
    request: ExampleRequest,
    repository_root: Path,
    build_root: Path,
    dependency_config: _DependencyConfig,
    resources: contextlib.ExitStack,
    *,
    worker_path: Path,
    request_path: Path,
) -> int:
    """Print developer SDK readiness and the examples that can run, restarting in the developer environment.

    Args:
        request: Check request.
        repository_root: Source checkout root.
        build_root: Validated example build directory.
        dependency_config: Python override settings that reuse the developer environment.
        resources: Stack that holds the environment and dependency locks.
        worker_path: Request worker to restart in the developer environment.
        request_path: Request file for the restarted worker.

    Returns:
        Process exit code.
    """
    library_build_dir, validate_sources = _enter_developer_environment(repository_root, request.config, resources)
    status, developer_build = _check_developer_build(repository_root, request.config, validate_sources=validate_sources)
    if request.diagnostics:
        status["diagnostics"] = _source_diagnostics(repository_root, library_build_dir)
    status["runnable_examples"] = []
    if developer_build is not None:
        if not _developer_environment_is_active(developer_build):
            environment = _create_developer_environment(developer_build)
            return _restart_in_environment(developer_build.python, environment, worker_path, request_path)
        examples, _ = _load_collection(
            repository_root / "source/examples", python_overrides=dependency_config.python_overrides
        )
        examples = _supported_examples(examples)
        dependency_config = _developer_dependency_config(repository_root, dependency_config, examples)
        resources.enter_context(_dependency_lock(build_root, PYTHON_DEPENDENCY_DIRECTORY, exclusive=False))
        if _collect_cpp_packages(examples):
            resources.enter_context(_dependency_lock(build_root, CPP_DEPENDENCY_DIRECTORY, exclusive=False))
        status["runnable_examples"] = _find_runnable_examples(
            examples, build_root, request.config, developer_build.artifact_digest, dependency_config=dependency_config
        )
    print(json.dumps(status, sort_keys=True))
    return 0
