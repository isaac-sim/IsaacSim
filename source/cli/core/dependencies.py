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


"""Prepare and verify the Python and C++ dependencies of examples."""

from __future__ import annotations

import contextlib
import csv
import hashlib
import importlib.metadata
import importlib.util
import json
import os
import shutil
import site
import stat
import subprocess
import sys
import sysconfig
import tempfile
import threading
import uuid
from contextvars import ContextVar
from dataclasses import replace
from pathlib import Path
from typing import Any

from packaging.requirements import Requirement
from packaging.tags import sys_tags
from packaging.utils import canonicalize_name, canonicalize_version
from packaging.version import InvalidVersion, Version

from .manifest import (
    _collect_cpp_packages,
    _collect_python_packages,
    _DependencyConfig,
    _Example,
    _python_override_state,
    _PythonPackageRequirement,
)
from .models import (
    CPP_DEPENDENCY_DIRECTORY,
    DEPENDENCY_STATE_FILE,
    PYTHON_DEPENDENCY_DIRECTORY,
    ExampleError,
    ExampleRequest,
    _CppDependencyEnvironment,
    _DependencyBuildRequiredError,
    _RuntimeContext,
)
from .output import _report_build_stage
from .pixi_bootstrap import PixiBootstrapError, ensure_pixi
from .process import (
    _is_redirected_directory,
    _path_lock,
    _prepend_environment_path,
    _render_command,
    _run_checked,
)
from .targets import expand_targets

_PACKAGE_VERSIONS: ContextVar[dict[tuple[str, ...], dict[str, str]] | None] = ContextVar(
    "example_package_versions", default=None
)


_PACKAGE_VERSIONS_LOCK = threading.Lock()
_GENERATION_FILE = "dependency-generation"


def _python_dependency_state(
    requirements: tuple[_PythonPackageRequirement, ...],
    dependency_config: _DependencyConfig = _DependencyConfig(),
) -> dict[str, Any]:
    """Return the marker for the shared dependency directory."""
    python_tag = next(sys_tags())
    return {
        "schema_version": 1,
        "requirements": [requirement.specifier for requirement in requirements],
        "python_implementation": sys.implementation.name,
        "python_version": f"{sys.version_info.major}.{sys.version_info.minor}",
        "python_abi": python_tag.abi,
        "platform": sysconfig.get_platform(),
        **(
            {
                "environment": _ambient_python_versions(),
                "constraints": [
                    _canonical_python_requirement(item).specifier for item in dependency_config.python_constraints
                ],
            }
            if dependency_config.reuse_environment
            else {}
        ),
        **(
            {
                "python_override_state": _python_override_state(
                    tuple(_canonical_python_requirement(item) for item in dependency_config.python_overrides)
                    if dependency_config.reuse_environment
                    else dependency_config.python_overrides
                ),
                "allow_incompatible_dependencies": dependency_config.allow_incompatible,
            }
            if dependency_config.python_overrides
            else {}
        ),
    }


def _python_dependency_path(build_root: Path) -> Path:
    """Return the shared dependency directory for all examples."""
    return build_root / PYTHON_DEPENDENCY_DIRECTORY


def _canonical_python_requirement(requirement: _PythonPackageRequirement) -> _PythonPackageRequirement:
    """Normalize version pins without changing direct wheel references."""
    return requirement if requirement.url else replace(requirement, version=canonicalize_version(requirement.version))


def _python_dependency_target(
    examples: tuple[_Example, ...], build_root: Path, dependency_config: _DependencyConfig
) -> tuple[tuple[_PythonPackageRequirement, ...], Path | None]:
    """Return the requirements and directory that serve the Python dependencies of examples.

    An installed workspace shares one directory for the union of all examples. In developer mode each requirement set
    owns a directory, and dependency-free examples own none.
    """
    requirements = _collect_python_packages(examples, dependency_config.python_overrides)
    if not dependency_config.reuse_environment:
        return requirements, _python_dependency_path(build_root)
    if not any(example.requirements.python_packages for example in examples):
        return (), None
    requirements = tuple(_canonical_python_requirement(item) for item in requirements)
    digest = hashlib.sha256("\n".join(item.specifier for item in requirements).encode()).hexdigest()
    return requirements, build_root / "python-dependency-sets" / digest


def _python_generation(dependency_dir: Path | None) -> str | None:
    """Return the identity of the last publication into a dependency directory."""
    try:
        return (dependency_dir / _GENERATION_FILE).read_text(encoding="utf-8")
    except (OSError, TypeError):
        return None


def _dependency_lock(build_root: Path, directory: str, *, exclusive: bool) -> contextlib.AbstractContextManager[None]:
    """Coordinate the publishers and command-lifetime consumers of one shared dependency directory."""
    return _path_lock(build_root / f".{directory}.lock", exclusive=exclusive)


def _path_present(path: Path) -> bool:
    """Return whether a path exists or is a dangling redirect."""
    return path.exists() or _is_redirected_directory(path)


def _dependency_state_matches(
    dependency_dir: Path,
    expected_state: dict[str, Any],
) -> bool:
    """Check whether a published dependency directory has the expected state."""
    if not dependency_dir.is_dir() or _is_redirected_directory(dependency_dir):
        return False
    try:
        state = json.loads((dependency_dir / DEPENDENCY_STATE_FILE).read_text(encoding="utf-8"))
        return state == expected_state
    except (OSError, TypeError, json.JSONDecodeError):
        return False


def _validate_external_distributions(
    dependency_dir: Path, overrides: tuple[_PythonPackageRequirement, ...] = ()
) -> None:
    """Keep Isaac and conflicting ambient distributions out of the overlay.

    Args:
        dependency_dir: External dependency directory to validate.
        overrides: Explicit replacements for external Python requirements.

    Raises:
        ExampleError: The overlay contains an Isaac Sim distribution or conflicts with the ambient environment.
    """
    override_names = {item.name for item in overrides}
    ambient = _ambient_python_versions()
    for name, version in _package_versions([str(dependency_dir)]).items():
        if name == "isaacsim" or name.startswith("isaacsim-"):
            raise ExampleError(f"External Python dependency closure contains Isaac Sim distribution: {name}")
        if name in ambient and name not in override_names and Version(version) != Version(ambient[name]):
            raise ExampleError(
                f"External Python dependency {name}=={version} does not match {name}=={ambient[name]} "
                "provided by the active Isaac Sim environment. Align the relevant isaacsim.toml requirement or its "
                "parent dependency with the Isaac Sim version."
            )


def _validate_installed_python_dependencies(
    requirements: tuple[_PythonPackageRequirement, ...],
    dependency_dir: Path | None,
    *,
    reuse_environment: bool = False,
) -> None:
    """Verify that installed packages satisfy their declared requirements.

    Args:
        requirements: Expected external package requirements.
        dependency_dir: Package directory, or None for the active environment.
        reuse_environment: Also accept packages supplied by the active environment.

    Raises:
        ExampleError: An installed package does not satisfy its requirement.
    """
    if not requirements:
        return
    installed = dict(_package_versions([str(dependency_dir)])) if dependency_dir is not None else {}
    if dependency_dir is None or reuse_environment:
        for name, version in _ambient_python_versions().items():
            installed.setdefault(name, version)
    for requirement in requirements:
        version = installed.get(requirement.name)
        try:
            matches = version is not None and (
                Version(version) == Version(requirement.version)
                if requirement.url
                else Requirement(requirement.specifier).specifier.contains(version)
            )
        except InvalidVersion:
            matches = False
        if not matches:
            found = "missing" if version is None else f"version {version}"
            raise ExampleError(
                f"Python dependency installation did not produce {requirement.specifier} "
                f"in {dependency_dir or 'the active environment'} "
                f"(found {found}); check the pip configuration"
            )


def _ambient_python_paths() -> list[str]:
    """Return the runner search path excluding user sites disabled for children.

    Returns:
        Search paths visible to example child processes.

    Raises:
        ExampleError: A PYTHONPATH entry is not absolute.
    """
    configured_user_sites = site.getusersitepackages()
    user_sites = [configured_user_sites] if isinstance(configured_user_sites, str) else configured_user_sites
    excluded = {os.path.normcase(os.path.abspath(path)) for path in user_sites}
    explicit_paths = [path for path in os.environ.get("PYTHONPATH", "").split(os.pathsep) if path]
    if any(not Path(path).is_absolute() for path in explicit_paths):
        raise ExampleError("PYTHONPATH entries must be absolute when examples use external Python packages")
    explicit = {os.path.normcase(os.path.abspath(path)) for path in explicit_paths}
    return [
        path
        for path in sys.path
        if path
        and (
            os.path.normcase(os.path.abspath(path)) not in excluded
            or os.path.normcase(os.path.abspath(path)) in explicit
        )
    ]


def _ambient_python_versions() -> dict[str, str]:
    """Return installed versions in Python import precedence order."""
    return _package_versions(_ambient_python_paths())


def _package_versions(paths: list[str]) -> dict[str, str]:
    """Read distribution headers once per search path during one runner command."""
    cache = _PACKAGE_VERSIONS.get()
    key = tuple(paths)
    # Copied worker contexts share this dictionary; serialize scans with invalidation.
    with _PACKAGE_VERSIONS_LOCK:
        if cache is not None and key in cache:
            return cache[key]
        versions: dict[str, str] = {}
        for distribution in importlib.metadata.distributions(path=paths):
            metadata = distribution.metadata
            name = canonicalize_name(metadata.get("Name", ""))
            if name:
                versions.setdefault(name, metadata.get("Version") or distribution.version)
        if cache is not None:
            cache[key] = versions
        return versions


def _invalidate_package_versions() -> None:
    """Discard command-local metadata after installing or publishing dependencies."""
    cache = _PACKAGE_VERSIONS.get()
    if cache is not None:
        with _PACKAGE_VERSIONS_LOCK:
            cache.clear()


def _remove_dependency_tree(dependency_dir: Path) -> None:
    """Remove a dependency tree without following a redirected root."""
    if dependency_dir.is_symlink():
        dependency_dir.unlink()
        return
    is_junction = getattr(dependency_dir, "is_junction", None)
    if is_junction is not None and is_junction():
        os.rmdir(dependency_dir)
        return
    if not dependency_dir.is_dir():
        dependency_dir.unlink()
        return

    def make_writable(function: Any, path: str, _: Any) -> None:
        target = Path(path)
        if not _is_redirected_directory(target):
            target.chmod(stat.S_IMODE(target.stat().st_mode) | stat.S_IWUSR)
        target.parent.chmod(stat.S_IMODE(target.parent.stat().st_mode) | stat.S_IWUSR)
        function(path)

    shutil.rmtree(dependency_dir, onerror=make_writable)


def _install_python_dependencies(
    requirements: tuple[_PythonPackageRequirement, ...],
    destination: Path | None,
    working_directory: Path,
    environment: dict[str, str],
    dependency_config: _DependencyConfig = _DependencyConfig(),
    *,
    no_deps: bool = False,
) -> None:
    """Resolve or install external requirements into an unpublished dependency directory.

    Args:
        requirements: External packages to install.
        destination: Isolated installation directory, or None to resolve without installing.
        working_directory: Child working directory.
        environment: Environment for pip.
        dependency_config: Python override and source settings.
        no_deps: Install only requested packages without resolving dependencies.

    Raises:
        ExampleError: The developer environment provides a version that does not satisfy a requirement.
    """
    # Resolve transitive dependencies against the environment they must coexist with,
    # rather than downloading incompatible latest versions and rejecting them afterward.
    # Explicit overrides may replace ambient versions.
    override_names = {item.name for item in dependency_config.python_overrides}
    reuse_environment = dependency_config.reuse_environment and not no_deps
    ambient = {
        name: version
        for name, version in _ambient_python_versions().items()
        if not name.startswith("isaacsim") and name not in override_names
    }
    if reuse_environment:
        missing = []
        for requirement in requirements:
            version = ambient.get(requirement.name)
            if version is None:
                missing.append(requirement)
            elif not Requirement(requirement.specifier).specifier.contains(version):
                raise ExampleError(
                    f"Example requires {requirement.specifier}, but the developer environment provides "
                    f"{requirement.name}=={version}. Align the example requirement with the runtime dependency."
                )
        if not missing and destination is not None:
            return
    with tempfile.TemporaryDirectory(prefix="example-constraints-", dir=working_directory) as directory:
        constraints = Path(directory) / "constraints.txt"
        pins = [item.specifier for item in dependency_config.python_constraints if item.name not in override_names]
        pins.extend(f"{name}=={version}" for name, version in ambient.items())
        constraints.write_text("".join(f"{specifier}\n" for specifier in sorted(pins)), encoding="utf-8")
        if reuse_environment:
            # Resolve without --target: pip otherwise ignores installed packages,
            # including runtime dependencies of a missing example-only package.
            report = Path(directory) / "resolution.json"
            _run_checked(
                [
                    sys.executable,
                    "-m",
                    "pip",
                    "install",
                    "--disable-pip-version-check",
                    "--no-input",
                    "--dry-run",
                    "--report",
                    str(report),
                    "--constraint",
                    str(constraints),
                    *(f"--extra-index-url={url}" for url in dependency_config.extra_index_urls),
                    *(requirement.specifier for requirement in requirements),
                ],
                working_directory,
                environment,
            )
            if destination is None:
                return
            artifacts = []
            selected = set()
            for item in json.loads(report.read_text(encoding="utf-8"))["install"]:
                download = item["download_info"]
                url = download["url"]
                digest = download.get("archive_info", {}).get("hashes", {}).get("sha256")
                if digest and "#" not in url:
                    url += f"#sha256={digest}"
                artifacts.append(f"{item['metadata']['name']} @ {url}")
                selected.add(canonicalize_name(item["metadata"]["name"]))
            # Explicit overrides must remain in the overlay even when their version
            # matches the runtime (for example a locally rebuilt wheel).
            artifacts.extend(
                requirement.specifier
                for requirement in requirements
                if requirement.name in override_names and requirement.name not in selected
            )
            if not artifacts:
                return
            install_requirements = artifacts
            no_deps = True
        else:
            install_requirements = [requirement.specifier for requirement in requirements]
        _run_checked(
            [
                sys.executable,
                "-m",
                "pip",
                "install",
                "--disable-pip-version-check",
                "--ignore-installed",
                "--no-compile",
                "--no-input",
                "--constraint",
                str(constraints),
                "--target",
                str(destination),
                *(f"--extra-index-url={url}" for url in dependency_config.extra_index_urls),
                *(["--no-deps"] if no_deps else []),
                *install_requirements,
            ],
            working_directory,
            environment,
        )


def _invalidate_native_builds(examples: tuple[_Example, ...], build_root: Path) -> None:
    """Discard CMake caches and binaries built against replaced Python dependencies."""
    for example in examples:
        build_dir = build_root / example.id
        if example.build.adapter == "cmake" and (build_dir.exists() or build_dir.is_symlink()):
            _remove_dependency_tree(build_dir)


def _dependency_environment() -> dict[str, str]:
    """Return the environment for Python dependency installation and validation."""
    environment = os.environ.copy()
    environment["PYTHONDONTWRITEBYTECODE"] = "1"
    environment["PYTHONNOUSERSITE"] = "1"
    return environment


def _pip_check(dependency_dir: Path, build_root: Path, allow_incompatible_dependencies: bool) -> int:
    """Run ``pip check`` with a dependency directory overlaid on the active environment."""
    environment = _dependency_environment()
    _prepend_environment_path(environment, "PYTHONPATH", [dependency_dir])
    options = {"allowed_returncodes": (0, 1)} if allow_incompatible_dependencies else {}
    return _run_checked([sys.executable, "-m", "pip", "check"], build_root, environment, **options)


def _prepare_python_dependencies(
    examples: tuple[_Example, ...],
    build_root: Path,
    dependency_config: _DependencyConfig = _DependencyConfig(),
    *,
    refresh: bool = False,
) -> Path | None:
    """Prepare and validate the shared external Python dependencies.

    Args:
        examples: Selected examples.
        build_root: Root for isolated builds and dependencies.
        dependency_config: External package overrides and compatibility policy.
        refresh: Whether to replace the dependency installation.

    Returns:
        Shared dependency directory, or None when no packages are declared.

    Raises:
        ExampleError: pip is unavailable, or installing or validating the dependencies fails.
    """
    overrides = dependency_config.python_overrides
    allow_incompatible = dependency_config.allow_incompatible
    requirements, dependency_dir = _python_dependency_target(examples, build_root, dependency_config)
    if not requirements:
        if dependency_dir is not None and _path_present(dependency_dir):
            _invalidate_native_builds(examples, build_root)
            _remove_dependency_tree(dependency_dir)
        return None

    if not refresh:
        try:
            dependency_dir = _require_python_dependencies(examples, build_root, dependency_config)
            for distribution in importlib.metadata.distributions(path=[str(dependency_dir)]):
                record = distribution.read_text("RECORD")
                if not record:
                    raise ExampleError("Dependency installation has no file inventory")
                for row in csv.reader(record.splitlines()):
                    if len(row) != 3:
                        raise ExampleError("Dependency installation has an invalid file inventory")
                    path = Path(row[0])
                    # pip --target retains script RECORD entries outside site-packages.
                    if ".." not in path.parts and not distribution.locate_file(path).is_file():
                        raise ExampleError(f"Dependency installation is missing {path}")
            _pip_check(dependency_dir, build_root, allow_incompatible)
        except (
            ExampleError,
            OSError,
            TypeError,
            ValueError,
            csv.Error,
            subprocess.SubprocessError,
        ):
            pass
        else:
            return dependency_dir

    if importlib.util.find_spec("pip") is None:
        raise ExampleError(f"Preparing shared Python dependencies requires pip for {sys.executable}")

    dependency_dir.parent.mkdir(parents=True, exist_ok=True)
    staging_dir = Path(tempfile.mkdtemp(prefix=f".{PYTHON_DEPENDENCY_DIRECTORY}-", dir=build_root))
    backup_dir = staging_dir.with_name(f"{staging_dir.name}-backup")
    install_environment = _dependency_environment()
    if not dependency_config.reuse_environment:
        install_environment.pop("PYTHONPATH", None)
    try:
        if allow_incompatible:
            baseline = _collect_python_packages(examples)
            if baseline:
                _install_python_dependencies(
                    baseline,
                    staging_dir,
                    build_root,
                    install_environment,
                    dependency_config,
                )
            resolved = {
                canonicalize_name(distribution.metadata["Name"]): _PythonPackageRequirement(
                    canonicalize_name(distribution.metadata["Name"]),
                    distribution.version,
                    json.loads(distribution.read_text("direct_url.json") or "{}").get("url"),
                )
                for distribution in importlib.metadata.distributions(path=[str(staging_dir)])
            }
            resolved.update((item.name, item) for item in overrides)
            # A target install does not uninstall old files. Recreate the unpublished
            # target from the resolved closure so replaced wheels leave no stale files.
            _remove_dependency_tree(staging_dir)
            staging_dir.mkdir()
            install_requirements = tuple(resolved[name] for name in sorted(resolved))
        else:
            install_requirements = requirements
        _install_python_dependencies(
            install_requirements,
            staging_dir,
            build_root,
            install_environment,
            dependency_config,
            no_deps=allow_incompatible,
        )
        importlib.invalidate_caches()
        _invalidate_package_versions()
        _validate_installed_python_dependencies(overrides, staging_dir)
        _validate_installed_python_dependencies(
            requirements,
            staging_dir,
            reuse_environment=dependency_config.reuse_environment,
        )
        _validate_external_distributions(staging_dir, overrides)
        if _pip_check(staging_dir, build_root, allow_incompatible) == 1:
            _report_build_stage("Continuing with explicitly allowed Python dependency conflicts")
        state = _python_dependency_state(requirements, dependency_config)
        (staging_dir / DEPENDENCY_STATE_FILE).write_text(
            json.dumps(state, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
        (staging_dir / _GENERATION_FILE).write_text(uuid.uuid4().hex, encoding="utf-8")
        try:
            if _path_present(dependency_dir):
                dependency_dir.rename(backup_dir)
            staging_dir.rename(dependency_dir)
        except BaseException:
            if _path_present(backup_dir):
                if _path_present(dependency_dir):
                    _remove_dependency_tree(dependency_dir)
                backup_dir.rename(dependency_dir)
            raise
        if _path_present(backup_dir):
            _remove_dependency_tree(backup_dir)
        _invalidate_package_versions()
        return dependency_dir
    except (OSError, subprocess.SubprocessError) as error:
        raise ExampleError(f"Cannot prepare shared Python dependencies: {error}") from error
    finally:
        if staging_dir.exists():
            _remove_dependency_tree(staging_dir)


def _require_python_dependencies(
    examples: tuple[_Example, ...],
    build_root: Path,
    dependency_config: _DependencyConfig = _DependencyConfig(),
) -> Path | None:
    """Return an existing valid dependency target without installing packages.

    Args:
        examples: Selected examples.
        build_root: Root for isolated builds and dependencies.
        dependency_config: External package overrides and compatibility policy.

    Returns:
        Valid dependency directory, or None when no packages are declared.

    Raises:
        _DependencyBuildRequiredError: The dependencies are unbuilt, changed, or invalid.
    """
    overrides = dependency_config.python_overrides
    requirements, dependency_dir = _python_dependency_target(examples, build_root, dependency_config)
    if not requirements:
        if dependency_dir is not None and _path_present(dependency_dir):
            raise _DependencyBuildRequiredError("Shared Python dependencies changed; run the build command first.")
        return None
    if not _dependency_state_matches(dependency_dir, _python_dependency_state(requirements, dependency_config)):
        raise _DependencyBuildRequiredError("Shared Python dependencies are not built.")
    try:
        _validate_installed_python_dependencies(overrides, dependency_dir)
        _validate_installed_python_dependencies(
            requirements,
            dependency_dir,
            reuse_environment=dependency_config.reuse_environment,
        )
        _validate_external_distributions(dependency_dir, overrides)
    except ExampleError as error:
        raise _DependencyBuildRequiredError("Shared Python dependencies are invalid.") from error
    return dependency_dir


def _cpp_dependency_platform() -> str:
    """Return the Pixi platform supported by the current examples runner.

    Returns:
        Pixi platform name for the current host.

    Raises:
        ExampleError: The host platform is unsupported.
    """
    platform_name = sysconfig.get_platform().lower().replace("_", "-")
    platforms = {
        "linux-aarch64": "linux-aarch64",
        "linux-x86-64": "linux-64",
        "win-amd64": "win-64",
    }
    try:
        return platforms[platform_name]
    except KeyError as error:
        raise ExampleError(f"External C++ packages are unsupported on platform {platform_name}") from error


def _find_pixi(build_root: Path) -> Path:
    """Return an explicit Pixi executable or bootstrap the pinned release.

    Args:
        build_root: Root for isolated builds and bootstrap cache.

    Returns:
        Resolved path to the Pixi executable.

    Raises:
        ExampleError: PIXI_EXE is invalid or the pinned bootstrap fails.
    """
    configured = os.environ.get("PIXI_EXE")
    if configured:
        executable = Path(configured).resolve()
        if not executable.is_file():
            raise ExampleError(f"PIXI_EXE is not a file: {executable}")
        return executable
    try:
        return ensure_pixi(repository_root=build_root)
    except PixiBootstrapError as error:
        raise ExampleError(str(error)) from error


def _scrub_pixi_update_environment(environment: dict[str, str]) -> None:
    """Remove inherited options that can override the runner's update policy."""
    update_names = {"PIXI_FROZEN", "PIXI_LOCKED", "PIXI_NO_INSTALL"}
    for name in tuple(environment):
        if name.upper() in update_names:
            environment.pop(name)


def _cpp_dependency_manifest(requirements: tuple[tuple[str, str], ...]) -> str:
    """Render the build-local Pixi manifest for the shared C++ requirements."""
    dependencies = "".join(f"{json.dumps(name)} = {json.dumps(f'=={version}')}\n" for name, version in requirements)
    return (
        "[workspace]\n"
        'channels = ["conda-forge"]\n'
        f"platforms = [{json.dumps(_cpp_dependency_platform())}]\n\n"
        "[dependencies]\n"
        f"{dependencies}"
    )


def _cpp_dependency_state(requirements: tuple[tuple[str, str], ...]) -> dict[str, Any]:
    """Return the marker for a successfully installed Pixi workspace."""
    return {
        "schema_version": 1,
        "manifest": _cpp_dependency_manifest(requirements),
    }


def _prepare_cpp_dependencies(examples: tuple[_Example, ...], build_root: Path) -> _CppDependencyEnvironment | None:
    """Resolve and install the shared external C++ dependencies with Pixi.

    Args:
        examples: Selected examples.
        build_root: Root for isolated builds and dependencies.

    Returns:
        Prepared dependency environment, or None when no packages are declared.

    Raises:
        ExampleError: The workspace is redirected or Pixi does not create the dependency environment.
    """
    requirements = _collect_cpp_packages(examples)
    if not requirements:
        return None
    pixi = _find_pixi(build_root)
    workspace = build_root / CPP_DEPENDENCY_DIRECTORY
    if _is_redirected_directory(workspace):
        raise ExampleError(f"Shared C++ dependency workspace is redirected: {workspace}")
    workspace.mkdir(parents=True, exist_ok=True)
    manifest = workspace / "pixi.toml"
    state_file = workspace / DEPENDENCY_STATE_FILE
    state_file.unlink(missing_ok=True)
    state = _cpp_dependency_state(requirements)
    manifest.write_text(state["manifest"], encoding="utf-8")
    environment = os.environ.copy()
    _scrub_pixi_update_environment(environment)
    _run_checked(
        [
            str(pixi),
            "install",
            "--manifest-path",
            str(manifest),
            "--no-config",
            "--tls-root-certs",
            "webpki",
        ],
        workspace,
        environment,
    )
    prefix = workspace / ".pixi" / "envs" / "default"
    if not (workspace / "pixi.lock").is_file() or not prefix.is_dir():
        raise ExampleError(f"Pixi did not create the shared C++ dependency environment: {workspace}")
    state_file.write_text(json.dumps(state, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return _CppDependencyEnvironment(pixi=pixi, manifest=manifest)


def _require_cpp_dependencies(examples: tuple[_Example, ...], build_root: Path) -> _CppDependencyEnvironment | None:
    """Return the existing C++ dependency workspace without installing packages.

    Args:
        examples: Selected examples.
        build_root: Root for isolated builds and dependencies.

    Returns:
        Existing dependency environment, or None when no packages are declared.

    Raises:
        _DependencyBuildRequiredError: The dependencies are not built.
    """
    requirements = _collect_cpp_packages(examples)
    if not requirements:
        return None
    workspace = build_root / CPP_DEPENDENCY_DIRECTORY
    manifest = workspace / "pixi.toml"
    prefix = workspace / ".pixi" / "envs" / "default"
    state = _cpp_dependency_state(requirements)
    try:
        state_matches = (
            _dependency_state_matches(workspace, state)
            and manifest.read_text(encoding="utf-8") == state["manifest"]
            and (workspace / "pixi.lock").is_file()
            and prefix.is_dir()
        )
    except OSError:
        state_matches = False
    if not state_matches:
        raise _DependencyBuildRequiredError("Shared C++ dependencies are not built.")
    return _CppDependencyEnvironment(pixi=_find_pixi(build_root), manifest=manifest)


def _wrap_cpp_dependency_command(
    example: _Example,
    dependencies: _CppDependencyEnvironment | None,
    command: list[str],
    environment: dict[str, str],
) -> list[str]:
    """Wrap a C++ dependency consumer for the existing Pixi environment, scrubbing its Pixi update options.

    Args:
        example: Example consuming the dependencies.
        dependencies: Prepared C++ dependency environment, or None.
        command: Original executable and arguments.
        environment: Runtime environment, updated to remove conflicting Pixi options.

    Returns:
        Original command or a Pixi-wrapped command when dependencies are required.

    Raises:
        ExampleError: The example needs dependencies but none were prepared.
    """
    if not example.requirements.cpp_packages:
        return command
    if dependencies is None:
        raise ExampleError(f"Example {example.id} requires an unavailable C++ dependency environment")
    _scrub_pixi_update_environment(environment)
    return [
        str(dependencies.pixi),
        "run",
        "--manifest-path",
        str(dependencies.manifest),
        "--no-config",
        "--no-install",
        "--locked",
        "--",
        *command,
    ]


def _prepare_dependencies(
    request: ExampleRequest,
    examples: tuple[_Example, ...],
    build_root: Path,
    dependency_config: _DependencyConfig,
    resources: contextlib.ExitStack,
    selected_examples: tuple[_Example, ...],
) -> _RuntimeContext:
    """Prepare or verify the shared Python and C++ dependencies of examples, holding their locks in ``resources``.

    ``build`` and ``test`` without ``no_build`` prepare the dependencies under exclusive locks; ``run`` and
    ``test`` with ``no_build`` only verify them.

    Args:
        request: Build, run, or test request.
        examples: Examples whose dependencies the request needs.
        build_root: Shared example build directory.
        dependency_config: Python override settings.
        resources: Stack that holds the dependency locks until the request ends.
        selected_examples: Supported examples selected by the request.

    Returns:
        Python dependency directory of each example and the C++ dependency environment.

    Raises:
        ExampleError: Refreshing Python dependencies is requested for a request that does not prepare them.
        _DependencyBuildRequiredError: Required Python dependencies are missing or invalid for verification, except
            for individual developer dependency sets during ``test --no-build``.
    """
    builds_dependencies = request.operation == "build" or (request.operation == "test" and not request.no_build)
    active = request.active_python_dependencies
    if request.refresh_python_dependencies and (not builds_dependencies or active):
        raise ExampleError("--refresh-python-dependencies requires a build with CLI-owned Python dependencies")
    if not active:
        resources.enter_context(
            _dependency_lock(build_root, PYTHON_DEPENDENCY_DIRECTORY, exclusive=builds_dependencies)
        )
    if _collect_cpp_packages(examples):
        resources.enter_context(_dependency_lock(build_root, CPP_DEPENDENCY_DIRECTORY, exclusive=builds_dependencies))
    _report_build_stage("Prepare Python dependencies" if builds_dependencies else "Check Python dependencies")

    def python_directory(group: tuple[_Example, ...]) -> Path | None:
        if builds_dependencies:
            return _prepare_python_dependencies(
                group, build_root, dependency_config, refresh=request.refresh_python_dependencies
            )
        return _require_python_dependencies(group, build_root, dependency_config)

    python_dependencies = {}
    if dependency_config.reuse_environment:
        # Each distinct requirement set owns one directory, whichever selected examples use it.
        directories = {}
        for example in selected_examples:
            # A consumer imports its targets' sources, so it also needs their packages.
            closure = expand_targets(selected_examples, (example,))
            requirements, _ = _python_dependency_target(closure, build_root, dependency_config)
            if requirements not in directories:
                try:
                    directories[requirements] = python_directory(closure)
                except _DependencyBuildRequiredError:
                    if request.operation != "test" or not request.no_build:
                        raise
                    directories[requirements] = None
            python_dependencies[example.id] = directories[requirements]
    elif active:
        _validate_installed_python_dependencies(
            _collect_python_packages(examples, dependency_config.python_overrides), None
        )
    else:
        python_dependencies = dict.fromkeys((example.id for example in examples), python_directory(examples))
    _report_build_stage("Prepare C++ dependencies" if builds_dependencies else "Check C++ dependencies")
    cpp_loader = _prepare_cpp_dependencies if builds_dependencies else _require_cpp_dependencies
    return _RuntimeContext(python_dependencies, cpp_loader(examples, build_root))


def _dependency_build_command(
    request: ExampleRequest, environment_mode: str, selected_examples: tuple[_Example, ...]
) -> list[str]:
    """Create the CLI command that prepares the missing dependencies of a request.

    Args:
        request: Run or test request whose dependencies are missing.
        environment_mode: ``dev`` or ``installed``.
        selected_examples: Examples that the request selected.

    Returns:
        ``isaacsim-cli build`` command for the same workspace or checkout and configuration.
    """
    root = Path(request.source_root if request.workspace is None else request.workspace).expanduser().resolve()
    if request.operation == "run":
        selectors = [example.id for example in selected_examples]
    elif request.operation == "test":
        selectors = list(dict.fromkeys(selector.partition(":")[0] for selector in request.selectors))
    else:
        selectors = []
    overrides = [
        argument for requirement in request.python_overrides for argument in ("--python-override", requirement)
    ]
    if request.allow_incompatible_dependencies:
        overrides.append("--allow-incompatible-dependencies")
    if request.workspace is not None:
        prefixes = [argument for path in request.sdk_prefixes for argument in ("--sdk-prefix", path)]
        return ["isaacsim-cli", "build", "--workspace", str(root), *prefixes, *overrides, *selectors]
    launcher = root / ("isaacsim-cli.bat" if os.name == "nt" else "isaacsim-cli.sh")
    command = [str(launcher) if environment_mode == "dev" else "isaacsim-cli", "build", "--source-root", str(root)]
    command += ["--config", request.config, "--build-root", str(Path(request.build_root or root / "_build/examples"))]
    if environment_mode == "installed":
        command.append("--installed")
        if request.active_python_dependencies:
            command.append("--active-python-dependencies")
    for option in ("cmake", "generator", "generator_platform", "generator_toolset", "make_program"):
        if value := getattr(request, option):
            command += ["--" + option.replace("_", "-"), value]
    return [*command, *overrides, *selectors]


def _render_dependency_build_command(command: list[str]) -> str:
    """Quote a recovery command for POSIX shells or Windows PowerShell."""
    if os.name == "nt":
        return "& " + " ".join("'" + argument.replace("'", "''") + "'" for argument in command)
    return _render_command(command)
