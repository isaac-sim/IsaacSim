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


"""Read example manifests and load validated example collections."""

from __future__ import annotations

import hashlib
import os
import re
import stat
import sys
import sysconfig
from dataclasses import dataclass
from pathlib import Path, PurePosixPath
from typing import Any
from urllib.parse import unquote, urlsplit
from urllib.request import url2pathname

if sys.version_info >= (3, 11):
    import tomllib
else:  # The developer bootstrap may initially run under Python 3.10.
    tomllib = None

from packaging.requirements import InvalidRequirement, Requirement
from packaging.utils import InvalidWheelFilename, canonicalize_name, parse_wheel_filename
from packaging.version import InvalidVersion, Version

from .contract import (
    EXAMPLE_ID_PATTERN,
    GENERATED_DIRECTORY_NAMES,
    GENERATED_FILE_NAMES,
    GENERATED_FILE_SUFFIXES,
    NAME_PATTERN,
)
from .models import ExampleError, ModuleRequirement, SeriesStep
from .targets import expand_targets

DEFAULT_TEST_TIMEOUT_SECONDS = 60
CPP_PACKAGE_PATTERN = re.compile(r"([a-z0-9][a-z0-9._-]*)==([A-Za-z0-9][A-Za-z0-9._+-]*)")
NPM_PACKAGE_PATTERN = re.compile(r"((?:@[a-z0-9][a-z0-9._-]*/)?[a-z0-9][a-z0-9._-]*)==([A-Za-z0-9][A-Za-z0-9._+-]*)")
TARGET_PATTERN = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_.+-]*")
ENVIRONMENT_NAME_PATTERN = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")
EXAMPLE_GROUP_NAMES = {"benchmarks": "benchmark", "demos": "demo", "libraries": "library", "series": "series"}
# Applications live beside the examples, one per directory.
APPLICATIONS_DIRECTORY = Path("applications") / "apps"
# Benchmarks live beside the examples, never under them.
BENCHMARKS_DIRECTORY = Path("benchmarks")
SOURCE_IGNORED_DIRECTORIES = frozenset({"__pycache__"})
# Output a developer's own test or npm run leaves in an application; it never makes another example unloadable.
APPLICATION_IGNORED_DIRECTORIES = SOURCE_IGNORED_DIRECTORIES | {"node_modules", ".pytest_cache", "dist"}
ALLOWED_LEVELS = frozenset({"beginner", "intermediate", "expert"})
ALLOWED_SERIES_KINDS = frozenset({"collection", "sequence"})
ALLOWED_MODULE_SURFACES = frozenset({"native_sdk", "npm", "python"})
SYSTEM_REQUIREMENT_NAMES = frozenset({"c", "cmake", "cpp", "gpu", "python", "python_development", "node"})
SYSTEM_REQUIREMENTS_FIELDS = frozenset(
    {"c_standard", "cmake_minimum_version", "cmake_policy_maximum_version", "cpp_standard", "python_version"}
)
VERSION_PATTERN = re.compile(r"(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)(\.(0|[1-9][0-9]*))?")


@dataclass(frozen=True)
class _BuildConfiguration:
    """Structured build configuration for an example."""

    adapter: str
    targets: tuple[str, ...] = ()
    path: Path | None = None


@dataclass(frozen=True)
class _RunConfiguration:
    """Structured run configuration for an example."""

    adapter: str
    target: str | None = None
    path: Path | None = None
    arguments: tuple[str, ...] = ()
    command: str | None = None
    documentation_arguments: tuple[str, ...] = ()


@dataclass(frozen=True)
class _TestConfiguration:
    """Named automated-test configuration for an example."""

    name: str
    path: Path | None
    arguments: tuple[str, ...] | None
    timeout_seconds: int
    expected_exit_code: int
    stdout_contains: tuple[str, ...]
    stderr_contains: tuple[str, ...]
    environment: dict[str, str]


@dataclass(frozen=True)
class _PythonPackageRequirement:
    """One exact external Python distribution requirement."""

    name: str
    version: str
    url: str | None = None
    sha256: str | None = None

    @property
    def specifier(self) -> str:
        """Return the canonical PEP 508 requirement string."""
        return f"{self.name} @ {self.url}" if self.url else f"{self.name}=={self.version}"


def _parse_python_packages(
    values: list[str], *, context: str = "Python overrides", allow_wheels: bool = True
) -> tuple[_PythonPackageRequirement, ...]:
    """Parse exact external package versions, optionally accepting named wheel references.

    Args:
        values: External Python requirement strings.
        context: User-facing location of the requirements.
        allow_wheels: Whether named wheel URLs are accepted.

    Returns:
        Validated external Python requirements.

    Raises:
        ExampleError: A requirement is malformed, duplicated, unpinned, names an Isaac Sim package, or has invalid extras.
    """
    overrides: dict[str, _PythonPackageRequirement] = {}
    for value in values:
        try:
            requirement = Requirement(value)
            name = canonicalize_name(requirement.name)
            if name == "isaacsim" or name.startswith("isaacsim-"):
                raise ExampleError(f"{context} must declare Isaac Sim distributions through requirements.modules")
            if name in overrides:
                raise ExampleError(f"{context} contains duplicate distribution: {name}")
            if requirement.marker or requirement.extras:
                raise ExampleError(f"{context} must not request extras or environment markers")
            digest = None
            url = requirement.url
            if url:
                if not allow_wheels:
                    raise ExampleError(f"{context} must not use a direct URL or path")
                parsed = urlsplit(url)
                if parsed.scheme not in {"https", "file"} or parsed.username or parsed.password:
                    raise ExampleError(f"{context} requires an HTTPS or absolute file wheel URL without credentials")
                wheel_name, wheel_version, _, _ = parse_wheel_filename(unquote(parsed.path.rsplit("/", 1)[-1]))
                if wheel_name != name:
                    raise ExampleError(f"{context} name {name} does not match wheel distribution {wheel_name}")
                version = str(wheel_version)
                if parsed.scheme == "file":
                    path = Path(url2pathname(parsed.path))
                    if parsed.netloc not in {"", "localhost"} or not path.is_absolute():
                        raise ExampleError(f"{context} local wheels require an absolute file URL")
                    path = path.resolve(strict=True)
                    hasher = hashlib.sha256()
                    with path.open("rb") as stream:
                        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                            hasher.update(chunk)
                    digest = hasher.hexdigest()
                    url = path.as_uri() + (f"#{parsed.fragment}" if parsed.fragment else "")
            else:
                specifiers = list(requirement.specifier)
                if len(specifiers) != 1 or specifiers[0].operator != "==" or "*" in specifiers[0].version:
                    raise ExampleError(f"{context} requires one exact == version or a named wheel URL")
                version = str(Version(specifiers[0].version))
            overrides[name] = _PythonPackageRequirement(name, version, url, digest)
        except (InvalidRequirement, InvalidVersion, InvalidWheelFilename, OSError) as error:
            raise ExampleError(f"Invalid {context} requirement {value}: {error}") from error
    return tuple(overrides[name] for name in sorted(overrides))


@dataclass(frozen=True)
class _DependencyConfig:
    """Python dependency configuration for collection loading and installation."""

    python_overrides: tuple[_PythonPackageRequirement, ...] = ()
    allow_incompatible: bool = False
    reuse_environment: bool = False
    extra_index_urls: tuple[str, ...] = ()
    python_constraints: tuple[_PythonPackageRequirement, ...] = ()


def _python_override_state(overrides: tuple[_PythonPackageRequirement, ...]) -> dict[str, dict[str, str]]:
    """Describe requested artifacts, including rebuilt local wheels with unchanged versions."""
    return {
        item.name: {
            "requirement": item.specifier,
            "version": item.version,
            **({"sha256": item.sha256} if item.sha256 else {}),
        }
        for item in overrides
    }


@dataclass(frozen=True)
class _Requirements:
    """Validated module, external package, and system requirements."""

    modules: tuple[ModuleRequirement, ...]
    python_packages: tuple[_PythonPackageRequirement, ...]
    cpp_packages: tuple[tuple[str, str], ...]
    system: tuple[str, ...]
    npm_packages: tuple[tuple[str, str], ...] = ()
    platforms: tuple[str, ...] = ()
    depends: tuple[str, ...] = ()


@dataclass(frozen=True)
class _SystemRequirements:
    """Release-wide system toolchain requirements."""

    cmake_minimum_version: str
    cmake_policy_maximum_version: str
    c_standard: int
    cpp_standard: int
    python_version: str


@dataclass(frozen=True)
class _Example:
    """Validated example definition."""

    id: str
    title: str
    summary: str
    owners: tuple[str, ...]
    categories: tuple[str, ...]
    topics: tuple[str, ...]
    root: Path
    build: _BuildConfiguration
    run: _RunConfiguration
    requirements: _Requirements
    tests: tuple[_TestConfiguration, ...]
    #: Related published example IDs in display order.
    references: tuple[str, ...] = ()


@dataclass(frozen=True)
class _Series:
    """Validated example series."""

    id: str
    title: str
    summary: str
    kind: str
    root: Path
    steps: tuple[SeriesStep, ...]


def _validate_keys(
    table: dict[str, Any],
    required: set[str],
    optional: set[str],
    context: str,
) -> None:
    """Validate the exact set of keys accepted by a TOML table.

    Args:
        table: Parsed TOML table.
        required: Required field names.
        optional: Optional field names.
        context: User-facing location of the table.

    Raises:
        ExampleError: Required fields are missing or the table has unknown fields.
    """
    missing = required - table.keys()
    unknown = table.keys() - required - optional
    if missing:
        raise ExampleError(f"{context} is missing fields: {', '.join(sorted(missing))}")
    if unknown:
        raise ExampleError(f"{context} has unknown fields: {', '.join(sorted(unknown))}")


def _read_toml(path: Path) -> dict[str, Any]:
    """Read a TOML document and report parse failures with its path.

    Args:
        path: TOML file to read.

    Returns:
        Parsed top-level table.

    Raises:
        ExampleError: TOML support is unavailable, the file cannot be read or parsed, or its top level is not a table.
    """
    if tomllib is None:
        raise ExampleError(f"Reading {path} requires Python 3.11 or newer")
    try:
        if not stat.S_ISREG(path.stat().st_mode):
            raise ExampleError(f"Expected a regular file for the manifest: {path}")
        return tomllib.loads(path.read_text(encoding="utf-8"))
    except (OSError, RecursionError, ValueError) as error:
        raise ExampleError(f"Cannot read {path}: {error}") from error


def _read_string(table: dict[str, Any], field: str, context: str) -> str:
    """Read a required non-empty string.

    Args:
        table: Parsed TOML table.
        field: Field name to read.
        context: User-facing location of the table.

    Returns:
        Validated string value.

    Raises:
        ExampleError: The field is not a non-empty string.
    """
    value = table.get(field)
    if not isinstance(value, str) or not value.strip():
        raise ExampleError(f"{context}.{field} must be a non-empty string")
    return value


def _read_published(table: dict[str, Any], context: str) -> bool:
    """Read the optional ``published`` flag, which defaults to true.

    Args:
        table: Parsed TOML table.
        context: User-facing location of the table.

    Returns:
        Whether the manifest is published.

    Raises:
        ExampleError: The flag is not a boolean.
    """
    published = table.get("published", True)
    if type(published) is not bool:
        raise ExampleError(f"{context}.published must be a boolean")
    return published


def _read_string_list(
    table: dict[str, Any],
    field: str,
    context: str,
    *,
    required: bool = True,
    allow_empty: bool = False,
) -> tuple[str, ...]:
    """Read a list of unique strings.

    Args:
        table: Parsed TOML table.
        field: Field name to read.
        context: User-facing location of the table.
        required: Whether the field must be present.
        allow_empty: Whether an empty list is valid.

    Returns:
        Validated string values.

    Raises:
        ExampleError: The field is not a list of non-empty strings, contains duplicates, or is unexpectedly empty.
    """
    value = table.get(field)
    if value is None and not required:
        return ()
    if not isinstance(value, list) or any(not isinstance(item, str) or not item for item in value):
        raise ExampleError(f"{context}.{field} must be a list of non-empty strings")
    if not allow_empty and not value:
        raise ExampleError(f"{context}.{field} must not be empty")
    if len(value) != len(set(value)):
        raise ExampleError(f"{context}.{field} must not contain duplicates")
    return tuple(value)


def _read_argument_list(
    table: dict[str, Any],
    field: str,
    context: str,
    *,
    required: bool = True,
) -> tuple[str, ...]:
    """Read an ordered command-line argument list.

    Args:
        table: Parsed TOML table.
        field: Field name to read.
        context: User-facing location of the table.
        required: Whether the field must be present.

    Returns:
        Argument values exactly as authored.

    Raises:
        ExampleError: The field is not a list of strings.
    """
    value = table.get(field)
    if value is None and not required:
        return ()
    if not isinstance(value, list) or any(not isinstance(item, str) for item in value):
        raise ExampleError(f"{context}.{field} must be a list of strings")
    return tuple(value)


def _load_system_requirements(path: Path) -> _SystemRequirements:
    """Load the release-wide system toolchain requirements.

    Args:
        path: System requirements TOML file.

    Returns:
        Validated system requirements.

    Raises:
        ExampleError: A version is invalid, the CMake policy maximum precedes the minimum, or a number is not positive.
    """
    table = _read_toml(path)
    context = str(path)
    _validate_keys(table, set(SYSTEM_REQUIREMENTS_FIELDS), set(), context)
    for field in ("cmake_minimum_version", "cmake_policy_maximum_version", "python_version"):
        value = _read_string(table, field, context)
        if VERSION_PATTERN.fullmatch(value) is None:
            raise ExampleError(f"{context}.{field} must be a two- or three-component version")
    if table["python_version"].count(".") != 1:
        raise ExampleError(f"{context}.python_version must identify a Python major and minor version")
    if Version(table["cmake_policy_maximum_version"]) < Version(table["cmake_minimum_version"]):
        raise ExampleError(f"{context}.cmake_policy_maximum_version must not precede cmake_minimum_version")
    for field in ("c_standard", "cpp_standard"):
        value = table[field]
        if type(value) is not int or value <= 0:
            raise ExampleError(f"{context}.{field} must be a positive integer")
    return _SystemRequirements(**table)


def _validate_python_version(requirements: _SystemRequirements) -> None:
    """Require the runner's Python to match the release-wide version.

    Args:
        requirements: Release-wide system requirements.

    Raises:
        ExampleError: The runner's Python version differs from the required version.
    """
    actual_version = f"{sys.version_info.major}.{sys.version_info.minor}"
    if actual_version != requirements.python_version:
        raise ExampleError(
            f"The examples require Python {requirements.python_version}, "
            f"but {sys.executable} is Python {actual_version}"
        )


def _resolve_example_file(example_root: Path, value: str, context: str) -> Path:
    """Resolve a manifest file path within an example root.

    Args:
        example_root: Example source directory.
        value: Manifest-relative file path.
        context: User-facing location of the field.

    Returns:
        Resolved path beneath the example root.

    Raises:
        ExampleError: The value is not a resolvable relative path within the example root.
    """
    relative_path = PurePosixPath(value)
    if (
        relative_path.is_absolute()
        or not relative_path.parts
        or any(part in {".", ".."} for part in relative_path.parts)
    ):
        raise ExampleError(f"{context} must be a relative path within the example")
    try:
        path = (example_root / Path(*relative_path.parts)).resolve()
        root = example_root.resolve()
    except (OSError, RuntimeError) as error:
        raise ExampleError(f"{context} cannot resolve {value!r}: {error}") from error
    if not path.is_relative_to(root):
        raise ExampleError(f"{context} escapes the example root")
    return path


def _load_build_configuration(table: Any, example_root: Path, context: str) -> _BuildConfiguration:
    """Load and validate a build adapter.

    Args:
        table: Build configuration table.
        example_root: Example source directory.
        context: User-facing location of the table.

    Returns:
        Validated build configuration.

    Raises:
        ExampleError: The table, adapter, or CMake target is invalid, or a required build file is missing.
    """
    if not isinstance(table, dict):
        raise ExampleError(f"{context} must be a table")
    adapter = _read_string(table, "adapter", context)
    if adapter == "none":
        _validate_keys(table, {"adapter"}, set(), context)
        return _BuildConfiguration(adapter=adapter)
    if adapter == "npm":
        _validate_keys(table, {"adapter", "path"}, set(), context)
        package = _resolve_example_file(example_root, _read_string(table, "path", context), context)
        if not (package / "build.mjs").is_file():
            raise ExampleError(f"{context} requires {package / 'build.mjs'}")
        return _BuildConfiguration(adapter=adapter, path=package)
    if adapter != "cmake":
        raise ExampleError(f"{context}.adapter is unsupported: {adapter}")

    _validate_keys(table, {"adapter", "targets"}, set(), context)
    targets = _read_string_list(table, "targets", context)
    if any(TARGET_PATTERN.fullmatch(target) is None for target in targets):
        raise ExampleError(f"{context}.targets contains an invalid CMake target")
    if not (example_root / "CMakeLists.txt").is_file():
        raise ExampleError(f"{context} requires {example_root / 'CMakeLists.txt'}")
    return _BuildConfiguration(adapter=adapter, targets=targets)


def _load_run_configuration(table: Any, example_root: Path, context: str) -> _RunConfiguration:
    """Load and validate a run adapter.

    Args:
        table: Run configuration table.
        example_root: Example source directory.
        context: User-facing location of the table.

    Returns:
        Validated run configuration.

    Raises:
        ExampleError: The table, adapter, command, target, or script path is invalid.
    """
    if not isinstance(table, dict):
        raise ExampleError(f"{context} must be a table")
    adapter = _read_string(table, "adapter", context)
    arguments = _read_argument_list(table, "arguments", context, required=False)
    documentation_arguments = _read_argument_list(table, "documentation_arguments", context, required=False)
    optional_fields = {"arguments", "documentation_arguments"}
    if adapter == "command":
        _validate_keys(table, {"adapter", "command"}, optional_fields, context)
        command = _read_string(table, "command", context)
        if re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.+-]*", command) is None:
            raise ExampleError(f"{context}.command must be an executable name without a path or shell syntax")
        return _RunConfiguration(
            adapter=adapter, command=command, arguments=arguments, documentation_arguments=documentation_arguments
        )
    if adapter == "executable":
        _validate_keys(table, {"adapter", "target"}, optional_fields, context)
        target = _read_string(table, "target", context)
        if TARGET_PATTERN.fullmatch(target) is None:
            raise ExampleError(f"{context}.target is invalid: {target}")
        return _RunConfiguration(
            adapter=adapter, target=target, arguments=arguments, documentation_arguments=documentation_arguments
        )
    if adapter == "python":
        _validate_keys(table, {"adapter", "path"}, optional_fields, context)
        script_path = _resolve_example_file(example_root, _read_string(table, "path", context), f"{context}.path")
        if not script_path.is_file():
            raise ExampleError(f"{context}.path does not exist: {script_path}")
        return _RunConfiguration(
            adapter=adapter, path=script_path, arguments=arguments, documentation_arguments=documentation_arguments
        )
    raise ExampleError(f"{context}.adapter is unsupported: {adapter}")


def _load_test_configurations(
    value: Any, example_root: Path, run: _RunConfiguration, context: str
) -> tuple[_TestConfiguration, ...]:
    """Load and validate test overlays.

    Args:
        value: Test configuration array.
        example_root: Example source directory.
        run: Default run configuration.
        context: User-facing location of the array.

    Returns:
        Validated test configurations.

    Raises:
        ExampleError: A test declaration, name, path, timeout, expected exit code, or environment is invalid.
    """
    if value is None:
        return ()
    if not isinstance(value, list):
        raise ExampleError(f"{context} must be an array of tables")

    tests: dict[str, _TestConfiguration] = {}
    optional_fields = {
        "arguments",
        "environment",
        "expected_exit_code",
        "path",
        "stderr_contains",
        "stdout_contains",
        "timeout_seconds",
    }
    for index, table in enumerate(value):
        test_context = f"{context}[{index}]"
        if not isinstance(table, dict):
            raise ExampleError(f"{test_context} must be a table")
        _validate_keys(table, {"name"}, optional_fields, test_context)
        name = _read_string(table, "name", test_context)
        if NAME_PATTERN.fullmatch(name) is None:
            raise ExampleError(f"{test_context}.name is invalid: {name}")
        if name in tests:
            raise ExampleError(f"{context} contains duplicate test name: {name}")

        path = None
        if "path" in table:
            if run.adapter not in {"python", "executable"}:
                raise ExampleError(f"{test_context}.path requires a Python or executable run adapter")
            path = _resolve_example_file(
                example_root, _read_string(table, "path", test_context), f"{test_context}.path"
            )
            if not path.is_file():
                raise ExampleError(f"{test_context}.path does not exist: {path}")

        arguments = None
        if "arguments" in table:
            arguments = _read_argument_list(table, "arguments", test_context)
        timeout_seconds = table.get("timeout_seconds", DEFAULT_TEST_TIMEOUT_SECONDS)
        if type(timeout_seconds) is not int or timeout_seconds <= 0:
            raise ExampleError(f"{test_context}.timeout_seconds must be a positive integer")
        expected_exit_code = table.get("expected_exit_code", 0)
        if type(expected_exit_code) is not int:
            raise ExampleError(f"{test_context}.expected_exit_code must be an integer")
        stdout_contains = _read_string_list(table, "stdout_contains", test_context, required=False, allow_empty=True)
        stderr_contains = _read_string_list(table, "stderr_contains", test_context, required=False, allow_empty=True)
        environment = table.get("environment", {})
        if not isinstance(environment, dict) or any(
            not isinstance(key, str) or ENVIRONMENT_NAME_PATTERN.fullmatch(key) is None or not isinstance(item, str)
            for key, item in environment.items()
        ):
            raise ExampleError(f"{test_context}.environment must contain portable variable names and string values")
        if "PYTHONDONTWRITEBYTECODE" in {key.upper() for key in environment}:
            raise ExampleError(f"{test_context}.environment must not override PYTHONDONTWRITEBYTECODE")
        tests[name] = _TestConfiguration(
            name=name,
            path=path,
            arguments=arguments,
            timeout_seconds=timeout_seconds,
            expected_exit_code=expected_exit_code,
            stdout_contains=stdout_contains,
            stderr_contains=stderr_contains,
            environment=dict(environment),
        )
    return tuple(tests.values())


def _load_requirements(value: Any, context: str) -> _Requirements:
    """Validate module, external package, and system requirements.

    Args:
        value: Requirements table.
        context: User-facing location of the table.

    Returns:
        Validated requirements.

    Raises:
        ExampleError: A requirement is invalid, duplicated, unsupported, or inconsistent.
    """
    if not isinstance(value, dict):
        raise ExampleError(f"{context} must be a table")
    _validate_keys(
        value,
        {"modules"},
        {"cpp_packages", "pixi_packages", "npm_packages", "platforms", "python_packages", "system", "depends"},
        context,
    )
    platforms = _read_string_list(value, "platforms", context, required=False)
    unknown_platforms = set(platforms) - {"linux-64", "linux-aarch64", "win-64"}
    if unknown_platforms:
        raise ExampleError(f"{context}.platforms contains unknown platforms: {', '.join(sorted(unknown_platforms))}")
    depends = _read_string_list(value, "depends", context, required=False, allow_empty=True)
    if any(EXAMPLE_ID_PATTERN.fullmatch(name) is None for name in depends):
        raise ExampleError(f"{context}.depends must contain stable manifest IDs")
    modules = value["modules"]
    if not isinstance(modules, list):
        raise ExampleError(f"{context}.modules must be an array of tables")
    module_requirements: dict[str, ModuleRequirement] = {}
    for index, module in enumerate(modules):
        module_context = f"{context}.modules[{index}]"
        if not isinstance(module, dict):
            raise ExampleError(f"{module_context} must be a table")
        _validate_keys(module, {"name", "surfaces"}, {"extras"}, module_context)
        name = _read_string(module, "name", module_context)
        if NAME_PATTERN.fullmatch(name) is None or name in module_requirements:
            raise ExampleError(f"{module_context}.name is invalid or duplicated: {name}")
        surfaces = _read_string_list(module, "surfaces", module_context)
        unknown_surfaces = set(surfaces) - ALLOWED_MODULE_SURFACES
        if unknown_surfaces:
            raise ExampleError(f"{module_context}.surfaces is unsupported: {', '.join(sorted(unknown_surfaces))}")
        extras = _read_string_list(module, "extras", module_context, required=False, allow_empty=True)
        if any(re.fullmatch(r"[a-z0-9]+(?:-[a-z0-9]+)*", extra) is None for extra in extras):
            raise ExampleError(f"{module_context}.extras must use normalized lowercase extra names")
        if extras and "python" not in surfaces:
            raise ExampleError(f"{module_context}.extras require the python surface")
        module_requirements[name] = ModuleRequirement(name=name, surfaces=surfaces, extras=tuple(sorted(extras)))

    python_packages = _parse_python_packages(
        _read_string_list(value, "python_packages", context, required=False),
        context=f"{context}.python_packages",
        allow_wheels=False,
    )

    if "cpp_packages" in value and "pixi_packages" in value:
        raise ExampleError(f"{context} cannot declare both cpp_packages and pixi_packages")
    package_field = "pixi_packages" if "pixi_packages" in value else "cpp_packages"
    cpp_packages: dict[str, str] = {}
    for index, requirement_text in enumerate(_read_string_list(value, package_field, context, required=False)):
        package_context = f"{context}.{package_field}[{index}]"
        match = CPP_PACKAGE_PATTERN.fullmatch(requirement_text)
        if match is None:
            raise ExampleError(f"{package_context} must use a lowercase package name and one exact == version")
        name, version = match.groups()
        if name == "isaacsim" or name.startswith("isaacsim-"):
            raise ExampleError(f"{package_context} must declare Isaac Sim distributions through requirements.modules")
        if name in cpp_packages:
            raise ExampleError(f"{context}.{package_field} contains duplicate package: {name}")
        cpp_packages[name] = version

    npm_packages = [
        NPM_PACKAGE_PATTERN.fullmatch(item)
        for item in _read_string_list(value, "npm_packages", context, required=False)
    ]
    if None in npm_packages:
        raise ExampleError(f"{context}.npm_packages must use lowercase package names and one exact == version")

    system = _read_string_list(value, "system", context, required=False, allow_empty=True)
    unknown_system_requirements = set(system) - SYSTEM_REQUIREMENT_NAMES
    if unknown_system_requirements:
        raise ExampleError(
            f"{context}.system contains unknown requirements: {', '.join(sorted(unknown_system_requirements))}"
        )
    if "python_development" in system and "python" not in system:
        raise ExampleError(f"{context}.system python_development requires python")
    return _Requirements(
        modules=tuple(module_requirements.values()),
        python_packages=python_packages,
        cpp_packages=tuple(sorted(cpp_packages.items())),
        system=system,
        npm_packages=tuple(sorted(match.groups() for match in npm_packages)),
        platforms=platforms,
        depends=tuple(depends),
    )


def _validate_requirement_coherence(
    build: _BuildConfiguration,
    run: _RunConfiguration,
    requirements: _Requirements,
    context: str,
) -> None:
    """Validate that adapters and declared requirements agree.

    Args:
        build: Build adapter configuration.
        run: Run adapter configuration.
        requirements: Module and system requirements.
        context: User-facing location of the manifest.

    Raises:
        ExampleError: An adapter needs an undeclared requirement or cannot use a declared package.
    """
    surfaces = {surface for module in requirements.modules for surface in module.surfaces}
    system = set(requirements.system)
    if build.adapter == "npm" and not any(name == "nodejs" for name, _ in requirements.cpp_packages):
        raise ExampleError(f"{context} uses the npm adapter but does not pin nodejs in pixi_packages")
    if build.adapter == "cmake":
        if "native_sdk" not in surfaces:
            raise ExampleError(f"{context} uses the CMake adapter but declares no native_sdk module surface")
        if "cmake" not in system:
            raise ExampleError(f"{context} uses the CMake adapter but does not require cmake")
        if not {"c", "cpp"} & system:
            raise ExampleError(f"{context} uses the CMake adapter but does not require a C or C++ compiler")

    has_python_run = run.adapter == "python"
    if has_python_run:
        if "python" not in system:
            raise ExampleError(f"{context} uses the Python run adapter but does not require python")
        if build.adapter == "cmake" and "python_development" not in system:
            raise ExampleError(
                f"{context} uses mixed CMake/Python adapters but does not require Python development headers"
            )
    if requirements.python_packages and (not has_python_run or "python" not in system):
        raise ExampleError(f"{context} declares Python packages without a Python run adapter and capability")
    if requirements.cpp_packages and not (build.adapter == "npm" or (build.adapter == "cmake" and "cpp" in system)):
        raise ExampleError(f"{context} declares Pixi packages without an npm adapter or a CMake adapter with C++")
    if (requirements.npm_packages or "npm" in surfaces) and build.adapter != "npm":
        raise ExampleError(f"{context} declares npm packages without the npm build adapter")


def _load_example(example_root: Path) -> _Example:
    """Load and validate one example manifest.

    Args:
        example_root: Example source directory.

    Returns:
        Validated example definition.

    Raises:
        ExampleError: The README is missing, the manifest is invalid, or the run target is not a declared build target.
    """
    example_root = example_root.resolve()
    manifest_path = example_root / "isaacsim.toml"
    if not (example_root / "README.md").is_file():
        raise ExampleError(f"Example root has no README.md: {example_root}")
    table = _read_toml(manifest_path)
    context = str(manifest_path)
    _validate_keys(
        table,
        {"build", "id", "owners", "requirements", "run", "summary", "title"},
        {"categories", "published", "references", "test", "topics"},
        context,
    )
    _read_published(table, context)
    example_id = _read_string(table, "id", context)
    if EXAMPLE_ID_PATTERN.fullmatch(example_id) is None:
        raise ExampleError(f"{context}.id is invalid: {example_id}")
    title = _read_string(table, "title", context)
    summary = _read_string(table, "summary", context)
    owners = _read_string_list(table, "owners", context)
    if any(EXAMPLE_ID_PATTERN.fullmatch(owner) is None for owner in owners):
        raise ExampleError(f"{context}.owners contains an invalid API owner")
    categories = _read_string_list(table, "categories", context, required=False, allow_empty=True)
    topics = _read_string_list(table, "topics", context, required=False, allow_empty=True)
    references = _read_string_list(table, "references", context, required=False, allow_empty=True)
    if any(EXAMPLE_ID_PATTERN.fullmatch(item) is None or item == example_id for item in references):
        raise ExampleError(f"{context}.references must contain other valid example IDs")
    for field, values in (("categories", categories), ("topics", topics)):
        if any(NAME_PATTERN.fullmatch(item) is None for item in values):
            raise ExampleError(f"{context}.{field} contains an invalid name")
    build = _load_build_configuration(table["build"], example_root, f"{context}.build")
    run = _load_run_configuration(table["run"], example_root, f"{context}.run")
    if run.adapter == "executable" and (build.adapter != "cmake" or run.target not in build.targets):
        raise ExampleError(f"{context}.run.target must name a declared CMake build target")
    requirements = _load_requirements(table["requirements"], f"{context}.requirements")
    _validate_requirement_coherence(build, run, requirements, context)
    tests = _load_test_configurations(table.get("test"), example_root, run, f"{context}.test")
    return _Example(
        id=example_id,
        title=title,
        summary=summary,
        owners=owners,
        categories=categories,
        topics=topics,
        root=example_root,
        build=build,
        run=run,
        requirements=requirements,
        tests=tests,
        references=references,
    )


def _load_series(
    series_root: Path,
    examples_by_id: dict[str, _Example],
    *,
    allow_partial_series: bool = False,
) -> _Series:
    """Load and validate a series manifest and its co-located steps.

    Args:
        series_root: Series source directory.
        examples_by_id: Discovered examples indexed by stable ID.
        allow_partial_series: Whether missing steps can be omitted in a downloaded workspace.

    Returns:
        Validated series definition.

    Raises:
        ExampleError: The README is missing, the manifest is invalid, or a step is duplicated, misplaced, or omitted.
    """
    manifest_path = series_root / "series.toml"
    if not (series_root / "README.md").is_file():
        raise ExampleError(f"Series root has no README.md: {series_root}")
    table = _read_toml(manifest_path)
    context = str(manifest_path)
    _validate_keys(table, {"id", "kind", "step", "summary", "title"}, set(), context)
    series_id = _read_string(table, "id", context)
    if EXAMPLE_ID_PATTERN.fullmatch(series_id) is None:
        raise ExampleError(f"{context}.id is invalid: {series_id}")
    title = _read_string(table, "title", context)
    summary = _read_string(table, "summary", context)
    kind = _read_string(table, "kind", context)
    if kind not in ALLOWED_SERIES_KINDS:
        raise ExampleError(f"{context}.kind is unsupported: {kind}")
    steps = table["step"]
    if not isinstance(steps, list) or not steps:
        raise ExampleError(f"{context}.step must be a non-empty array of tables")

    validated_steps: dict[str, SeriesStep] = {}
    for index, step in enumerate(steps):
        step_context = f"{context}.step[{index}]"
        if not isinstance(step, dict):
            raise ExampleError(f"{step_context} must be a table")
        _validate_keys(step, {"example", "level"}, set(), step_context)
        example_id = _read_string(step, "example", step_context)
        level = _read_string(step, "level", step_context)
        if example_id in validated_steps:
            raise ExampleError(f"{context} contains duplicate step: {example_id}")
        if EXAMPLE_ID_PATTERN.fullmatch(example_id) is None:
            raise ExampleError(f"{step_context}.example is invalid: {example_id}")
        if example_id not in examples_by_id and not allow_partial_series:
            raise ExampleError(f"{step_context}.example is not published: {example_id}")
        if level not in ALLOWED_LEVELS:
            raise ExampleError(f"{step_context}.level is unsupported: {level}")
        if example_id in examples_by_id and not examples_by_id[example_id].root.is_relative_to(series_root):
            raise ExampleError(f"{step_context}.example must be physically located under {series_root}")
        validated_steps[example_id] = SeriesStep(example_id, level)

    co_located_ids = {example.id for example in examples_by_id.values() if example.root.is_relative_to(series_root)}
    missing = sorted(co_located_ids - validated_steps.keys())
    if missing:
        raise ExampleError(f"{context} does not list its co-located examples: {', '.join(missing)}")

    return _Series(
        id=series_id,
        title=title,
        summary=summary,
        kind=kind,
        root=series_root,
        steps=tuple(validated_steps.values()),
    )


def _raise_walk_error(error: OSError) -> None:
    """Fail a source traversal instead of silently omitting an unreadable directory."""
    raise error


def _walk_source_tree(root: Path, ignored: frozenset[str] = SOURCE_IGNORED_DIRECTORIES) -> list[Path]:
    """Return every path beneath an optional source root, skipping ignored directories.

    Unlike ``Path.rglob``, an unreadable directory fails instead of hiding the examples beneath it.
    """
    if not root.is_dir():
        return []
    paths: list[Path] = []
    for directory, directories, files in os.walk(root, onerror=_raise_walk_error):
        directories[:] = [name for name in directories if name not in ignored]
        paths += (Path(directory, name) for name in (*directories, *files))
    return paths


def _validate_source_tree(examples_dir: Path, ignored: frozenset[str] = SOURCE_IGNORED_DIRECTORIES) -> None:
    """Reject source symlinks and build output, ignoring Python bytecode caches.

    Args:
        examples_dir: Root of the source collection.
        ignored: Directory names skipped with everything beneath them.

    Raises:
        ExampleError: The tree contains a symlink or generated output.
    """
    for path in _walk_source_tree(examples_dir, ignored):
        if path.is_symlink():
            raise ExampleError(f"Example source must not contain symlinks: {path}")
        if path.is_dir() and path.name in GENERATED_DIRECTORY_NAMES:
            raise ExampleError(f"Example source contains generated output: {path}")
        if path.is_file() and (path.name in GENERATED_FILE_NAMES or path.suffix.lower() in GENERATED_FILE_SUFFIXES):
            raise ExampleError(f"Example source contains generated output: {path}")


def _validate_build_root(build_root: Path, examples_dir: Path) -> None:
    """Require generated build output to remain outside source/examples and source/benchmarks.

    Args:
        build_root: Requested root for isolated builds.
        examples_dir: Root of the examples collection.

    Raises:
        ExampleError: The build root lies inside the examples or benchmarks source tree.
    """
    if any(build_root.is_relative_to(root) for root in (examples_dir, examples_dir.parent / BENCHMARKS_DIRECTORY)):
        raise ExampleError(f"Build root must remain outside source/examples and source/benchmarks: {build_root}")


def _discover_published_example_roots(examples_dir: Path) -> tuple[Path, ...]:
    """Discover example roots beneath the examples collection.

    Args:
        examples_dir: Root of the examples collection.

    Returns:
        Example roots in deterministic path order.

    Raises:
        ExampleError: A manifest uses the old name, a benchmark lies under the examples, or an example root is not
            under an allowed example group.
    """
    roots: list[Path] = []
    benchmarks_dir = examples_dir.parent / BENCHMARKS_DIRECTORY
    manifest_paths = [*_walk_source_tree(examples_dir), *_walk_source_tree(benchmarks_dir)]
    for manifest_path in sorted(path for path in manifest_paths if path.name.endswith(".toml")):
        if manifest_path.name == "example.toml":
            raise ExampleError(f"Rename {manifest_path} to isaacsim.toml, or use a workspace from a current release.")
        if manifest_path.name != "isaacsim.toml":
            continue
        table = _read_toml(manifest_path)
        if not _read_published(table, str(manifest_path)):
            continue
        root = manifest_path.parent.resolve()
        if root.is_relative_to(examples_dir.resolve() / BENCHMARKS_DIRECTORY):
            raise ExampleError(f"Move benchmark {root} beside the examples collection, under source/benchmarks.")
        relative_parts = _group_path(root, examples_dir)
        if not relative_parts or relative_parts[0] not in EXAMPLE_GROUP_NAMES:
            groups = ", ".join(sorted(EXAMPLE_GROUP_NAMES))
            raise ExampleError(f"Published example must start with one of {groups}: {root}")
        roots.append(root)
    return tuple(roots)


def _discover_application_roots(examples_dir: Path) -> tuple[Path, ...]:
    """Discover applications and their nested manifest targets."""
    applications_dir = examples_dir.resolve().parent / APPLICATIONS_DIRECTORY
    roots: list[Path] = []
    for manifest_path in sorted(
        path
        for path in _walk_source_tree(applications_dir, APPLICATION_IGNORED_DIRECTORIES)
        if path.name == "isaacsim.toml"
    ):
        if _read_published(_read_toml(manifest_path), str(manifest_path)):
            _validate_source_tree(manifest_path.parent, APPLICATION_IGNORED_DIRECTORIES)
            roots.append(manifest_path.parent.resolve())
    return tuple(roots)


def _group_path(root: Path, examples_dir: Path) -> tuple[str, ...]:
    """Return an example root's path parts beneath its group directory, starting with the group."""
    parts = Path(os.path.relpath(root, examples_dir.resolve())).parts
    return parts[1:] if parts[:2] == ("..", BENCHMARKS_DIRECTORY.name) else parts


def _relative_example_path(root: Path, examples_dir: Path) -> str:
    """Return an example root relative to the examples collection, as a POSIX path."""
    return Path(os.path.relpath(root, examples_dir.resolve())).as_posix()


def _load_collection(
    examples_dir: Path,
    *,
    validate_package_union: bool = True,
    allow_partial_series: bool = False,
    packaging: bool = False,
    python_overrides: tuple[_PythonPackageRequirement, ...] = (),
    standalone: bool = False,
) -> tuple[tuple[_Example, ...], tuple[_Series, ...]]:
    """Load and validate every example and series.

    Args:
        examples_dir: Root of the examples collection, or one example directory loaded as a collection of one.
        validate_package_union: Whether to reject conflicting external package versions.
        allow_partial_series: Whether downloaded series can omit missing steps.
        packaging: Whether to validate authored sources for publication.
        python_overrides: Explicit replacements for declared Python requirements.
        standalone: Whether the root is one explicitly selected example.

    Returns:
        Examples and series in deterministic path order.

    Raises:
        ExampleError: A manifest is invalid, stable IDs are duplicated, or the collection layout is invalid.
    """
    if standalone:
        return (_load_example(examples_dir),), ()
    if not packaging:
        _validate_source_tree(examples_dir)
        _validate_source_tree(examples_dir.parent / BENCHMARKS_DIRECTORY)
    examples = tuple(_load_example(root) for root in _discover_published_example_roots(examples_dir))
    examples += tuple(_load_example(root) for root in _discover_application_roots(examples_dir))
    cli_root = examples_dir.parent / "cli"
    if (cli_root / "isaacsim.toml").is_file():
        examples += (_load_example(cli_root),)
    examples_by_id = {example.id: example for example in examples}
    if len(examples_by_id) != len(examples):
        raise ExampleError("Examples contain duplicate stable example IDs")
    expand_targets(examples, examples)
    if validate_package_union:
        _collect_python_packages(examples, python_overrides)
        _collect_cpp_packages(examples)

    resolved_series_roots: list[Path] = []
    series_ids: set[str] = set()
    series: list[_Series] = []
    for manifest_path in sorted(path for path in _walk_source_tree(examples_dir) if path.name == "series.toml"):
        path = manifest_path.parent.resolve()
        if not any(example.root.is_relative_to(path) for example in examples):
            continue
        relative_parts = path.relative_to(examples_dir.resolve()).parts
        if len(relative_parts) != 2 or relative_parts[0] != "series":
            raise ExampleError(f"Series root must be located at series/<series-name>: {path}")
        series_entry = _load_series(path, examples_by_id, allow_partial_series=allow_partial_series)
        if series_entry.id in series_ids or series_entry.id in examples_by_id:
            raise ExampleError(f"Examples and series contain duplicate stable ID: {series_entry.id}")
        series_ids.add(series_entry.id)
        if all(step.example in examples_by_id for step in series_entry.steps):
            series.append(series_entry)
        resolved_series_roots.append(path)

    for example in examples:
        if not example.root.is_relative_to(examples_dir.resolve()):
            continue
        if example.root.relative_to(examples_dir.resolve()).parts[0] == "series" and not any(
            example.root.is_relative_to(series_root) for series_root in resolved_series_roots
        ):
            raise ExampleError(f"Example under series is not declared by a series manifest: {example.root}")
    return examples, tuple(series)


def _collect_python_packages(
    examples: tuple[_Example, ...], overrides: tuple[_PythonPackageRequirement, ...] = ()
) -> tuple[_PythonPackageRequirement, ...]:
    """Collect the globally compatible external requirements for an examples payload.

    Args:
        examples: Selected examples.
        overrides: Explicit replacements for declared requirements.

    Returns:
        Combined external Python requirements in deterministic name order.

    Raises:
        ExampleError: Examples declare conflicting versions of the same package.
    """
    packages: dict[str, tuple[str, str]] = {}
    override_names = {item.name for item in overrides}
    for example in examples:
        for requirement in example.requirements.python_packages:
            if requirement.name in override_names:
                continue
            previous = packages.get(requirement.name)
            candidate = (requirement.version, example.id)
            if previous is not None:
                if Version(previous[0]) != Version(requirement.version):
                    raise ExampleError(
                        f"Examples have conflicting Python package requirements for {requirement.name}: "
                        f"{previous[1]} requires {previous[0]}, but {example.id} requires {requirement.version}"
                    )
                candidate = min(previous, candidate)
            packages[requirement.name] = candidate
    combined = {name: _PythonPackageRequirement(name=name, version=version) for name, (version, _) in packages.items()}
    combined.update((item.name, item) for item in overrides)
    return tuple(combined[name] for name in sorted(combined))


def _collect_cpp_packages(examples: tuple[_Example, ...]) -> tuple[tuple[str, str], ...]:
    """Collect the globally compatible external C++ requirements for an examples payload.

    Args:
        examples: Selected examples.

    Returns:
        Combined package names and versions in deterministic name order.

    Raises:
        ExampleError: Examples declare conflicting versions of the same package.
    """
    packages: dict[str, tuple[str, str]] = {}
    for example in examples:
        for name, version in example.requirements.cpp_packages:
            previous = packages.get(name)
            if previous is not None and previous[0] != version:
                raise ExampleError(
                    f"Examples have conflicting C++ package requirements for {name}: "
                    f"{previous[1]} requires {previous[0]}, but {example.id} requires {version}"
                )
            packages[name] = (version, example.id)
    return tuple((name, version) for name, (version, _) in sorted(packages.items()))


def _platform_unavailable_reason(example: _Example, available: tuple[_Example, ...] = ()) -> str | None:
    """Explain why an example cannot run on the current host.

    Args:
        example: Validated example definition.
        available: Full collection for checking transitive target dependencies.

    Returns:
        Diagnostic for unsupported hosts, or None when the platform is allowed.
    """
    if available:
        for dependency in expand_targets(available, (example,)):
            if dependency.id != example.id and (reason := _platform_unavailable_reason(dependency)):
                return f"Dependency {dependency.id}: {reason}"
    platforms = example.requirements.platforms
    if not platforms:
        return None
    host = sysconfig.get_platform().lower().replace("_", "-")
    host = {"linux-x86-64": "linux-64", "win-amd64": "win-64"}.get(host, host)
    if host in platforms:
        return None
    return f"Requires platform {', '.join(platforms)}; current platform is {host}"


def _supported_examples(examples: tuple[_Example, ...], available: tuple[_Example, ...] = ()) -> tuple[_Example, ...]:
    """Filter examples before resolving host dependencies or building artifacts.

    Args:
        examples: Selected or complete example collection.
        available: Full collection when examples contains only selected roots.

    Returns:
        Examples compatible with the current host platform and their dependencies.
    """
    return tuple(
        example for example in examples if _platform_unavailable_reason(example, available or examples) is None
    )
