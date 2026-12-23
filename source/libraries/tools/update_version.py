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

"""Update the shared standalone library version."""

from __future__ import annotations

import argparse
import re
import tomllib
from pathlib import Path

VERSION_PATTERN = re.compile(
    r"^(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)"
    r"((a|b|rc)(0|[1-9][0-9]*))?(\.post(0|[1-9][0-9]*))?(\.dev(0|[1-9][0-9]*))?"
    r"(\+([0-9]*[a-z][a-z0-9]*|(0|[1-9][0-9]*))(\.([0-9]*[a-z][a-z0-9]*|(0|[1-9][0-9]*)))*)?$"
)
REQUIREMENT_NAME_PATTERN = re.compile(r"^(?P<name>[A-Za-z0-9_.-]+)")
EXTRA_NAME_PATTERN = re.compile(r"[a-z0-9]+(?:-[a-z0-9]+)*")
DEPENDENCY_SELECTOR_PATTERN = re.compile(
    r"(?P<name>[A-Za-z0-9](?:[A-Za-z0-9_.-]*[A-Za-z0-9])?)"
    rf"(?:\[(?P<extras>{EXTRA_NAME_PATTERN.pattern}(?:,{EXTRA_NAME_PATTERN.pattern})*)\])?"
)
SHARED_VERSION_PROVIDER_MODULE = "isaacsim_libraries_metadata"


class VersionError(RuntimeError):
    """Report invalid or inconsistent standalone library versions."""


def _normalize_distribution_name(name: str) -> str:
    """Normalize a Python distribution name for identity comparisons.

    Args:
        name: Name of the item.

    Returns:
        The resulting value.
    """
    return re.sub(r"[-_.]+", "-", name).lower()


def _find_pyprojects(libraries_root: Path) -> tuple[Path, ...]:
    """Find every standalone distribution project in deterministic order.

    Args:
        libraries_root: Root directory containing the libraries.

    Returns:
        The resulting value.
    """
    return tuple(sorted(libraries_root.glob("**/pyproject.toml")))


def _read_pyproject(path: Path) -> dict:
    """Read one Python project document.

    Args:
        path: Python project file to read.

    Returns:
        Parsed TOML document.

    Raises:
        VersionError: The project metadata cannot be read or is not a table.
    """
    try:
        with path.open("rb") as stream:
            document = tomllib.load(stream)
    except (OSError, tomllib.TOMLDecodeError) as error:
        raise VersionError(f"Cannot read Python project metadata from {path}: {error}") from error
    if not isinstance(document, dict):
        raise VersionError(f"Python project metadata must be a table: {path}")
    return document


def _read_project(path: Path, document: dict) -> dict:
    """Read one Python project table from an already parsed document.

    Args:
        path: Filesystem path to process.
        document: Parsed Python project document.

    Returns:
        The resulting value.

    Raises:
        VersionError: The project table is missing or is not a table.
    """
    try:
        project = document["project"]
    except KeyError as error:
        raise VersionError(f"Cannot read Python project metadata from {path}: missing project table") from error
    if not isinstance(project, dict):
        raise VersionError(f"Python project metadata must be a table: {path}")
    return project


def _read_version(libraries_root: Path) -> str:
    """Read and validate the authoritative standalone library version.

    Args:
        libraries_root: Root directory containing the libraries.

    Returns:
        The resulting value.

    Raises:
        VersionError: The version file cannot be read or does not contain a canonical PEP 440 version.
    """
    version_path = libraries_root / "VERSION"
    try:
        version = version_path.read_text(encoding="utf-8").strip()
    except OSError as error:
        raise VersionError(f"Cannot read {version_path}: {error}") from error
    if VERSION_PATTERN.fullmatch(version) is None:
        raise VersionError(f"Invalid canonical PEP 440 standalone library version: {version}")
    return version


def _read_distribution_names(documents: dict[Path, dict]) -> set[str]:
    """Read the normalized names of every standalone distribution.

    Args:
        documents: Parsed Python project documents keyed by file path.

    Returns:
        The resulting value.

    Raises:
        VersionError: A project name is empty or not a string, or a distribution name is duplicated.
    """
    names: set[str] = set()
    for path, document in documents.items():
        name = _read_project(path, document).get("name")
        if not isinstance(name, str) or not name:
            raise VersionError(f"Python project name must be a non-empty string: {path}")
        normalized_name = _normalize_distribution_name(name)
        if normalized_name in names:
            raise VersionError(f"Duplicate standalone distribution name: {name}")
        names.add(normalized_name)
    return names


def _read_dynamic_internal_dependencies(
    path: Path, document: dict, libraries_root: Path
) -> tuple[tuple[str, tuple[str, ...]], ...]:
    """Read internal dependency selectors supplied by the shared-version provider.

    Args:
        path: Python project file to inspect.
        document: Parsed Python project document.
        libraries_root: Root directory containing the libraries.

    Returns:
        Internal distribution names and requested extras declared by the provider.

    Raises:
        VersionError: Dynamic metadata is malformed, its shared-version provider or dependency selectors are invalid,
            or a dependency is duplicated or not listed as dynamic.
    """
    project = document.get("project")
    tool = document.get("tool", {})
    entries = tool.get("dynamic-metadata", []) if isinstance(tool, dict) else []
    if not isinstance(project, dict) or not isinstance(entries, list):
        raise VersionError(f"Invalid dynamic Python project metadata: {path}")
    dependencies: list[tuple[str, tuple[str, ...]]] = []
    fields: set[str] = set()
    scoped_names: set[tuple[str, str | None, str]] = set()
    for entry in entries:
        if not isinstance(entry, dict):
            raise VersionError(f"Dynamic metadata entries must be tables: {path}")
        provider = entry.get("provider")
        if not isinstance(provider, dict) or provider.get("module") != SHARED_VERSION_PROVIDER_MODULE:
            continue
        provider_path = provider.get("path")
        expected_path = (libraries_root / "packaging").resolve()
        if not isinstance(provider_path, str) or (path.parent / provider_path).resolve() != expected_path:
            raise VersionError(f"Shared-version metadata provider must use {expected_path}: {path}")
        field = entry.get("field")
        if field not in {"dependencies", "optional-dependencies"}:
            raise VersionError(
                f"Shared-version metadata provider must target dependencies or optional-dependencies: {path}"
            )
        fields.add(field)
        extra = entry.get("extra")
        if field == "optional-dependencies":
            if not isinstance(extra, str) or EXTRA_NAME_PATTERN.fullmatch(extra) is None:
                raise VersionError(f"Optional dependencies require a normalized extra name: {path}")
        elif extra is not None:
            raise VersionError(f"Only optional dependencies may declare an extra: {path}")
        entry_names = entry.get("names")
        if (
            not isinstance(entry_names, list)
            or not entry_names
            or not all(isinstance(name, str) for name in entry_names)
        ):
            raise VersionError(f"Shared-version metadata provider names must be nonempty strings: {path}")
        for name in entry_names:
            match = DEPENDENCY_SELECTOR_PATTERN.fullmatch(name)
            if match is None:
                raise VersionError(f"Invalid internal dependency selector {name!r}: {path}")
            requested_extras = tuple(match["extras"].split(",")) if match["extras"] else ()
            if len(requested_extras) != len(set(requested_extras)):
                raise VersionError(f"Requested dependency extras must be unique: {path}")
            identity = (field, extra, _normalize_distribution_name(match["name"]))
            if identity in scoped_names:
                raise VersionError(f"Duplicate shared-version dependency in {path}")
            scoped_names.add(identity)
            dependencies.append((match["name"], requested_extras))
    dynamic_fields = project.get("dynamic", [])
    if dependencies and (not isinstance(dynamic_fields, list) or not fields.issubset(dynamic_fields)):
        raise VersionError(f"Shared-version dependencies must be listed as dynamic: {path}")
    return tuple(dependencies)


def _read_declared_extras(path: Path, document: dict) -> set[str]:
    """Read optional feature names from static metadata and shared-version entries.

    Args:
        path: Python project file to inspect.
        document: Parsed Python project document.

    Returns:
        Declared normalized extra names.

    Raises:
        VersionError: Optional dependencies or dynamic metadata entries are not tables, or an extra name is not
            normalized.
    """
    optional_dependencies = document["project"].get("optional-dependencies", {})
    if not isinstance(optional_dependencies, dict):
        raise VersionError(f"Python optional dependencies must be a table: {path}")
    extras = set(optional_dependencies)
    tool = document.get("tool", {})
    entries = tool.get("dynamic-metadata", []) if isinstance(tool, dict) else []
    if not isinstance(entries, list) or not all(isinstance(entry, dict) for entry in entries):
        raise VersionError(f"Dynamic metadata entries must be tables: {path}")
    for entry in entries:
        provider = entry.get("provider")
        if (
            isinstance(provider, dict)
            and provider.get("module") == SHARED_VERSION_PROVIDER_MODULE
            and entry.get("field") == "optional-dependencies"
            and isinstance(entry.get("extra"), str)
        ):
            extras.add(entry["extra"])
    if any(EXTRA_NAME_PATTERN.fullmatch(extra) is None for extra in extras):
        raise VersionError(f"Optional dependencies require a normalized extra name: {path}")
    return extras


def check_version_sync(libraries_root: Path) -> str:
    """Require every internal Python dependency to use shared-version metadata.

    Args:
        libraries_root: Root directory containing the libraries.

    Returns:
        The resulting value.

    Raises:
        VersionError: A dependency is malformed, unknown, self-referential, or requests an undeclared extra, or
            version-synchronized metadata is inconsistent.
    """
    version = _read_version(libraries_root)
    documents = {path: _read_pyproject(path) for path in _find_pyprojects(libraries_root)}
    distribution_names = _read_distribution_names(documents)
    declared_extras = {
        _normalize_distribution_name(document["project"]["name"]): _read_declared_extras(path, document)
        for path, document in documents.items()
    }
    for path, document in documents.items():
        project = document["project"]
        project_name = project.get("name")
        dependencies = project.get("dependencies", [])
        if not isinstance(dependencies, list) or not all(isinstance(item, str) for item in dependencies):
            raise VersionError(f"Python project dependencies must be strings: {path}")
        optional_dependencies = project.get("optional-dependencies", {})
        for extra_dependencies in optional_dependencies.values():
            if not isinstance(extra_dependencies, list) or not all(
                isinstance(item, str) for item in extra_dependencies
            ):
                raise VersionError(f"Python optional dependencies must be lists of strings: {path}")
            dependencies = [*dependencies, *extra_dependencies]
        for dependency in dependencies:
            match = REQUIREMENT_NAME_PATTERN.match(dependency)
            if match is None:
                continue
            if _normalize_distribution_name(match.group("name")) in distribution_names:
                raise VersionError(
                    f"Internal dependency {dependency} in {path} must use the shared-version metadata provider"
                )
        for dependency_name, requested_extras in _read_dynamic_internal_dependencies(path, document, libraries_root):
            normalized_name = _normalize_distribution_name(dependency_name)
            if normalized_name not in distribution_names:
                raise VersionError(f"Unknown internal dependency {dependency_name} in {path}")
            if isinstance(project_name, str) and normalized_name == _normalize_distribution_name(project_name):
                raise VersionError(f"Python project cannot depend on itself through shared-version metadata: {path}")
            unknown_extras = set(requested_extras) - declared_extras[normalized_name]
            if unknown_extras:
                raise VersionError(
                    f"Unknown extras {', '.join(sorted(unknown_extras))} for internal dependency {dependency_name}: {path}"
                )
    return version


def update_version(libraries_root: Path, version: str) -> None:
    """Write a new shared version used by package and dependency metadata.

    Args:
        libraries_root: Root directory containing the libraries.
        version: Package version.

    Raises:
        VersionError: The version is not a canonical PEP 440 version, or the resulting metadata is inconsistent.
    """
    if VERSION_PATTERN.fullmatch(version) is None:
        raise VersionError(f"Invalid canonical PEP 440 standalone library version: {version}")
    (libraries_root / "VERSION").write_text(f"{version}\n", encoding="utf-8")
    check_version_sync(libraries_root)


def main() -> int:
    """Run the standalone version update or consistency check.

    Returns:
        The resulting value.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("version", nargs="?", help="New canonical PEP 440 version")
    parser.add_argument("--check", action="store_true", help="Check the version and internal dependency metadata")
    arguments = parser.parse_args()
    if arguments.check:
        if arguments.version is not None:
            parser.error("version cannot be combined with --check")
        print(f"Standalone library version is synchronized: {check_version_sync(Path(__file__).parents[1])}")
        return 0
    if arguments.version is None:
        parser.error("version is required unless --check is used")
    update_version(Path(__file__).parents[1], arguments.version)
    print(f"Updated standalone library version to {arguments.version}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
