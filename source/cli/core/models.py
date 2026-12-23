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

"""Example catalog and readiness records shared by installer frontends."""

from __future__ import annotations

import re
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from .manifest import _Example

PYTHON_VERSION = "3.12"
RUNNER_PYTHON = tuple(map(int, PYTHON_VERSION.split(".")))
DEFAULT_PYTHON = f"python{PYTHON_VERSION}"
DEFAULT_USD_VARIANT = "1usd2608"
USD_VARIANT = re.compile(r"[0-9]usd[0-9]{4}")
TEMPLATES = ("python", "cpp", "cpp_python", "c")


class BackendError(RuntimeError):
    """An actionable discovery or execution failure."""


class ExampleError(RuntimeError):
    """Error raised for an invalid example or failed example operation."""


class ProcessStillExitingError(ExampleError):
    """A test's process is still exiting after forced termination, so no later test may start.

    The process can still hold resources such as the GPU, so this failure ends the whole run instead of one test.
    """


@dataclass(frozen=True)
class Readiness:
    """Backend-owned prerequisite status and user-facing recovery instructions.

    ``ready`` describes prerequisites for the requested selection, not its example build.
    ``can_prepare`` indicates whether the backend can prepare missing prerequisites.
    ``runnable_examples`` is the authoritative snapshot of runnable examples.
    ``validation_failed`` distinguishes failed installed-library validation from missing preparation.
    """

    ready: bool
    message: str = ""
    instructions: str = ""
    details: str = ""
    can_prepare: bool = False
    runnable_examples: frozenset[str] = frozenset()
    validation_failed: bool = False


@dataclass(frozen=True)
class ModuleRequirement:
    """An SDK requirement displayed in example details."""

    name: str
    surfaces: tuple[str, ...]
    extras: tuple[str, ...] = ()


@dataclass(frozen=True)
class Example:
    """A runnable example, identified by an opaque backend-owned ID."""

    id: str
    title: str
    summary: str
    path: str
    build_adapter: str
    run_adapter: str
    owners: tuple[str, ...] = ()
    categories: tuple[str, ...] = ()
    topics: tuple[str, ...] = ()
    system_requirements: tuple[str, ...] = ()
    module_requirements: tuple[ModuleRequirement, ...] = ()
    tests: tuple[str, ...] = ()
    description: str = ""


@dataclass(frozen=True)
class SeriesStep:
    """An ordered example reference and learning level."""

    example: str
    level: str


@dataclass(frozen=True)
class Series:
    """An ordered learning path."""

    id: str
    title: str
    summary: str
    steps: tuple[SeriesStep, ...]


@dataclass(frozen=True)
class Catalog:
    """An immutable snapshot returned by a backend.

    ``docs_url`` is the published documentation root, and ``source_url`` is the browsable
    ``source/examples`` directory at the catalog revision. Either is empty when unknown.
    """

    examples: tuple[Example, ...]
    series: tuple[Series, ...] = ()
    docs_url: str = ""
    source_url: str = ""


def decode_catalog(document: object) -> Catalog:
    """Translate the runner's versioned wire format into presentation records.

    Args:
        document: Decoded document to validate.

    Returns:
        Validated presentation catalog.

    Raises:
        BackendError: The listing has an unsupported schema or invalid contents.
    """  # noqa: DOC501
    if not isinstance(document, dict) or document.get("schema_version") != 3:
        raise BackendError("Unsupported examples listing. Use a current checkout with listing schema 3.")
    try:
        examples = []
        for item in document["examples"]:
            values = dict(item)
            for field in ("owners", "categories", "topics", "system_requirements", "tests"):
                values[field] = tuple(values[field])
            values["module_requirements"] = tuple(
                ModuleRequirement(entry["name"], tuple(entry["surfaces"]), tuple(entry.get("extras", ())))
                for entry in values["module_requirements"]
            )
            examples.append(Example(**values))
        series = tuple(
            Series(item["id"], item["title"], item["summary"], tuple(SeriesStep(**step) for step in item["steps"]))
            for item in document["series"]
        )
        catalog = Catalog(tuple(examples), series)
        ids = [item.id for item in (*catalog.examples, *catalog.series)]
        if len(set(ids)) != len(ids):
            raise ValueError("Duplicate record IDs")
        example_ids = {example.id for example in examples}
        for item in series:
            if any(step.example not in example_ids for step in item.steps):
                raise ValueError("Unknown series step")
        return catalog
    except (KeyError, TypeError, ValueError) as error:
        raise BackendError(f"Invalid examples listing: {error}") from error


@dataclass(frozen=True)
class ExampleRequest:
    """One validated examples operation that a request worker executes.

    Paths stay as given; the worker resolves relative paths against its working directory, the selected root.
    ``environment`` is ``"dev"``, ``"installed"``, or None to choose the developer environment in a source
    checkout. Unset build tools resolve in the selected execution environment. ``arguments`` holds the literal
    workload arguments of ``run``.
    """

    operation: str
    source_root: str
    config: str = "Release"
    environment: str | None = None
    build_root: str | None = None
    build_jobs: int = 1
    compile_jobs: int | None = None
    allow_partial_series: bool = False
    # WheelBackend recovery must retain the saved release and SDK-prefix policy.
    workspace: str | None = None
    sdk_prefixes: tuple[str, ...] = ()
    active_python_dependencies: bool = False
    python_overrides: tuple[str, ...] = ()
    allow_incompatible_dependencies: bool = False
    output_mode: str | None = None
    output_format: str = "json"
    selectors: tuple[str, ...] = ()
    arguments: tuple[str, ...] = ()
    requirements_action: str | None = None
    diagnostics: bool = False
    refresh_python_dependencies: bool = False
    cmake: str | None = None
    generator: str | None = None
    generator_platform: str | None = None
    generator_toolset: str | None = None
    make_program: str | None = None
    no_build: bool = False
    prepare_only: bool = False
    junit_output: str | None = None
    test_jobs: int = 1
    nsys_scope: str | None = None
    nsys_output: str | None = None
    nsys_options: tuple[str, ...] = ()
    catalog_output: str | None = None
    library_catalog: str | None = None
    standalone: bool = False


PROCESS_TERMINATION_TIMEOUT_SECONDS = 5
GPU_PROBE_TIMEOUT_SECONDS = 10
DEVELOPER_ENVIRONMENT_VARIABLE = "ISAACSIM_EXAMPLES_DEVELOPER_ENVIRONMENT"
DEVELOPER_ENVIRONMENT_DIRECTORY = "developer-environment"
DEVELOPER_ENVIRONMENT_LOCK_SUFFIX = "developer-environment.lock"
PYTHON_DEPENDENCY_DIRECTORY = "python-dependencies"
DEPENDENCY_STATE_FILE = "dependency-state.json"
CPP_DEPENDENCY_DIRECTORY = "cpp-dependencies"


class _DependencyBuildRequiredError(ExampleError):
    """A shared dependency target needs the examples build command."""


@dataclass(frozen=True)
class _CppDependencyEnvironment:
    """Installed Pixi workspace used by external C++ dependencies."""

    pixi: Path
    manifest: Path


@dataclass(frozen=True)
class _RuntimeContext:
    """Shared external dependency environment for building and running examples."""

    python_dependencies: dict[str, Path | None]
    cpp_dependencies: _CppDependencyEnvironment | None
    targets: tuple[_Example, ...] = ()


@dataclass(frozen=True)
class _CommandResult:
    """Captured command result."""

    returncode: int
    stdout: str
    stderr: str
    timed_out: bool = False


@dataclass(frozen=True)
class _DeveloperBuild:
    """Configured library build used to create a developer environment."""

    library_build_dir: Path
    cmake: Path
    python: Path
    python_install_dir: str
    python_runtime_dependencies: Path
    developer_environment: Path
    artifact_digest: str
    generator: str
    generator_platform: str | None
    generator_toolset: str | None
    make_program: str | None
