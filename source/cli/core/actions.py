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


"""Prepare example actions for the frontends and execute example requests."""

from __future__ import annotations

import contextlib
import functools
import json
import os
import sys
from collections.abc import Callable
from dataclasses import dataclass, replace
from pathlib import Path
from typing import TYPE_CHECKING

from .models import BackendError, ExampleError, ExampleRequest, Readiness

if TYPE_CHECKING:
    from .backend import LocalBackend


def _ignore_phase(stage: str, message: str) -> None:
    """Discard progress when a caller shows none."""


@dataclass(frozen=True)
class ActionIO:
    """Output and progress sinks supplied by a frontend.

    Args:
        emit: Callback receiving literal output chunks.
        run_emit: Callback for the run action only, or None to use ``emit``.
        phase: Callback receiving a progress stage and description.
    """

    emit: Callable[[str], None]
    run_emit: Callable[[str], None] | None = None
    phase: Callable[[str, str], None] = _ignore_phase


class SetupRequired(BackendError):
    """Prerequisites are missing and the backend cannot prepare them.

    Args:
        readiness: Prerequisite status with setup instructions.
    """

    def __init__(self, readiness: Readiness) -> None:
        super().__init__(readiness.details or readiness.message)
        self.readiness = readiness


async def perform(backend: LocalBackend, action: str, selector: str, arguments: tuple[str, ...], io: ActionIO) -> int:
    """Download, validate, prepare, and build as needed, then run one action.

    Build always builds unless preparation already produced the example. Run builds only when the example
    is not runnable. Test adds no build step; the runner builds before testing.
    Wheel workspaces hold the environment lock during validation, preparation, and builds. Run and test take it again.

    Args:
        backend: Backend providing discovery and execution.
        action: One of build, run, or test.
        selector: Example or series selector.
        arguments: Literal arguments forwarded to the run action.
        io: Output and progress sinks.

    Returns:
        Exit code from the failing step or the requested action.

    Raises:
        SetupRequired: Setup is missing and the backend cannot prepare it.
        BackendError: Preparation left the prerequisites unready.
    """
    io.phase("Check", "Checking workspace")
    await backend.acquire(selector, io.emit, on_phase=lambda message: io.phase("Download", message))
    io.phase("Check", "Checking dependencies")
    with backend.operation():
        await backend.validate_action(action, selector)
        readiness = await backend.check_ready(selector)
        prepared = not readiness.ready
        if prepared:
            if not readiness.can_prepare:
                raise SetupRequired(readiness)
            io.phase("Build", "Preparing dependencies")
            code = await backend.prepare(io.emit, selector, on_phase=lambda message: io.phase("Build", message))
            if code:
                return code
            readiness = await backend.check_ready(selector)
            if not readiness.ready:
                raise BackendError(readiness.details or readiness.message)
        example_id = selector.partition(":")[0]
        runnable = example_id in readiness.runnable_examples
        if action == "build" and prepared and runnable:
            return 0
        if action == "build" or action == "run" and not runnable:
            target = selector if action == "build" else example_id
            io.phase("Build", f"Building {target}")
            code = await backend.execute("build", target, io.emit)
            if code or action == "build":
                return code
    io.phase(action.capitalize(), f"{action.capitalize()} {selector}")
    if action == "run":
        return await backend.run(selector, arguments, io.run_emit or io.emit)
    return await backend.execute(action, selector, io.emit)


def execute_request(request: ExampleRequest, *, worker_path: Path, request_path: Path) -> int:
    """Execute one example request in the selected interpreter.

    Developer actions restart the worker in the developer environment of the checkout when this process does not
    run there. Domain modules load only here, so frontends import this module without the examples toolchain.

    Args:
        request: Validated example request.
        worker_path: Request worker that runs this process, for a developer-environment restart.
        request_path: Request file of this process, for a developer-environment restart.

    Returns:
        Process exit code.
    """  # noqa: DOC501
    from .build import (
        _build_example,
        _build_examples,
        _check_developer,
        _check_installed,
        _create_developer_environment,
        _developer_dependency_config,
        _developer_environment_is_active,
        _enter_developer_environment,
        _find_runnable_examples,
        _read_developer_build,
    )
    from .catalog import (
        _build_catalog,
        _expand_series_selectors,
        _format_examples_table,
        _select_examples,
        _select_run_example,
        _select_tests,
        _serialize_listing,
        _serialize_requirements,
    )
    from .contract import SYSTEM_REQUIREMENTS
    from .dependencies import (
        _PACKAGE_VERSIONS,
        _dependency_build_command,
        _prepare_dependencies,
        _render_dependency_build_command,
    )
    from .execution import _run_selected, _test_selected
    from .manifest import (
        _DependencyConfig,
        _Example,
        _load_collection,
        _load_system_requirements,
        _parse_python_packages,
        _platform_unavailable_reason,
        _supported_examples,
        _validate_build_root,
        _validate_python_version,
    )
    from .models import _DependencyBuildRequiredError, _RuntimeContext
    from .output import _BUILD_OUTPUT, BuildOutput, _JUnitReport
    from .process import _restart_in_environment
    from .targets import expand_targets

    operation = request.operation
    repository_root = Path(request.source_root).expanduser().resolve()
    request = replace(request, source_root=str(repository_root))
    single = request.standalone
    examples_dir = repository_root if single else repository_root / "source/examples"
    build_root = Path(request.build_root or repository_root / "_build/examples").resolve()
    environment_mode = request.environment or "installed"
    selected = ()
    resources = contextlib.ExitStack()
    metadata_token = _PACKAGE_VERSIONS.set({})
    try:
        dependency_config = _DependencyConfig(
            _parse_python_packages(list(request.python_overrides)), request.allow_incompatible_dependencies
        )
        if operation == "check":
            if not single:
                _validate_build_root(build_root, examples_dir)
            if request.environment == "installed":
                return _check_installed(request, examples_dir, build_root, dependency_config)
            return _check_developer(
                request,
                repository_root,
                build_root,
                dependency_config,
                resources,
                worker_path=worker_path,
                request_path=request_path,
            )
        if operation == "catalog":
            catalog = _build_catalog(examples_dir, Path(request.library_catalog))
            output_path = Path(request.catalog_output)
            output_path.parent.mkdir(parents=True, exist_ok=True)
            output_path.write_text(json.dumps(catalog, indent=2, sort_keys=True) + "\n", encoding="utf-8")
            return 0
        if operation == "list" and request.output_format == "table":
            examples, _ = _load_collection(
                examples_dir,
                validate_package_union=False,
                allow_partial_series=request.allow_partial_series,
                standalone=single,
            )
            print(_format_examples_table(examples))
            return 0
        if operation == "requirements":
            document = _serialize_requirements(
                examples_dir,
                list(request.selectors),
                allow_partial_series=request.allow_partial_series,
                action=request.requirements_action,
                dependency_config=dependency_config,
                standalone=single,
            )
            print(json.dumps(document, sort_keys=True))
            return 0
        if operation in {"list", "packaging"}:
            document = _serialize_listing(
                examples_dir,
                allow_partial_series=request.allow_partial_series,
                packaging=operation == "packaging",
                standalone=single,
            )
            print(json.dumps(document, sort_keys=True))
            return 0

        output = resources.enter_context(
            BuildOutput(build_root / "logs", request.output_mode or "auto", show_steps=operation == "build")
        )
        resources.callback(_BUILD_OUTPUT.reset, _BUILD_OUTPUT.set(output))
        output.stage("Check example environment")
        source_checkout = (repository_root / ".git").exists() and (
            repository_root / "source/libraries/tools/build.py"
        ).is_file()
        environment_mode = request.environment or ("dev" if source_checkout else "installed")
        if request.active_python_dependencies and environment_mode != "installed":
            raise ExampleError("--active-python-dependencies requires --installed")
        developer_build = None
        cmake = request.cmake or os.environ.get("CMAKE_COMMAND", "cmake")
        tools = (request.generator, request.generator_platform, request.generator_toolset, request.make_program)
        if environment_mode == "dev":
            if not source_checkout:
                raise ExampleError("--dev requires an Isaac Sim source checkout")
            _, validate_sources = _enter_developer_environment(repository_root, request.config, resources)
            developer_build = _read_developer_build(repository_root, request.config, validate_sources=validate_sources)
            if not _developer_environment_is_active(developer_build):
                output.stage(
                    f"Examples environment: developer ({developer_build.library_build_dir})"
                    if output.mode == "verbose"
                    else "Selecting developer environment"
                )
                environment = _create_developer_environment(developer_build)
                output.finish()
                return _restart_in_environment(developer_build.python, environment, worker_path, request_path)
            cmake = str(developer_build.cmake)
            defaults = (
                developer_build.generator,
                developer_build.generator_platform,
                developer_build.generator_toolset,
                developer_build.make_program,
            )
            tools = tuple(tool or default for tool, default in zip(tools, defaults, strict=True))
        else:
            output.stage("Using installed environment")
        requirements_path = repository_root / SYSTEM_REQUIREMENTS
        if single:
            requirements_path = Path(__file__).resolve().with_name("system_requirements.toml")
            if not requirements_path.is_file():
                requirements_path = Path(__file__).resolve().parents[3] / SYSTEM_REQUIREMENTS
        system_requirements = _load_system_requirements(requirements_path)
        _validate_python_version(system_requirements)
        active = request.active_python_dependencies
        examples, series = _load_collection(
            examples_dir,
            validate_package_union=not active,
            allow_partial_series=request.allow_partial_series,
            python_overrides=dependency_config.python_overrides,
            standalone=single,
        )
        if environment_mode == "dev":
            dependency_config = _developer_dependency_config(
                repository_root, dependency_config, _supported_examples(examples)
            )
        if not single:
            _validate_build_root(build_root, examples_dir)
        if operation == "build":
            selected = _select_examples(examples, _expand_series_selectors(series, list(request.selectors)))
            for example in selected:
                if reason := _platform_unavailable_reason(example, examples):
                    print(f"Build {example.id}: skipped ({reason})")
        elif operation == "run":
            selected = (_select_run_example(examples, request.selectors[0], examples_dir),)
            if reason := _platform_unavailable_reason(selected[0], examples):
                raise ExampleError(f"Example {selected[0].id}: {reason}")
        else:
            request = replace(request, selectors=tuple(_expand_series_selectors(series, list(request.selectors))))
            tests = _select_tests(examples, list(request.selectors))
            selected = tuple({example.id: example for example, _ in tests}.values())
        selected = _supported_examples(selected, examples)
        targets = expand_targets(examples, selected)
        dependency_examples = targets if active else _supported_examples(examples)
        # All-unsupported test selections only need their skip report, not shared dependencies.
        if operation == "test" and not selected:
            runtime = _RuntimeContext({}, None)
        else:
            runtime = _prepare_dependencies(
                request,
                dependency_examples,
                build_root,
                dependency_config,
                resources,
                selected_examples=targets,
            )
        runtime = replace(runtime, targets=examples)
        compile_jobs = request.compile_jobs or (1 if request.build_jobs > 1 else None)
        build_example = functools.partial(
            _build_example,
            runtime=runtime,
            system_requirements=system_requirements,
            build_root=build_root,
            cmake=cmake,
            config=request.config,
            generator=tools[0],
            generator_platform=tools[1],
            generator_toolset=tools[2],
            make_program=tools[3],
            developer_build=developer_build,
            compile_jobs=compile_jobs,
        )
        sdk_digest = developer_build.artifact_digest if developer_build is not None else None

        def current_builds(chosen: tuple[_Example, ...]) -> list[str]:
            return _find_runnable_examples(
                dependency_examples,
                build_root,
                request.config,
                sdk_digest,
                selected_examples=chosen,
                active_python_dependencies=active,
                dependency_config=dependency_config,
            )

        if operation == "build":
            _build_examples(targets, build_example, request.build_jobs, repository_root=repository_root)
            output.built(selected[0].id if len(selected) == 1 else f"{len(selected)} examples")
            return 0
        if operation == "run":
            return _run_selected(
                request, selected[0], examples_dir, build_root, runtime, build_example, current_builds, targets=targets
            )
        report = _JUnitReport(Path(request.junit_output).resolve() if request.junit_output else None)
        return _test_selected(request, examples, tests, build_root, runtime, report, build_example, current_builds)
    except (ExampleError, OSError) as error:
        output = _BUILD_OUTPUT.get()
        reported = output is not None and output.fail(f"Error: {error}")
        if output is not None:
            output.finish()
        if not reported:
            print(f"Error: {error}", file=sys.stderr)
        if isinstance(error, _DependencyBuildRequiredError):
            command = _dependency_build_command(request, environment_mode, selected)
            prompt = "Run in PowerShell" if os.name == "nt" else "Run"
            print(f"{prompt}: {_render_dependency_build_command(command)}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        _PACKAGE_VERSIONS.reset(metadata_token)
        resources.close()
