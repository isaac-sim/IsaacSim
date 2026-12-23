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


"""Run and test examples and write JUnit reports."""

from __future__ import annotations

import concurrent.futures
import os
import shutil
import subprocess
import sys
import tempfile
import threading
from collections.abc import Callable
from contextvars import copy_context
from pathlib import Path

from .build import (
    _build_examples,
    _cpp_consumer,
    _create_run_command,
    _create_runtime_environment,
    _python_roots,
)
from .dependencies import _wrap_cpp_dependency_command
from .manifest import _Example, _group_path, _platform_unavailable_reason, _TestConfiguration
from .models import (
    PROCESS_TERMINATION_TIMEOUT_SECONDS,
    ExampleError,
    ExampleRequest,
    ProcessStillExitingError,
    _RuntimeContext,
)
from .output import _BUILD_OUTPUT, _BufferedOutput, _JUnitReport
from .process import (
    _TESTS_CANCELLED,
    _has_gpu,
    _render_command,
    _run_captured,
)
from .targets import expand_targets


def prepare_nsys_command(
    command: list[str],
    environment: dict[str, str],
    *,
    scope: str,
    output: Path,
    options: tuple[str, ...] = (),
) -> tuple[list[str], Path]:
    """Wrap a workload command and configure its owned child environment.

    Args:
        command: Workload executable and arguments.
        environment: Prepared child environment, updated for measured-phase capture.
        scope: ``benchmark`` for the measured NVTX range, or ``full`` for the process.
        output: Report prefix or path, resolved against the caller's working directory.
        options: Additional ``NAME=VALUE`` options for ``nsys profile``.

    Returns:
        Profiler command and absolute report path. Process ownership stays with the runner.

    Raises:
        FileNotFoundError: The nsys executable is not on PATH.
        FileExistsError: The report already exists.
    """
    executable = shutil.which("nsys", path=environment.get("PATH", os.defpath))
    if executable is None:
        raise FileNotFoundError(
            "nsys is not on PATH. Run through isaacsim-cli.sh or isaacsim-cli.bat, or run without profiling."
        )
    output = output.expanduser().resolve()
    report = output if output.suffix == ".nsys-rep" else Path(f"{output}.nsys-rep")
    if report.exists():
        raise FileExistsError(f"Nsight report already exists: {report}. Choose another report output path.")
    report.parent.mkdir(parents=True, exist_ok=True)
    profile = [str(Path(executable).absolute()), "profile", f"--output={report}"]
    if not any(option.startswith("trace=") for option in options):
        profile.append("--trace=nvtx,cuda")
    if scope == "benchmark":
        profile += [
            "--capture-range=nvtx",
            "--nvtx-capture=MEASURE@isaacsim.performance.benchmarking",
            "--capture-range-end=stop",
        ]
        # The collector uses an ordinary NVTX string, not a registered string.
        environment["NSYS_NVTX_PROFILER_REGISTER_ONLY"] = "0"
    return [*profile, *(f"--{option}" for option in options), *command], report


def _run_example(
    example: _Example,
    build_dir: Path,
    arguments: tuple[str, ...],
    runtime: _RuntimeContext = _RuntimeContext({}, None),
    *,
    nsys_scope: str | None = None,
    nsys_output: Path | None = None,
    nsys_options: tuple[str, ...] = (),
) -> int:
    """Run one example interactively.

    Args:
        example: Example to run.
        build_dir: Example's isolated build directory.
        arguments: Additional command-line arguments.
        runtime: Shared external dependency environment.
        nsys_scope: Nsight capture scope, or None to run without profiling.
        nsys_output: Nsight report output path.
        nsys_options: Additional Nsight command-line options.

    Returns:
        Example process exit code.

    Raises:
        ExampleError: Nsight reports success but produces no report.
    """
    environment = _create_runtime_environment(
        example,
        build_dir,
        runtime.python_dependencies.get(example.id),
        python_roots=_python_roots(example, runtime.targets),
    )
    command = _create_run_command(example, build_dir, example.run.arguments + arguments, environment=environment)
    report = None
    if nsys_scope is not None:
        if nsys_output is None:
            build_dir.mkdir(parents=True, exist_ok=True)
            nsys_output = Path(tempfile.mkdtemp(prefix="nsys-", dir=build_dir)) / "report"
        command, report = prepare_nsys_command(
            command,
            environment,
            scope=nsys_scope,
            output=nsys_output,
            options=nsys_options,
        )
    command = _wrap_cpp_dependency_command(
        _cpp_consumer(example, runtime.targets), runtime.cpp_dependencies, command, environment
    )
    output = _BUILD_OUTPUT.get()
    if output is None or output.mode == "verbose":
        print(
            f"Run {example.id}: {_render_command(command)}",
            file=sys.stdout if output is None else sys.stderr,
            flush=True,
        )
    process = subprocess.Popen(command, cwd=example.root, env=environment)
    try:
        status = process.wait()
        if report is not None and status == 0:
            if not report.is_file():
                raise ExampleError(
                    "Nsight produced no report. For workloads without MEASURE NVTX, choose full capture scope."
                )
            print(f"Nsight report: {report}")
        return status
    except KeyboardInterrupt:
        try:
            process.wait(timeout=PROCESS_TERMINATION_TIMEOUT_SECONDS)
        except (KeyboardInterrupt, subprocess.TimeoutExpired):
            process.terminate()
            try:
                process.wait(timeout=PROCESS_TERMINATION_TIMEOUT_SECONDS)
            except (KeyboardInterrupt, subprocess.TimeoutExpired):
                process.kill()
                while True:
                    try:
                        process.wait()
                        break
                    except KeyboardInterrupt:
                        continue
        return 130


def _test_example(
    example: _Example,
    test: _TestConfiguration,
    build_dir: Path,
    runtime: _RuntimeContext = _RuntimeContext({}, None),
    output: _BufferedOutput | None = None,
) -> None:
    """Run and validate one named example test.

    Args:
        example: Example under test.
        test: Named test configuration.
        build_dir: Example's isolated build directory.
        runtime: Shared external dependency environment.
        output: Console buffer, or None to print directly.

    Raises:
        ExampleError: The test times out, exits with an unexpected code, or lacks expected output.
    """
    emit = print if output is None else output.print
    arguments = example.run.arguments if test.arguments is None else test.arguments
    environment = _create_runtime_environment(
        example,
        build_dir,
        runtime.python_dependencies.get(example.id),
        test.environment,
        python_roots=_python_roots(example, runtime.targets),
    )
    command = _wrap_cpp_dependency_command(
        _cpp_consumer(example, runtime.targets),
        runtime.cpp_dependencies,
        _create_run_command(
            example,
            build_dir,
            arguments,
            python_path=test.path,
            environment=environment,
        ),
        environment,
    )
    emit(f"Test {example.id}:{test.name}: {_render_command(command)}")
    result = _run_captured(command, example.root, environment, test.timeout_seconds)
    if result.stdout:
        emit(result.stdout, end="" if result.stdout.endswith("\n") else "\n")
    if result.stderr:
        emit(
            result.stderr,
            file=sys.stderr,
            end="" if result.stderr.endswith("\n") else "\n",
        )
    if result.timed_out:
        raise ExampleError(f"Test {example.id}:{test.name} timed out after {test.timeout_seconds} seconds")
    if result.returncode != test.expected_exit_code:
        raise ExampleError(
            f"Test {example.id}:{test.name} exited with {result.returncode}, expected {test.expected_exit_code}"
        )
    for expected in test.stdout_contains:
        if expected not in result.stdout:
            raise ExampleError(f"Test {example.id}:{test.name} stdout does not contain: {expected}")
    for expected in test.stderr_contains:
        if expected not in result.stderr:
            raise ExampleError(f"Test {example.id}:{test.name} stderr does not contain: {expected}")
    emit(f"Test {example.id}:{test.name}: passed")


def _no_current_build_error(example_id: str) -> ExampleError:
    """Create the error for an example without a current successful build."""
    return ExampleError(f"Example {example_id} has no current successful build; run the build command first")


def _selected_renderer(arguments: tuple[str, ...]) -> str | None:
    """Return the last explicit backend or renderer choice."""
    renderer = None
    for index, argument in enumerate(arguments):
        flag, equals, value = argument.partition("=")
        if flag in {"--backend", "--renderer"}:
            if equals:
                renderer = value
            elif index + 1 < len(arguments):
                renderer = arguments[index + 1]
    return renderer


def _uses_full_rtx(example: _Example, test: _TestConfiguration) -> bool:
    """Decide whether a test may render with ``full.rtx`` and so needs the one-at-a-time OVRTX lane.

    A test uses ``full.rtx`` when its example depends on the ``ovrtx`` package, or when its arguments select
    ``full.rtx`` with ``--backend`` or ``--renderer`` or name it as a bare argument. A test whose arguments select
    ``lite.gl`` does not. Otherwise it uses ``full.rtx`` when its example requires a GPU, declares the
    ``isaacsim_rendering_full_rtx`` module, or declares a ``full-rtx`` extra of a module. The test's environment
    variables are not considered.
    """
    requirements = example.requirements
    if any(package.name == "ovrtx" for package in requirements.python_packages):
        return True
    arguments = example.run.arguments if test.arguments is None else test.arguments
    renderer = _selected_renderer(arguments)
    if renderer == "full.rtx" or "full.rtx" in arguments:
        return True
    if renderer == "lite.gl":
        return False
    # An example can import OVRTX only if it declares it, because the runner installs only declared dependencies.
    return "gpu" in requirements.system or any(
        module.name == "isaacsim_rendering_full_rtx" or "full-rtx" in module.extras for module in requirements.modules
    )


def _run_test(
    example: _Example,
    test: _TestConfiguration,
    build_directories: dict[str, Path],
    report: _JUnitReport,
    runtime: _RuntimeContext,
    output: _BufferedOutput | None = None,
) -> str | None:
    """Run and report one test.

    Args:
        example: Example under test.
        test: Named test configuration.
        build_directories: Isolated build directories indexed by example ID.
        report: JUnit report receiving the result.
        runtime: Shared external dependency environment.
        output: Console buffer, or None to print directly.

    Returns:
        Failed example:test identifier, or None on success.

    Raises:
        ExampleError: The example has no current successful build.
        ProcessStillExitingError: The test's process is still exiting after forced termination.
    """  # noqa: DOC501
    emit = print if output is None else output.print
    try:
        with report.case(example.id, test.name, output):
            if example.id not in build_directories:
                raise _no_current_build_error(example.id)
            _test_example(example, test, build_directories[example.id], runtime, output)
    except ProcessStillExitingError:
        # The process may still hold the GPU or the example's directories, so no later test may start.
        raise
    except (ExampleError, OSError) as error:
        # Report every failing test rather than stopping at the first, so one run tells the whole
        # story instead of revealing the next failure only once the previous one is fixed.
        emit(f"Error: {error}", file=sys.stderr)
        return f"{example.id}:{test.name}"
    return None


def _run_tests(
    tests: tuple[tuple[_Example, _TestConfiguration], ...],
    build_directories: dict[str, Path],
    report: _JUnitReport,
    runtime: _RuntimeContext,
    jobs: int,
) -> list[str]:
    """Run the tests, overlapping them in two lanes when ``jobs`` exceeds one.

    With one job every test runs in order on one owner thread. With more, tests that may render with ``full.rtx``
    run strictly one at a time on their own thread. Every other test, including those that render with the
    ``lite.gl`` renderer, runs on up to ``jobs`` threads alongside that lane. The tests of one example never overlap and
    keep their order within a lane. An interruption, an unexpected error in any test, or a test process that is still
    exiting after forced termination stops the run: running tests are terminated, queued tests are dropped, and the
    error propagates.

    Args:
        tests: Selected examples and test configurations in order.
        build_directories: Isolated build directories indexed by example ID.
        report: JUnit report receiving the results.
        runtime: Shared external dependency environment.
        jobs: Maximum number of non-OVRTX workers.

    Returns:
        Failed example:test identifiers in selection order.

    Raises:
        KeyboardInterrupt: The run is interrupted while waiting for its workers to shut down.
    """
    ovrtx_groups: dict[str, list[tuple[_Example, _TestConfiguration]]] = {}
    other_groups: dict[str, list[tuple[_Example, _TestConfiguration]]] = {}
    if jobs == 1:
        other_groups[""] = list(tests)
    else:
        for example, test in tests:
            lane = ovrtx_groups if _uses_full_rtx(example, test) else other_groups
            lane.setdefault(example.id, []).append((example, test))
    example_locks = {example.id: threading.Lock() for example, _ in tests}

    # A worker registers itself, so one whose submission was interrupted before its future was recorded is still awaited.
    workers_done: list[threading.Event] = []
    stopped = threading.Event()

    def run_group(group: list[tuple[_Example, _TestConfiguration]]) -> list[str]:
        """Run one example's tests of one lane in order."""
        done = threading.Event()
        workers_done.append(done)
        failed: list[str] = []
        try:
            for example, test in group:
                output = _BufferedOutput() if jobs > 1 else None
                try:
                    # An example whose tests span both lanes still runs one test at a time. A test that waited
                    # for the lock re-checks cancellation, so it cannot spawn after the run was stopped.
                    with example_locks[example.id]:
                        if stopped.is_set() or _TESTS_CANCELLED.is_set():
                            break
                        name = _run_test(example, test, build_directories, report, runtime, output)
                finally:
                    if output is not None:
                        output.flush()
                if name is not None:
                    failed.append(name)
        finally:
            done.set()
        return failed

    ovrtx_lane = concurrent.futures.ThreadPoolExecutor(max_workers=1)
    pool = concurrent.futures.ThreadPoolExecutor(max_workers=jobs)
    futures: list[concurrent.futures.Future[list[str]]] = []
    completed = False
    try:
        for group in ovrtx_groups.values():
            futures.append(ovrtx_lane.submit(copy_context().run, run_group, group))
        for group in other_groups.values():
            futures.append(pool.submit(copy_context().run, run_group, group))
        failed_names: set[str] = set()
        # Take results as they complete, so the first unexpected error is seen without waiting for slower groups.
        for future in concurrent.futures.as_completed(futures):
            failed_names.update(future.result())
        completed = True
    finally:
        interrupted = False
        while True:
            try:
                if not completed or interrupted:
                    # A late worker must still see cancellation after the shared event is cleared.
                    stopped.set()
                    # Test children have their own sessions; their owner threads must end them.
                    _TESTS_CANCELLED.set()
                # Wait before joining threads: an interrupted join can make a live thread appear stopped.
                for done in list(workers_done):
                    done.wait()
                ovrtx_lane.shutdown(wait=True, cancel_futures=True)
                pool.shutdown(wait=True, cancel_futures=True)
                break
            except KeyboardInterrupt:
                interrupted = True
        _TESTS_CANCELLED.clear()
        if interrupted:
            raise KeyboardInterrupt
    return [f"{example.id}:{test.name}" for example, test in tests if f"{example.id}:{test.name}" in failed_names]


def _run_selected(
    request: ExampleRequest,
    example: _Example,
    examples_dir: Path,
    build_root: Path,
    runtime: _RuntimeContext,
    build_example: Callable[[_Example], Path],
    current_builds: Callable[[tuple[_Example, ...]], list[str]],
    *,
    targets: tuple[_Example, ...],
) -> int:
    """Build the example unless ``no_build`` is set, then run it with the request arguments.

    Args:
        request: Run request.
        example: Selected example.
        examples_dir: Examples directory of the checkout or workspace.
        build_root: Shared example build directory.
        runtime: Prepared external dependency environment.
        build_example: Builds one example with the request toolchain.
        current_builds: Returns the IDs of the given examples with a current successful build.
        targets: Selected example and its dependency closure.

    Returns:
        Example process exit code.

    Raises:
        ExampleError: Measured capture targets a non-benchmark, or the build is not current.
    """  # noqa: DOC501
    if request.nsys_scope == "benchmark" and _group_path(example.root, examples_dir)[0] != "benchmarks":
        raise ExampleError("Measured capture requires a benchmark; choose full scope for other examples.")
    if not request.no_build:
        _build_examples(targets, build_example, 1, repository_root=Path(request.source_root))
    else:
        current = set(current_builds(targets))
        for target in targets:
            if target.id not in current:
                raise _no_current_build_error(target.id)
    output = _BUILD_OUTPUT.get()
    if request.no_build:
        output.finish()
    else:
        output.built(example.id, running=True)
    return _run_example(
        example,
        build_root / example.id,
        request.arguments,
        runtime,
        nsys_scope=request.nsys_scope,
        nsys_output=None if request.nsys_output is None else Path(request.nsys_output),
        nsys_options=request.nsys_options,
    )


def _test_selected(
    request: ExampleRequest,
    examples: tuple[_Example, ...],
    tests: tuple[tuple[_Example, _TestConfiguration], ...],
    build_root: Path,
    runtime: _RuntimeContext,
    report: _JUnitReport,
    build_example: Callable[[_Example], Path],
    current_builds: Callable[[tuple[_Example, ...]], list[str]],
) -> int:
    """Build the examples of the tests unless ``no_build`` is set, then run the tests and report every failure.

    Tests skip on unsupported platforms or without their required GPU, even when selected by name.

    Args:
        request: Test request with series selectors expanded.
        examples: Every example in the collection.
        tests: Selected tests.
        build_root: Shared example build directory.
        runtime: Prepared external dependency environment.
        report: JUnit report of build and test results.
        build_example: Builds one example with the request toolchain.
        current_builds: Returns the IDs of the given examples with a current successful build.

    Returns:
        Zero when every test passes, or one.
    """
    runnable = []
    for example, test in tests:
        if reason := _platform_unavailable_reason(example, examples):
            print(f"Test {example.id}:{test.name}: skipped ({reason})")
            report.skip(example.id, test.name, reason)
        elif (
            any("gpu" in item.requirements.system for item in expand_targets(examples, (example,)))
            or _selected_renderer(example.run.arguments if test.arguments is None else test.arguments) == "full.rtx"
        ) and not _has_gpu():
            print(f"Test {example.id}:{test.name}: skipped (requires a GPU)")
            report.skip(example.id, test.name, "Requires a GPU")
        else:
            runnable.append((example, test))
    tested_ids = {example.id for example, _ in runnable}
    build_examples = expand_targets(examples, tuple(example for example in examples if example.id in tested_ids))
    if not runnable:
        build_directories = {}
    elif request.no_build:
        current = set(current_builds(build_examples))
        build_directories = {example.id: build_root / example.id for example in build_examples if example.id in current}
    else:
        build_directories = _build_examples(
            build_examples, build_example, request.build_jobs, report, repository_root=Path(request.source_root)
        )
    _BUILD_OUTPUT.get().finish()
    selected_ids = {selector.partition(":")[0] for selector in request.selectors} or {item.id for item in examples}
    for example in examples:
        if example.id in selected_ids and not example.tests:
            print(f"Test {example.id}: skipped (no test configurations)")
            report.skip(example.id, "unconfigured", "No test configurations")
    if request.prepare_only:
        return 0
    failed_tests = _run_tests(tuple(runnable), build_directories, report, runtime, request.test_jobs)
    if failed_tests:
        print(f"Error: {len(failed_tests)} of {len(runnable)} tests failed: {', '.join(failed_tests)}")
        return 1
    return 0
