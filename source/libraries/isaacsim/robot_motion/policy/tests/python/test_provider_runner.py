# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Validate provider environments, their selections, and copied or symlinked runner resources."""

from __future__ import annotations

import concurrent.futures
import os
import runpy
import shutil
import subprocess
import sys
import tomllib
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path
from typing import Any
from unittest.mock import Mock, call, patch

import pytest
import warp as wp
from isaacsim_test import resolve_resource_path

_CPU_RUNTIMES = {"base": None, "warp-nn": "policy", "torch": "policy-torch", "onnxruntime": "policy-onnx"}
_CUDA_RUNTIMES = {"onnxruntime-cuda": "policy-onnx-cuda", "torch-cuda": "policy-torch"}


def _runner_path() -> Path:
    return Path(resolve_resource_path("tests/run_isolated_providers.py")).resolve()


@contextmanager
def _replaced_test_steps(namespace: dict[str, Any], exit_status: int = 0) -> Iterator[tuple[Mock, Mock]]:
    """Replace what the test step of an environment starts: isolation checks, ONNX Runtime, rollouts, and pytest."""
    with (
        patch.dict(namespace["run_tests"].__globals__, {"check_isolation": Mock()}),
        patch.dict(sys.modules, {"onnxruntime": Mock()}),
        patch.object(namespace["subprocess"], "run") as run,
        patch.object(pytest, "main", return_value=exit_status) as library_tests,
    ):
        yield run, library_tests


def _prepared_commands(
    directory: Path, cuda_runtimes: tuple[dict[str, str], dict[str, str]], **rollouts: Path
) -> list[list[str]]:
    """Prepare the CPU and the given CUDA environments with every subprocess replaced, and return the commands."""
    namespace = runpy.run_path(str(_runner_path()))
    prepare = namespace["prepare_and_test"]
    with (
        patch.dict(prepare.__globals__, {"select_cuda_runtimes": Mock(return_value=cuda_runtimes)}),
        patch.object(namespace["importlib"].metadata, "distributions", return_value=[]),
        patch.object(namespace["subprocess"], "run") as run,
    ):
        prepare(directory, None, **rollouts)
    return [step.args[0] for step in run.call_args_list]


def _environment(directory: Path) -> str:
    """Return the name of the environment that owns a temporary environment directory."""
    return directory.name.rsplit("-", 1)[0]


def test_runner_resource_resolves_from_copied_tests(tmp_path: Path) -> None:
    staged = tmp_path / "staged" / "tests" / "test_provider_runner.py"
    staged.parent.mkdir(parents=True)
    shutil.copyfile(__file__, staged)
    namespace = runpy.run_path(str(staged))
    assert namespace["_runner_path"]() == _runner_path()


def test_cuda_environments_add_a_cuda_build_of_each_optional_provider() -> None:
    namespace = runpy.run_path(str(_runner_path()))
    assert namespace["RUNTIMES"] == _CPU_RUNTIMES
    assert namespace["CUDA_RUNTIMES"] == _CUDA_RUNTIMES
    project = tomllib.loads((_runner_path().parents[2] / "pyproject.toml").read_text(encoding="utf-8"))["project"]
    assert set(_CUDA_RUNTIMES.values()) <= set(project["optional-dependencies"])
    # The CUDA wheel provides the same module as the CPU wheel, so isolation checks the same provider.
    modules = namespace["MODULES"]
    assert {runtime: modules[runtime] for runtime in _CUDA_RUNTIMES} == {
        "onnxruntime-cuda": modules["onnxruntime"],
        "torch-cuda": modules["torch"],
    }


@pytest.mark.parametrize("runtime", _CUDA_RUNTIMES)
def test_cuda_environment_exposes_only_its_own_provider(runtime: str) -> None:
    namespace = runpy.run_path(str(_runner_path()))
    check_isolation = namespace["check_isolation"]
    modules = namespace["MODULES"]
    find_spec = patch.object(namespace["importlib"].util, "find_spec")
    with find_spec as found, patch.dict(sys.modules, dict.fromkeys(modules.values())):
        found.side_effect = lambda name: object() if name == modules[runtime] else None
        check_isolation(runtime)
        found.side_effect = lambda name: object()
        with pytest.raises(RuntimeError, match="unexpected provider availability"):
            check_isolation(runtime)


@pytest.mark.parametrize("runtime", [*_CPU_RUNTIMES, *_CUDA_RUNTIMES])
def test_provider_runner_selects_library_contracts(runtime: str) -> None:
    namespace = runpy.run_path(str(_runner_path()))
    with _replaced_test_steps(namespace) as (run, library_tests):
        assert namespace["run_tests"](runtime, None) == 0
    run.assert_not_called()
    library_tests.assert_called_once()
    expected_file = {
        "base": "test_policy.py",
        "warp-nn": "test_onnx_models.py",
        "onnxruntime": "test_onnx_models.py",
        "onnxruntime-cuda": "test_onnx_models.py",
        "torch": "test_model.py",
        "torch-cuda": "test_model.py",
    }[runtime]
    arguments = library_tests.call_args.args[0]
    selected = [Path(value.partition("::")[0]) for value in arguments if value.partition("::")[0].endswith(".py")]
    assert [path.name for path in selected] == [expected_file]
    assert all(path.is_file() for path in selected)
    assert all(path.parent.name == "python" for path in selected)


def _collect(selection: list[str]) -> set[str]:
    """Return the IDs of the tests that pytest selects, collected in a separate process."""
    result = subprocess.run(
        [sys.executable, "-m", "pytest", "--collect-only", "-q", "-p", "no:cacheprovider", *selection],
        env={**os.environ, "PYTHONDONTWRITEBYTECODE": "1", "PYTEST_ADDOPTS": ""},
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode in (pytest.ExitCode.OK, pytest.ExitCode.NO_TESTS_COLLECTED), result.stdout + result.stderr
    return {line.partition("::")[2] for line in result.stdout.splitlines() if ".py::" in line}


def test_environments_select_each_provider_test_once() -> None:
    namespace = runpy.run_path(str(_runner_path()))
    selections = {}
    for runtime in (*namespace["RUNTIMES"], *namespace["CUDA_RUNTIMES"]):
        with _replaced_test_steps(namespace) as (_, library_tests):
            namespace["run_tests"](runtime, None)
        path, flag, expression = library_tests.call_args.args[0][:3]
        assert flag == "-k"
        selections[runtime] = [path, flag, expression]
    files = sorted({selection[0] for selection in selections.values()})
    with concurrent.futures.ThreadPoolExecutor(len(files) + len(selections)) as pool:
        every = dict(zip(files, pool.map(_collect, ([path] for path in files)), strict=True))
        selected = dict(zip(selections, pool.map(_collect, selections.values()), strict=True))
    for path, tests in every.items():
        runs = {runtime: selected[runtime] for runtime, selection in selections.items() if selection[0] == path}
        # An environment that selects nothing ends with pytest's "no tests collected" failure.
        assert all(runs.values()), runs
        chosen = set().union(*runs.values())
        assert sum(map(len, runs.values())) == len(chosen), f"A test of {path} runs in two environments: {runs}"
        # A CUDA test skips on a host without CUDA, which fails an environment that runs on every host.
        everywhere = set().union(*(runs[runtime] for runtime in runs if runtime in namespace["RUNTIMES"]))
        assert not any("cuda" in test.lower() for test in everywhere), everywhere
        # Only the library suite runs what no environment selects, and it skips a test that needs a provider
        # other than Warp-NN. So only CUDA tests are left to it and, in a file whose provider has a CUDA
        # environment, only those that name Warp-NN.
        unselected = {test.lower() for test in tests - chosen}
        assert all("cuda" in test for test in unselected), unselected
        if any(runtime in namespace["CUDA_RUNTIMES"] for runtime in runs):
            assert all("warp" in test for test in unselected), unselected


@pytest.mark.parametrize(
    ("device", "system", "machine", "scheduled"),
    [
        (True, "linux", "x86_64", ["onnxruntime-cuda", "torch-cuda"]),
        (True, "linux", "aarch64", ["onnxruntime-cuda"]),
        (True, "win32", "AMD64", ["onnxruntime-cuda"]),
        (False, "linux", "x86_64", []),
        (False, "win32", "AMD64", []),
    ],
)
def test_cuda_environments_run_only_where_their_cuda_build_can_execute(
    device: bool, system: str, machine: str, scheduled: list[str]
) -> None:
    namespace = runpy.run_path(str(_runner_path()))
    select = namespace["select_cuda_runtimes"]
    with (
        patch.dict(select.__globals__, {"has_cuda_device": Mock(return_value=device)}),
        patch.object(sys, "platform", system),
        patch.object(namespace["platform"], "machine", return_value=machine),
    ):
        runtimes, reasons = select()
    assert runtimes == {runtime: _CUDA_RUNTIMES[runtime] for runtime in scheduled}
    # An environment that does not run always says why.
    assert sorted([*runtimes, *reasons]) == sorted(_CUDA_RUNTIMES)
    for runtime, reason in reasons.items():
        assert ("CUDA device" in reason) == (not device), runtime
        assert ("Linux x86_64" in reason) == device, runtime


@pytest.mark.parametrize("device", [True, False])
def test_cuda_environments_require_the_device_whose_absence_skips_cuda_tests(device: bool) -> None:
    namespace = runpy.run_path(str(_runner_path()))
    with patch.object(wp, "is_cuda_available", return_value=device):
        assert namespace["has_cuda_device"]() is device


def test_preparation_runs_the_selected_cuda_environments_and_reports_the_others(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    selected = ({"onnxruntime-cuda": "policy-onnx-cuda"}, {"torch-cuda": "its wheel is not a CUDA build here."})
    commands = _prepared_commands(tmp_path, selected)
    tested = [command[command.index("--runtime") + 1] for command in commands if "--runtime" in command]
    assert sorted(tested) == sorted([*_CPU_RUNTIMES, "onnxruntime-cuda"])
    assert len([command for command in commands if command[-2:] == ["pip", "check"]]) == len(tested)
    output = capsys.readouterr().out.splitlines()
    assert "[torch-cuda] not run: its wheel is not a CUDA build here." in output
    assert not any(line.startswith("[onnxruntime-cuda] not run") for line in output)


def test_cuda_environments_install_cuda_builds_of_their_providers(tmp_path: Path) -> None:
    namespace = runpy.run_path(str(_runner_path()))
    libraries = namespace["ORT_CUDA_LIBRARIES"]
    project = tomllib.loads((_runner_path().parents[2] / "pyproject.toml").read_text(encoding="utf-8"))["project"]
    extras = project["optional-dependencies"]
    benchmark = tmp_path / "benchmark" / "test.py"
    commands = _prepared_commands(tmp_path / "providers", (_CUDA_RUNTIMES, {}), h1_benchmark_rollout=benchmark)
    installs = {_environment(Path(command[0]).parents[1]): command for command in commands if "install" in command}
    assert set(installs) == {*_CPU_RUNTIMES, *_CUDA_RUNTIMES}
    for runtime, extra in _CUDA_RUNTIMES.items():
        assert set(extras[extra]) <= set(installs[runtime])
    # Only the ONNX Runtime CUDA provider gets the CUDA libraries that its wheel does not install.
    assert libraries
    assert [runtime for runtime, command in installs.items() if set(libraries) & set(command)] == ["onnxruntime-cuda"]
    assert set(libraries) <= set(installs["onnxruntime-cuda"])
    # Only the CPU environment downloads from the CPU index, so the CUDA one resolves the release's default wheel.
    downloads = [Path(command[command.index("--dest") + 1]) for command in commands if "download" in command]
    assert [_environment(wheels.parent) for wheels in downloads] == ["torch"]
    tests = {command[command.index("--runtime") + 1]: command for command in commands if "--runtime" in command}
    assert set(tests) == {*_CPU_RUNTIMES, *_CUDA_RUNTIMES}
    # The entry point of each environment receives the benchmark only where an ONNX Runtime build runs it.
    main = namespace["main"]
    for runtime, command in tests.items():
        rollouts = {"h1_benchmark_rollout": benchmark} if runtime in ("onnxruntime", "onnxruntime-cuda") else {}
        with (
            patch.object(sys, "argv", command[1:]),
            patch.dict(main.__globals__, {"run_tests": Mock(return_value=3)}) as replaced,
        ):
            assert main() == 3
            replaced["run_tests"].assert_called_once_with(runtime, None, **rollouts)


@pytest.mark.parametrize("runtime", [*_CPU_RUNTIMES, *_CUDA_RUNTIMES])
def test_only_the_onnxruntime_cuda_environment_loads_cuda_libraries_before_its_tests(runtime: str) -> None:
    namespace = runpy.run_path(str(_runner_path()))
    steps = Mock()
    with _replaced_test_steps(namespace) as (_, library_tests):
        steps.attach_mock(sys.modules["onnxruntime"].preload_dlls, "preload_dlls")
        steps.attach_mock(library_tests, "pytest")
        assert namespace["run_tests"](runtime, None) == 0
    # The loader does not search NVIDIA wheels, and without the libraries the tests skip, which fails the check.
    preloads = [call.preload_dlls(cudnn=False, directory="")] if runtime == "onnxruntime-cuda" else []
    assert steps.mock_calls == [*preloads, call.pytest(*library_tests.call_args.args, **library_tests.call_args.kwargs)]


@pytest.mark.parametrize(("body", "exit_status"), [("pass", 0), ("pytest.skip('absent provider')", 1)])
def test_skipped_test_fails_its_environment(tmp_path: Path, body: str, exit_status: int) -> None:
    script = tmp_path / "tests" / "run_isolated_providers.py"
    (script.parent / "python").mkdir(parents=True)
    (script.parent / "python" / "test_policy.py").write_text(
        f"import pytest\n\n\ndef test_contract():\n    {body}\n", encoding="utf-8"
    )
    # Run pytest for real, in a process of its own, on a test file that stands in for the library contracts.
    program = (
        "import runpy, sys; from pathlib import Path; from unittest.mock import Mock\n"
        "run_tests = runpy.run_path(sys.argv[1])['run_tests']\n"
        "run_tests.__globals__.update(check_isolation=Mock(), _SCRIPT_PATH=Path(sys.argv[2]))\n"
        "raise SystemExit(run_tests('base', None))"
    )
    result = subprocess.run(
        [sys.executable, "-c", program, str(_runner_path()), str(script)],
        env={**os.environ, "PYTHONDONTWRITEBYTECODE": "1", "PYTEST_ADDOPTS": "-p no:cacheprovider"},
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == exit_status, result.stdout + result.stderr


@pytest.mark.parametrize(
    "runtime,exit_status,run_rollout",
    [
        ("base", 0, False),
        ("warp-nn", 0, False),
        ("onnxruntime", 0, True),
        ("torch", 0, True),
        ("torch", 1, False),
        ("onnxruntime-cuda", 0, False),
        ("torch-cuda", 0, False),
    ],
)
def test_provider_runner_uses_the_same_rollout_for_optional_runtimes(
    tmp_path: Path, runtime: str, exit_status: int, run_rollout: bool
) -> None:
    namespace = runpy.run_path(str(_runner_path()))
    rollout = tmp_path / "test.py"
    with _replaced_test_steps(namespace, exit_status) as (run, _):
        assert namespace["run_tests"](runtime, None, h1_rollout=rollout) == exit_status
    if run_rollout:
        run.assert_called_once_with(
            [sys.executable, str(rollout), "--runtime", runtime], cwd=tmp_path, check=True, timeout=600
        )
    else:
        run.assert_not_called()


@pytest.mark.parametrize(
    ("runtime", "exit_status", "device"),
    [
        ("base", 0, None),
        ("warp-nn", 0, None),
        ("torch", 0, None),
        ("torch-cuda", 0, None),
        ("onnxruntime", 0, []),
        ("onnxruntime", 1, None),
        ("onnxruntime-cuda", 0, ["--device", "cuda:0"]),
        ("onnxruntime-cuda", 1, None),
    ],
)
def test_provider_runner_executes_the_h1_benchmark_on_the_device_of_each_ort_environment(
    tmp_path: Path, runtime: str, exit_status: int, device: list[str] | None
) -> None:
    namespace = runpy.run_path(str(_runner_path()))
    benchmark = tmp_path / "test.py"
    with _replaced_test_steps(namespace, exit_status) as (run, _):
        assert namespace["run_tests"](runtime, None, h1_benchmark_rollout=benchmark) == exit_status
    if device is None:
        run.assert_not_called()
    else:
        run.assert_called_once_with(
            [sys.executable, str(benchmark), "--runtime", "onnxruntime", *device],
            cwd=tmp_path,
            check=True,
            timeout=600,
        )


def test_runner_finds_library_tests_when_the_script_is_symlinked(tmp_path: Path) -> None:
    source = _runner_path()
    link = tmp_path / "provider-runner.py"
    try:
        link.symlink_to(source)
    except OSError as error:
        if getattr(error, "winerror", None) == 1314:
            pytest.skip("Windows symlink creation requires Developer Mode or elevated privileges.")
        raise
    namespace = runpy.run_path(str(link))
    with _replaced_test_steps(namespace) as (_, library_tests):
        assert namespace["run_tests"]("base", None) == 0
    selected = Path(library_tests.call_args.args[0][0])
    assert selected.is_file()
    assert selected == source.parent / "python/test_policy.py"
