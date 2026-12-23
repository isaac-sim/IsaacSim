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

"""Check the example requests that the CLI and its backends give to the request worker."""

import hashlib
import json
import os
import shlex
import shutil
import subprocess
import sys
from dataclasses import asdict
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from isaacsim_cli import main as cli
from isaacsim_cli.core import backend as backend_module
from isaacsim_cli.core.arguments import create_parser, example_request, parse_arguments
from isaacsim_cli.core.backend import WORKER, LocalBackend
from isaacsim_cli.core.contract import read_request, request_file
from isaacsim_cli.core.models import BackendError, ExampleError, ExampleRequest
from isaacsim_cli.core.wheels import WheelBackend

from tools.isaacsim_libraries.docs.isaacsim_libraries import _example_command_tabs

_SELECTORS = {
    "list": [],
    "check": ["alpha"],
    "requirements": ["alpha", "beta"],
    "build": ["alpha", "beta"],
    "test": ["alpha:smoke"],
    "run": ["alpha"],
}
PIXI = "tools/pixi.bat" if sys.platform == "win32" else "tools/pixi.sh"
_OVERRIDES = ("pkg==2", "other @ https://example.test/o.whl")
_REPOSITORY = Path(__file__).resolve().parents[3]


def round_trip(request: ExampleRequest) -> ExampleRequest:
    """Write a request file and read it back as the worker does.

    Args:
        request: Request to encode.

    Returns:
        Decoded request.
    """
    with request_file(request) as path:
        return read_request(path)


@pytest.mark.parametrize("action", sorted(_SELECTORS))
def test_local_backend_requests_use_the_developer_environment(action: str, tmp_path: Path) -> None:
    """Request checkout operations in the developer environment, and run without building.

    Args:
        action: Example operation.
        tmp_path: Temporary checkout root.
    """
    local = LocalBackend(tmp_path, "python", "Debug", require_worker=False)
    selectors = _SELECTORS[action][:1]
    request = round_trip(local._request(action, selectors))
    assert (request.operation, request.config, request.environment) == (action, "Debug", "dev")
    assert request.source_root == str(tmp_path.resolve())
    assert request.selectors == tuple(selectors)
    assert request.no_build is (action == "run")
    assert not request.allow_partial_series
    assert request.output_format == "json"
    assert request.workspace is None
    assert request.sdk_prefixes == ()
    assert local._command(request, Path("request.json")) == ["python", "-u", str(local.worker), "request.json"]


@pytest.mark.parametrize("action", sorted(_SELECTORS))
@pytest.mark.parametrize(
    ("overrides", "prefixes", "local_source"),
    [((), (), False), (_OVERRIDES, ("/sdk two", "/sdk'one"), True)],
    ids=["empty", "populated"],
)
def test_wheel_backend_requests_use_the_installed_environment(
    action: str, overrides: tuple[str, ...], prefixes: tuple[str, ...], local_source: bool, tmp_path: Path
) -> None:
    """Request workspace operations in the installed environment, except metadata that precedes it.

    Args:
        action: Example operation.
        overrides: Explicit Python dependency requirements.
        prefixes: Current SDK prefix selection.
        local_source: Whether the workspace uses a separate local checkout.
        tmp_path: Temporary workspace root.
    """
    source_root = tmp_path / "checkout" if local_source else tmp_path
    this = WheelBackend.__new__(WheelBackend)
    vars(this).update(
        python="python",
        root=source_root,
        workspace_path=tmp_path,
        worker=tmp_path / "_worker.py",
        standalone=local_source,
        config="Debug",
        build_root=tmp_path / "build",
        overrides=overrides,
        sdk_prefixes=list(prefixes),
        allow_incompatible=bool(overrides),
    )
    request = round_trip(this._request(action, _SELECTORS[action]))
    installed = action not in {"list", "requirements"}
    assert (request.operation, request.config, request.source_root) == (action, "Debug", str(source_root))
    assert request.environment == ("installed" if installed else None)
    assert request.build_root == (str(tmp_path / "build") if installed else None)
    assert request.active_python_dependencies is installed
    assert request.allow_partial_series
    assert request.workspace == str(tmp_path)
    assert request.standalone is local_source
    assert request.sdk_prefixes == prefixes
    if action == "run":
        from isaacsim_cli.core.dependencies import _dependency_build_command, _render_dependency_build_command

        command = _dependency_build_command(request, "installed", (SimpleNamespace(id="alpha"),))
        if sys.platform != "win32":
            assert shlex.split(_render_dependency_build_command(command)) == command
        recovered = parse_arguments(create_parser("test"), command[1:])
        assert recovered.workspace == tmp_path
        assert recovered.source_root is None
        assert tuple(recovered.sdk_prefix or ()) == tuple(map(Path, prefixes))
        assert recovered.python_overrides == list(overrides)
        assert recovered.allow_incompatible_dependencies is bool(overrides)
    assert request.python_overrides == (overrides if action != "list" else ())
    assert request.allow_incompatible_dependencies is (bool(overrides) and action != "list")
    assert request.selectors == tuple(_SELECTORS[action])
    command = this._command(request, Path("request.json"))
    assert command == ["python" if installed else sys.executable, "-I", "-u", str(this.worker), "request.json"]


@pytest.fixture
def worker_requests(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> list[tuple[list[str], ExampleRequest]]:
    """Record the worker commands of a temporary checkout and their requests instead of starting them.

    Args:
        tmp_path: Temporary checkout root.
        monkeypatch: Pytest monkeypatch fixture.

    Returns:
        Recorded commands and the requests they would execute.
    """
    (tmp_path / "tools").mkdir()
    (tmp_path / PIXI).touch()
    (tmp_path / WORKER).parent.mkdir(parents=True)
    (tmp_path / WORKER).touch()
    monkeypatch.delenv("PIXI_ENVIRONMENT_NAME", raising=False)
    captured = []

    def record(command: list[str], cwd: Path) -> SimpleNamespace:
        captured.append((command, read_request(Path(command[-1]))))
        return SimpleNamespace(wait=lambda: 0)

    monkeypatch.setattr(backend_module.subprocess, "Popen", record)
    monkeypatch.setattr(backend_module.subprocess, "call", lambda command, cwd: record(command, cwd).wait())
    return captured


@pytest.mark.parametrize("action", ["build", "run", "test"])
def test_terminal_requests_reach_the_worker_unchanged(
    action: str, tmp_path: Path, worker_requests: list[tuple[list[str], ExampleRequest]]
) -> None:
    """Pass a terminal request through the Pixi dispatcher without changing it.

    Args:
        action: Example action.
        tmp_path: Temporary checkout root.
        worker_requests: Recorded worker commands and requests.
    """
    arguments = ("--", "--config", "payload", "x" * 300_000) if action == "run" else ()
    request = ExampleRequest(
        action,
        str(tmp_path),
        "Debug",
        environment="dev",
        python_overrides=("pkg==2",),
        allow_incompatible_dependencies=True,
        selectors=("alpha",),
        arguments=arguments,
    )
    assert backend_module.run_in_checkout(tmp_path, request) == 0
    command, received = worker_requests[0]
    assert command[:7] == [str(tmp_path / PIXI), "run", "--locked", "-e", "examples-runner", "--", "python"]
    assert command[-2] == str(tmp_path / WORKER)
    assert received == request


def test_checkout_worker_reuses_only_its_own_runner_environment(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Start the worker directly only inside the selected checkout's examples-runner environment.

    The worker always starts in the checkout root, so relative request paths resolve there.

    Args:
        tmp_path: Temporary directory containing two checkouts.
        monkeypatch: Pytest monkeypatch fixture.
    """
    commands = []

    def record(command: list[str], cwd: Path) -> SimpleNamespace:
        commands.append((command, cwd))
        return SimpleNamespace(wait=lambda: 0)

    monkeypatch.setattr(backend_module.subprocess, "Popen", record)
    monkeypatch.setattr(backend_module.subprocess, "call", lambda command, cwd: record(command, cwd).wait())
    monkeypatch.setenv("PIXI_ENVIRONMENT_NAME", "examples-runner")
    for name in ("selected", "other"):
        (tmp_path / name / "tools").mkdir(parents=True)
        (tmp_path / name / PIXI).touch()
        (tmp_path / name / ".pixi/envs/examples-runner").mkdir(parents=True)
        (tmp_path / name / WORKER).parent.mkdir(parents=True)
        (tmp_path / name / WORKER).touch()
    selected = tmp_path / "selected"
    request = ExampleRequest("build", str(selected), environment="dev", selectors=("alpha",))
    for prefix, script in (
        (tmp_path / "other/.pixi/envs/examples-runner", PIXI),
        (selected / ".pixi/envs/examples-runner", WORKER),
    ):
        monkeypatch.setattr(backend_module.sys, "prefix", str(prefix))
        assert backend_module.run_in_checkout(selected, request) == 0
        command, cwd = commands.pop()
        assert str(selected / script) in command[:4] and cwd == selected
    monkeypatch.delenv("PIXI_ENVIRONMENT_NAME")
    assert backend_module.run_in_checkout(selected, request) == 0
    assert commands.pop()[0][0] == str(selected / PIXI)
    assert backend_module.run_in_checkout(selected, ExampleRequest("list", str(selected))) == 0
    assert commands.pop()[0][:4] == [sys.executable, "-B", "-u", str(selected / WORKER)]


@pytest.mark.parametrize("case", ["ready", "other", "stale", "config", "python", "installed", "unreadable", "io_error"])
def test_checkout_worker_reuses_only_validated_selected_developer_python(
    case: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Run real child processes to distinguish selected developer reuse from Pixi dispatch.

    Args:
        case: Selected build fact or environment mode to vary.
        tmp_path: Temporary checkouts containing no native build.
        monkeypatch: Pytest environment fixture.
    """
    from isaacsim_cli.core import build as build_module
    from isaacsim_cli.core.build import _source_digest

    monkeypatch.delenv("PIXI_ENVIRONMENT_NAME", raising=False)
    root = tmp_path / "selected"
    source = root / "source/libraries"
    source.mkdir(parents=True)
    (root / "pixi.toml").write_text("locked\n")
    build = root / "_build/isaacsim-libraries-release"
    (build / "developer-environment/lib/cmake").mkdir(parents=True)
    (build / "developer-environment/python").mkdir()
    (build / "runtime").mkdir()
    (build / "CMakeCache.txt").write_text(
        "CMAKE_BUILD_TYPE:STRING=Release\n"
        f"CMAKE_COMMAND:FILEPATH={sys.executable}\n"
        "CMAKE_GENERATOR:STRING=Ninja\n"
        "ISAACSIM_PYTHON_INSTALL_DIR:PATH=python\n"
        f"ISAACSIM_PYTHON_RUNTIME_DEPS_DIR:PATH={build / 'runtime'}\n"
        f"Python_EXECUTABLE:FILEPATH={sys.executable}\n"
    )
    (build / "artifact-state.json").write_text(
        json.dumps(
            {
                "schema_version": 1,
                "configuration": "Release",
                "profile": "standard",
                "dependency_profile": "locked",
                "inputs": {"pixi.toml": hashlib.sha256((root / "pixi.toml").read_bytes()).hexdigest()},
                "source_digest": _source_digest(source),
                "targets": ["all"],
                "developer_environment": {"path": "developer-environment", "components": ["isaacsim_common-runtime"]},
            }
        )
    )
    selected = tmp_path / "other" if case == "other" else root
    worker = selected / WORKER
    worker.parent.mkdir(parents=True, exist_ok=True)
    worker.write_text("raise SystemExit(37)\n")
    driver = selected / PIXI
    driver.parent.mkdir()
    driver.write_text("@exit /b 19\n" if os.name == "nt" else f"#!{sys.executable}\nraise SystemExit(19)\n")
    driver.chmod(0o755)
    if case == "stale":
        (source / "changed.py").write_text("changed = True\n")
        with pytest.raises(ExampleError, match="Developer library sources changed"):
            build_module._read_developer_build(root, "Release")
    if case in {"unreadable", "io_error"}:
        error = (
            ExampleError("Cannot read the configured library build") if case == "unreadable" else OSError("I/O error")
        )
        error.__cause__ = PermissionError("Access denied")
        monkeypatch.setattr(build_module, "_check_developer_build", Mock(side_effect=error))
    if case == "python":
        other_python = tmp_path / "python"
        other_python.touch()
        cache = build / "CMakeCache.txt"
        cache.write_text(
            cache.read_text().replace(
                f"Python_EXECUTABLE:FILEPATH={sys.executable}", f"Python_EXECUTABLE:FILEPATH={other_python}"
            )
        )
    request = ExampleRequest(
        "run",
        str(selected),
        "Debug" if case == "config" else "Release",
        environment="installed" if case == "installed" else "dev",
        selectors=("alpha",),
    )
    assert backend_module.run_in_checkout(selected, request) == (37 if case in {"ready", "stale"} else 19)


@pytest.mark.parametrize(
    ("argv", "expected"),
    [
        (
            ["build", "--refresh-python-dependencies", "--generator", "Ninja", "alpha"],
            {"refresh_python_dependencies": True, "generator": "Ninja", "selectors": ("alpha",)},
        ),
        (
            ["test", "--cmake", "cmake4", "--make-program", "ninja", "--generator-platform", "x64", "alpha:smoke"],
            {"cmake": "cmake4", "make_program": "ninja", "generator_platform": "x64", "selectors": ("alpha:smoke",)},
        ),
        (
            ["run", "--generator-toolset", "v143", "alpha", "--", "--cmake", "payload"],
            {"generator_toolset": "v143", "cmake": None, "arguments": ("--cmake", "payload")},
        ),
    ],
)
def test_checkout_cli_forwards_build_tool_options(
    argv: list[str],
    expected: dict[str, object],
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    worker_requests: list[tuple[list[str], ExampleRequest]],
) -> None:
    """Pass build-tool options and workload arguments from the checkout CLI to the worker request.

    Args:
        argv: CLI arguments.
        expected: Request values.
        tmp_path: Temporary checkout root.
        monkeypatch: Pytest monkeypatch fixture.
        worker_requests: Recorded worker commands and requests.
    """
    monkeypatch.setattr(cli, "__file__", str(tmp_path / "source/cli/main.py"))
    monkeypatch.setattr(cli, "_prepare_checkout", lambda backend, selectors: 0)
    assert cli.main(argv) == 0
    request = worker_requests[0][1]
    assert request.environment == "dev"
    assert {name: getattr(request, name) for name in expected} == expected


def test_checkout_cli_shows_profiler_help_without_starting_the_worker(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    worker_requests: list[tuple[list[str], ExampleRequest]],
    capsys: pytest.CaptureFixture[str],
) -> None:
    """Show the profiler help for ``run nsys --help``, and keep the CLI help for ``run --help``.

    Args:
        tmp_path: Temporary checkout root.
        monkeypatch: Pytest monkeypatch fixture.
        worker_requests: Recorded worker commands and requests.
        capsys: Captured standard streams.
    """
    monkeypatch.setattr(cli, "__file__", str(tmp_path / "source/cli/main.py"))
    for argv in (["run", "nsys", "--help"], ["run", "--cmake", "cmake", "nsys", "--help"]):
        with pytest.raises(SystemExit) as exit_info:
            cli.main(argv)
        assert exit_info.value.code == 0
        output = capsys.readouterr().out
        assert "isaacsim-cli run nsys" in output
        assert "--scope" in output
    with pytest.raises(SystemExit):
        cli.main(["run", "--help"])
    assert "--scope" not in capsys.readouterr().out
    assert worker_requests == []


@pytest.mark.parametrize(
    ("argv", "expected"),
    [
        (["run", "--source-root", "nsys", "--config", "Debug", "alpha"], {"config": "Debug", "selectors": ("alpha",)}),
        (
            ["run", "--source-root", "nsys", "alpha", "--", "nsys"],
            {"selectors": ("alpha",), "arguments": ("nsys",), "nsys_scope": None},
        ),
        (
            ["run", "--source-root", "nsys", "--cmake", "nsys", "--config", "Debug", "alpha"],
            {"cmake": "nsys", "config": "Debug", "selectors": ("alpha",)},
        ),
    ],
)
def test_checkout_cli_ignores_nsys_operands(
    argv: list[str],
    expected: dict[str, object],
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    worker_requests: list[tuple[list[str], ExampleRequest]],
) -> None:
    """Treat ``nsys`` as the profiler only when it is the run selector, not an option operand or workload argument.

    Args:
        argv: CLI arguments.
        expected: Request values.
        tmp_path: Temporary directory containing the ``nsys`` checkout.
        monkeypatch: Pytest monkeypatch fixture.
        worker_requests: Recorded worker commands and requests.
    """
    checkout = tmp_path / "nsys"
    for path in (PIXI, WORKER):
        (checkout / path).parent.mkdir(parents=True, exist_ok=True)
        (checkout / path).touch()
    monkeypatch.chdir(tmp_path)
    assert cli.main(argv) == 0
    request = worker_requests[-1][1]
    assert request.operation == "run"
    assert {name: getattr(request, name) for name in expected} == expected


@pytest.mark.parametrize(
    ("argv", "mode", "arguments"),
    [
        (["--verbose", "run", "alpha", "--verbose", "--plain", "value"], "verbose", ("--verbose", "--plain", "value")),
        (["--plain", "run", "--verbose", "alpha", "--plain"], "verbose", ("--plain",)),
        (["run", "--plain", "alpha", "--", "--source-root", "payload"], "plain", ("--source-root", "payload")),
        (["run", "alpha", "--", "--", "literal"], None, ("--", "literal")),
        (["--plain", "run", "nsys", "--sample=none", "alpha", "--verbose"], "plain", ("--verbose",)),
    ],
)
def test_public_run_keeps_presentation_and_literal_arguments(
    argv: list[str], mode: str | None, arguments: tuple[str, ...], tmp_path: Path
) -> None:
    """Keep root presentation options and literal workload tokens in the shared grammar.

    Args:
        argv: Public command-line tokens.
        mode: Expected setup presentation mode.
        arguments: Expected literal workload tokens.
        tmp_path: Request data root.
    """
    request = example_request(parse_arguments(create_parser("test"), argv), tmp_path)
    assert request.output_mode == mode
    assert request.selectors == ("alpha",)
    assert request.arguments == arguments


@pytest.mark.parametrize("location", ["--source-root", "--workspace"])
def test_public_run_accepts_frontend_options_after_selector(location: str, tmp_path: Path) -> None:
    """Keep frontend location and config options before an implicit workload tail.

    Args:
        location: Frontend location option.
        tmp_path: Selected source or workspace root.
    """
    options = parse_arguments(
        create_parser("test"), ["run", "alpha", location, str(tmp_path), "--config", "Debug", "--plain", "value"]
    )
    assert getattr(options, location[2:].replace("-", "_")) == tmp_path
    request = example_request(options, tmp_path)
    assert request.config == "Debug"
    assert request.arguments == ("--plain", "value")
    assert request.output_mode is None


def test_public_run_rejects_unknown_options_before_selector() -> None:
    """Reject public option errors instead of sending them to the workload."""
    with pytest.raises(SystemExit) as error:
        parse_arguments(create_parser("test"), ["run", "--unknown", "alpha"])
    assert error.value.code == 2


def test_isolated_core_copy_lists_examples(tmp_path: Path) -> None:
    """Run a copied worker with ``python -I``, as installed workspaces and CI archives do.

    Args:
        tmp_path: Temporary directory for the core copy.
    """
    core = tmp_path / "core"
    shutil.copytree(Path(__file__).resolve().parents[1] / "core", core, ignore=shutil.ignore_patterns("__pycache__"))
    with request_file(ExampleRequest("list", str(_REPOSITORY))) as path:
        result = subprocess.run(
            [sys.executable, "-I", str(core / "_worker.py"), str(path)], capture_output=True, text=True, check=False
        )
    assert result.returncode == 0, result.stderr
    assert json.loads(result.stdout)
    assert not (core / "__pycache__").exists()
    (core / "actions.py").write_text("raise RuntimeError('Execution must not import')\n", encoding="utf-8")
    with request_file(ExampleRequest("catalog", str(_REPOSITORY))) as path:
        result = subprocess.run(
            [sys.executable, "-I", str(core / "_worker.py"), str(path)],
            capture_output=True,
            text=True,
            timeout=30,
            check=False,
        )
    assert result.returncode == 2
    assert "Catalog requires output and library catalog paths" in result.stderr
    assert "Traceback" not in result.stderr


@pytest.mark.parametrize("output_format", ["table", "json"])
def test_checkout_adapter_lists_examples(output_format: str) -> None:
    """Run the checkout adapter that docs and automation use, keeping the human table as the default.

    Args:
        output_format: Listing format to request.
    """
    command = [sys.executable, "-B", str(_REPOSITORY / "source/cli/_run.py"), "list", "--source-root", _REPOSITORY]
    if output_format == "json":
        command += ["--format", "json"]
    result = subprocess.run(command, capture_output=True, text=True, check=False)
    assert result.returncode == 0, result.stderr
    if output_format == "json":
        assert json.loads(result.stdout)
    else:
        assert result.stdout.startswith("ID")


@pytest.mark.parametrize("selector", ["--dev", ""])
def test_option_like_selectors_are_rejected(selector: str, tmp_path: Path) -> None:
    """Reject selectors that a command line would parse as options.

    Args:
        selector: Hostile selector.
        tmp_path: Temporary checkout root.
    """
    with pytest.raises(BackendError):
        LocalBackend(tmp_path, "python", "Release", require_worker=False)._request("build", [selector])


@pytest.mark.parametrize(
    ("change", "message"),
    [
        ({"version": 2}, "Unsupported examples request"),
        ({"version": True}, "Unsupported examples request"),
        ({"unknown": True}, "Invalid examples request fields"),
        ({"build_jobs": "2"}, "Invalid examples request field: build_jobs"),
        ({"no_build": 1}, "Invalid examples request field: no_build"),
        ({"selectors": ["alpha", 1]}, "Invalid examples request field: selectors"),
        ({"environment": "other"}, "Unsupported example environment"),
        ({"config": "Invalid"}, "Unsupported example configuration"),
        ({"output_format": "invalid"}, "Unsupported example configuration"),
        ({"requirements_action": "invalid"}, "Unsupported requirements action"),
        ({"nsys_scope": "invalid"}, "Unsupported Nsight scope"),
        ({"operation": "requirements", "selectors": []}, "Requirements requires example or series IDs"),
        ({"operation": "catalog", "catalog_output": "out.json"}, "Catalog requires output and library catalog paths"),
        ({"operation": "catalog", "library_catalog": "lib.json"}, "Catalog requires output and library catalog paths"),
        ({"environment": "dev", "active_python_dependencies": True}, "requires --installed"),
    ],
)
def test_request_files_reject_other_versions_fields_and_values(
    change: dict[str, object], message: str, tmp_path: Path
) -> None:
    """Reject request files from another CLI and fields with the wrong type or value.

    Args:
        change: Fields that replace the encoded request.
        message: Expected error.
        tmp_path: Temporary directory for the request file.
    """
    path = tmp_path / "request.json"
    document = {"version": 1, **asdict(ExampleRequest("build", str(tmp_path), selectors=("alpha",)))}
    path.write_text(json.dumps({**document, **change}), encoding="utf-8")
    with pytest.raises(ValueError, match=message):
        read_request(path)


def test_public_checkout_installed_actions_skip_native_and_pixi_preparation(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    worker_requests: list[tuple[list[str], ExampleRequest]],
) -> None:
    """Run an explicitly installed action with the active Python and the selected checkout's worker.

    Args:
        tmp_path: Other checkout providing the worker.
        monkeypatch: Preparation guard helper.
        worker_requests: Captured terminal commands and decoded requests.
    """
    monkeypatch.setattr(
        cli, "_prepare_checkout", lambda *args: pytest.fail("Installed actions must not prepare libraries")
    )
    assert cli.main(["build", "--source-root", str(tmp_path), "--installed", "alpha"]) == 0
    command, request = worker_requests[0]
    assert command[:4] == [sys.executable, "-B", "-u", str(tmp_path / WORKER)]
    assert request.environment == "installed"
    assert request.source_root == str(tmp_path)
    assert request.selectors == ("alpha",)


@pytest.mark.parametrize("data_only", [False, True])
def test_public_installed_actions_execute_without_native_or_pixi_and_report_missing_sdk(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capfd: pytest.CaptureFixture[str], data_only: bool
) -> None:
    """Run an installed fixture, preserve request/stdin through a restart, and report a missing SDK import.

    Args:
        tmp_path: Checkout containing isolated worker code and example data.
        monkeypatch: Preparation guard helper.
        capfd: Worker terminal output capture.
        data_only: Whether the root contains only example data, without a CLI implementation tree.
    """
    root = tmp_path / "other"
    root.mkdir()
    if not data_only:
        shutil.copytree(
            _REPOSITORY / "source/cli/core", root / "source/cli/core", ignore=shutil.ignore_patterns("__pycache__")
        )
    (root / ".git").mkdir()
    libraries = root / "source/libraries"
    libraries.mkdir(parents=True)
    (libraries / "system_requirements.toml").write_text(
        'python_version="' + f"{sys.version_info.major}.{sys.version_info.minor}" + '"\n'
        'cmake_minimum_version="3.26"\ncmake_policy_maximum_version="3.30"\nc_standard=11\ncpp_standard=17\n'
    )
    (libraries / "tools").mkdir()
    (libraries / "tools/build.py").write_text("raise RuntimeError('Fixture must not build')\n")
    (libraries / "demo").mkdir()
    (libraries / "demo/pyproject.toml").write_text('[project]\nname="isaacsim-demo"\n')
    tools = root / "tools"
    tools.mkdir()
    (tools / "pixi_run.py").write_text("raise RuntimeError('Fixture must not prepare Pixi')\n")
    (root / PIXI).write_text("exit 92\n")
    example = root / "source/examples/libraries/alpha"
    example.mkdir(parents=True)
    (example / "README.md").write_text("# Fixture\n")
    (example / "isaacsim.toml").write_text(
        'id="alpha"\ntitle="Alpha"\nsummary="Fixture"\nowners=["test"]\n'
        '[build]\nadapter="none"\n[run]\nadapter="command"\ncommand="python"\narguments=["main.py"]\n'
        '[requirements]\nmodules=[{name="isaacsim_demo",surfaces=["python"]}]\nsystem=["python"]\n'
        '[[test]]\nname="smoke"\nstdout_contains=["INSTALLED FIXTURE"]\n'
    )
    script = example / "main.py"
    script.write_text("print('INSTALLED FIXTURE')\n")
    monkeypatch.setattr(cli, "_prepare_checkout", lambda *args: pytest.fail("Must not prepare native libraries"))
    options = ["--source-root", str(root), "--installed", "alpha"]
    monkeypatch.chdir(root)
    tabs = _example_command_tabs(
        {
            "id": "alpha",
            "source_path": "libraries/alpha",
            "build_adapter": "none",
            "runs": {"": {"adapter": "command"}},
            "requirements": {},
        },
        {},
    )
    commands = [line for line in tabs if line.startswith("python -m isaacsim_cli ")]
    assert len(commands) == 2
    for command in commands:
        assert cli.main(shlex.split(command)[3:]) == 0
    assert cli.main(["test", *options]) == 0
    from isaacsim_cli.core.dependencies import _dependency_build_command

    (root / "workspace.json").write_text("{}")
    request = example_request(parse_arguments(create_parser("test"), ["run", *options]), root)
    command = _dependency_build_command(request, "installed", (SimpleNamespace(id="alpha"),))
    assert "--workspace" not in command
    assert "--installed" in command
    assert cli.main(command[1:]) == 0
    assert "INSTALLED FIXTURE" in capfd.readouterr().out
    manifest = example / "isaacsim.toml"
    manifest.write_text(
        manifest.read_text().replace(
            'adapter="command"\ncommand="python"\narguments=["main.py"]', 'adapter="python"\npath="main.py"'
        )
    )
    script.write_text("import json, sys\nprint(json.dumps([len(sys.argv[1]), sys.argv[2], sys.stdin.read()]))\n")
    worker = _REPOSITORY / WORKER if data_only else root / WORKER
    restart = (
        "import importlib, os, pathlib, sys, types; "
        "package = types.ModuleType('restart_core'); "
        "package.__path__ = [str(pathlib.Path(sys.argv[1]).parent)]; "
        "sys.modules[package.__name__] = package; "
        "process = importlib.import_module('restart_core.process'); "
        "process._restart_in_environment(pathlib.Path(sys.executable), dict(os.environ), "
        "pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2]))"
    )
    request = ExampleRequest(
        "run",
        str(root),
        selectors=("alpha",),
        environment="installed",
        no_build=True,
        arguments=("x" * 16_000, "--literal"),
    )
    with request_file(request) as path:
        result = subprocess.run(
            [sys.executable, "-I", "-c", restart, str(worker), str(path)],
            input="stdin survives restart\n",
            capture_output=True,
            text=True,
            timeout=30,
            check=False,
        )
        assert path.exists()
    assert result.returncode == 0, result.stdout + result.stderr
    assert json.loads(result.stdout) == [16_000, "--literal", "stdin survives restart\n"]
    assert not path.exists()
    script.write_text("import isaacsim_missing_fixture_sdk\n")
    assert cli.main(["run", *options]) == 1
    assert "No module named 'isaacsim_missing_fixture_sdk'" in capfd.readouterr().err
    assert not (root / ".pixi").exists()
    assert not (root / "_build/linux-x86_64").exists()
    if data_only:
        assert cli.main(["run", "--source-root", str(root), "alpha"]) == 1
        assert "No examples worker" in capfd.readouterr().err


@pytest.mark.parametrize("broken_worker", [None, 73])
def test_public_installed_authored_tree_never_uses_host_worker(
    tmp_path: Path, capfd: pytest.CaptureFixture[str], broken_worker: int | None
) -> None:
    """Never substitute host code for an authored CLI tree with a missing or incompatible worker.

    Args:
        tmp_path: Authored checkout root.
        capfd: Worker terminal output capture.
        broken_worker: Rejected worker exit status, or None for a missing worker.
    """
    (tmp_path / "source/cli/core").mkdir(parents=True)
    (tmp_path / "source/examples").mkdir()
    if broken_worker is not None:
        (tmp_path / WORKER).write_text(
            f"import sys\nprint('OTHER rejects request', file=sys.stderr)\nsys.exit({broken_worker})\n"
        )
    assert cli.main(["run", "--source-root", str(tmp_path), "--installed", "alpha"]) == (
        1 if broken_worker is None else broken_worker
    )
    assert ("No examples worker" if broken_worker is None else "OTHER rejects request") in capfd.readouterr().err
