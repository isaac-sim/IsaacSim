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

"""Check source detection, explicit checkout selection, and optional TUI dispatch."""

from __future__ import annotations

import asyncio
import json
import os
import shutil
import signal
import sys
import threading
import time
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest
from isaacsim_cli import main as cli
from isaacsim_cli.core import release as release_module
from isaacsim_cli.core.backend import WORKER, BackendError, find_checkout_root
from isaacsim_cli.core.contract import read_request
from isaacsim_cli.core.models import ExampleRequest
from isaacsim_cli.tui.app import ExamplesApp
from rich.prompt import Confirm

REPOSITORY = Path(__file__).resolve().parents[3]


def test_help_pages_exit_before_backend_dispatch(
    capsys: pytest.CaptureFixture[str], monkeypatch: pytest.MonkeyPatch
) -> None:
    """Exit every help page cleanly without backend dispatch, and keep it byte-identical to the recorded output.

    Args:
        capsys: Captured standard streams.
        monkeypatch: Pytest monkeypatch fixture.
    """
    monkeypatch.setenv("COLUMNS", "100")
    monkeypatch.setattr(cli, "find_checkout_root", lambda path: pytest.fail("Help must not detect a checkout"))
    monkeypatch.setattr(cli, "run_in_checkout", lambda *args: pytest.fail("Help must not execute a command"))
    pages = []
    for command in (None, "download", "init", "create", "doctor", "list", "build", "run", "test", "tui"):
        argv = [*([command] if command else []), "--help"]
        with pytest.raises(SystemExit, match="0"):
            cli.main(argv)
        pages.append(f"===== {' '.join(argv)}\n{capsys.readouterr().out}")
    # The argparse help layout differs between Python versions.
    if sys.version_info[:2] == (3, 12):
        assert "".join(pages) == (Path(__file__).parent / "golden/help.txt").read_text()


@pytest.mark.parametrize(
    "option",
    [
        "--config",
        "--python",
    ],
)
def test_list_rejects_execution_options(
    option: str, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """Reject execution settings before resolving a listing location.

    Args:
        option: Unsupported command option.
        monkeypatch: Pytest monkeypatch fixture.
        capsys: Captured standard streams.
    """
    monkeypatch.setattr(
        cli,
        "find_checkout_root",
        lambda path: pytest.fail("Invalid options must fail before discovery"),
    )
    with pytest.raises(SystemExit, match="2"):
        cli.main(["list", option, "value"])
    assert "Unrecognized arguments" in capsys.readouterr().err


def test_live_workspace_cli_lifecycle(
    release: tuple[Path, Path],
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Initialize and reopen live sources without downloading or preparing SDK wheels.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        capsys: Captured standard streams.
        monkeypatch: Pytest monkeypatch fixture.
    """
    source, catalog = release
    destination = tmp_path / "workspace"
    assert (
        cli.main(
            [
                "init",
                "--workspace",
                str(destination),
                "--release-url",
                catalog.as_uri(),
                "--source-root",
                str(source),
            ]
        )
        == 0
    )
    assert "Workspace ready" in capsys.readouterr().out
    assert cli.main(["list", "--workspace", str(destination)]) == 0
    output = capsys.readouterr().out
    assert {"ID", "TITLE", "alpha"} <= set(output.split())
    monkeypatch.chdir(destination)
    assert cli.main(["list"]) == 0
    output = capsys.readouterr().out
    assert {"ID", "TITLE", "alpha"} <= set(output.split())
    assert not (destination / ".isaacsim").exists()
    with pytest.raises(SystemExit):
        cli.main(["list", "--workspace", str(destination), "--source-root", str(source)])


def test_init_requires_a_source_root() -> None:
    """Reject development workspaces without a source checkout before acquisition."""
    with pytest.raises(SystemExit) as exit_info:
        cli.main(["init", "--workspace", "/unused", "--release-url", "file:///unused"])
    assert exit_info.value.code == 2


def make_checkout(root: Path) -> Path:
    """Create the source layout used to detect a CLI that runs from checkout sources.

    Args:
        root: Checkout root for the fixture.

    Returns:
        The package directory.
    """
    package = root / "source/cli"
    package.mkdir(parents=True)
    runner = root / WORKER
    runner.parent.mkdir(parents=True)
    runner.touch()
    return package


def test_source_detection_does_not_treat_a_wheel_inside_checkout_as_checkout_sources(
    tmp_path: Path,
) -> None:
    """Only the package's authored location establishes checkout ownership.

    Args:
        tmp_path: Temporary test directory.
    """
    package = make_checkout(tmp_path)
    assert find_checkout_root(package) == tmp_path
    assert find_checkout_root(tmp_path / ".venv/lib/python3.12/site-packages/isaacsim_cli") is None
    (tmp_path / WORKER).unlink()
    assert find_checkout_root(package) is None


@pytest.mark.parametrize("explicit", [False, True])
@pytest.mark.parametrize("existing", [False, True])
def test_tui_uses_current_workspace_unless_source_checkout_is_explicit(
    release: tuple[Path, Path],
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    explicit: bool,
    existing: bool,
) -> None:
    """Open the current workspace; otherwise show the chooser, even when the CLI runs from checkout sources.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        explicit: Whether the source checkout is explicit.
        existing: Whether a workspace already exists.
    """
    from isaacsim_cli.core import workspace

    _, catalog = release
    monkeypatch.setattr(release_module, "files", lambda package: catalog.parent)
    destination = tmp_path / "workspace"
    destination.mkdir()
    if existing:
        asyncio.run(workspace.add_examples(destination, []))
    detected = tmp_path / "detected"
    package = make_checkout(detected)
    override = tmp_path / "override"
    make_checkout(override)
    monkeypatch.setattr(cli, "__file__", str(package / "main.py"))
    monkeypatch.chdir(destination)
    monkeypatch.setattr(sys.stdin, "isatty", lambda: True)
    monkeypatch.setattr(sys.stdout, "isatty", lambda: True)
    launched = []
    monkeypatch.setattr(
        ExamplesApp,
        "run",
        lambda self: launched.append(self.backend.root if self.backend else None),
    )
    args = ["tui", "--source-root", str(override)] if explicit else ["tui"]
    assert cli.main(args) == 0
    assert launched == [override if explicit else destination if existing else None]


def test_tui_workspace_option_initializes_empty_workspace(
    release: tuple[Path, Path], tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Check tui workspace option initializes empty workspace.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
    """
    from isaacsim_cli.core import workspace

    _, catalog = release
    monkeypatch.setattr(release_module, "files", lambda package: catalog.parent)
    monkeypatch.setattr(sys.stdin, "isatty", lambda: True)
    monkeypatch.setattr(sys.stdout, "isatty", lambda: True)
    monkeypatch.setattr(Confirm, "ask", lambda *args, **kwargs: True)
    destination = tmp_path / "workspace"
    launched = []
    monkeypatch.setattr(ExamplesApp, "run", lambda self: launched.append(self.backend.workspace_path))
    assert cli.main(["tui", "--workspace", str(destination)]) == 0
    assert launched == [destination]
    assert workspace.load_workspace(destination)["examples"] == []
    assert not (destination / "source").exists()


def test_tui_workspace_option_initializes_confirmed_nonempty_directory(
    release: tuple[Path, Path], tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Preserve existing files when the user confirms initializing a nonempty directory.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
    """
    from isaacsim_cli.core import workspace

    _, catalog = release
    monkeypatch.setattr(release_module, "files", lambda package: catalog.parent)
    monkeypatch.setattr(sys.stdin, "isatty", lambda: True)
    monkeypatch.setattr(sys.stdout, "isatty", lambda: True)
    monkeypatch.setattr(Confirm, "ask", lambda *args, **kwargs: True)
    destination = tmp_path / "workspace"
    destination.mkdir()
    (destination / "notes.txt").write_text("keep")
    monkeypatch.setattr(ExamplesApp, "run", lambda self: None)
    assert cli.main(["tui", "--workspace", str(destination)]) == 0
    assert (destination / "notes.txt").read_text() == "keep"
    assert workspace.load_workspace(destination)["examples"] == []


@pytest.mark.parametrize(
    "arguments",
    [
        [
            "run",
            "--no-build",
            "hello_world.c",
            "--",
            "--config",
            "payload",
            "--source-root",
            "literal",
            "--help",
        ],
        ["run", "hello_world.c", "--", "--config", "payload"],
    ],
)
def test_local_commands_preserve_runner_arguments_and_exit_status(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, arguments: list[str]
) -> None:
    """Dispatch without optional dependencies, preserving runner and example argument boundaries.

    Args:
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        arguments: Arguments supplied to the operation.
    """
    package = make_checkout(tmp_path)
    monkeypatch.setattr(cli, "__file__", str(package / "main.py"))
    monkeypatch.setattr(cli.importlib.util, "find_spec", lambda name: None)
    calls = []

    def execute(root: Path, request: ExampleRequest, python: str | None = None) -> int:
        calls.append((root, request, python))
        return 17

    monkeypatch.setattr(cli, "run_in_checkout", execute)
    assert (
        cli.main(
            [
                arguments[0],
                "--source-root",
                str(tmp_path),
                "--config",
                "Debug",
                *arguments[1:],
            ]
        )
        == 17
    )
    assert calls == [
        (
            tmp_path,
            ExampleRequest(
                "run",
                str(tmp_path),
                config="Debug",
                environment="dev",
                selectors=("hello_world.c",),
                no_build="--no-build" in arguments,
                arguments=tuple(arguments[arguments.index("--") + 1 :]),
            ),
            None,
        )
    ]


@pytest.mark.parametrize(
    ("arguments", "message"),
    [
        (["--build-jobs", "0"], "Job limits must be positive integers"),
        (["--compile-jobs", "-1"], "Job limits must be positive integers"),
        (["--unknown-runner-option"], "isaacsim-cli: error:"),
        (["--test-jobs", "2"], "isaacsim-cli: error:"),
    ],
)
def test_checkout_build_rejects_invalid_runner_arguments_before_native_build(
    arguments: list[str],
    message: str,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    """Report the runner's argument error without checking, preparing, or building the checkout.

    Args:
        arguments: Invalid build arguments.
        message: Text the argument error must contain.
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        capsys: Captured standard streams.
    """
    package = make_checkout(tmp_path)
    monkeypatch.setattr(cli, "__file__", str(package / "main.py"))
    monkeypatch.setattr(cli.LocalBackend, "check_ready", lambda *_: pytest.fail("checked invalid arguments"))
    monkeypatch.setattr(cli.LocalBackend, "prepare", lambda *_: pytest.fail("prepared invalid arguments"))
    monkeypatch.setattr(cli, "run_in_checkout", lambda *_: pytest.fail("built invalid arguments"))
    with pytest.raises(SystemExit) as exit_info:
        cli.main(["build", "--source-root", str(tmp_path), *arguments, "alpha"])
    assert exit_info.value.code == 2
    assert message in capsys.readouterr().err


def test_missing_checkout_reports_selected_path(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """Give an actionable CLI error when the selected checkout has no driver.

    Args:
        tmp_path: Temporary test directory.
        capsys: Captured standard streams.
    """
    assert cli.main(["list", "--source-root", str(tmp_path)]) == 1
    error = capsys.readouterr().err
    assert str(tmp_path / WORKER) in error
    assert "Select a current Isaac Sim checkout with --source-root" in error


def test_bundled_catalog_listing_and_download(
    release: tuple[Path, Path],
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    """List offline, then download from the catalog repository.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        capsys: Captured standard streams.
    """
    from isaacsim_cli.core import workspace

    root, path = release
    document = json.loads(path.read_text())
    document["examples"][0]["title"] = "Demo [literal]"
    path.write_text(json.dumps(document))
    monkeypatch.setattr(release_module, "files", lambda package: path.parent)
    fetch = release_module._fetch
    monkeypatch.setattr(
        release_module,
        "_fetch",
        lambda url: pytest.fail("Bundled listing must not fetch a URL"),
    )
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(cli, "find_checkout_root", lambda path: None)
    assert cli.main(["list"]) == 0
    output = capsys.readouterr().out
    assert {"ID", "TITLE", "alpha"} <= set(output.split())
    assert "Demo [literal]" in output
    assert not (tmp_path / "workspace.json").exists()
    assert cli.main(["list", "--available"]) == 0
    output = capsys.readouterr().out
    assert {"ID", "TITLE", "alpha"} <= set(output.split())
    assert "Demo [literal]" in output
    monkeypatch.setattr(release_module, "_fetch", fetch)
    assert cli.main(["list", "--available", "--release-url", path.as_uri()]) == 0
    destination = tmp_path / "download"
    assert cli.main(["download", "--output", str(destination), "alpha"]) == 0
    assert capsys.readouterr().out.count("Download\n") == 1
    assert cli.main(["download", "--output", str(destination), "alpha"]) == 0
    assert "Download\n" not in capsys.readouterr().out
    assert workspace.load_workspace(destination)["repository"] == root.as_uri()
    assert cli.main(["init", "--workspace", str(tmp_path / "dev"), "--source-root", str(root)]) == 0
    assert "Download\n" not in capsys.readouterr().out
    with pytest.raises(SystemExit):
        cli.main(["list", "--available", "--workspace", str(destination)])


@pytest.mark.parametrize("selection", [[], ["--all", "alpha"]])
def test_download_requires_ids_or_all(tmp_path: Path, capsys: pytest.CaptureFixture[str], selection: list[str]) -> None:
    """Reject absent and conflicting download selections before creating a workspace.

    Args:
        tmp_path: Temporary test directory.
        capsys: Captured standard streams.
        selection: Selected command arguments.
    """
    destination = tmp_path / "workspace"
    with pytest.raises(SystemExit, match="2"):
        cli.main(["download", "--output", str(destination), *selection])
    assert "Choose example or series IDs, or --all" in capsys.readouterr().err
    assert not destination.exists()


@pytest.mark.parametrize("explicit_output", [False, True])
def test_download_all_catalog_examples(
    release: tuple[Path, Path],
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    explicit_output: bool,
) -> None:
    """Download every catalog example through the CLI.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        explicit_output: Whether the output directory is explicit.
    """
    from isaacsim_cli.core import workspace

    _, path = release
    destination = tmp_path / "workspace"
    destination.mkdir()
    monkeypatch.chdir(destination)
    flags = ["--output", str(destination)] if explicit_output else ["--yes"]
    assert cli.main(["download", "--release-url", path.as_uri(), *flags, "--all"]) == 0
    assert cli.main(["download", "--all"]) == 0
    assert workspace.load_workspace(destination)["examples"] == [
        "alpha",
        "beta",
        "unused",
    ]
    assert all(
        (destination / f"source/examples/libraries/{name}/isaacsim.toml").is_file()
        for name in ("alpha", "beta", "unused")
    )


def test_build_and_run_acquire_sources_and_preserve_workspace_edits(
    release: tuple[Path, Path],
    wheel_index: Any,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capfd: pytest.CaptureFixture[str],
) -> None:
    """Check build and run acquire sources and preserve workspace edits.

    Args:
        release: Published release fixture.
        wheel_index: Offline wheel index fixture.
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        capfd: Captured file descriptors.
    """
    from isaacsim_cli.core import workspace
    from isaacsim_cli.core.backend import emit_terminal
    from isaacsim_cli.core.wheels import WheelBackend
    from rich.console import Console

    active = []
    stream = WheelBackend._stream_command

    @contextmanager
    def tracked_status(*args: Any, **kwargs: Any) -> Iterator[Any]:
        active.append(True)
        try:
            yield SimpleNamespace(update=lambda message: None)
        finally:
            active.pop()

    async def checked_stream(backend: Any, command: list[str], emit: Callable[[str], None]) -> int:
        operation = read_request(Path(command[-1])).operation if str(backend.worker) in command else None
        if operation == "build":
            assert active
            emit("[red]literal setup[/red] :warning:\n")
        elif operation in {"run", "test"}:
            assert not active
            assert (emit is emit_terminal) == (operation == "run")
        return await stream(backend, command, emit)

    monkeypatch.setattr(Console, "status", tracked_status)
    monkeypatch.setattr(WheelBackend, "_stream_command", checked_stream)

    source, catalog = release
    monkeypatch.setattr(release_module, "files", lambda package: catalog.parent)
    destination = tmp_path / "workspace"
    assert cli.main(["build", "alpha", "--workspace", str(destination), "--yes"]) == 0
    output = capfd.readouterr().out
    assert "[red]literal setup[/red] :warning:" in output and "VALUE 42" not in output
    phases = ["Download", "Build", "Build complete"]
    assert [output.index(phase) for phase in phases] == sorted(output.index(phase) for phase in phases)
    assert output.count("Download\n") == output.count("Build\n") == 1
    assert "\x1b[" not in output
    assert cli.main(["run", "alpha", "--workspace", str(destination)]) == 0
    output = capfd.readouterr().out
    assert "Run\n" in output and "Download\n" not in output and "Build\n" not in output
    example = destination / "source/examples/libraries/alpha/main.py"
    manifest = example.with_name("isaacsim.toml")
    manifest.write_text(manifest.read_text() + '\n[[test]]\nname="smoke"\nstdout_contains=["VALUE 42"]\n')
    assert cli.main(["build", "alpha", "--workspace", str(destination)]) == 0
    assert "Build\n" in capfd.readouterr().out
    assert cli.main(["test", "alpha:smoke", "--workspace", str(destination)]) == 0
    assert "Test\n" in capfd.readouterr().out
    original = example.read_text()
    example.write_text("import json, sys; print(json.dumps(sys.argv[1:])); sys.exit(9)\n")
    arguments = ["--", "--workspace", "two words", "", "$(literal)"]
    assert cli.main(["run", "alpha", "--workspace", str(destination), "--", *arguments]) == 9
    assert json.dumps(arguments) in capfd.readouterr().out
    assert cli.main(["test", "alpha:smoke", "--workspace", str(destination)]) != 0
    example.write_text(original)
    edited = example.read_text() + "\n# Local edit\n"
    example.write_text(edited)
    capfd.readouterr()
    assert cli.main(["run", "--workspace", str(destination), "beta"]) != 0
    failed = capfd.readouterr().out
    assert "VALUE 42" not in failed and "Build complete" not in failed
    assert not active
    # The shared environment stays unready until the requested union can be installed.
    assert cli.main(["run", "alpha", "--workspace", str(destination)]) != 0
    wheel_index[1]("extra", "2.0", {"extra/__init__.py": b""})
    assert cli.main(["run", "--workspace", str(destination), "beta"]) == 0
    assert cli.main(["run", "alpha", "--workspace", str(destination)]) == 0
    assert example.read_text() == edited
    assert workspace.load_workspace(destination)["examples"] == ["alpha", "beta"]
    custom = example.parent.with_name("custom")
    shutil.copytree(example.parent, custom)
    manifest = custom / "isaacsim.toml"
    manifest.write_text(manifest.read_text().replace('id="alpha"', 'id="custom"'))
    assert cli.main(["run", "custom", "--workspace", str(destination)]) == 0
    local = tmp_path / "local"
    assert cli.main(["init", "--workspace", str(local), "--source-root", str(source)]) == 0
    monkeypatch.setattr(
        workspace,
        "add_examples",
        lambda *args, **kwargs: pytest.fail("Must retain live sources"),
    )
    assert cli.main(["run", "alpha", "--workspace", str(local)]) == 0


@pytest.mark.parametrize("workspace", [False, True])
def test_dependency_options_dispatch(tmp_path: Path, monkeypatch: pytest.MonkeyPatch, workspace: bool) -> None:
    """Overrides reach either backend without consuming arguments after --.

    Args:
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        workspace: Whether to use a saved workspace.
    """
    flags = ["--python-override", "demo==2", "--allow-incompatible-dependencies"]
    arguments = ["alpha", "--", "--python-override", "literal"]
    if workspace:

        async def execute(
            backend: Any,
            command: str,
            selector: str,
            forwarded: tuple[str, ...],
            python: Any,
            **options: Any,
        ) -> int:
            assert backend == tmp_path
            assert selector == "alpha" and forwarded == ("--python-override", "literal")
            assert options == {
                "overrides": ("demo==2",),
                "allow_incompatible": True,
                "sdk_prefixes": [tmp_path],
                "yes": False,
            }
            return 17

        monkeypatch.setattr(cli, "_run_command", execute)
        location = ["--workspace", str(tmp_path), "--sdk-prefix", str(tmp_path)]
    else:

        def execute(root: Path, request: ExampleRequest, python: str | None = None) -> int:
            assert root == tmp_path
            assert request.selectors == ("alpha",)
            assert request.arguments == ("--python-override", "literal")
            assert (request.python_overrides, request.allow_incompatible_dependencies) == (("demo==2",), True)
            return 17

        monkeypatch.setattr(cli, "run_in_checkout", execute)
        location = ["--source-root", str(tmp_path)]
    assert cli.main(["run", *location, *flags, *arguments]) == 17


def test_sdk_prefix_requires_workspace_or_wheel_mode(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """Reject an SDK prefix for a checkout build, which has no installed environment.

    Args:
        tmp_path: Temporary test directory.
        capsys: Captured standard streams.
    """
    with pytest.raises(SystemExit) as exit_info:
        cli.main(["build", "--source-root", str(tmp_path), "--sdk-prefix", "/sdk", "alpha"])
    assert exit_info.value.code == 2
    assert "requires a workspace or wheel mode" in capsys.readouterr().err


@pytest.mark.parametrize(
    ("argv", "message"),
    [
        (["list", "extra"], "Unrecognized arguments: extra"),
        (["build", "--allow-incompatible-dependencies", "alpha"], "requires --python-override"),
        (["build", "--workspace", ".", "--config", "Debug", "alpha"], "saved release configuration"),
        (["build", "--workspace", ".", "--build-jobs", "0", "alpha"], "require a source checkout"),
    ],
)
def test_usage_errors_exit_with_status_two(
    argv: list[str], message: str, capsys: pytest.CaptureFixture[str], monkeypatch: pytest.MonkeyPatch
) -> None:
    """Report argument errors with usage text and status 2, unlike runtime failures.

    Args:
        argv: Invalid command line.
        message: Expected error text.
        capsys: Captured standard streams.
        monkeypatch: Pytest monkeypatch fixture.
    """
    monkeypatch.setattr(cli, "find_checkout_root", lambda path: None)
    with pytest.raises(SystemExit) as raised:
        cli.main(argv)
    assert raised.value.code == 2
    assert message in capsys.readouterr().err


@pytest.mark.parametrize("command", ["run", "build", "test"])
def test_terminal_commands_select_workspace_then_checkout_then_cwd(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, command: str
) -> None:
    """Explicit locations win, then a current workspace, the CLI checkout, and the current directory.

    Args:
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        command: Command under test.
    """
    package = make_checkout(tmp_path / "checkout")
    other = make_checkout(tmp_path / "other").parent.parent
    monkeypatch.setattr(cli, "__file__", str(package / "main.py"))
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(cli, "_prepare_checkout", lambda backend, selectors: 0)
    checkouts = []
    workspaces = []
    monkeypatch.setattr(cli, "run_in_checkout", lambda root, *_: checkouts.append(root) or 17)

    async def execute(
        workspace: Path, selected: str, selector: str, arguments: tuple[str, ...], python: str, **extras: object
    ) -> int:
        assert arguments == ()
        workspaces.append((workspace, selected, selector))
        return 19

    monkeypatch.setattr(cli, "_run_command", execute)
    assert cli.main([command, "alpha"]) == 17
    assert cli.main([command, "--source-root", "other", "alpha"]) == 17
    assert checkouts == [tmp_path / "checkout", other]
    assert cli.main([command, "--workspace", "chosen", "alpha"]) == 19
    (tmp_path / "workspace.json").write_text("{}")
    assert cli.main([command, "alpha"]) == 19
    assert cli.main([command, "--source-root", "other", "alpha"]) == 17
    monkeypatch.setattr(cli, "__file__", str(tmp_path / "site-packages/isaacsim_cli/main.py"))
    (tmp_path / "workspace.json").unlink()
    assert cli.main([command, "alpha"]) == 19
    assert workspaces == [(Path("chosen"), command, "alpha"), *[(tmp_path, command, "alpha")] * 2]
    assert checkouts[2:] == [other]


def test_acquisition_commands_do_not_inherit_the_cli_checkout(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """``download`` keeps the published catalog when the CLI runs from a checkout.

    Args:
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
    """
    package = make_checkout(tmp_path / "checkout")
    monkeypatch.setattr(cli, "__file__", str(package / "main.py"))
    monkeypatch.chdir(tmp_path)
    calls = []

    async def add_examples(destination: Path, selectors: list[str], **options: object) -> None:
        calls.append((destination, selectors, options))

    monkeypatch.setattr("isaacsim_cli.core.workspace.add_examples", add_examples)
    assert cli.main(["download", "--output", "target", "alpha"]) == 0
    assert calls[0][:2] == (Path("target"), ["alpha"])
    assert "source_root" not in calls[0][2] and calls[0][2]["release_url"] is None


@pytest.mark.parametrize(
    ("readiness", "prepare_status", "expected"),
    [([False], 5, 5), ([False, False], 0, 1)],
)
def test_checkout_build_stops_when_native_preparation_fails_or_leaves_libraries_unready(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    readiness: list[bool],
    prepare_status: int,
    expected: int,
) -> None:
    """Stop before building checkout examples when the library driver fails or readiness does not recover.

    Args:
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        readiness: Successive readiness results.
        prepare_status: Library driver exit code.
        expected: CLI exit code.
    """
    from isaacsim_cli.core.models import Readiness

    package = make_checkout(tmp_path / "checkout")
    monkeypatch.setattr(cli, "__file__", str(package / "main.py"))
    monkeypatch.chdir(tmp_path)
    calls = []

    async def check_ready(backend: Any, example_id: str | None = None) -> Readiness:
        calls.append(("check", backend.root, backend.config))
        return Readiness(readiness.pop(0), "Developer build is stale.", "", "Rebuild details")

    async def read_json(backend: Any, request: ExampleRequest) -> dict:
        calls.append((request.operation, request.requirements_action, request.selectors))
        return {"schema_version": 2}

    async def prepare(backend: Any, emit: Callable[[str], None], example_id: str | None = None, **_: object) -> int:
        calls.append(("prepare", emit))
        return prepare_status

    monkeypatch.setattr(cli.LocalBackend, "check_ready", check_ready)
    monkeypatch.setattr(cli.LocalBackend, "_read_json", read_json)
    monkeypatch.setattr(cli.LocalBackend, "prepare", prepare)
    monkeypatch.setattr(cli, "run_in_checkout", lambda root, *arguments: calls.append(("build", *arguments)) or 0)
    assert cli.main(["build", "--config", "Debug", "alpha"]) == expected
    root = (tmp_path / "checkout").resolve()
    assert calls[0] == ("check", root, "Debug")
    assert calls[1:3] == [("requirements", "build", ("alpha",)), ("prepare", cli.emit_terminal)]
    assert not any(call[0] == "build" for call in calls)


@pytest.mark.parametrize("ready", [True, False])
def test_checkout_build_checks_readiness_with_build_options_but_prepares_only_the_configuration(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, ready: bool
) -> None:
    """Check effective options and prepare only the configuration when explicit-source libraries are unready.

    Args:
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        ready: Whether the libraries are ready before the public build.
    """
    package = make_checkout(tmp_path / "checkout")
    (tmp_path / "checkout/tools").mkdir()
    (tmp_path / "checkout/tools/pixi_run.py").touch()
    monkeypatch.setattr(cli, "__file__", str(package / "main.py"))
    monkeypatch.chdir(tmp_path)
    checks, prepared, built = [], [], []
    readiness = [ready, True]

    async def read_json(backend: Any, request: ExampleRequest) -> dict[str, object]:
        checks.append(request)
        if request.operation == "requirements":
            return {"schema_version": 2}
        ready = readiness.pop(0)
        return {
            "schema_version": 1,
            "ready": ready,
            "message": "",
            "instructions": "",
            "details": "",
            "runnable_examples": [],
        }

    async def stream_command(backend: Any, command: list[str], emit: Callable[[str], None]) -> int:
        prepared.append(command[2:])
        return 0

    monkeypatch.setattr(cli.LocalBackend, "_read_json", read_json)
    monkeypatch.setattr(cli.LocalBackend, "_stream_command", stream_command)
    monkeypatch.setattr(cli, "run_in_checkout", lambda *arguments: built.append(arguments) or 0)
    arguments = [
        "build",
        "--source-root",
        str(tmp_path / "checkout"),
        "--config",
        "Debug",
        "--build-root",
        "relative",
        "--python-override",
        "numpy==2.2.0",
    ]
    assert cli.main([*arguments, "--allow-incompatible-dependencies", "alpha"]) == 0
    build_root = str(tmp_path / "relative")
    from dataclasses import replace

    check = ExampleRequest(
        "check",
        str(tmp_path / "checkout"),
        config="Debug",
        environment="dev",
        build_root=build_root,
        python_overrides=("numpy==2.2.0",),
        allow_incompatible_dependencies=True,
    )
    requirements = replace(check, operation="requirements", requirements_action="build", selectors=("alpha",))
    assert checks == ([check] if ready else [check, requirements, check])
    assert prepared == ([] if ready else [[str(tmp_path / "checkout/tools/pixi_run.py"), "libraries", "--", "-d"]])
    assert built[0][1] == replace(check, operation="build", selectors=("alpha",))


def test_checkout_build_reports_readiness_failures_without_native_build(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """A failing readiness check is a diagnostic, not a request to rebuild native libraries.

    Args:
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        capsys: Captured standard streams.
    """
    package = make_checkout(tmp_path / "checkout")
    monkeypatch.setattr(cli, "__file__", str(package / "main.py"))
    monkeypatch.chdir(tmp_path)

    async def check_ready(backend: Any, example_id: str | None = None) -> None:
        raise BackendError("runner crashed")

    monkeypatch.setattr(cli.LocalBackend, "check_ready", check_ready)
    monkeypatch.setattr(cli.LocalBackend, "prepare", lambda *_: pytest.fail("prepared after a check failure"))
    monkeypatch.setattr(cli, "run_in_checkout", lambda *_: pytest.fail("built after a check failure"))
    assert cli.main(["build", "alpha"]) == 1
    assert "runner crashed" in capsys.readouterr().err


def test_checkout_build_without_selectors_reads_examples_before_native_build(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """Building all examples of a checkout without an SDK reports unreadable manifests before any native build.

    Args:
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        capsys: Captured standard streams.
    """
    from isaacsim_cli.core.models import Readiness

    package = make_checkout(tmp_path / "checkout")
    monkeypatch.setattr(cli, "__file__", str(package / "main.py"))
    monkeypatch.chdir(tmp_path)
    actions = []

    async def check_ready(backend: Any, example_id: str | None = None) -> Readiness:
        return Readiness(False, "Developer build is missing.", "", "")

    async def read_json(backend: Any, request: ExampleRequest) -> None:
        actions.append(request.operation)
        raise BackendError("Cannot read example manifest: alpha/example.toml")

    monkeypatch.setattr(cli.LocalBackend, "check_ready", check_ready)
    monkeypatch.setattr(cli.LocalBackend, "_read_json", read_json)
    monkeypatch.setattr(cli.LocalBackend, "prepare", lambda *_: pytest.fail("prepared unreadable examples"))
    monkeypatch.setattr(cli, "run_in_checkout", lambda *_: pytest.fail("built unreadable examples"))
    assert cli.main(["build"]) == 1
    assert actions == ["list"]
    assert "Cannot read example manifest" in capsys.readouterr().err


@pytest.mark.skipif(os.name == "nt" or os.geteuid() == 0, reason="Directory permissions do not restrict this user")
def test_checkout_build_without_selectors_stops_on_unreadable_example_directory(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """The checkout runner's discovery fails on an unreadable example directory instead of building the rest.

    Args:
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        capsys: Captured standard streams.
    """
    from isaacsim_cli.core.models import Readiness

    checkout = tmp_path / "checkout"
    for name in ("core",):
        shutil.copytree(
            REPOSITORY / "source/cli" / name,
            checkout / "source/cli" / name,
            ignore=shutil.ignore_patterns("__pycache__"),
        )
    example = checkout / "source/examples/libraries/demo"
    example.mkdir(parents=True)
    (example / "README.md").write_text("# Demo\n", encoding="utf-8")
    (example / "main.py").write_text("print('ok')\n", encoding="utf-8")
    (example / "isaacsim.toml").write_text(
        'id = "demo"\ntitle = "Demo"\nsummary = "Demo."\nowners = ["isaacsim.common.logging"]\npublished = true\n'
        '[build]\nadapter = "none"\n[run]\nadapter = "python"\npath = "main.py"\n'
        '[requirements]\nsystem = ["python"]\nmodules = [{ name = "isaacsim_common", surfaces = ["python"] }]\n',
        encoding="utf-8",
    )
    unreadable = checkout / "source/examples/libraries/hidden"
    unreadable.mkdir()

    async def check_ready(backend: Any, example_id: str | None = None) -> Readiness:
        return Readiness(False, "Developer build is missing.", "", "")

    monkeypatch.setattr(cli.LocalBackend, "check_ready", check_ready)
    monkeypatch.setattr(cli.LocalBackend, "prepare", lambda *_: pytest.fail("prepared a partial example listing"))
    monkeypatch.setattr(cli, "run_in_checkout", lambda *_: pytest.fail("built a partial example listing"))
    unreadable.chmod(0)
    try:
        assert cli.main(["build", "--source-root", str(checkout)]) == 1
    finally:
        unreadable.chmod(0o700)
    assert "Permission denied" in capsys.readouterr().err


@pytest.mark.parametrize(
    ("selectors", "message"),
    [
        (["nonexistent.example"], "Unknown example ID: nonexistent.example"),
        (["alpha", "alpha"], "Example selectors must not contain duplicates"),
    ],
)
def test_checkout_build_rejects_invalid_selectors_before_native_build(
    selectors: list[str], message: str, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """The checkout runner rejects unknown or duplicate selectors before the library driver can run.

    Args:
        selectors: Invalid example selectors.
        message: Expected runner error.
        monkeypatch: Pytest monkeypatch fixture.
        capsys: Captured standard streams.
    """
    from isaacsim_cli.core.models import Readiness

    async def check_ready(backend: Any, example_id: str | None = None) -> Readiness:
        return Readiness(False, "Developer build is missing.", "", "")

    monkeypatch.setattr(cli.LocalBackend, "check_ready", check_ready)
    monkeypatch.setattr(cli.LocalBackend, "prepare", lambda *_: pytest.fail("prepared invalid selectors"))
    monkeypatch.setattr(cli, "run_in_checkout", lambda *_: pytest.fail("built invalid selectors"))
    assert cli.main(["build", "--source-root", str(REPOSITORY), *selectors]) == 1
    assert message in capsys.readouterr().err


@pytest.mark.parametrize(
    "command,nonempty,answers,interactive,yes,created",
    [
        ("build", False, [False], True, False, False),
        ("build", False, [True], True, False, True),
        ("run", True, [True, False], True, False, False),
        ("test", True, [True, True], True, False, True),
        ("run", False, [], False, False, False),
        ("run", True, [], False, True, True),
        ("download", False, [False], True, False, False),
        ("download", False, [True], True, False, True),
        ("download", True, [True, False], True, False, False),
        ("download", True, [True, True], True, False, True),
        ("download", False, [], False, False, False),
        ("download", True, [], False, True, True),
    ],
)
def test_workspace_initialization_confirmation(
    release: tuple[Path, Path],
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    command: str,
    nonempty: bool,
    answers: list[bool],
    interactive: bool,
    yes: bool,
    created: bool,
) -> None:
    """Check workspace initialization confirmation.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        command: Command under test.
        nonempty: Whether the destination has user files.
        answers: Answers returned by confirmation prompts.
        interactive: Whether standard input is interactive.
        yes: Whether initialization is confirmed.
        created: Whether initialization should proceed.
    """
    from isaacsim_cli.core.wheels import WheelBackend

    _, catalog = release
    destination = tmp_path / "workspace"
    destination.mkdir()
    if nonempty:
        (destination / "notes.txt").write_text("Keep me")
    monkeypatch.chdir(destination)
    monkeypatch.setattr(cli, "find_checkout_root", lambda path: None)
    monkeypatch.setattr(release_module, "files", lambda package: catalog.parent)
    monkeypatch.setattr(sys.stdin, "isatty", lambda: interactive)
    prompts, remaining = [], iter(answers)

    def confirm(prompt: str, **kwargs: Any) -> bool:
        prompts.append(prompt)
        return next(remaining)

    async def prepare(*args: Any, **kwargs: Any) -> int:
        return 17  # Initialization is the concern here; wheel preparation has integration coverage.

    monkeypatch.setattr(Confirm, "ask", confirm)
    monkeypatch.setattr(WheelBackend, "prepare", prepare)
    arguments = [command, "alpha", *(["--yes"] if yes else [])]
    if not interactive and not yes:
        assert cli.main(arguments) == 1
    else:
        assert cli.main(arguments) == ((0 if command == "download" else 17) if created else 1)
    assert len(prompts) == len(answers)
    assert (destination / "workspace.json").is_file() == created
    assert Path.cwd() == destination
    if nonempty:
        assert (destination / "notes.txt").read_text() == "Keep me"
    if created:
        monkeypatch.setattr(
            Confirm,
            "ask",
            lambda *args, **kwargs: pytest.fail("Existing workspace must not prompt"),
        )
        assert cli.main(["build", "alpha"]) == 17
        assert cli.main(["download", "alpha"]) == 0


@pytest.mark.parametrize("command", ["run", "download"])
@pytest.mark.parametrize("marker", ["workspace.json", "release.json"])
def test_invalid_workspace_metadata_never_prompts_or_reinitializes(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, marker: str, command: str
) -> None:
    """Check invalid workspace metadata never prompts or reinitializes.

    Args:
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        marker: Workspace metadata filename.
        command: Command under test.
    """
    monkeypatch.chdir(tmp_path)
    metadata = tmp_path / marker
    metadata.write_text("invalid metadata")
    monkeypatch.setattr(
        Confirm,
        "ask",
        lambda *args, **kwargs: pytest.fail("Invalid metadata must not prompt"),
    )
    assert cli.main([command, "alpha", "--yes"]) == 1
    assert metadata.read_text() == "invalid metadata"
    assert set(tmp_path.iterdir()) == {metadata}


@pytest.mark.skipif(os.name == "nt", reason="POSIX signals")
@pytest.mark.parametrize("name", ["SIGTERM", "SIGHUP"])
def test_termination_signals_take_the_interrupt_path(monkeypatch: pytest.MonkeyPatch, name: str) -> None:
    """Treat termination like Ctrl-C so owned subprocess cleanup runs.

    Args:
        monkeypatch: Pytest monkeypatch fixture.
        name: Termination signal under test.
    """
    sig = getattr(signal, name)
    before = signal.getsignal(sig)

    def dispatch(argv: list[str] | None, *_: object) -> int:
        os.kill(os.getpid(), sig)
        time.sleep(5)
        return 0

    monkeypatch.setattr(cli, "_dispatch", dispatch)
    assert cli.main([]) == 130
    assert signal.getsignal(sig) == before


@pytest.mark.skipif(os.name == "nt", reason="POSIX signals")
def test_termination_signal_interrupts_when_sigint_is_ignored(monkeypatch: pytest.MonkeyPatch) -> None:
    """Exit with 130 on SIGTERM even when the caller started the CLI with SIGINT ignored.

    Args:
        monkeypatch: Pytest monkeypatch fixture.
    """
    before = signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:

        def dispatch(argv: list[str] | None, *_: object) -> int:
            os.kill(os.getpid(), signal.SIGTERM)
            time.sleep(5)
            return 0

        monkeypatch.setattr(cli, "_dispatch", dispatch)
        assert cli.main([]) == 130
    finally:
        signal.signal(signal.SIGINT, before)


def test_main_runs_outside_the_main_thread(monkeypatch: pytest.MonkeyPatch) -> None:
    """Skip signal handlers instead of failing when the CLI runs in a worker thread.

    Args:
        monkeypatch: Pytest monkeypatch fixture.
    """
    monkeypatch.setattr(cli, "_dispatch", lambda argv, *_: 7)
    results = []
    thread = threading.Thread(target=lambda: results.append(cli.main([])))
    thread.start()
    thread.join()
    assert results == [7]


def test_runtime_failures_exit_one_and_programming_errors_propagate(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """Print actionable failures without a usage error, and keep unexpected exceptions visible.

    Args:
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        capsys: Captured standard streams.
    """
    from isaacsim_cli.core import workspace

    arguments = ["init", "--workspace", str(tmp_path / "workspace"), "--source-root", str(tmp_path)]
    for raised, expected in ((BackendError("broken release"), 1), (KeyboardInterrupt(), 130)):

        async def create(*args: Any, error: BaseException = raised, **kwargs: Any) -> dict:
            raise error

        monkeypatch.setattr(workspace, "init_development_workspace", create)
        assert cli.main(arguments) == expected
    captured = capsys.readouterr().err
    assert "Error: broken release" in captured and "usage:" not in captured

    async def broken(*args: Any, **kwargs: Any) -> dict:
        raise KeyError("selectors")

    monkeypatch.setattr(workspace, "init_development_workspace", broken)
    with pytest.raises(KeyError):
        cli.main(arguments)


@pytest.mark.parametrize("interactive", [False, True])
def test_tui_workspace_option_requires_confirmation_before_creating(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, interactive: bool
) -> None:
    """Leave a mistyped workspace path untouched without a terminal or an explicit answer.

    Args:
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        interactive: Whether a terminal is available and the user declines.
    """
    from isaacsim_cli.core import workspace

    async def create(*args: Any, **kwargs: Any) -> dict:
        pytest.fail("A declined or non-interactive request must not create a workspace")

    monkeypatch.setattr(workspace, "add_examples", create)
    monkeypatch.setattr(sys.stdin, "isatty", lambda: interactive)
    monkeypatch.setattr(sys.stdout, "isatty", lambda: interactive)
    monkeypatch.setattr(Confirm, "ask", lambda *args, **kwargs: False)
    arguments = ["tui", "--workspace", str(tmp_path / "typo")]
    if interactive:
        assert cli.main(arguments) == 1
    else:
        with pytest.raises(SystemExit, match="2"):
            cli.main(arguments)
    assert not (tmp_path / "typo").exists()
