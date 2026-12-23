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

"""Create projects from library selections and run them through the example runner."""

import asyncio
import contextlib
import json
import subprocess
import sys
import tomllib
from pathlib import Path
from typing import Any

import pytest
from isaacsim_cli import main as cli
from isaacsim_cli.core import project, selection, workspace
from isaacsim_cli.core.models import TEMPLATES, BackendError
from isaacsim_cli.core.wheels import WheelBackend, host_platform

REPOSITORY = Path(__file__).resolve().parents[3]


@pytest.fixture
def empty_workspace(release: tuple[Path, Path], tmp_path: Path, packages: dict[str, dict]) -> Path:
    """An initialized workspace whose saved catalog holds the real library graph.

    Args:
        release: Tuple of source root and release.json paths.
        tmp_path: Pytest temporary directory fixture.
        packages: Real library graph.

    Returns:
        Path to the created workspace.
    """
    destination = tmp_path / "workspace"
    asyncio.run(workspace.add_examples(destination, [], release_url=release[1].as_uri()))
    document = json.loads((destination / "release.json").read_text())
    document["packages"] = packages
    sdks = {name.replace("-", "_"): {"url": ""} for name in document["packages"] if "schema" not in name}
    document["sdks"] = {host_platform(): sdks}
    (destination / "release.json").write_text(json.dumps(document))
    return destination


def _create(
    destination: Path, name: str, *libraries: str, template: str = "python"
) -> tuple[Path, selection.Resolution]:
    return asyncio.run(project.create_project(destination, name, template, libraries))


def test_project_loads_in_the_real_runner(empty_workspace: Path) -> None:
    """Verify created projects appear in the catalog and are runner-compatible.

    Args:
        empty_workspace: Initialized test workspace.
    """
    target, result = _create(empty_workspace, "my_app", "isaacsim-client", "isaacsim_physics")
    assert target == empty_workspace / "source/examples/libraries/projects/my_app"
    assert sorted(path.name for path in target.iterdir()) == ["README.md", "isaacsim.toml", "main.py"]
    manifest = tomllib.loads((target / "isaacsim.toml").read_text())
    assert manifest["id"] == "my_app"
    modules = ["isaacsim_common", "isaacsim_client", "isaacsim_physics"]
    assert [item["name"] for item in manifest["requirements"]["modules"]] == modules
    assert result.warnings and "PhysX" in result.warnings[0]
    assert (empty_workspace / project.SYSTEM_REQUIREMENTS).is_file()
    catalog = asyncio.run(WheelBackend.from_workspace(empty_workspace).discover())
    assert "my_app" in {item.id for item in catalog.examples}
    assert not list(empty_workspace.rglob("__pycache__"))


@pytest.mark.parametrize("template", TEMPLATES)
def test_templates_copy_hello_world_under_the_project_name(empty_workspace: Path, template: str) -> None:
    """Verify each template is the hello_world example renamed to the project.

    Args:
        empty_workspace: Initialized test workspace.
        template: Project template.
    """
    target, _ = _create(empty_workspace, "robot", "isaacsim_client", template=template)
    hello = REPOSITORY / project.HELLO_WORLD / template
    assert sorted(path.name for path in target.iterdir()) == sorted(path.name for path in hello.iterdir())
    assert not any("hello_world" in path.read_text() for path in target.iterdir())
    manifest = tomllib.loads((target / "isaacsim.toml").read_text())
    assert manifest["id"] == "robot" and "isaacsim.examples.robot" in manifest["test"][0]["stdout_contains"][0]
    surface = "python" if template == "python" else "native_sdk"
    assert manifest["requirements"]["modules"][1] == {"name": "isaacsim_client", "surfaces": [surface]}


def test_native_templates_need_sdks(empty_workspace: Path) -> None:
    """Verify native templates reject libraries without a native SDK.

    Args:
        empty_workspace: Initialized test workspace.
    """
    with pytest.raises(BackendError, match="lack: isaacsim_robot_schema"):
        _create(empty_workspace, "robot", "isaacsim_robot_schema", template="cpp")
    assert _create(empty_workspace, "schema", "isaacsim_robot_schema")[0].is_dir()


@pytest.mark.parametrize("name", ["", "My_App", "1app", "../escape", "build", "dist", "alpha"])
def test_bad_names_are_rejected_before_anything_is_written(empty_workspace: Path, name: str) -> None:
    """Verify invalid project names are rejected without filesystem changes.

    Args:
        empty_workspace: Initialized test workspace.
        name: Project name to test.
    """
    with pytest.raises(BackendError):
        _create(empty_workspace, name, "isaacsim_common")
    assert not (empty_workspace / "source").exists()


def test_bad_selection_writes_nothing(empty_workspace: Path) -> None:
    """Verify invalid library selections are rejected without filesystem changes.

    Args:
        empty_workspace: Initialized test workspace.
    """
    with pytest.raises(BackendError, match="Unknown library: isaacsim_clinet. Did you mean isaacsim_client"):
        _create(empty_workspace, "app", "isaacsim_clinet")
    assert not (empty_workspace / "source").exists()


def test_existing_project_is_preserved(empty_workspace: Path) -> None:
    """Verify attempting to create over an existing project fails cleanly.

    Args:
        empty_workspace: Initialized test workspace.
    """
    target, _ = _create(empty_workspace, "app", "isaacsim_common")
    (target / "main.py").write_text("# mine\n")
    with pytest.raises(BackendError, match="Preserving existing project"):
        _create(empty_workspace, "app", "isaacsim_usd")
    assert (target / "main.py").read_text() == "# mine\n"


def test_failed_validation_rolls_everything_back(empty_workspace: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Verify validation failures roll back all filesystem changes.

    Args:
        empty_workspace: Initialized test workspace.
        monkeypatch: Pytest monkeypatch fixture.
    """

    async def reject(self: WheelBackend, action: str, example_id: str) -> None:
        raise BackendError("runner rejected the project")

    monkeypatch.setattr(WheelBackend, "validate_action", reject)
    with pytest.raises(BackendError, match="runner rejected"):
        _create(empty_workspace, "app", "isaacsim_common")
    assert not list((empty_workspace / project.PROJECTS).iterdir())
    assert not [path for path in empty_workspace.iterdir() if path.name.startswith(".isaacsim-common-")]


def test_cli_dry_run_shows_reasons_and_writes_nothing(
    empty_workspace: Path, capsys: pytest.CaptureFixture[str], monkeypatch: pytest.MonkeyPatch
) -> None:
    """Verify dry-run shows dependency reasons without creating files.

    Args:
        empty_workspace: Initialized test workspace.
        capsys: Pytest output capture fixture.
        monkeypatch: Pytest monkeypatch fixture.
    """
    monkeypatch.setenv("COLUMNS", "240")
    before = sorted(empty_workspace.rglob("*"))
    command = ["create", "app", "--template", "python", "--libs", "isaacsim_viewports", "--lib", "isaacsim_physics"]
    command += ["--workspace", str(empty_workspace)]
    assert cli.main([*command, "--dry-run"]) == 0
    output = capsys.readouterr().out
    assert "needed by isaacsim_viewports" in output
    assert "isaacsim_client" in output and "Warning" in output
    assert (
        "Equivalent command: isaacsim-cli create app --template python --libs isaacsim_physics isaacsim_viewports"
        in output
    )
    assert sorted(empty_workspace.rglob("*")) == before


def test_cli_creates_a_project_and_points_to_run(empty_workspace: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """Verify CLI create command produces a runnable project.

    Args:
        empty_workspace: Initialized test workspace.
        capsys: Pytest output capture fixture.
    """
    arguments = [
        "create",
        "app",
        "--template",
        "python",
        "--libs",
        "isaacsim_client",
        "--workspace",
        str(empty_workspace),
    ]
    assert cli.main(arguments) == 0
    output = capsys.readouterr().out
    assert str(Path("projects/app")) in output and "isaacsim-cli run app" in output
    assert "needed by isaacsim_client" in output
    assert (empty_workspace / "source/examples/libraries/projects/app/isaacsim.toml").is_file()


def test_cli_reports_usage_errors(empty_workspace: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """Verify CLI reports clear errors for invalid inputs.

    Args:
        empty_workspace: Initialized test workspace.
        capsys: Pytest output capture fixture.
    """
    for arguments, message in (
        (["create", "app", "--template", "c", "--workspace", str(empty_workspace)], "Select at least one library"),
        (
            ["create", "app", "--template", "c", "--lib", "isaacsim_common", "--bogus"],
            "Unrecognized arguments: --bogus",
        ),
        (["create", "app", "--libs", "isaacsim_common"], "--template"),
        (
            ["create", "App", "--template", "c", "--libs", "isaacsim_common", "--workspace", str(empty_workspace)],
            "Invalid",
        ),
    ):
        with pytest.raises(SystemExit) as error:
            cli.main(arguments)
        assert message in capsys.readouterr().err + str(error.value)
        assert error.value.code == 2


def test_create_never_imports_textual(empty_workspace: Path) -> None:
    """Verify CLI create command does not load TUI dependencies.

    Args:
        empty_workspace: Initialized test workspace.
    """
    code = (
        "import runpy, sys\n"
        f"runpy.run_path({str(Path(cli.__file__).parent / '_run.py')!r})['load_package']()\n"
        "from isaacsim_cli.main import main\n"
        "assert main(['create', 'app', '--template', 'python', '--libs', 'isaacsim_client', '--workspace', "
        f"{str(empty_workspace)!r}]) == 0\n"
        "assert 'textual' not in sys.modules, 'create imported textual'\n"
    )
    subprocess.run([sys.executable, "-c", code], check=True, cwd=REPOSITORY)


def _laid_out(app: Any, selector: str) -> bool:
    """Whether a click on the widget, at the point the pilot clicks, lands on it.

    Args:
        app: Application under test.
        selector: Selector of the widget on the current screen.

    Returns:
        True once the widget is mounted, laid out and on top at its region's origin.
    """
    from textual.errors import NoWidget

    # A pushed screen composes its children after it becomes current.
    found = app.screen.query(selector)
    if not found:
        return False
    widget = found.first()
    try:
        return app.get_widget_at(*widget.region.offset)[0] is widget
    except NoWidget:
        return False


async def test_tui_new_project_button_creates_and_lists_the_project(empty_workspace: Path) -> None:
    """Verify TUI new project workflow creates and selects the project.

    Args:
        empty_workspace: Initialized test workspace.
    """
    from isaacsim_cli.tui.app import ExamplesApp
    from isaacsim_cli.tui.create import CreateScreen
    from isaacsim_cli.tui.widgets import CatalogTree
    from textual.widgets import Button, Input, OptionList

    app = ExamplesApp(WheelBackend.from_workspace(empty_workspace))
    async with app.run_test(size=(120, 40)) as pilot:
        async with asyncio.timeout(30):
            while app._busy:
                await pilot.pause()
        assert not app.query_one("#new-project", Button).disabled
        assert await pilot.click("#new-project")
        # The pilot returns once the app looks idle, which does not promise that the pushed screen was laid out, or
        # that a click's message was handled: wait for each outcome.
        async with asyncio.timeout(30):
            while not isinstance(app.screen, CreateScreen) or not _laid_out(app, "#python"):
                await pilot.pause()
        app.screen.query_one("#project-name", Input).value = "picked"
        assert await pilot.click("#python")
        async with asyncio.timeout(30):
            while app.screen.template != "python":
                await pilot.pause()
        options = app.screen.query_one("#libraries", OptionList)
        options.focus()
        options.highlighted = options.get_option_index("isaacsim_client")
        await pilot.press("space", "ctrl+s")
        async with asyncio.timeout(30):
            while app._busy or app.selected is None or app.selected.id != "picked":
                await pilot.pause()
        assert (empty_workspace / project.PROJECTS / "picked/isaacsim.toml").is_file()
        assert str(app.query_one(CatalogTree).cursor_node.parent.label).startswith("My projects")


def test_tui_new_project_needs_a_workspace_catalog() -> None:
    """Verify TUI create button is disabled without a workspace."""
    from isaacsim_cli.tui.app import ExamplesApp

    backend = object.__new__(WheelBackend)
    backend.standalone = False
    assert not ExamplesApp(None)._can_create()
    assert ExamplesApp(backend)._can_create()


def test_duplicate_copies_an_example_under_a_new_id(empty_workspace: Path) -> None:
    """Verify duplicate creates a new project with modified metadata.

    Args:
        empty_workspace: Initialized test workspace.
    """
    source, _ = _create(empty_workspace, "base", "isaacsim_client")
    (source / "notes.txt").write_text("keep")
    target = asyncio.run(project.duplicate_project(empty_workspace, "libraries/projects/base", "copy_of_base"))
    assert target == empty_workspace / project.PROJECTS / "copy_of_base"
    manifest = tomllib.loads((target / "isaacsim.toml").read_text())
    assert manifest["id"] == "copy_of_base" and manifest["title"].endswith("(copy)")
    assert manifest["requirements"] == tomllib.loads((source / "isaacsim.toml").read_text())["requirements"]
    assert (target / "notes.txt").read_text() == "keep"
    ids = {item.id for item in asyncio.run(WheelBackend.from_workspace(empty_workspace).discover()).examples}
    assert {"base", "copy_of_base"} <= ids


def test_duplicate_rejects_bad_requests_and_leaves_nothing(empty_workspace: Path) -> None:
    """Verify duplicate rejects invalid inputs without filesystem changes.

    Args:
        empty_workspace: Initialized test workspace.
    """
    _create(empty_workspace, "base", "isaacsim_client")
    for path, name, message in (
        ("libraries/projects/base", "base", "Preserving existing"),
        ("libraries/projects/missing", "fresh", "not downloaded"),
    ):
        with pytest.raises(BackendError, match=message):
            asyncio.run(project.duplicate_project(empty_workspace, path, name))
    assert sorted(path.name for path in (empty_workspace / project.PROJECTS).iterdir()) == ["base"]


def test_editor_command_waits_for_terminal_editors(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Verify editor command parsing respects terminal editor blocking.

    Args:
        tmp_path: Pytest temporary directory fixture.
        monkeypatch: Pytest monkeypatch fixture.
    """
    monkeypatch.setattr(project.shutil, "which", lambda name: name)
    monkeypatch.setenv("VISUAL", "vim -p")
    assert project.editor_command(tmp_path) == (["vim", "-p", str(tmp_path)], True)


def test_editor_command_keeps_windows_paths(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Keep backslashes in Windows editor paths and drop the surrounding quotes.

    Args:
        tmp_path: Pytest temporary directory fixture.
        monkeypatch: Pytest monkeypatch fixture.
    """
    monkeypatch.setattr(project.sys, "platform", "win32")
    monkeypatch.setattr(project.shutil, "which", lambda name: name)
    monkeypatch.setenv("VISUAL", r'"C:\Program Files\Vim\vim.exe" -p')
    assert project.editor_command(tmp_path) == ([r"C:\Program Files\Vim\vim.exe", "-p", str(tmp_path)], True)


async def test_tui_duplicate_and_open_buttons(empty_workspace: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Verify TUI duplicate and open workflows launch the editor.

    Args:
        empty_workspace: Initialized test workspace.
        monkeypatch: Pytest monkeypatch fixture.
    """
    import subprocess

    from isaacsim_cli.tui.app import ExamplesApp
    from isaacsim_cli.tui.create import DuplicateScreen
    from isaacsim_cli.tui.widgets import CatalogBrowser
    from textual.widgets import Button, Input

    await project.create_project(empty_workspace, "base", "python", ["isaacsim_client"])
    opened: list[list[str]] = []
    monkeypatch.setenv("EDITOR", "myeditor")
    monkeypatch.setattr("shutil.which", lambda name: name)
    monkeypatch.setattr(subprocess, "run", lambda argv, **kwargs: opened.append(argv))
    app = ExamplesApp(WheelBackend.from_workspace(empty_workspace))
    monkeypatch.setattr(app, "suspend", contextlib.nullcontext)
    async with app.run_test(size=(120, 40)) as pilot:
        await pilot.pause()
        await asyncio.wait_for(app._operation_worker.wait(), 30)
        await pilot.pause()
        browser = app.query_one(CatalogBrowser)
        browser.set_catalog(browser._catalog, "base")
        async with asyncio.timeout(30):
            while app.selected is None or app.selected.id != "base":
                await pilot.pause()
        assert app.selected is not None and app.selected.id == "base"
        assert not app.query_one("#duplicate", Button).disabled
        await pilot.click("#open-editor")
        await pilot.pause()
        await asyncio.wait_for(app._operation_worker.wait(), 30)
        async with asyncio.timeout(30):
            while not opened or app._busy:
                await pilot.pause()
        assert opened == [["myeditor", str(empty_workspace / project.PROJECTS / "base")]]
        app.query_one("#duplicate", Button).press()
        async with asyncio.timeout(30):
            while not (isinstance(app.screen, DuplicateScreen) and isinstance(app.screen.focused, Input)):
                await pilot.pause()
        assert app.screen.query_one(Input).value == "base_copy"
        await pilot.press("enter")
        await pilot.pause()
        await asyncio.wait_for(app._operation_worker.wait(), 30)
        await pilot.pause()
        await pilot.pause()
        assert (empty_workspace / project.PROJECTS / "base_copy/isaacsim.toml").is_file()
        assert app.selected is not None and app.selected.id == "base_copy"
        await app.action_quit()


async def test_standalone_project_actions(release, tmp_path, monkeypatch):
    """Reject standalone project creation and duplication, but open the bound directory."""
    from isaacsim_cli.core import workspace
    from isaacsim_cli.tui import app as tui
    from isaacsim_cli.tui.widgets import CatalogBrowser
    from textual.widgets import Button

    source, release_path = release
    example = source / "source/examples/libraries/alpha"
    destination = tmp_path / "standalone"
    await workspace.init_development_workspace(destination, source_root=example, release_url=release_path.as_uri())
    before = sorted(destination.iterdir())
    with pytest.raises(BackendError, match="Cannot create .* standalone"):
        await project.create_project(destination, "new", "python", ())
    with pytest.raises(BackendError, match="Cannot duplicate .* standalone"):
        await project.duplicate_project(destination, ".", "copy")
    assert sorted(destination.iterdir()) == before

    opened = []
    monkeypatch.setattr(tui, "editor_command", lambda path: ([str(path)], True))
    monkeypatch.setattr(tui.subprocess, "run", lambda argv, **kwargs: opened.append(argv[0]))
    app = tui.ExamplesApp(WheelBackend.from_workspace(destination))
    monkeypatch.setattr(app, "suspend", contextlib.nullcontext)
    async with app.run_test(size=(120, 40)) as pilot:
        await asyncio.wait_for(app._operation_worker.wait(), 30)
        browser = app.query_one(CatalogBrowser)
        browser.set_catalog(browser._catalog, "alpha")
        async with asyncio.timeout(30):
            while app.selected is None or app._busy:
                await pilot.pause()
        assert app.query_one("#new-project", Button).disabled
        assert app.query_one("#duplicate", Button).disabled
        assert not app.query_one("#open-editor", Button).disabled
        await pilot.click("#open-editor")
        await asyncio.wait_for(app._operation_worker.wait(), 30)
        assert opened == [str(example)]


async def test_tui_exit_with_open_duplicate_dialog(empty_workspace: Path) -> None:
    """Verify exiting while the duplicate dialog waits for a name cancels the operation cleanly.

    Args:
        empty_workspace: Initialized test workspace.
    """
    from isaacsim_cli.tui.app import ExamplesApp
    from isaacsim_cli.tui.create import DuplicateScreen
    from isaacsim_cli.tui.widgets import CatalogBrowser

    await project.create_project(empty_workspace, "base", "python", ["isaacsim_client"])
    app = ExamplesApp(WheelBackend.from_workspace(empty_workspace))
    async with app.run_test(size=(120, 40)) as pilot:
        await asyncio.wait_for(app._operation_worker.wait(), 30)
        browser = app.query_one(CatalogBrowser)
        browser.set_catalog(browser._catalog, "base")
        async with asyncio.timeout(30):
            while app.selected is None or app.selected.id != "base" or app._busy:
                await pilot.pause()
        app.action_duplicate()
        async with asyncio.timeout(30):
            while not isinstance(app.screen, DuplicateScreen):
                await pilot.pause()
        worker = app._operation_worker
    assert worker.is_cancelled
    assert not (empty_workspace / project.PROJECTS / "base_copy").exists()


async def test_tui_exit_while_operation_streams_output(empty_workspace: Path) -> None:
    """Verify an operation that keeps writing output while the app shuts down ends without errors.

    Args:
        empty_workspace: Initialized test workspace.
    """
    from isaacsim_cli.tui.app import ExamplesApp

    errors: list[Exception] = []
    app = ExamplesApp(WheelBackend.from_workspace(empty_workspace))

    async def stream() -> None:
        while True:
            try:
                app._emit("line\n")
            except Exception as error:
                errors.append(error)
                raise
            await asyncio.sleep(0)

    async with app.run_test(size=(120, 40)) as pilot:
        await asyncio.wait_for(app._operation_worker.wait(), 30)
        app._start_operation("Build", stream)
        await pilot.pause()
        worker = app._operation_worker
    assert not errors
    assert worker.is_cancelled
