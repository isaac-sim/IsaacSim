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

"""Exercise UI behavior with a backend that has no checkout or installer."""

from __future__ import annotations

import asyncio
import contextlib
from collections.abc import Callable, Iterator
from pathlib import Path
from typing import Any
from unittest.mock import AsyncMock, call, patch

import pytest
from isaacsim_cli.core import workspace
from isaacsim_cli.core.backend import BackendError
from isaacsim_cli.core.models import Catalog, Example, Readiness, Series, SeriesStep
from isaacsim_cli.core.wheels import WheelBackend
from isaacsim_cli.tui.app import ExamplesApp
from isaacsim_cli.tui.screens import ArgumentsScreen, WorkspaceScreen
from isaacsim_cli.tui.widgets import CatalogBrowser, CatalogTree
from textual.widgets import (
    Button,
    Collapsible,
    DirectoryTree,
    Input,
    RichLog,
    Select,
    Static,
)
from textual.widgets.tree import TreeNode


def find(tree: CatalogTree, prefix: str) -> TreeNode:
    """Return the first tree node whose label starts with a prefix.

    Args:
        tree: Catalog tree to search.
        prefix: Label prefix.

    Returns:
        The matching node.
    """
    nodes = list(tree.root.children)
    for node in nodes:
        nodes.extend(node.children)
    return next(node for node in nodes if node.label.plain.startswith(prefix))


async def click_node(pilot: object, tree: CatalogTree, node: TreeNode) -> None:
    """Click the row of a visible node.

    Args:
        pilot: Textual test pilot.
        tree: Catalog tree containing the node.
        node: Visible node to click.
    """
    await pilot.pause()
    await pilot.click(CatalogTree, offset=(8, node.line))
    await pilot.pause()


EXAMPLE = Example(
    "demo",
    "Demo [literal]",
    "A demo",
    "libraries/demo",
    "none",
    "python",
    tests=("smoke",),
)
STEP = Example("lesson", "Lesson", "Step one", "series/intro/lesson", "none", "python")


async def test_workspace_chooser_defaults_to_current_directory(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Start in the current folder without opening it before confirmation.

    Args:
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
    """
    monkeypatch.chdir(tmp_path)
    app = ExamplesApp()
    async with app.run_test() as pilot:
        assert isinstance(app.screen, WorkspaceScreen) and app.backend is None
        assert app.screen.query_one("#workspace-path", Input).value == str(tmp_path)
        await pilot.press("escape")
        assert not any(tmp_path.iterdir())


@pytest.mark.parametrize("kind", ["open", "release", "local"])
async def test_workspace_wizard_opens_catalog_without_downloading_examples(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, kind: str
) -> None:
    """Check workspace wizard opens catalog without downloading examples.

    Args:
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        kind: Workspace source kind.
    """
    original, selected = FakeBackend(), FakeBackend()
    selected.workspace_path = tmp_path
    selected.label = "Development sources"
    empty, development = AsyncMock(), AsyncMock()
    monkeypatch.setattr(workspace, "add_examples", empty)
    monkeypatch.setattr(workspace, "init_development_workspace", development)
    monkeypatch.setattr(WheelBackend, "from_workspace", lambda *args: selected)
    if kind == "open":
        (tmp_path / "workspace.json").write_text("{}")
    monkeypatch.chdir(tmp_path)
    app = ExamplesApp(original)
    async with app.run_test(size=(100, 32)) as pilot:
        await ready(app, pilot)
        await open_workspace(app, pilot)
        assert app.screen.query_one("#workspace-path", Input).value == str(tmp_path)
        assert app.screen.query_one(DirectoryTree).path == tmp_path
        app.screen.query_one(Collapsible).collapsed = False
        await until(pilot, lambda: app.screen.query("SelectCurrent #label"))
        app.screen.query_one(Select).value = kind if kind == "local" else "auto"
        await pilot.pause()
        values = {
            "workspace-path": str(tmp_path),
            "release-url": "",
            "local": str(tmp_path),
            "wheels": "",
        }
        for name, value in values.items():
            app.screen.query_one(f"#{name}", Input).value = value
        await pilot.click("#workspace-submit")
        await pilot.pause()
        await app._operation_worker.wait()
        assert app.backend is selected and not selected.calls
        assert (empty.await_count, development.await_count) == (kind == "release", kind == "local")
        if kind == "release":
            assert empty.call_args.args == (tmp_path, [])
            assert empty.call_args.kwargs["release_url"] is None
        elif kind != "open":
            assert development.call_args.args == (tmp_path,)
            assert development.call_args.kwargs["source_root"] == tmp_path
            assert development.call_args.kwargs["wheels"] is None
        assert not app._busy


async def test_first_workspace_opens_all_examples_before_any_download(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, release: tuple[Path, Path]
) -> None:
    """Use the folder picker and published examples without installing any wheels.

    Args:
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        release: Published release fixture.
    """
    monkeypatch.chdir(tmp_path)
    destination = tmp_path / "examples-workspace"
    app = ExamplesApp()
    async with app.run_test(size=(100, 32)) as pilot:
        assert isinstance(app.screen, WorkspaceScreen)
        field = app.screen.query_one("#workspace-path", Input)
        await pilot.press("x")
        assert field.value == str(tmp_path) + "x"
        await pilot.press("backspace")
        assert field.value == str(tmp_path)
        field.focus()
        await pilot.press("enter")
        error = app.screen.query_one("#workspace-error", Static)
        await until(pilot, lambda: str(error.render()))
        assert "empty folder" in str(error.render())
        tree = app.screen.query_one(DirectoryTree)
        tree.focus()
        assert tree.root.children[0].label.plain == "../"
        assert tree.root.children[0].children[0].data.path == tmp_path
        await pilot.press("up", "enter")
        assert tree.path == tmp_path.parent
        assert field.value == str(tmp_path.parent)
        assert field.cursor_position == len(field.value)
        field.value = str(destination)
        assert not destination.exists()
        app.screen.query_one(Collapsible).collapsed = False
        await until(pilot, lambda: app.screen.query("SelectCurrent #label"))
        app.screen.query_one("#release-url", Input).value = release[1].as_uri()
        field.focus()
        await pilot.press("enter")
        await ready(app, pilot)
        assert app.backend.workspace_path == destination and app.backend.state is None
        assert app.selected.id == "alpha"
        assert {item.id for item in (await app.backend.discover()).examples} == {
            "alpha",
            "beta",
            "unused",
        }
        assert not (destination / "source/examples").exists()
        assert workspace.load_workspace(destination)["examples"] == []
        assert not app.query_one("#run", Button).disabled


@pytest.mark.parametrize("failure", ["cancel", "error"])
async def test_workspace_wizard_preserves_browser_and_waits_for_cleanup(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, failure: str
) -> None:
    """Check workspace wizard preserves browser and waits for cleanup.

    Args:
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        failure: Failure mode to exercise.
    """
    started, cleaned = asyncio.Event(), asyncio.Event()

    async def acquire(*args: Any, **kwargs: Any) -> None:
        started.set()
        try:
            if failure == "error":
                raise BackendError("Unavailable source")
            await asyncio.Event().wait()
        finally:
            await asyncio.sleep(0)
            cleaned.set()

    monkeypatch.setattr(workspace, "init_development_workspace", acquire)
    backend, app = FakeBackend(), None
    app = ExamplesApp(backend)
    async with app.run_test(size=(80, 24)) as pilot:
        await ready(app, pilot)
        await open_workspace(app, pilot)
        app.screen.query_one(Collapsible).collapsed = False
        await until(pilot, lambda: app.screen.query("SelectCurrent #label"))
        app.screen.query_one(Select).value = "local"
        await pilot.pause()
        for name in ("workspace-path", "release-url", "local"):
            app.screen.query_one(f"#{name}", Input).value = str(tmp_path)
        await pilot.click("#workspace-submit")
        await started.wait()
        if failure == "cancel":
            assert app.query_one("#workspace", Button).disabled
            await pilot.press("escape")
        await app._operation_worker.wait()
        assert cleaned.is_set() and app.backend is backend and not app._busy


@pytest.mark.parametrize("initial", [True, False])
async def test_workspace_escape_exits_only_without_current_workspace(
    initial: bool,
) -> None:
    """Check workspace escape exits only without current workspace.

    Args:
        initial: Whether the app starts without a backend.
    """
    app = ExamplesApp(None if initial else FakeBackend())
    async with app.run_test() as pilot:
        if not initial:
            await ready(app, pilot)
            await open_workspace(app, pilot)
        assert isinstance(app.screen, WorkspaceScreen)
        await pilot.press("escape")
        await until(pilot, lambda: not isinstance(app.screen, WorkspaceScreen))
        assert app._exit is initial


async def test_workspace_invalid_path_can_be_corrected_or_cancelled() -> None:
    """Check workspace invalid path can be corrected or cancelled."""
    app = ExamplesApp(FakeBackend())
    async with app.run_test(size=(100, 32)) as pilot:
        await ready(app, pilot)
        await open_workspace(app, pilot)
        path = app.screen.query_one("#workspace-path", Input)
        path.value = __file__
        path.focus()
        error = app.screen.query_one("#workspace-error", Static)
        submit = app.screen.query_one("#workspace-submit", Button)
        # Enter and the Continue button each report the invalid path; the error is cleared between them.
        await pilot.press("enter")
        await until(pilot, lambda: str(error.render()))
        error.update("")
        # Enter pressed Continue, which ignores clicks until its 0.2 s press effect ends.
        await until(pilot, lambda: not submit.has_class("-active"))
        assert await pilot.click(submit)
        await until(pilot, lambda: str(error.render()))
        assert await pilot.click("#workspace-cancel")
        await until(pilot, lambda: not isinstance(app.screen, WorkspaceScreen))
        assert not app._busy and not app._quitting
        assert app.query_one("#workspace", Button)


async def until(pilot: object, condition: Callable[[], object], timeout: float = 30.0) -> None:
    """Wait until a condition holds, pausing the pilot between checks.

    The pilot's key presses and clicks return once the app looks idle, which does not promise that the messages they
    cause were handled, so tests wait for the outcome they check.

    Args:
        pilot: Textual test pilot.
        condition: Check of the app's state.
        timeout: Seconds to wait before failing with TimeoutError.
    """
    async with asyncio.timeout(timeout):
        while not condition():
            await pilot.pause()


async def open_workspace(app: ExamplesApp, pilot: object) -> None:
    """Open the workspace chooser and wait until its controls are mounted.

    Args:
        app: Application under test.
        pilot: Textual test pilot.
    """
    await pilot.click("#workspace")
    await until(pilot, lambda: isinstance(app.screen, WorkspaceScreen) and app.screen.query("#workspace-submit"))


class FakeBackend:
    """Implement the UI contract using only in-memory records."""

    label = "Test examples"

    def __init__(self) -> None:
        self.started = asyncio.Event()
        self.cleaned = asyncio.Event()
        self.finish = asyncio.Event()
        self.calls: list[tuple[str, str]] = []
        self.acquired: list[str] = []
        self.fail_discovery = False
        self.readiness = Readiness(True)
        self.execute_result = 7
        self.build_creates_artifact = True
        self.prepare_result = 0

    async def discover(self) -> Catalog:
        """Return a small catalog or simulate a backend failure.

        Returns:
            The example catalog.
        """
        if self.fail_discovery:
            raise RuntimeError("Catalog unavailable")
        return Catalog(
            (EXAMPLE, STEP),
            (
                Series(
                    "intro",
                    "Introduction",
                    "Start here",
                    (SeriesStep("lesson", "beginner"),),
                ),
            ),
        )

    async def check_ready(self, example_id: str | None = None) -> Readiness:
        """Return configurable prerequisites independently of catalog discovery.

        Args:
            example_id: Example identifier.

        Returns:
            The current readiness state.
        """
        return self.readiness

    def capabilities(self, example: Example) -> frozenset[str]:
        """Expose testing only on the standalone record.

        Args:
            example: Example record to inspect.

        Returns:
            The actions supported by the selection.
        """
        return frozenset({"build", "run", "test"} if example.tests else {"build", "run"})

    @contextlib.contextmanager
    def operation(self) -> Iterator[None]:
        """Hold no lock in memory.

        Yields:
            None for the duration of the operation.
        """
        yield

    async def acquire(
        self, example_id: str, emit: Callable[[str], None], *, on_phase: Callable[[str], None] | None = None
    ) -> None:
        """Record the implicit source acquisition before an example action.

        Args:
            example_id: Example identifier.
            emit: Output callback.
            on_phase: Progress callback.
        """
        self.acquired.append(example_id)

    async def validate_action(self, action: str, example_id: str) -> None:
        """Accept every action.

        Args:
            action: Operation name.
            example_id: Example identifier.
        """

    async def prepare(
        self,
        emit: Callable[[str], None],
        example_id: str | None = None,
        *,
        on_phase: Callable[[str], None] | None = None,
    ) -> int:
        """Simulate an owned prerequisite build without invoking any SDK tools.

        Args:
            emit: Output callback.
            example_id: Example identifier.
            on_phase: Optional phase callback.

        Returns:
            The simulated preparation exit code.
        """
        self.calls.append(("prepare", ""))
        emit("Building SDK…\n")
        self.started.set()
        try:
            await self.finish.wait()
            if self.prepare_result == 0:
                self.readiness = Readiness(True)
            return self.prepare_result
        finally:
            self.cleaned.set()

    async def execute(self, action: str, example_id: str, emit: Callable[[str], None]) -> int:
        """Stream output, block, and account for cleanup.

        Args:
            action: Operation name.
            example_id: Example identifier.
            emit: Output callback.

        Returns:
            The simulated operation exit code.
        """
        self.calls.append((action, example_id))
        emit("[red]literal log[/red]\r")
        emit("\nProgress 1\rProgress 2\r\n" + "x" * 20000)
        self.started.set()
        try:
            await self.finish.wait()
            if action == "build" and self.execute_result == 0 and self.build_creates_artifact:
                self.readiness = Readiness(
                    True,
                    runnable_examples=self.readiness.runnable_examples | {example_id},
                )
            return self.execute_result
        finally:
            self.cleaned.set()

    async def run(self, example_id: str, arguments: tuple[str, ...], emit: Callable[[str], None]) -> int:
        """Record exact arguments and stream output for Run tests.

        Args:
            example_id: Example identifier.
            arguments: Arguments passed to the example.
            emit: Output callback.

        Returns:
            The subprocess exit status.
        """
        self.run_arguments = arguments
        return await self.execute("run", example_id, emit)


async def ready(app: ExamplesApp, pilot: object) -> None:
    """Wait for catalog population and automatic example selection.

    Args:
        app: Examples app under test.
        pilot: Textual test pilot.
    """
    await app._operation_worker.wait()
    await until(pilot, lambda: app.selected is not None)
    await pilot.pause()


async def build_selected(app: ExamplesApp, pilot: object) -> None:
    """Complete a real UI build transition before testing Run interactions.

    Args:
        app: Examples app under test.
        pilot: Textual test pilot.
    """
    backend = app.backend
    previous_result = backend.execute_result
    was_finished = backend.finish.is_set()
    backend.execute_result = 0
    backend.finish.set()
    app.action_operate("build")
    await app._operation_worker.wait()
    await pilot.pause()
    backend.execute_result = previous_result
    if not was_finished:
        backend.finish.clear()
    backend.calls.clear()
    backend.started.clear()
    backend.cleaned.clear()


async def test_navigation_and_capabilities() -> None:
    """Navigate nested series with the keyboard and expose supported actions."""
    app = ExamplesApp(FakeBackend())
    async with app.run_test() as pilot:
        await ready(app, pilot)
        assert app.selected == EXAMPLE
        assert not app.query_one("#build", Button).disabled
        assert app.query_one("#cancel", Button).disabled
        choose = app.query_one("#workspace", Button)
        assert str(choose.label) == "Choose workspace"
        assert choose.region.right <= app.size.width
        browser = app.query_one(CatalogBrowser)
        tree = browser.query_one(CatalogTree)
        tree.move_cursor(find(tree, "Series"))
        await pilot.pause()
        await pilot.press("enter", "down", "enter")
        await pilot.pause()
        assert app.selected is None
        assert str(browser.query_one("#record-detail", Static).render()) == ""
        await pilot.press("down")
        await pilot.pause()
        assert app.selected == STEP
        assert app.query_one("#test", Button).disabled
        assert not app.query_one("#run", Button).disabled
        assert not app.query_one("#build", Button).disabled


async def test_details_show_readme_and_link_buttons() -> None:
    """Render the README body and open or copy example links from always-visible buttons."""
    example = Example(
        "demo",
        "Demo",
        "A demo",
        "libraries/demo",
        "none",
        "python",
        description="Runs `demo`\nquickly.\n\n## Options\n\nSee [guide](https://guide.invalid/x).",
    )
    docs = "https://docs.invalid/root/examples/items/demo.html"
    backend = FakeBackend()
    backend.discover = AsyncMock(
        return_value=Catalog((example,), docs_url="https://docs.invalid/root/", source_url="https://src.invalid/ex")
    )
    app = ExamplesApp(backend)
    async with app.run_test() as pilot:
        await ready(app, pilot)
        detail = app.query_one("#record-detail", Static).render()
        text = str(detail)
        assert "Runs demo quickly.\n\nOPTIONS\n\nSee guide." in text
        assert "https://guide.invalid/x" in {span.style.link for span in detail.spans if hasattr(span.style, "link")}
        assert app.query_one("#detail-links").display
        with patch.object(app, "open_url") as open_url, patch.dict("os.environ", {"DISPLAY": ":0"}):
            await pilot.click("#open-source")
        open_url.assert_called_once_with("https://src.invalid/ex/libraries/demo")
        with (
            patch.object(app, "copy_to_clipboard") as copy,
            patch.object(app, "open_url") as open_url,
            patch.dict("os.environ", {"DISPLAY": "", "WAYLAND_DISPLAY": ""}),
            patch("sys.platform", "linux"),
        ):
            await pilot.click("#open-docs")
            await pilot.press("y")
        open_url.assert_not_called()
        assert copy.call_args_list == [call(docs), call(docs)]


@pytest.mark.parametrize("path", ["../applications/apps/app", "libraries/projects/mine"])
async def test_details_omit_links_without_published_roots(path: str) -> None:
    """Show no link section for applications and user projects, which have no published pages.

    Args:
        path: Unpublished example path relative to ``source/examples``.
    """
    application = Example("app", "App", "An app", path, "none", "python")
    backend = FakeBackend()
    backend.discover = AsyncMock(return_value=Catalog((application,), docs_url="https://docs.invalid"))
    app = ExamplesApp(backend)
    async with app.run_test() as pilot:
        await ready(app, pilot)
        assert not app.query_one("#detail-links").display
        with patch.object(app, "copy_to_clipboard") as copy:
            await pilot.press("y")
        copy.assert_not_called()


async def test_demos_have_their_own_catalog_group_and_label() -> None:
    """Keep demos separate from focused examples and identify them in the details."""
    demo = Example("demo.microduck.navigation", "MicroDuck", "Navigation", "demos/microduck", "none", "python")
    backend = FakeBackend()
    backend.discover = AsyncMock(return_value=Catalog((EXAMPLE, demo)))
    app = ExamplesApp(backend)
    async with app.run_test() as pilot:
        await ready(app, pilot)
        tree = app.query_one(CatalogTree)
        assert [node.data.example for node in find(tree, "Standalone").children] == [EXAMPLE]
        assert [node.data.example for node in find(tree, "Demos").children] == [demo]
        tree.move_cursor(find(tree, "Demos"))
        await pilot.pause()
        await pilot.press("enter", "down")
        await pilot.pause()
        assert app.selected == demo
        assert str(app.query_one("#record-detail", Static).render()).startswith("DEMO")
        assert not app.query_one("#run", Button).disabled


async def test_benchmarks_have_their_own_catalog_group() -> None:
    """Keep benchmarks out of Standalone while preserving keyboard selection."""
    benchmark = Example(
        "benchmark.demo",
        "Demo benchmark",
        "Timing",
        "../benchmarks/demo",
        "none",
        "python",
    )
    backend = FakeBackend()
    backend.discover = AsyncMock(return_value=Catalog((EXAMPLE, benchmark)))
    app = ExamplesApp(backend)
    async with app.run_test() as pilot:
        await ready(app, pilot)
        tree = app.query_one(CatalogTree)
        assert [node.data.example for node in find(tree, "Standalone").children] == [EXAMPLE]
        assert [node.data.example for node in find(tree, "Benchmarks").children] == [benchmark]
        tree.move_cursor(find(tree, "Benchmarks"))
        await pilot.pause()
        await pilot.press("enter", "down")
        await pilot.pause()
        assert app.selected == benchmark
        assert not app.query_one("#run", Button).disabled


@pytest.mark.parametrize("capabilities,expected", [({"build"}, "Build"), ({"build", "run"}, "Run"), (set(), None)])
async def test_enter_hint_follows_capabilities_and_groups_toggle(capabilities: set[str], expected: str | None) -> None:
    """Enter shows the primary action of the highlighted example and expand/collapse on a group.

    Args:
        capabilities: Actions the backend offers for every example.
        expected: Footer label for Enter on an example row.
    """
    backend = FakeBackend()
    backend.finish.set()
    backend.capabilities = lambda example: frozenset(capabilities)
    app = ExamplesApp(backend)
    async with app.run_test() as pilot:
        await ready(app, pilot)
        tree = app.query_one(CatalogTree)

        def hints() -> list[str]:
            return [item.binding.description for item in app.active_bindings.values() if item.binding.key == "enter"]

        assert hints() == ([expected] if expected else [])
        tree.move_cursor(find(tree, "Standalone"))
        await pilot.pause()
        assert hints() == ["Expand/collapse"]
        await pilot.press("left")
        assert not find(tree, "Standalone").is_expanded
        await pilot.press("right")
        assert find(tree, "Standalone").is_expanded
        await pilot.press("down", "enter")
        await pilot.pause()
        if expected:
            await app._operation_worker.wait()
        assert backend.calls == ([("build", "demo")] if expected else [])


async def test_catalog_tree_opens_one_group_per_level_with_literal_labels() -> None:
    """Opening a group closes its open siblings, and titles are not parsed as markup."""
    app = ExamplesApp(FakeBackend())
    async with app.run_test() as pilot:
        await ready(app, pilot)
        tree = app.query_one(CatalogTree)
        standalone, series = find(tree, "Standalone"), find(tree, "Series")
        assert standalone.is_expanded and standalone.children[0].label.plain == "Demo [literal]"
        series.expand()
        await pilot.pause()
        assert series.is_expanded and not standalone.is_expanded


@pytest.mark.parametrize("action", ["build", "run", "test"])
async def test_example_action_acquires_selected_source_first(action: str) -> None:
    """Check example action acquires selected source first.

    Args:
        action: Operation to run.
    """
    backend = FakeBackend()
    backend.readiness = Readiness(True, runnable_examples=frozenset({"demo"}))
    backend.finish.set()
    backend.execute_result = 0
    app = ExamplesApp(backend)
    async with app.run_test() as pilot:
        await ready(app, pilot)
        app.action_operate(action)
        await app._operation_worker.wait()
        assert backend.acquired == ["demo"]
        assert backend.calls == [(action, "demo")]


async def test_cancel_keeps_ui_responsive_and_reaps_work() -> None:
    """Block overlapping work and wait for backend cleanup on Escape."""
    backend = FakeBackend()
    app = ExamplesApp(backend)
    async with app.run_test() as pilot:
        await ready(app, pilot)
        await pilot.press("b")
        await backend.started.wait()
        assert app.query_one("#run", Button).disabled
        app.action_operate("test")
        assert backend.calls == [("build", "demo")]
        await pilot.press("escape")
        await app._operation_worker.wait()
        assert backend.cleaned.is_set()
        assert not app._busy
        assert not app._quitting
        lines = app.query_one("#output", RichLog).lines
        assert len(lines) <= 1000
        assert [line.text for line in lines[:3]] == [
            "[red]literal log[/red]",
            "Progress 1",
            "Progress 2",
        ]
        assert "" not in (line.text for line in lines)
        assert len(app._pending_output) <= 8192


async def test_discovery_failure_keeps_actions_disabled_and_error_visible() -> None:
    """Failed startup keeps its diagnostic visible without offering example actions."""
    backend = FakeBackend()
    backend.fail_discovery = True
    app = ExamplesApp(backend)
    async with app.run_test() as pilot:
        await app._operation_worker.wait()
        assert "Catalog unavailable" in str(app.query_one("#status", Static).render())
        assert all(app.query_one(f"#{action}", Button).disabled for action in ("build", "run", "test", "arguments"))
        await pilot.pause()
        assert "Catalog unavailable" in "\n".join(line.text for line in app.query_one("#output", RichLog).lines)
        await pilot.press("b", "r", "t", "a")
        assert backend.calls == []


async def test_run_arguments_default_and_literal_values() -> None:
    """Run starts immediately; optional arguments preserve exact strings."""
    backend = FakeBackend()
    backend.finish.set()
    app = ExamplesApp(backend)
    async with app.run_test() as pilot:
        await ready(app, pilot)
        await build_selected(app, pilot)
        await pilot.press("r")
        await app._operation_worker.wait()
        assert not isinstance(app.screen, ArgumentsScreen)
        assert backend.run_arguments == ()
        values = ("--name", "two words", "", "$(literal)", "é")
        await pilot.press("a")
        await pilot.pause()
        screen = app.screen
        assert isinstance(screen, ArgumentsScreen)
        edited_values = values[:2] + ("discard me",) + values[2:]
        for value in edited_values:
            await pilot.press("ctrl+a")
            await pilot.pause()
            screen.query(Input).last().value = value
        screen.query(".remove-argument")[2].press()
        await pilot.pause()
        await until(
            pilot,
            lambda: [str(item.render()) for item in screen.query(".argument-number")] == ["1", "2", "3", "4", "5"],
        )
        assert [str(item.render()) for item in screen.query(".argument-number")] == ["1", "2", "3", "4", "5"]
        await pilot.click("#submit")
        await app._operation_worker.wait()
        assert backend.run_arguments == values


async def test_quit_waits_for_cleanup() -> None:
    """Quit cannot abandon backend work."""
    backend = FakeBackend()
    app = ExamplesApp(backend)
    async with app.run_test() as pilot:
        await ready(app, pilot)
        app.action_operate("build")
        await backend.started.wait()
        await app.action_quit()
        assert backend.cleaned.is_set()


@pytest.mark.parametrize("header_title,interaction", [("Standalone", "focus"), ("Series", "click")])
async def test_section_header_clears_example_details(header_title: str, interaction: str) -> None:
    """Headers clear stale details and actions; returning to a row restores both.

    Args:
        header_title: Section heading to select.
        interaction: UI interaction used to select the heading.
    """
    backend = FakeBackend()
    backend.readiness = Readiness(False, can_prepare=True)
    app = ExamplesApp(backend)
    async with app.run_test() as pilot:
        await ready(app, pilot)
        browser = app.query_one(CatalogBrowser)
        assert app.selected == EXAMPLE
        tree = browser.query_one(CatalogTree)
        header = find(tree, header_title)
        if interaction == "click":
            await click_node(pilot, tree, header)
        else:
            tree.move_cursor(header)
        await pilot.pause()
        assert str(browser.query_one("#record-detail", Static).render()) == ""
        assert app.selected is None
        assert all(app.query_one(f"#{action}", Button).disabled for action in ("build", "run", "test", "arguments"))
        await pilot.press("b", "r", "t", "a")
        assert backend.calls == []
        standalone = find(tree, "Standalone")
        if interaction == "click":
            await click_node(pilot, tree, standalone)
            await click_node(pilot, tree, standalone.children[0])
        else:
            tree.move_cursor(standalone.children[0])
        await pilot.pause()
        assert app.selected == EXAMPLE
        assert not app.query_one("#run", Button).disabled
        assert not app.query_one("#build", Button).disabled


async def test_pointer_movement_preserves_selection_until_click() -> None:
    """Keep details and keyboard position stable while the pointer crosses other rows."""
    other = Example("other", "Other example", "Another example", "libraries/other", "none", "python")
    backend = FakeBackend()
    with patch.object(backend, "discover", return_value=Catalog((EXAMPLE, other), ())):
        app = ExamplesApp(backend)
        async with app.run_test() as pilot:
            await ready(app, pilot)
            browser = app.query_one(CatalogBrowser)
            tree = browser.query_one(CatalogTree)
            first, second = find(tree, "Standalone").children
            detail = str(browser.query_one("#record-detail", Static).render())
            await pilot.hover(CatalogTree, offset=(8, second.line))
            await pilot.pause()
            assert app.selected == EXAMPLE
            assert tree.cursor_node is first
            assert str(browser.query_one("#record-detail", Static).render()) == detail
            await pilot.press("down")
            assert app.selected == other
            await pilot.hover(CatalogTree, offset=(8, first.line))
            await pilot.pause()
            assert app.selected == other
            await click_node(pilot, tree, first)
            assert app.selected == EXAMPLE
            assert tree.cursor_node is first
            assert backend.calls == []


@pytest.mark.parametrize("exit_code,prepared_build", [(0, False), (0, True), (3, False)])
async def test_run_prepares_sdk_and_example(
    exit_code: int, prepared_build: bool, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Run prepares once, builds only if needed, and stops on SDK failure.

    Args:
        exit_code: SDK preparation exit code.
        prepared_build: Whether SDK preparation builds the example.
        monkeypatch: Pytest monkeypatch fixture.
    """
    backend = FakeBackend()
    backend.readiness = Readiness(False, "SDK build required.", can_prepare=True)
    backend.prepare_result = exit_code
    backend.execute_result = 0
    original_prepare = backend.prepare

    async def prepare(emit: Callable[[str], None], example_id: str | None = None, *, on_phase: object = None) -> int:
        code = await original_prepare(emit, example_id)
        if prepared_build:
            backend.readiness = Readiness(True, runnable_examples=frozenset({EXAMPLE.id}))
        return code

    monkeypatch.setattr(backend, "prepare", prepare)
    app = ExamplesApp(backend)
    async with app.run_test() as pilot:
        await ready(app, pilot)
        build = app.query_one("#build", Button)
        run = app.query_one("#run", Button)
        assert str(build.label) == "Build (b)"
        assert not build.disabled
        assert not run.disabled
        await pilot.press("enter")
        await backend.started.wait()
        assert backend.calls == [("prepare", "")]
        assert build.disabled and run.disabled
        backend.finish.set()
        await app._operation_worker.wait()
        await pilot.pause()
        expected = [("prepare", "")]
        if exit_code == 0 and not prepared_build:
            expected.append(("build", "demo"))
        success = exit_code == 0
        if success:
            expected.append(("run", "demo"))
        assert backend.calls == expected
        assert not run.disabled
        assert str(build.label) == "Build (b)"
        if success:
            await pilot.press("enter")
            await app._operation_worker.wait()
            await pilot.pause()
            assert backend.calls[-1] == ("run", "demo")


async def test_cancelled_example_build_reuses_prepared_sdk(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Retry only the example when cancellation follows successful SDK preparation.

    Args:
        monkeypatch: Pytest monkeypatch fixture.
    """
    backend = FakeBackend()
    backend.readiness = Readiness(False, "SDK build required.", can_prepare=True)
    backend.execute_result = 0

    async def prepare(emit: Callable[[str], None], example_id: str | None = None, *, on_phase: object = None) -> int:
        backend.calls.append(("prepare", ""))
        backend.readiness = Readiness(True)
        return 0

    monkeypatch.setattr(backend, "prepare", prepare)
    app = ExamplesApp(backend)
    async with app.run_test() as pilot:
        await ready(app, pilot)
        await pilot.press("r")
        await backend.started.wait()
        assert backend.calls == [("prepare", ""), ("build", EXAMPLE.id)]
        await pilot.press("escape")
        await app._operation_worker.wait()
        assert backend.cleaned.is_set()
        assert not app.query_one("#run", Button).disabled
        backend.finish.set()
        await pilot.press("r")
        await app._operation_worker.wait()
        assert backend.calls == [
            ("prepare", ""),
            ("build", EXAMPLE.id),
            ("build", EXAMPLE.id),
            ("run", EXAMPLE.id),
        ]
        assert not app.query_one("#run", Button).disabled


async def test_escape_dismisses_dialog_before_quitting() -> None:
    """The dialog handles the first Escape; the idle browser handles the next."""
    app = ExamplesApp(FakeBackend())
    async with app.run_test() as pilot:
        await ready(app, pilot)
        await build_selected(app, pilot)
        await pilot.press("a")
        await pilot.pause()
        assert isinstance(app.screen, ArgumentsScreen)
        await pilot.press("escape")
        await pilot.pause()
        assert not isinstance(app.screen, ArgumentsScreen)
        assert not app._quitting
        await pilot.press("escape")
        assert app._quitting


async def test_unbuilt_example_runs_after_build_and_stops_on_failure() -> None:
    """Enter prepares an unbuilt example; a failed build never starts Run."""
    backend = FakeBackend()
    backend.finish.set()
    app = ExamplesApp(backend)
    async with app.run_test() as pilot:
        await ready(app, pilot)
        assert not app.query_one("#run", Button).disabled
        assert app.active_bindings["enter"].binding.description == "Run"
        await pilot.press("enter")
        await app._operation_worker.wait()
        assert backend.calls == [("build", "demo")]
        assert "exit 7" in str(app.query_one("#status", Static).render())
        backend.execute_result = 0
        await pilot.press("r")
        await app._operation_worker.wait()
        assert backend.calls == [("build", "demo"), ("build", "demo"), ("run", "demo")]
        assert backend.run_arguments == ()


@pytest.mark.parametrize(
    "action,exit_code,finally_runnable",
    [
        ("build", 0, False),
        ("test", 7, True),
        ("test", None, False),
    ],
)
async def test_build_and_test_refresh_disk_readiness(
    action: str, exit_code: int | None, finally_runnable: bool
) -> None:
    """Use artifact state after builds and tests, independently of their exit status.

    Args:
        action: Operation to run.
        exit_code: Operation exit code.
        finally_runnable: Whether the example is runnable afterward.
    """
    backend = FakeBackend()
    backend.readiness = Readiness(
        True,
        runnable_examples=frozenset({EXAMPLE.id}) if action == "test" else frozenset(),
    )
    backend.execute_result = exit_code
    backend.build_creates_artifact = finally_runnable
    app = ExamplesApp(backend)
    async with app.run_test() as pilot:
        await ready(app, pilot)
        app.action_operate(action)
        await backend.started.wait()
        backend.readiness = Readiness(True, runnable_examples=frozenset({EXAMPLE.id} if finally_runnable else ()))
        if exit_code is None:
            await pilot.press("escape")
        else:
            backend.finish.set()
        await app._operation_worker.wait()
        assert backend.calls == [(action, EXAMPLE.id)]
        assert backend.cleaned.is_set()
        assert (EXAMPLE.id in app._readiness.runnable_examples) is finally_runnable
        assert not app.query_one("#run", Button).disabled


async def test_removed_build_is_rechecked_before_run() -> None:
    """Rebuild before Run when its previously ready artifact disappears."""
    backend = FakeBackend()
    backend.readiness = Readiness(True, runnable_examples=frozenset({EXAMPLE.id}))
    app = ExamplesApp(backend)
    async with app.run_test() as pilot:
        await ready(app, pilot)
        backend.readiness = Readiness(True, runnable_examples=frozenset())
        backend.execute_result = 0
        backend.finish.set()
        await pilot.press("enter")
        await app._operation_worker.wait()
        await pilot.pause()
        assert not isinstance(app.screen, ArgumentsScreen)
        assert not app.query_one("#run", Button).disabled
        assert not app.query_one("#build", Button).disabled
        assert backend.calls == [("build", EXAMPLE.id), ("run", EXAMPLE.id)]


async def test_run_streams_without_leaving_browser_and_restores_controls() -> None:
    """Run an existing build, retaining output and controls after failure."""
    backend = FakeBackend()
    backend.readiness = Readiness(True, runnable_examples=frozenset({EXAMPLE.id}))
    app = ExamplesApp(backend)
    async with app.run_test() as pilot:
        await ready(app, pilot)
        with patch.object(app, "suspend", side_effect=AssertionError("Must stay in the TUI")):
            await pilot.press("r")
            await backend.started.wait()
            await pilot.pause()
            assert not isinstance(app.screen, ArgumentsScreen)
            assert app._busy
            await until(pilot, lambda: app.query_one("#output", RichLog).lines)
            assert app.query_one("#output", RichLog).lines
            assert not app.query_one("#cancel", Button).disabled
            backend.finish.set()
            await app._operation_worker.wait()
            assert not app._busy
            assert not app.query_one("#run", Button).disabled
            status = str(app.query_one("#status", Static).render())
            assert "failed" in status
            assert "exit 7" in status
            assert app.query_one("#output", RichLog).lines


@pytest.mark.parametrize(
    "chunks,expected_lengths",
    [
        (("x" * 16384, "\n"), [8192, 8192]),
        (("x" * 8192, "\n\n"), [8192, 0]),
    ],
    ids=["multiple", "intentional-blank"],
)
def test_output_chunk_boundary_preserves_line_breaks(chunks: tuple[str, ...], expected_lengths: list[int]) -> None:
    """Chunking must not insert blank lines or consume intentional empty lines.

    Args:
        chunks: Output chunks to emit.
        expected_lengths: Expected lengths of rendered lines.
    """
    app = ExamplesApp(FakeBackend())
    with patch.object(ExamplesApp, "is_running", True), patch.object(app, "query_one") as query:
        for chunk in chunks:
            app._emit(chunk)
        app._flush_output()
    assert [len(call.args[0].plain) for call in query.return_value.write.call_args_list] == expected_lengths


async def test_shared_series_example_uses_selected_path_context() -> None:
    """A shared lesson retains its selected path's metadata and sole row cursor."""
    backend = FakeBackend()
    backend.readiness = Readiness(True, runnable_examples=frozenset({EXAMPLE.id}))
    backend.finish.set()
    paths = (
        Series("first", "First path", "", (SeriesStep(EXAMPLE.id, "beginner"),)),
        Series("second", "Second path", "", (SeriesStep(EXAMPLE.id, "advanced"),)),
    )
    with patch.object(backend, "discover", return_value=Catalog((EXAMPLE,), paths)):
        app = ExamplesApp(backend)
        async with app.run_test() as pilot:
            await ready(app, pilot)
            browser = app.query_one(CatalogBrowser)
            tree = browser.query_one(CatalogTree)
            root = find(tree, "Series")
            tree.move_cursor(root)
            await pilot.pause()
            if not root.is_expanded:
                await pilot.press("enter")
            for path in paths:
                header = find(tree, path.title)
                tree.move_cursor(header)
                await pilot.pause()
                await pilot.press("enter")
                await click_node(pilot, tree, header.children[0])
                detail = str(browser.query_one("#record-detail", Static).render())
                assert f"Step 1 of 1 in {path.title} · {path.steps[0].level}." in detail
                assert app.selected == EXAMPLE
                assert tree.cursor_node.data.membership[0] is path
            assert backend.calls == []
            tree.move_cursor(find(tree, "Standalone"))
            await pilot.pause()
            await pilot.press("enter", "down")
            await pilot.pause()
            detail = str(browser.query_one("#record-detail", Static).render())
            assert "STANDALONE EXAMPLE" in detail
            assert "First path" not in detail and "Second path" not in detail


@pytest.mark.parametrize("when", ["queued", "finishing"])
async def test_cancel_at_operation_boundaries_unlocks_ui(when: str) -> None:
    """Cancellation before startup or during final cleanup cannot leave the browser locked.

    Args:
        when: Operation boundary at which cancellation occurs.
    """
    from textual import events

    app = ExamplesApp(FakeBackend())
    async with app.run_test() as pilot:
        await ready(app, pilot)
        if when == "queued":
            app.post_message(events.Key("b", "b"))
            app.post_message(events.Key("escape", "\x1b"))
        else:

            async def finish() -> None:
                asyncio.get_running_loop().call_soon(app.action_cancel)

            app._start_operation("Boundary", finish)
        await pilot.pause()
        await until(pilot, lambda: not app._busy)
        assert not app._busy
        assert not app.query_one("#workspace", Button).disabled
        app.action_operate("build")
        await app.backend.started.wait()
        app.action_cancel()
        await pilot.pause()
        assert app.backend.cleaned.is_set() and not app._busy
