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

"""Example browsing and actions independent of checkout or installer implementation."""

from __future__ import annotations

import asyncio
import contextlib
import subprocess
from collections.abc import Awaitable, Callable, Iterator
from pathlib import Path

from isaacsim_cli.core import workspace
from isaacsim_cli.core.actions import ActionIO, SetupRequired, perform
from isaacsim_cli.core.backend import LocalBackend
from isaacsim_cli.core.models import DEFAULT_PYTHON, BackendError, Example, Readiness
from isaacsim_cli.core.project import (
    create_project,
    duplicate_project,
    editor_command,
    native_sdks,
    release_ids,
    validate_name,
)
from isaacsim_cli.core.wheels import WheelBackend
from isaacsim_cli.tui.create import CreateScreen, DuplicateScreen
from isaacsim_cli.tui.screens import (
    ArgumentsScreen,
    SetupScreen,
    WorkspaceScreen,
)
from isaacsim_cli.tui.widgets import CatalogBrowser, CatalogTree, set_enter_hint
from rich.text import Text
from textual.app import App
from textual.containers import Horizontal
from textual.widget import Widget
from textual.widgets import Button, Footer, RichLog, Static
from textual.worker import Worker, WorkerCancelled


class ExamplesApp(App[None]):
    """Browse and operate on examples through an injected backend.

    Args:
        backend: Discovery and execution provider, or None to choose a workspace.
        python: Interpreter used when opening downloaded workspaces.
    """

    TITLE = "Isaac Sim Examples"
    CSS_PATH = "theme.tcss"
    ENABLE_COMMAND_PALETTE = False
    BINDINGS = [
        ("b", "operate('build')", "Build"),
        ("r", "operate('run')", "Run"),
        ("a", "arguments", "Arguments"),
        ("t", "operate('test')", "Test"),
        ("n", "new_project", "New project"),
        ("d", "duplicate", "Duplicate"),
        ("o", "open_editor", "Open"),
        ("escape", "escape", "Quit / cancel"),
        ("q", "quit", "Quit"),
    ]

    def __init__(self, backend: LocalBackend | None = None, *, python: str = DEFAULT_PYTHON) -> None:
        super().__init__()
        self.backend = backend
        self._python = python
        self.selected: Example | None = None
        self._readiness: Readiness | None = None
        self._readiness_id: str | None = None
        self._readiness_worker: Worker[None] | None = None
        self._operation_worker: Worker[None] | None = None
        self._busy = False
        self._quitting = False
        self._pending_output = ""
        self._pending_carriage_return = False

    def compose(self) -> Iterator[Widget]:
        """Compose the retained browser with backend-neutral controls.

        Yields:
            Widgets in display order.
        """
        yield Static("ISAAC SIM / Examples", id="brand", markup=False)
        yield Static(self.backend.label if self.backend else "Choose a workspace to begin.", id="context", markup=False)
        yield CatalogBrowser()
        with Horizontal(id="actions"):
            yield Button("Build (b)", id="build", disabled=True)
            yield Button("Run (r)", id="run", disabled=True)
            yield Button("Test (t)", id="test", disabled=True)
            yield Button("Args (a)", id="arguments", disabled=True)
            yield Button("Cancel (Esc)", id="cancel", disabled=True)
        with Horizontal(id="project-actions"):
            yield Button("Duplicate (d)", id="duplicate", disabled=True)
            yield Button("Open in editor (o)", id="open-editor", disabled=True)
            yield Static("", id="action-spacer")
            yield Button("New project (n)", id="new-project", disabled=True)
            yield Button("Choose workspace", id="workspace")
        yield Static("Loading examples…", id="status", markup=False)
        yield RichLog(id="output", max_lines=1000, wrap=True, markup=False, highlight=False)
        yield Footer()

    def on_mount(self) -> None:
        """Discover asynchronously so navigation remains responsive."""
        self.query_one(CatalogBrowser).disabled = True
        self._update_actions()
        if self.backend is None:
            self.query_one(CatalogBrowser).display = False
            self._set_status("Choose a workspace folder to begin.")
            self._start_operation("Workspace", self._choose_workspace)
        else:
            self._start_operation("Discovery", self._load_backend, self.backend)

    def _set_busy(self, busy: bool) -> None:
        """Update the operation lock and corresponding action availability."""
        self._busy = busy
        self._update_actions()
        if not busy:
            self._refresh_selection()

    def _update_actions(self) -> None:
        """Derive buttons and Enter hints from readiness, selection, and active work."""
        if not self.is_running:
            # Shutdown removes widgets while cancelled work is still finishing.
            return
        capabilities = (
            self.backend.capabilities(self.selected)
            if self.backend is not None and self.selected is not None
            else frozenset()
        )
        ready = self._readiness is not None and self._readiness.ready
        can_prepare = self._readiness is not None and not ready and self._readiness.can_prepare
        for action in ("build", "run", "test"):
            self.query_one(f"#{action}", Button).disabled = (
                self._busy or not (ready or can_prepare) or action not in capabilities
            )
        build = self.query_one("#build", Button)
        built = (
            self.selected is not None
            and self._readiness is not None
            and self.selected.id in self._readiness.runnable_examples
        )
        build.variant = "primary" if not build.disabled and (can_prepare or not built) else "default"
        run = self.query_one("#run", Button)
        run.variant = "success" if not run.disabled else "default"
        self.query_one("#arguments", Button).disabled = run.disabled
        self.query_one("#cancel", Button).disabled = not self._busy or self._quitting
        self.query_one("#workspace", Button).disabled = self._busy or self._quitting
        primary = "run" if "run" in capabilities else "build" if "build" in capabilities else ""
        self.query_one(CatalogTree).primary = primary
        creatable, idle = self._can_create(), not (self._busy or self._quitting)
        self.query_one("#new-project", Button).disabled = not (idle and creatable)
        self.query_one("#duplicate", Button).disabled = not (
            idle and creatable and self.selected is not None and not self.selected.path.startswith("series/")
        )
        self.query_one("#open-editor", Button).disabled = not (
            idle and isinstance(self.backend, WheelBackend) and self.selected is not None
        )
        labels = {
            "workspace": "Choose workspace",
            "build": "Build",
            "run": "Run",
            "test": "Test",
            "cancel": "Cancel",
            "arguments": "Arguments",
            "new-project": "New project",
            "duplicate": "Duplicate",
            "open-editor": "Open in editor",
        }
        for button in self.query("#actions Button, #project-actions Button"):
            set_enter_hint(button, "press", labels[button.id])

    def _set_status(self, text: str, *, warning: bool = False) -> None:
        """Show literal status text, emphasizing warnings until the next update."""
        if not self.is_running:
            return
        status = self.query_one("#status", Static)
        status.set_class(warning, "warning")
        status.update(text)

    async def _load_backend(self, backend: LocalBackend, reveal: str | None = None) -> None:
        """Replace the browser only after the selected backend loads successfully."""
        self._set_status("Loading examples…")
        catalog = await backend.discover()
        readiness = await backend.check_ready()
        if backend is not self.backend:
            self.backend = backend
            self.selected = None
            self._readiness_id = None
        context = self.query_one("#context", Static)
        context.update(backend.label)
        context.tooltip = backend.label
        self.query_one(CatalogBrowser).display = True
        self.query_one(CatalogBrowser).disabled = False
        self.query_one(CatalogBrowser).set_catalog(catalog, reveal)
        self._readiness = readiness
        if self._readiness.ready:
            self._set_status(f"{len(catalog.examples)} examples · Select an example to build, run, or test.")
        else:
            self._show_readiness()

    def on_catalog_browser_selected(self, event: CatalogBrowser.Selected) -> None:
        """Update available operations when the browser selection changes.

        Args:
            event: Widget event to handle.
        """
        if self.query_one(CatalogBrowser).disabled:
            return
        self.selected = event.record
        self._update_actions()
        self._refresh_selection()

    def _refresh_selection(self) -> None:
        """Coalesce navigation into one worker that checks the latest selection."""
        if self._busy or self._quitting or self.selected is None or self.selected.id == self._readiness_id:
            return
        if self._readiness_worker is None or self._readiness_worker.is_finished:
            self._readiness_worker = self.run_worker(self._check_selection)

    async def _check_selection(self) -> None:
        """Publish readiness only for the current idle selection."""
        while not self._busy and not self._quitting and self.selected is not None:
            example_id = self.selected.id
            try:
                readiness = await self.backend.check_ready(example_id)
            except Exception as error:
                readiness = Readiness(False, str(error))
            if self._busy or self._quitting or self.selected is None:
                return
            if self.selected.id != example_id:
                continue
            self._readiness, self._readiness_id = readiness, example_id
            if readiness.ready:
                self._set_status(f"Ready · {example_id}")
            else:
                self._show_readiness()
            self._update_actions()
            return

    async def _stop_worker(self, worker: Worker[None] | None) -> None:
        """Cancel once and reap owned work without interrupting its cleanup."""
        if worker is not None:
            if not worker.is_finished and not worker.is_cancelled:
                worker.cancel()

            async def finish() -> None:
                with contextlib.suppress(WorkerCancelled):
                    await worker.wait()

            await asyncio.shield(finish())

    def on_catalog_browser_activated(self, event: CatalogBrowser.Activated) -> None:
        """Invoke Build or Run for an activated example, matching the primary button.

        Args:
            event: Widget event to handle.
        """
        self.selected = event.record
        action = "run" if "run" in self.backend.capabilities(event.record) else "build"
        self.action_operate(action)

    def on_button_pressed(self, event: Button.Pressed) -> None:
        """Dispatch toolbar actions without coupling widgets to a backend.

        Args:
            event: Widget event to handle.
        """
        if event.button.id == "workspace" and not self._busy:
            self._start_operation("Workspace", self._choose_workspace)
        elif event.button.id == "cancel":
            self.action_cancel()
        elif event.button.id == "arguments":
            self.action_arguments()
        elif event.button.id == "new-project":
            self.action_new_project()
        elif event.button.id == "duplicate":
            self.action_duplicate()
        elif event.button.id == "open-editor":
            self.action_open_editor()
        elif event.button.id in {"build", "run", "test"}:
            self.action_operate(event.button.id)

    def _start_operation(self, label: str, operation: Callable[..., Awaitable[None]], *args: object) -> None:
        """Run every user operation through one cancellation and cleanup lifecycle."""
        self._set_busy(True)

        async def run() -> None:
            """Run the selected example in its prepared workspace environment."""
            try:
                await self._stop_worker(self._readiness_worker)
                await operation(*args)
            except asyncio.CancelledError:
                self._set_status(f"{label} cancelled.")
            except Exception as error:
                self._set_status(f"{label} failed: {error}", warning=True)
                self._emit(str(error) + "\n")
            finally:
                self._flush_output()
                self._set_busy(False)

        self._operation_worker = self.run_worker(run)

    async def _choose_workspace(self) -> None:
        """Acquire one source selection, committing the browser only after successful discovery."""
        values = await self.push_screen_wait(WorkspaceScreen(self.backend))
        if values is None:
            if self.backend is None:
                self.exit()
            return
        destination = Path(values["path"]).expanduser().resolve()
        kind = values["kind"]
        url = values.get("release-url") or None
        self._clear_output()
        self._set_status("Loading workspace… · Esc to cancel")
        if kind == "download":
            await workspace.add_examples(destination, [], release_url=url, emit=self._emit)
        elif kind != "open":
            await workspace.init_development_workspace(
                destination,
                source_root=Path(values["local"]),
                wheels=Path(values["wheels"]) if values.get("wheels") else None,
                release_url=url,
                emit=self._emit,
            )
        await self._load_backend(WheelBackend.from_workspace(destination, self._python))

    def _can_create(self) -> bool:
        """Whether the workspace supports creating and duplicating projects."""
        return isinstance(self.backend, WheelBackend) and not self.backend.standalone

    def action_duplicate(self) -> None:
        """Copy the selected example into My projects under a new name."""
        example = self.selected
        if not self._busy and example is not None and self._can_create() and not example.path.startswith("series/"):
            self._start_operation("Duplicate", self._duplicate_example, example)

    async def _duplicate_example(self, example: Example) -> None:
        """Ask for a name, download missing sources, copy the example, and show the copy."""
        backend, release = self.backend, self.backend.release
        name = await self.push_screen_wait(DuplicateScreen(example))
        if name is None:
            self._set_status("Duplicate cancelled.")
            return
        validate_name(name, release_ids(release))
        self._clear_output()
        self._set_status(f"Downloading example · {example.id} · Esc to cancel")
        await backend.acquire(example.id, self._emit)
        self._set_status(f"Duplicating {example.id} as {name}…")
        await duplicate_project(backend.workspace_path, example.path, name, self._emit)
        await self._load_backend(backend, reveal=name)
        self._set_status(f"Duplicated {example.id} as {name} in My projects · press Open (o) to edit it.")

    def action_open_editor(self) -> None:
        """Open the selected example's directory in an editor."""
        if not self._busy and self.selected is not None and isinstance(self.backend, WheelBackend):
            self._start_operation("Open", self._open_example, self.selected)

    async def _open_example(self, example: Example) -> None:
        """Download missing sources, then open the example directory.

        Args:
            example: Example whose directory opens.

        Raises:
            BackendError: No editor is available.
        """
        self._set_status(f"Downloading example · {example.id} · Esc to cancel")
        await self.backend.acquire(example.id, self._emit)
        directory = self.backend.root
        if not self.backend.standalone:
            directory /= Path("source/examples") / example.path
        command = editor_command(directory)
        if command is None:
            raise BackendError(f"No editor found. Set $EDITOR, or open {directory} yourself.")
        argv, wait = command
        if wait:
            with self.suspend():
                subprocess.run(argv, check=False)
        else:
            subprocess.Popen(argv, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        self._set_status(f"Opened {directory}")

    def action_new_project(self) -> None:
        """Pick libraries and write a new project into the open workspace."""
        if not self._busy and self._can_create():
            self._start_operation("Create", self._create_project)

    async def _create_project(self) -> None:
        """Write the picked project, then reload the catalog so it appears in the list."""
        backend, release = self.backend, self.backend.release
        taken = release_ids(release)
        chosen = await self.push_screen_wait(CreateScreen(release["packages"], taken, native_sdks(release)))
        if chosen is None:
            self._set_status("Create cancelled.")
            return
        name, template, libraries = chosen
        self._clear_output()
        self._set_status(f"Creating {name}…")
        _, result = await create_project(backend.workspace_path, name, template, libraries, self._emit)
        for warning in result.warnings:
            self._emit(f"Warning: {warning}\n")
        await self._load_backend(backend, reveal=name)
        self._set_status(f"Created {name} in My projects · press Run (r) to start it.")

    def action_operate(self, action: str) -> None:
        """Start one supported action for the current example.

        Args:
            action: Example action to execute.
        """
        if self._busy or self.selected is None:
            return
        if action not in self.backend.capabilities(self.selected):
            return
        example_id = self.selected.id
        self._start_operation(action.capitalize(), self._perform, action, example_id)

    async def _perform(self, action: str, example_id: str, arguments: tuple[str, ...] = ()) -> None:
        """Run one action through the shared readiness policy and show its progress."""
        self._clear_output()
        stages: list[str] = []

        def show_phase(stage: str, message: str) -> None:
            if stage == "Check":
                self._set_status("Checking example prerequisites…")
                return
            stages.append(stage)
            verb = {"Download": "Downloading example", "Build": "Building", "Run": "Running", "Test": "Testing"}[stage]
            self._set_status(f"{verb} · {example_id} · Esc to cancel")
            if stage != "Download":
                self.query_one("#output", RichLog).border_title = f"{stage} · {example_id}"
            if stage in {"Build", "Test"}:
                self._readiness_id = None

        try:
            code = await perform(self.backend, action, example_id, arguments, ActionIO(self._emit, phase=show_phase))
        except SetupRequired as error:
            self._readiness, self._readiness_id = error.readiness, example_id
            self._show_readiness()
            self.push_screen(SetupScreen(error.readiness.message, error.readiness.instructions))
            return
        if {"Build", "Test"} & set(stages):
            self._readiness, self._readiness_id = await self.backend.check_ready(example_id), example_id
        self._set_status(
            f"{stages[-1]} {'completed' if code == 0 else 'failed'} · exit {code} · {example_id}", warning=code != 0
        )

    def _show_readiness(self) -> None:
        """Display prerequisite recovery guidance from the active backend."""
        if self._readiness is not None:
            status = (
                "Build, Run, and Test download sources and prepare dependencies as needed."
                if self._readiness.can_prepare
                else self._readiness.message
            )
            self._set_status(status, warning=not self._readiness.can_prepare)

    def _clear_output(self) -> None:
        """Reset the log and partial-line state for a new operation."""
        log = self.query_one("#output", RichLog)
        log.clear()
        log.display = False
        self._pending_output = ""
        self._pending_carriage_return = False

    def _flush_output(self) -> None:
        """Publish any remaining partial line, including a trailing carriage return."""
        if self._pending_output or self._pending_carriage_return:
            self._emit("\n")

    def _emit(self, text: str) -> None:
        """Normalize streamed line endings and write bounded chunks to the log."""
        if not self.is_running:
            return
        # Defer a trailing CR so a split CRLF remains one newline.
        if self._pending_carriage_return:
            text = "\r" + text
            self._pending_carriage_return = False
        if text.endswith("\r"):
            text = text[:-1]
            self._pending_carriage_return = True
        self._pending_output += text.replace("\r\n", "\n").replace("\r", "\n")
        log = self.query_one("#output", RichLog)
        while "\n" in self._pending_output or len(self._pending_output) > 8192:
            end = self._pending_output.find("\n", 0, 8193)
            if end < 0:
                end = 8192
                line, self._pending_output = self._pending_output[:end], self._pending_output[end:]
            else:
                line, self._pending_output = self._pending_output[:end], self._pending_output[end + 1 :]
            log.write(Text.from_ansi(line))
            log.display = True

    def action_arguments(self) -> None:
        """Offer custom arguments separately from the one-step Run action."""
        if not self.query_one("#arguments", Button).disabled:
            example_id = self.selected.id
            self.push_screen(ArgumentsScreen(example_id), lambda args: self._arguments_ready(example_id, args))

    def _arguments_ready(self, example_id: str, arguments: tuple[str, ...] | None) -> None:
        """Recheck readiness and start Run after optional argument entry."""
        if arguments is not None and not self._busy:
            self._start_operation("Run", self._perform, "run", example_id, arguments)

    async def action_escape(self) -> None:
        """Cancel active work, or quit from the idle browser."""
        if self._busy:
            self.action_cancel()
        else:
            await self.action_quit()

    def action_cancel(self) -> None:
        """Request cancellation once; the backend completes cleanup before unlocking."""
        worker = self._operation_worker
        if worker is not None and not worker.is_finished and not worker.is_cancelled:
            self._set_status("Cancelling; waiting for subprocess cleanup…")
            readiness = self._readiness_worker
            worker.cancel()

            async def finish() -> None:
                await self._stop_worker(worker)
                await self._stop_worker(readiness)
                if self._operation_worker is worker:
                    self._flush_output()
                    self._set_status("Operation cancelled.")
                    self._set_busy(False)

            self.run_worker(finish)

    async def action_quit(self) -> None:
        """Reap active work before exiting the application."""
        await self.on_unmount()
        self.exit()

    async def on_unmount(self) -> None:
        """Clean up if the application exits outside its normal quit action."""
        self._quitting = True
        await self._stop_worker(self._operation_worker)
        await self._stop_worker(self._readiness_worker)
