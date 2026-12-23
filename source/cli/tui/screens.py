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

"""Run-argument and setup dialogs."""

from __future__ import annotations

from collections.abc import Iterable, Iterator
from dataclasses import replace
from pathlib import Path

from rich.style import Style
from rich.text import Text
from textual.binding import Binding
from textual.containers import Horizontal, Vertical, VerticalScroll
from textual.screen import ModalScreen
from textual.widget import Widget
from textual.widgets import Button, Collapsible, DirectoryTree, Input, Label, Select, Static
from textual.widgets.tree import TreeNode


class WorkspaceTree(DirectoryTree):
    """Show parent navigation above the current folder, retaining Textual's directory loading."""

    def filter_paths(self, paths: Iterable[Path]) -> Iterable[Path]:
        """Show only non-hidden folders in the picker.

        Args:
            paths: Directory entries to filter.

        Returns:
            Visible subdirectories from the supplied entries.
        """
        return (path for path in paths if not path.name.startswith(".") and path.is_dir())

    def on_focus(self) -> None:
        """Start keyboard navigation on the first visible row."""
        if self.cursor_node is None:
            self.cursor_line = 0

    def _populate_node(self, node: TreeNode, content: Iterable[Path]) -> None:
        if node is self.root:
            node.remove_children()
            path = Path(self.path)
            if path.parent != path:
                node = node.add("../", data=replace(node.data, path=path.parent, loaded=True), expand=True)
            node = node.add(path.name or str(path), data=replace(self.root.data, loaded=True))
            self.root.expand()
        super()._populate_node(node, content)

    def render_label(self, node: TreeNode, base_style: Style, style: Style) -> Text:
        """Render parent navigation or a regular directory label.

        Args:
            node: Tree node to populate or label.
            base_style: Base style for the tree label.
            style: Style for the current tree row.

        Returns:
            Styled label for the tree row.
        """
        if node.label.plain == "../":
            return Text("../", style=style)
        return super().render_label(node, base_style, style)


class WorkspaceScreen(ModalScreen[dict[str, str] | None]):
    """Open a saved workspace or initialize an empty published/development workspace.

    Args:
        backend: Current backend whose workspace is suggested, or None to suggest the current directory.
    """

    BINDINGS = [("escape", "dismiss", "Cancel")]
    FIELDS = {
        "release-url": "Catalog URL (optional; defaults to bundled catalog)",
        "local": "Isaac Sim source checkout",
        "wheels": "Library wheel directory (optional; defaults to the checkout's Release wheels)",
    }
    VISIBLE = {
        "auto": ("release-url",),
        "local": ("release-url", "local", "wheels"),
    }

    def __init__(self, backend: object = None) -> None:
        super().__init__()
        self._backend = backend

    def compose(self) -> Iterator[Widget]:
        """Keep the folder picker prominent and development sources under Advanced.

        Yields:
            Widgets in display order.
        """
        initial = Path(getattr(self._backend, "workspace_path", None) or Path.cwd())
        with Vertical(classes="dialog"):
            yield Label("Choose workspace folder", classes="dialog-title")
            yield Input(
                str(initial), id="workspace-path", placeholder="Folder or new subfolder path", select_on_focus=False
            )
            yield Static("Open a saved workspace or choose a new, empty folder.", id="workspace-help")
            with VerticalScroll():
                tree = WorkspaceTree(initial, id="workspace-tree")
                tree.show_root = False
                yield tree
                with Collapsible(title="Advanced", collapsed=True):
                    yield Select(
                        [
                            ("Published examples", "auto"),
                            ("Development: local sources", "local"),
                        ],
                        value="auto",
                        allow_blank=False,
                        id="workspace-kind",
                    )
                    for name, label in self.FIELDS.items():
                        with Vertical(id=f"field-{name}", classes="workspace-field"):
                            yield Label(label)
                            yield Input(id=name)
            yield Static("", id="workspace-error", markup=False)
            with Horizontal(classes="dialog-actions"):
                yield Button("Cancel", id="workspace-cancel", action="screen.dismiss")
                yield Button("Continue", id="workspace-submit", variant="primary")

    def on_directory_tree_directory_selected(self, event: DirectoryTree.DirectorySelected) -> None:
        """Copy the selected directory into the workspace path field.

        Args:
            event: Widget event to handle.
        """
        tree = self.query_one(DirectoryTree)
        if event.path == Path(tree.path).parent:
            tree.path = event.path
        field = self.query_one("#workspace-path", Input)
        field.value = str(event.path)
        field.cursor_position = len(field.value)

    def on_input_submitted(self, event: Input.Submitted) -> None:
        """Submit the workspace path through the Continue button.

        Args:
            event: Widget event to handle.
        """
        if event.input.id == "workspace-path":
            self.query_one("#workspace-submit", Button).press()

    def on_mount(self) -> None:
        """Show the fields required by the selected workflow."""
        self.on_select_changed()

    def on_select_changed(self) -> None:
        """Show development options without changing the selected folder."""
        kind = self.query_one(Select).value
        for name in self.FIELDS:
            self.query_one(f"#field-{name}").display = name in self.VISIBLE[kind]
        self.query_one("#workspace-error", Static).update("")

    def on_button_pressed(self, event: Button.Pressed) -> None:
        """Open saved folders or initialize a new workspace without selecting examples.

        Args:
            event: Widget event to handle.
        """
        event.stop()
        try:
            path_input = self.query_one("#workspace-path", Input)
            path = Path(path_input.value).expanduser().resolve()
            if event.button.id == "workspace-submit":
                kind = self.query_one(Select).value
                values = {
                    "path": str(path),
                    **{
                        name: self.query_one(f"#{name}", Input).value.strip()
                        for name in self.FIELDS
                        if name in self.VISIBLE[kind]
                    },
                }
                error = ""
                if not path_input.value.strip():
                    error = "Choose a workspace folder."
                elif kind == "auto" and (path / "workspace.json").is_file():
                    kind = "open"
                elif path.exists() and (not path.is_dir() or any(path.iterdir())):
                    error = "Choose an empty folder or enter a new folder path."
                elif kind == "local" and not values["local"]:
                    error = "Specify the local source checkout."
                if error:
                    self.query_one("#workspace-error", Static).update(error)
                else:
                    self.dismiss({"kind": "download" if kind == "auto" else kind, **values})
        except (OSError, RuntimeError) as error:
            self.query_one("#workspace-error", Static).update(str(error))


class ArgumentsScreen(ModalScreen[tuple[str, ...] | None]):
    """Edit ordered run arguments as discrete strings.

    Each row is one exact argument. Empty rows are preserved, as are duplicate,
    Unicode, and option-looking values.

    Args:
        example_id: Stable example ID to run.
    """

    AUTO_FOCUS = "#add"
    BINDINGS = [
        ("escape", "dismiss", "Cancel"),
        Binding("ctrl+a", "add_argument", "Add argument", priority=True),
        ("ctrl+enter", "submit", "Run"),
    ]

    def __init__(self, example_id: str) -> None:
        super().__init__()
        self._example_id = example_id

    def compose(self) -> Iterator[Widget]:
        """Compose the ordered argument editor.

        Yields:
            Widgets in display order.
        """
        with Vertical(classes="dialog arguments-dialog"):
            yield Label("Run arguments", classes="dialog-title")
            yield Static(self._example_id, id="argument-example", markup=False)
            yield Static("One argument per row · spaces stay together", id="argument-help")
            with VerticalScroll(id="argument-rows"):
                yield Static("No extra arguments. This run will use the example defaults.", id="argument-empty")
            with Horizontal(classes="argument-tools"):
                yield Button("+ Add argument (Ctrl+A)", id="add")
            with Horizontal(classes="dialog-actions"):
                yield Button("Cancel (Esc)", id="cancel", action="screen.dismiss")
                yield Button("Run (Ctrl+Enter)", id="submit")

    def action_submit(self) -> None:
        """Return the exact ordered argument values to the caller."""
        self.dismiss(tuple(field.value for field in self.query(".argument-value").nodes))

    async def on_button_pressed(self, event: Button.Pressed) -> None:
        """Handle argument editor controls.

        Args:
            event: Pressed button event.
        """
        event.stop()
        button_id = event.button.id
        if button_id == "submit":
            self.action_submit()
        elif button_id == "add":
            await self.action_add_argument()
        elif event.button.has_class("remove-argument"):
            row = event.button.parent
            if row is not None:
                await row.remove()
                for number, remaining in enumerate(self.query(".argument-row"), 1):
                    remaining.query_one(".argument-number", Static).update(str(number))
                self.query_one("#argument-empty").display = not bool(self.query(".argument-row"))
                self.query_one("#add", Button).focus()

    async def action_add_argument(self) -> None:
        """Append and focus one exact argument field."""
        self.query_one("#argument-empty").display = False
        row = Horizontal(
            Static(str(len(self.query(".argument-row")) + 1), classes="argument-number"),
            Input(placeholder="Argument value", classes="argument-value"),
            Button("Remove", classes="remove-argument"),
            classes="argument-row",
        )
        await self.query_one("#argument-rows", VerticalScroll).mount(row)
        row.query_one(Input).focus()


class SetupScreen(ModalScreen[None]):
    """Explain missing execution prerequisites without leaving the browser.

    Args:
        message: Brief backend-owned prerequisite description.
        instructions: Actionable steps to prepare the environment.
    """

    AUTO_FOCUS = "#close"
    BINDINGS = [("escape", "dismiss", "Close")]

    def __init__(self, message: str, instructions: str) -> None:
        super().__init__()
        self._message = message
        self._instructions = instructions

    def compose(self) -> Iterator[Widget]:
        """Keep the recovery command visible in a scrollable setup dialog.

        Yields:
            Widgets in display order.
        """
        with Vertical(classes="dialog"):
            yield Label("Setup required", classes="dialog-title")
            with VerticalScroll():
                yield Static(self._message + "\n\n" + self._instructions, markup=False)
            yield Button("Back to examples", id="close", variant="primary", action="screen.dismiss")
