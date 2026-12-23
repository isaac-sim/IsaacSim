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

"""Library picker screen for creating a project from the examples frontend."""

from __future__ import annotations

import re
from collections.abc import Collection, Iterable, Iterator, Mapping

from isaacsim_cli.core.models import BackendError, Example
from isaacsim_cli.core.project import command_line, validate_name
from isaacsim_cli.core.selection import Resolution, available, descriptions, resolve
from rich.text import Text
from textual.binding import Binding
from textual.containers import Horizontal, Vertical
from textual.screen import ModalScreen, Screen
from textual.widget import Widget
from textual.widgets import Button, Footer, Input, OptionList, RadioButton, RadioSet, Static
from textual.widgets.option_list import Option


def library_row(name: str, result: Resolution, description: str) -> Text:
    """Format one picker row.

    Args:
        name: Library id.
        result: Current resolution of the selection.
        description: One-line library description.

    Returns:
        Row with a state marker: `[x]` chosen, `[+]` required by a chosen library, `[ ]` off.
    """
    kwargs = {"no_wrap": True, "overflow": "ellipsis"}
    if name in result.explicit:
        return Text.assemble(("[x] ", "bold #76b900"), (f"{name:<34}", "bold"), (description, "#9aa4b2"), **kwargs)
    if name in result.required_by:
        return Text(f"[+] {name:<34}required by {', '.join(result.required_by[name])}", style="#9aa4b2", **kwargs)
    return Text.assemble(("[ ] ", "#9aa4b2"), f"{name:<34}", (description, "#9aa4b2"), **kwargs)


class CreateScreen(Screen[tuple[str, str, tuple[str, ...]] | None]):
    """Choose a template, libraries, and name for a project.

    The screen dismisses with `(name, template, chosen libraries)` after Create, or None after Cancel.

    Args:
        packages: The `packages` mapping of a release catalog.
        taken: Example and series ids that a project name may not reuse.
        sdks: Library IDs with native SDK downloads for this platform.
        name: Initial project name.
        selection: Libraries chosen at start.
    """

    BINDINGS = [
        ("space", "toggle", "Toggle"),
        ("ctrl+s", "create", "Create"),
        ("ctrl+y", "copy", "Copy command"),
        ("escape", "cancel", "Cancel"),
        Binding("q", "cancel", show=False),
    ]

    def __init__(
        self,
        packages: Mapping[str, Mapping],
        taken: Collection[str] = (),
        sdks: Collection[str] = (),
        name: str = "my_project",
        selection: Iterable[str] = (),
    ) -> None:
        super().__init__()
        self._packages = packages
        self._taken = taken
        self._sdks = set(sdks)
        self._libraries = available(packages)
        self._descriptions = descriptions(packages)
        self._ready = False
        self.project = name
        self.template: str | None = None
        self.chosen: set[str] = {library for library in selection if library in self._libraries}

    @property
    def result(self) -> Resolution:
        """Resolution of the current selection."""
        return resolve(self.chosen, self._packages)

    def compose(self) -> Iterator[Widget]:
        """Compose the library picker interface.

        Yields:
            Widgets in display order.
        """
        yield Static("New project — choose template and libraries", id="picker-title")
        yield Static("Template", classes="picker-label")
        with RadioSet(id="template-selector"):
            yield RadioButton("Python", id="python")
            yield RadioButton("C++", id="cpp")
            yield RadioButton("C++ with Python", id="cpp_python")
            yield RadioButton("C", id="c")
        yield Static("Project name", classes="picker-label")
        yield Input(self.project, placeholder="my_project", id="project-name")
        yield Static("Libraries (Space toggles)", classes="picker-label")
        yield OptionList(id="libraries")
        yield Static(id="picker-status")
        with Horizontal(id="picker-actions"):
            yield Button("Create", id="create", variant="primary")
            yield Button("Copy command", id="copy")
            yield Button("Cancel", id="cancel")
        yield Footer()

    def on_mount(self) -> None:
        """Focus the template choice on mount."""
        self.query_one("#template-selector", RadioSet).focus()
        self._refresh()

    def _refresh(self) -> None:
        """Redraw rows and the status area from the explicit set."""
        result = self.result
        options = self.query_one("#libraries", OptionList)
        highlighted = options.highlighted
        options.clear_options()
        native = self.template not in (None, "python")
        options.add_options(
            Option(
                library_row(library, result, self._descriptions[library]),
                id=library,
                disabled=library in result.required_by or (native and library not in self._sdks),
            )
            for library in self._libraries
        )
        options.highlighted = highlighted or 0
        problems = list(result.errors)
        try:
            validate_name(self.project, self._taken)
        except BackendError as error:
            problems.append(str(error))
        if self.template is None:
            problems.append("Select a template.")
        self._ready = not problems
        lines = [Text(problem, style="bold #ffc857") for problem in problems]
        lines += [Text(f"Warning — {warning}", style="#ffc857") for warning in result.warnings]
        if result.explicit and self.template:
            command = command_line(self.project or "NAME", self.template, result.explicit)
            lines.append(Text(f"Command: {command}", style="#9aa4b2"))
        self.query_one("#picker-status", Static).update(Text("\n").join(lines))

    def action_toggle(self) -> None:
        """Toggle library selection."""
        options = self.query_one("#libraries", OptionList)
        if not options.has_focus or options.highlighted is None:
            return
        option = options.get_option_at_index(options.highlighted)
        if option.id in self.chosen:
            self.chosen.discard(option.id)
        elif not option.disabled:
            self.chosen.add(option.id)
        self._refresh()

    def on_radio_set_changed(self, event: RadioSet.Changed) -> None:
        """Update template selection when radio set changes.

        Args:
            event: RadioSet change event.
        """
        self.template = event.pressed.id
        if self.template != "python":
            self.chosen &= self._sdks
        self._refresh()

    def action_copy(self) -> None:
        """Copy the create command to clipboard."""
        if not self.result.explicit or not self.template:
            self.notify("Choose a template and library first.", severity="warning")
            return
        command = command_line(self.project or "NAME", self.template, self.result.explicit)
        self.app.copy_to_clipboard(command)
        self.notify(f"Copied: {command}")

    def action_create(self) -> None:
        """Create the project with current settings."""
        if self._ready:
            self.dismiss((self.project, self.template, self.result.explicit))

    def action_cancel(self) -> None:
        """Cancel project creation."""
        self.dismiss(None)

    def on_option_list_option_selected(self, event: OptionList.OptionSelected) -> None:
        """Toggle library when an option is selected.

        Args:
            event: Selection event.
        """
        self.action_toggle()

    def on_input_changed(self, event: Input.Changed) -> None:
        """Update project name from input.

        Args:
            event: Input change event.
        """
        self.project = event.value
        self._refresh()

    def on_button_pressed(self, event: Button.Pressed) -> None:
        """Handle button clicks.

        Args:
            event: Button press event.
        """
        if event.button.id == "create":
            self.action_create()
        elif event.button.id == "copy":
            self.action_copy()
        else:
            self.action_cancel()


class DuplicateScreen(ModalScreen[str | None]):
    """Ask for the name of a copy of an example.

    The screen dismisses with the entered name, or None after Cancel.

    Args:
        example: Example to copy.
    """

    BINDINGS = [("escape", "cancel", "Cancel")]

    def __init__(self, example: Example) -> None:
        super().__init__()
        self._example = example

    def compose(self) -> Iterator[Widget]:
        """Compose the duplicate dialog.

        Yields:
            Widgets in display order.
        """
        suggestion = re.sub(r"[^a-z0-9_]", "_", self._example.id.lower())
        with Vertical(classes="dialog duplicate-dialog"):
            yield Static(f"Duplicate {self._example.title}", classes="dialog-title", markup=False)
            yield Static("Name for the copy (it becomes the example ID):", markup=False)
            yield Input(f"{suggestion}_copy", id="duplicate-name")
            with Horizontal(classes="dialog-actions"):
                yield Button("Duplicate", id="duplicate-submit", variant="primary")
                yield Button("Cancel", id="duplicate-cancel")

    def on_mount(self) -> None:
        """Focus the input field on mount."""
        self.query_one(Input).focus()

    def action_cancel(self) -> None:
        """Cancel duplication."""
        self.dismiss(None)

    def on_input_submitted(self, event: Input.Submitted) -> None:
        """Accept the entered name.

        Args:
            event: Input submission event.
        """
        self.dismiss(event.value)

    def on_button_pressed(self, event: Button.Pressed) -> None:
        """Handle button clicks.

        Args:
            event: Button press event.
        """
        if event.button.id == "duplicate-submit":
            self.dismiss(self.query_one(Input).value)
        else:
            self.action_cancel()
