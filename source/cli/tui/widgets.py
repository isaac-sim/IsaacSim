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

"""Provide reusable, presentation-only Textual widgets."""

from __future__ import annotations

import os
import re
import sys
from collections.abc import Iterator
from typing import NamedTuple

from isaacsim_cli.core.models import Catalog, Example, Series
from isaacsim_cli.core.project import PROJECTS
from rich.text import Text
from textual.binding import Binding
from textual.containers import Horizontal, Vertical, VerticalScroll
from textual.content import Content
from textual.message import Message
from textual.reactive import reactive
from textual.style import Style
from textual.widget import Widget
from textual.widgets import Button, Label, Static, Tree
from textual.widgets.tree import TreeNode

Membership = tuple[Series, int, str]
GROUP_TITLES = {"workflows": "Workflows", "benchmarks": "Benchmarks", "demos": "Demos"}
PROJECTS_PATH = PROJECTS.removeprefix("source/examples/") + "/"


class Row(NamedTuple):
    """Example shown in the tree, with its series step context when it belongs to a path."""

    example: Example
    membership: Membership | None = None


def set_enter_hint(widget: Widget, action: str, label: str) -> None:
    """Update the footer hint without changing the widget's Enter behavior.

    Args:
        widget: Widget to update.
        action: Action name.
        label: Display label.
    """
    binding = Binding("enter", action, label, key_display="Enter")
    if widget._bindings.key_to_bindings.get("enter") != [binding]:
        widget._bindings.key_to_bindings["enter"] = [binding]
        widget.refresh_bindings()


class CatalogTree(Tree[Row | None]):
    """Catalog groups with one open group per level; group nodes carry no row.

    Enter on an example row requests the primary action named by ``primary``.
    A click only selects the row.
    """

    BINDINGS = [
        Binding("enter", "activate('run')", "Run", key_display="Enter"),
        Binding("enter", "activate('build')", "Build", key_display="Enter"),
        Binding("enter", "select_cursor", "Expand/collapse", key_display="Enter"),
        Binding("right", "expand", show=False),
        Binding("left", "collapse", show=False),
    ]
    DEFAULT_CSS = """
    CatalogTree {
        height: 1fr;
        border: none;
        background: #181e27;
        scrollbar-color: #365700;
    }

    CatalogTree:focus {
        border: none;
    }

    CatalogTree > .tree--cursor {
        background: #222b37;
    }

    CatalogTree:focus > .tree--cursor {
        background: #365700;
        text-style: bold;
    }
    """

    primary = reactive("", bindings=True)

    class Activated(Message):
        """Request the primary action for an example row.

        Args:
            row: Activated row.
        """

        def __init__(self, row: Row) -> None:
            super().__init__()
            self.row = row

    def check_action(self, action: str, parameters: tuple[object, ...]) -> bool | None:
        """Offer Enter as the primary action on examples and as expand/collapse on groups.

        Args:
            action: Action name.
            parameters: Action parameters.

        Returns:
            Whether the action applies to the highlighted node.
        """
        node = self.cursor_node
        if action == "activate":
            return node is not None and node.data is not None and parameters == (self.primary,)
        if action == "select_cursor":
            return node is not None and node.data is None
        return True

    def action_activate(self, primary: str) -> None:
        """Activate the highlighted example.

        Args:
            primary: Primary action name chosen by the binding.
        """
        self.post_message(self.Activated(self.cursor_node.data))

    def action_expand(self) -> None:
        """Open the highlighted group."""
        if self.cursor_node is not None:
            self.cursor_node.expand()

    def action_collapse(self) -> None:
        """Close the highlighted group."""
        if self.cursor_node is not None:
            self.cursor_node.collapse()

    def on_tree_node_expanded(self, event: Tree.NodeExpanded[Row | None]) -> None:
        """Keep one open group among siblings.

        Args:
            event: Expansion event.
        """
        for sibling in event.node.parent.children:
            if sibling is not event.node and sibling.data is None and sibling.is_expanded:
                sibling.collapse()


class CatalogBrowser(Vertical):
    """Catalog tree with an adjacent detail view."""

    BINDINGS = [Binding("y", "copy_link", "Copy link")]

    class Selected(Message):
        """Report a selected catalog record.

        Args:
            record: Selected catalog record, or None for a group.
        """

        def __init__(self, record: Example | None) -> None:
            super().__init__()
            self.record = record

    class Activated(Message):
        """Request the primary action for an activated example row.

        Args:
            record: Activated catalog record.
        """

        def __init__(self, record: Example) -> None:
            super().__init__()
            self.record = record

    def __init__(self) -> None:
        super().__init__(id="catalog-browser")
        self._catalog: Catalog | None = None
        self._links: dict[str, str] = {}

    def compose(self) -> Iterator[Widget]:
        """Compose catalog results and details.

        Yields:
            Widgets in display order.
        """
        with Horizontal(id="catalog-content"):
            with Vertical(id="results-pane"):
                yield Label("EXAMPLES", classes="eyebrow")
                tree = CatalogTree("Examples", id="catalog-tree")
                tree.show_root = False
                yield tree
            with Vertical(id="detail-column"):
                with VerticalScroll(id="detail-pane"):
                    yield Static("", id="record-detail", markup=False)
                with Horizontal(id="detail-links"):
                    yield Button("Documentation ↗", id="open-docs")
                    yield Button("View source ↗", id="open-source")

    def set_catalog(self, catalog: Catalog, reveal: str | None = None) -> None:
        """Display a validated catalog and select its first example.

        Args:
            catalog: Validated release or active-workspace catalog.
            reveal: Example ID to select instead of the first example.
        """
        self._catalog = catalog
        tree = self.query_one(CatalogTree)
        tree.clear()
        examples_by_id = {example.id: example for example in catalog.examples}
        groups: dict[str, list[Example]] = {
            "Standalone": [],
            "Demos": [],
            "My projects": [],
            "Workflows": [],
            "Benchmarks": [],
        }
        for example in catalog.examples:
            root = example.path.removeprefix("../").split("/", 1)[0]
            if example.path.startswith(PROJECTS_PATH):
                groups["My projects"].append(example)
            elif root != "series":
                groups[GROUP_TITLES.get(root, "Standalone")].append(example)
        revealed = None
        for title, examples in groups.items():
            if examples:
                group = tree.root.add(Text(f"{title} ({len(examples)})"), data=None)
                for example in examples:
                    leaf = group.add_leaf(Text(example.title), data=Row(example))
                    if example.id == reveal:
                        revealed = leaf
        if catalog.series:
            series_root = tree.root.add(Text(f"Series ({len(catalog.series)})"), data=None)
            for series in catalog.series:
                group = series_root.add(Text(f"{series.title} ({len(series.steps)})"), data=None)
                for index, step in enumerate(series.steps, 1):
                    example = examples_by_id[step.example]
                    label = Text(f"{index:02} {example.title} · {step.level}")
                    group.add_leaf(label, data=Row(example, (series, index, step.level)))
        first: TreeNode[Row | None] | None = tree.root.children[0] if tree.root.children else None
        if revealed is not None:
            revealed.parent.expand()
            first = revealed
        while first is not None and first.children:
            first.expand()
            first = first.children[0]
        if first is not None:
            tree.call_after_refresh(tree.move_cursor, first)
            tree.call_after_refresh(tree.focus)

    def on_tree_node_highlighted(self, event: Tree.NodeHighlighted[Row | None]) -> None:
        """Show details for the highlighted example and clear them for a group.

        Args:
            event: Highlight event.
        """
        event.stop()
        row = event.node.data
        self.query_one("#record-detail", Static).update(_record_text(*row) if row else "")
        self._links = _record_links(row.example, self._catalog) if row else {}
        for button in self.query("#detail-links Button"):
            button.display = button.id in self._links
        self.query_one("#detail-links").display = bool(self._links)
        self.post_message(self.Selected(row.example if row else None))

    def action_copy_link(self) -> None:
        """Copy the selected example's first link for terminals that cannot open a browser."""
        if not self._links:
            self.notify("No link for this selection.", severity="warning")
            return
        url = next(iter(self._links.values()))
        self.app.copy_to_clipboard(url)
        self.notify(f"Copied {url}")

    def on_button_pressed(self, event: Button.Pressed) -> None:
        """Open a link button's page, or copy it when no graphical browser is available.

        Console browsers would take over the terminal, so a session without a display copies the URL.

        Args:
            event: Button press event.
        """
        event.stop()
        url = self._links[event.button.id]
        if sys.platform in ("darwin", "win32") or os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"):
            self.app.open_url(url)
            self.notify(f"Opening {url}")
        else:
            self.app.copy_to_clipboard(url)
            self.notify(f"No browser available. Copied {url}")

    def on_catalog_tree_activated(self, event: CatalogTree.Activated) -> None:
        """Forward Enter on an example to the primary action.

        Args:
            event: Activation event.
        """
        event.stop()
        self.post_message(self.Activated(event.row.example))


def _record_links(record: Example, catalog: Catalog) -> dict[str, str]:
    """Return the documentation and source links known for one example.

    Applications outside ``source/examples`` have no examples page, and the user's own projects have no links.

    Args:
        record: Example to link.
        catalog: Catalog providing the documentation and source roots.

    Returns:
        Absolute URLs keyed by link button ID.
    """
    if record.path.startswith(("../applications/", PROJECTS_PATH)):
        return {}
    links = {}
    if catalog.docs_url:
        links["open-docs"] = f"{catalog.docs_url.rstrip('/')}/examples/items/{record.id}.html"
    if catalog.source_url:
        links["open-source"] = f"{catalog.source_url}/{record.path}"
    return links


_INLINE_MARKDOWN = re.compile(r"`([^`]+)`|\*\*([^*]+)\*\*|\[([^\]]+)\]\((https?://[^)\s]+)\)")
_BLOCK_START = re.compile(r"\s*([-*+] |\d+\. |\|)")


def _inline_markdown(text: str) -> Content:
    """Style code spans, bold text, and absolute links in one Markdown line."""
    result, position = Content(), 0
    for match in _INLINE_MARKDOWN.finditer(text):
        result += Content(text[position : match.start()])
        code, bold, label, url = match.groups()
        if code is not None:
            result += Content.styled(code, "#7dd3fc")
        elif bold is not None:
            result += Content.styled(bold, "bold")
        else:
            result += Content.styled(label, Style(underline=True, link=url))
        position = match.end()
    return result + Content(text[position:])


def _markdown_text(text: str) -> Content:
    """Render a README body as wrapped paragraphs with styled headings, code, and absolute links.

    Soft-wrapped lines join into one paragraph so the pane rewraps them; list items and
    table rows start new lines, and fenced code keeps its layout.
    """
    lines: list[Content] = []
    paragraph: list[str] = []
    fenced = False

    def flush() -> None:
        if paragraph:
            lines.append(_inline_markdown(" ".join(paragraph)))
            paragraph.clear()

    for line in text.splitlines():
        if line.lstrip().startswith("```"):
            flush()
            fenced = not fenced
        elif fenced:
            lines.append(Content.styled(f"  {line}", "#7dd3fc"))
        elif not line.strip():
            flush()
            if lines and lines[-1].plain:
                lines.append(Content())
        elif line.startswith("#"):
            flush()
            lines.append(Content.styled(line.lstrip("#").strip().upper(), "bold #8d96a6"))
        elif _BLOCK_START.match(line) or not paragraph:
            flush()
            paragraph.append(line.rstrip())
        else:
            paragraph.append(line.strip())
    flush()
    return Content("\n").join(lines) + Content("\n")


def _record_text(record: Example, membership: tuple[Series, int, str] | None = None) -> Content:
    """Format one catalog detail record without markup interpretation."""
    kind, description, kind_style = _record_kind(record, membership)
    detail = Content()
    detail += Content.styled(kind, f"bold {kind_style}")
    detail += Content.styled(f"  {description}", "#9aa4b2")
    detail += Content("\n\n")
    detail += Content.styled(record.title, "bold #f5f7fa")
    detail += Content.styled(f"\n{record.id}", "#76b900")
    detail += Content(f"\n\n{record.summary}\n")
    if record.description:
        detail += Content("\n") + _markdown_text(record.description)
    fields = (
        ("PATH", (record.path,)),
        ("BUILD / RUN", (record.build_adapter, record.run_adapter)),
        ("CATEGORIES", record.categories),
        ("TOPICS", record.topics),
        ("SYSTEM REQUIREMENTS", record.system_requirements),
        ("TESTS", record.tests),
        ("OWNERS", record.owners),
    )
    for heading, values in fields:
        if not values:
            continue
        detail += Content.styled(f"\n{heading}\n", "bold #8d96a6")
        detail += Content("  " + "\n  ".join(values) + "\n")
    if record.module_requirements:
        detail += Content.styled("\nSDK MODULES\n", "bold #8d96a6")
        for requirement in record.module_requirements:
            surfaces = ", ".join(requirement.surfaces)
            detail += Content(f"  {requirement.name}: {surfaces}\n")
    return detail


def _record_kind(record: Example, membership: tuple[Series, int, str] | None = None) -> tuple[str, str, str]:
    """Return the visible catalog role, explanation, and accent color."""
    root = record.path.split("/", 1)[0]
    if membership is not None:
        series, index, level = membership
        description = f"Step {index} of {len(series.steps)} in {series.title} · {level}."
        return "SERIES STEP", description, "#c4b5fd"
    if root == "demos":
        return "DEMO", "Interactive workflow combining library features.", "#7dd3fc"
    if root == "workflows":
        return "WORKFLOW", "Runnable end-to-end user goal.", "#7dd3fc"
    if root == "series":
        return "SERIES STEP", "Independently runnable lesson in a series.", "#c4b5fd"
    if root == "libraries":
        return "STANDALONE EXAMPLE", "One independently runnable example.", "#76b900"
    return "EXAMPLE", "Independently runnable catalog example.", "#9aa4b2"


__all__ = ["CatalogBrowser", "CatalogTree", "set_enter_hint"]
