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

"""Draw system diagrams on a grid in one visual style, as standalone SVG files with light and dark themes.

A diagram is built from groups (process or component boundaries), boxes (components), orthogonal edges, labels,
notes, separators, dots, rules and lifelines. ``Diagram.check`` finds overflowing and overlapping text and
connectors that cross boxes. ``Sequence`` lays out a sequence diagram on top of ``Diagram``.

.. code-block:: python

    d = Diagram("Reads come from World State", key="Thick arrow = crosses a process.")
    d.group("client", 24, 64, 220, 200, "Client process")
    remote = d.box("remote", 40, 104, 188, name="RemoteContext", code="IContext", lines=["client API"])
    problems = d.check()
    svg_text = d.svg()
"""

from __future__ import annotations

import html
import os
import re
import subprocess
import tempfile
from collections.abc import Iterable
from collections.abc import Sequence as SequenceOf
from pathlib import Path
from typing import Any

#: Approximate advance per character, in font-size units, for sans 400 (n), sans 600 (b) and mono (m).
TEXT_ADVANCE = {"n": 0.56, "b": 0.62, "m": 0.62}

#: Font size and style (see ``TEXT_ADVANCE``) of each text role.
ROLE = {
    "title": (15, "b"),
    "key": (11.5, "n"),
    "gl": (10.5, "b"),
    "t": (13, "b"),
    "c": (11.5, "m"),
    "d": (11.5, "n"),
    "l": (11.5, "n"),
    "note": (11.5, "n"),
    "sep": (11, "b"),
}

#: Box and dot kinds: plain, highlighted, new, good, bad, and informational (dashed).
BOX_KINDS = ("n", "hi", "new", "ok", "bad", "info")

#: Edge kinds: call (solid), reply (dashed), cross (thick, crosses a process), new (accent).
EDGE_KINDS = ("call", "reply", "cross", "new")

#: Light theme colors.
LIGHT = {
    "ink": "#1b2430",
    "muted": "#5b6778",
    "rule": "#c9d0da",
    "surface": "#ffffff",
    "tint": "#f3f5f8",
    "accent": "#2c5d8f",
    "new": "#5a4a9c",
    "ok": "#2f7a4f",
    "bad": "#a33a2f",
    "warn": "#9a6200",
}

#: Dark theme colors.
DARK = {
    "ink": "#e3e8ef",
    "muted": "#9aa6b6",
    "rule": "#3a4452",
    "surface": "#1a2029",
    "tint": "#202733",
    "accent": "#7fb0e3",
    "new": "#b3a6ee",
    "ok": "#74c69a",
    "bad": "#ec8a7f",
    "warn": "#e2b15a",
}

# Drawing order of item types: later types draw on top.
_DRAW_ORDER = {"group": 0, "life": 1, "rule": 1, "sep": 2, "edge": 3, "box": 4, "note": 4, "dot": 5, "label": 5}

# A text for checking: id, role, left x, baseline y, width, font size, owning box or group id.
_Text = tuple[str, str, float, float, float, float, "str | None"]


def text_width(text: str, size: float, style: str = "n") -> float:
    """Estimate the width of a line of text.

    Args:
        text: The text.
        size: Font size.
        style: Font style key of ``TEXT_ADVANCE``.

    Returns:
        The approximate width, in SVG units.
    """
    return len(text) * size * TEXT_ADVANCE[style]


def slug(text: str) -> str:
    """Make an item id from free text.

    Args:
        text: Any text.

    Returns:
        Lowercase letters and digits joined by hyphens, at most 48 characters, or ``x`` when nothing is left.
    """
    return re.sub(r"[^a-z0-9]+", "-", text.lower()).strip("-")[:48] or "x"


def _variables(palette: dict[str, str]) -> str:
    return ";".join(f"--sd-{name}:{value}" for name, value in palette.items())


def css(scope: str = ".sd") -> str:
    """Build the shared stylesheet.

    Args:
        scope: CSS selector of the diagram root element.

    Returns:
        The stylesheet: light by default, dark under ``prefers-color-scheme: dark`` or a ``dark`` class or theme
        attribute. The ``:root`` form of the dark rule applies to a standalone SVG file, whose root element is
        the diagram itself.
    """
    s = scope
    return f"""
{s}{{{_variables(LIGHT)};font-family:"IBM Plex Sans",system-ui,-apple-system,"Segoe UI",Roboto,sans-serif}}
@media (prefers-color-scheme: dark){{:root:not([data-theme=light]) {s},{s}:root{{{_variables(DARK)}}}}}
:root[data-theme=dark] {s},html.dark {s},{s}.dark{{{_variables(DARK)}}}
{s} .bg{{fill:var(--sd-surface)}}
{s} .grp rect{{fill:var(--sd-tint);stroke:var(--sd-rule);stroke-width:1.2}}
{s} .grp.inner rect{{fill:none;stroke-dasharray:4 4}}
{s} .gl{{font-size:10.5px;font-weight:600;letter-spacing:.08em;fill:var(--sd-muted)}}
{s} .n rect,{s} .lane rect{{fill:var(--sd-surface);stroke:var(--sd-ink);stroke-width:1.25}}
{s} .hi rect{{fill:color-mix(in srgb,var(--sd-accent) 12%,var(--sd-surface));stroke:var(--sd-accent);stroke-width:1.75}}
{s} .new rect{{fill:color-mix(in srgb,var(--sd-new) 12%,var(--sd-surface));stroke:var(--sd-new);stroke-width:1.75}}
{s} .ok rect{{fill:color-mix(in srgb,var(--sd-ok) 14%,var(--sd-surface));stroke:var(--sd-ok);stroke-width:1.6}}
{s} .bad rect{{fill:color-mix(in srgb,var(--sd-bad) 11%,var(--sd-surface));stroke:var(--sd-bad);stroke-width:1.5}}
{s} .info rect{{fill:var(--sd-surface);stroke:var(--sd-muted);stroke-width:1.25;stroke-dasharray:5 4}}
{s} .note rect{{fill:color-mix(in srgb,var(--sd-new) 12%,var(--sd-surface));stroke:var(--sd-new);stroke-width:1.5}}
{s} .title{{font-size:15px;font-weight:600;fill:var(--sd-ink)}}
{s} .key{{font-size:11.5px;fill:var(--sd-muted)}}
{s} .t{{font-size:13px;font-weight:600;fill:var(--sd-ink);text-anchor:middle}}
{s} .c{{font:500 11.5px "IBM Plex Mono",ui-monospace,Menlo,Consolas,monospace;fill:var(--sd-accent);text-anchor:middle}}
{s} .d{{font-size:11.5px;fill:var(--sd-muted);text-anchor:middle}}
{s} .note text{{font-size:11.5px;fill:var(--sd-ink);text-anchor:middle}}
{s} .l{{font-size:11.5px;fill:var(--sd-ink);paint-order:stroke;stroke:var(--sd-surface);stroke-width:4px;stroke-linejoin:round}}
{s} .l.q{{fill:var(--sd-muted)}}
{s} .sep line{{stroke:var(--sd-muted);stroke-width:1;stroke-dasharray:2 4}}
{s} .sep text{{font-size:11px;font-weight:600;fill:var(--sd-muted);text-anchor:end}}
{s} .rule{{stroke:var(--sd-muted);stroke-width:1.25}}
{s} .dot{{fill:var(--sd-ink);stroke:var(--sd-ink);stroke-width:1.5}}
{s} .dot.hi{{fill:var(--sd-accent);stroke:var(--sd-accent)}}
{s} .dot.new{{fill:var(--sd-new);stroke:var(--sd-new)}}
{s} .dot.ok{{fill:var(--sd-ok);stroke:var(--sd-ok)}}
{s} .dot.bad{{fill:var(--sd-bad);stroke:var(--sd-bad)}}
{s} .dot.info{{fill:var(--sd-muted);stroke:var(--sd-muted)}}
{s} .dot.hollow{{fill:var(--sd-surface)}}
{s} .life{{stroke:var(--sd-rule);stroke-width:1.25;stroke-dasharray:4 4}}
{s} .e{{fill:none;stroke:var(--sd-muted);stroke-width:1.4}}
{s} .e.reply{{stroke-dasharray:5 4}}
{s} .e.cross{{stroke:var(--sd-ink);stroke-width:2.2}}
{s} .e.new{{stroke:var(--sd-new);stroke-width:2}}
{s} .mk-call,{s} .mk-reply{{fill:var(--sd-muted)}}
{s} .mk-cross{{fill:var(--sd-ink)}}
{s} .mk-new{{fill:var(--sd-new)}}
""".strip()


def _check_anchor(anchor: str) -> None:
    if anchor not in ("start", "middle", "end"):
        raise ValueError(f"unknown text anchor {anchor!r}; use start, middle or end")


def _escape(value: object) -> str:
    return html.escape(str(value), quote=True)


class Diagram:
    """A diagram on a frame of fixed width. Coordinates are SVG units; keep them on a grid of 8.

    Args:
        title: Title drawn at the top left, and the SVG title.
        key: Optional line under the title that explains the notation.
        width: Frame width.
        desc: Accessible description; defaults to the title.
        sid: Prefix of the arrowhead marker ids. Give each diagram on one HTML page its own.
    """

    def __init__(
        self, title: str, key: str | None = None, width: int = 760, desc: str | None = None, sid: str = "sd"
    ) -> None:
        #: Title drawn at the top left.
        self.title = title
        #: Optional notation line under the title.
        self.key = key
        #: Frame width.
        self.width = width
        #: Prefix of the arrowhead marker ids.
        self.sid = sid
        #: Accessible description.
        self.desc = desc or title
        #: Items in the order they were added.
        self.items: list[dict[str, Any]] = []
        #: Ids in use.
        self.ids: set[str] = set()
        #: First free y below the title block.
        self.top = 64 if key else 48

    # ----- primitives -----
    def _claim_id(self, item_id: str) -> str:
        item_id = slug(item_id)
        if item_id in self.ids:
            raise ValueError(f"duplicate id {item_id!r}")
        self.ids.add(item_id)
        return item_id

    def group(self, item_id: str, x: float, y: float, w: float, h: float, label: str, inner: bool = False) -> None:
        """Add a process or component boundary. The label is drawn in capitals at the top left.

        Args:
            item_id: Unique id.
            x: Left edge.
            y: Top edge.
            w: Width.
            h: Height.
            label: Group label.
            inner: Draw a dashed boundary without fill, for a part inside another group.
        """
        self.items.append(
            {
                "t": "group",
                "id": self._claim_id(item_id),
                "x": x,
                "y": y,
                "w": w,
                "h": h,
                "label": label.upper(),
                "inner": inner,
            }
        )

    def box(
        self,
        item_id: str,
        x: float,
        y: float,
        w: float,
        h: float | None = None,
        name: str = "",
        code: str | None = None,
        lines: Iterable[str] = (),
        kind: str = "n",
    ) -> dict[str, float]:
        """Add a component: a name, an optional code line (class or API), then short description lines.

        Args:
            item_id: Unique id.
            x: Left edge.
            y: Top edge.
            w: Width.
            h: Height; defaults to 40 plus 16 per line after the name.
            name: Component name.
            code: Optional class or API name, drawn in monospace.
            lines: Description lines.
            kind: One of ``BOX_KINDS``.

        Returns:
            The geometry: ``x``, ``y``, ``w``, ``h``, centre ``cx`` and ``cy``, and edges ``l``, ``r``, ``top``
            and ``bot``.

        Raises:
            ValueError: If the kind is unknown or the id is in use.
        """
        if kind not in BOX_KINDS:
            raise ValueError(f"unknown box kind {kind!r}")
        lines = list(lines)
        rows = ([code] if code else []) + lines
        h = h or 40 + 16 * len(rows)
        self.items.append(
            {
                "t": "box",
                "id": self._claim_id(item_id),
                "x": x,
                "y": y,
                "w": w,
                "h": h,
                "name": name,
                "code": code,
                "lines": lines,
                "kind": kind,
            }
        )
        return {
            "x": x,
            "y": y,
            "w": w,
            "h": h,
            "cx": x + w / 2,
            "cy": y + h / 2,
            "l": x,
            "r": x + w,
            "top": y,
            "bot": y + h,
        }

    def edge(
        self,
        item_id: str,
        points: SequenceOf[tuple[float, float]],
        kind: str = "call",
        label: str | None = None,
        at: tuple[float, float] | None = None,
        anchor: str = "start",
        quiet: bool = False,
    ) -> None:
        """Add an orthogonal connector with an arrowhead at its last point. Start and end it on box edges.

        Args:
            item_id: Unique id.
            points: Corner points ``[(x, y), ...]``; each segment is horizontal or vertical.
            kind: One or more of ``EDGE_KINDS`` separated by spaces; ``"cross reply"`` is a thick dashed reply.
            label: Optional label.
            at: Label baseline position; defaults to 7 above the middle of a horizontal first segment, or 6 to
                the right of the middle of a vertical one.
            anchor: SVG text anchor of the label, used with ``at``.
            quiet: Draw the label in the muted color.

        Raises:
            ValueError: If a kind or the anchor is unknown, or the id is in use.
        """
        if not kind or not all(part in EDGE_KINDS for part in kind.split()):
            raise ValueError(f"unknown edge kind {kind!r}")
        _check_anchor(anchor)
        if label and at is None:
            (x1, y1), (x2, y2) = points[0], points[1]
            at = ((x1 + x2) / 2, min(y1, y2) - 7) if y1 == y2 else (x1 + 6, (y1 + y2) / 2 + 4)
            anchor = "middle" if y1 == y2 else "start"
        self.items.append(
            {
                "t": "edge",
                "id": self._claim_id(item_id),
                "pts": list(points),
                "kind": kind,
                "label": label,
                "at": at,
                "anchor": anchor,
                "quiet": quiet,
            }
        )

    def label(self, item_id: str, x: float, y: float, words: str, anchor: str = "start", quiet: bool = True) -> None:
        """Add a free-standing label.

        Args:
            item_id: Unique id.
            x: Anchor x.
            y: Baseline y.
            words: Label text.
            anchor: SVG text anchor: ``start``, ``middle`` or ``end``.
            quiet: Draw it in the muted color.

        Raises:
            ValueError: If the anchor is unknown or the id is in use.
        """
        _check_anchor(anchor)
        self.items.append(
            {
                "t": "label",
                "id": self._claim_id(item_id),
                "x": x,
                "y": y,
                "words": words,
                "anchor": anchor,
                "quiet": quiet,
            }
        )

    def note(self, item_id: str, x: float, y: float, w: float, lines: str | Iterable[str]) -> None:
        """Add an accent note: something that happens at this point, not a component.

        Args:
            item_id: Unique id.
            x: Left edge.
            y: Top edge.
            w: Width.
            lines: One line, or several.
        """
        lines = [lines] if isinstance(lines, str) else list(lines)
        self.items.append(
            {
                "t": "note",
                "id": self._claim_id(item_id),
                "x": x,
                "y": y,
                "w": w,
                "h": 12 + 16 * len(lines),
                "lines": lines,
            }
        )

    def sep(self, item_id: str, x1: float, x2: float, y: float, words: str) -> None:
        """Add a dotted divider with a right-aligned label, such as "physics' next step".

        Args:
            item_id: Unique id.
            x1: Left end.
            x2: Right end, where the label ends.
            y: Height of the line.
            words: Label text.
        """
        self.items.append({"t": "sep", "id": self._claim_id(item_id), "x1": x1, "x2": x2, "y": y, "words": words})

    def dot(self, item_id: str, x: float, y: float, kind: str = "n", hollow: bool = False) -> None:
        """Add an event mark of radius 6: filled means something happened, hollow means it did not.

        Args:
            item_id: Unique id.
            x: Centre x.
            y: Centre y.
            kind: One of ``BOX_KINDS``.
            hollow: Draw an outline only.

        Raises:
            ValueError: If the kind is unknown or the id is in use.
        """
        if kind not in BOX_KINDS:
            raise ValueError(f"unknown dot kind {kind!r}")
        self.items.append({"t": "dot", "id": self._claim_id(item_id), "x": x, "y": y, "kind": kind, "hollow": hollow})

    def rule(self, x1: float, y1: float, x2: float, y2: float) -> None:
        """Add a plain solid line without an arrowhead, such as a time axis or a tick.

        Args:
            x1: Start x.
            y1: Start y.
            x2: End x.
            y2: End y.
        """
        self.items.append({"t": "rule", "x1": x1, "y1": y1, "x2": x2, "y2": y2})

    def lifeline(self, x: float, y1: float, y2: float) -> None:
        """Add a dashed vertical lifeline.

        Args:
            x: Line x.
            y1: Top.
            y2: Bottom.
        """
        self.items.append({"t": "life", "x": x, "y1": y1, "y2": y2})

    # ----- geometry -----
    def height(self) -> int:
        """Compute the frame height from the lowest item.

        Returns:
            The height, with a margin of 24 below the lowest item.
        """
        bottom = self.top
        for it in self.items:
            if "h" in it:
                bottom = max(bottom, it["y"] + it["h"])
            elif it["t"] == "edge":
                bottom = max(bottom, *(p[1] for p in it["pts"]), (it["at"] or (0, 0))[1] + 4)
            elif it["t"] in ("sep", "label", "dot"):
                bottom = max(bottom, it["y"] + 6)
            elif it["t"] == "rule":
                bottom = max(bottom, it["y1"], it["y2"])
            elif it["t"] == "life":
                bottom = max(bottom, it["y2"])
        return int(bottom + 24)

    def _texts(self) -> list[_Text]:
        out: list[_Text] = []

        def add(text_id: str, role: str, x: float, y: float, text: str, anchor: str, owner: str | None = None) -> None:
            size, style = ROLE[role]
            w = text_width(text, size, style)
            left = x - w / 2 if anchor == "middle" else (x - w if anchor == "end" else x)
            out.append((text_id, role, left, y, w, size, owner))

        if self.title:
            add("title", "title", 24, 30, self.title, "start")
        if self.key:
            add("key", "key", 24, 48, self.key, "start")
        for it in self.items:
            t = it["t"]
            if t == "group":
                add(it["id"], "gl", it["x"] + 14, it["y"] + 20, it["label"], "start", it["id"])
            elif t == "box":
                cx = it["x"] + it["w"] / 2
                for text_id, role, y, text in self._box_lines(it):
                    add(text_id, role, cx, y, text, "middle", it["id"])
            elif t == "note":
                cx = it["x"] + it["w"] / 2
                for k, text in enumerate(it["lines"]):
                    add(f"{it['id']}-{k}", "note", cx, it["y"] + 20 + 16 * k, text, "middle", it["id"])
            elif t == "edge" and it["label"]:
                add(it["id"], "l", it["at"][0], it["at"][1], it["label"], it["anchor"])
            elif t == "label":
                add(it["id"], "l", it["x"], it["y"], it["words"], it["anchor"])
            elif t == "sep":
                add(it["id"], "sep", it["x2"], it["y"] - 6, it["words"], "end")
        return out

    @staticmethod
    def _box_lines(it: dict[str, Any]) -> list[tuple[str, str, float, str]]:
        rows = [(f"{it['id']}-name", "t", it["name"])]
        if it["code"]:
            rows.append((f"{it['id']}-code", "c", it["code"]))
        rows += [(f"{it['id']}-d{k}", "d", text) for k, text in enumerate(it["lines"])]
        # Centre the block of lines vertically: first baseline, then 16 apart.
        block = 16 * (len(rows) - 1)
        y0 = it["y"] + it["h"] / 2 - block / 2 + 4.5
        return [(text_id, role, y0 + 16 * k, text) for k, (text_id, role, text) in enumerate(rows)]

    def check(self) -> list[str]:
        """Check the layout statically.

        Finds text that overflows its box or the frame in width or height, overlapping texts, labels on boxes,
        connectors through boxes or group labels, slanted segments, points outside the frame, and type under 10.5.
        Widths are approximate, so still look at a rendered preview.

        Returns:
            One message per problem; empty when the layout is clean.
        """
        frame_w, frame_h = self.width, self.height()
        issues = []
        boxes = [it for it in self.items if it["t"] in ("box", "note")]
        texts = self._texts()
        # One rectangle per text, in the order of ``texts``: ids of different items' texts can coincide.
        rects = [(left, y - size * 0.8, left + w, y + size * 0.25) for _, _, left, y, w, size, _ in texts]
        for (text_id, _role, left, _y, w, size, _owner), r in zip(texts, rects, strict=True):
            if size < 10.5:
                issues.append(f"{text_id}: font {size} under 10.5")
            if left < 8 or left + w > frame_w - 16:
                issues.append(f"{text_id}: text runs outside the frame (x {left:.0f}..{left + w:.0f}, frame {frame_w})")
            if r[1] < 0 or r[3] > frame_h:
                issues.append(f"{text_id}: text runs outside the frame (y {r[1]:.0f}..{r[3]:.0f}, frame {frame_h})")
        for b in boxes:
            for (text_id, _role, left, _y, w, _size, owner), r in zip(texts, rects, strict=True):
                if owner != b["id"]:
                    continue
                if left < b["x"] + 8 or left + w > b["x"] + b["w"] - 8:
                    issues.append(
                        f"{text_id}: text about {w:.0f} wide needs a box of {w + 16:.0f}; {b['id']} is {b['w']}. "
                        "Widen the box or break the line"
                    )
                if r[1] < b["y"] + 2 or r[3] > b["y"] + b["h"] - 2:
                    issues.append(f"{text_id}: text runs outside the height of {b['id']}; make the box taller")
        for a in range(len(texts)):
            for b in range(a + 1, len(texts)):
                ra, rb = rects[a], rects[b]
                if ra[0] < rb[2] and rb[0] < ra[2] and ra[1] < rb[3] and rb[1] < ra[3]:
                    issues.append(f"texts overlap: {texts[a][0]} and {texts[b][0]}")
        for (text_id, role, *_), r in zip(texts, rects, strict=True):
            if role not in ("l", "sep", "title", "key", "gl"):
                continue
            for b in boxes:
                if r[0] < b["x"] + b["w"] and b["x"] < r[2] and r[1] < b["y"] + b["h"] and b["y"] < r[3]:
                    issues.append(f"{text_id}: label lies on {b['id']}")
        group_labels = [(text[0], r) for text, r in zip(texts, rects, strict=True) if text[1] == "gl"]
        for e in (it for it in self.items if it["t"] == "edge"):
            for (x1, y1), (x2, y2) in zip(e["pts"], e["pts"][1:], strict=False):
                for group_id, r in group_labels:
                    if (
                        min(x1, x2) <= r[2] + 4
                        and r[0] - 4 <= max(x1, x2)
                        and min(y1, y2) <= r[3] + 2
                        and r[1] - 2 <= max(y1, y2)
                    ):
                        issues.append(f"{e['id']}: connector runs through the label of group {group_id}")
                if x1 != x2 and y1 != y2:
                    issues.append(
                        f"{e['id']}: segment ({x1:g}, {y1:g}) to ({x2:g}, {y2:g}) is slanted; boxes of "
                        "different heights have different cy, so pick one y (or x) for both ends"
                    )
                lo_x, hi_x, lo_y, hi_y = min(x1, x2), max(x1, x2), min(y1, y2), max(y1, y2)
                for b in boxes:
                    if (
                        lo_x < b["x"] + b["w"] - 2
                        and b["x"] + 2 < hi_x + 0.5
                        and lo_y < b["y"] + b["h"] - 2
                        and b["y"] + 2 < hi_y + 0.5
                    ):
                        issues.append(f"{e['id']}: connector crosses {b['id']}")
            for x, y in e["pts"]:
                if not (0 <= x <= frame_w and 0 <= y <= frame_h):
                    issues.append(f"{e['id']}: point ({x}, {y}) outside the frame")
        return issues

    # ----- SVG and HTML -----
    def _svg_body(self, sid: str | None = None) -> str:
        sid = sid or self.sid
        out = ["<defs>"]
        for k in EDGE_KINDS:
            size = 5.5 if k == "cross" else 7
            out.append(
                f"<marker id='{sid}-{k}' viewBox='0 0 10 10' refX='9' refY='5' markerWidth='{size}' "
                f"markerHeight='{size}' orient='auto-start-reverse'><path class='mk-{k}' d='M0 0L10 5L0 10z'/></marker>"
            )
        out.append("</defs>")
        if self.title:
            out.append(f"<text class='title' x='24' y='30'>{_escape(self.title)}</text>")
        if self.key:
            out.append(f"<text class='key' x='24' y='48'>{_escape(self.key)}</text>")
        for it in sorted(self.items, key=lambda it: _DRAW_ORDER[it["t"]]):
            t = it["t"]
            if t == "group":
                cls = "grp inner" if it["inner"] else "grp"
                out.append(
                    f"<g class='{cls}'><rect x='{it['x']}' y='{it['y']}' width='{it['w']}' height='{it['h']}' "
                    f"rx='12'/><text class='gl' x='{it['x'] + 14}' y='{it['y'] + 20}'>{_escape(it['label'])}</text></g>"
                )
            elif t == "rule":
                out.append(f"<line class='rule' x1='{it['x1']}' x2='{it['x2']}' y1='{it['y1']}' y2='{it['y2']}'/>")
            elif t == "dot":
                cls = f"dot {it['kind']}" + (" hollow" if it["hollow"] else "")
                out.append(f"<circle class='{cls}' cx='{it['x']}' cy='{it['y']}' r='6'/>")
            elif t == "life":
                out.append(f"<line class='life' x1='{it['x']}' x2='{it['x']}' y1='{it['y1']}' y2='{it['y2']}'/>")
            elif t == "box":
                cx = it["x"] + it["w"] / 2
                s = (
                    f"<g class='{it['kind']}'><rect x='{it['x']}' y='{it['y']}' width='{it['w']}' height='{it['h']}' "
                    f"rx='8'/>"
                )
                for _text_id, role, y, words in self._box_lines(it):
                    s += f"<text class='{role}' x='{cx:g}' y='{y:g}'>{_escape(words)}</text>"
                out.append(s + "</g>")
            elif t == "note":
                cx = it["x"] + it["w"] / 2
                s = f"<g class='note'><rect x='{it['x']}' y='{it['y']}' width='{it['w']}' height='{it['h']}' rx='6'/>"
                for k, words in enumerate(it["lines"]):
                    s += f"<text x='{cx:g}' y='{it['y'] + 20 + 16 * k}'>{_escape(words)}</text>"
                out.append(s + "</g>")
            elif t == "edge":
                d = "M" + " L".join(f"{x:g},{y:g}" for x, y in it["pts"])
                out.append(f"<path class='e {it['kind']}' d='{d}' marker-end='url(#{sid}-{it['kind'].split()[0]})'/>")
                if it["label"]:
                    q = " q" if it["quiet"] else ""
                    out.append(
                        f"<text class='l{q}' x='{it['at'][0]:g}' y='{it['at'][1]:g}' "
                        f"text-anchor='{it['anchor']}'>{_escape(it['label'])}</text>"
                    )
            elif t == "label":
                q = " q" if it["quiet"] else ""
                out.append(
                    f"<text class='l{q}' x='{it['x']}' y='{it['y']}' text-anchor='{it['anchor']}'>"
                    f"{_escape(it['words'])}</text>"
                )
            elif t == "sep":
                out.append(
                    f"<g class='sep'><line x1='{it['x1']}' x2='{it['x2']}' y1='{it['y']}' y2='{it['y']}'/>"
                    f"<text x='{it['x2']}' y='{it['y'] - 6}'>{_escape(it['words'])}</text></g>"
                )
        return "".join(out)

    def html(self, extra_class: str = "", sid: str | None = None) -> str:
        """Render inline SVG for an HTML page that includes ``css()`` once.

        Args:
            extra_class: Extra classes on the root element, such as ``dark``.
            sid: Marker id prefix. Give each diagram on one page its own: arrowhead markers are found by id
                page-wide, and the first match wins.

        Returns:
            The SVG element.
        """
        frame_h = self.height()
        cls = f"sd {extra_class}".strip()
        return (
            f"<svg class='{cls}' viewBox='0 0 {self.width} {frame_h}' role='img' "
            f"aria-label='{html.escape(self.desc, quote=True)}'>"
            f"<rect class='bg' width='100%' height='100%'/>{self._svg_body(sid)}</svg>"
        )

    def svg(self) -> str:
        """Render a standalone SVG file with its own stylesheet.

        Returns:
            The file content: light by default, dark under ``prefers-color-scheme: dark``.
        """
        frame_h = self.height()
        return (
            f"<svg xmlns='http://www.w3.org/2000/svg' class='sd' viewBox='0 0 {self.width} {frame_h}' "
            f"width='{self.width}' height='{frame_h}' role='img' aria-label='{html.escape(self.desc, quote=True)}'>"
            f"<title>{html.escape(self.title)}</title><style>{css('.sd')}</style>"
            f"<rect class='bg' width='100%' height='100%'/>{self._svg_body()}</svg>\n"
        )

    def save(self, path: str | Path) -> None:
        """Write the diagram to a file.

        Args:
            path: A ``.svg`` path for a standalone SVG, or an ``.html`` path for a light and dark preview page.

        Raises:
            ValueError: If the suffix is neither.
        """
        path = Path(path)
        if path.suffix == ".svg":
            text = self.svg()
        elif path.suffix == ".html":
            text = preview_page([self])
        else:
            raise ValueError(f"unsupported diagram file type: {path}")
        path.write_text(text, encoding="utf-8", newline="\n")


class Sequence:
    """A sequence diagram: lanes left to right, one row per message, process groups behind the lanes.

    .. code-block:: python

        s = Sequence("A write is stored as input", lanes=[("ctl", "Control code", "user script"), ...],
                     groups=[("client", "Client process", "ctl", "remote"), ...])
        s.call("ctl", "remote", "1 set targets")
        s.call("remote", "ctl", "2 ok", reply=True)
        s.note(["remote"], "3 recorded in the written set")
        s.sep("physics' next step")
        d = s.diagram()

    Args:
        title: Diagram title.
        lanes: ``(key, name)`` or ``(key, name, subtitle)`` per lane, left to right.
        groups: ``(id, label, first lane key, last lane key)`` per process group.
        key: Optional notation line under the title.
        width: Frame width.
        lane_w: Lane head width; defaults to the widest name, within the space per lane.
        desc: Accessible description; defaults to the title.
        sid: Marker id prefix.

    Raises:
        ValueError: If the lane names do not fit the frame.
    """

    def __init__(
        self,
        title: str,
        lanes: Iterable[SequenceOf[str | None]],
        groups: Iterable[tuple[str, str, str, str]] = (),
        key: str | None = None,
        width: int = 760,
        lane_w: int | None = None,
        desc: str | None = None,
        sid: str = "sq",
    ) -> None:
        #: The diagram being drawn.
        self.d = Diagram(title, key=key, width=width, desc=desc, sid=sid)
        #: ``(key, name, subtitle)`` per lane.
        self.lanes = [(k, n, rest[0] if rest else None) for k, n, *rest in lanes]
        count = len(self.lanes)
        keys = [k for k, _, _ in self.lanes]
        #: Process groups.
        self.groups = list(groups)
        # A gap of 24 between neighbouring groups, and 8 inside each group's sides.
        starts = {keys.index(g[2]) for g in self.groups if keys.index(g[2]) > 0}
        pad = 24 + (8 if self.groups else 0)
        span = (width - 2 * pad - (24 + 16) * len(starts)) / count
        #: Lifeline x per lane key.
        self.x: dict[str, int] = {}
        x = pad
        for i, k in enumerate(keys):
            if i in starts:
                x += 24 + 16
            self.x[k] = round(x + span / 2)
            x += span
        need = -(-max(max(text_width(n, 13, "b"), text_width(s or "", 11.5)) for _, n, s in self.lanes) // 1) + 16
        #: Lane head width.
        self.lane_w = lane_w or int(min(span - 8, max(need, 96)))
        if self.lane_w < need:
            more = int((need - self.lane_w) * count) + 8
            raise ValueError(
                f"lane names need lanes {need:.0f} wide; make the frame about {width + more} wide, or shorten the names"
            )
        #: Top of the process groups.
        self.gtop = self.d.top
        #: Top of the lane heads.
        self.head_y = self.gtop + (32 if self.groups else 0)
        #: Next message row.
        self.y = self.head_y + 48 + 32
        #: Number of rows so far, for default ids.
        self.n = 0

    def _next(self, extra: float = 0) -> float:
        y = self.y
        self.y += 40 + extra
        return y

    def call(
        self,
        a: str,
        b: str,
        label: str,
        below: str | None = None,
        reply: bool = False,
        new: bool = False,
        cross: bool = False,
        item_id: str | None = None,
    ) -> None:
        """Add a message from lane ``a`` to lane ``b``.

        Args:
            a: Sender lane key.
            b: Receiver lane key.
            label: Message label, above the arrow.
            below: Optional second line under the arrow.
            reply: Dashed.
            new: Accent color.
            cross: Thick, crosses a process.
            item_id: Id; defaults to ``m<row>``.
        """
        self.n += 1
        y = self._next(14 if below else 0)
        x1, x2 = self.x[a], self.x[b]
        direction = 1 if x2 > x1 else -1
        kind = " ".join(
            ["new" if new else "cross" if cross else "call" if not reply else "reply"]
            + (["reply"] if reply and (new or cross) else [])
        )
        item_id = item_id or f"m{self.n}"
        self.d.edge(
            item_id,
            [(x1 + 4 * direction, y), (x2 - 4 * direction, y)],
            kind=kind,
            label=label,
            at=((x1 + x2) / 2, y - 7),
            anchor="middle",
        )
        if below:
            self.d.label(item_id + "-below", (x1 + x2) / 2, y + 16, below, anchor="middle")

    def note(
        self, over: SequenceOf[str], lines: str | Iterable[str], item_id: str | None = None, w: int | None = None
    ) -> None:
        """Add an accent note centred over one lane or spanning several.

        Args:
            over: Lane keys the note spans.
            lines: One line, or several.
            item_id: Id; defaults to ``n<row>``.
            w: Width; defaults to the text or the lane span, rounded to 8.
        """
        lines = [lines] if isinstance(lines, str) else list(lines)
        self.n += 1
        xs = [self.x[k] for k in over]
        widest = max(text_width(s, 11.5) for s in lines) + 24
        width = w or max(widest, max(xs) - min(xs) + 40)
        width = 8 * round(width / 8)
        cx = (min(xs) + max(xs)) / 2
        h = 12 + 16 * len(lines)
        y = self.y - 13
        self.y += h + 16
        self.d.note(item_id or f"n{self.n}", round(cx - width / 2), y, width, lines)

    def sep(self, words: str, item_id: str | None = None) -> None:
        """Add a dotted divider across all lanes.

        Args:
            words: Divider label.
            item_id: Id; defaults to a slug of the label.
        """
        y = self.y - 8
        self.y += 24
        x1 = min(self.x.values()) - self.lane_w // 2
        x2 = max(self.x.values()) + self.lane_w // 2
        self.d.sep(item_id or slug(words), x1, x2, y, words)

    def diagram(self) -> Diagram:
        """Finish the groups, lane heads and lifelines.

        Returns:
            The diagram.
        """
        d = self.d
        bottom = self.y - 16
        for group_id, label, first, last in self.groups:
            x1 = self.x[first] - self.lane_w // 2 - 8
            x2 = self.x[last] + self.lane_w // 2 + 8
            d.group(group_id, x1, self.gtop, x2 - x1, bottom - self.gtop + 8, label)
        for k, name, sub in self.lanes:
            d.lifeline(self.x[k], self.head_y + 48, bottom)
            d.box(
                "lane-" + k,
                self.x[k] - self.lane_w // 2,
                self.head_y,
                self.lane_w,
                48 if sub else 40,
                name=name,
                lines=[sub] if sub else [],
            )
        # Lane heads first, so they draw under everything else of their kind.
        d.items.sort(key=lambda it: 0 if it.get("id", "").startswith("lane-") else 1)
        return d


def preview_page(diagrams: Iterable[Diagram], title: str = "diagram preview") -> str:
    """Build an HTML page that shows each diagram in light and in dark.

    Args:
        diagrams: Diagrams to show.
        title: Page title.

    Returns:
        The page.
    """
    cells = []
    for n, diagram in enumerate(diagrams):
        cells.append(
            f"<div class='cell light'>{diagram.html(sid=f'p{n}l')}</div>"
            f"<div class='cell darkbg'>{diagram.html('dark', sid=f'p{n}d')}</div>"
        )
    return (
        f"<!doctype html><meta charset=utf-8><title>{html.escape(title)}</title><style>{css('.sd')}"
        "body{margin:0;padding:16px;background:#888;display:grid;grid-template-columns:1fr 1fr;gap:16px}"
        ".cell{padding:8px;border-radius:6px}.light{background:#fff}.darkbg{background:#1a2029}"
        # Keep the light cell light when the browser prefers dark: as specific as the dark rule, and later.
        f".cell.light .sd{{{_variables(LIGHT)}}}"
        ".sd{width:100%;height:auto;display:block}</style>" + "".join(cells)
    )


def find_chrome() -> str:
    """Find a Chrome or Chromium executable on ``PATH``.

    Returns:
        The executable path.

    Raises:
        FileNotFoundError: If none is found.
    """
    for name in ("google-chrome", "chromium", "chromium-browser", "google-chrome-stable"):
        for directory in os.environ.get("PATH", "").split(os.pathsep):
            candidate = os.path.join(directory, name)
            if os.access(candidate, os.X_OK):
                return candidate
    raise FileNotFoundError("no Chrome or Chromium on PATH")


def render_png(diagrams: Diagram | Iterable[Diagram], png: str | Path, width: int = 1600) -> Path:
    """Screenshot light and dark versions side by side with headless Chrome, to look at.

    Args:
        diagrams: One diagram, or several stacked.
        png: Output path.
        width: Screenshot width in pixels.

    Returns:
        The output path.
    """
    diagrams = [diagrams] if isinstance(diagrams, Diagram) else list(diagrams)
    # Each SVG is scaled to the width of its cell: half the window, less padding.
    tall = sum(d.height() * (width / 2 - 40) / d.width for d in diagrams) + 48 * len(diagrams)
    png = Path(png).resolve()
    with tempfile.NamedTemporaryFile("w", suffix=".html", delete=False, encoding="utf-8") as f:
        f.write(preview_page(diagrams))
        page = Path(f.name)
    try:
        subprocess.run(
            [
                find_chrome(),
                "--headless=new",
                "--disable-gpu",
                "--no-sandbox",
                "--hide-scrollbars",
                f"--window-size={width},{int(tall) + 40}",
                f"--screenshot={png}",
                page.as_uri(),
            ],
            check=True,
            capture_output=True,
            timeout=120,
        )
    finally:
        page.unlink()
    return png
