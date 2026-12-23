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

"""Check local links and assets in a rendered Sphinx HTML site without making network requests."""

from __future__ import annotations

import argparse
import posixpath
import re
import sys
from html.parser import HTMLParser
from pathlib import Path
from urllib.parse import unquote, urlsplit

from tools.isaacsim_libraries.docs.isaacsim_libraries_versions import OUTPUT_ROOT


class _Page(HTMLParser):
    """Collect fragment targets and the first occurrence of each link on a page."""

    def __init__(self) -> None:
        super().__init__()
        self.anchors: set[str] = set()
        self.duplicates: dict[str, int] = {}
        self.links: dict[str, int] = {}

    def handle_starttag(self, tag: str, attrs: list[tuple[str, str | None]]) -> None:
        """Record IDs, named anchors and references in the opening tag.

        Args:
            tag: Lowercase element name.
            attrs: Attribute names and decoded values.
        """
        targets = set()
        for key, value in attrs:
            if not value:
                continue
            if key == "id" or (tag == "a" and key == "name"):
                targets.add(value)
            elif key == "srcset" and tag in ("img", "source"):
                # A URL can contain commas (notably a data URI). A trailing comma or a
                # comma after the width/density descriptor separates candidates.
                remaining = value.lstrip(" ,\t\n\r\f")
                while remaining:
                    url, *rest = re.split(r"[ \t\n\r\f]+", remaining, maxsplit=1)
                    self.links.setdefault(url.rstrip(","), self.getpos()[0])
                    remaining = rest[0] if rest else ""
                    if not url.endswith(","):
                        remaining = remaining.partition(",")[2]
                    remaining = remaining.lstrip(" ,\t\n\r\f")
            elif key in ("href", "src", "poster") or (tag == "object" and key == "data"):
                self.links.setdefault(value, self.getpos()[0])
        for target in targets:
            if target in self.anchors:
                self.duplicates.setdefault(target, self.getpos()[0])
            self.anchors.add(target)


class _Commands(HTMLParser):
    """Read the text readers copy from the named tutorial code blocks."""

    def __init__(self) -> None:
        super().__init__()
        self.commands: dict[str, str] = {}
        self._hidden: list[str] = []
        self._name = ""
        self._depth = 0
        self._in_pre = False

    def handle_starttag(self, tag: str, attrs: list[tuple[str, str | None]]) -> None:
        """Identify visible tutorial blocks.

        Args:
            tag: Opening tag name.
            attrs: HTML attributes.

        Raises:
            ValueError: A named command contains multiple preformatted blocks.
        """
        attributes = dict(attrs)
        # Ignore explicitly hidden subtrees, including nested elements of the same type.
        if self._hidden:
            if tag == self._hidden[-1]:
                self._hidden.append(tag)
            return
        hidden = re.search(
            r"(?:^|;)\s*(?:display\s*:\s*none|visibility\s*:\s*hidden)\b", attributes.get("style") or "", re.I
        )
        if tag == "br":
            if "hidden" not in attributes and not hidden:
                self.handle_data("\n")
            return
        if tag in ("script", "style", "template") or "hidden" in attributes or hidden:
            if tag not in "area base col embed hr img input link meta source track wbr".split():
                self._hidden.append(tag)
            return
        if tag == "div":
            if self._depth:
                self._depth += 1
            elif (name := attributes.get("id")) and name.startswith("tutorial-"):
                self._name = name
                self._depth = 1
        elif tag == "pre" and self._depth:
            if self._name in self.commands:
                raise ValueError(f"Multiple code blocks for {self._name!r}")
            self.commands[self._name] = ""
            self._in_pre = True

    def handle_data(self, data: str) -> None:
        if self._in_pre and not self._hidden:
            self.commands[self._name] += data

    def handle_endtag(self, tag: str) -> None:
        if self._hidden:
            if tag == self._hidden[-1]:
                self._hidden.pop()
            return
        if tag == "div" and self._depth:
            self._depth -= 1
        elif tag == "pre":
            self._in_pre = False


def _check_tutorials(root: Path, checkout: Path) -> int:
    """Check what Sphinx displayed against the commands the tutorial runner selects.

    Args:
        root: Rendered HTML site.
        checkout: Source checkout that produced the site.

    Returns:
        One if any registered command is missing or changed, otherwise zero.

    Raises:
        ValueError: The input is malformed or a rendered tutorial is redirected.
        OSError: A source or rendered input cannot be read.
    """
    from tools.isaacsim_libraries.docs.page_code import _read_text, named_code_blocks, read_registry

    errors = 0
    for page in read_registry(checkout)[1]:
        rendered = root / Path(page).relative_to("docs/isaacsim_libraries").with_suffix(".html")
        if rendered.resolve() != root.resolve() / rendered.relative_to(root):
            raise ValueError(f"Redirected tutorial: {rendered}")
        parser = _Commands()
        parser.feed(_read_text(rendered))
        parser.close()
        for name, block in named_code_blocks(checkout, page).items():
            if name.startswith("tutorial-") and parser.commands.get(name, "").rstrip("\n") != block.text:
                print(f"{page}:{block.line}: missing or changed rendered command {name!r}", file=sys.stderr)
                errors += 1
    return int(errors > 0)


def _destination(page: str, link: str, files: set[str]) -> tuple[str, str] | None:
    """Resolve a local URL against the page and the inventory of site files."""
    url = urlsplit(link.strip())
    if url.scheme or url.netloc:
        return None
    path = unquote(url.path)
    if not path:
        target = page
    else:
        target = posixpath.normpath(posixpath.join(posixpath.dirname(page), path)).lstrip("/")
        if target == ".":
            target = ""
        if path.endswith("/") or (target not in files and posixpath.join(target, "index.html") in files):
            target = posixpath.join(target, "index.html")
    # A missing page is one error regardless of how many sections link to it.
    if target not in files:
        return target, ""
    # Browsers interpret text directives separately from the element ID.
    return target, unquote(url.fragment.partition(":~:")[0])


def _validate(root: Path) -> int:
    """Check each destination once and report the first referring page and line."""
    files = {path.relative_to(root).as_posix() for path in root.rglob("*") if not path.is_symlink() and path.is_file()}
    if "index.html" not in files:
        print(f"Missing site entry point: {root / 'index.html'}", file=sys.stderr)
        return 1

    anchors: dict[str, set[str]] = {}
    references: dict[tuple[str, str], tuple[str, int, str]] = {}
    errors = 0
    for page in sorted(files):
        # Sphinx copies theme templates such as _static/webpack-macros.html verbatim.
        if not page.endswith(".html") or page.startswith(("_static/", "_sources/")):
            continue
        parser = _Page()
        parser.feed((root / page).read_text(encoding="utf-8"))
        parser.close()
        anchors[page] = parser.anchors
        for target, line in parser.duplicates.items():
            print(f"{page}:{line}: duplicate anchor {target!r}", file=sys.stderr)
            errors += 1
        for link, line in parser.links.items():
            try:
                destination = _destination(page, link, files)
            except ValueError:
                print(f"{page}:{line}: invalid URL {link!r}", file=sys.stderr)
                errors += 1
                continue
            if destination is not None:
                references.setdefault(destination, (page, line, link))

    for (target, fragment), (page, line, link) in references.items():
        if target not in files:
            print(f"{page}:{line}: missing file {target!r} from {link!r}", file=sys.stderr)
        elif fragment and target in anchors and fragment.lower() != "top" and fragment not in anchors[target]:
            print(f"{page}:{line}: missing anchor {fragment!r} in {target!r} from {link!r}", file=sys.stderr)
        else:
            continue
        errors += 1
    print(f"Checked {len(anchors)} HTML pages and {len(references)} local destinations. Found {errors} errors.")
    return int(errors > 0)


def _main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", nargs="?", type=Path, default=OUTPUT_ROOT, help="Rendered site directory")
    parser.add_argument(
        "--tutorials", action="store_true", help="Compare registered tutorial commands with the checkout"
    )
    args = parser.parse_args()
    if args.tutorials and sys.version_info < (3, 11):
        parser.error("--tutorials requires Python 3.11 or later")
    status = _validate(args.root)
    if args.tutorials:
        try:
            status |= _check_tutorials(args.root, Path(__file__).resolve().parents[3])
        except (ValueError, OSError, RuntimeError) as error:
            print(f"Cannot check rendered tutorials: {error}", file=sys.stderr)
            return 1
    return status


if __name__ == "__main__":
    raise SystemExit(_main())
