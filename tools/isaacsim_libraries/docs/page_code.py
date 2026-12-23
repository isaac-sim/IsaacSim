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
"""List or extract the code a documentation page shows, so the page can be tested as a reader copies it.

``inventory`` prints one TSV row per code block (``code-block``, ``code``, ``literalinclude`` or a Markdown
fence) to seed a claims checklist. ``program`` joins one language's blocks, in page order, into a single
program: a reader who copies the whole page gets this program, so it exposes redeclarations and missing
includes that per-block checks miss. ``blocks`` writes each block alone, for the per-block check.

RST ``include`` and MyST ``{include}`` directives are followed, so included code is listed with the file and
line it comes from; ``start-after`` and ``end-before`` limit it to their region, as Docutils does. Constructs
that cannot be extracted faithfully are reported, never silently changed: unsupported ``literalinclude`` or
``include`` options, MyST ``{literalinclude}``, MyST code-block options other than Sphinx's display options
(dropped, as for RST), C/C++ conditional or multi-line preprocessor directives and raw string literals outside
``file_scope`` blocks, and pages that mix complete C/C++ programs with fragments.
``program`` prints C/C++ directives that appear after code to stderr, because it hoists them; ``--through N``
builds the page only up to block N so page order can be checked. Exit status: 0 success, 1 a reported error,
2 a non-empty ``blocks`` output directory, 3 no block in the requested language.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import stat
import sys
import tomllib
from collections.abc import Collection, Iterator
from contextlib import contextmanager
from contextvars import ContextVar
from pathlib import Path
from typing import NamedTuple

ALIASES = {
    "c++": "cpp",
    "cxx": "cpp",
    "cc": "cpp",
    "hpp": "cpp",
    "py": "python",
    "python3": "python",
    "sh": "bash",
    "shell": "bash",
}
SUFFIX = {"cpp": ".cpp", "c": ".c", "python": ".py", "bash": ".sh"}
_DIRECTIVE = re.compile(r"^(\s*)\.\.\s+(code-block|code|sourcecode|literalinclude|include)::(.*)$")
_OPTION = re.compile(r"^\s*:([\w-]+):\s*(.*)$")
_FENCE = re.compile(r"^( *)(`{3,}|~{3,})\s*(.*?)\s*$")
_MYST = re.compile(r"^\{([\w-]+)\}\s*(.*)$")
_FILE_SCOPE = re.compile(r"^\s*(#\s*(include|define|pragma)\b|using\s+namespace\b|namespace\s+\w+\s*=)")
_UNSAFE_PREPROCESSOR = re.compile(r"^\s*#\s*(if|ifdef|ifndef|elif|else|endif)\b|^\s*#\s*define\b.*\\\s*$")
_RAW_STRING = re.compile(r'R"([^(\s"]*)\(')
_MAIN = re.compile(r"^\s*(int|auto)\s+main\s*\(", re.MULTILINE)
_UNSUPPORTED_OPTIONS = ("lines", "pyobject", "prepend", "append", "diff", "tab-width", "encoding")
# start-after and end-before select a region of the included text. The docs build uses start-after on the pages it
# generates: each example page includes its README below the title, and each native API page includes its guide.
_INCLUDE_OPTIONS = ("parser", "heading-offset", "start-after", "end-before")
# Sphinx code-block options; each changes only how the block is shown, so the code is the text after them.
_CODE_BLOCK_OPTIONS = ("caption", "class", "dedent", "emphasize-lines", "force", "lineno-start", "linenos", "name")
_MAX_INCLUDE_DEPTH = 4
_COMMENT = dict.fromkeys(("python", "bash", "zsh", "fish", "powershell", "cmake", "toml", "yaml", "usda"), "#")
_COMMENT.update(dict.fromkeys(("c", "cpp", "javascript", "js", "typescript", "ts"), "//"))


class Block(NamedTuple):
    """One code example on a page."""

    page: Path
    line: int
    kind: str
    language: str
    text: str
    error: str = ""
    text_line: int = 0
    """1-based line in ``page`` of the first line of ``text`` for inline blocks; 0 for included files."""


def normalize(language: str) -> str:
    """Return the canonical name of a Sphinx or Markdown language tag."""
    language = language.strip().lower()
    return ALIASES.get(language, language)


def _region(text: str, options: dict[str, str]) -> str:
    """Apply literalinclude's start/end options the way Sphinx does (first match of each).

    Args:
        text: Included file text.
        options: Directive options.

    Returns:
        The selected region.

    Raises:
        ValueError: A start or end marker is not in the file, or an option is not supported.
    """
    unsupported = [name for name in _UNSUPPORTED_OPTIONS if name in options]
    if "dedent" in options and not options["dedent"]:
        unsupported.append("dedent without a value")
    for first, second in (("start-after", "start-at"), ("end-before", "end-at")):
        if first in options and second in options:
            unsupported.append(f"{first} with {second}")
    if unsupported:
        raise ValueError(f"unsupported literalinclude option: {', '.join(unsupported)}")
    lines = text.splitlines()
    for key, keep in (("start-after", False), ("start-at", True)):
        if key in options:
            hits = [i for i, line in enumerate(lines) if options[key] in line]
            if not hits:
                raise ValueError(f"{key} text not found: {options[key]!r}")
            lines = lines[hits[0] + (0 if keep else 1) :]
    for key, keep in (("end-before", False), ("end-at", True)):
        if key in options:
            # Sphinx ignores an end-before match on the first remaining line.
            hits = [i for i, line in enumerate(lines) if options[key] in line and (keep or i > 0)]
            if not hits:
                raise ValueError(f"{key} text not found: {options[key]!r}")
            lines = lines[: hits[0] + (1 if keep else 0)]
    if "dedent" in options:
        width = int(options["dedent"])
        lines = [line[width:] for line in lines]
    return "\n".join(lines)


def _read_text(path: Path, *, newline: str | None = None) -> str:
    """Read a regular UTF-8 input without waiting for a pipe writer.

    Args:
        path: Documentation or metadata input.
        newline: Newline handling for the text stream.

    Returns:
        Decoded file contents.

    Raises:
        OSError: The input is missing, unreadable or not a regular file.
        ValueError: The input is not valid UTF-8.
    """
    if not stat.S_ISREG(path.stat().st_mode):
        raise OSError(f"Expected a regular file: {path}")
    try:
        with path.open(encoding="utf-8", newline=newline) as stream:
            return stream.read()
    except UnicodeDecodeError as error:
        raise ValueError(f"{path} is not valid UTF-8: {error}") from error


def _find_include(page: Path, argument: str) -> Path:
    """Resolve an include relative to the page, else repository-relative.

    A leading ``/`` is relative to the documentation source root, so it is tried from the nearest ancestor that
    holds the path. Pages copied into a generated docs tree reach the repository with ``../`` chains that do not
    resolve from the source page, so the path left after those ``../`` parts is tried from the nearest ancestor
    that holds ``.git``.
    """
    if argument.startswith("/"):
        # Sphinx resolves a leading "/" from the documentation source root: use the nearest ancestor holding it.
        for ancestor in page.resolve().parents:
            if (ancestor / argument[1:]).exists():
                return ancestor / argument[1:]
    direct = (page.parent / argument).resolve()
    if direct.exists():
        return direct
    relative = re.sub(r"^(\.\./)+", "", argument.lstrip("/"))
    for ancestor in page.resolve().parents:
        if (ancestor / ".git").exists() and (ancestor / relative).exists():
            return ancestor / relative
    return direct


_NAMED_BLOCKS: ContextVar[dict[str, Block] | None] = ContextVar("named_blocks", default=None)
_INCLUDE_SCOPE: ContextVar[tuple[Path, set[str]] | None] = ContextVar("include_scope", default=None)


def _resolve_include(page: Path, argument: str) -> Path:
    """Resolve an include and enforce the current snapshot boundary when set."""
    path = _find_include(page, argument)
    scope = _INCLUDE_SCOPE.get()
    if scope is None:
        return path
    root, reached = scope
    unreadable = root / ".git" / "include-outside-the-repository"
    try:
        real = path.resolve()
        relative = real.relative_to(root)
        if os.path.lexists(path) and not stat.S_ISREG(real.stat().st_mode):
            return unreadable
    except (OSError, RuntimeError, ValueError):
        return unreadable
    # Track missing inputs too, so adding or deleting one cannot bypass the test.
    reached.add(relative.as_posix())
    return path


@contextmanager
def confined_includes(tree: Path) -> Iterator[set[str]]:
    """Confine ``page_code`` includes to regular files inside ``tree``, and record the files they reach.

    An include that resolves outside the snapshot, or to anything but a regular file, is not read: the extractor
    reports it as an include that does not resolve, and the page then counts as holding examples.

    Args:
        tree: Snapshot root.

    Yields:
        Repository-relative POSIX paths of the files that includes reached, and of included files inside the
        snapshot that do not exist, filled while the context is open.
    """
    reached: set[str] = set()
    token = _INCLUDE_SCOPE.set((tree.resolve(), reached))
    try:
        yield reached
    finally:
        _INCLUDE_SCOPE.reset(token)


def _include(
    page: Path, line: int, argument: str, options: dict[str, str], depth: int, document: Path, myst: bool = False
) -> list[Block]:
    """Return the blocks of the region an include directive inserts, or one error block.

    Sphinx resolves nested paths from the containing ``document``, while ``page`` tracks the directive location.
    ``myst`` says the directive is a MyST ``{include}``, whose option values are YAML.
    """

    def failure(message: str) -> list[Block]:
        return [Block(page, line, "include", "", "", message)]

    unsupported = [name for name in options if name not in _INCLUDE_OPTIONS]
    if unsupported:
        return failure(f"unsupported include option: {', '.join(unsupported)}")
    if depth >= _MAX_INCLUDE_DEPTH:
        return failure(f"includes nested deeper than {_MAX_INCLUDE_DEPTH}")
    try:
        source = _resolve_include(document, argument)
        text = _read_text(source)
    except (FileNotFoundError, NotADirectoryError):
        return failure(f"include not found: {argument}")
    except (OSError, ValueError, RuntimeError) as error:
        return failure(f"invalid include {argument!r}: {error}")
    # Preserve the docs-only selector's suffix convention for whole-file includes.
    # Bounded RST fragments inherit the directive parser unless MyST is explicitly requested.
    bounded = "start-after" in options or "end-before" in options
    markdown = "myst" in options.get("parser", "") or (myst if bounded else source.suffix.lower() == ".md")
    # Docutils cuts the text itself, not whole lines: the region starts right after the start-after text and ends
    # right before the end-before text that follows it.
    offset = 0
    for key in ("start-after", "end-before"):
        if key not in options:
            continue
        try:
            marker = _include_marker(options[key], myst)
        except ValueError as exc:
            return failure(f"{key}: {exc}")
        found = text.find(marker) if marker else -1
        if found < 0:
            return failure(f"{key} text not found: {marker!r}")
        if key == "start-after":
            end = found + len(marker)
            # Lines before the region, split as the region is split below; the sentinel stands for the region's
            # first line, which starts mid-line unless the marker ends one.
            offset = len((text[:end] + "x").splitlines()) - 1
            text = text[end:]
        else:
            text = text[:found]
    # Pad only this region so nested includes keep their own coordinates, even in the same file.
    lines = [""] * offset + text.splitlines()
    return (_parse_markdown if markdown else _parse_rst)(source, lines, depth + 1, document)


def _include_marker(value: str, myst: bool) -> str:
    """Return the text of an include's start-after or end-before option.

    RST takes the value as written. MyST reads it as a YAML scalar. A double-quoted value is decoded as JSON,
    which inverts the ``json.dumps`` that the docs build writes, and a single-quoted value turns ``''`` into
    ``'``. A plain value that is empty or holds a YAML comment is refused rather than read the way YAML would.

    Args:
        value: Option value as written in the directive.
        myst: Whether the directive is a MyST ``{include}``.

    Returns:
        The text to search for.

    Raises:
        ValueError: A MyST value cannot be decoded as described.
    """
    if not myst:
        return value
    if value.startswith('"'):
        try:
            return json.loads(value)
        except json.JSONDecodeError:
            raise ValueError(f"cannot decode the double-quoted value {value}") from None
    if value.startswith("'"):
        inner = value[1:-1]
        if len(value) < 2 or not value.endswith("'") or "'" in inner.replace("''", ""):
            raise ValueError(f"cannot decode the single-quoted value {value}")
        return inner.replace("''", "'")
    if not value or value.startswith("#") or " #" in value:
        raise ValueError(f"a plain value that is empty or holds a YAML comment is not supported: {value!r}")
    return value


def _parse_rst(page: Path, lines: list[str], depth: int = 0, document: Path | None = None) -> list[Block]:
    document = document or page
    blocks, i = [], 0
    while i < len(lines):
        match = _DIRECTIVE.match(lines[i])
        if not match:
            i += 1
            continue
        indent, kind, argument = len(match.group(1)), match.group(2), match.group(3).strip()
        start, options, body, i = i + 1, {}, [], i + 1
        while (
            i < len(lines) and (option := _OPTION.match(lines[i])) and len(lines[i]) - len(lines[i].lstrip()) > indent
        ):
            name, value = option.groups()
            if _NAMED_BLOCKS.get() is not None and name == "name" and name in options:
                raise ValueError(f"{page}:{start}: repeated :name: option")
            options[name] = value.strip()
            i += 1
        body_indent, body_start = None, i
        while i < len(lines):
            line = lines[i]
            if line.strip():
                width = len(line) - len(line.lstrip())
                if width <= indent:
                    break
                body_indent = width if body_indent is None else min(body_indent, width)
            body.append(line)
            i += 1
        if kind == "include":
            if any(line.strip() for line in body):
                blocks.append(Block(page, start, kind, "", "", "multiline include options are not supported"))
            else:
                blocks += _include(page, start, argument, options, depth, document)
        elif kind == "literalinclude":
            source = Path(argument)
            try:
                source = _resolve_include(document, argument)
                text, error = _region(_read_text(source), options), ""
            except (OSError, ValueError, RuntimeError) as exc:
                text, error = "", str(exc)
            language = normalize(options.get("language", source.suffix.lstrip(".")))
            blocks.append(Block(page, start, kind, language, text, error))
        else:
            sliced = [line[body_indent or 0 :] for line in body]
            leading = next((index for index, line in enumerate(sliced) if line), len(sliced))
            text = "\n".join(sliced).strip("\n")
            blocks.append(Block(page, start, kind, normalize(argument), text, text_line=body_start + leading + 1))
            named = _NAMED_BLOCKS.get()
            if named is not None and (label := options.get("name")):
                if "dedent" in options or any(line[:body_indent].strip(" ") for line in body if line.strip()):
                    raise ValueError(f"{page}:{start}: use spaces and no :dedent: for named code {label!r}")
                if label in named:
                    first = named[label]
                    raise ValueError(
                        f"{page}:{start}: duplicate code block name {label!r}, first at {first.page}:{first.line}"
                    )
                named[label] = blocks[-1]
    return blocks


def _closes(line: str, fence: str) -> bool:
    """Return whether ``line`` is a CommonMark closing fence for ``fence``."""
    match = _FENCE.match(line)
    if match is None:
        return False
    return not match.group(3) and match.group(2)[0] == fence[0] and len(match.group(2)) >= len(fence)


def _parse_markdown(page: Path, lines: list[str], depth: int = 0, document: Path | None = None) -> list[Block]:
    document = document or page
    blocks, containers, i = [], [], 0
    while i < len(lines):
        match = _FENCE.match(lines[i])
        if not match:
            i += 1
            continue
        indent, fence, info, start = len(match.group(1)), match.group(2), match.group(3), i + 1
        i += 1
        if containers and not info and _closes(lines[i - 1], containers[-1]):
            containers.pop()
            continue
        directive = _MYST.match(info)
        language = info.split()[0] if info else ""
        name = directive.group(1) if directive else ""
        if directive:
            language = directive.group(2)
            if name == "literalinclude":
                blocks.append(Block(page, start, "fence", "", "", "MyST literalinclude is not supported"))
            if name not in ("code-block", "code", "sourcecode", "include"):
                containers.append(fence)
                continue
        body = []
        while i < len(lines) and not _closes(lines[i], fence):
            prefix = lines[i][:indent]
            body.append(lines[i][indent:] if not prefix.strip() else lines[i].lstrip())
            i += 1
        i += 1
        if name == "include" and body and body[0].strip() == "---":
            blocks.append(Block(page, start, "include", "", "", "MyST include options in YAML form are not supported"))
        elif name == "include":
            if any(line.strip() and not _OPTION.match(line) for line in body):
                blocks.append(Block(page, start, name, "", "", "multiline include options are not supported"))
                continue
            options = {option[1]: option[2].strip() for line in body if (option := _OPTION.match(line))}
            blocks += _include(page, start, language, options, depth, document, myst=True)
        elif directive and body and body[0].strip() == "---":
            error = "MyST code-block options in YAML form are not supported; use :name: value lines"
            blocks.append(Block(page, start, "fence", normalize(language), "", error))
        else:
            shown = 0
            while directive and shown < len(body) and (option := _OPTION.match(body[shown])):
                if option.group(1) not in _CODE_BLOCK_OPTIONS:
                    break
                shown += 1
            if directive and shown < len(body) and _OPTION.match(body[shown]):
                error = f"unsupported MyST code-block option: {body[shown].strip()}"
                blocks.append(Block(page, start, "fence", normalize(language), "", error))
                continue
            text = "\n".join(body[shown:])
            blocks.append(Block(page, start, "fence", normalize(language), text, text_line=start + 1 + shown))
    return blocks


def _multiline_raw_string(line: str) -> bool:
    """Return whether a C++ raw string literal opens on ``line`` and does not close on it."""
    return any(f'){match.group(1)}"' not in line[match.end() :] for match in _RAW_STRING.finditer(line))


def defines_main(text: str) -> bool:
    """Return whether C or C++ ``text`` defines ``main``, the way :func:`build_program` detects a complete program."""
    return bool(_MAIN.search(text))


def parse_page(page: Path) -> list[Block]:
    """Return every code example on an ``.rst`` or ``.md`` page, in page order.

    Args:
        page: Page path. ``literalinclude`` paths resolve relative to it.

    Returns:
        Blocks with 1-based directive line numbers. An include that cannot be read has ``error`` set.

    Raises:
        OSError: The page is missing, unreadable or not a regular file.
        ValueError: Invalid UTF-8, ambiguous names or unsupported line separators in named code.
    """
    text = _read_text(page, newline="").replace("\r\n", "\n")
    # splitlines also treats vertical tabs and Unicode separators as line breaks. Those
    # characters do not separate shell commands, so reject them before extracting named blocks.
    if _NAMED_BLOCKS.get() is not None and re.search(r"[\x0b-\x0d\x1c-\x1f\x85\u2028\u2029]", text):
        raise ValueError(f"{page}: unsupported line separator in named code page")
    lines = text.splitlines()
    return _parse_markdown(page, lines) if page.suffix.lower() == ".md" else _parse_rst(page, lines)


def registered_page(root: Path, page: str) -> tuple[list[Block], set[str]]:
    """Read a registered page and collect every file needed to test it.

    The docs build generates the example index for each tutorial from the catalog.

    Args:
        root: Repository checkout or exported revision.
        page: Registered repository-relative page path.

    Returns:
        Parsed blocks and input paths, including the page itself.

    Raises:
        OSError: The page cannot be read.
        ValueError: Extraction failed or an input path contains a CMake list separator.
    """
    document = root / page
    with confined_includes(root) as inputs:
        blocks = parse_page(document)
    for block in blocks:
        if not block.error:
            continue
        index = f"_examples/{document.stem}.txt"
        if (
            document.parent == root / "docs/isaacsim_libraries/tutorials"
            and block.kind == "include"
            and block.error == f"include not found: {index}"
            and not (document.parent / index).exists()
        ):
            continue
        raise ValueError(f"{block.page}:{block.line}: {block.error}")
    inputs.add(page)
    for path in inputs:
        if ";" in path:
            raise ValueError(f"{path}: CMake dependency paths cannot contain a semicolon")
    return blocks, inputs


def named_code_blocks(root: Path, page: str) -> dict[str, Block]:
    """Index explicitly named inline RST code blocks on a registered page.

    Args:
        root: Repository checkout or exported revision.
        page: Repository-relative page path.

    Returns:
        Blocks keyed by their exact name, including blocks in RST includes.

    Raises:
        OSError: The page cannot be read.
        ValueError: Extraction failed or a name is ambiguous.
    """
    named: dict[str, Block] = {}
    token = _NAMED_BLOCKS.set(named)
    try:
        registered_page(root, page)
        return named
    finally:
        _NAMED_BLOCKS.reset(token)


REGISTRY = Path("source/libraries/testing/snippets/inline_snippets.toml")


def read_registry(root: Path) -> tuple[dict[str, dict], list[str]]:
    """Read the selected Python programs and tutorial pages without executing any of the registered code.

    Args:
        root: Repository checkout or exported revision.

    Returns:
        Programs by name and the additional tutorial pages to protect.

    Raises:
        ValueError: The registry is malformed or a path is outside the documentation directories.
        OSError: The registry cannot be read.
    """
    try:
        config = tomllib.loads(_read_text(root / REGISTRY))
    except tomllib.TOMLDecodeError as error:
        raise ValueError(f"{REGISTRY}: {error}") from error
    programs, tutorials = config.get("program"), config.get("tutorials", [])
    if (
        set(config) - {"program", "tutorials"}
        or not isinstance(programs, dict)
        or not programs
        or not isinstance(tutorials, list)
    ):
        raise ValueError(f"{REGISTRY}: expected program tables and an optional tutorials list")
    for name, entry in programs.items():
        if not re.fullmatch(r"[a-z][a-z0-9_]*", name) or not isinstance(entry, dict):
            raise ValueError(f"{REGISTRY}: invalid program {name!r}")
        strings = {"page", "scene", "check", "cleanup"}
        if set(entry) - strings - {"blocks", "requires", "locks"} or "page" not in entry or not entry.get("blocks"):
            raise ValueError(f"{REGISTRY}: invalid fields or missing page or blocks in {name}")
        for key in strings & entry.keys():
            if not isinstance(entry[key], str) or not entry[key].strip():
                raise ValueError(f"{REGISTRY}: invalid {key} in {name}")
        for key in ("blocks", "requires", "locks"):
            values = entry.get(key, [])
            if not isinstance(values, list) or not all(
                isinstance(v, str) and v.strip() and (key == "blocks" or re.fullmatch(r"[a-z0-9_]+", v)) for v in values
            ):
                raise ValueError(f"{REGISTRY}: invalid {key} in {name}")
    for page in [*tutorials, *(entry["page"] for entry in programs.values())]:
        if (
            not isinstance(page, str)
            or not page.startswith(("docs/isaacsim_libraries/", "source/libraries/"))
            or not page.endswith((".rst", ".md"))
            or "\\" in page
            or ";" in page
            or ".." in Path(page).parts
            or Path(page).as_posix() != page
            or (root / page).resolve() != root.resolve() / page
        ):
            raise ValueError(f"{REGISTRY}: invalid documentation path {page!r}")
    return programs, tutorials


Origin = tuple[str, int] | None
"""Source file and 1-based line of one program line, or None for a generated line."""


def _origins(block: Block, root: Path | None) -> list[Origin]:
    """Return the page origin of each line of ``block``, or None for every line of an included file."""
    count = len(block.text.splitlines())
    if not block.text_line:
        return [None] * count
    page = block.page
    if root is not None and page.is_absolute():
        try:
            page = page.resolve().relative_to(root.resolve())
        except ValueError:
            pass
    return [(page.as_posix(), block.text_line + offset) for offset in range(count)]


def _render(lines: list[tuple[str, Origin]], line_directives: bool, indent: str = "") -> list[str]:
    """Return ``lines`` as text, with a ``#line`` directive wherever the source position does not follow on."""
    rendered, previous = [], None
    for text, origin in lines:
        if line_directives and origin is not None and origin != (previous and (previous[0], previous[1] + 1)):
            name = origin[0].replace("\\", "/").replace('"', '\\"')
            rendered.append(f'#line {origin[1]} "{name}"')
        rendered.append(f"{indent}{text}" if text else "")
        previous = origin
    return rendered


def build_program(
    blocks: list[Block],
    language: str,
    preamble: str = "",
    file_scope: Collection[int] = frozenset(),
    exclude: Collection[int] = frozenset(),
    through: int | None = None,
    notes: list[str] | None = None,
    line_directives: bool = False,
    root: Path | None = None,
    preamble_name: str = "preamble",
) -> str:
    """Join one language's blocks into the program a reader gets by copying the page in order.

    For C and C++, preprocessor lines, ``using namespace`` and namespace aliases go to file scope and the other
    lines go into ``main()``, so names that two blocks declare collide as they would for the reader. Blocks listed in
    ``file_scope`` (indices among the selected blocks) stay whole at file scope, for type or function
    definitions. A single block that defines ``main`` is a complete program and is returned unwrapped. Other
    languages are concatenated; source markers are added only where the language's comment syntax is known.
    Indices count the selected blocks of ``language`` in page order, before ``exclude`` and ``through`` apply.

    Args:
        blocks: Blocks from :func:`parse_page`.
        language: Canonical language to select.
        preamble: Text placed first, for declarations the page takes from outside itself.
        file_scope: Indices of selected blocks to keep at file scope.
        exclude: Indices of selected blocks to leave out, such as alternatives or intentionally invalid examples.
        through: Last selected block index to include, to build the page only up to that block.
        notes: Receives one message per C/C++ directive hoisted from after code in an earlier position.
        line_directives: For C and C++, precede page lines with ``#line`` directives, so compiler diagnostics name
            the page and its line. Lines of included files carry no directive.
        root: Directory that ``#line`` paths are relative to; absolute paths are used when not given.
        preamble_name: File name that ``#line`` gives the preamble's lines.

    Returns:
        Program source text.

    Raises:
        ValueError: The C or C++ blocks cannot be joined faithfully.
    """
    chosen = [block for block in blocks if block.language == language and not block.error]
    indexed = [(index, block) for index, block in enumerate(chosen) if index not in exclude]
    indexed = [(index, block) for index, block in indexed if through is None or index <= through]
    selected = [block for _, block in indexed]
    comment = _COMMENT.get(language)

    def marker(block: Block) -> list[tuple[str, Origin]]:
        return [(f"{comment} ---- {block.page.name}:{block.line}", None)] if comment else []

    def lines_of(block: Block) -> list[tuple[str, Origin]]:
        return list(zip(block.text.splitlines(), _origins(block, root), strict=True))

    if language not in ("c", "cpp"):
        parts = [preamble] if preamble else []
        for block in selected:
            parts.append("\n".join(text for text, _ in [*marker(block), (block.text, None)]))
        return "\n\n".join(parts) + "\n"
    head: list[tuple[str, Origin]] = [
        (text, (preamble_name, number)) for number, text in enumerate(preamble.splitlines(), 1)
    ]
    complete = [block for block in selected if _MAIN.search(block.text)]
    if complete:
        if len(selected) > 1:
            lines = ", ".join(str(block.line) for block in complete)
            raise ValueError(f"blocks at lines {lines} define main among other blocks; check each with `blocks`")
        program = [*head, *marker(selected[0]), *lines_of(selected[0])]
        return "\n".join(_render(program, line_directives)) + "\n"
    for index, block in indexed:
        if index in file_scope:
            continue  # Copied whole, so nothing in it is split or hoisted.
        unsafe = [line.strip() for line in block.text.splitlines() if _UNSAFE_PREPROCESSOR.match(line)]
        if unsafe:
            raise ValueError(
                f"block at line {block.line} has a preprocessor group the wrapper would split: {unsafe[0]}"
            )
        if any(_multiline_raw_string(line) for line in block.text.splitlines()):
            raise ValueError(
                f"block at line {block.line} has a multi-line raw string literal, whose lines the wrapper could "
                "hoist; list the block in file_scope"
            )
    top, body, code_seen = head, list[tuple[str, Origin]](), False
    for index, block in indexed:
        if index in file_scope:
            top += [*marker(block), *lines_of(block)]
            code_seen = True
            continue
        body += marker(block)
        for line, origin in lines_of(block):
            if _FILE_SCOPE.match(line):
                top.append((line, origin))
                if code_seen and notes is not None:
                    notes.append(f"line {block.line}: {line.strip()} follows code and was hoisted")
            else:
                body.append((line, origin))
                code_seen = code_seen or bool(line.strip() and not line.strip().startswith("//"))
    if not body:
        return "\n".join(_render(top, line_directives)) + "\n"
    indented = "\n".join(_render(body, line_directives, "    "))
    return "\n".join(_render(top, line_directives)) + f"\n\nint main()\n{{\n{indented}\n    return 0;\n}}\n"


def _main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    inventory = commands.add_parser("inventory", help="print a TSV row per code block")
    inventory.add_argument("pages", nargs="+", type=Path)
    program = commands.add_parser("program", help="print one program built from a page's blocks")
    program.add_argument("page", type=Path)
    program.add_argument("--language", required=True)
    split = commands.add_parser("blocks", help="write each block of one language to its own file")
    split.add_argument("page", type=Path)
    split.add_argument("--language", required=True)
    split.add_argument("--output-dir", type=Path, required=True, help="new or empty directory")
    for command in (program, split):
        command.add_argument("--preamble", type=Path, help="file whose text goes first")
        command.add_argument("--file-scope", type=int, action="append", default=[], help="selected block index")
    program.add_argument("--exclude", type=int, action="append", default=[], help="selected block index to omit")
    program.add_argument("--through", type=int, help="last selected block index to include")
    arguments = parser.parse_args(argv)

    if arguments.command == "inventory":
        print("page\tline\tkind\tlanguage\tfirst_line\terror")
        failed = False
        for page in arguments.pages:
            for block in parse_page(page):
                first = next((line.strip() for line in block.text.splitlines() if line.strip()), "")
                print(f"{block.page}\t{block.line}\t{block.kind}\t{block.language}\t{first[:80]}\t{block.error}")
                failed = failed or bool(block.error)
        return int(failed)
    language = normalize(arguments.language)
    blocks = parse_page(arguments.page)
    errors = [block for block in blocks if block.error and block.language in (language, "")]
    for block in errors:
        print(f"{block.page}:{block.line}: {block.error}", file=sys.stderr)
    selected = [block for block in blocks if block.language == language and not block.error]
    if not selected:
        print(f"{arguments.page}: no {language} blocks", file=sys.stderr)
        return 1 if errors else 3
    preamble = _read_text(arguments.preamble) if arguments.preamble else ""
    file_scope = set(arguments.file_scope)
    try:
        if arguments.command == "program":
            notes: list[str] = []
            exclude = set(arguments.exclude)
            sys.stdout.write(build_program(blocks, language, preamble, file_scope, exclude, arguments.through, notes))
            for note in notes:
                print(f"{arguments.page}: {note}; check page order with --through", file=sys.stderr)
            return int(bool(errors))
        if arguments.output_dir.exists() and any(arguments.output_dir.iterdir()):
            print(f"{arguments.output_dir}: not empty; use a new directory per page", file=sys.stderr)
            return 2
        arguments.output_dir.mkdir(parents=True, exist_ok=True)
        for index, block in enumerate(selected):
            text = build_program([block], language, preamble, {0} if index in file_scope else set())
            path = arguments.output_dir / f"block_{index:02d}_line{block.line}{SUFFIX.get(language, '.txt')}"
            path.write_text(text, encoding="utf-8")
            print(path)
    except ValueError as exc:
        print(f"{arguments.page}: {exc}", file=sys.stderr)
        return 1
    return int(bool(errors))


if __name__ == "__main__":
    try:
        raise SystemExit(_main())
    except (OSError, ValueError, RuntimeError) as error:
        print(f"page_code: {error}", file=sys.stderr)
        raise SystemExit(1) from None
