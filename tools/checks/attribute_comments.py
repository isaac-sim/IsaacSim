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

"""Find Sphinx ``#:`` attribute comments that do not document an attribute.

Sphinx autodoc attaches a ``#:`` comment block to the assignment on the line just after it. A block
that is followed by anything else (a blank line, a method, the end of the class) documents nothing.
This usually means that the comments sit below their attributes, so each one documents the next
attribute instead. The assignments that Sphinx documents follow ``sphinx.pycode.parser``: module and
class variables, and ``self.<name>`` assignments in ``__init__``.
"""

from __future__ import annotations

import ast
import io
import tokenize
from pathlib import Path

#: Message code reported for a ``#:`` block that is not directly above a documented assignment.
CODE = "ATTR001"


class _DocumentedAssignments(ast.NodeVisitor):
    """Collect the lines of assignments that Sphinx can document with a ``#:`` comment."""

    def __init__(self, lines: list[str]) -> None:
        self.lines: set[int] = set()
        self._source_lines = lines
        self._class_depth = 0
        self._in_function = False
        self._self_name: str | None = None

    def _names(self, target: ast.expr) -> list[str]:
        # Mirrors sphinx.pycode.parser.get_lvar_names: a ValueError means the target defines nothing.
        if isinstance(target, ast.Name):
            if self._self_name is None or target.id == self._self_name:
                return [target.id]
            raise ValueError(target)
        if isinstance(target, (ast.Tuple, ast.List)):
            names = []
            for element in target.elts:
                try:
                    names.extend(self._names(element))
                except ValueError:
                    pass
            return names
        if isinstance(target, ast.Attribute) and isinstance(target.value, ast.Name):
            if self._self_name is not None and target.value.id == self._self_name:
                return [target.attr]
        if isinstance(target, ast.Starred):
            return self._names(target.value)
        raise ValueError(target)

    def _assignment(self, node: ast.Assign | ast.AnnAssign) -> None:
        targets = node.targets if isinstance(node, ast.Assign) else [node.target]
        try:
            names = [name for target in targets for name in self._names(target)]
        except ValueError:
            return
        starts_line = not self._source_lines[node.lineno - 1][: node.col_offset].strip()
        if names and starts_line:
            self.lines.add(node.lineno)

    visit_Assign = _assignment
    visit_AnnAssign = _assignment

    def visit_Try(self, node: ast.Try) -> None:  # noqa: N802
        # Sphinx skips except and finally clauses of ``try`` (but not of ``try``/``except*``).
        for child in [*node.body, *node.orelse]:
            self.visit(child)

    def visit_ClassDef(self, node: ast.ClassDef) -> None:  # noqa: N802
        if self._in_function:
            return
        self._class_depth += 1
        for child in node.body:
            self.visit(child)
        self._class_depth -= 1

    def visit_FunctionDef(self, node: ast.FunctionDef | ast.AsyncFunctionDef) -> None:  # noqa: N802
        # Sphinx records assignments only in ``__init__`` of a class, and skips nested functions.
        if self._in_function or not (self._class_depth and node.name == "__init__"):
            return
        arguments = node.args.args or node.args.posonlyargs
        self._in_function = True
        self._self_name = arguments[0].arg if arguments else None
        for child in node.body:
            self.visit(child)
        self._in_function = False
        self._self_name = None

    visit_AsyncFunctionDef = visit_FunctionDef


def find_misplaced(source: str) -> list[int]:
    """Find ``#:`` comment blocks that are not directly above an assignment that Sphinx documents.

    Args:
        source: Python source text.

    Returns:
        One-based line numbers of the last comment line of each misplaced block.

    Raises:
        SyntaxError: If the source cannot be parsed.
        tokenize.TokenError: If the source cannot be tokenized.
    """
    # Split on newlines only, as ast counts lines; str.splitlines also splits on form feeds.
    collector = _DocumentedAssignments(source.split("\n"))
    collector.visit(ast.parse(source))
    standalone: set[int] = set()
    inline: set[int] = set()
    line_starts: dict[int, int] = {}
    for token in tokenize.generate_tokens(io.StringIO(source).readline):
        if token.type in (tokenize.NL, tokenize.NEWLINE, tokenize.INDENT, tokenize.DEDENT):
            continue
        row = token.start[0]
        line_starts.setdefault(row, token.type)
        if token.type == tokenize.COMMENT and token.string.startswith("#:"):
            (standalone if line_starts[row] == tokenize.COMMENT else inline).add(row)
    # Sphinx prefers an inline ``#:`` comment on the assignment line and then ignores the block above it.
    documented = collector.lines - inline
    return sorted(row for row in standalone if row + 1 not in standalone and row + 1 not in documented)


def check_file(path: Path) -> list[str]:
    """Check one file for misplaced ``#:`` comments.

    Args:
        path: Python file to check.

    Returns:
        One ``path:line: ATTR001: ...`` message per misplaced block. A file that does not parse
        produces no messages; other linters report syntax errors.
    """
    try:
        lines = find_misplaced(path.read_text(encoding="utf-8-sig"))
    except (SyntaxError, UnicodeDecodeError, tokenize.TokenError):
        return []
    return [
        f"{path}:{line}: {CODE}: '#:' comment is not directly above an attribute; Sphinx attaches it to the "
        "assignment on the next line, so put each '#:' comment above the attribute it documents"
        for line in lines
    ]
