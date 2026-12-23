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

"""Generate the documentation diagrams from their definitions, or check the committed SVG files against them.

Each ``*.py`` file in ``docs/isaacsim_libraries/diagrams/`` defines one diagram. It sets ``OUTPUT``, the SVG path
relative to the repository root, and defines ``build()``, which returns a ``sysdiag.Diagram``. Run from the
repository root:

.. code-block:: bash

    python -m tools.isaacsim_libraries.docs.diagrams.generate                 # write every SVG
    python -m tools.isaacsim_libraries.docs.diagrams.generate architecture    # write one
    python -m tools.isaacsim_libraries.docs.diagrams.generate --preview DIR   # also write PNG previews
    python -m tools.isaacsim_libraries.docs.diagrams.generate --check         # compare, write nothing

Files whose names start with ``_`` are not definitions; they can hold helpers that definitions share.
"""

from __future__ import annotations

import argparse
import hashlib
import subprocess
import sys
import types
from collections.abc import Callable, Iterable
from dataclasses import dataclass
from pathlib import Path

from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram, find_chrome, render_png

#: Repository root.
REPO_ROOT = Path(__file__).resolve().parents[4]

#: Directory of the diagram definitions.
DEFINITIONS = REPO_ROOT / "docs" / "isaacsim_libraries" / "diagrams"

_LFS_POINTER = b"version https://git-lfs.github.com/spec/v1\n"


@dataclass(frozen=True)
class Definition:
    """One diagram definition file."""

    #: Definition name: the file name without ``.py``.
    name: str
    #: Definition file.
    source: Path
    #: Absolute path of the SVG file it generates.
    output: Path
    #: Builds the diagram.
    build: Callable[[], Diagram]


def load_definitions(directory: Path = DEFINITIONS, root: Path = REPO_ROOT) -> list[Definition]:
    """Load every diagram definition in a directory, in name order.

    Files whose names start with ``_`` are not definitions. They can hold shared helpers, which definitions import
    by package path, for example ``from docs.isaacsim_libraries.diagrams import _shapes``.

    Args:
        directory: Directory of definition files.
        root: Repository root that ``OUTPUT`` paths are relative to.

    Returns:
        The definitions.

    Raises:
        ValueError: If the directory does not exist, a definition lacks ``OUTPUT`` or ``build``, its output is not
            an SVG file inside the root, or two definitions write the same file.
    """
    if not directory.is_dir():
        raise ValueError(f"{directory} is not a directory of diagram definitions")
    definitions = []
    outputs: dict[Path, str] = {}
    root = root.resolve()
    for source in sorted(directory.glob("*.py")):
        if source.name.startswith("_"):
            continue
        # Compile the current source: an import could reuse stale bytecode. Do not inherit this module's
        # __future__ imports.
        code = compile(source.read_text(encoding="utf-8"), str(source), "exec", dont_inherit=True)
        module = types.ModuleType(f"isaacsim_docs_diagram_{source.stem}")
        module.__file__ = str(source)
        # Classes, such as dataclasses, look up their module while they are created. Unregister it afterwards, so
        # that definitions with the same name in other directories cannot see each other.
        sys.modules[module.__name__] = module
        try:
            exec(code, module.__dict__)  # noqa: S102
        finally:
            sys.modules.pop(module.__name__, None)
        relative = getattr(module, "OUTPUT", None)
        build = getattr(module, "build", None)
        if not isinstance(relative, str) or not callable(build):
            raise ValueError(f"{source}: a definition sets OUTPUT to a path string and defines build()")
        output = (root / relative).resolve()
        if Path(relative).is_absolute() or root not in output.parents or output.suffix != ".svg":
            raise ValueError(f"{source}: OUTPUT {relative!r} is not an SVG path inside the repository")
        if output in outputs:
            raise ValueError(f"{source}: OUTPUT {relative!r} is also written by {outputs[output]}")
        outputs[output] = source.name
        definitions.append(Definition(source.stem, source, output, build))
    return definitions


def _select(definitions: list[Definition], names: Iterable[str]) -> list[Definition]:
    names = list(names)
    if not names:
        return definitions
    by_name = {definition.name: definition for definition in definitions}
    unknown = [name for name in names if name not in by_name]
    if unknown:
        raise ValueError(f"Unknown diagram {', '.join(unknown)}; known: {', '.join(sorted(by_name))}")
    return [by_name[name] for name in names]


def _build(definition: Definition) -> Diagram:
    diagram = definition.build()
    if not isinstance(diagram, Diagram):
        raise TypeError(f"{definition.source}: build() returned {type(diagram).__name__}, not a Diagram")
    return diagram


def check(definitions: Iterable[Definition]) -> list[str]:
    """Check each diagram's layout and that its committed SVG file matches its definition.

    Args:
        definitions: Definitions to check.

    Returns:
        One message per problem; empty when every diagram is clean and up to date.
    """
    problems = []
    for definition in definitions:
        diagram = _build(definition)
        problems += [f"{definition.name}: {issue}" for issue in diagram.check()]
        if not definition.output.is_file():
            problems.append(f"{definition.name}: {definition.output} is missing; run the generator")
        elif not _matches(definition.output.read_bytes(), diagram.svg().encode("utf-8")):
            problems.append(f"{definition.name}: {definition.output} differs from its definition; run the generator")
    return problems


def _matches(committed: bytes, generated: bytes) -> bool:
    # Images under docs/**/images/ are Git LFS files; a checkout without LFS content holds the pointer, which
    # names the content's SHA-256 and size. Other SVG files are text, which Windows checkouts can give CRLF ends.
    if not committed.startswith(_LFS_POINTER):
        return committed.replace(b"\r\n", b"\n") == generated
    fields = dict(line.split(" ", 1) for line in committed.decode("utf-8").splitlines() if " " in line)
    return fields.get("oid") == f"sha256:{hashlib.sha256(generated).hexdigest()}" and fields.get("size") == str(
        len(generated)
    )


def generate(definitions: Iterable[Definition], preview: Path | None = None) -> list[str]:
    """Write each diagram's SVG file, and optionally a light and dark PNG preview.

    Files are written even when the layout check finds problems, so that the result can be looked at. Every SVG
    file is written before the first preview.

    Args:
        definitions: Definitions to generate.
        preview: Directory for ``<name>.png`` previews; needs Chrome or Chromium on ``PATH``.

    Returns:
        Layout problems, one message each.
    """
    problems = []
    built = []
    for definition in definitions:
        diagram = _build(definition)
        problems += [f"{definition.name}: {issue}" for issue in diagram.check()]
        definition.output.parent.mkdir(parents=True, exist_ok=True)
        diagram.save(definition.output)
        built.append((definition.name, diagram))
    if preview is not None:
        preview.mkdir(parents=True, exist_ok=True)
        for name, diagram in built:
            render_png(diagram, preview / f"{name}.png")
    return problems


def main(argv: list[str] | None = None) -> int:
    """Run the command line.

    Args:
        argv: Arguments; defaults to ``sys.argv[1:]``.

    Returns:
        0 when every selected diagram is clean (and, with ``--check``, up to date), otherwise 1.
    """
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("names", nargs="*", help="Diagrams to process (default: all).")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="Compare the committed SVG files; write nothing.")
    mode.add_argument("--preview", type=Path, help="Also write light and dark PNG previews to this directory.")
    args = parser.parse_args(argv)
    try:
        definitions = _select(load_definitions(DEFINITIONS, REPO_ROOT), args.names)
        if args.preview is not None:
            find_chrome()
        problems = check(definitions) if args.check else generate(definitions, args.preview)
    except (ValueError, FileNotFoundError, subprocess.CalledProcessError, subprocess.TimeoutExpired) as error:
        print(error, file=sys.stderr)
        return 1
    for problem in problems:
        print(problem, file=sys.stderr)
    if not args.check:
        print(f"Generated {len(definitions)} diagram(s).")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
