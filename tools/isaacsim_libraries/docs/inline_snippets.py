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

"""Select reviewed Python examples exactly as they appear in a guide."""

from __future__ import annotations

import json
import sys
import textwrap
from pathlib import Path

from tools.isaacsim_libraries.docs import page_code


def _select(blocks: list[page_code.Block], page: str, language: str, match: str) -> int:
    """Return the index of the unique block containing the selector.

    Args:
        blocks: Parsed page blocks.
        page: Page path for diagnostics.
        language: Canonical language.
        match: Substring identifying one block.

    Returns:
        Index in the full list.

    Raises:
        ValueError: No block or multiple blocks match.
    """
    indices = [i for i, block in enumerate(blocks) if block.language == language and match in block.text]
    if len(indices) != 1:
        raise ValueError(f"{page}: expected one {language} block matching {match!r}, found {len(indices)}")
    return indices[0]


def program(root: Path, entry: dict) -> tuple[str, str]:
    """Extract one independent example or a group of Python continuations.

    Args:
        root: Repository checkout.
        entry: One program from the snippet registry.

    Returns:
        Python source and optional text for the example's scene file.

    Raises:
        ValueError: A block is unreadable, missing, ambiguous, out of order or inline on a module page.
    """
    page = entry["page"]
    blocks, _ = page_code.registered_page(root, page)
    indices = [_select(blocks, page, "python", match) for match in entry["blocks"]]
    if indices != sorted(set(indices)):
        raise ValueError(f"{page}: select distinct blocks in page order")
    selected = [blocks[i] for i in indices]
    if page.startswith("source/libraries/") and any(block.kind != "literalinclude" for block in selected):
        raise ValueError(f"{page}: library Python examples require literalinclude")
    scene = ""
    if "scene" in entry:
        scene = blocks[_select(blocks, page, "text", entry["scene"])].text + "\n"
    source = page_code.build_program(selected, "python")
    if "check" in entry:
        source += "\n" + entry["check"] + "\n"
    if "cleanup" in entry:
        # Compiling separately preserves indentation inside multiline strings and allows future imports.
        source = (
            f"_example = compile({source!r}, {page!r}, 'exec')\n"
            "try:\n    exec(_example)\nfinally:\n" + textwrap.indent(entry["cleanup"], "    ")
        )
    return source, scene


def metadata(root: Path) -> dict:
    """Collect the inputs, resource locks and program count for CMake without running any guide code."""
    programs, _ = page_code.read_registry(root)
    pages = {entry["page"] for entry in programs.values()}
    locks = {lock for entry in programs.values() for lock in entry.get("locks", [])}
    inputs = {page_code.REGISTRY.as_posix()}
    for page in pages:
        _, paths = page_code.registered_page(root, page)
        inputs.update(paths)
    return {
        "count": len(programs),
        "locks": ";".join(sorted(locks)),
        "inputs": ";".join(sorted(inputs)),
    }


if __name__ == "__main__":
    try:
        print(json.dumps(metadata(Path.cwd())))
    except (OSError, ValueError, RuntimeError) as error:
        print(f"inline_snippets: {error}", file=sys.stderr)
        raise SystemExit(1) from None
