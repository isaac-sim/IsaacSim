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
"""Check that the modules in each example's ``isaacsim.toml`` own the Isaac Sim imports of its Python files."""

from __future__ import annotations

import argparse
import ast
import json
import platform
import sys
import tomllib
from pathlib import Path

from repo_helpers import REPO_ROOT

CATALOG_ROOTS = ("examples", "benchmarks", "applications", "cli")
_IMPORT_ERRORS = {"ImportError", "ModuleNotFoundError"}
_PLATFORM = f"{'win' if sys.platform == 'win32' else 'linux'}-{'aarch64' if platform.machine() in ('aarch64', 'arm64') else '64'}"


def unprovided(directory: Path, imports: tuple[str, ...]) -> list[str]:
    """Return the Isaac Sim imports of an example's Python files that its modules do not own.

    Imports in untaken branches count. An import is optional inside a ``try`` whose handler names ``ImportError`` or
    ``ModuleNotFoundError`` and does not end with ``raise``. Inside an ``if``, a literal ``find_spec`` argument in the
    same file also makes an import of that name or a child optional.
    Hidden and ``node_modules`` directories and nested targets are skipped.

    Args:
        directory: Example directory.
        imports: Python imports that the example's modules and their dependencies own.

    Returns:
        ``path:line imports module`` entries.
    """
    missing, nested = [], [manifest.parent for manifest in directory.rglob("*/isaacsim.toml")]
    for path in sorted(directory.rglob("*.py")):
        parts = path.relative_to(directory).parts
        if any(part == "node_modules" or part.startswith(".") for part in parts) or any(
            path.is_relative_to(child) for child in nested
        ):
            continue
        covered, names, guarded, branched, probes = tuple(f"{name}." for name in imports), [], set(), set(), ()
        for node in ast.walk(ast.parse(path.read_bytes(), str(path))):
            match node:
                case ast.If():
                    branched |= set(ast.walk(node))
                case ast.Try(handlers=handlers, body=body) if any(
                    {e.id for e in ast.walk(h.type) if isinstance(e, ast.Name)} & _IMPORT_ERRORS
                    for h in handlers
                    if h.type and not isinstance(h.body[-1], ast.Raise)
                ):
                    guarded |= {n for statement in body for n in ast.walk(statement)}
                case ast.Call(
                    func=ast.Name(id="find_spec") | ast.Attribute(attr="find_spec"),
                    args=[ast.Constant(value=str() as name), *_],
                ):
                    probes += (f"{name}.",)
                case ast.Import():
                    names += [(node, alias.name) for alias in node.names]
                case ast.ImportFrom(module=str() as module, level=0):
                    names += [(node, f"{module}.{alias.name}") for alias in node.names]
        missing += [
            f"{path}:{node.lineno} imports {name}"
            for node, name in names
            if name.startswith("isaacsim.")
            and node not in guarded
            and not f"{name}.".startswith(covered + probes if node in branched else covered)
            and not any(owned.startswith(f"{name}.") for owned in covered)
        ]
    return missing


def main(argv: list[str] | None = None) -> int:
    """Check the examples of this platform against the package manifests of a library build.

    Args:
        argv: Command-line arguments.

    Returns:
        One when an import is not owned, otherwise zero.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, default=REPO_ROOT / "_build/isaacsim-libraries-release")
    args = parser.parse_args(argv)
    packages = {
        p.parent.name: json.loads(p.read_text(encoding="utf-8"))
        for p in (args.build / "packages").glob("*/package.json")
    }
    manifests = {
        path.parent: tomllib.loads(path.read_text(encoding="utf-8"))
        for top in CATALOG_ROOTS
        for path in (REPO_ROOT / "source" / top).rglob("isaacsim.toml")
    }
    requirements = {data["id"]: data.get("requirements", {}) for data in manifests.values()}
    missing = []
    for directory, data in sorted(manifests.items()):
        targets, pending = {}, [data["id"]]
        while pending:
            if (id := pending.pop()) not in targets:
                targets[id] = requirements[id]
                pending += targets[id].get("depends", ())
        if any(_PLATFORM not in r.get("platforms", [_PLATFORM]) for r in targets.values()):
            continue
        pending, owned, imports = [m["name"] for r in targets.values() for m in r.get("modules", ())], set(), []
        while pending:
            if (name := pending.pop()) not in owned:
                owned.add(name)
                imports += packages[name]["python_imports"]
                pending += packages[name]["dependencies"]
        missing += unprovided(directory, tuple(imports))
    if missing:
        print(
            "Add the modules of these imports to isaacsim.toml, import them inside an if in a file that probes"
            " them with importlib.util.find_spec, or import them in a try whose handler names ImportError:"
        )
        print("\n".join(missing))
    return int(bool(missing))


if __name__ == "__main__":
    sys.exit(main())
