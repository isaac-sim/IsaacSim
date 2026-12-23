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

"""Resolve a library selection against the published package catalog.

This module is pure: it imports no terminal or UI libraries, so `isaacsim-cli create` runs without Textual.
"""

from __future__ import annotations

import difflib
import re
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from graphlib import TopologicalSorter

PHYSICS = "isaacsim_physics"
PHYSICS_ENGINES = ("isaacsim_physics_engines_physx", "isaacsim_physics_engines_newton")
ENGINES_NOTE = (
    f"{PHYSICS_ENGINES[0]} installs PhysX (ovphysx) and {PHYSICS_ENGINES[1]} installs Newton; "
    "select either or both, then choose the engine in code."
)


@dataclass(frozen=True)
class Resolution:
    """Outcome of resolving a library selection.

    Attributes:
        explicit: Libraries the user chose, sorted.
        closure: Explicit and implied libraries, dependencies first.
        required_by: For each implied library, the chosen libraries that need it.
        errors: Problems that block creating a project.
        warnings: Selections that are valid but probably not intended.
    """

    explicit: tuple[str, ...] = ()
    closure: tuple[str, ...] = ()
    required_by: Mapping[str, tuple[str, ...]] = field(default_factory=dict)
    errors: tuple[str, ...] = ()
    warnings: tuple[str, ...] = ()


def library_id(name: str) -> str:
    """Return the underscore id used in isaacsim.toml for a package or library name.

    Args:
        name: Library id, distribution name, or hyphenated variant.

    Returns:
        Normalized id such as `isaacsim_client`.
    """
    return re.sub(r"[-_.]+", "_", name).lower()


def available(packages: Mapping[str, Mapping]) -> tuple[str, ...]:
    """List the selectable library ids in a catalog.

    Args:
        packages: The `packages` mapping of a release catalog.

    Returns:
        Sorted library ids.
    """
    return tuple(sorted(item for item in map(library_id, packages) if item.startswith("isaacsim_")))


def descriptions(packages: Mapping[str, Mapping]) -> dict[str, str]:
    """Map each library id to its one-line description.

    Args:
        packages: Release packages mapping.

    Returns:
        Library id to description mapping.
    """
    return {library_id(name): value.get("description", "") for name, value in packages.items()}


def resolve(selection: Iterable[str], packages: Mapping[str, Mapping]) -> Resolution:
    """Expand a selection to everything it needs and report problems.

    Args:
        selection: Library ids or distribution names; hyphens and underscores are interchangeable.
        packages: The `packages` mapping of a release catalog (`{name: {"dependencies": [...]}}`).

    Returns:
        The closure, the reason each implied library is present, errors, and warnings.
    """
    catalog = {
        library_id(name): [library_id(item) for item in value["dependencies"]] for name, value in packages.items()
    }
    wanted = sorted({library_id(name) for name in selection})
    explicit = [name for name in wanted if name in catalog]
    errors = [
        f"Unknown library: {name}."
        + (f" Did you mean {close[0]}?" if (close := difflib.get_close_matches(name, catalog, n=1)) else "")
        for name in wanted
        if name not in catalog
    ]
    if not wanted:
        errors.append("Select at least one library.")

    def reach(*roots: str) -> set[str]:
        seen, todo = set(), list(roots)
        while todo:
            if (name := todo.pop()) not in seen:
                seen.add(name)
                todo += catalog.get(name, ())
        return seen

    closure = reach(*explicit)
    order = [name for name in TopologicalSorter(catalog).static_order() if name in closure]
    errors += [
        f"{name} requires {dependency}, which is not in this release."
        for name in sorted(closure)
        for dependency in sorted(catalog.get(name, ()))
        if dependency not in catalog
    ]
    required_by = {
        name: tuple(item for item in explicit if name in reach(item)) for name in order if name not in explicit
    }
    warnings = []
    available_engines = [engine for engine in PHYSICS_ENGINES if engine in catalog]
    if PHYSICS in explicit and available_engines and closure.isdisjoint(available_engines):
        warnings.append(
            f"{PHYSICS} defines physics but runs no simulation. Add {' or '.join(available_engines)} to simulate. "
            f"{ENGINES_NOTE}"
        )
    return Resolution(tuple(explicit), tuple(order), required_by, tuple(errors), tuple(warnings))
