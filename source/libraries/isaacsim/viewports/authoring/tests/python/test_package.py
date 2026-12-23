# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""The package facade loads navigation eagerly and native authoring services on demand."""

import ast
import importlib
import subprocess
import sys
from pathlib import Path

import isaacsim.viewports.authoring as authoring
import pytest
from isaacsim.viewports.authoring import impl


def _stub_exports() -> dict[str, tuple[str, str]]:
    """Read the names that the hand-written package stub imports.

    Returns:
        For each exported name, the module and name it is imported from.
    """
    tree = ast.parse((Path(authoring.__file__).parent / "__init__.pyi").read_text(encoding="utf-8"))
    return {
        alias.asname or alias.name: (node.module, alias.name)
        for node in tree.body
        if isinstance(node, ast.ImportFrom)
        for alias in node.names
    }


def test_stub_lazy_table_and_all_list_the_same_names() -> None:
    """The stub, the lazy-loading table plus eager navigation names, and ``__all__`` cannot drift apart."""
    eager = {"OrbitCamera", "angles_for_forward", "apply_navigation", "framing_distance", "standard_view_angles"}
    assert sorted(authoring.__all__) == authoring.__all__
    assert len(set(authoring.__all__)) == len(authoring.__all__)
    assert set(_stub_exports()) == set(authoring.__all__)
    assert set(impl._MODULES) | eager == set(authoring.__all__)
    assert not set(impl._MODULES) & eager
    assert dir(authoring) == authoring.__all__


def test_dir_returns_a_sorted_copy_of_all() -> None:
    """``__dir__`` returns a new sorted list, so changing it leaves ``__all__`` unchanged."""
    listing = authoring.__dir__()
    assert listing == sorted(authoring.__all__)
    listing.append("NotAnAuthoringService")
    assert "NotAnAuthoringService" not in authoring.__all__


@pytest.mark.parametrize("name", authoring.__all__)
def test_every_export_resolves_to_the_object_the_stub_names(name: str) -> None:
    """Each public name resolves through the package to the object its stub entry imports.

    Args:
        name: Public export.
    """
    module, attribute = _stub_exports()[name]
    assert getattr(authoring, name) is getattr(importlib.import_module(module), attribute)


def test_unknown_names_raise_attribute_error() -> None:
    """A name that is not exported is not resolved lazily."""
    with pytest.raises(AttributeError):
        authoring.NotAnAuthoringService


def test_navigation_loads_without_native_bindings() -> None:
    """Importing the package and using navigation does not load the native bindings or USD."""
    script = (
        "import sys\n"
        "from isaacsim.viewports.authoring import OrbitCamera\n"
        "OrbitCamera((0, 0, 0), 5.0, 45.0, 30.0).matrix()\n"
        "assert 'isaacsim.viewports.authoring.bindings._bindings' not in sys.modules\n"
        "assert 'pxr' not in sys.modules\n"
    )
    subprocess.run([sys.executable, "-c", script], check=True)
