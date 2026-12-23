# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Whole-selection property metadata and editing capabilities."""

from __future__ import annotations

from contextlib import nullcontext
from types import SimpleNamespace
from typing import Any
from unittest.mock import Mock

import numpy as np
import pytest
from isaacsim.application.host.impl.stage_access import StageAccess


@pytest.fixture
def access() -> tuple[StageAccess, Any, Any]:
    """Supply two selected prims with independently declared metadata."""
    view = SimpleNamespace(values={"/A": np.array([1.0, 2.0, 3.0]), "/B": np.array([4.0, 5.0, 6.0])})
    world = SimpleNamespace()
    host = SimpleNamespace(reading=lambda: nullcontext(world))
    return StageAccess(host), view, host


def test_shared_metadata_checks_every_target_and_does_not_drop_missing_prims(access: tuple, monkeypatch: Any) -> None:
    """Sharing a name is insufficient when declared types or writability differ."""
    stage, view, _ = access
    world = stage._host.reading().__enter__()
    declarations = {
        "/A": {"velocity": {"type_name": "float3", "writable": True}},
        "/B": {"velocity": {"type_name": "double3", "writable": True}},
    }
    world.authoring = SimpleNamespace(attributes=lambda path: declarations.get(path, {}))
    monkeypatch.setattr(
        stage,
        "_attributes_of",
        lambda world, path, declared: {"velocity": view.values[path]} if path in view.values else None,
    )
    monkeypatch.setattr(stage, "_schemas", lambda world, path: ["Common", path])
    payload = stage.prim_metadata(world, ["/A", "/B"])
    assert payload["schemas"] == ["Common"]
    assert not payload["attributes"][0]["writable"]
    declarations["/B"]["velocity"].update(type_name="float3", writable=False)
    assert not stage.prim_metadata(world, ["/A", "/B"])["attributes"][0]["writable"]
    assert not stage.prim_metadata(world, ["/A", "/Missing"])["valid"]


def test_metadata_reads_declarations_and_schemas_once_per_target(
    access: tuple, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Metadata work scales with targets and each request sees fresh declarations."""
    stage, view, host = access
    world = host.reading().__enter__()
    declarations = {path: {"velocity": {"type_name": "float3", "writable": True}} for path in view.values}
    world.authoring = SimpleNamespace(attributes=Mock(side_effect=lambda path: declarations[path]))
    schemas = Mock(return_value=["A", "B", "C", "D"])
    monkeypatch.setattr(stage, "_schemas", schemas)
    monkeypatch.setattr(stage, "children", lambda world, paths: [])
    monkeypatch.setattr(stage, "_attributes", ("velocity",))

    def read(world: Any, path: str, name: str) -> Any:
        """Supply only the attribute declared by this test scene."""
        if name != "velocity":
            raise ValueError(name)
        return view.values[path]

    monkeypatch.setattr(stage, "read_one", read)
    for writable in (True, False):
        declarations["/B"]["velocity"]["writable"] = writable
        world.authoring.attributes.reset_mock()
        schemas.reset_mock()
        result = stage.prim_metadata(world, ["/A", "/B"])
        assert result["schemas"] == ["A", "B", "C", "D"]
        assert result["attributes"][0]["writable"] is writable
        assert world.authoring.attributes.call_count == schemas.call_count == 2
