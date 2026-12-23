# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Verify the public viewport facade, its type stub, and its import boundaries."""

import ast
import os
import subprocess
import sys
from importlib.util import find_spec
from pathlib import Path

import pytest
from isaacsim.viewports.impl import _MODULES


@pytest.mark.parametrize(
    "script",
    [
        """
import sys
import isaacsim.viewports as viewports
assert set(viewports.__all__) <= set(dir(viewports))
assert not any(name.startswith('isaacsim.viewports.adapters') for name in sys.modules)
assert not any(name.startswith('isaacsim.viewports.manager') for name in sys.modules)
assert not any(name.startswith('isaacsim.rendering') for name in sys.modules)
assert not any(name.startswith('isaacsim.application') for name in sys.modules)
assert not any(name.startswith('isaacsim.viewer') for name in sys.modules)
try:
    viewports.missing_export
except AttributeError:
    pass
else:
    raise AssertionError('Unknown names must raise AttributeError')
""",
        """
import sys
from isaacsim.viewports import ViewportFrame
from isaacsim.viewports.manager import ViewportFrame as OriginalFrame
assert ViewportFrame is OriginalFrame
assert not any(name.startswith('isaacsim.viewports.adapters') for name in sys.modules)
assert not any(name.startswith('isaacsim.rendering') for name in sys.modules)
""",
        """
import sys
from isaacsim.viewports import CallbackSource, CameraNavigation, DemandCallback, RenderProductSource
from isaacsim.viewports import RenderVarDescription, Viewport, ViewportFrame
from isaacsim.viewports import adapters, manager
assert CallbackSource is adapters.CallbackSource
assert CameraNavigation is adapters.CameraNavigation
assert DemandCallback is adapters.DemandCallback
assert RenderProductSource is adapters.RenderProductSource
assert RenderVarDescription is adapters.RenderVarDescription
assert Viewport is adapters.Viewport
assert ViewportFrame is manager.ViewportFrame
assert not any(name.startswith('isaacsim.rendering') for name in sys.modules)
assert not any(name.startswith('isaacsim.application') for name in sys.modules)
assert not any(name.startswith('isaacsim.viewer') for name in sys.modules)
""",
        """
import isaacsim.viewports as viewports
import isaacsim.viewports.impl as facade
assert dir(viewports) == sorted(viewports.__all__)
frame = viewports.ViewportFrame
def fail(name):
    raise AssertionError(f'{name} was imported again')
facade.import_module = fail
assert viewports.ViewportFrame is frame
""",
    ],
    ids=["lazy-package", "frame-only", "public-types", "cached-exports"],
)
def test_public_imports(script: str) -> None:
    result = subprocess.run(
        [sys.executable, "-c", script],
        env={**os.environ, "PYTHONPATH": os.pathsep.join(sys.path)},
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, result.stdout + result.stderr


def test_facade_stub_matches_exports() -> None:
    spec = find_spec("isaacsim.viewports")
    assert spec is not None and spec.origin is not None
    stub = ast.parse(Path(spec.origin).with_suffix(".pyi").read_text(encoding="utf-8"))

    exports = {}
    for node in stub.body:
        if isinstance(node, ast.ImportFrom):
            for alias in node.names:
                assert alias.asname == alias.name, f"{alias.name} must be re-exported as itself"
                exports[alias.name] = node.module
    annotated = [node.target.id for node in stub.body if isinstance(node, ast.AnnAssign)]

    assert exports == {name: f"isaacsim.viewports.{leaf}" for name, leaf in _MODULES.items()}
    assert annotated == ["__all__"]
