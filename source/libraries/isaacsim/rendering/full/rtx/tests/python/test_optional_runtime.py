# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Verify renderer imports with and without the runtime package, without initializing GPU libraries."""

from __future__ import annotations

import importlib.util
import sys
from collections.abc import Iterator
from pathlib import Path
from types import ModuleType
from unittest.mock import Mock

import pytest


@pytest.fixture(autouse=True)
def restore_isolated_modules() -> Iterator[None]:
    """Restore the isolated package and all submodules imported by each test.

    Yields:
        Control to the test while its isolated imports are active.
    """
    saved = {
        name: module for name, module in sys.modules.items() if name == "_test_ovrtx" or name.startswith("_test_ovrtx.")
    }
    try:
        yield
    finally:
        for name in list(sys.modules):
            if name == "_test_ovrtx" or name.startswith("_test_ovrtx."):
                del sys.modules[name]
        sys.modules.update(saved)


def _load_module(monkeypatch: pytest.MonkeyPatch, name: str, path: Path) -> ModuleType:
    """Load a fresh copy of a renderer module for isolated dependency tests.

    Args:
        monkeypatch: Fixture restoring imported module entries.
        name: Isolated module name.
        path: Python file to load.

    Returns:
        Loaded module.
    """
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, name, module)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def package_directory() -> Path:
    """Locate the installed renderer package without initializing it.

    Returns:
        Directory containing the renderer facade.
    """
    spec = importlib.util.find_spec("isaacsim.rendering.full.rtx")
    assert spec is not None and spec.origin is not None
    return Path(spec.origin).parent


def test_facade_without_runtime_reports_distribution_on_api_access(
    monkeypatch: pytest.MonkeyPatch, package_directory: Path
) -> None:
    """Import and inspect the facade without OVRTX; reject explicit renderer use with an installation hint."""
    find_spec = importlib.util.find_spec
    monkeypatch.setattr(importlib.util, "find_spec", lambda name: None if name == "ovrtx" else find_spec(name))
    name = "_test_ovrtx"
    facade = _load_module(monkeypatch, name, package_directory / "__init__.py")
    assert f"{name}.impl.api" not in sys.modules
    assert dir(facade) == sorted(facade.__all__)
    # The renderer ID needs no runtime: a sensor participant's or a host's configuration can name RTX without it.
    assert facade.RENDERER_ID == "full.rtx"
    with pytest.raises(AttributeError):
        facade.unknown_renderer_api
    with pytest.raises(ModuleNotFoundError, match=r"Reinstall isaacsim-rendering-full-rtx") as missing:
        facade.RtxConfig
    assert missing.value.name == "ovrtx"
    assert f"{name}.impl.api" not in sys.modules


def test_installed_runtime_initializes_exports_on_import(
    monkeypatch: pytest.MonkeyPatch, package_directory: Path
) -> None:
    """Preserve eager renderer schema registration for environments that have OVRTX installed."""
    monkeypatch.setattr(importlib.util, "find_spec", Mock(return_value=object()))
    implementation = Mock()
    import_module = Mock(return_value=implementation)
    monkeypatch.setattr("importlib.import_module", import_module)
    facade = _load_module(monkeypatch, "_test_ovrtx", package_directory / "__init__.py")
    import_module.assert_called_once_with(".api", "_test_ovrtx.impl")
    assert facade.RtxConfig is implementation.RtxConfig
    assert all(getattr(facade, name) is getattr(implementation, name) for name in facade.__all__)
    assert dir(facade) == sorted(facade.__all__)
    assert "_implementation" not in vars(facade.impl)
    assert "_name" not in vars(facade.impl)


def test_installed_runtime_import_failure_is_preserved(
    monkeypatch: pytest.MonkeyPatch, package_directory: Path
) -> None:
    """Do not report a broken installed renderer as an absent runtime package."""
    monkeypatch.setattr(importlib.util, "find_spec", Mock(return_value=object()))
    failure = RuntimeError("Renderer shared library is incompatible")
    monkeypatch.setattr("importlib.import_module", Mock(side_effect=failure))
    with pytest.raises(RuntimeError) as broken:
        _load_module(monkeypatch, "_test_ovrtx", package_directory / "__init__.py")
    assert broken.value is failure


def test_runtime_setup_preserves_native_load_failure(monkeypatch: pytest.MonkeyPatch, package_directory: Path) -> None:
    """Keep native loader diagnostics when the runtime package exists but cannot be loaded."""
    runtime = _load_module(monkeypatch, "_test_ovrtx", package_directory / "impl/runtime.py")
    monkeypatch.setattr(importlib.util, "find_spec", Mock(return_value=object()))
    monkeypatch.setattr("importlib.import_module", Mock())
    monkeypatch.setattr(runtime, "find_package_directory", Mock(return_value=package_directory))
    monkeypatch.setattr(runtime, "add_dll_directories", Mock())
    failure = RuntimeError("Renderer shared library is incompatible")
    monkeypatch.setattr(runtime, "load_shared_library", Mock(side_effect=failure))
    with pytest.raises(RuntimeError) as broken:
        runtime.setup()
    assert broken.value is failure
    assert not runtime._is_initialized
