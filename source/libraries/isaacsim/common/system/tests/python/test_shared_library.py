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

"""Validate locating and loading package-owned native libraries."""

from __future__ import annotations

import ctypes
import os
import sys
from pathlib import Path

import _ctypes
import pytest
from isaacsim.common.system import (
    add_dll_directories,
    find_package_directory,
    get_shared_library_file_name,
    load_shared_library,
)
from isaacsim.common.system.impl import shared_library


@pytest.mark.parametrize(
    ("platform", "expected"),
    [("win32", "ovstage.dll"), ("darwin", "libovstage.dylib"), ("linux", "libovstage.so")],
)
def test_get_shared_library_file_name_applies_the_platform_convention(
    monkeypatch: pytest.MonkeyPatch, platform: str, expected: str
) -> None:
    """Prefix and suffix the library name as the platform loader expects."""
    monkeypatch.setattr(sys, "platform", platform)
    assert get_shared_library_file_name("ovstage") == expected


def test_find_package_directory_locates_an_installed_package() -> None:
    """Resolve a regular package's directory."""
    directory = find_package_directory("pytest")
    assert directory == Path(pytest.__file__).resolve().parent


def test_find_package_directory_locates_the_first_namespace_directory(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    """Resolve the first search location of a namespace package."""
    first = tmp_path / "first"
    second = tmp_path / "second"
    for root in (first, second):
        (root / "isaacsim_test_namespace").mkdir(parents=True)
    monkeypatch.syspath_prepend(str(second))
    monkeypatch.syspath_prepend(str(first))
    monkeypatch.delitem(sys.modules, "isaacsim_test_namespace", raising=False)

    assert find_package_directory("isaacsim_test_namespace") == first / "isaacsim_test_namespace"


def test_find_package_directory_rejects_a_missing_package() -> None:
    """Report a package that is not installed."""
    with pytest.raises(RuntimeError, match="isaacsim_missing_package"):
        find_package_directory("isaacsim_missing_package")


def test_find_package_directory_rejects_a_missing_parent_package() -> None:
    """Report a dotted name whose parent package is not installed."""
    with pytest.raises(RuntimeError, match="isaacsim_missing_package.child") as error:
        find_package_directory("isaacsim_missing_package.child")
    assert isinstance(error.value.__cause__, ModuleNotFoundError)


def test_find_package_directory_keeps_a_parent_package_import_error(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    """Keep the original error when a parent package exists but fails to import its own dependency."""
    package = tmp_path / "isaacsim_broken_parent"
    package.mkdir()
    (package / "__init__.py").write_text("import isaacsim_missing_dependency\n")
    monkeypatch.syspath_prepend(str(tmp_path))
    monkeypatch.delitem(sys.modules, "isaacsim_broken_parent", raising=False)

    with pytest.raises(ModuleNotFoundError, match="isaacsim_missing_dependency"):
        find_package_directory("isaacsim_broken_parent.child")


def test_add_dll_directories_is_ignored_outside_windows(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """Leave the loader alone where DLL directories do not exist."""
    monkeypatch.setattr(sys, "platform", "linux")
    assert add_dll_directories([tmp_path]) == []


def test_add_dll_directories_registers_existing_directories(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """Register existing directories, skip missing ones, and retain every handle."""
    registered = tmp_path / "registered"
    registered.mkdir()
    calls: list[Path] = []

    def add_dll_directory(directory: Path) -> object:
        calls.append(directory)
        return object()

    handles: list[object] = []
    monkeypatch.setattr(sys, "platform", "win32")
    monkeypatch.setattr(os, "add_dll_directory", add_dll_directory, raising=False)
    monkeypatch.setattr(shared_library, "_dll_directory_handles", handles)

    result = add_dll_directories([tmp_path / "missing", str(registered)])

    assert result == [registered.resolve()]
    assert calls == [registered.resolve()]
    assert len(handles) == 1


def test_add_dll_directories_reports_an_inaccessible_directory(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """Report a directory that exists but cannot be registered, with the loader's error as the cause."""

    def add_dll_directory(directory: Path) -> object:
        raise PermissionError(directory)

    monkeypatch.setattr(sys, "platform", "win32")
    monkeypatch.setattr(os, "add_dll_directory", add_dll_directory, raising=False)

    with pytest.raises(RuntimeError, match="Failed to register") as error:
        add_dll_directories([tmp_path])
    assert isinstance(error.value.__cause__, PermissionError)


def test_add_dll_directories_can_skip_inaccessible_directories(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """Skip directories that cannot be registered when the caller tolerates them."""
    registered = tmp_path / "registered"
    registered.mkdir()
    inaccessible = tmp_path / "inaccessible"
    inaccessible.mkdir()

    def add_dll_directory(directory: Path) -> object:
        if directory == inaccessible.resolve():
            raise PermissionError(directory)
        return object()

    monkeypatch.setattr(sys, "platform", "win32")
    monkeypatch.setattr(os, "add_dll_directory", add_dll_directory, raising=False)
    monkeypatch.setattr(shared_library, "_dll_directory_handles", [])

    with pytest.warns(RuntimeWarning, match="inaccessible"):
        result = add_dll_directories([inaccessible, registered], skip_inaccessible=True)

    assert result == [registered.resolve()]


def test_add_dll_directories_rejects_a_single_path(tmp_path: Path) -> None:
    """Refuse a single path, which would otherwise be iterated character by character."""
    with pytest.raises(TypeError):
        add_dll_directories(str(tmp_path))
    with pytest.raises(TypeError):
        add_dll_directories(tmp_path)


def test_load_shared_library_loads_and_retains_a_library(monkeypatch: pytest.MonkeyPatch) -> None:
    """Load a library file and keep its handle for the rest of the process."""
    if not hasattr(_ctypes, "__file__"):
        pytest.skip("_ctypes is built into this interpreter, so no library file is known to be loadable")
    handles: list[ctypes.CDLL] = []
    monkeypatch.setattr(shared_library, "_library_handles", handles)

    library = load_shared_library(_ctypes.__file__, global_symbols=False)

    assert isinstance(library, ctypes.CDLL)
    assert handles == [library]


def test_load_shared_library_requests_global_symbols(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """Make symbols global unless the caller opts out."""
    path = tmp_path / "library"
    path.touch()
    modes: list[int] = []
    library = object()
    handles: list[object] = []
    monkeypatch.setattr(shared_library, "_library_handles", handles)

    def load(name: str, mode: int) -> object:
        modes.append(mode)
        return library

    monkeypatch.setattr(ctypes, "CDLL", load)

    assert load_shared_library(path) is library
    load_shared_library(path, global_symbols=False)

    assert modes == [ctypes.RTLD_GLOBAL, ctypes.RTLD_LOCAL]
    assert handles == [library, library]


def test_load_shared_library_passes_the_loader_an_absolute_path(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    """Pass the loader an absolute path, so it never searches the library path for a relative one."""
    (tmp_path / "library.so").touch()
    names: list[str] = []
    library = object()
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(shared_library, "_library_handles", [])

    def load(name: str, mode: int) -> object:
        names.append(name)
        return library

    monkeypatch.setattr(ctypes, "CDLL", load)

    assert load_shared_library("./library.so") is library
    # The working directory, not tmp_path, since a temporary root behind a symbolic link resolves differently.
    assert names == [str(Path.cwd() / "library.so")]


def test_load_shared_library_reports_a_missing_file(tmp_path: Path) -> None:
    """Report a library file that does not exist."""
    with pytest.raises(RuntimeError, match="was not found"):
        load_shared_library(tmp_path / "missing")


def test_load_shared_library_reports_a_file_that_does_not_load(tmp_path: Path) -> None:
    """Report a file the loader rejects and chain the loader's error."""
    path = tmp_path / "not-a-library"
    path.write_text("not a library")
    with pytest.raises(RuntimeError, match="Failed to load") as error:
        load_shared_library(path)
    assert isinstance(error.value.__cause__, OSError)
