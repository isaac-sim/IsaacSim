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

"""Test the Python CUDA driver queries and CUDA Toolkit library discovery."""

from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace

import isaacsim.common.cuda as cuda
import pytest
from isaacsim.common.cuda import ToolkitLibrary, get_toolkit_library_candidates
from isaacsim.common.cuda.impl import toolkit_library

_NATIVE_NVJPEG_FILE_NAME = "nvjpeg64_13.dll" if sys.platform == "win32" else "libnvjpeg.so.13"


def test_device_queries_agree_with_availability() -> None:
    """Verify an unavailable driver reports no devices and a loaded one describes device 0."""
    if not cuda.is_available():
        assert cuda.get_device_count() == 0
        assert cuda.is_integrated_device(0) is None
        return
    assert cuda.get_device_count() >= 0
    if cuda.get_device_count():
        assert isinstance(cuda.is_integrated_device(0), bool)
    assert cuda.find_device("not-a-bus-id") is None
    assert cuda.is_integrated_device(cuda.get_device_count() + 16) is None


@pytest.mark.parametrize(
    ("library", "environment", "name"),
    [
        (ToolkitLibrary.RUNTIME, "ISAACSIM_CUDART_LIBRARY", "cudart"),
        (ToolkitLibrary.NVJPEG, "ISAACSIM_NVJPEG_LIBRARY", "nvjpeg"),
    ],
)
def test_toolkit_candidates_put_the_override_before_discovered_libraries(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, library: ToolkitLibrary, environment: str, name: str
) -> None:
    """Verify the override, then wheel copies, then the platform search, then the native file names.

    Args:
        monkeypatch: Fixture for isolated environment and module overrides.
        tmp_path: Temporary directory standing in for a site-packages directory.
        library: Library to locate.
        environment: Environment variable that overrides the library.
        name: Base library name.
    """
    if sys.platform == "win32":
        directory, file_name = "bin", f"{name}64_13.dll"
    else:
        directory, file_name = "lib", f"lib{name}.so.13"
    wheel_library = tmp_path / "nvidia" / "cu13" / directory / file_name
    wheel_library.parent.mkdir(parents=True)
    wheel_library.touch()
    monkeypatch.setattr(
        toolkit_library.importlib.util,
        "find_spec",
        lambda package: SimpleNamespace(submodule_search_locations=[str(tmp_path / "nvidia")]),
    )
    monkeypatch.setattr(toolkit_library.ctypes.util, "find_library", lambda package: f"found-{package}")
    monkeypatch.setenv(environment, "/opt/custom/library")

    candidates = get_toolkit_library_candidates(library)

    assert candidates[:3] == ["/opt/custom/library", str(wheel_library), f"found-{name}"]
    assert file_name in candidates
    assert len(candidates) == len(set(candidates))


def test_toolkit_candidates_without_wheels_fall_back_to_file_names(monkeypatch: pytest.MonkeyPatch) -> None:
    """Verify a host without NVIDIA wheels still gets the platform file names.

    Args:
        monkeypatch: Fixture for isolated environment and module overrides.
    """
    monkeypatch.setattr(toolkit_library.importlib.util, "find_spec", lambda package: None)
    monkeypatch.setattr(toolkit_library.ctypes.util, "find_library", lambda package: None)
    monkeypatch.delenv("ISAACSIM_NVJPEG_LIBRARY", raising=False)

    candidates = get_toolkit_library_candidates(ToolkitLibrary.NVJPEG)

    assert candidates[0] == _NATIVE_NVJPEG_FILE_NAME


@pytest.mark.parametrize("error_type", [ImportError, ValueError])
def test_toolkit_candidates_ignore_unavailable_namespace(
    monkeypatch: pytest.MonkeyPatch, error_type: type[Exception]
) -> None:
    """A missing or partially initialized NVIDIA namespace preserves native fallback names."""

    def fail_spec(package: str) -> None:
        raise error_type("unavailable namespace")

    monkeypatch.setattr(toolkit_library.importlib.util, "find_spec", fail_spec)
    monkeypatch.setattr(toolkit_library.ctypes.util, "find_library", lambda package: None)
    monkeypatch.delenv("ISAACSIM_NVJPEG_LIBRARY", raising=False)
    candidates = get_toolkit_library_candidates(ToolkitLibrary.NVJPEG)
    assert candidates[0] == _NATIVE_NVJPEG_FILE_NAME


def test_toolkit_candidates_search_nested_windows_wheels_first(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """Windows CUDA 13 architecture directories precede flat CUDA 12 wheel directories."""
    namespace = tmp_path / "nvidia"
    locations = ["cu13/bin/x86_64", "cu13/bin", "nvjpeg/bin"]
    expected = []
    for directory in locations:
        path = namespace / directory / "nvjpeg64_13.dll"
        path.parent.mkdir(parents=True, exist_ok=True)
        path.touch()
        expected.append(str(path))
    # Replace only this module's view of sys so the process-wide sys.platform stays unchanged.
    monkeypatch.setattr(toolkit_library, "sys", SimpleNamespace(platform="win32"))
    monkeypatch.setattr(
        toolkit_library.importlib.util,
        "find_spec",
        lambda package: SimpleNamespace(submodule_search_locations=[str(namespace)]),
    )
    monkeypatch.setattr(toolkit_library.ctypes.util, "find_library", lambda package: None)
    monkeypatch.delenv("ISAACSIM_NVJPEG_LIBRARY", raising=False)
    assert get_toolkit_library_candidates(ToolkitLibrary.NVJPEG)[:3] == expected
