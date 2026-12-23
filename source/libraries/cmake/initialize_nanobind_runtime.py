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

"""Initialize platform runtime search paths for an Isaac Sim nanobind package."""

from __future__ import annotations

import ctypes
import importlib.util
import os
import sys
from pathlib import Path

__all__ = []

_DLL_DIRECTORY_HANDLES: list[object] = []
_COLLECTOR_RUNTIME_HANDLES: list[object] = []


def _load_collector_runtime() -> None:
    """Preload an optional collector before bindings can cache native profiling availability."""
    if sys.platform == "win32":
        name = "ovperf_collector.dll"
    elif sys.platform.startswith("linux"):
        name = "libovperf_collector.so.0"
    else:
        return
    collector_spec = importlib.util.find_spec("ovperf_collector")
    if collector_spec is not None and collector_spec.origin is not None:
        runtime = Path(collector_spec.origin).parent / name
        # Loading the library does not import the Python collector, configure
        # instrumentation, initialize collection, or require it for base bindings.
        try:
            library = ctypes.CDLL(str(runtime))
        except OSError:
            return
        _COLLECTOR_RUNTIME_HANDLES.append(library)


def _register_windows_dll_directories(binding_directory: Path) -> None:
    """Keep binding-local Windows DLL directories registered for this process.

    Args:
        binding_directory: Directory containing generated bindings.
    """
    if sys.platform != "win32":
        return

    # All bindings share the runtime supplied by the collector wheel. Finding the package
    # does not import decorated workloads or configure the collector.
    collector_spec = importlib.util.find_spec("ovperf_collector")
    if collector_spec is not None and collector_spec.origin is not None:
        collector_directory = Path(collector_spec.origin).parent
        _DLL_DIRECTORY_HANDLES.append(os.add_dll_directory(collector_directory.resolve()))

    for runtime_directory in (
        binding_directory,
        binding_directory / "plugins",
        binding_directory.parent / "plugins",
        binding_directory / "plugins" / "bin" / "deps",
    ):
        if runtime_directory.is_dir():
            _DLL_DIRECTORY_HANDLES.append(os.add_dll_directory(runtime_directory.resolve()))


_register_windows_dll_directories(Path(__file__).resolve().parent)
_load_collector_runtime()
