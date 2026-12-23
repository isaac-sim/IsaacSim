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

"""Locate CUDA Toolkit libraries, including those that NVIDIA Python wheels install."""

from __future__ import annotations

import ctypes.util
import importlib.util
import sys
from pathlib import Path

from isaacsim.common.cuda.bindings._bindings import ToolkitLibrary, _get_toolkit_library_candidates

__all__ = ["get_toolkit_library_candidates"]

# Directories below the `nvidia` namespace package that hold each library: CUDA 13 wheels share
# `cu13`, while CUDA 12 wheels install one directory per component.
_WHEEL_DIRECTORIES = {
    ToolkitLibrary.RUNTIME: ("cu13", "cuda_runtime"),
    ToolkitLibrary.NVJPEG: ("cu13", "nvjpeg"),
}

# Base names, as `ctypes.util.find_library` expects them.
_LIBRARY_NAMES = {
    ToolkitLibrary.RUNTIME: "cudart",
    ToolkitLibrary.NVJPEG: "nvjpeg",
}


def _find_wheel_libraries(library: ToolkitLibrary) -> list[str]:
    """Return the library files inside installed NVIDIA wheels.

    Args:
        library: Library to locate.

    Returns:
        Matching library paths, CUDA 13 wheels first.
    """
    try:
        spec = importlib.util.find_spec("nvidia")
    except (ImportError, ValueError):
        return []
    if spec is None or not spec.submodule_search_locations:
        return []
    name = _LIBRARY_NAMES[library]
    if sys.platform == "win32":
        # CUDA 13 wheels nest DLLs below an architecture directory; CUDA 12 wheels do not.
        directories, pattern = ("bin/x86_64", "bin"), f"{name}64_*.dll"
    else:
        directories, pattern = ("lib",), f"lib{name}.so*"
    found: list[str] = []
    for location in spec.submodule_search_locations:
        for package in _WHEEL_DIRECTORIES[library]:
            for directory in directories:
                found.extend(str(path) for path in sorted((Path(location) / package / directory).glob(pattern)))
    return found


def get_toolkit_library_candidates(library: ToolkitLibrary) -> list[str]:
    """Return the names and paths to try when loading a CUDA Toolkit library, nearest first.

    The list starts with the library's environment override, when it is set, followed by the copies
    that NVIDIA Python wheels install, the library the platform search finds, and then the
    platform's file names for CUDA 13, CUDA 12, and the unversioned development name.

    Args:
        library: Library to locate.

    Returns:
        Candidates in the order to try them, without duplicates.

    Example:

    .. code-block:: python

        >>> from isaacsim.common.cuda import ToolkitLibrary, get_toolkit_library_candidates

        >>> candidates = get_toolkit_library_candidates(ToolkitLibrary.NVJPEG)
        >>> isinstance(candidates, list)
        True
    """
    discovered = _find_wheel_libraries(library)
    found = ctypes.util.find_library(_LIBRARY_NAMES[library])
    if found:
        discovered.append(found)
    return list(dict.fromkeys(_get_toolkit_library_candidates(library, discovered)))
