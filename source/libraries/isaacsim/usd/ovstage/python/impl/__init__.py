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

import ctypes
import mmap
import os
import re
import sys
from pathlib import Path
from typing import Any

import isaacsim
from isaacsim.common.system import (
    add_dll_directories,
    find_package_directory,
    get_shared_library_file_name,
    load_shared_library,
)

from .declared_strings import declared_strings
from .population import (
    apply_population,
    get_applied_populations,
    register_bundled_schemas,
    register_population,
    unregister_population,
)
from .stage_pointers import borrow_stage, get_stage_pointer
from .storage_auth import _configure_storage_auth

__all__ = [
    "UsdAnimation",
    "UsdAnimationConfig",
    "apply_population",
    "borrow_stage",
    "declared_strings",
    "get_applied_populations",
    "get_stage_pointer",
    "make_usd_animation",
    "register_bundled_schemas",
    "register_population",
    "unregister_population",
]

_NATIVE_ATTRIBUTES = frozenset({"UsdAnimation", "UsdAnimationConfig", "make_usd_animation"})


def __getattr__(name: str) -> Any:
    """Resolve public exports, loading native USD animation bindings only when requested.

    Args:
        name: Attribute requested from the module.

    Returns:
        The requested attribute.

    Raises:
        AttributeError: If the module has no such attribute.

    Example:

    .. code-block:: python

        >>> import isaacsim.usd.ovstage as ovstage
        >>> ovstage.UsdAnimationConfig().start_time_seconds is None
        True
    """
    if name in __all__ and name in globals():
        return globals()[name]
    if name in _NATIVE_ATTRIBUTES:
        from isaacsim.usd.ovstage.bindings import _bindings

        return getattr(_bindings, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


def __dir__() -> list[str]:
    """List the public OVStage APIs without loading native animation bindings.

    Returns:
        Exported API names.
    """
    return __all__


_CXX_RUNTIME = "libstdc++.so.6"
_CXX_RUNTIME_VERSION = re.compile(rb"GLIBCXX_3\.4\.(\d+)\x00")


def _read_cxx_runtime_version(path: Path) -> int | None:
    """Read the newest ``GLIBCXX_3.4.N`` symbol version that a GNU C++ runtime defines, as N.

    Args:
        path: File of the C++ runtime.

    Returns:
        N, or None if the path is not a regular file or cannot be read, the file is empty, or it defines no such
        version.
    """
    try:
        # Opening a FIFO would block. Stating a file in a directory without search permission raises PermissionError.
        if not path.is_file():
            return None
        with path.open("rb") as file, mmap.mmap(file.fileno(), 0, access=mmap.ACCESS_READ) as content:
            return max((int(version) for version in _CXX_RUNTIME_VERSION.findall(content)), default=None)
    except (OSError, ValueError):
        # mmap raises ValueError for an empty file.
        return None


def _load_newest_cxx_runtime(bundled_directory: Path) -> None:
    """Load the newest GNU C++ runtime available to the process, before OVStage loads its own.

    The first ``libstdc++.so.6`` a process loads serves every library loaded after it. OVStage bundles an older one
    than some of Isaac Sim's native dependencies, such as gRPC, need, so they would fail to load after OVStage. The
    candidates are ``lib/libstdc++.so.6`` of each ``isaacsim`` package directory, which the ``isaacsim-common``
    distribution provides, and OVStage's bundled ``libstdc++.so.6``. The candidate defining the newest ``GLIBCXX``
    symbol version loads, the first in that order on a tie; files that cannot be read are skipped. A process that has
    loaded a C++ runtime already keeps it.

    Args:
        bundled_directory: Directory of OVStage's libraries, which may hold its C++ runtime.
    """
    if not sys.platform.startswith("linux"):
        return
    try:
        ctypes.CDLL(_CXX_RUNTIME, mode=os.RTLD_NOLOAD)
        return
    except OSError:
        pass
    candidates = [Path(directory) / "lib" / _CXX_RUNTIME for directory in isaacsim.__path__]
    candidates.append(bundled_directory / _CXX_RUNTIME)
    newest: Path | None = None
    newest_version = -1
    for candidate in candidates:
        version = _read_cxx_runtime_version(candidate)
        if version is not None and version > newest_version:
            newest, newest_version = candidate, version
    if newest is not None:
        load_shared_library(newest)


def _load_ovstage_runtime() -> None:
    """Load the pip-owned OVStage libraries before Isaac's native modules."""
    runtime = find_package_directory("ovstage") / "bin"
    if sys.platform == "win32":
        plugins = runtime / "plugins"
        directories = [runtime, plugins]
        if plugins.is_dir():
            directories.extend(path for path in plugins.iterdir() if path.is_dir())
        add_dll_directories(directories)

    os.environ["OVSTAGE_LIBRARY_PATH_HINT"] = str(runtime)
    # Before any OVStage library, as the storage client's, loads the C++ runtime OVStage bundles.
    _load_newest_cxx_runtime(runtime)
    _configure_storage_auth(runtime / "plugins" / "omni.client.lib" / get_shared_library_file_name("omniclient"))
    for name in ("ovstage-dynamic", "ovstage"):
        load_shared_library(runtime / get_shared_library_file_name(name))


_load_ovstage_runtime()
