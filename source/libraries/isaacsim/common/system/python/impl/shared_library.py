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

"""Locate and load native libraries owned by installed Python packages."""

from __future__ import annotations

import ctypes
import importlib.util
import os
import sys
import warnings
from collections.abc import Iterable
from pathlib import Path

# Retain every handle so that registered directories and loaded libraries are visibly owned for the rest of the
# process, which native modules imported afterwards depend on.
_dll_directory_handles: list[object] = []
_library_handles: list[ctypes.CDLL] = []


def get_shared_library_file_name(name: str) -> str:
    """Get the platform's file name for a shared library.

    Args:
        name: Library name without platform prefix or extension, such as ``"ovstage"``.

    Returns:
        ``name.dll`` on Windows, ``libname.dylib`` on macOS, and ``libname.so`` elsewhere.

    Example:

    .. code-block:: python

        >>> from isaacsim.common.system import get_shared_library_file_name

        >>> get_shared_library_file_name("ovstage")  # doctest: +NO_CHECK
        'libovstage.so'
    """
    if sys.platform == "win32":
        return f"{name}.dll"
    if sys.platform == "darwin":
        return f"lib{name}.dylib"
    return f"lib{name}.so"


def find_package_directory(package: str) -> Path:
    """Find an installed package's directory without importing the package.

    The parent packages of a dotted name are imported. For a namespace package, the first directory that contributes
    to it is returned.

    Args:
        package: Importable name of the package.

    Returns:
        Resolved directory of the package.

    Raises:
        RuntimeError: If the package, or a parent package of a dotted name, is not installed.
        ModuleNotFoundError: If a parent package of a dotted name is installed but fails to import one of its own
            dependencies.

    Example:

    .. code-block:: python

        >>> from isaacsim.common.system import find_package_directory

        >>> find_package_directory("isaacsim.common.system").name
        'system'
    """
    try:
        spec = importlib.util.find_spec(package)
    except ModuleNotFoundError as error:
        # Only a missing parent package means the requested one is not installed; a parent that fails to import its
        # own dependencies is a different problem and keeps its own error.
        if error.name is None or not f"{package}.".startswith(f"{error.name}."):
            raise
        raise RuntimeError(f"Required Python package '{package}' is not installed.") from error
    if spec is None or not spec.submodule_search_locations:
        raise RuntimeError(f"Required Python package '{package}' is not installed.")
    return Path(next(iter(spec.submodule_search_locations))).resolve()


def add_dll_directories(
    directories: Iterable[str | os.PathLike[str]], *, skip_inaccessible: bool = False
) -> list[Path]:
    """Add directories to the Windows DLL search path for the rest of the process.

    Directories that do not exist are skipped. Other platforms ignore the call, since their loaders do not use these
    directories.

    Args:
        directories: Directories that hold DLLs or their dependencies.
        skip_inaccessible: Whether to skip a directory that exists but cannot be registered, for example one inherited
            from ``PATH`` that belongs to another user, with a :class:`RuntimeWarning` instead of raising.

    Returns:
        The resolved directories that were registered, in order.

    Raises:
        TypeError: If ``directories`` is a single path instead of a collection of paths.
        RuntimeError: If an existing directory cannot be registered and ``skip_inaccessible`` is false.

    Example:

    .. code-block:: python

        >>> from isaacsim.common.system import add_dll_directories, find_package_directory

        >>> add_dll_directories([find_package_directory("ovstage") / "bin"])  # doctest: +NO_CHECK
        [WindowsPath('C:/.../site-packages/ovstage/bin')]
    """
    if isinstance(directories, (str, os.PathLike)):
        raise TypeError(f"Expected a collection of directories, not a single path: {directories}")
    if sys.platform != "win32":
        return []
    registered: list[Path] = []
    for directory in map(Path, directories):
        try:
            if not directory.is_dir():
                continue
            resolved = directory.resolve()
            _dll_directory_handles.append(os.add_dll_directory(resolved))
        except OSError as error:
            # The directory may also have disappeared between checking and registering it.
            message = f"Failed to register native dependency directory {directory}: {error}"
            if not skip_inaccessible:
                raise RuntimeError(message) from error
            warnings.warn(message, RuntimeWarning, stacklevel=2)
            continue
        registered.append(resolved)
    return registered


def load_shared_library(path: str | os.PathLike[str], *, global_symbols: bool = True) -> ctypes.CDLL:
    """Load a native library for the rest of the process.

    On Windows, the loader finds the library's dependencies in its own directory and in the directories registered
    with :func:`add_dll_directories`; register the others first. Other platforms use the library's run path and the
    loader's search path.

    Args:
        path: Path of the library file. A relative path is relative to the current working directory and is made
            absolute before loading; ``~`` is not expanded.
        global_symbols: Whether the library's symbols resolve references from libraries loaded after it, such as a
            native module that links it. Windows has no process-wide symbol namespace and ignores this argument.

    Returns:
        The loaded library.

    Raises:
        RuntimeError: If the file does not exist or cannot be loaded.

    Example:

    .. code-block:: python

        >>> from isaacsim.common.system import (
        ...     add_dll_directories,
        ...     find_package_directory,
        ...     get_shared_library_file_name,
        ...     load_shared_library,
        ... )

        >>> runtime = find_package_directory("ovstage") / "bin"
        >>> # Windows finds the libraries that ovstage links in these directories; elsewhere this does nothing.
        >>> _ = add_dll_directories([runtime, runtime / "plugins", runtime / "plugins" / "libfabric"])
        >>> load_shared_library(runtime / get_shared_library_file_name("ovstage"))  # doctest: +NO_CHECK
        <CDLL '.../site-packages/ovstage/bin/libovstage.so', handle ... at ...>
    """
    # An absolute path keeps the loader from searching for a bare file name, which a relative path such as
    # "./library.so" becomes once Path drops its leading "./". Unlike resolve(), absolute() keeps the caller's link
    # name in the library handle and in error messages.
    library_path = Path(path).absolute()
    if not library_path.is_file():
        raise RuntimeError(f"Required native dependency was not found: {library_path}")
    # Both modes are 0 on Windows, where ctypes ignores them.
    mode = ctypes.RTLD_GLOBAL if global_symbols else ctypes.RTLD_LOCAL
    try:
        library = ctypes.CDLL(str(library_path), mode=mode)
    except OSError as error:
        raise RuntimeError(f"Failed to load required native dependency: {library_path}") from error
    _library_handles.append(library)
    return library
