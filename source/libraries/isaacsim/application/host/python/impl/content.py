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

"""The content browser: listing the host's filesystem and the few writes it offers.

Served by the host because a client holds no handle on the host's disk. The host binds loopback and the transport's
origin and authoring checks are the boundary; there is no sandbox root.
"""

from __future__ import annotations

import os
import shutil
import stat
from pathlib import Path
from typing import Any

from isaacsim.common.profiling import ovpc

__all__ = [
    "OPENABLE_KINDS",
    "copy_entry",
    "create_directory",
    "delete_entry",
    "list_directory",
    "move_entry",
    "rename_entry",
    "roots",
]

_KIND_BY_EXTENSION = {
    **dict.fromkeys((".usd", ".usda", ".usdc", ".usdz"), "usd"),
    **dict.fromkeys((".png", ".jpg", ".jpeg", ".bmp", ".tga", ".exr", ".hdr", ".dds"), "image"),
    **dict.fromkeys((".mdl", ".mtlx"), "material"),
    **dict.fromkeys((".obj", ".fbx", ".gltf", ".glb", ".stl"), "model"),
    **dict.fromkeys((".py", ".sh"), "script"),
    **dict.fromkeys((".txt", ".json", ".toml", ".yaml", ".yml", ".md", ".xml", ".cfg", ".ini"), "text"),
    **dict.fromkeys((".zip", ".tar", ".gz", ".7z"), "archive"),
}

#: Kinds the client may open as a scene.
OPENABLE_KINDS = frozenset({"usd"})


def _kind_for(name: str, is_dir: bool) -> str:
    return "folder" if is_dir else _KIND_BY_EXTENSION.get(Path(name).suffix.lower(), "unknown")


def _is_link(path: Path) -> bool:
    """Whether ``path`` is a symlink or a Windows reparse point, without following it.

    Args:
        path: Absolute prim or resource path.

    Returns:
        Whether the path is a link without following its target.
    """
    try:
        info = path.lstat()
    except OSError:
        return False
    if stat.S_ISLNK(info.st_mode):
        return True
    return bool(getattr(info, "st_file_attributes", 0) & getattr(stat, "FILE_ATTRIBUTE_REPARSE_POINT", 0))


def _entry(parent: Path, name: str) -> dict[str, Any]:
    path = parent / name
    try:
        info = path.stat()
        is_dir, size, modified = path.is_dir(), int(info.st_size), float(info.st_mtime)
    except OSError:
        is_dir, size, modified = False, 0, 0.0
    kind = _kind_for(name, is_dir)
    return {
        "name": name,
        "is_dir": is_dir,
        "is_link": _is_link(path),
        "size": size,
        "modified": modified,
        "kind": kind,
        "openable": kind in OPENABLE_KINDS,
    }


def roots() -> dict[str, Any]:
    """Return every path the browser can start from: ``/`` on POSIX, one per drive on Windows.

    Returns:
        Filesystem roots available to the content browser.
    """
    if hasattr(os, "listdrives"):
        try:
            found = os.listdrives()
        except OSError:
            found = []
        return {"roots": [{"path": drive, "name": drive.rstrip("\\/") or drive} for drive in found]}
    return {"roots": [{"path": "/", "name": "/"}]}


@ovpc.profile(name="content.list_directory", category="isaacsim.application.host", modes=ovpc.InstrumentationMode.NVTX)
def list_directory(path: str, *, show_hidden: bool = False, dirs_only: bool = False) -> dict[str, Any]:
    """List one directory, folders first.

    Args:
        path: Directory to list.
        show_hidden: Include dot-files.
        dirs_only: List directories only.

    Returns:
        ``{"path", "parent", "entries": [...]}``.

    Raises:
        FileNotFoundError: The path does not exist.
        NotADirectoryError: The path is not a directory.
        PermissionError: The directory cannot be read.
    """
    directory = Path(path).expanduser()
    if not directory.exists():
        raise FileNotFoundError(f"no such directory: {directory}")
    if not directory.is_dir():
        raise NotADirectoryError(f"not a directory: {directory}")
    directory = directory.resolve()
    try:
        items = list(os.scandir(directory))
    except PermissionError as error:
        raise PermissionError(f"permission denied: {directory}") from error
    entries = [
        _entry(directory, item.name)
        for item in items
        if (show_hidden or not item.name.startswith(".")) and (not dirs_only or item.is_dir())
    ]
    entries.sort(key=lambda entry: (not entry["is_dir"], entry["name"].lower()))
    parent = directory.parent
    return {"path": str(directory), "parent": None if parent == directory else str(parent), "entries": entries}


def _validated_name(name: str) -> str:
    if not name or not name.strip():
        raise ValueError("a name is required")
    if name in (os.curdir, os.pardir):
        raise ValueError(f"{name!r} is not a usable name")
    if "/" in name or "\\" in name or Path(name).name != name:
        raise ValueError("a name cannot contain a path separator")
    return name


def _existing(path: str) -> Path:
    resolved = Path(os.path.abspath(Path(path).expanduser()))
    if not os.path.lexists(resolved):
        raise FileNotFoundError(f"no such path: {resolved}")
    return resolved


def _existing_directory(path: str) -> Path:
    resolved = _existing(path).resolve()
    if not resolved.is_dir():
        raise NotADirectoryError(f"not a directory: {resolved}")
    return resolved


def _free(target: Path) -> Path:
    if os.path.lexists(target):
        raise FileExistsError(f"already exists: {target}")
    return target


def _not_into_itself(source: Path, target: Path) -> None:
    source = source.resolve()
    if source.is_dir() and source in target.resolve().parents:
        raise ValueError(f"cannot move or copy {source} into itself")


def _not_a_root(path: Path, verb: str) -> None:
    if path.parent == path:
        raise ValueError(f"{path} is a filesystem root and cannot be {verb}")


def create_directory(parent: str, name: str) -> dict[str, Any]:
    """Create one folder.

    Args:
        parent: Existing directory.
        name: New folder name.

    Returns:
        ``{"path"}`` of the new folder.

    Raises:
        FileNotFoundError: If ``parent`` does not exist.
        NotADirectoryError: If ``parent`` is not a directory.
        FileExistsError: If the new folder already exists.
        ValueError: If ``name`` is not a usable name.
    """
    target = _free(_existing_directory(parent) / _validated_name(name))
    target.mkdir()
    return {"path": str(target)}


def rename_entry(path: str, name: str) -> dict[str, Any]:
    """Rename an entry within its directory.

    Args:
        path: Existing entry.
        name: New name.

    Returns:
        ``{"path"}`` of the renamed entry.

    Raises:
        FileNotFoundError: If ``path`` does not exist.
        FileExistsError: If an entry with the new name already exists.
        ValueError: If ``path`` is a filesystem root or ``name`` is not a usable name.
    """
    source = _existing(path)
    _not_a_root(source, "renamed")
    target = _free(source.parent / _validated_name(name))
    source.rename(target)
    return {"path": str(target)}


@ovpc.profile(name="content.delete_entry", category="isaacsim.application.host", modes=ovpc.InstrumentationMode.NVTX)
def delete_entry(path: str) -> dict[str, Any]:
    """Delete an entry; a directory goes with everything in it, and a link is removed rather than followed.

    Args:
        path: Existing entry.

    Returns:
        ``{"path", "was_dir", "was_link"}``.

    Raises:
        FileNotFoundError: If ``path`` does not exist.
        ValueError: If ``path`` is a filesystem root.
    """
    target = _existing(path)
    _not_a_root(target, "deleted")
    if _is_link(target):
        try:
            target.unlink()
        except OSError:
            target.rmdir()
        return {"path": str(target), "was_dir": False, "was_link": True}
    was_dir = target.is_dir()
    if was_dir:
        shutil.rmtree(target)
    else:
        target.unlink()
    return {"path": str(target), "was_dir": was_dir, "was_link": False}


@ovpc.profile(name="content.copy_entry", category="isaacsim.application.host", modes=ovpc.InstrumentationMode.NVTX)
def copy_entry(source: str, destination: str, name: str | None = None) -> dict[str, Any]:
    """Copy an entry into a directory.

    Args:
        source: Existing entry.
        destination: Existing directory.
        name: Name of the copy; defaults to the source's name.

    Returns:
        ``{"path"}`` of the copy.

    Raises:
        FileNotFoundError: If ``source`` or ``destination`` does not exist.
        NotADirectoryError: If ``destination`` is not a directory.
        FileExistsError: If the target entry already exists.
        ValueError: If ``name`` is not a usable name, the target is inside ``source``, or ``source`` is a link.
    """
    origin = _existing(source)
    target = _existing_directory(destination) / (_validated_name(name) if name is not None else origin.name)
    _not_into_itself(origin, target)
    _free(target)
    if _is_link(origin):
        raise ValueError(f"{origin} is a link; copying it would copy what it points at")
    if origin.is_dir():
        shutil.copytree(origin, target, symlinks=True)
    else:
        shutil.copy2(origin, target)
    return {"path": str(target)}


@ovpc.profile(name="content.move_entry", category="isaacsim.application.host", modes=ovpc.InstrumentationMode.NVTX)
def move_entry(source: str, destination: str) -> dict[str, Any]:
    """Move an entry into a directory.

    Args:
        source: Existing entry.
        destination: Existing directory.

    Returns:
        ``{"path"}`` of the moved entry.

    Raises:
        FileNotFoundError: If ``source`` or ``destination`` does not exist.
        NotADirectoryError: If ``destination`` is not a directory.
        FileExistsError: If the target entry already exists.
        ValueError: If ``source`` is a filesystem root, the target is inside ``source``, or ``source`` is a link
            that cannot be renamed to the destination's volume.
    """
    origin = _existing(source)
    _not_a_root(origin, "moved")
    target = _existing_directory(destination) / origin.name
    _not_into_itself(origin, target)
    _free(target)
    if _is_link(origin):
        try:
            os.rename(origin, target)
        except OSError as error:
            raise ValueError(f"{origin} is a link and cannot be moved to another volume") from error
        return {"path": str(target)}
    shutil.move(str(origin), str(target))
    return {"path": str(target)}
