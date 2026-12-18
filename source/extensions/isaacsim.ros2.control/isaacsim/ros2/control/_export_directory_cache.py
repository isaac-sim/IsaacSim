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

"""Own private temporary directories used by per-prim URDF exports."""

from __future__ import annotations

import os
import shutil
import stat
import tempfile
import threading
import weakref


class _ExportDirectoryCache:
    """Own stable export directories and clear their contents between exports.

    The parent must protect existing entries from replacement by other users,
    as a private directory or correctly configured sticky temporary root does.

    Args:
        parent: Parent for private temporary directories. ``None`` uses the system temporary root.
    """

    def __init__(self, *, parent: str | None = None) -> None:
        self._parent = parent
        self._pid = os.getpid()
        self._entries: dict[str, tuple[str, tuple[int, int, int]]] = {}
        self._lock = threading.Lock()
        if hasattr(os, "register_at_fork"):
            cache_ref = weakref.ref(self)

            def after_in_child() -> None:
                """Reset a live cache before the child can start additional threads."""
                cache = cache_ref()
                if cache is not None:
                    cache._reset_after_fork()

            os.register_at_fork(after_in_child=after_in_child)

    @staticmethod
    def _is_owned(path: str, identity: tuple[int, int, int]) -> bool:
        """Check retained directory identity without following a replacement symlink.

        Args:
            path: Directory path to check.
            identity: Retained device, inode, and owner identifiers.

        Returns:
            Whether the path is a directory with the retained identity and private POSIX permissions.
        """
        try:
            info = os.lstat(path)
        except FileNotFoundError:
            return False
        return (
            stat.S_ISDIR(info.st_mode)
            and (info.st_dev, info.st_ino, info.st_uid) == identity
            and (os.name != "posix" or stat.S_IMODE(info.st_mode) & 0o077 == 0)
        )

    def reset(self, prim_path: str) -> str:
        """Return an empty, owned directory for the prim.

        Paths remain stable while the cached directory exists. A directory
        removed by external cleanup is replaced with a fresh private directory.

        Args:
            prim_path: Cache key identifying the exported prim.

        Returns:
            Private directory path, ready for export.

        Raises:
            RuntimeError: If a cached path was replaced or its ownership changed.
            OSError: If directory creation or clearing fails.
        """
        if self._pid != os.getpid():
            raise RuntimeError("Refusing to reuse URDF export state inherited through an unsupported fork")
        with self._lock:
            entry = self._entries.get(prim_path)
            if entry is not None and not self._is_owned(*entry):
                if os.path.lexists(entry[0]):
                    raise RuntimeError("Refusing to reuse a replaced or non-private URDF export directory")
                del self._entries[prim_path]
                entry = None
            if entry is None:
                path = tempfile.mkdtemp(prefix="ros2_control_urdf_", dir=self._parent)
                info = os.lstat(path)
                self._entries[prim_path] = (path, (info.st_dev, info.st_ino, info.st_uid))
                return path
            path = entry[0]
            with os.scandir(path) as children:
                for child in children:
                    if child.is_dir(follow_symlinks=False):
                        shutil.rmtree(child.path)
                    else:
                        os.unlink(child.path)
            return path

    def close(self) -> None:
        """Remove directories whose filesystem identity and private ownership remain valid.

        Raises:
            OSError: If an owned directory cannot be removed. Failed entries remain available for a retry.
        """
        if self._pid != os.getpid():
            return
        errors: list[OSError] = []
        with self._lock:
            for key, entry in list(self._entries.items()):
                try:
                    if self._is_owned(*entry):
                        shutil.rmtree(entry[0])
                except OSError as exc:
                    errors.append(exc)
                else:
                    del self._entries[key]
        if errors:
            raise errors[0]

    def _reset_after_fork(self) -> None:
        """Start independent ownership state while the child still has one thread."""
        self._entries = {}
        # A fork can copy a locked mutex; replace `self._lock` before child use.
        self._lock = threading.Lock()
        self._pid = os.getpid()
