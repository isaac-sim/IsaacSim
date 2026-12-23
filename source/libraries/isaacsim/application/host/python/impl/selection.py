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

"""Viewport selection: one set of prim paths, replaced as a whole on every change.

Selection is presentation state. The host stores the set and forwards it to renderers implementing the selection
outline capability; nothing is authored into the stage.
"""

from __future__ import annotations

import threading
from collections.abc import Iterable
from typing import Any

__all__ = ["MAX_PATHS", "MAX_PATH_LENGTH", "Selection", "normalize_paths"]

#: Most paths one selection may hold.
MAX_PATHS = 65536

#: Longest accepted prim path.
MAX_PATH_LENGTH = 4096


def normalize_paths(value: Any) -> list[str]:
    """Validate a requested selection, keeping order and dropping duplicates.

    Args:
        value: A list of absolute prim paths, or None for an empty selection.

    Returns:
        The paths in request order, deduplicated.

    Raises:
        ValueError: Not a list of absolute prim paths, or too many of them.
    """
    if value is None:
        return []
    if isinstance(value, str) or not isinstance(value, Iterable):
        raise ValueError("selection must be a list of prim paths")
    paths = [str(path) for path in value]
    for path in paths:
        if not path.startswith("/"):
            raise ValueError(f"selection needs absolute prim paths; got {path!r}")
        if len(path) > MAX_PATH_LENGTH:
            raise ValueError(f"prim path is longer than {MAX_PATH_LENGTH} characters")
    unique = list(dict.fromkeys(paths))
    if len(unique) > MAX_PATHS:
        raise ValueError(f"selection is limited to {MAX_PATHS} prim paths")
    return unique


class Selection:
    """The current selection. Thread-safe."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._paths: list[str] = []

    @property
    def paths(self) -> list[str]:
        """The selected paths, in selection order."""
        with self._lock:
            return list(self._paths)

    def replace(self, value: Any) -> list[str]:
        """Replace the whole selection.

        Args:
            value: Requested paths; see :func:`isaacsim.application.host.normalize_paths`.

        Returns:
            The normalized selection.

        Raises:
            ValueError: The request is not a valid selection.
        """
        paths = normalize_paths(value)
        with self._lock:
            self._paths = paths
        return list(paths)
