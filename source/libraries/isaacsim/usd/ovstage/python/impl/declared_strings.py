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

"""The string attribute names that Isaac's schemas declare, from the list this package's reads use."""

from __future__ import annotations

import functools
import types
from collections.abc import Iterable, Mapping
from pathlib import Path

import isaacsim

_LIST = Path("declared-strings", "declared_strings.txt")


def _find_list(package: Path, roots: Iterable[str | Path]) -> Path:
    """Find the installed list: beside the package's bindings, as Windows installs it, or in an ``isaacsim/lib``.

    Args:
        package: Directory of the ``isaacsim.usd.ovstage`` package.
        roots: Directories of the ``isaacsim`` package.

    Returns:
        The list file.

    Raises:
        FileNotFoundError: No candidate directory holds the list.
    """
    candidates = [package / "bindings" / _LIST, *(Path(root, "lib") / _LIST for root in roots)]
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(f"isaacsim.usd.ovstage installed no declared string list: {[str(c) for c in candidates]}")


@functools.cache
def declared_strings() -> Mapping[str, bool]:
    """The string attribute names that Isaac's schemas declare, which this package's reads present as text.

    Returns:
        Each name, and whether the schemas declare it as an array (``string[]``).

    Raises:
        FileNotFoundError: The package installed no list.

    Example:

    .. code-block:: python

        >>> from isaacsim.usd.ovstage import declared_strings
        >>> declared_strings()["isaac:changelog"]
        True
    """
    listed = _find_list(Path(__file__).parent.parent, isaacsim.__path__)
    entries = (line.split() for line in listed.read_text(encoding="utf-8").splitlines() if line.strip())
    return types.MappingProxyType({name: rank == "array" for name, rank in entries})
