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

"""The list of declared string names is found in either install layout."""

from __future__ import annotations

from pathlib import Path

import pytest
from isaacsim.usd.ovstage import declared_strings
from isaacsim.usd.ovstage.impl.declared_strings import _find_list


def _write_list(directory: Path) -> Path:
    """Write a one-name list into a ``declared-strings`` directory and return it."""
    listed = directory / "declared-strings" / "declared_strings.txt"
    listed.parent.mkdir(parents=True)
    listed.write_text("isaac:description scalar\n", encoding="utf-8")
    return listed


def test_the_list_is_found_beside_the_bindings_or_in_an_isaacsim_lib(tmp_path: Path) -> None:
    """Windows installs the list beside the package's bindings; other platforms in a root's ``lib``."""
    package, root = tmp_path / "ovstage", tmp_path / "isaacsim"
    beside = _write_list(package / "bindings")
    assert _find_list(package, [tmp_path / "other", root]) == beside
    beside.unlink()
    with pytest.raises(FileNotFoundError, match="declared string list"):
        _find_list(package, [tmp_path / "other", root])
    shared = _write_list(root / "lib")
    assert _find_list(package, [tmp_path / "other", root]) == shared


def test_the_installed_list_names_each_declared_string_with_its_rank() -> None:
    """The installed list, the one this package's reads use, holds scalar and array names."""
    listed = declared_strings()
    assert listed["isaac:description"] is False
    assert listed["isaac:changelog"] is True
    assert "label" not in listed
