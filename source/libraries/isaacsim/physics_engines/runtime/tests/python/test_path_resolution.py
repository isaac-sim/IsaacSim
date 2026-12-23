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

"""Validate prim-path resolution on an OVStage stage through the Python bindings."""

from __future__ import annotations

import ctypes
from collections.abc import Iterator

import pytest
from isaacsim.physics_engines.runtime import resolve_paths, setup

_SCENE = """#usda 1.0
def Xform "World"
{
    def Xform "Robot_0" {}
    def Xform "Robot_1" {}
    def Xform "Body_0" {}
    def Xform "Body_10"
    {
        def Xform "Robot_0" {}
    }
}
"""


@pytest.fixture(scope="module")
def stage_address() -> Iterator[int]:
    """Yield the native address of a populated OVStage stage."""
    setup()
    import ovstage

    with ovstage.Stage("physics-engines-path-resolution") as stage:
        # Path resolution reads only prim paths, which the rendering domain populates for every prim.
        ovstage.population.open_usd_from_string(stage, _SCENE, ordinal=1, domains=ovstage.PopulationDomain.RENDERING)
        yield ctypes.cast(stage._inst, ctypes.c_void_p).value


def test_valid_prim_path_is_existing_or_nonexistent(stage_address: int) -> None:
    """Verify that a valid prim path selects its prim or is reported as non-existing."""
    assert resolve_paths(stage_address, "/World/Robot_0") == (["/World/Robot_0"], [])
    assert resolve_paths(stage_address, "/World/Missing") == ([], ["/World/Missing"])
    assert resolve_paths(stage_address, "/") == (["/"], [])


def test_regular_expression_matches_whole_names_at_its_depth(stage_address: int) -> None:
    """Verify that each segment fully matches one prim name at its depth."""
    assert resolve_paths(stage_address, "/World/Robot_.*") == (["/World/Robot_0", "/World/Robot_1"], [])
    assert resolve_paths(stage_address, "/World/Body_[0-9]") == (["/World/Body_0"], [])
    assert resolve_paths(stage_address, "/World/Body_.*/Robot_0") == (["/World/Body_10/Robot_0"], [])
    assert resolve_paths(stage_address, "/Wor.*") == (["/World"], [])


def test_matches_follow_input_order_with_repeats(stage_address: int) -> None:
    """Verify that the matches of each input are listed in input order, repeating shared prims."""
    resolved = resolve_paths(stage_address, ["/World/Robot_1", "/World/Robot_.*"])
    assert resolved == (["/World/Robot_1", "/World/Robot_0", "/World/Robot_1"], [])


def test_mixed_paths_raise_unless_disabled(stage_address: int) -> None:
    """Verify that mixed or unmatched inputs raise unless ``raise_on_mixed_paths`` is false."""
    paths = ["/World/Robot_0", "/World/Missing", "/World/None_.*"]
    with pytest.raises(RuntimeError, match="both existing and non-existing"):
        resolve_paths(stage_address, paths)
    with pytest.raises(RuntimeError, match="Specified paths are invalid"):
        resolve_paths(stage_address, [])
    assert resolve_paths(stage_address, paths, raise_on_mixed_paths=False) == (["/World/Robot_0"], ["/World/Missing"])


def test_invalid_input_is_rejected(stage_address: int) -> None:
    """Verify that an invalid segment expression and a null stage raise instead of matching nothing."""
    with pytest.raises(ValueError, match="Invalid regular expression"):
        resolve_paths(stage_address, "/World/Robot_(")
    with pytest.raises(ValueError):
        resolve_paths(0, "/World")
