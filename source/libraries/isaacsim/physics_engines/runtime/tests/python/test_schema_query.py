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

"""Validate applied API schema checks and prim range counts on an OVStage stage through the Python bindings."""

from __future__ import annotations

import ctypes
from collections.abc import Iterator

import pytest
from isaacsim.physics_engines.runtime import count_applied_schemas_in_prim_range, have_applied_schemas, setup

_SCENE = """#usda 1.0
def Xform "World"
{
    def Xform "Robot" (prepend apiSchemas = ["IsaacRobotAPI"])
    {
        def Xform "Base" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {}
    }
    def Xform "Robot_1" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {}
    def Xform "Body_0" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysxContactReportAPI"]) {}
    def Xform "Body_1" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
}
"""


@pytest.fixture(scope="module")
def stage_address() -> Iterator[int]:
    """Yield the native address of a populated OVStage stage."""
    setup()
    import ovstage

    with ovstage.Stage("physics-engines-schema-query") as stage:
        # The rendering domain records every prim's path and applied schemas, which the stage queries read.
        ovstage.population.open_usd_from_string(stage, _SCENE, ordinal=1, domains=ovstage.PopulationDomain.RENDERING)
        yield ctypes.cast(stage._inst, ctypes.c_void_p).value


def test_reports_one_bool_per_prim_path(stage_address: int) -> None:
    """Verify that each prim path gets its own result, true only when the prim has every schema applied."""
    import warp as wp

    results = have_applied_schemas(
        stage_address,
        ["/World/Body_0", "/World/Body_1", "/World/Body_0"],
        ["PhysicsRigidBodyAPI", "PhysxContactReportAPI"],
    )
    assert isinstance(results, wp.array)
    assert results.dtype == wp.bool
    assert results.device.is_cpu
    assert results.numpy().tolist() == [True, False, True]


def test_missing_prim_is_false(stage_address: int) -> None:
    """Verify that a missing prim is false, and that no schemas report whether each prim exists."""
    paths = ["/World/Robot", "/World/Missing"]
    assert have_applied_schemas(stage_address, paths, ["IsaacRobotAPI"]).numpy().tolist() == [True, False]
    assert have_applied_schemas(stage_address, paths, []).numpy().tolist() == [True, False]


def test_no_paths_give_an_empty_array(stage_address: int) -> None:
    """Verify that no paths give an empty bool array."""
    results = have_applied_schemas(stage_address, [], ["IsaacRobotAPI"])
    assert results.shape == (0,)


def test_invalid_input_is_rejected(stage_address: int) -> None:
    """Verify that a null stage and an empty schema name raise."""
    with pytest.raises(ValueError):
        have_applied_schemas(0, ["/World/Robot"], ["IsaacRobotAPI"])
    with pytest.raises(ValueError, match="schema name"):
        have_applied_schemas(stage_address, ["/World/Robot"], [""])


def test_counts_matching_prims_per_prim_range(stage_address: int) -> None:
    """Verify that each count includes the prim itself and excludes prims that only share a path prefix."""
    import warp as wp

    counts = count_applied_schemas_in_prim_range(
        stage_address,
        ["/World/Robot", "/World/Robot/Base", "/World/Robot_1", "/World", "/", "/World/Body_0", "/World/Missing", ""],
        ["PhysicsArticulationRootAPI"],
    )
    assert isinstance(counts, wp.array)
    assert counts.dtype == wp.int64
    assert counts.device.is_cpu
    assert counts.numpy().tolist() == [1, 1, 1, 2, 2, 0, 0, 0]


def test_prim_range_count_without_schemas_counts_every_prim(stage_address: int) -> None:
    """Verify that no schemas count the prim and every descendant."""
    assert count_applied_schemas_in_prim_range(stage_address, ["/World/Robot"], []).numpy().tolist() == [2]


def test_prim_range_count_of_no_paths_is_empty(stage_address: int) -> None:
    """Verify that no paths give an empty int64 array."""
    counts = count_applied_schemas_in_prim_range(stage_address, [], ["PhysicsArticulationRootAPI"])
    assert counts.shape == (0,)


def test_prim_range_count_rejects_invalid_input(stage_address: int) -> None:
    """Verify that a null stage and an empty schema name raise."""
    with pytest.raises(ValueError, match="stage"):
        count_applied_schemas_in_prim_range(0, ["/World"], ["PhysicsArticulationRootAPI"])
    with pytest.raises(ValueError, match="schema name"):
        count_applied_schemas_in_prim_range(stage_address, ["/World"], [""])
