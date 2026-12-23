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

"""Test that the deprecated wrappers operate on the current stage of the deprecated stage utilities."""

from collections.abc import Iterator

import isaacsim.core.experimental.utils.impl.stage as stage_impl
import isaacsim.core.experimental.utils.stage as stage_utils
import pytest
from isaacsim.core.experimental.objects import Cube
from isaacsim.core.experimental.prims import Prim, XformPrim
from isaacsim.core.experimental.utils.impl.stage import _get_simulation_context
from pxr import Usd, UsdUtils


@pytest.fixture
def stage() -> Iterator[Usd.Stage]:
    """Create an in-memory OpenUSD stage and register it as the process default stage.

    Yields:
        The stage, unregistered and removed from the stage cache after the test.
    """
    stage = Usd.Stage.CreateInMemory()
    stage_id = stage_utils.set_default_stage(stage)
    try:
        yield stage
    finally:
        stage_utils.set_default_stage_id(None)
        # Erase by id: a test may already have removed the stage, which the cache kept alive.
        UsdUtils.StageCache.Get().Erase(Usd.StageCache.Id.FromLongInt(stage_id))


@pytest.fixture
def other_stage() -> Iterator[Usd.Stage]:
    """Create an in-memory OpenUSD stage that is not registered as the process default stage.

    Yields:
        The stage, removed from the stage cache after the test.
    """
    stage = Usd.Stage.CreateInMemory()
    try:
        yield stage
    finally:
        UsdUtils.StageCache.Get().Erase(stage)


def test_wrappers_use_the_default_stage(stage: Usd.Stage) -> None:
    """Create and wrap prims on the stage registered as the process default.

    Args:
        stage: Stage used by the test.
    """
    Cube("/World/Cube", sizes=2.0)
    XformPrim("/World/Xform")
    assert stage.GetPrimAtPath("/World/Cube").GetTypeName() == "Cube"
    assert stage.GetPrimAtPath("/World/Xform").GetTypeName() == "Xform"
    assert Prim.resolve_paths("/World/.*") == (["/World/Cube", "/World/Xform"], [])
    assert Cube.are_of_type("/World/Cube").numpy().flatten().tolist() == [True]


def test_wrappers_use_the_use_stage_override(stage: Usd.Stage, other_stage: Usd.Stage) -> None:
    """Create and wrap prims on the stage set via ``use_stage``, ahead of the process default stage.

    Args:
        stage: Stage used by the test, registered as the process default.
        other_stage: Stage set via the context manager.
    """
    with stage_utils.use_stage(other_stage):
        cubes = Cube("/World/Cube", sizes=2.0)
        assert Prim.resolve_paths("/World/Cube") == (["/World/Cube"], [])
        assert Cube.are_of_type("/World/Cube").numpy().flatten().tolist() == [True]
    assert other_stage.GetPrimAtPath("/World/Cube").IsValid()
    assert not stage.GetPrimAtPath("/World/Cube").IsValid()
    assert Prim.resolve_paths("/World/Cube", raise_on_mixed_paths=False) == ([], ["/World/Cube"])
    # A wrapper keeps operating on the stage it was constructed on.
    cubes.set_sizes(3.0)
    assert other_stage.GetPrimAtPath("/World/Cube").GetAttribute("size").Get() == 3.0


def test_the_context_is_reused_for_the_same_stage(stage: Usd.Stage, other_stage: Usd.Stage) -> None:
    """Reuse one context per stage, and attach a new one for a different stage.

    Args:
        stage: Stage used by the test, registered as the process default.
        other_stage: Stage set via the context manager.
    """
    context = _get_simulation_context()
    assert _get_simulation_context() is context
    assert context.stage_id == stage_utils.get_stage_id(stage)
    with stage_utils.use_stage(other_stage):
        other_context = _get_simulation_context()
    assert other_context is not context
    assert other_context.stage_id == stage_utils.get_stage_id(other_stage)
    assert _get_simulation_context() is context


def test_the_context_follows_a_replaced_default_stage(stage: Usd.Stage) -> None:
    """Attach a new context when the default stage is closed and replaced.

    Args:
        stage: Stage used by the test, registered as the process default.
    """
    context = _get_simulation_context()
    stage_id = context.stage_id
    UsdUtils.StageCache.Get().Erase(stage)
    replacement = Usd.Stage.CreateInMemory()
    try:
        stage_utils.set_default_stage(replacement)
        replacement_context = _get_simulation_context()
        assert replacement_context is not context
        assert replacement_context.stage_id == stage_utils.get_stage_id(replacement)
        # The context of the removed stage is released.
        assert stage_id not in stage_impl._simulation_contexts
        XformPrim("/World/Xform")
        assert replacement.GetPrimAtPath("/World/Xform").IsValid()
    finally:
        UsdUtils.StageCache.Get().Erase(replacement)


def test_wrappers_require_a_stage(monkeypatch: pytest.MonkeyPatch) -> None:
    """Raise the deprecated stage utilities' error when no stage is set.

    Args:
        monkeypatch: Pytest fixture that clears the process default stage for the test.
    """
    monkeypatch.setattr(stage_impl, "_default_stage_id", None)
    with pytest.raises(ValueError, match="No stage found"):
        XformPrim("/World/Xform")
    with pytest.raises(ValueError, match="No stage found"):
        Prim.resolve_paths("/World/Xform")
