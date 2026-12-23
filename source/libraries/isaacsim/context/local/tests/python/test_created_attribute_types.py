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

"""Attributes that a write creates during a run, with no engine, take the type the prims' schemas declare."""

from __future__ import annotations

import threading
from collections.abc import Iterator
from contextlib import contextmanager
from typing import Any

import numpy as np
import pytest
from isaacsim.context.local import LocalContext, StatusCode, StatusError
from isaacsim.simulation import RationalRate, SimulationViewContext, make_simulation
from isaacsim_test import SIMULATION_STAGE_HEADER

# Two unauthored bodies and two cubes without a display color, which a write creates; a third cube, whose display
# color a test stores as `float[]`, not the declared `color3f[]`; and a dome light without a guide radius, declared
# `float`; and two robots whose changelog and version, strings Isaac's schemas declare, population stores as ids.
_SCENE = SIMULATION_STAGE_HEADER + """def Xform "BodyA" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
{
}
def Xform "BodyB" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
{
}
def Cube "CubeA"
{
}
def Cube "CubeB"
{
}
def Cube "Stored"
{
}
def DomeLight "Dome"
{
}
def Xform "Robot" (prepend apiSchemas = ["IsaacRobotAPI"])
{
    string[] isaac:changelog = ["a", "bb"]
    string isaac:version = "1"
}
def Xform "RobotB" (prepend apiSchemas = ["IsaacRobotAPI"])
{
    string isaac:version = "2"
}
"""
_RATE = RationalRate(100)
_TICK_NS = 10_000_000


@contextmanager
def _paused(stored_color: bool = False) -> Iterator[tuple[LocalContext, Any]]:
    """Open the scene, with no engine, and step it once, so the run takes stage writes as input.

    Args:
        stored_color: Whether ``/Stored`` stores its display color as ``float[]`` before the run starts.

    Yields:
        The context, and its simulation.
    """
    context = LocalContext()
    context.create_from_string(_SCENE)
    context.finalize()
    if stored_color:
        context.create_prim_attribute(["/Stored"], "primvars:displayColor", "float[]")
        context.write(["/Stored"], "primvars:displayColor", np.zeros((1, 3), np.float32))
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("holder", position=1)
            holder = simulation.bind_view(SimulationViewContext("holder", rate=_RATE))
            worker = threading.Thread(target=lambda: [None for _ in iter(holder.step, False)])
            worker.start()
            try:
                simulation.step(_TICK_NS)
                yield context, simulation
            finally:
                simulation.stop()
                worker.join(timeout=30)
            assert not worker.is_alive(), "the holder did not end with the run"
    finally:
        context.close()


def _type_name(context: LocalContext, paths: list[str], attribute: str) -> str:
    """The type a table names for an attribute of the prims."""
    return context.read_attributes(paths, [attribute]).columns[0].type_name


def test_a_column_stored_with_another_type_keeps_the_other_columns_declared_types() -> None:
    """A display color stored as `float[]` is written as given, and the batch's new columns take their declared types.

    The color's declared type is `color3f[]`, which its prim does not store, so the batch does not name it; named, it
    would make the run refuse the batch, which would then be written as given. New velocities of two bodies and a
    float64 guide radius take their declared `vector3f` and `float`, as a write of each alone does.
    """
    velocities = np.array([[0.0, 0.0, 2.0], [1.0, 0.0, 0.0]])
    with _paused(stored_color=True) as (context, simulation):
        assert _type_name(context, ["/Stored"], "primvars:displayColor") == "float_array"
        context.write_batch(
            [
                (["/Stored"], "primvars:displayColor", np.array([[0.0, 1.0, 0.0]], np.float32)),
                (["/BodyA", "/BodyB"], "physics:velocity", velocities),
                (["/Dome"], "guideRadius", np.array([[2.0]])),
            ]
        )
        simulation.step(_TICK_NS)
        np.testing.assert_array_equal(context.read(["/Stored"], "primvars:displayColor").numpy().ravel(), [0, 1, 0])
        assert _type_name(context, ["/Stored"], "primvars:displayColor") == "float_array"
        read = context.read(["/BodyA", "/BodyB"], "physics:velocity").numpy()
        assert (read.dtype, read.shape) == (np.float32, (2, 3)), (read.dtype, read.shape)
        np.testing.assert_array_equal(read, velocities.astype(np.float32))
        radius = context.read(["/Dome"], "guideRadius").numpy()
        assert radius.dtype == np.float32, radius.dtype
        assert _type_name(context, ["/Dome"], "guideRadius") == "float"


def test_a_batch_creates_display_colors_of_several_prims_with_the_declared_type() -> None:
    """A batch's display colors of two cubes create `color3f[]`, as single writes of them do."""
    colors = np.array([[[0.0, 1.0, 0.0]], [[1.0, 0.0, 0.0]]], np.float32)
    with _paused() as (context, simulation):
        context.write_batch(
            [
                (["/CubeA", "/CubeB"], "primvars:displayColor", colors),
                (["/Dome"], "guideRadius", np.array([[2.0]])),
            ]
        )
        simulation.step(_TICK_NS)
        np.testing.assert_array_equal(context.read(["/CubeA", "/CubeB"], "primvars:displayColor").numpy(), colors)
        assert _type_name(context, ["/CubeA", "/CubeB"], "primvars:displayColor") == "color3f_array"


def test_a_batch_writes_ids_of_a_declared_string_array_as_stored() -> None:
    """Ids of `isaac:changelog` are written as the stored `uint64[]`, and the batch's other columns keep their types.

    The changelog reads as `string[]`, but its prim stores ids, so the batch does not name the declared type; named, it
    would make the run refuse the batch, which would then be written as given, the guide radius as `double`.
    """
    with _paused() as (context, simulation):
        context.write_batch(
            [
                (["/Robot"], "isaac:changelog", np.zeros((1, 2), np.uint64)),
                (["/Dome"], "guideRadius", np.array([[2.0]])),
            ]
        )
        simulation.step(_TICK_NS)
        assert context.read(["/Robot"], "isaac:changelog") == [["", ""]]
        assert _type_name(context, ["/Dome"], "guideRadius") == "float"


def test_one_id_for_two_declared_strings_during_a_run_is_refused_as_stored_numbers_are() -> None:
    """Ids of `isaac:version` need one row per prim during a run, as numbers do: one id is not broadcast to two."""
    with _paused() as (context, simulation):
        with pytest.raises(StatusError) as refused:
            context.write(["/Robot", "/RobotB"], "isaac:version", np.zeros(1, np.uint64))
        assert refused.value.code == StatusCode.INVALID_ARGUMENT
        assert "Expected 2 values, got 1" in str(refused.value)
        context.write(["/Robot", "/RobotB"], "isaac:version", np.zeros(2, np.uint64))
        simulation.step(_TICK_NS)
        assert context.read(["/Robot", "/RobotB"], "isaac:version") == ["", ""]
