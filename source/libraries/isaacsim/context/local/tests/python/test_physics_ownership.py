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

"""Test that a simulating local context reports physics failures instead of authoring the stage."""

from collections.abc import Iterator

import isaacsim.physics.registration as registration
import numpy as np
import pytest
import warp as wp
from isaacsim.common.interfaces import Query
from isaacsim.context.local import StatusCode, StatusError, make_local_context
from isaacsim.physics.manager import EntityView, PhysicsManager
from isaacsim_test import SIMULATION_STAGE_HEADER

_ENGINE = "simulation-context-ownership-test"
_PATHS = ["/A", "/B", "/C"]
_writes: list[str] = []


class _RotatedView(EntityView):
    """Rigid-body view whose rows are the selection rotated left by one, with a single and a multi-buffer setter."""

    def __init__(self, selection: list[str]) -> None:
        super().__init__(selection, resolved_prim_paths=selection[1:] + selection[:1])
        self.count = len(selection)
        spec = registration.TensorSpecification(
            dtype=wp.float32, shape_hint=[self.count, 6], device="cpu", has_uniform_rows=True
        )
        self._register_implementation(
            "velocities",
            registration.ImplementationKind.Get,
            lambda indices, out: np.zeros((self.count, 6), np.float32),
            spec,
        )
        self._register_implementation(
            "velocities", registration.ImplementationKind.Set, lambda data, indices: _writes.append("velocities"), spec
        )
        buffers = registration.TensorSpecification(dtype=wp.float32, device="cpu")
        self._register_multi_implementation(
            "pair",
            registration.ImplementationKind.Get,
            lambda indices, out: [np.zeros((self.count, 1), np.float32)],
            buffers,
        )
        self._register_multi_implementation(
            "pair", registration.ImplementationKind.Set, lambda data, indices: _writes.append("pair"), buffers
        )


@pytest.fixture
def engine() -> Iterator[None]:
    """Register a mock engine whose rigid-body views serve every prim, for the duration of a test.

    Yields:
        Control while the mock engine is registered.

    """
    _writes.clear()
    simulation_id = registration.register_simulation(registration.SimulationBackend(), _ENGINE)
    assert PhysicsManager.get_instance().switch_physics_engine(_ENGINE)
    registry = registration.get_registry()
    registry.register_entity(_ENGINE, "rigid-body", lambda selection, options=None: _RotatedView(selection))
    registry.register_entity_type_resolver(_ENGINE, lambda selection: ["rigid-body"])
    yield
    registry.unregister_entity(_ENGINE, "rigid-body")
    registry.unregister_entity_type_resolver(_ENGINE)
    registration.unregister_simulation(simulation_id)


@pytest.mark.parametrize(
    ("attribute", "values", "code"),
    [
        pytest.param("velocities", np.ones((2, 6), np.float32), StatusCode.INVALID_ARGUMENT, id="misfit"),
        pytest.param("pair", (np.ones((3, 1), np.float32),), StatusCode.NOT_SUPPORTED, id="unordered"),
    ],
)
def test_rejected_physics_writes_are_not_authored_on_the_stage(
    engine: None, attribute: str, values: object, code: StatusCode
) -> None:
    """Raise the physics failure of an attribute that physics serves, without falling back to authoring the stage.

    Args:
        engine: Active mock physics engine.
        attribute: Attribute that the engine serves but rejects these values for.
        values: Values the engine rejects.
        code: Status code of the rejection.

    """
    context = make_local_context()
    context.create_from_string(SIMULATION_STAGE_HEADER + 'def Cube "A" {}\ndef Cube "B" {}\ndef Cube "C" {}\n')
    context.finalize()
    try:
        assert context.is_simulating
        with pytest.raises(StatusError) as rejected:
            context.write(_PATHS, attribute, values)
        # Before physics owned the failure, the context retried the write on the stage and reported success.
        assert rejected.value.code == code
        assert not _writes
    finally:
        context.close()


class _RefusingView(EntityView):
    """View that registers a light's ``guideRadius`` getter that the engine does not support."""

    def __init__(self, selection: list[str]) -> None:
        super().__init__(selection)
        self.count = len(selection)
        spec = registration.TensorSpecification(dtype=wp.float32, shape_hint=[self.count, 1], device="cpu")
        spec.supports = False
        self._register_implementation(
            "guideRadius",
            registration.ImplementationKind.Get,
            lambda indices, out: np.zeros((self.count, 1), np.float32),
            spec,
        )


@pytest.fixture
def refusing_engine() -> Iterator[None]:
    """Register a mock engine whose views serve each selection without ``/Unserved``, and do not support reading.

    Yields:
        Control while the mock engine is registered.

    """
    simulation_id = registration.register_simulation(registration.SimulationBackend(), _ENGINE)
    assert PhysicsManager.get_instance().switch_physics_engine(_ENGINE)
    registry = registration.get_registry()
    registry.register_entity(_ENGINE, "rigid-body", lambda selection, options=None: _RefusingView(selection))
    registry.register_entity_type_resolver(
        _ENGINE, lambda selection: [] if "/Unserved" in selection else ["rigid-body"]
    )
    yield
    registry.unregister_entity(_ENGINE, "rigid-body")
    registry.unregister_entity_type_resolver(_ENGINE)
    registration.unregister_simulation(simulation_id)


def test_owned_physics_failure_of_a_prim_keeps_its_schema_fallback_unread(refusing_engine: None) -> None:
    """Fail a read whose schema fallback of a prim physics serves would replace that prim's physics failure.

    Physics serves none of the selection, and the stage stores no ``guideRadius`` of the unauthored lights, so the
    context reads each prim to fill in the schema fallback. Physics serves ``/Served`` and refuses to read it, with
    NOT_SUPPORTED, which is the read's answer for that prim, not the stage's fallback.

    Args:
        refusing_engine: Active mock physics engine.

    """
    context = make_local_context()
    context.create_from_string(SIMULATION_STAGE_HEADER + 'def DomeLight "Served" {}\ndef DomeLight "Unserved" {}\n')
    context.finalize()
    try:
        # Each prim alone, as the per-prim read sees it.
        with pytest.raises(StatusError) as refused:
            context.read(["/Served"], "guideRadius")
        assert refused.value.code == StatusCode.NOT_SUPPORTED
        assert context.read(["/Unserved"], "guideRadius").numpy().ravel().tolist() == [100000.0]
        with pytest.raises(StatusError) as absent:
            context.read(["/Served", "/Unserved"], "guideRadius")
        # The selection's own failure: physics serves none of it, and the stage stores no value.
        assert absent.value.code == StatusCode.INVALID_ARGUMENT
    finally:
        context.close()


def test_a_filter_that_selects_one_prim_still_reads_it_for_its_schema_fallback(refusing_engine: None) -> None:
    """Fail a filtered read of one prim whose physics refusal a schema fallback would replace, as a path read fails.

    Physics serves only explicit paths, so a read through a filter reaches the stage alone, which stores no
    ``guideRadius`` of the light. The prim is then read by its path, which physics serves and refuses, so the read
    keeps its failure rather than taking the stage's fallback.

    Args:
        refusing_engine: Active mock physics engine.

    """
    context = make_local_context()
    context.create_from_string(SIMULATION_STAGE_HEADER + 'def DomeLight "Served" {}\ndef Cube "Other" {}\n')
    context.finalize()
    try:
        lights = Query().in_("usd-prim-type", ["DomeLight"])
        assert list(context.read(lights, "usd-path")) == ["/Served"]
        with pytest.raises(StatusError) as absent:
            context.read(lights, "guideRadius")
        assert absent.value.code == StatusCode.INVALID_ARGUMENT
    finally:
        context.close()
