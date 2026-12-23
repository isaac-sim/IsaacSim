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

"""Populate engine data into stages imported for a simulation, through registered population descriptions."""

from __future__ import annotations

import gc
import weakref
from collections.abc import Iterator

import numpy as np
import ovstage
import pytest
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.physics.manager import make_physics
from isaacsim.simulation import make_simulation
from isaacsim.usd.ovstage import apply_population, get_applied_populations, register_population, unregister_population
from isaacsim_test import SIMULATION_STAGE_HEADER

_SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "physicsScene"
{
    float physics:gravityMagnitude = 0
}
def Cube "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"])
{
}
def Cube "Other"
{
}
"""


class _Sentinel:
    """Object whose lifetime shows how long a registration keeps its native descriptions."""


def _decoy_desc(value: float) -> ovstage.population.Desc:
    """Return a description that derives ``test:decoy`` on every cube."""
    population = ovstage.population
    return population.Desc(
        selectors=(
            population.Selector(
                prim_predicate=population.PrimPredicate.has_type("Cube"),
                property_predicate=population.PropertyPredicate.none(),
                derived_properties=(
                    population.DerivedProperty(
                        "test:decoy",
                        population.Expression.number(value),
                        dtype=ovstage.numpy_to_dldatatype(np.dtype(np.float32)),
                    ),
                ),
            ),
        )
    )


@pytest.fixture
def decoy(physx_backend: None) -> Iterator[None]:
    """Register a second population beside the OvPhysX one for the duration of a test.

    Args:
        physx_backend: Register OvPhysX before adding the decoy population.

    Yields:
        Control to the test while the population is registered.

    """
    register_population("Decoy", _decoy_desc(3.0))
    try:
        yield
    finally:
        unregister_population("Decoy")


def test_a_python_registration_keeps_its_native_descriptions_alive(monkeypatch: pytest.MonkeyPatch) -> None:
    """Keep the lowered descriptions alive after the caller drops them, and release them on unregistration."""
    lower = ovstage.population._build_descs
    sentinels = []

    def tracked(descs):
        array, count, keepalive = lower(descs)
        sentinels.append(_Sentinel())
        return array, count, [keepalive, sentinels[-1]]

    context = make_usd_context(Backend.OVSTAGE)
    context.create_from_string(_SCENE)
    try:
        # Other engines a previous test registered may be applied too.
        imported = get_applied_populations(context.stage_id)
        # Registered after import, so the stage needs it applied.
        monkeypatch.setattr(ovstage.population, "_build_descs", tracked)
        register_population("Keepalive", _decoy_desc(5.0))
        held = weakref.ref(sentinels.pop())
        try:
            gc.collect()
            # Reuse freed memory, so a dangling description would read garbage.
            churn = [ovstage.population._build_descs(_decoy_desc(-1.0)) for _ in range(64)]
            del churn
            assert held() is not None
            assert apply_population(context.stage_id, "KEEPALIVE")
            assert get_applied_populations(context.stage_id) == [*imported, "keepalive"]
            np.testing.assert_array_equal(context.read(["/Body", "/Other"], "test:decoy").numpy().ravel(), [5.0, 5.0])
            assert not apply_population(context.stage_id, "keepalive")
        finally:
            assert unregister_population("keepalive")
    finally:
        context.close()
    gc.collect()
    assert held() is None


@pytest.mark.usefixtures("decoy")
def test_engines_registered_before_import_are_populated_at_import() -> None:
    """Populate every registered engine at import, so starting the configured engine populates nothing again."""
    context = make_usd_context(Backend.OVSTAGE)
    context.create_from_string(_SCENE)
    try:
        imported = get_applied_populations(context.stage_id)
        assert imported[-1] == "decoy" and "physx" in imported
        # Unit-scaled from the schema fallback: 5e-5 * (10 / metersPerUnit) ** 2.
        sleep = context.read(["/Body"], "physxRigidBody:sleepThreshold").numpy().ravel()
        np.testing.assert_allclose(sleep, [5e-3], rtol=1e-5)
        np.testing.assert_array_equal(context.read(["/Body"], "test:decoy").numpy().ravel(), [3.0])
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(1)
            assert get_applied_populations(context.stage_id) == imported
            simulation.close()
    finally:
        context.close()


def test_applying_an_unregistered_population_raises() -> None:
    """Report a population nothing registered, and do nothing on a stage created empty."""
    context = make_usd_context(Backend.OVSTAGE)
    context.create_from_string(_SCENE)
    try:
        with pytest.raises(ValueError):
            apply_population(context.stage_id, "unregistered")
    finally:
        context.close()
    empty = make_usd_context(Backend.OVSTAGE)
    empty.create()
    try:
        assert not apply_population(empty.stage_id, "unregistered")
    finally:
        empty.close()
