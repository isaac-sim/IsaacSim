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

"""Register OVStage population descriptions from Python."""

from __future__ import annotations

import gc
import weakref

import pytest

pytest.importorskip("isaacsim.usd.ovstage.bindings._bindings")

import ovstage  # noqa: E402
from isaacsim.usd.ovstage import (  # noqa: E402
    apply_population,
    get_applied_populations,
    register_population,
    unregister_population,
)


class _Sentinel:
    """Object whose lifetime shows how long a registration keeps its native descriptions."""


@pytest.fixture
def tracked_owners(monkeypatch: pytest.MonkeyPatch) -> list[weakref.ref]:
    """Track the native data each registration lowers its descriptions to.

    Args:
        monkeypatch: Fixture that restores ovstage's lowering after the test.

    Returns:
        A weak reference per registration, alive while the registration holds its native data.

    """
    lower = ovstage.population._build_descs
    owners = []

    def tracked(descs):
        array, count, keepalive = lower(descs)
        sentinel = _Sentinel()
        owners.append(weakref.ref(sentinel))
        return array, count, [keepalive, sentinel]

    monkeypatch.setattr(ovstage.population, "_build_descs", tracked)
    return owners


def test_registration_rejects_what_it_cannot_register() -> None:
    """Reject an empty description list, a non-description, and an empty name."""
    with pytest.raises(ValueError):
        register_population("Empty", [])
    with pytest.raises(TypeError):
        register_population("NotADesc", [ovstage.population.Selector()])
    with pytest.raises(ValueError):
        register_population("", ovstage.population.Desc())
    # OVStage rejects a derived column name with whitespace, so registering it would fail every later import.
    population = ovstage.population
    malformed = population.Desc(
        selectors=(
            population.Selector(
                prim_predicate=population.PrimPredicate.all(),
                derived_properties=(population.DerivedProperty("bad name", population.Expression.number(1.0)),),
            ),
        )
    )
    with pytest.raises(ValueError, match="rejects"):
        register_population("Malformed", malformed)
    assert not unregister_population("Empty")
    assert not unregister_population("Malformed")


def test_a_registration_holds_its_native_data_until_replaced_or_removed(tracked_owners: list[weakref.ref]) -> None:
    """Release the previous native data on replacement and the current one on removal."""
    register_population("Owned", ovstage.population.Desc())
    gc.collect()
    first = tracked_owners[0]
    assert first() is not None
    register_population("OWNED", [ovstage.population.Desc(), ovstage.population.Desc()])
    gc.collect()
    second = tracked_owners[1]
    assert first() is None
    assert second() is not None
    assert unregister_population("owned")
    gc.collect()
    assert second() is None
    assert not unregister_population("owned")


def test_applying_to_a_stage_that_is_not_open_fails() -> None:
    """Report a stage identifier that names no open stage, and no applied populations for it."""
    with pytest.raises(ValueError):
        apply_population(-1, "anything")
    assert get_applied_populations(-1) == []
