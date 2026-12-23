# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check the public simulation namespace and shared native type identity."""

import isaacsim.common.exceptions as exceptions
import isaacsim.common.interfaces as interfaces
import isaacsim.simulation as simulation
import pytest


@pytest.mark.parametrize(
    "name",
    (
        "Cadence",
        "IParticipant",
        "IViewParticipant",
        "ParticipantActivation",
        "Period",
        "RationalRate",
        "SimulationState",
        "SimulationTiming",
        "SimulationViewContext",
    ),
)
def test_shared_contracts_have_one_native_registration(name: str) -> None:
    assert getattr(simulation, name) is getattr(interfaces, name)
    assert name in simulation.__all__


def test_python_participant_uses_the_shared_view_participant_contract() -> None:
    assert issubclass(simulation.PythonParticipant, interfaces.IViewParticipant)
    participant = simulation.PythonParticipant(lambda view: iter(()), rate=simulation.RationalRate(30))
    assert isinstance(participant, interfaces.IParticipant)
    assert participant.get_next_activation_time() == 0
    participant.close()


def test_public_namespace_is_exactly_the_documented_names() -> None:
    expected = [
        "Cadence",
        "FrameClock",
        "IParticipant",
        "IViewParticipant",
        "ParticipantActivation",
        "Period",
        "PythonParticipant",
        "RationalRate",
        "Simulation",
        "SimulationState",
        "SimulationTiming",
        "SimulationView",
        "SimulationViewContext",
        "StatusCode",
        "StatusError",
        "make_simulation",
    ]
    assert sorted(simulation.__all__) == expected
    for name in expected:
        assert hasattr(simulation, name), name


def test_status_types_are_the_shared_exceptions() -> None:
    assert issubclass(simulation.StatusError, exceptions.IsaacSimException)
    assert simulation.StatusError is exceptions.StatusError
    assert simulation.StatusCode is exceptions.StatusCode
