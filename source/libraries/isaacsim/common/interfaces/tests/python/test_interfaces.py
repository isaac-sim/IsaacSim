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

"""Test the Python bindings of the common simulation interfaces."""

import isaacsim.common.interfaces as interfaces
import pytest
from isaacsim.common.interfaces import IContext, IData, IPrim, ISimulation, ISimulationView, IStage


def test_old_interface_names_are_removed() -> None:
    """Verify the renamed interfaces are not exported under their previous names."""
    for name in ("ISimulationData", "ISimulationStage", "ISimulationStructure"):
        assert not hasattr(interfaces, name), name


def test_data_exposes_read_and_write_and_is_abstract() -> None:
    """Verify IData exposes read and write and cannot be constructed directly."""
    assert callable(IData.read)
    assert callable(IData.write)
    with pytest.raises(TypeError):
        IData()


def test_context_is_the_bound_base_of_views_and_not_of_simulations() -> None:
    """Verify IContext declares no operations, is the base of views but not simulations, and is independent of IData."""
    assert not any(hasattr(IContext, name) for name in ("read", "write", "create"))
    assert not issubclass(IData, IContext)
    assert not issubclass(IContext, IData)
    assert not issubclass(IStage, IContext)
    assert issubclass(ISimulationView, IContext)
    assert not issubclass(ISimulation, IContext)
    # A simulation handles the lifecycle only: it has none of the data operations IData binds, which views have.
    data_operations = [name for name in dir(IData) if not name.startswith("_")]
    assert "read_columns" in data_operations
    for name in data_operations:
        assert not hasattr(ISimulation, name), name
        assert hasattr(ISimulationView, name), name
    with pytest.raises(TypeError):
        IContext()


def test_stage_and_prim_are_capability_interfaces_independent_of_data() -> None:
    """Verify IStage and IPrim are separate interfaces that implementations register with."""
    for interface in (IStage, IPrim):
        assert not issubclass(interface, IData)
        assert not issubclass(IData, interface)
        assert not hasattr(interface, "read")
    assert not issubclass(IStage, IPrim)
    assert not hasattr(IStage, "define_prim")
    assert not hasattr(IPrim, "create")


def test_view_exposes_activation_and_prim_operations_without_extending_data() -> None:
    """The common view is a context with data access, activation, and scene-editing capabilities."""
    assert issubclass(ISimulationView, IContext)
    assert issubclass(ISimulationView, IPrim)
    # The view binds its own write, with an added latency, so the data operations must not add a second overload.
    assert len(ISimulationView.write.__nb_signature__) == 1
    assert not issubclass(ISimulationView, IStage)
    for name in ("step", "clone_prim", "remove_prim", "define_prim"):
        assert callable(getattr(ISimulationView, name))
        assert not hasattr(IData, name)
    with pytest.raises(TypeError):
        ISimulationView()


def test_participant_contracts_and_exact_timing_work_without_simulation_host() -> None:
    """Import and use shared scheduling contracts without loading the simulation host."""
    import subprocess
    import sys

    result = subprocess.run(
        [
            sys.executable,
            "-c",
            "\n".join(
                (
                    "import sys",
                    "from isaacsim.common.interfaces import (",
                    "    Cadence, IParticipant, IViewParticipant,",
                    "    ParticipantActivation, Period, RationalRate, SimulationViewContext,",
                    ")",
                    "assert 'isaacsim.simulation' not in sys.modules",
                    "assert issubclass(IViewParticipant, IParticipant)",
                    "rate = RationalRate.from_hz(12.34)",
                    "assert (rate.numerator, rate.denominator) == (617, 50)",
                    "assert Period(RationalRate(60)).time_at(3) == 50_000_000",
                    "cadence = Cadence(rate)",
                    "assert cadence.next_time() == 0",
                    "cadence.accept(0)",
                    "assert cadence.next_time() == Period(rate).time_at(1)",
                    "assert SimulationViewContext('worker', rate=rate).rate == rate",
                    "assert ParticipantActivation(20, 10, 2).elapsed == 10",
                )
            ),
        ],
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stderr


def test_data_signatures_describe_converted_values_and_selections() -> None:
    """Expose input selections and concrete converted values to Python tooling."""
    for name in ("read", "read_with_timestamps", "write"):
        signature = getattr(IData, name).__nb_signature__[0][0]
        assert "Sequence[str]" in signature
        assert "warp.array" in signature
    for name in ("get_prim_property_metadata", "set_prim_property_metadata"):
        signature = getattr(ISimulationView, name).__nb_signature__[0][0]
        assert "Sequence[str]" in signature
        assert "warp.array" in signature
    failure_signature = interfaces.SimulationTiming.failure.fget.__nb_signature__[0][0]
    assert "isaacsim.common.exceptions.StatusError | None" in failure_signature
