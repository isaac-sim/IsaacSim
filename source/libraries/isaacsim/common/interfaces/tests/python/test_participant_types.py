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

"""Test the orchestration scheduling type bindings."""

from __future__ import annotations

import pytest
from isaacsim.common.interfaces import (
    IData,
    IParticipant,
    ISimulationView,
    IViewParticipant,
    ParticipantActivation,
    RationalRate,
    SimulationState,
    SimulationViewContext,
)


def test_context_preserves_configuration() -> None:
    """Verify the context preserves identity, rate, and latency using an exact rate."""
    context = SimulationViewContext("brain", rate=RationalRate(60_000, 1001), latency=100)
    assert context.identity == "brain"
    assert (context.rate.numerator, context.rate.denominator) == (60_000, 1001)
    assert context.latency == 100


def test_context_accepts_converted_fractional_rates() -> None:
    """Converted frequencies use the same exact rate field and can be reassigned."""
    context = SimulationViewContext("brain", rate=RationalRate.from_hz(12.34))
    assert context.rate == RationalRate(617, 50)
    context.rate = RationalRate.from_hz(29.97)
    assert context.rate == RationalRate(2997, 100)


def test_context_defaults_to_a_reactive_view() -> None:
    """Verify a context without a rate or latency describes a reactive view."""
    context = SimulationViewContext("controller")
    assert context.rate is None
    assert context.latency is None


def test_rational_rate_defaults_and_fields() -> None:
    """Verify the rational rate defaults to 60 Hz and stores an exact fraction."""
    default = RationalRate()
    assert (default.numerator, default.denominator) == (60, 1)
    rate = RationalRate(30_000, 1001)
    assert (rate.numerator, rate.denominator) == (30_000, 1001)


def test_activation_exposes_time_elapsed_and_epoch() -> None:
    """Verify an activation exposes its time, the elapsed nanoseconds, and its timeline epoch."""
    activation = ParticipantActivation(100, elapsed=25)
    assert activation.time == 100
    assert activation.elapsed == 25
    assert activation.publishes_output
    assert not ParticipantActivation(100, publishes_output=False).publishes_output
    assert ParticipantActivation(5).elapsed == 0
    assert ParticipantActivation(5).epoch == 0
    assert ParticipantActivation(5, elapsed=5, epoch=2).epoch == 2


def test_simulation_state_values() -> None:
    """Verify the simulation states keep their wire values."""
    assert SimulationState.UNSPECIFIED.value == 0
    assert SimulationState.PAUSED.value == 5


def test_view_participant_subclass_is_callable_from_python() -> None:
    """Verify a Python participant subclass can be constructed and called directly."""

    class Counter(IViewParticipant):
        """Count activations."""

        def __init__(self) -> None:
            super().__init__()
            self.count = 0

        def initialize(self, view: ISimulationView) -> None:
            """Keep the participant's view.

            Args:
                view: Activation-scoped simulation view.
            """
            self.view = view

        def get_next_activation_time(self) -> int:
            """Return the next activation time.

            Returns:
                Next activation time in nanoseconds.
            """
            return self.count * 10

        def execute(self, activation: ParticipantActivation) -> bool:
            """Count one activation.

            Args:
                activation: Timing of the activation.

            Returns:
                Whether the activation reports output.
            """
            self.count += 1
            return True

        def close(self) -> None:
            """Release resources."""

    counter = Counter()
    # A view participant is an IParticipant; the base has no constructor because it only marks a schedule.
    assert isinstance(counter, IParticipant)
    with pytest.raises(TypeError):
        IParticipant()
    assert counter.execute(ParticipantActivation(0))
    assert counter.get_next_activation_time() == 10


def test_simulation_data_is_the_participant_data_type() -> None:
    """Verify IData exposes read and write, and cannot be constructed directly."""
    assert callable(IData.read)
    assert callable(IData.write)
    with pytest.raises(TypeError):
        IData()


def test_native_callback_preserves_python_owned_thread_state() -> None:
    """Calling a native virtual from a Python thread must not replace or release its state."""
    import threading
    import weakref
    from concurrent.futures import ThreadPoolExecutor

    local = threading.local()
    observations = []
    finalized = []

    class Token:
        pass

    class Participant(IViewParticipant):
        def close(self) -> None:
            observations.append((threading.get_ident(), weakref.ref(local.token)))

    participant = Participant()

    def run() -> None:
        local.token = Token()
        weakref.finalize(local.token, lambda: finalized.append(threading.get_ident()))
        for _ in range(3):
            # The common base dispatches the virtual through the C++ trampoline with the GIL released.
            IParticipant.close(participant)
            assert local.token is observations[-1][1]()
        assert not finalized

    with ThreadPoolExecutor(max_workers=1) as executor:
        executor.submit(run).result(timeout=5)
        assert not finalized
    assert len(observations) == 3
    assert len({identity for identity, _ in observations}) == 1
    assert finalized == [observations[0][0]]
    assert all(token() is None for _, token in observations)
