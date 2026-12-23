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

"""Local orchestration of simulations and their participants over an OVStage stage."""

from __future__ import annotations

import atexit
import threading
import warnings

# Load exceptions before native bindings on Windows, register the shared contract types, and load
# the OVStage runtime before the simulation stage adapter.
from isaacsim.common.exceptions import StatusCode, StatusError  # isort: skip
import isaacsim.usd.ovstage  # noqa: F401  # isort: skip
from isaacsim.common.interfaces import (  # isort: skip
    Cadence,
    IParticipant,
    IViewParticipant,
    ParticipantActivation,
    Period,
    RationalRate,
    SimulationState,
    SimulationTiming,
    SimulationViewContext,
)
from isaacsim.simulation.bindings._bindings import (  # isort: skip
    Simulation,
    SimulationView,
    live_simulations as _live_simulations,
    make_simulation,
    wait_for_pending_teardowns as _wait_for_pending_teardowns,
)

from .frame_clock import FrameClock  # isort: skip
from .python_participant import PythonParticipant  # isort: skip


def _close_live_simulations() -> None:
    """Close every simulation still open at interpreter exit, warning on failures."""
    for simulation in _live_simulations():
        try:
            simulation.close()
        except StatusError as error:
            warnings.warn(f"Simulation close at exit failed: {error}", RuntimeWarning, stacklevel=1)
    _wait_for_pending_teardowns()


# Run before non-daemon threads are joined, so application view workers blocked in step() are
# woken by close() instead of hanging exit. Fall back to atexit if the hook is unavailable.
_register_exit = getattr(threading, "_register_atexit", atexit.register)
_register_exit(_close_live_simulations)


__all__ = [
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
