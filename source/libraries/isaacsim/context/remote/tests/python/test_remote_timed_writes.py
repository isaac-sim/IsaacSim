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

"""A remote client has no participant identity, so its write at a time is refused in every state of the host's run.

The host's server refuses such a write too (its C++ tests send the requests directly), as omniverse-simulation's
outside-in endpoint does; writes without a time keep their route.
"""

from __future__ import annotations

import threading

import numpy as np
import pytest
from isaacsim.context.local import LocalContext
from isaacsim.context.remote import StatusCode, StatusError, make_remote_context
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import RationalRate, SimulationState, SimulationViewContext, make_simulation
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig, GrpcListener, GrpcListenerConfig
from isaacsim_test import SIMULATION_STAGE_HEADER

_TICK_NS = 10_000_000
_RATE = RationalRate(100)
_PRIMS = ("A", "B", "C", "D", "E", "F")
_SCENE = SIMULATION_STAGE_HEADER + "".join(
    f'def Xform "{name}"\n{{\n    double size = 1\n    double weight = 1\n}}\n' for name in _PRIMS
)


def _refuse_all(client, time: int) -> None:
    """Refuse a write and a batch at a time, of stage attributes on /A and /B."""
    calls = (
        lambda: client.write("/A", "size", np.array([7.0]), time=time),
        lambda: client.write_batch([(["/A"], "size", np.array([7.0])), (["/B"], "weight", np.array([7.0]))], time=time),
    )
    for call in calls:
        with pytest.raises(StatusError) as error:
            call()
        assert error.value.code == StatusCode.INVALID_ARGUMENT, error.value
        assert "sets no simulation time" in str(error.value)


@pytest.mark.parametrize("companion", [False, True], ids=["stage-free", "companion"])
def test_a_remote_write_at_a_time_is_refused_in_every_state_of_the_hosts_run(companion: bool) -> None:
    """Refuse a client's writes at a time in every state, also authoring and once closed, with nothing applied.

    Args:
        companion: Whether the client has a companion stage, or is stage-free.
    """
    hosted = LocalContext()
    hosted.create_from_string(_SCENE)
    hosted.finalize()
    hold = threading.Event()
    held = threading.Event()
    hold.set()
    try:
        with make_simulation(hosted.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("holder", position=1)
            holder = simulation.bind_view(SimulationViewContext("holder", rate=_RATE))

            def drive() -> None:
                while holder.step():
                    if not hold.is_set():
                        held.set()
                        hold.wait(timeout=60)

            worker = threading.Thread(target=drive)
            worker.start()
            listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
            server = SimulationServer.start(simulation, hosted, SimulationServerConfig("sim", [listener]))
            connection = GrpcConnection.create(GrpcConnectionConfig(f"127.0.0.1:{listener.port}"))
            if companion:
                client = make_remote_context(connection, "sim")
                client.create_from_string(_SCENE)
                # Also while it authors its own stage, before anything reaches the host.
                _refuse_all(client, 0)
                client.finalize()
            else:
                client = make_remote_context(connection, "sim", stage_free=True)
            closed = False
            try:
                # Before the first start, at time zero.
                _refuse_all(client, 0)
                simulation.step(_TICK_NS)
                # Paused, at the next open input time.
                _refuse_all(client, simulation.inspect_timing().next_input_time)
                # Running, while an activation is held open.
                hold.clear()
                simulation.play()
                assert held.wait(timeout=60)
                _refuse_all(client, simulation.current_time + _TICK_NS)
                # A write without a time keeps its route: the run's next input.
                client.write("/C", "size", np.array([3.0]))
                hold.set()
                simulation.pause()
                simulation.wait_until_paused()
                assert simulation.state == SimulationState.PAUSED
                simulation.step(5 * _TICK_NS)
                for path, name in (("/A", "size"), ("/B", "weight")):
                    assert hosted.read(path, name).numpy().ravel().tolist() == [1.0], (path, name)
                assert hosted.read("/C", "size").numpy().ravel().tolist() == [3.0]
                # Stopped, with the simulation still open.
                simulation.stop()
                _refuse_all(client, simulation.current_time + _TICK_NS)
                # A time is refused first, also once the client is closed.
                client.close()
                closed = True
                _refuse_all(client, 0)
            finally:
                if not closed:
                    client.close()
                hold.set()
                simulation.stop()
                worker.join(timeout=30)
                server.shutdown()
            assert not worker.is_alive()
    finally:
        hosted.close()
