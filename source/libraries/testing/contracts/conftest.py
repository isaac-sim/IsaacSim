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

"""Every kind of context, in every phase, over the same scene, for the context contract tests.

The cases are a local OpenUSD stage, a local context while it authors and while it simulates, and a remote context
that joins the host from this process, while it authors its own stage and while it simulates. Each case gets the same
prims from :mod:`scene`, and knows how to make a write it took readable: a hosted or joined case steps the host.
"""

from __future__ import annotations

import gc
import threading
from collections.abc import Iterator
from contextlib import ExitStack

import pytest
import scene
from cases import CASE_NAMES, ContextCase
from isaacsim.context.local import make_local_context
from isaacsim.context.remote import make_remote_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import RationalRate, SimulationViewContext, make_simulation
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig, GrpcListener, GrpcListenerConfig

# One host step, as many nanoseconds as one period of the host's participant.
STEP_NS = 10_000_000

# How often a joined context polls the host for its run's state.
_POLL_INTERVAL_NS = 50_000_000


class _Host:
    """A running simulation over a local context's stage, served to this process, with a stepping participant."""

    def __init__(self) -> None:
        with ExitStack() as cleanup:
            self.context = make_local_context()
            self.context.create()
            cleanup.callback(self.context.close)
            scene.author(self.context)
            self.context.finalize()
            self.simulation = make_simulation(self.context.stage_id)
            self.simulation.create()
            cleanup.callback(self.simulation.close)
            self.simulation.attach_participant("producer", position=1)
            rate = RationalRate(1_000_000_000 // STEP_NS)
            self.view = self.simulation.bind_view(SimulationViewContext("producer", rate=rate))
            self.listener = GrpcListener.create(GrpcListenerConfig())
            self.server = SimulationServer.start(
                self.simulation, self.context, SimulationServerConfig("sim", [self.listener])
            )
            cleanup.callback(self.server.shutdown)
            self.worker = threading.Thread(target=self._produce, name="producer")
            self.worker.start()
            cleanup.callback(self.worker.join)
            cleanup.callback(self.simulation.stop)
            # The first step starts the run, so every case that uses the host is in its simulating phase before any
            # test, whichever tests run.
            self.step()
            self._cleanup = cleanup.pop_all()

    def _produce(self) -> None:
        """Step the host's participant until its run ends."""
        while self.view.step():
            pass

    def connect(self) -> GrpcConnection:
        """Return a new connection to the host's server."""
        return GrpcConnection.create(GrpcConnectionConfig(f"127.0.0.1:{self.listener.port}"))

    def step(self) -> None:
        """Run the host one step, which seals the writes it took before it."""
        self.simulation.step(STEP_NS)

    def close(self) -> None:
        """Stop the host's run and release it."""
        self._cleanup.close()


@pytest.fixture(scope="session")
def context_cases() -> Iterator[dict[str, ContextCase]]:
    """Make every context case over the same scene, and release them after the session.

    Yields:
        The cases by name.
    """
    cases: dict[str, ContextCase] = {}
    # Closed in the reverse order of creation, joined contexts before the host they join, each even if another fails.
    with ExitStack() as cleanup:
        cleanup.callback(gc.collect)
        cleanup.callback(cases.clear)

        stage = make_usd_context(Backend.OPENUSD)
        stage.create()
        cleanup.callback(stage.close)
        scene.author(stage)
        cases["usd_openusd"] = ContextCase("usd_openusd", stage)

        authoring = make_local_context()
        authoring.create()
        cleanup.callback(authoring.close)
        scene.author(authoring)
        cases["local_context_authoring"] = ContextCase("local_context_authoring", authoring)

        host = _Host()
        cleanup.callback(host.close)
        cases["local_context_simulating"] = ContextCase("local_context_simulating", host.context, settle=host.step)

        joined_authoring = make_remote_context(host.connect(), "sim", poll_interval_ns=_POLL_INTERVAL_NS)
        joined_authoring.create()
        cleanup.callback(joined_authoring.close)
        scene.author(joined_authoring)
        cases["joined_authoring"] = ContextCase("joined_authoring", joined_authoring)

        joined = make_remote_context(host.connect(), "sim", poll_interval_ns=_POLL_INTERVAL_NS)
        joined.create()
        cleanup.callback(joined.close)
        scene.author(joined)
        joined.finalize()
        cases["joined_simulating"] = ContextCase("joined_simulating", joined, settle=host.step)
        assert tuple(cases) == CASE_NAMES
        yield cases


@pytest.fixture(params=CASE_NAMES)
def case(request: pytest.FixtureRequest, context_cases: dict[str, ContextCase]) -> ContextCase:
    """One context case, for each case name.

    Args:
        request: The fixture request, whose parameter names the case.
        context_cases: Every case.

    Returns:
        The case.
    """
    return context_cases[request.param]
