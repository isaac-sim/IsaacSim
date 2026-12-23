# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Keep existing remote connections usable as the host adds local participants."""

from __future__ import annotations

import threading
from collections.abc import Generator
from contextlib import ExitStack
from typing import Any

from isaacsim.context.local import make_local_context
from isaacsim.context.remote import make_remote_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import PythonParticipant, RationalRate, SimulationViewContext, make_simulation
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig, GrpcListener, GrpcListenerConfig

_PERIOD = 10_000_000
_WAIT_SECONDS = 10.0
# The host run's (__sp:timeZeroOrdinal, __sp:roleCount), which its scheduler fixes at the first start and keeps through
# growth; frozen from the simulation's own /__sp record of this test's run, as the server maps requests through it.
# The run's time-zero ordinal and role count; the created stage seals its stage metadata at ordinal 1.
_MAPPING = (4, 3)
# The publication time of the local participant's output is its step's time plus this offset, which the run's time
# segments after growth give it; frozen from the host context's reads of this test's run.
_LOCAL_OUTPUT_OFFSET = 2


def test_existing_remote_data_and_participant_survive_local_mapping_growth() -> None:
    """Preserve cached client mapping, timestamps and participant timing across two growth boundaries."""
    times = []
    worker_errors = []
    local_calls = []
    closed = []

    def local_task(data: Any) -> Generator[None, None, None]:
        try:
            while True:
                local_calls.append(True)
                data.write("/Body", "local_value", [float(len(local_calls))])
                yield
        finally:
            closed.append(True)

    with ExitStack() as cleanup:
        stage = make_usd_context(Backend.OVSTAGE)
        stage.create()
        cleanup.callback(stage.close)
        stage.define_prim("/Body", "Xform")
        # The server serves the host's run through the host's context over its stage, closed after the host.
        hosted = make_local_context(stage.stage_id, Backend.OVSTAGE)
        cleanup.callback(hosted.close)
        host = cleanup.enter_context(make_simulation(stage.stage_id))
        host.create()
        host.attach_participant("remote_clock", position=1)
        listener = GrpcListener.create(GrpcListenerConfig())
        rate = RationalRate(100)
        server = SimulationServer.start(
            host,
            hosted,
            SimulationServerConfig("sim", [listener], bind_participant=host.endpoint_binder(rate)),
        )
        cleanup.callback(server.shutdown)
        connection = GrpcConnection.create(GrpcConnectionConfig(f"127.0.0.1:{listener.port}"))
        context = make_remote_context(connection, "sim", poll_interval_ns=50_000_000)
        joined = context.simulation
        joined.create()
        joined.attach_participant("remote_clock", position=1)
        view = joined.bind_view(SimulationViewContext("remote_clock", rate=rate))
        cleanup.callback(joined.close)
        observer_context = make_remote_context(connection, "sim")
        observer = observer_context.simulation
        observer.create()
        cleanup.callback(observer.close)
        # The observer's data goes through a stage-free context on the same connection.
        observed = make_remote_context(connection, "sim", stage_free=True)
        cleanup.callback(observed.close)

        def values(read: tuple[Any, list[int]]) -> tuple[list[float], list[int]]:
            """Flatten a timestamped read, which a local and a remote context lay out as (N, 1) and (N,)."""
            return read[0].numpy().ravel().tolist(), list(read[1])

        def mapping() -> tuple[int, ...]:
            """Read the run's time mapping where the host's context serves it."""
            return tuple(
                int(hosted.read("/__sp", attribute).numpy().ravel()[0])
                for attribute in ("__sp:timeZeroOrdinal", "__sp:roleCount")
            )

        def run_remote_clock() -> None:
            try:
                while view.step():
                    times.append(view.current_time)
                    view.write("/Body", "remote_time", [float(view.current_time)])
            except Exception as error:
                worker_errors.append(error)

        worker = threading.Thread(target=run_remote_clock, daemon=True)
        worker.start()
        cleanup.callback(worker.join, _WAIT_SECONDS)
        cleanup.callback(host.stop)
        # Before the first start, input at time zero.
        hosted.write("/Body", "seed", [5.0])
        host.step_to(2 * _PERIOD)
        # Timestamped access populates the observed context's mapping cache before the first growth.
        assert values(observed.read_with_timestamps("/Body", "seed", time=host.current_time)) == ([5.0], [0])
        assert mapping() == _MAPPING

        for index, position in enumerate((17, 1000), start=1):
            before = host.current_time
            previous_calls = len(local_calls)
            identity = f"local_{position}"
            host.attach_participant(identity, PythonParticipant(local_task, rate=rate), position=position)
            target = before + 2 * _PERIOD
            # While paused, the run's next input.
            observed.write("/Body", "command", [float(position)])
            host.step_to(target)

            command, command_times = values(observed.read_with_timestamps("/Body", "command", time=target))
            assert command == [float(position)]
            assert len(command_times) == 1 and before < command_times[0] <= target
            assert values(observed.read_with_timestamps("/Body", "seed", time=target)) == ([5.0], [0])
            assert len(local_calls) > previous_calls
            # The remote clock publishes its own time at each of its steps; the local task, its number of calls at its
            # last step, the one before the read.
            assert values(observed.read_with_timestamps("/Body", "remote_time", time=target)) == (
                [float(target)],
                [target],
            )
            assert values(observed.read_with_timestamps("/Body", "local_value", time=target)) == (
                [float(len(local_calls))],
                [target - _PERIOD + _LOCAL_OUTPUT_OFFSET],
            )
            assert observer.current_time == host.current_time == target
            assert mapping() == _MAPPING
            host.remove_participant(identity)
            assert len(closed) == index
            after_removal = len(local_calls)
            host.step_to(target + _PERIOD)
            assert len(local_calls) == after_removal

    assert not worker.is_alive()
    assert worker_errors == []
    assert times == list(range(0, 9 * _PERIOD, _PERIOD))
    assert closed == [True, True]
