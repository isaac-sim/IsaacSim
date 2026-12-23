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

"""``read_typed`` on each source that binds the data operations, in each state of a host's run.

OVStage stores a populated ``string`` as a ``token`` and names it so (a known issue of OVStage strings), so every
source over the simulation's OVStage stage names the token beside the string ``token``; only a stage that OpenUSD
holds, before finalize, shows the mix and refuses it.
"""

from __future__ import annotations

import threading
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from typing import Any

import numpy as np
import pytest
from isaacsim.context.local import LocalContext
from isaacsim.context.physics import PhysicsContext
from isaacsim.context.remote import StatusCode, StatusError, make_remote_context
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import RationalRate, SimulationViewContext, make_simulation
from isaacsim.transport.grpc import (
    GrpcConnection,
    GrpcConnectionConfig,
    GrpcListener,
    GrpcListenerConfig,
)
from isaacsim_test import SIMULATION_STAGE_HEADER

_RATE = RationalRate(100)
_TICK_NS = 10_000_000
_SCENE = SIMULATION_STAGE_HEADER + """
def Xform "T1"
{
    custom token label = "a"
    custom asset file = @a.usd@
    custom token[] tags = ["x", "y"]
    custom token[] none = []
    custom float3 v = (1, 2, 3)
}
def Xform "T2"
{
    custom token label = "b"
}
def Xform "S"
{
    custom string label = "c"
}
def Xform "TM"
{
    custom token m = "tok"
}
def Xform "AM"
{
    custom asset m = @a.usd@
}
def Xform "R1" (
    prepend apiSchemas = ["IsaacRobotAPI"]
)
{
    string isaac:description = "one"
    string isaac:namespace = ""
    string isaac:version = "1"
    string[] isaac:changelog = ["a", "bb"]
}
def Xform "R2" (
    prepend apiSchemas = ["IsaacRobotAPI"]
)
{
    string isaac:description = "two"
    string[] isaac:changelog = []
}
def Xform "N"
{
    float isaac:version = 1.5
}
"""

# Each case: paths, attribute, and the type name every source over the simulation's stage gives.
_CASES = [
    (["/T1"], "label", "token"),
    (["/T1", "/T2"], "label", "token"),
    (["/T1"], "file", "asset"),
    (["/T1"], "tags", "token_array"),
    (["/T1"], "none", "token_array"),
    (["/"], "usd-metadata:upAxis", "token"),
    # The known issue of OVStage strings: the string beside a token is named token, not refused.
    (["/T1", "/S"], "label", "token"),
]


# Each case: paths, a string name Isaac's schemas declare, the type name, and the text every source reads.
_DECLARED = [
    (["/R1", "/R2"], "isaac:description", "string", ["one", "two"]),
    (["/R1"], "isaac:namespace", "string", [""]),
    (["/R1", "/R2"], "isaac:changelog", "string_array", [["a", "bb"], []]),
]


def _check(data: Any, time: int | None = None) -> dict[str, Any]:
    """Check each case's typed read against ``read()`` and return the numeric case's type name."""
    for paths, attribute, type_name, text in _DECLARED:
        typed = data.read_typed(paths, attribute, time)
        assert (typed.type_name, typed.values) == (type_name, text), (paths, attribute)
        assert data.read(paths, attribute, time) == text, (paths, attribute)
    for paths, attribute, type_name in _CASES:
        typed = data.read_typed(paths, attribute, time)
        assert typed.type_name == type_name, (paths, attribute)
        assert typed.values == data.read(paths, attribute, time), (paths, attribute)
        assert typed.timestamps is None
    numbers = data.read_typed(["/T1"], "v", time)
    np.testing.assert_array_equal(numbers.values.numpy(), data.read(["/T1"], "v", time).numpy())
    return {"float3": numbers.type_name}


@contextmanager
def _host() -> Iterator[tuple[LocalContext, Any, Any, Callable[[Callable[[Any], Any]], Any]]]:
    """A host's run over the scene, served, with a stage-free client and a participant view.

    Yields:
        The host's context, the simulation, the client, and a function that runs a call on the view in its activation.
    """
    hosted = LocalContext()
    hosted.create_from_string(_SCENE)
    hosted.finalize()
    calls: list[tuple[Callable[[Any], Any], list[Any], threading.Event]] = []
    lock = threading.Lock()
    try:
        with make_simulation(hosted.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("viewer", position=1)
            view = simulation.bind_view(SimulationViewContext("viewer", rate=_RATE))
            failures: list[BaseException] = []

            def drive() -> None:
                try:
                    while view.step():
                        with lock:
                            pending = list(calls)
                            calls.clear()
                        for call, out, done in pending:
                            try:
                                out.append(call(view))
                            except BaseException as error:  # noqa: BLE001 - reported by the caller
                                out.append(error)
                            done.set()
                except BaseException as error:  # noqa: BLE001 - reported by the test thread
                    failures.append(error)

            def in_view(call: Callable[[Any], Any]) -> Any:
                out: list[Any] = []
                done = threading.Event()
                with lock:
                    calls.append((call, out, done))
                simulation.step(_TICK_NS)
                assert done.wait(timeout=30), "the view did not take the call"
                if isinstance(out[0], BaseException):
                    raise out[0]
                return out[0]

            worker = threading.Thread(target=drive)
            worker.start()
            listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
            server = SimulationServer.start(simulation, hosted, SimulationServerConfig("sim", [listener]))
            try:
                connection = GrpcConnection.create(GrpcConnectionConfig(f"127.0.0.1:{listener.port}"))
                client = make_remote_context(connection, "sim", stage_free=True)
                try:
                    yield hosted, simulation, client, in_view
                finally:
                    client.close()
            finally:
                simulation.stop()
                worker.join(timeout=30)
                server.shutdown()
            assert not worker.is_alive(), "the view did not end with the run"
            assert not failures, failures
    finally:
        hosted.close()


@pytest.mark.parametrize("paths", [["/T1", "/S"], ["/S", "/T1"]])
def test_a_local_context_refuses_a_text_mix_while_openusd_holds_its_stage(
    paths: list[str],
) -> None:
    """Before finalize, the read reaches the OpenUSD stage's naming in the binding's scope; plain read() succeeds."""
    context = LocalContext()
    context.create_from_string(_SCENE)
    try:
        assert sorted(context.read(paths, "label")) == ["a", "c"]
        assert context.read_typed(["/S"], "label").type_name == "string"
        with pytest.raises(StatusError) as refused:
            context.read_typed(paths, "label")
        assert refused.value.code == StatusCode.INVALID_ARGUMENT
        assert dict(refused.value.details) == {
            "attribute": "label",
            "incompatible_rows": True,
        }
        assert "token on /T1" in str(refused.value) and "string on /S" in str(refused.value)
        context.finalize()
        _check(context)
    finally:
        context.close()


def test_a_written_mix_takes_the_ovstage_refusal() -> None:
    """A token and a string declared and written after finalize keep OVStage's refusal, without incompatible_rows."""
    context = LocalContext()
    context.create_from_string(_SCENE)
    try:
        context.finalize()
        for path, type_name, value in (("/T2", "token", "t"), ("/S", "string", "s")):
            context.create_prim_attribute(path, "written", type_name)
            context.write(path, "written", [value])
        for read in (context.read, context.read_typed):
            with pytest.raises(StatusError) as refused:
                read(["/T2", "/S"], "written")
            assert refused.value.code == StatusCode.INVALID_ARGUMENT
            assert dict(refused.value.details) == {"attribute": "written"}
    finally:
        context.close()


def test_each_source_over_a_run_names_the_stored_type() -> None:
    """The host's context in each state, a stage-free client, and a participant's view."""
    with _host() as (hosted, simulation, client, in_view):
        numbers = {"created": _check(hosted), "client created": _check(client)}
        simulation.step(_TICK_NS)
        at = simulation.current_time
        numbers["paused"] = _check(hosted)
        numbers["paused at a time"] = _check(hosted, at)
        numbers["client paused"] = _check(client)
        numbers["client at a time"] = _check(client, at)
        numbers["view"] = in_view(_check)
        assert in_view(lambda view: view.read_typed(["/TM", "/AM"], "m").type_name) is None
        # A read of a published state returns a token beside an asset instead of refusing it: unnamed from the host,
        # and named `string` by a client, as the wire carries unnamed text as a string column.
        for data, time, type_name in ((hosted, at, None), (client, at, "string")):
            mixed = data.read_typed(["/TM", "/AM"], "m", time)
            assert mixed.type_name == type_name, (time, mixed.type_name)
            assert mixed.values == data.read(["/TM", "/AM"], "m", time) == ["tok", "a.usd"]
        # Untimed, the server names each row's type, and the client refuses to combine the typed rows, as read() does.
        for read in (client.read, client.read_typed):
            with pytest.raises(StatusError) as refused:
                read(["/TM", "/AM"], "m")
            assert refused.value.code == StatusCode.INVALID_ARGUMENT
        for data in (hosted, client):
            typed = data.read_typed(["/T1", "/T2"], "label", at, timestamps=True)
            values, timestamps = data.read_with_timestamps(["/T1", "/T2"], "label", at)
            assert typed.type_name == "token"
            assert typed.values == values
            assert typed.timestamps == timestamps and len(timestamps) == 2
        simulation.stop()
        numbers["after the run"] = _check(hosted)
    # Numbers name the type their source gives: none from the stage, the stored type from published state.
    assert numbers == {
        "created": {"float3": None},
        "client created": {"float3": "float3"},
        "paused": {"float3": None},
        "paused at a time": {"float3": "float3"},
        "client paused": {"float3": "float3"},
        "client at a time": {"float3": "float3"},
        "view": {"float3": "float3"},
        "after the run": {"float3": None},
    }


def test_declared_strings_read_as_text_before_finalize() -> None:
    """Before finalize, OpenUSD holds the stage, and the declared names read as the text it stores."""
    context = LocalContext()
    context.create_from_string(_SCENE)
    try:
        for paths, attribute, type_name, text in _DECLARED:
            typed = context.read_typed(paths, attribute)
            assert (typed.type_name, typed.values) == (type_name, text), (paths, attribute)
    finally:
        context.close()


def test_a_declared_string_beside_a_number_fails_a_dense_read() -> None:
    """The host's dense read refuses the mix without row details; a client's gather of the server's arms fails."""
    with _host() as (hosted, simulation, client, _):
        simulation.step(_TICK_NS)
        for data in (hosted, client):
            with pytest.raises(StatusError) as refused:
                data.read(["/R1", "/N"], "isaac:version")
            assert refused.value.code == StatusCode.INVALID_ARGUMENT
            assert "incompatible_rows" not in dict(refused.value.details)
            assert data.read(["/N"], "isaac:version").numpy().ravel().tolist() == [1.5]
            assert data.read(["/R1"], "isaac:version") == ["1"]


def test_a_physics_context_fails_a_typed_read_as_its_read() -> None:
    """PhysicsContext serves no stored text: without an engine, a typed read fails as ``read()`` does."""
    context = PhysicsContext()
    for read in (context.read, context.read_typed):
        with pytest.raises(StatusError) as refused:
            read(["/T1"], "label")
        assert refused.value.code == StatusCode.PRECONDITION_FAILED


def test_a_token_beside_a_string_fallback_takes_the_host_refusal() -> None:
    """A token stored after finalize where RenderVar declares a string, beside an unauthored one, is refused as read()."""
    context = LocalContext()
    context.create_from_string(_SCENE)
    try:
        context.finalize()
        context.define_prim(["/RT", "/RV"], "RenderVar")
        context.create_prim_attribute("/RT", "sourceName", "token")
        context.write("/RT", "sourceName", ["hello"])
        assert context.read_typed("/RT", "sourceName").type_name == "token"
        for read in (context.read, context.read_typed):
            with pytest.raises(StatusError) as refused:
                read(["/RT", "/RV"], "sourceName")
            assert dict(refused.value.details).get("incompatible_rows") is True
    finally:
        context.close()
