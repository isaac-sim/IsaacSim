# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""World State reads of a run-owning host through its in-process SimulationServer: parity, errors and lifecycle."""

from __future__ import annotations

import json
import threading
import time
from collections import Counter
from collections.abc import Iterator
from pathlib import Path
from types import SimpleNamespace
from typing import Any, NoReturn
from unittest.mock import Mock

import pytest
from fakes import STAGE, call, opener, session
from isaacsim.application.host.impl import worldstate_served
from isaacsim.application.host.impl.service import AppHost
from isaacsim.application.host.impl.transport import ServiceError
from isaacsim.application.host.impl.world import World
from isaacsim.application.host.impl.worldstate import WorldState
from isaacsim.application.host.impl.worldstate_served import ServedReads
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.simulation import RationalRate
from test_worldstate import read_body, resource, simulation_route, watermark

#: Values of every layout the two readers encode: a scalar, a vector, present empty arrays, and arrays whose lengths
#: differ across prims.
DATA_STAGE = STAGE + """def Xform "Data"
{
    custom float[] empty = []
    custom float[] pair = [1, 2]
    custom float3 vector = (1, 2, 3)
    custom double scalar = 4
    custom int64 big = 9007199254740993
}
def Xform "Other"
{
    custom float[] empty = [5, 6]
    custom float[] pair = [7, 8, 9]
    custom float3 vector = (4, 5, 6)
    custom token label = "box"
}
"""

#: The browser's camera-navigation names, read on a prim and its ancestors.
NAVIGATION = [
    "usd-prim-type",
    "omni:fabric:worldMatrix",
    "omni:xform",
    "omni:resetXformStack",
    "size",
    "radius",
    "extent",
    "focusDistance",
]


#: The cells whose label the stored type changes from the O1 reader's inference: arrays the O1 reader takes for vectors
#: by their length, and a token it takes for a string.
RELABELLED = {
    ("/Data", "pair", "packed_float2", "packed_float_array"),
    ("/Other", "empty", "packed_float2", "packed_float_array"),
    ("/Other", "pair", "packed_float3", "packed_float_array"),
    ("/Other", "label", "packed_string", "packed_token"),
}


def cells(result: dict) -> tuple[Counter, dict]:
    """Collect the cells of a read and the path order within each group.

    Args:
        result: A read's response.

    Returns:
        The multiset of ``(path, attribute, kind, value, time)`` cells, and the path order of each
        ``(attribute, time)`` across its kinds' groups.
    """
    found: Counter = Counter()
    order: dict = {}
    for group in result["result_sets"]:
        attributes = group["attributes"]
        paths = group["columns"][attributes.index("usd-path")]["packed_string"]["values"]
        for name, column in zip(attributes, group["columns"], strict=True):
            if name == "usd-path":
                continue
            ((kind, payload),) = column.items()
            order.setdefault((name, group["simulation_time_ns"]), []).extend(paths)
            for path, value in zip(paths, payload["values"], strict=True):
                found[(path, name, kind, json.dumps(value), group["simulation_time_ns"])] += 1
    return found, order


def unlabelled(found: Counter) -> Counter:
    """Drop the kind from each cell.

    Args:
        found: Cells from :func:`cells`.

    Returns:
        The multiset of ``(path, attribute, value, time)`` cells.
    """
    result: Counter = Counter()
    for (path, name, _kind, *rest), count in found.items():
        result[(path, name, *rest)] += count
    return result


def set_run_state(host: AppHost, mode: str) -> None:
    """Bring the host to ``mode``: stopped, playing or paused."""
    actor = session(host)
    if mode == "stopped":
        return
    assert call(host, "POST", simulation_route(host) + f":resume?session={actor}", {})[0] == 204
    if mode == "paused":
        assert call(host, "POST", simulation_route(host) + f":pause?session={actor}", {})[0] == 204
    deadline = time.monotonic() + 5
    while host.simulation.run_state.value != mode and time.monotonic() < deadline:
        time.sleep(0.01)
    assert host.simulation.run_state.value == mode


@pytest.mark.parametrize("mode", ["stopped", "paused", "playing"])
def test_served_reads_give_the_cells_of_the_published_state_reader(tmp_path: Path, mode: str) -> None:
    """At one fixed step, the browser's reads give the same cells through the server as through the O1 reader.

    The comparison runs in one hold of the world, so no step lands between the two readers. Only the stored-type labels
    differ, path order is kept within each attribute, and the watermark is the world's current time.
    """
    scene = tmp_path / "data.usda"
    scene.write_text(DATA_STAGE)
    with AppHost(open_world=opener, scene=str(scene)) as host:
        set_run_state(host, mode)
        with host.simulation.data_access() as world:
            served, published = ServedReads(world), WorldState(world)
            at = served.read_simulation_time({})["simulation_time_ns"]
            assert at == published.read_simulation_time({})["simulation_time_ns"] == world.current_time
            listing = served.read(
                {"read": {"select": ["usd-path"], "simulation_time_range": {"simulation_time_ns": at}}}
            )
            listed = {
                path for group in listing["result_sets"] for path in group["columns"][0]["packed_string"]["values"]
            }
            tree = sorted(listed | {"/"})
            assert {"/World", "/World/Cube", "/Data", "/Other"} <= set(tree), tree
            metadata = host.stage.prim_metadata(world, ["/Data", "/Other"])["attributes"]
            shared = [row["name"] for row in metadata if row["readable"] and not row["is_array"]]
            requests = [
                read_body(at, NAVIGATION, ["/", "/World", "/World/Cube"]),
                read_body(at, ["usd-children", "usd-prim-type", "visibility"], tree),
                read_body(at, shared, ["/Data", "/Other"]),
                read_body(at, ["empty", "pair", "vector", "scalar", "big", "label"], ["/Data", "/Other"]),
            ]
            relabelled = set()
            for body in requests:
                new, new_order = cells(served.read(body))
                old, old_order = cells(published.read(body))
                # The pseudo-root stores no attributes on the server; the O1 reader read the runtime root's
                # visibility, which no write can change (a write refuses "/").
                for cell in [cell for cell in old if cell[:2] == ("/", "visibility")]:
                    del old[cell]
                kinds = {(path, name): kind for path, name, kind, *_ in old}
                for path, name, kind, *_ in new:
                    if kinds[path, name] != kind:
                        relabelled.add((path, name, kinds[path, name], kind))
                assert unlabelled(new) == unlabelled(old), body
                assert new, body
                for key, paths in new_order.items():
                    assert paths == [path for path in old_order[key] if path in paths], key
            assert relabelled == RELABELLED


def test_served_payload_encodes_each_layout() -> None:
    """The served JSON keeps scalars flat, empty arrays present, ragged rows per prim, and integers exact."""
    world = World.open(DATA_STAGE, scene="data", rate=RationalRate(60))
    try:
        world.step_frame()
        result = ServedReads(world).read(
            read_body(world.current_time, ["empty", "vector", "scalar", "big"], ["/Data", "/Other"])
        )
    finally:
        world.close()
    by_kind = {
        (group["attributes"][1], next(iter(group["columns"][1]))): (
            group["columns"][0]["packed_string"]["values"],
            next(iter(group["columns"][1].values()))["values"],
        )
        for group in result["result_sets"]
    }
    assert by_kind == {
        ("empty", "packed_float_array"): (["/Data", "/Other"], [[], [5.0, 6.0]]),
        ("vector", "packed_float3"): (["/Data", "/Other"], [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]),
        ("scalar", "packed_double"): (["/Data"], [4.0]),
        ("big", "packed_int64"): (["/Data"], [9007199254740993]),
    }


def test_watermark_is_the_worlds_current_time() -> None:
    """The served watermark is 416 before the first step, then the world's time, mid-step and after a paused redraw."""
    world = World.open(STAGE, scene="clock", rate=RationalRate(60))
    try:
        reads = ServedReads(world)
        with pytest.raises(ServiceError) as raised:
            reads.read_simulation_time({})
        assert (raised.value.status, raised.value.code) == (416, "OUT_OF_RANGE")
        with pytest.raises(ServiceError) as raised:
            reads.read({"read": {"select": []}})
        assert (raised.value.status, raised.value.code) == (416, "OUT_OF_RANGE")
        world.simulation.step(19_999_999)
        assert reads.read_simulation_time({})["simulation_time_ns"] == world.current_time == 19_999_999
        world.set_running(True)
        world.step_simulation_frame()
        world.set_running(False)
        before = world.current_time
        world.step_frame()
        assert world.current_time > before
        assert reads.read_simulation_time({})["simulation_time_ns"] == world.current_time
    finally:
        world.close()


class FailingListener:
    """Stands in for the in-process listener, raising one status from every call."""

    def __init__(self, error: StatusError) -> None:
        self.error = error

    def read_simulation_time(self, *_args: Any) -> NoReturn:
        """Raise the status.

        Args:
            *_args: The binding's arguments, ignored.

        Raises:
            StatusError: Always.
        """
        raise self.error

    read = read_simulation_time


@pytest.mark.parametrize(
    ("code", "call_code", "status", "json_code"),
    [
        (StatusCode.INVALID_ARGUMENT, "INVALID_ARGUMENT", 400, "INVALID_ARGUMENT"),
        (StatusCode.OUT_OF_RANGE, "OUT_OF_RANGE", 416, "OUT_OF_RANGE"),
        (StatusCode.OUT_OF_RANGE, None, 416, "OUT_OF_RANGE"),
        (StatusCode.OUT_OF_RANGE, "FAILED_PRECONDITION", 412, "PRECONDITION_FAILED"),
        (StatusCode.PRECONDITION_FAILED, "FAILED_PRECONDITION", 412, "PRECONDITION_FAILED"),
        (StatusCode.PRECONDITION_FAILED, None, 412, "PRECONDITION_FAILED"),
        (StatusCode.STOPPED, "FAILED_PRECONDITION", 503, "UNAVAILABLE"),
        (StatusCode.STOPPED, None, 503, "UNAVAILABLE"),
        (StatusCode.INVALID_ARGUMENT, "DEADLINE_EXCEEDED", 503, "UNAVAILABLE"),
        (StatusCode.INVALID_ARGUMENT, "CANCELLED", 503, "UNAVAILABLE"),
        (StatusCode.NOT_SUPPORTED, "UNIMPLEMENTED", 501, "NOT_SUPPORTED"),
        (StatusCode.NOT_FOUND, "NOT_FOUND", 404, "NOT_FOUND"),
        (StatusCode.DATA_LOSS, None, 500, "INTERNAL"),
    ],
)
def test_server_failures_map_to_http_errors(
    code: StatusCode, call_code: str | None, status: int, json_code: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Each restored status and call code answers the error table's HTTP status; unavailable reads log one warning.

    Args:
        code: Restored status code.
        call_code: The call's code name, or None for the listener's own failure.
        status: Expected HTTP status.
        json_code: Expected JSON code.
        monkeypatch: Replaces the module's logger with a recorder.
    """
    logger = Mock()
    monkeypatch.setattr(worldstate_served, "_LOGGER", logger)
    details = {} if call_code is None else {"call_code": call_code}
    reads = SimpleNamespace(listener=FailingListener(StatusError("failed", code, details)), simulation_id="sim")
    world = SimpleNamespace(_reads=reads, current_time=5, authoring=None, local_context=None)
    for call_it in (
        lambda: ServedReads(world).read_simulation_time({}),
        lambda: ServedReads(world).read(read_body(5, ["size"])),
    ):
        with pytest.raises(ServiceError) as raised:
            call_it()
        assert (raised.value.status, raised.value.code) == (status, json_code)
    warnings = [call.args[0] for call in logger.warning.call_args_list]
    assert len(warnings) == (2 if status == 503 else 0)
    if status == 503:
        assert raised.value.details == {} and "size" in warnings[-1]


def test_a_world_without_a_server_serves_no_reads() -> None:
    """A world built without ``World.open`` answers its reads unavailable."""
    world = SimpleNamespace(_reads=None, current_time=5, authoring=None)
    with pytest.raises(ServiceError) as raised:
        ServedReads(world).read(read_body(5, ["size"]))
    assert (raised.value.status, raised.value.code) == (503, "UNAVAILABLE")


class HeldListener:
    """Wraps a world's listener so a read waits at a test barrier inside the call, then calls through."""

    def __init__(self, listener: Any, *, expire: bool) -> None:
        self.listener = listener
        self.expire = expire
        self.inside = threading.Event()
        self.release = threading.Event()
        self.failure: StatusError | None = None

    def read(self, *args: Any) -> Any:
        """Wait at the barrier, then read; an expiring read waits out its deadline first.

        Args:
            *args: The binding's read arguments.

        Returns:
            The listener's answer.

        Raises:
            StatusError: The listener's failure, or the expiry of a held read.
        """
        self.inside.set()
        assert self.release.wait(10)
        if self.expire:
            deadline = args[-1]
            while time.time_ns() < deadline:
                time.sleep(0.01)
            raise StatusError("deadline", StatusCode.INVALID_ARGUMENT, {"call_code": "DEADLINE_EXCEEDED"})
        try:
            return self.listener.read(*args)
        except StatusError as error:
            self.failure = error
            raise

    def read_simulation_time(self, *args: Any) -> int:
        """Read the time through the wrapped listener.

        Args:
            *args: The binding's arguments.

        Returns:
            The time.
        """
        return self.listener.read_simulation_time(*args)


@pytest.fixture
def host(tmp_path: Path) -> Iterator[AppHost]:
    """A host over the CPU world."""
    scene = tmp_path / "world.usda"
    scene.write_text(STAGE)
    with AppHost(open_world=opener, scene=str(scene)) as running:
        yield running


def hold_reads(host: AppHost, *, expire: bool) -> HeldListener:
    """Wrap the current world's listener in a barrier."""
    with host.simulation.data_access() as world:
        held = HeldListener(world._reads.listener, expire=expire)
        world._reads = SimpleNamespace(
            server=world._reads.server, listener=held, simulation_id=world._reads.simulation_id
        )
    return held


def test_a_read_that_misses_its_deadline_answers_unavailable_and_releases_the_gate(
    host: AppHost, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A read held past its deadline answers 503 within it; the gate is released and the next read succeeds."""
    monkeypatch.setattr(worldstate_served, "READ_DEADLINE_NS", 200_000_000)
    at = watermark(host)
    held = hold_reads(host, expire=True)
    result: dict = {}
    reader = threading.Thread(
        target=lambda: result.update(answer=call(host, "POST", resource(host) + ":read", read_body(at, ["size"])))
    )
    started = time.monotonic()
    reader.start()
    assert held.inside.wait(10)
    held.release.set()
    reader.join(10)
    assert not reader.is_alive()
    assert time.monotonic() - started < 5
    status, error = result["answer"]
    assert (status, error["code"]) == (503, "UNAVAILABLE")
    held.expire = False
    status, values = call(host, "POST", resource(host) + ":read", read_body(at, ["size"]))
    assert status == 200 and values["result_sets"][0]["columns"][1] == {"packed_double": {"values": [1.0]}}


def test_a_read_past_its_deadline_at_the_server_answers_unavailable(
    host: AppHost, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The real listener gives up on a read whose deadline has passed: 503 without detail, then a read succeeds."""
    at = watermark(host)
    monkeypatch.setattr(worldstate_served, "READ_DEADLINE_NS", -1)
    status, error = call(host, "POST", resource(host) + ":read", read_body(at, ["size"]))
    assert (status, error["code"], error["details"]) == (503, "UNAVAILABLE", {})
    monkeypatch.setattr(worldstate_served, "READ_DEADLINE_NS", 2_000_000_000)
    status, values = call(host, "POST", resource(host) + ":read", read_body(at, ["size"]))
    assert status == 200 and values["result_sets"][0]["columns"][1] == {"packed_double": {"values": [1.0]}}


def test_a_read_after_listener_shutdown_answers_unavailable() -> None:
    """A read that reaches the listener after ``World.close`` shut the server down answers 503; the close completes.

    The read waits at a test barrier before its listener call while the world closes, so the call meets a listener
    that has already shut down. The host closes a world only under its write gate, after reads have released it, so no
    host read is in flight in the server during a close.
    """
    world = World.open(STAGE, scene="closing", rate=RationalRate(60))
    world.step_frame()
    held = HeldListener(world._reads.listener, expire=False)
    reads = world._reads
    world._reads = SimpleNamespace(server=reads.server, listener=held, simulation_id=reads.simulation_id)
    result: dict = {}

    def read() -> None:
        try:
            result["answer"] = ServedReads(world).read(read_body(world.current_time, ["size"]))
        except ServiceError as error:
            result["answer"] = error

    reader = threading.Thread(target=read)
    reader.start()
    closer = threading.Thread(target=world.close)
    try:
        assert held.inside.wait(10)
        closer.start()
        deadline = time.monotonic() + 10
        # The world clears its reads once the server has shut down.
        while world._reads is not None and time.monotonic() < deadline:
            time.sleep(0.01)
        assert world._reads is None
    finally:
        held.release.set()
        reader.join(10)
        if closer.ident is None:
            world.close()
        else:
            closer.join(30)
    assert not reader.is_alive() and not closer.is_alive()
    answer = result["answer"]
    assert isinstance(answer, ServiceError) and (answer.status, answer.code) == (503, "UNAVAILABLE")
    # The listener itself refused the call once shut down, so the failure carries no call code of the server's.
    assert held.failure is not None and held.failure.code == StatusCode.STOPPED
    assert "call_code" not in held.failure.details
    assert world.simulation is None
