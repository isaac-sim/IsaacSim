# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""External write batches over real HTTP and the native scheduler."""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from typing import NoReturn

import numpy as np
import pytest
import test_worldstate
from fakes import call, session
from isaacsim_test import SIMULATION_STAGE_HEADER
from test_worldstate import resource, simulation_route

world_host = test_worldstate.world_host


def update(paths: list[str], attributes: list[str], columns: list[dict]) -> dict:
    """Build one untimed standard Update request."""
    return {
        "write": [
            {
                "update": {
                    "keys": {"packed_string": {"values": paths}},
                    "attributes": attributes,
                    "columns": columns,
                }
            }
        ]
    }


def visibility(value: str) -> dict:
    """Build a scalar token batch."""
    return update(["/World/Cube"], ["visibility"], [{"packed_token": {"values": [value]}}])


def latest(host: object, names: list[str]) -> dict:
    """Read current values and actual publication times."""
    from test_worldstate import read_body

    route = resource(host)
    at = call(host, "POST", route + ":read-simulation-time", {})[1]["simulation_time_ns"]
    status, result = call(host, "POST", route + ":read", read_body(at, names))
    assert status == 200, result
    return result


@pytest.mark.parametrize("mode", ["stopped", "playing", "paused"])
def test_external_write_publishes_without_client_time(world_host: object, mode: str) -> None:
    """Writes wake idle hosts and remain ordered while physics time is paused."""
    import time

    host = world_host
    actor = session(host)
    if mode != "stopped":
        assert call(host, "POST", simulation_route(host) + f":resume?session={actor}", {})[0] == 204
        if mode == "paused":
            assert call(host, "POST", simulation_route(host) + f":pause?session={actor}", {})[0] == 204
        deadline = time.monotonic() + 3
        while host.simulation.run_state.value != mode and time.monotonic() < deadline:
            time.sleep(0.01)
        assert host.simulation.run_state.value == mode
    before = host.simulation.progress.sim_time_ns
    for token in ["invisible", "inherited"]:
        status, result = call(host, "POST", resource(host) + f":write?session={actor}", visibility(token))
        assert (status, result) == (200, {})
        groups = latest(host, ["visibility"])["result_sets"]
        assert groups[0]["columns"][1]["packed_token"]["values"] == [token]
    if mode != "playing":
        assert host.simulation.progress.sim_time_ns == before


def test_multi_column_batch_has_one_publication_time(world_host: object) -> None:
    host = world_host
    actor = session(host)
    body = update(
        ["/World/Cube"],
        ["visibility", "size"],
        [
            {"packed_token": {"values": ["invisible"]}},
            {"packed_double": {"values": [4.0]}},
        ],
    )
    assert call(host, "POST", resource(host) + f":write?session={actor}", body) == (200, {})
    groups = latest(host, ["visibility", "size"])["result_sets"]
    # One set per attribute, both at the batch's one publication time.
    assert sorted(group["attributes"][1] for group in groups) == ["size", "visibility"]
    assert len({group["simulation_time_ns"] for group in groups}) == 1


@pytest.mark.parametrize(
    "bad",
    [
        {"packed_token": {"values": ["visible"]}},
        {"packed_double": {"values": [1]}},
        {"packed_token": {"values": ["invisible", "inherited"]}},
    ],
)
def test_bad_column_rejects_entire_batch(world_host: object, bad: dict) -> None:
    host = world_host
    actor = session(host)
    body = update(["/World/Cube"], ["size", "visibility"], [{"packed_double": {"values": [9]}}, bad])
    status, error = call(host, "POST", resource(host) + f":write?session={actor}", body)
    assert (status, error["code"]) == (400, "INVALID_ARGUMENT")
    assert latest(host, ["size"])["result_sets"][0]["columns"][1]["packed_double"]["values"] == [1]


def test_missing_target_rejects_without_partial_mutation(world_host: object) -> None:
    host = world_host
    body = visibility("invisible")
    body["write"].extend(update(["/Missing"], ["size"], [{"packed_double": {"values": [2]}}])["write"])
    status, error = call(host, "POST", resource(host) + f":write?session={session(host)}", body)
    assert (status, error["code"]) == (404, "NOT_FOUND")
    assert latest(host, ["visibility"])["result_sets"][0]["columns"][1]["packed_token"]["values"] == ["inherited"]
    assert call(host, "POST", resource(host) + f":write?session={session(host)}", visibility("invisible"))[0] == 200


def test_write_authentication_and_stale_resource(world_host: object) -> None:
    host = world_host
    route = resource(host)
    assert call(host, "POST", route + ":write", visibility("invisible"))[0] == 401
    actor = session(host)
    assert (
        call(host, "POST", "/simulations/stale/world-state:write?session=" + actor, visibility("invisible"))[0] == 404
    )


def test_conflicts_and_unsupported_time_are_explicit(world_host: object) -> None:
    host = world_host
    route = resource(host) + f":write?session={session(host)}"
    body = visibility("invisible")
    body["write"] *= 2
    status, error = call(host, "POST", route, body)
    assert (status, error["code"]) == (409, "WRITE_CONFLICT")
    body = visibility("invisible") | {"simulation_time_ns": 0}
    status, error = call(host, "POST", route, body)
    assert (status, error["code"]) == (501, "NOT_SUPPORTED")


def test_concurrent_external_batches_are_not_coalesced(world_host: object) -> None:
    host = world_host
    route = resource(host) + f":write?session={session(host)}"
    with ThreadPoolExecutor(max_workers=4) as pool:
        results = list(
            pool.map(lambda token: call(host, "POST", route, visibility(token)), ["invisible", "inherited"] * 4)
        )
    assert all(result == (200, {}) for result in results)
    with host.simulation.reading() as world:
        assert world.external_client._commands.stats()["applied"] == 8


def test_separate_updates_to_one_column_publish_all_rows() -> None:
    """A request can update distinct prims in separate operations without writing a native column twice."""
    from isaacsim.application.host.impl.world import World
    from isaacsim.application.host.impl.worldstate_write import decode_writes
    from isaacsim.simulation import RationalRate

    world = World.open(
        SIMULATION_STAGE_HEADER + 'def Xform "A" {\n double value = 0\n}\ndef Xform "B" {\n double value = 0\n}',
        scene="",
        rate=RationalRate(60),
    )
    try:
        body = update(["/A"], ["value"], [{"packed_double": {"values": [1]}}])
        body["write"].extend(update(["/B"], ["value"], [{"packed_double": {"values": [2]}}])["write"])
        writes = decode_writes(body)
        assert len(writes) == 1
        receipt = world.external_client.write(writes)
        world.step_frame()
        receipt.result(2)
        assert world.published.read(["/A", "/B"], "value").numpy().tolist() == [1, 2]
    finally:
        world.close()


@pytest.mark.parametrize("restriction", ["read-only", "private"])
def test_external_writes_respect_stage_access(world_host: object, restriction: str) -> None:
    """The write endpoint cannot bypass read-only hosts or expose private viewer resources."""
    host = world_host
    actor = session(host)
    if restriction == "read-only":
        host._stage_writes = False
    else:
        host.stage._hidden_roots |= {"/World"}
    status, error = call(host, "POST", resource(host) + f":write?session={actor}", visibility("invisible"))
    assert (status, error["code"]) == (403, "PERMISSION_DENIED")


@pytest.mark.parametrize("world_host", [True], indirect=True)
def test_standard_properties_author_and_recompose_together(world_host: object) -> None:
    """Typed property batches update durable opinions and compose all transform operations together."""
    import numpy as np

    host = world_host
    body = update(
        ["/World/Cube"],
        ["size", "xformOp:translate", "xformOp:rotateZ"],
        [
            {"packed_double": {"values": [4]}},
            {"packed_double3": {"values": [[10, 20, 30]]}},
            {"packed_float": {"values": [90]}},
        ],
    )
    assert call(host, "POST", resource(host) + f":write?session={session(host)}", body) == (200, {})
    with host.simulation.reading() as world:
        assert world.authoring.revision == 1
        matrix = world.published.read(["/World/Cube"], "omni:xform").numpy().reshape(4, 4)
        np.testing.assert_allclose(matrix[3, :3], [10, 20, 30])
        np.testing.assert_allclose(matrix[:2, :2], [[0, 1], [-1, 0]], atol=1e-6)
        assert world.authoring.stage.GetPrimAtPath("/World/Cube").GetAttribute("size").Get() == 4


def test_component_writes_merge_current_values_and_keep_receipts(world_host: object) -> None:
    """Full typed columns plus a component mask preserve unedited values and deduplicate retries."""
    host = world_host
    actor = session(host)
    route = resource(host) + f":write?session={actor}&component=0&command_id=move-x"
    body = update(["/World/Cube"], ["xformOp:translate"], [{"packed_double3": {"values": [[10, 999, 999]]}}])
    assert call(host, "POST", route, body) == (200, {})
    assert call(host, "POST", route, body) == (200, {})
    with host.simulation.reading() as world:
        assert world.published.read(["/World/Cube"], "xformOp:translate").numpy().tolist() == [[10, 0, 3]]
        assert world.external_client._commands.stats()["applied"] == 1
    generation = host.simulation.progress.generation
    status, receipt = call(
        host, "GET", f"/prim/command?session={actor}&generation={generation}&id=move-x&source=external"
    )
    assert status == 200 and receipt["state"] == "applied"
    other = session(host)
    assert call(host, "GET", f"/prim/command?session={other}&generation={generation}&id=move-x&source=external")[1] == {
        "state": "unknown"
    }


class FailingArms:
    """Wraps a world's listener so that its arm lookups fail, counting them; reads call through."""

    def __init__(self, listener: object) -> None:
        self.listener = listener
        self.lookups = 0

    def arms(self, *_args: object) -> NoReturn:
        """Count the lookup and fail it as a stopping server does.

        Args:
            *_args: The binding's arguments, ignored.

        Raises:
            StatusError: Always.
        """
        from isaacsim.common.exceptions import StatusCode, StatusError

        self.lookups += 1
        raise StatusError("stopping", StatusCode.STOPPED)

    def __getattr__(self, name: str) -> object:
        return getattr(self.listener, name)


def test_the_arm_lookup_follows_the_duplicate_check_and_cannot_fail_a_write(world_host: object) -> None:
    """A new command looks up its arms once; a failed lookup still applies it, and retries make no lookup."""
    import dataclasses

    host = world_host
    with host.simulation.reading() as world:
        failing = FailingArms(world._reads.listener)
        world._reads = dataclasses.replace(world._reads, listener=failing)
    route = resource(host) + f":write?session={session(host)}&command_id=arms"
    body = update(["/World/Cube"], ["xformOp:translate"], [{"packed_double3": {"values": [[4, 5, 6]]}}])
    assert call(host, "POST", route, body) == (200, {})
    assert failing.lookups == 1
    assert call(host, "POST", route, body) == (200, {})
    conflict = update(["/World/Cube"], ["xformOp:translate"], [{"packed_double3": {"values": [[7, 8, 9]]}}])
    status, error = call(host, "POST", route, conflict)
    assert (status, error["code"]) == (409, "WRITE_CONFLICT")
    assert failing.lookups == 1
    with host.simulation.reading() as world:
        assert world.published.read(["/World/Cube"], "xformOp:translate").numpy().tolist() == [[4, 5, 6]]
        assert world.external_client._commands.stats()["applied"] == 1


class RecordingArms:
    """Wraps a world's listener so that its arm lookups record the pairs they ask for; reads call through."""

    def __init__(self, listener: object) -> None:
        self.listener = listener
        self.pairs: list[tuple[str, str]] = []

    def arms(self, identity: object, paths: list[str], names: list[str], deadline: int) -> object:
        """Record each asked pair, then look the arms up.

        Args:
            identity: The simulation's identity.
            paths: Prim paths to look up.
            names: Attribute names to look up on every path.
            deadline: The lookup's deadline.

        Returns:
            The listener's arms.
        """
        self.pairs.extend((path, name) for path in paths for name in names)
        return self.listener.arms(identity, paths, names, deadline)

    def __getattr__(self, name: str) -> object:
        return getattr(self.listener, name)


def record_arms(host: object) -> RecordingArms:
    """Make a host's arm lookups record the pairs they ask for."""
    import dataclasses

    with host.simulation.reading() as world:
        recording = RecordingArms(world._reads.listener)
        world._reads = dataclasses.replace(world._reads, listener=recording)
    return recording


def test_the_arm_lookup_asks_only_for_written_pairs(world_host: object) -> None:
    """A batch whose items write different attributes on different prims looks up only the written pairs."""
    host = world_host
    recording = record_arms(host)
    body = update(["/World/Cube"], ["size"], [{"packed_double": {"values": [2]}}])
    body["write"] += update(["/World"], ["visibility"], [{"packed_token": {"values": ["invisible"]}}])["write"]
    assert call(host, "POST", resource(host) + f":write?session={session(host)}", body) == (200, {})
    assert sorted(recording.pairs) == [("/World", "visibility"), ("/World/Cube", "size")]


@pytest.mark.parametrize("world_host", [True], indirect=True)
def test_metadata_looks_up_no_arm_for_a_declared_attribute(world_host: object) -> None:
    """A declared type decides a metadata row's kind, so metadata asks for no arm of a declared attribute."""
    host = world_host
    recording = record_arms(host)
    with host.simulation.data_access() as world:
        rows = {row["name"]: row for row in host.stage.prim_metadata(world, ["/World/Cube"])["attributes"]}
        declared = set(world.authoring.attributes("/World/Cube"))
    assert rows["size"]["kind"] == "packed_double"
    assert "size" in declared
    assert not {name for _, name in recording.pairs} & declared


@pytest.mark.parametrize("world_host", [True], indirect=True)
@pytest.mark.parametrize("mode", ["stopped", "playing", "paused"])
def test_property_persistence_follows_simulation_state(world_host: object, mode: str) -> None:
    """Every attribute in a mixed batch is durable only while stopped, and reset discards runtime edits."""
    import time

    host = world_host
    actor = session(host)
    if mode != "stopped":
        assert call(host, "POST", simulation_route(host) + f":resume?session={actor}", {})[0] == 204
        if mode == "paused":
            assert call(host, "POST", simulation_route(host) + f":pause?session={actor}", {})[0] == 204
    deadline = time.monotonic() + 3
    while host.simulation.run_state.value != mode and time.monotonic() < deadline:
        time.sleep(0.01)
    assert host.simulation.run_state.value == mode
    body = update(
        ["/World/Cube"],
        ["size", "xformOp:translate", "visibility"],
        [
            {"packed_double": {"values": [10]}},
            {"packed_double3": {"values": [[4, 5, 6]]}},
            {"packed_token": {"values": ["invisible"]}},
        ],
    )
    assert call(host, "POST", resource(host) + f":write?session={actor}", body) == (200, {})
    with host.simulation.reading() as world:
        assert world.published.read(["/World/Cube"], "size").numpy().tolist() == [10]
        assert world.published.read(["/World/Cube"], "xformOp:translate").numpy().tolist() == [[4, 5, 6]]
        assert world.authoring.revision == (1 if mode == "stopped" else 0)
        prim = world.authoring.stage.GetPrimAtPath("/World/Cube")
        assert prim.GetAttribute("size").Get() == (10 if mode == "stopped" else 1)
        assert list(prim.GetAttribute("xformOp:translate").Get()) == ([4, 5, 6] if mode == "stopped" else [0, 0, 3])
        assert prim.GetAttribute("visibility").Get() == ("invisible" if mode == "stopped" else "inherited")
    generation = host.simulation.progress.generation
    assert call(host, "POST", simulation_route(host) + f":stop?session={actor}", {})[0] == 202
    deadline = time.monotonic() + 3
    while host.simulation.progress.generation == generation and time.monotonic() < deadline:
        time.sleep(0.01)
    with host.simulation.reading() as world:
        assert host.simulation.progress.generation > generation
        assert world.published.read(["/World/Cube"], "size").numpy().tolist() == [10 if mode == "stopped" else 1]
        assert world.published.read(["/World/Cube"], "xformOp:translate").numpy().tolist() == [
            [4, 5, 6] if mode == "stopped" else [0, 0, 3]
        ]


@pytest.mark.parametrize("initial,active", [("stopped", "playing"), ("paused", "stopped")])
def test_persistence_is_chosen_at_activation(monkeypatch: pytest.MonkeyPatch, initial: str, active: str) -> None:
    """A state transition after admission determines persistence when the participant prepares the batch."""
    from contextlib import nullcontext
    from types import SimpleNamespace
    from unittest.mock import Mock

    from isaacsim.application.host.impl import worldstate_routes

    run_state = SimpleNamespace(value=initial)
    authoring = object()
    prepared = []
    prepare_properties = Mock(return_value=lambda: None)
    monkeypatch.setattr("isaacsim.application.host.impl.property_write.prepare_properties", prepare_properties)

    def submit(writes: object, *, prepare: object, **kwargs: object) -> object:
        prepared.append(prepare)
        return SimpleNamespace(result=execute)

    def execute(timeout: float) -> int:
        run_state.value = active
        prepared[0](object(), ())()
        return 1

    world = SimpleNamespace(authoring=authoring, external_client=SimpleNamespace(write=submit))
    host = SimpleNamespace(
        _stage_writes=True,
        viewports=None,
        stage=SimpleNamespace(hidden_roots=frozenset()),
        simulation=SimpleNamespace(
            data_access=lambda: nullcontext(world),
            run_state=run_state,
            progress=SimpleNamespace(generation=1),
            wait_for_time=Mock(),
        ),
    )
    routes = worldstate_routes.WorldStateRoutes(host)
    request = SimpleNamespace(
        session=SimpleNamespace(active=True, session_id="owner", require_authoring_rights=lambda: None),
        param=lambda name: None,
    )
    assert routes.write(request, routes.resource_id(host.simulation.progress.generation), visibility("invisible")) == {}
    assert prepare_properties.call_args.kwargs["authoring"] is (authoring if active == "stopped" else None)


@pytest.mark.parametrize(
    "query",
    [
        "command_id=",
        "command_id=" + "x" * 65,
        "component=",
        "component=-1",
        "component=x",
        "component=1.5",
        "component=99999",
    ],
)
def test_write_query_parameters_are_validated(world_host: object, query: str) -> None:
    """Malformed host extension parameters never enter the participant queue."""
    host = world_host
    status, body = call(
        host, "POST", resource(host) + f":write?session={session(host)}&{query}", visibility("invisible")
    )
    assert (status, body["code"]) == (400, "INVALID_ARGUMENT")


def test_component_requires_one_column(world_host: object) -> None:
    host = world_host
    batch = update(
        ["/World/Cube"],
        ["size", "visibility"],
        [{"packed_double": {"values": [2]}}, {"packed_token": {"values": ["invisible"]}}],
    )
    status, body = call(host, "POST", resource(host) + f":write?session={session(host)}&component=0", batch)
    assert (status, body["code"]) == (400, "INVALID_ARGUMENT")


@pytest.mark.parametrize(
    "failure,status,code",
    [(TimeoutError("pending"), 408, "TIMEOUT"), (ValueError("bad matrix shape"), 400, "INVALID_ARGUMENT")],
)
def test_activation_errors_have_standard_http_bodies(
    world_host: object, monkeypatch: pytest.MonkeyPatch, failure: Exception, status: int, code: str
) -> None:
    """Post-admission failures are not mistaken for command-id conflicts."""
    from concurrent.futures import Future

    host = world_host
    future = Future()
    future.set_exception(failure)
    with host.simulation.reading() as world:
        monkeypatch.setattr(world.external_client, "write", lambda *args, **kwargs: future)
    actual, body = call(host, "POST", resource(host) + f":write?session={session(host)}", visibility("invisible"))
    assert actual == status and body["code"] == code
    assert isinstance(body["message"], str)
    if code == "TIMEOUT":
        assert "may still apply" in body["message"]


@pytest.mark.parametrize("world_host", [True], indirect=True)
def test_active_gesture_is_a_precondition_failure(world_host: object, monkeypatch: pytest.MonkeyPatch) -> None:
    from unittest.mock import Mock

    host = world_host
    with host.simulation.reading() as world:
        monkeypatch.setattr(
            world.authoring, "require_idle", Mock(side_effect=ValueError("Finish the transform gesture"))
        )
    status, body = call(host, "POST", resource(host) + f":write?session={session(host)}", visibility("invisible"))
    assert (status, body["code"]) == (412, "PRECONDITION_FAILED")
    assert call(host, "GET", "/state")[1]["failure"] is None


def test_disconnected_session_is_rejected_at_activation(world_host: object, monkeypatch: pytest.MonkeyPatch) -> None:
    host = world_host
    actor = session(host)
    owner = host.sessions.get(actor)
    with host.simulation.reading() as world:
        submit = world.external_client.write

        def enqueue(writes: object, *, prepare: object, **kwargs: object) -> object:
            def after_disconnect(view: object, batch: object) -> object:
                owner.active = False
                return prepare(view, batch)

            return submit(writes, prepare=after_disconnect, **kwargs)

        monkeypatch.setattr(world.external_client, "write", enqueue)
    status, body = call(host, "POST", resource(host) + f":write?session={actor}", visibility("invisible"))
    assert (status, body["code"]) == (401, "UNAUTHENTICATED")
    assert latest(host, ["visibility"])["result_sets"][0]["columns"][1]["packed_token"]["values"] == ["inherited"]


def test_request_work_is_bounded() -> None:
    from isaacsim.application.host.impl.transport import ServiceError
    from isaacsim.application.host.impl.worldstate_write import decode_writes

    paths = [f"/P{i}" for i in range(4096)]
    batch = update(paths, ["a", "b"], [{"packed_double": {"values": [1] * 4096}}] * 2)
    with pytest.raises(ServiceError, match="4096 prim/attribute"):
        decode_writes(batch)


MATRICES = """def Xform "M"
{
    custom matrix2d m2 = ((1, 2), (3, 4))
    custom matrix3d m3 = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
    custom matrix4d m4 = ((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (5, 6, 7, 1))
    custom matrix2d[] a2 = [((1, 2), (3, 4)), ((5, 6), (7, 8))]
    custom matrix3d[] a3 = [((1, 0, 0), (0, 1, 0), (0, 0, 1))]
    custom matrix4d[] a4 = [((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (5, 6, 7, 1)), ((2, 0, 0, 0), (0, 2, 0, 0), (0, 0, 2, 0), (0, 0, 0, 1))]
}
"""


def test_undeclared_matrices_read_as_matrices_and_write_back(tmp_path: object) -> None:
    """Without authoring, every matrix kind reads as its matrix type, and a column written back as read publishes."""
    from fakes import STAGE, opener
    from isaacsim.application.host.impl.service import AppHost
    from test_worldstate import read_body

    scene = tmp_path / "matrices.usda"
    scene.write_text(STAGE + MATRICES)
    kinds = {"m2": "matrix2d", "m3": "matrix3d", "m4": "matrix4d"}
    kinds |= {f"a{size}": f"matrix{size}d_array" for size in (2, 3, 4)}
    with AppHost(open_world=opener, scene=str(scene)) as host:
        actor = session(host)
        for name, kind in kinds.items():
            at = call(host, "POST", resource(host) + ":read-simulation-time", {})[1]["simulation_time_ns"]
            status, body = call(host, "POST", resource(host) + ":read", read_body(at, [name], ["/M"]))
            assert status == 200, body
            ((packed, column),) = body["result_sets"][0]["columns"][1].items()
            assert packed == f"packed_{kind}", name
            # Scale every element, so that the read-back shows the write published.
            values = [(np.asarray(row) * 2).tolist() for row in column["values"]]
            write = update(["/M"], [name], [{packed: {"values": values}}])
            assert call(host, "POST", resource(host) + f":write?session={actor}", write) == (200, {}), name
            at = call(host, "POST", resource(host) + ":read-simulation-time", {})[1]["simulation_time_ns"]
            status, body = call(host, "POST", resource(host) + ":read", read_body(at, [name], ["/M"]))
            assert body["result_sets"][0]["columns"][1] == {packed: {"values": values}}, name


def test_ancestor_and_descendant_edits_publish_derived_poses_once(tmp_path: object) -> None:
    """Overlapping subtrees and an explicitly edited camera cannot duplicate derived writes."""
    from pathlib import Path

    import numpy as np
    from isaacsim.application.host.impl.authoring_sync import AuthoringSync
    from isaacsim.application.host.impl.service import AppHost
    from isaacsim.application.host.impl.world import World
    from isaacsim.simulation import RationalRate
    from isaacsim.viewports.authoring import AuthoringSession

    scene = tmp_path / "poses.usda"
    scene.write_text(SIMULATION_STAGE_HEADER + """def Xform "World" {
 double3 xformOp:translate = (0,0,0)
 uniform token[] xformOpOrder = ["xformOp:translate"]
 def Cube "A" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
  double3 xformOp:translate = (1,2,3)
  uniform token[] xformOpOrder = ["xformOp:translate"]
 }
 def Cube "B" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
  double3 xformOp:translate = (4,5,6)
  uniform token[] xformOpOrder = ["xformOp:translate"]
 }
 def Camera "Cam" {
  double3 xformOp:translate = (0,0,10)
  uniform token[] xformOpOrder = ["xformOp:translate"]
 }
}""")
    authoring = AuthoringSession(str(scene))

    def open_world(scene: str, wake: object) -> World:
        world = World.open(
            authoring.compose(Path(scene).read_text()), scene=scene, rate=RationalRate(60), on_capture_submit=wake
        )
        world.authoring = authoring
        world.authoring_revision = authoring.revision
        world.authoring_sync = AuthoringSync(authoring.stage)
        return world

    with AppHost(open_world=open_world, scene=str(scene)) as host:
        body = update(
            ["/World", "/World/A", "/World/Cam"],
            ["xformOp:translate"],
            [{"packed_double3": {"values": [[10, 0, 0], [2, 3, 4], [0, 0, 20]]}}],
        )
        result = call(host, "POST", resource(host) + f":write?session={session(host)}", body)
        assert result == (200, {}), result
        with host.simulation.reading() as world:
            matrices = (
                world.published.read(["/World/A", "/World/B"], "omni:fabric:worldMatrix").numpy().reshape(2, 4, 4)
            )
            np.testing.assert_allclose(matrices[:, 3, :3], [[12, 3, 4], [14, 5, 6]])
            camera = world.published.read(["/World/Cam"], "omni:xform").numpy().reshape(4, 4)
            np.testing.assert_allclose(camera[3, :3], [0, 0, 20])


def test_native_scheduler_rejects_external_position_collision() -> None:
    from isaacsim.application.host.impl.scene_commands import SceneCommands
    from isaacsim.application.host.impl.world import NativeParticipant, World
    from isaacsim.common.exceptions import StatusError
    from isaacsim.simulation import RationalRate
    from test_service import STAGE

    worker = SceneCommands(rate=RationalRate(60))
    try:
        with pytest.raises(StatusError, match="position.*already attached"):
            World.open(
                STAGE,
                scene="",
                rate=RationalRate(60),
                participants=lambda: [NativeParticipant("collision", worker.capture, 2)],
            )
    finally:
        worker.close()


@pytest.mark.parametrize("mode", ["stopped", "playing", "paused"])
def test_spectator_data_write_publishes_and_preserves_pose(
    tmp_path: object, mode: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    import numpy as np
    from fakes import STAGE, opener
    from isaacsim.application.host.impl.service import AppHost
    from isaacsim.application.host.impl.viewports import ViewportSpec
    from isaacsim.viewports.authoring import OrbitCamera
    from test_spectator_pose import record_publications

    scene = tmp_path / "spectator.usda"
    scene.write_text(STAGE + '\ndef Camera "Spectator" {}\n')
    with AppHost(
        open_world=opener,
        scene=str(scene),
        viewports=[ViewportSpec(index=0, product="/Render/Product", camera="/Spectator")],
    ) as host:
        actor = session(host, "observer")
        host.viewports.assign_view(0, actor)
        host.viewports.set_demand(0, "test", True, owner=actor)
        host._stage_writes = False
        if mode != "stopped":
            constructor = session(host)
            assert call(host, "POST", simulation_route(host) + f":resume?session={constructor}", {})[0] == 204
            if mode == "paused":
                assert call(host, "POST", simulation_route(host) + f":pause?session={constructor}", {})[0] == 204
        pose = OrbitCamera((1, 2, 3), 8, 20, 30)
        body = update(
            ["/Spectator"],
            ["omni:xform", "focusDistance", "omni:resetXformStack"],
            [
                {"packed_matrix4d": {"values": [list(pose.matrix())]}},
                {"packed_float": {"values": [pose.distance]}},
                {"packed_bool": {"values": [True]}},
            ],
        )
        route = resource(host) + f":write?session={actor}"
        with host.simulation.data_access() as world:
            published = record_publications(monkeypatch, world)
        assert call(host, "POST", route, body) == (200, {})
        assert call(host, "POST", route, body) == (200, {})
        assert [name for name, _ in published].count("omni:xform") == 2
        assert all(name != "omni:resetXformStack" for name, _ in published)
        for reset in (None, False):
            invalid = update(
                ["/Spectator"],
                ["omni:xform", "focusDistance"] + ([] if reset is None else ["omni:resetXformStack"]),
                [
                    {"packed_matrix4d": {"values": [list(OrbitCamera((10, 20, 30), 2, 0, 0).matrix())]}},
                    {"packed_float": {"values": [2]}},
                ]
                + ([] if reset is None else [{"packed_bool": {"values": [reset]}}]),
            )
            status, error = call(host, "POST", route, invalid)
            assert (status, error["code"]) == (400, "INVALID_ARGUMENT")
        with host.simulation.data_access() as world:
            assert np.asarray(world.published.read(["/Spectator"], "omni:xform")).reshape(-1) == pytest.approx(
                pose.matrix()
            )
            assert world.simulation.inspect_timing().failure is None
        host._stage_writes = True
        for role in ("observer", "constructor"):
            other = session(host, role)
            assert call(host, "POST", resource(host) + f":write?session={other}", body)[0] == 403
        malformed = update(["/Spectator"], ["focusDistance"], [{"packed_float": {"values": [8]}}])
        assert call(host, "POST", route, malformed)[0] == 400
        body["write"].extend(visibility("invisible")["write"])
        assert call(host, "POST", route, body)[0] == 403


@pytest.mark.parametrize("mode", ["stopped", "playing", "paused"])
def test_bound_camera_navigation_uses_data_writes_and_preserves_scene_attributes(tmp_path: object, mode: str) -> None:
    import numpy as np
    from fakes import STAGE, opener
    from isaacsim.application.host.impl.service import AppHost
    from isaacsim.application.host.impl.viewports import ViewportSpec
    from isaacsim.viewports.authoring import OrbitCamera

    scene = tmp_path / "scene-camera.usda"
    scene.write_text(STAGE + """
def Camera "Free" {}
def Xform "Scene" {
    def Xform "Rig" {
        double3 xformOp:translate = (10, 20, 30)
        uniform token[] xformOpOrder = ["xformOp:translate"]
        def Camera "Camera" {
            float focusDistance = 2.5
            float fStop = 3
            double3 xformOp:translate = (1, 2, 3)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }
    }
}
""")
    path = "/Scene/Rig/Camera"
    with AppHost(
        open_world=opener,
        scene=str(scene),
        viewports=[ViewportSpec(index=0, product="/Render/Product", camera="/Free")],
    ) as host:
        actor = session(host)
        host.sessions.get(actor).view_indices = (0,)
        host.viewports.assign_view(0, actor)
        host.viewports.set_demand(0, "test", True, owner=actor)
        camera_route = f"/viewport?session={actor}&view=0"
        assert call(host, "POST", camera_route, {"camera": path})[0] == 200
        if mode != "stopped":
            assert call(host, "POST", simulation_route(host) + f":resume?session={actor}", {})[0] == 204
            if mode == "paused":
                assert call(host, "POST", simulation_route(host) + f":pause?session={actor}", {})[0] == 204
        pose = OrbitCamera((3, 4, 5), 8, 20, 30)
        parent = np.eye(4)
        parent[3, :3] = [10, 20, 30]
        local = np.asarray(pose.matrix()).reshape(4, 4) @ np.linalg.inv(parent)
        body = update([path], ["omni:xform"], [{"packed_matrix4d": {"values": [local.reshape(-1).tolist()]}}])
        route = resource(host) + f":write?session={actor}&camera_view=0"
        assert call(host, "POST", route, body) == (200, {})
        state = call(host, "GET", camera_route)[1]
        assert state["cameras"]["active"] == path
        assert "eye" not in state and "distance" not in state
        assert call(host, "GET", f"/camera?session={actor}&view=0")[0] == 404
        assert call(host, "POST", f"/camera?session={actor}&view=0", {"bind": path})[0] == 404
        with host.simulation.data_access() as world:
            data = world.published
            assert np.asarray(data.read([path], "omni:xform")).reshape(-1) == pytest.approx(local.reshape(-1))
            assert np.asarray(data.read([path], "focusDistance")).reshape(-1) == pytest.approx([2.5])
            assert np.asarray(data.read([path], "fStop")).reshape(-1) == pytest.approx([3])
            assert not bool(np.asarray(data.read([path], "omni:resetXformStack")).reshape(-1)[0])
            assert data.read([path], "xformOpOrder") == [["xformOp:translate"]]
        # Each consecutive write is visible to a client's world-pose read as soon as the write returns.
        from test_worldstate import read_body

        for step in range(3):
            moved = OrbitCamera((3 + step, 4 - step, 5), 8, 20 + 10 * step, 30)
            world_pose = np.asarray(moved.matrix()).reshape(4, 4)
            body = update(
                [path],
                ["omni:xform"],
                [{"packed_matrix4d": {"values": [(world_pose @ np.linalg.inv(parent)).reshape(-1).tolist()]}}],
            )
            assert call(host, "POST", route, body) == (200, {})
            at = call(host, "POST", resource(host) + ":read-simulation-time", {})[1]["simulation_time_ns"]
            status, result = call(
                host, "POST", resource(host) + ":read", read_body(at, ["omni:fabric:worldMatrix"], [path])
            )
            assert status == 200, result
            values = [
                column["packed_matrix4d"]["values"][0]
                for group in result["result_sets"]
                for column in group["columns"]
                if "packed_matrix4d" in column
            ]
            assert values, result
            assert np.asarray(values[0]).reshape(-1) == pytest.approx(world_pose.reshape(-1)), (mode, step)
        assert call(host, "POST", camera_route, {"lock": True})[0] == 400
        assert call(host, "POST", camera_route, {"orbit": [10, 0]})[0] == 400
        host._stage_writes = False
        assert call(host, "POST", route, body)[0] == 403
        host._stage_writes = True
        host.sessions.get(actor).role = host.sessions.get(session(host, "observer")).role
        assert call(host, "POST", route, body)[0] == 403


@pytest.mark.parametrize("unavailable", ["no_manager", "unknown_view", "inactive", "reassigned"])
def test_unavailable_navigation_viewport_does_not_report_a_missing_simulation(
    tmp_path: object, monkeypatch: pytest.MonkeyPatch, unavailable: str
) -> None:
    """Reject unavailable viewport context while retaining a readable simulation resource."""
    from fakes import STAGE, opener
    from isaacsim.application.host.impl.service import AppHost
    from isaacsim.application.host.impl.viewports import ViewportSpec

    scene = tmp_path / "viewport-errors.usda"
    scene.write_text(STAGE + '\ndef Camera "Free" {}\ndef Camera "Scene" {}\n')
    with AppHost(
        open_world=opener,
        scene=str(scene),
        viewports=[ViewportSpec(index=0, product="/Render/Product", camera="/Free")],
    ) as host:
        actor = session(host)
        host.sessions.get(actor).view_indices = (0,)
        host.viewports.assign_view(0, actor)
        host.viewports.set_demand(0, "test", True, owner=actor)
        assert call(host, "POST", f"/viewport?session={actor}&view=0", {"camera": "/Scene"})[0] == 200
        data_route = resource(host)
        body = update(
            ["/Scene"],
            ["omni:xform"],
            [{"packed_matrix4d": {"values": [[1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 1, 2, 3, 1]]}}],
        )
        with monkeypatch.context() as patch:
            if unavailable == "no_manager":
                patch.setattr(host, "client_views", None)
            elif unavailable == "unknown_view":
                host.sessions.get(actor).view_indices = ()
            elif unavailable == "inactive":
                host.viewports.set_demand(0, "test", False, owner=actor)
            else:
                host.viewports.assign_view(0, session(host))
            status, error = call(host, "POST", data_route + f":write?session={actor}&camera_view=0", body)
        assert (status, error["code"], error["details"]["reason"]) == (
            412,
            "PRECONDITION_FAILED",
            "viewport_unavailable",
        )
        assert call(host, "POST", data_route + ":read-simulation-time", {})[0] == 200
        assert latest(host, ["size"])["result_sets"][0]["columns"][1]["packed_double"]["values"] == [1.0]
        assert host.simulation.status()["failure"] is None


def test_scene_navigation_resolves_the_client_local_view_to_its_physical_slot(tmp_path: object) -> None:
    """A client-local camera_view addresses the caller's physical slot, never the slot with the same number."""
    from fakes import STAGE, opener
    from isaacsim.application.host.impl.service import AppHost
    from isaacsim.application.host.impl.viewports import ViewportSpec

    scene = tmp_path / "local-views.usda"
    scene.write_text(STAGE + '\ndef Camera "Free0" {}\ndef Camera "Free1" {}\ndef Camera "Scene" {}\n')
    with AppHost(
        open_world=opener,
        scene=str(scene),
        viewports=[
            ViewportSpec(index=0, product="/Render/Product0", camera="/Free0"),
            ViewportSpec(index=1, product="/Render/Product1", camera="/Free1"),
        ],
    ) as host:
        actor, other = session(host), session(host)
        # Local view 0 of the actor is physical slot 1; physical slot 0 belongs to another session.
        host.sessions.get(actor).view_indices = (1,)
        host.sessions.get(other).view_indices = (0,)
        for physical, owner in ((1, actor), (0, other)):
            host.viewports.assign_view(physical, owner)
            host.viewports.set_demand(physical, "test", True, owner=owner)
        assert call(host, "POST", f"/viewport?session={actor}&view=0", {"camera": "/Scene"})[0] == 200
        assert host.viewports.navigation_camera(actor, 1).bound_camera == "/Scene"
        assert host.viewports.navigation_camera(other, 0).bound_camera == ""
        body = update(
            ["/Scene"],
            ["omni:xform"],
            [{"packed_matrix4d": {"values": [[1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 1, 2, 3, 1]]}}],
        )
        route = resource(host) + f":write?session={actor}"
        assert call(host, "POST", route + "&camera_view=0", body) == (200, {})
        status, error = call(host, "POST", route + "&camera_view=1", body)
        assert (status, error["details"]["reason"]) == (412, "viewport_unavailable")
        # The other session's local view 0 is physical slot 0, which has no binding to /Scene.
        status, _ = call(host, "POST", resource(host) + f":write?session={other}&camera_view=0", body)
        assert status == 412


MATRIX = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 1, 2, 3, 1]


@pytest.mark.parametrize(
    ("camera_view", "body", "message"),
    [
        ("-1", update(["/Scene"], ["omni:xform"], [{"packed_matrix4d": {"values": [MATRIX]}}]), "nonnegative"),
        (
            "0",
            update(["/Scene", "/World"], ["omni:xform"], [{"packed_matrix4d": {"values": [MATRIX, MATRIX]}}]),
            "one camera matrix",
        ),
        ("0", update(["/Scene"], ["size"], [{"packed_double": {"values": [2.0]}}]), "local matrix4d"),
    ],
)
def test_malformed_scene_navigation_is_an_invalid_argument(
    tmp_path: object, camera_view: str, body: dict, message: str
) -> None:
    """A navigation write needs a viewport index and exactly one camera's ``omni:xform`` matrix.

    Args:
        tmp_path: Directory for the scene.
        camera_view: The request's ``camera_view`` parameter.
        body: The write request.
        message: Text the refusal names.
    """
    from fakes import STAGE, opener
    from isaacsim.application.host.impl.service import AppHost

    scene = tmp_path / "navigation-requests.usda"
    scene.write_text(STAGE + '\ndef Camera "Scene" {}\n')
    with AppHost(open_world=opener, scene=str(scene)) as host:
        actor = session(host)
        before = latest(host, ["size"])
        status, error = call(host, "POST", resource(host) + f":write?session={actor}&camera_view={camera_view}", body)
        assert (status, error["code"]) == (400, "INVALID_ARGUMENT")
        assert message in error["message"]
        assert latest(host, ["size"]) == before


def test_a_typeless_camera_parent_reads_as_a_row_for_client_navigation(tmp_path: object) -> None:
    """A typeless ancestor still answers a client's transform read, so a camera below it can be navigated."""
    from fakes import opener
    from isaacsim.application.host.impl.service import AppHost
    from test_worldstate import read_body

    scene = tmp_path / "typeless.usda"
    scene.write_text(SIMULATION_STAGE_HEADER + 'def "World" {\n    def Camera "Camera" {}\n}\n')
    with AppHost(open_world=opener, scene=str(scene)) as host:
        # The attributes the client's worldTransforms reads for a camera and its ancestors.
        names = [
            "usd-prim-type",
            "omni:fabric:worldMatrix",
            "omni:xform",
            "omni:resetXformStack",
            "size",
            "radius",
            "extent",
            "focusDistance",
        ]
        at = call(host, "POST", resource(host) + ":read-simulation-time", {})[1]["simulation_time_ns"]
        status, result = call(host, "POST", resource(host) + ":read", read_body(at, names, ["/World", "/World/Camera"]))
        assert status == 200, result
        paths = {
            path
            for group in result["result_sets"]
            for path in group["columns"][group["attributes"].index("usd-path")]["packed_string"]["values"]
        }
        assert paths == {"/World", "/World/Camera"}, result
