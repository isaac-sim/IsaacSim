# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""World-state requests over real HTTP and the CPU simulation: readback, validation, predicates, errors."""

from __future__ import annotations

import os
import shutil
import subprocess
import time
from collections.abc import Callable, Iterator
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from pathlib import Path
from typing import Any

import pytest
from fakes import STAGE, call, opener, session
from isaacsim.application.client import renderer_directory
from isaacsim.application.host.impl.service import AppHost
from isaacsim.application.host.impl.transport import ReloadingError
from isaacsim.application.host.impl.world import World
from isaacsim.simulation import RationalRate
from isaacsim.viewports.authoring import AuthoringSession
from test_service import property_body, write_path


@pytest.fixture
def world_host(tmp_path: Path, request: pytest.FixtureRequest) -> Iterator[AppHost]:
    """Open an isolated world, optionally retaining durable edits across resets."""
    scene = tmp_path / "world.usda"
    scene.write_text(STAGE)
    authoring = AuthoringSession(str(scene)) if getattr(request, "param", False) else None

    def open_world(scene: str, wake: Callable[[], None]) -> World:
        """Attach the same durable edit layer to each replacement world."""
        if authoring is None:
            return opener(scene, wake)
        world = World.open(
            authoring.compose(Path(scene).read_text()), scene=scene, rate=RationalRate(60), on_capture_submit=wake
        )
        world.authoring = authoring
        world.authoring_revision = authoring.revision
        return world

    with AppHost(open_world=open_world, scene=str(scene)) as host:
        yield host


@pytest.fixture(scope="module")
def shared_world_host(tmp_path_factory: pytest.TempPathFactory) -> Iterator[AppHost]:
    """Share one CPU world among these read-only requests; only the step test advances its time."""
    scene = tmp_path_factory.mktemp("worldstate") / "world.usda"
    scene.write_text(STAGE)
    with AppHost(open_world=opener, scene=str(scene)) as host:
        yield host


def simulation_route(host: AppHost) -> str:
    """Discover the route for the current simulation.

    Args:
        host: Running simulation host.

    Returns:
        Simulation route.
    """
    data = call(host, "GET", "/simulations")[1]["simulations"][0]
    return f"/simulations/{data['simulation_id']}"


def resource(host: AppHost) -> str:
    """Discover the world-state route for the current simulation.

    Args:
        host: Running simulation host.

    Returns:
        World-state route prefix.
    """
    return simulation_route(host) + "/world-state"


def read_body(at: int, names: list[str], paths: list[str] | None = None) -> dict:
    """Build a projected standard read."""
    return {
        "read": {
            "select": ["usd-path", *names],
            "simulation_time_range": {"simulation_time_ns": at},
            "filter": {
                "predicates": [
                    {
                        "attribute": "usd-path",
                        "op": "IN",
                        "values": {"packed_string": {"values": paths or ["/World/Cube"]}},
                    }
                ]
            },
        }
    }


def test_authored_values_have_actual_publication_times(world_host: AppHost) -> None:
    """Standard reads expose an author's value and its publication time, not the read time."""
    host = world_host
    control_route, actor = simulation_route(host), session(host)
    route = control_route + "/world-state"
    before = call(host, "POST", route + ":read-simulation-time", {})[1]["simulation_time_ns"]
    status, receipt = call(
        host,
        "POST",
        write_path(host, actor),
        property_body("/World/Cube", "xformOp:translate", [4, 5, 6], "double3"),
    )
    assert status == 200, receipt
    at = call(host, "POST", route + ":read-simulation-time", {})[1]["simulation_time_ns"]
    status, result = call(host, "POST", route + ":read", read_body(at, ["xformOp:translate"]))
    assert status == 200, result
    group = result["result_sets"][0]
    assert before < group["simulation_time_ns"] <= at
    assert group["columns"][1] == {"packed_double3": {"values": [[4, 5, 6]]}}
    assert call(host, "GET", "/state")[1]["sim_time_ns"] in (0, "0")


def test_reads_serve_published_values_sparsely_with_their_own_publication_times(tmp_path: Path) -> None:
    """Serve what the shared handler serves, each value at its own publication time, one set per attribute.

    An unauthored dome light radius is served as its schema fallback when the light is read alone, and stays out of
    HAS filters; a HAS on a computed pose is refused. A value written earlier keeps its earlier publication time after
    a later write, and the two come back in separate result sets, with scalars in the shape World State stores them.
    """
    scene = tmp_path / "world.usda"
    scene.write_text(STAGE + '\ndef DomeLight "Dome"\n{\n}\n')
    names = ["size", "guideRadius", "xformOp:translate", "inputs:intensity"]
    prims = ["/World/Cube", "/Dome"]

    def has(at: int, name: str) -> list[str]:
        """Paths an unfiltered read with a HAS predicate returns."""
        body = {
            "read": {
                "select": ["usd-path"],
                "simulation_time_range": {"simulation_time_ns": at},
                "filter": {"predicates": [{"attribute": name, "op": "HAS"}]},
            }
        }
        status, result = call(host, "POST", route + ":read", body)
        assert status == 200, result
        return paths_of(result)

    with AppHost(open_world=opener, scene=str(scene)) as host:
        route, actor = resource(host), session(host)
        at = watermark(host)
        status, result = call(host, "POST", route + ":read", read_body(at, names, prims))
        assert status == 200, result
        assert {(tuple(group["attributes"]), group["simulation_time_ns"]) for group in result["result_sets"]} == {
            (("usd-path", "size"), 0),
            (("usd-path", "xformOp:translate"), 0),
            (("usd-path", "inputs:intensity"), 0),
        }
        status, result = call(host, "POST", route + ":read", read_body(at, ["guideRadius"], ["/Dome"]))
        assert status == 200, result
        assert result["result_sets"] == [
            {
                "simulation_time_ns": 0,
                "attributes": ["usd-path", "guideRadius"],
                "columns": [{"packed_string": {"values": ["/Dome"]}}, {"packed_float": {"values": [100000.0]}}],
            }
        ]
        assert has(at, "guideRadius") == []
        # The simulation's own read derives this pose, so a filter on it cannot be evaluated at a time.
        body = filtered(at, ["usd-path"], [predicate("rigid-body:transforms", "HAS")])
        assert call(host, "POST", route + ":read", body)[0] == 501
        assert has(at, "inputs:intensity") == ["/Dome"]

        for name, value, kind in (("xformOp:translate", [4, 5, 6], "double3"), ("size", 7, "double")):
            update = property_body("/World/Cube", name, value, kind)
            status, receipt = call(host, "POST", write_path(host, actor), update)
            assert status == 200, receipt
        at = watermark(host)
        status, result = call(host, "POST", route + ":read", read_body(at, names, prims))
        assert status == 200, result
        sets = {
            (group["columns"][0]["packed_string"]["values"][0], tuple(group["attributes"][1:])): group
            for group in result["result_sets"]
        }
        size, translate = sets[("/World/Cube", ("size",))], sets[("/World/Cube", ("xformOp:translate",))]
        assert set(sets) == {
            ("/World/Cube", ("size",)),
            ("/World/Cube", ("xformOp:translate",)),
            ("/Dome", ("inputs:intensity",)),
        }
        assert 0 < translate["simulation_time_ns"] < size["simulation_time_ns"] <= at
        assert size["columns"][1] == {"packed_double": {"values": [7.0]}}
        assert translate["columns"][1] == {"packed_double3": {"values": [[4.0, 5.0, 6.0]]}}
        assert sets[("/Dome", ("inputs:intensity",))]["simulation_time_ns"] == 0
        assert has(at, "guideRadius") == []

        # Omitting the end returns the read watermark and preserves each value's own publication time.
        latest = read_body(at, names, prims)
        del latest["read"]["simulation_time_range"]
        assert call(host, "POST", route + ":read", latest) == (200, {"read_watermark_ns": at, **result})
        status, error = call(host, "POST", route + ":read", read_body(0, ["size"], ["/World/Cube"]))
        assert (status, error["code"]) == (416, "OUT_OF_RANGE")

        # A read of changes from the current time drops both values, which were published before it, and the prim.
        body = read_body(at, names, ["/World/Cube"])
        body["read"]["simulation_time_range"]["start_simulation_time_ns"] = at
        status, result = call(host, "POST", route + ":read", body)
        assert (status, result) == (200, {"result_sets": []})


def test_standard_errors_and_hierarchy(world_host: AppHost) -> None:
    """Validate sparse projections, hierarchy, resource identity, and temporal errors."""
    host = world_host
    route = resource(host)
    at = call(host, "POST", route + ":read-simulation-time", {})[1]["simulation_time_ns"]
    status, result = call(host, "POST", route + ":read", read_body(at, ["usd-children"], ["/"]))
    assert status == 200, result
    assert "/World" in result["result_sets"][0]["columns"][1]["packed_string_array"]["values"][0]
    status, error = call(host, "POST", route + ":read", read_body(at + 1, ["size"]))
    assert (status, error["code"]) == (412, "PRECONDITION_FAILED")
    status, error = call(host, "POST", route + ":write", {})
    assert (status, error["code"]) == (401, "UNAUTHENTICATED")
    assert call(host, "POST", "/simulations/stale/world-state:read", read_body(at, []))[0] == 404
    body = read_body(at, ["size"])
    body["read"]["simulation_time_range"]["start_simulation_time_ns"] = 0
    status, error = call(host, "POST", route + ":read", body)
    assert (status, error["code"]) == (416, "OUT_OF_RANGE")
    status, result = call(
        host,
        "POST",
        route + ":read",
        read_body(at, ["size", "missing"], ["/World/Cube", "/Absent"]),
    )
    assert status == 200, result
    assert all("missing" not in entry["attributes"] for entry in result["result_sets"])


def watermark(host: AppHost) -> int:
    """Read the sealed simulation time."""
    return call(host, "POST", resource(host) + ":read-simulation-time", {})[1]["simulation_time_ns"]


def predicate(attribute: str, op: str, *paths: str, **extra: Any) -> dict:
    """Build one filter predicate, with string operands when paths are given."""
    entry: dict[str, Any] = {"attribute": attribute, "op": op, **extra}
    if paths:
        entry["values"] = {"packed_string": {"values": list(paths)}}
    return entry


def filtered(at: int, names: list[str], predicates: Any) -> dict:
    """Build a projected read with an explicit predicate list."""
    return {
        "read": {
            "select": names,
            "simulation_time_range": {"simulation_time_ns": at},
            "filter": {"predicates": predicates},
        }
    }


def test_per_attribute_watermarks_are_unsupported(shared_world_host: AppHost) -> None:
    """Refuse a watermark request that names attributes."""
    route = resource(shared_world_host)
    status, error = call(shared_world_host, "POST", route + ":read-simulation-time", {"attributes": ["size"]})
    assert (status, error["code"]) == (501, "NOT_SUPPORTED")


def test_read_request_shape_errors(shared_world_host: AppHost) -> None:
    """Reject requests that do not name exactly one of read or iterator, or that name an iterator."""
    route, at = resource(shared_world_host), watermark(shared_world_host)
    valid = read_body(at, [])
    for body, message in (
        ({**valid, "iterator": "x"}, "exactly one"),
        ({"iterator": "x"}, "no outstanding iterators"),
    ):
        status, error = call(shared_world_host, "POST", route + ":read", body)
        assert (status, error["code"]) == (400, "INVALID_ARGUMENT")
        assert message in error["message"]


@pytest.mark.parametrize(
    ("mutate", "status", "code", "message"),
    [
        (
            lambda read: read.update(select=["size", "size"]),
            400,
            "INVALID_ARGUMENT",
            "duplicates",
        ),
        (
            lambda read: read.update(coalesce_deltas="yes"),
            400,
            "INVALID_ARGUMENT",
            "must be a boolean",
        ),
        (
            lambda read: read.update(coalesce_deltas=True),
            501,
            "NOT_SUPPORTED",
            "Delta coalescing",
        ),
        (
            lambda read: read.update(filter={"predicates": {}}),
            400,
            "INVALID_ARGUMENT",
            "must be an array",
        ),
        (
            lambda read: read.update(simulation_time_range={"simulation_time_ns": 0, "start_simulation_time_ns": 1}),
            400,
            "INVALID_ARGUMENT",
            "start time must not exceed",
        ),
        (lambda read: read.update(select=["*"]), 501, "NOT_SUPPORTED", "All-attribute projections"),
        (lambda read: read.update(select=["usd-path", "siz*"]), 400, "INVALID_ARGUMENT", "is a pattern"),
    ],
    ids=[
        "duplicate-select",
        "bad-coalesce",
        "coalesce",
        "predicates-not-list",
        "start-after-end",
        "all-attributes",
        "name-pattern",
    ],
)
def test_read_option_errors(shared_world_host: AppHost, mutate: Any, status: int, code: str, message: str) -> None:
    """Reject invalid or unsupported read options with the matching standard error."""
    body = read_body(watermark(shared_world_host), ["size"])
    mutate(body["read"])
    answer, error = call(shared_world_host, "POST", resource(shared_world_host) + ":read", body)
    assert (answer, error["code"]) == (status, code)
    assert message in error["message"]


@pytest.mark.parametrize(
    ("predicates", "status", "code", "message"),
    [
        (
            [predicate("size", "HAS", negate="no")],
            400,
            "INVALID_ARGUMENT",
            "negate must be a boolean",
        ),
        ([predicate("size", "HAS", negate=True)], 501, "NOT_SUPPORTED", "Negated"),
        (
            [predicate("size", "HAS", "/World")],
            400,
            "INVALID_ARGUMENT",
            "HAS does not accept operands",
        ),
        (
            [predicate("usd-path", "IN", "World/Cube")],
            400,
            "INVALID_ARGUMENT",
            "absolute paths",
        ),
        (
            [predicate("usd-path", "IN")],
            400,
            "INVALID_ARGUMENT",
            "A value column must contain",
        ),
        (
            [predicate("size", "NEAR", "/World")],
            400,
            "INVALID_ARGUMENT",
            "Unknown filter operation",
        ),
        (
            [predicate("size", "GT", "/World")],
            501,
            "NOT_SUPPORTED",
            "Only HAS and usd-path IN",
        ),
        (
            [predicate("size", "IN", "/World")],
            501,
            "NOT_SUPPORTED",
            "Only HAS and usd-path IN",
        ),
        ([predicate("*", "HAS")], 400, "INVALID_ARGUMENT", "is a pattern"),
        ([predicate("siz*", "HAS")], 400, "INVALID_ARGUMENT", "is a pattern"),
    ],
    ids=[
        "negate-type",
        "negate",
        "has-operands",
        "relative-path",
        "no-operands",
        "unknown-op",
        "gt",
        "other-in",
        "has-all",
        "has-pattern",
    ],
)
def test_predicate_errors(shared_world_host: AppHost, predicates: list, status: int, code: str, message: str) -> None:
    """Reject malformed, negated, and unsupported predicates with structured errors."""
    body = filtered(watermark(shared_world_host), ["usd-path"], deepcopy(predicates))
    answer, error = call(shared_world_host, "POST", resource(shared_world_host) + ":read", body)
    assert (answer, error["code"]) == (status, code)
    assert message in error["message"]


def paths_of(result: dict) -> list[str]:
    """Collect the prim paths in a projected result."""
    return sorted(
        path
        for group in result["result_sets"]
        for path in group["columns"][group["attributes"].index("usd-path")]["packed_string"]["values"]
    )


def test_unfiltered_reads_search_the_whole_hierarchy(shared_world_host: AppHost) -> None:
    """Walk every prim below the pseudo-root when no path predicate is given."""
    status, result = call(
        shared_world_host,
        "POST",
        resource(shared_world_host) + ":read",
        filtered(watermark(shared_world_host), ["usd-path"], []),
    )
    assert status == 200, result
    assert {"/World", "/World/Cube"} <= set(paths_of(result))


def test_has_predicates_keep_only_prims_with_the_attribute(shared_world_host: AppHost) -> None:
    """Combine a hierarchy walk with HAS so only prims carrying the attribute remain."""
    route, at = resource(shared_world_host), watermark(shared_world_host)
    status, result = call(
        shared_world_host,
        "POST",
        route + ":read",
        filtered(at, ["usd-path"], [predicate("size", "HAS")]),
    )
    assert status == 200, result
    assert paths_of(result) == ["/World/Cube"]
    status, result = call(
        shared_world_host,
        "POST",
        route + ":read",
        filtered(at, ["usd-path"], [predicate("missing", "HAS")]),
    )
    assert (status, result) == (200, {"result_sets": []})


def test_repeated_path_predicates_intersect(shared_world_host: AppHost) -> None:
    """Intersect the operands of repeated usd-path IN predicates."""
    route, at = resource(shared_world_host), watermark(shared_world_host)
    predicates = [
        predicate("usd-path", "IN", "/World", "/World/Cube", "/World"),
        predicate("usd-path", "IN", "/World/Cube", "/Absent"),
    ]
    status, result = call(shared_world_host, "POST", route + ":read", filtered(at, ["usd-path"], predicates))
    assert status == 200, result
    assert paths_of(result) == ["/World/Cube"]


def test_prims_are_listed_by_path_only_when_only_the_path_is_selected(shared_world_host: AppHost) -> None:
    """A prim without the selected values is left out; a read of ``usd-path`` alone lists the prims."""
    route, at = resource(shared_world_host), watermark(shared_world_host)
    status, result = call(shared_world_host, "POST", route + ":read", read_body(at, ["missing"], ["/World/Cube"]))
    assert (status, result) == (200, {"result_sets": []})
    status, result = call(shared_world_host, "POST", route + ":read", read_body(at, [], ["/World/Cube", "/World"]))
    assert status == 200, result
    assert [group["attributes"] for group in result["result_sets"]] == [["usd-path"]]
    assert paths_of(result) == ["/World", "/World/Cube"]


def test_start_time_skips_values_published_earlier(shared_world_host: AppHost) -> None:
    """Omit values whose publication time precedes the requested start of the range."""
    route, actor = resource(shared_world_host), session(shared_world_host)
    assert (
        call(
            shared_world_host,
            "POST",
            simulation_route(shared_world_host) + f":step?session={actor}",
            {"count": 2},
        )[0]
        == 202
    )
    deadline = time.monotonic() + 5
    while watermark(shared_world_host) == 0 and time.monotonic() < deadline:
        time.sleep(0.01)
    at = watermark(shared_world_host)
    assert at > 0
    body = read_body(at, ["size"])
    body["read"]["simulation_time_range"]["start_simulation_time_ns"] = at
    status, result = call(shared_world_host, "POST", route + ":read", body)
    assert status == 200, result
    assert all("size" not in group["attributes"] for group in result["result_sets"])
    body["read"]["simulation_time_range"].pop("start_simulation_time_ns")
    status, result = call(shared_world_host, "POST", route + ":read", body)
    assert status == 200, result
    assert any("size" in group["attributes"] for group in result["result_sets"])


def test_non_object_world_state_body_is_an_invalid_argument(
    shared_world_host: AppHost,
) -> None:
    """Report an unparsable request body as INVALID_ARGUMENT rather than a transport error."""
    status, error = call(shared_world_host, "POST", resource(shared_world_host) + ":read", [1, 2])
    assert (status, error["code"]) == (400, "INVALID_ARGUMENT")
    assert error["message"] == "request body must be a JSON object"


@pytest.mark.parametrize(
    ("failure", "status", "code"),
    [
        (ReloadingError("scene is loading"), 503, "UNAVAILABLE"),
        (RuntimeError("world failed"), 412, "PRECONDITION_FAILED"),
    ],
)
def test_world_unavailability_maps_to_standard_errors(
    shared_world_host: AppHost,
    monkeypatch: pytest.MonkeyPatch,
    failure: Exception,
    status: int,
    code: str,
) -> None:
    """Map a reloading world to 503 and any other runtime failure to 412."""
    route = resource(shared_world_host)

    def unavailable(*_args: Any, **_kwargs: Any) -> Any:
        raise failure

    monkeypatch.setattr(shared_world_host.simulation, "data_access", unavailable)
    answer, error = call(shared_world_host, "POST", route + ":read-simulation-time", {})
    assert (answer, error["code"], error["message"]) == (status, code, str(failure))


def test_data_reads_are_not_starved_by_back_to_back_steps(world_host: AppHost, monkeypatch: pytest.MonkeyPatch) -> None:
    """Serve queued HTTP reads between steps even when rendering exceeds the frame budget."""
    host = world_host
    control_route, actor = simulation_route(host), session(host)
    route = control_route + "/world-state"
    original_step = host.simulation._step

    def slow_step(*args: object, **kwargs: object) -> None:
        """Keep the loop behind schedule so it has no pacing sleep between steps."""
        time.sleep(0.025)
        original_step(*args, **kwargs)

    monkeypatch.setattr(host.simulation, "_step", slow_step)
    call(host, "POST", control_route + f":resume?session={actor}", {})
    time.sleep(0.1)
    before = host.simulation.progress.steps
    with ThreadPoolExecutor(max_workers=1) as worker:
        try:
            for _ in range(5):
                status, watermark = worker.submit(call, host, "POST", route + ":read-simulation-time", {}).result(1)
                assert status == 200, watermark
                status, result = worker.submit(
                    call,
                    host,
                    "POST",
                    route + ":read",
                    read_body(watermark["simulation_time_ns"], ["usd-children", "size"], ["/World", "/World/Cube"]),
                ).result(1)
                assert status == 200 and result["result_sets"], result
            assert host.simulation.progress.steps > before, "data reads must also let simulation advance"
        finally:
            call(host, "POST", control_route + f":pause?session={actor}", {})


@pytest.mark.parametrize("world_host", [False, True], indirect=True, ids=["runtime", "authoring"])
def test_browser_client_reads_and_writes_against_real_host(world_host: AppHost) -> None:
    """Exercise the shipped JS client against the CPU host, including runtime visibility during Play."""
    node = shutil.which("node")
    if node is None:
        pytest.skip("Node is required for the browser client integration test")
    module = renderer_directory() / "api.js"
    script = """
import assert from 'node:assert/strict';
const api = await import(process.env.OV_SIM_CLIENT_MODULE);
api.configure(process.env.OV_SIM_HOST_URL, process.env.OV_SIM_HOST_TOKEN);
await api.connect();
const tree = await api.stage.readHierarchy();
assert.equal(tree.root.path, '/');
assert.deepEqual(tree.root.children.map(node => node.path), ['/World']);
assert.equal(tree.root.children[0].children[0].type_name, 'Cube');
const snapshot = await api.worldState.readSimulationTime();
const data = await api.worldState.read(['/World/Cube'], ['size', 'xformOp:translate'], snapshot);
assert.equal(data.simulationId, snapshot.simulationId);
assert.equal(data.time, snapshot.time);
assert.equal(data.rows['/World/Cube'].size, 1);
assert.deepEqual(data.rows['/World/Cube']['xformOp:translate'], [0, 0, 3]);
assert(data.publicationTimes['/World/Cube'].size <= data.time);
const prim = await api.properties.inspect(['/World/Cube']);
assert.equal(prim.attributes.find(row => row.name === 'size').value, 1);
await api.writeProperty('/World/Cube', 'size', 2.5);
assert.equal((await api.properties.inspect(['/World/Cube'])).attributes.find(row => row.name === 'size').value, 2.5);
await api.writeProperty('/World/Cube', 'xformOp:translate', [4, 5, 6]);
assert.deepEqual((await api.properties.inspect(['/World/Cube'])).attributes.find(row => row.name === 'xformOp:translate').value, [4, 5, 6]);
const authored = (await api.editing(['/World/Cube'])).authoring;
await api.writeProperty('/World/Cube', 'visibility', 'invisible');
for (const [verb, runState] of [['play', 'playing'], ['pause', 'paused']]) {
  await api.submit(verb);
  for (let attempt = 0; attempt < 200; attempt++) {
    if ((await api.state()).run_state === runState) break;
    await new Promise(resolve => setTimeout(resolve, 25));
  }
  assert.equal((await api.state()).run_state, runState);
  for (const visibility of ['invisible', 'inherited']) {
    const receipt = await api.writeProperty('/World/Cube', 'visibility', visibility);
    assert.equal(receipt.applied, true);
    const values = await api.worldState.read(['/World/Cube'], ['visibility']);
    assert.equal(values.rows['/World/Cube'].visibility, visibility);
    assert.equal((await api.state()).run_state, runState);
  }
  await assert.rejects(api.writeProperty('/World/Cube', 'visibility', 'visible'), { code: 'INVALID_ARGUMENT' });
  await api.writeProperty('/World/Cube', 'size', 3);
  assert.equal((await api.worldState.read(['/World/Cube'], ['size'])).rows['/World/Cube'].size, 3);
}
const generation = (await api.state()).generation;
await api.submit('stop');
let stopped;
for (let attempt = 0; attempt < 200; attempt++) {
  stopped = await api.state();
  if (stopped.generation > generation && !stopped.scene.loading && !stopped.resetting) break;
  await new Promise(resolve => setTimeout(resolve, 25));
}
assert(stopped.generation > generation && !stopped.scene.loading && !stopped.resetting);
const resetTree = await api.stage.readHierarchy();
assert.equal(resetTree.root.children[0].path, '/World');
assert.equal(resetTree.root.children[0].children[0].path, '/World/Cube');
const resetValues = await api.worldState.read(['/World/Cube'], ['visibility']);
assert.equal(resetValues.rows['/World/Cube'].visibility, authored ? 'invisible' : 'inherited');
"""
    completed = subprocess.run(
        [node, "--input-type=module", "-e", script],
        capture_output=True,
        text=True,
        timeout=30,
        env={
            **os.environ,
            "OV_SIM_CLIENT_MODULE": module.as_uri(),
            "OV_SIM_HOST_URL": world_host.url,
            "OV_SIM_HOST_TOKEN": world_host.token,
        },
    )
    assert completed.returncode == 0, completed.stdout + completed.stderr


@pytest.mark.parametrize(
    ("code", "details", "absent"),
    [
        ("INVALID_ARGUMENT", {"absent": "prim", "path": "/Missing"}, True),
        ("INVALID_ARGUMENT", {"absent": "attribute", "path": "/Missing"}, True),
        ("INVALID_ARGUMENT", {}, False),
        ("NOT_FOUND", {}, False),
        # The absence detail marks an absence only with INVALID_ARGUMENT.
        ("NOT_FOUND", {"absent": "prim", "path": "/Missing"}, False),
    ],
)
def test_only_absent_reads_are_omitted(code: str, details: dict, absent: bool) -> None:
    """Omit values a backend reports as absent, and surface every other read failure."""
    from types import SimpleNamespace

    from isaacsim.application.host.impl.transport import ServiceError
    from isaacsim.application.host.impl.worldstate import WorldState
    from isaacsim.common.exceptions import StatusCode, StatusError

    def read_with_timestamps(paths: list[str], name: str, time: int) -> None:
        raise StatusError("No prim at path '/Missing'", getattr(StatusCode, code), details)

    state = WorldState(
        SimpleNamespace(
            published=SimpleNamespace(read_with_timestamps=read_with_timestamps),
            simulation=SimpleNamespace(current_time=0),
        )
    )
    if absent:
        assert state._read("/Missing", "mass", 0) is None  # noqa: SLF001 - projection helper
    else:
        with pytest.raises(ServiceError):
            state._read("/Missing", "mass", 0)  # noqa: SLF001 - projection helper


@pytest.mark.parametrize(
    ("code", "details", "status"),
    [
        ("INVALID_ARGUMENT", {"absent": "prim", "path": "/Missing"}, 404),
        ("INVALID_ARGUMENT", {}, 400),
        ("NOT_FOUND", {"absent": "prim", "path": "/Missing"}, 404),
        ("PRECONDITION_FAILED", {"absent": "prim", "path": "/Missing"}, 412),
    ],
)
def test_native_error_answers_an_absent_read_404(code: str, details: dict, status: int) -> None:
    """An absent read keeps the HTTP API's 404; other failures map by code, whatever their details."""
    from isaacsim.application.host.impl.worldstate import native_error
    from isaacsim.common.exceptions import StatusCode, StatusError

    assert native_error(StatusError("failed", getattr(StatusCode, code), details)).status == status


def test_sources_without_a_clock_report_latest_values_at_the_requested_time() -> None:
    """A world without a simulation clock, such as one over an authoring context, is dated at the requested time."""
    from types import SimpleNamespace

    from isaacsim.application.host.impl.worldstate import WorldState
    from isaacsim.common.exceptions import StatusCode, StatusError

    def read_with_timestamps(paths: list[str], name: str, time: int) -> None:
        raise AssertionError("Publication times of a clockless source are not in the requested time domain")

    def read(paths: list[str], name: str) -> Any:
        if name == "mass":
            raise StatusError("No value for attribute 'mass'", StatusCode.INVALID_ARGUMENT, {"absent": "attribute"})
        return [[2.0]]

    state = WorldState(SimpleNamespace(published=SimpleNamespace(read_with_timestamps=read_with_timestamps, read=read)))
    assert state._read("/Cube", "size", 7) == ([[2.0]], 7, None)  # noqa: SLF001 - projection helper
    assert state._read("/Cube", "mass", 7) is None  # noqa: SLF001 - projection helper

    def untimed(paths: list[str], name: str, time: int) -> None:
        raise StatusError("Publication timestamps are unavailable", StatusCode.NOT_SUPPORTED)

    # A clocked source that cannot report publication times, such as a simulation view, reads the same way.
    view = SimpleNamespace(read_with_timestamps=untimed, read=read)
    world = SimpleNamespace(published=view, simulation=SimpleNamespace(current_time=9))
    assert WorldState(world)._read("/Cube", "size", 7) == ([[2.0]], 7, None)  # noqa: SLF001 - projection helper


def test_clocked_readers_with_only_read_report_latest_values_at_the_requested_time() -> None:
    """A clocked world whose reader provides only ``read(paths, name)`` filters and serves its latest values.

    Both the ``HAS`` check and the projection read without a time, and the values are dated at the requested time.
    """
    from types import SimpleNamespace

    import numpy as np
    from isaacsim.application.host.impl.worldstate import WorldState

    class ReadOnly:
        """The smallest reader the PublishedReader protocol allows: ``read(paths, name)`` and nothing else."""

        def __init__(self) -> None:
            self.calls: list[tuple[list[str], str]] = []

        def read(self, paths: list[str], name: str, /) -> np.ndarray:
            self.calls.append((list(paths), name))
            return np.full((1, 1), 2.0, np.float64)

    reader = ReadOnly()
    world = SimpleNamespace(
        published=reader, simulation=SimpleNamespace(current_time=30), current_time=30, authoring=None
    )
    paths = {"attribute": "usd-path", "op": "IN", "values": {"packed_string": {"values": ["/Cube"]}}}
    request = {
        "select": ["usd-path", "size"],
        "filter": {"predicates": [paths, {"attribute": "size", "op": "HAS"}]},
        "simulation_time_range": {"simulation_time_ns": 20},
    }
    [result_set] = WorldState(world).read({"read": request})["result_sets"]
    assert (result_set["simulation_time_ns"], result_set["attributes"]) == (20, ["usd-path", "size"])
    assert reader.calls == [(["/Cube"], "size"), (["/Cube"], "size")]


def test_presence_checks_read_values_without_publication_times() -> None:
    """A HAS predicate checks presence with plain reads, which need no publication time, at the requested time."""
    from types import SimpleNamespace

    from isaacsim.application.host.impl.worldstate import WorldState
    from isaacsim.common.exceptions import StatusCode, StatusError

    def read_with_timestamps(paths: list[str], name: str, time: int) -> None:
        raise AssertionError("A presence check needs no publication time")

    times: list[int | None] = []

    def read(paths: list[str], name: str, time: int | None = None) -> list[list[float]]:
        times.append(time)
        if paths[0] == "/Missing":
            raise StatusError("No value", StatusCode.INVALID_ARGUMENT, {"absent": "attribute"})
        return [[1.0]]

    source = SimpleNamespace(read_with_timestamps=read_with_timestamps, read=read)
    clock = SimpleNamespace(current_time=30)
    state = WorldState(SimpleNamespace(published=source, simulation=clock, current_time=30, authoring=None))
    assert state._paths(["/Cube", "/Missing"], ["mass"], 20) == ["/Cube"]  # noqa: SLF001 - projection helper
    assert times == [20, 20]


def test_attributes_of_one_prim_published_at_different_times_come_back_in_separate_sets() -> None:
    """Group a prim's attributes by the time its own value of each was published: one result set per time.

    The clock is the simulation's lifecycle: the published source has none of its own, as a context has none.
    """
    from types import SimpleNamespace

    import numpy as np
    from isaacsim.application.host.impl.worldstate import WorldState

    published = {("/Cube", "mass"): (2.0, 10), ("/Cube", "size"): (3.0, 20), ("/Cube", "width"): (4.0, 10)}

    def read_with_timestamps(paths: list[str], name: str, time: int) -> tuple[np.ndarray, list[int]]:
        value, written = published[(paths[0], name)]
        return np.array([[value]]), [written]

    source = SimpleNamespace(read_with_timestamps=read_with_timestamps)
    clock = SimpleNamespace(current_time=30)
    state = WorldState(SimpleNamespace(published=source, simulation=clock, current_time=30, authoring=None))
    result = state.read(
        {
            "read": {
                "select": ["usd-path", "mass", "size", "width"],
                "simulation_time_range": {"simulation_time_ns": 30},
                "filter": {
                    "predicates": [
                        {"attribute": "usd-path", "op": "IN", "values": {"packed_string": {"values": ["/Cube"]}}}
                    ]
                },
            }
        }
    )
    sets = {group["simulation_time_ns"]: group["attributes"] for group in result["result_sets"]}
    assert sets == {10: ["usd-path", "mass", "width"], 20: ["usd-path", "size"]}


@pytest.mark.parametrize("run_state", ["stopped", "playing", "paused"])
@pytest.mark.parametrize("authored", [False, True], ids=["runtime", "authoring"])
def test_shared_property_columns_apply_to_every_native_target(tmp_path: Path, authored: bool, run_state: str) -> None:
    """Bulk numeric, transform, and token writes publish complete native columns."""
    scene = tmp_path / "batch.usda"
    scene.write_text(
        STAGE + '\ndef Cube "Other" {\n'
        " double size = 2\n"
        ' token visibility = "inherited"\n'
        " double3 xformOp:translate = (4, 5, 6)\n"
        ' uniform token[] xformOpOrder = ["xformOp:translate"]\n}\n'
    )
    authoring = AuthoringSession(str(scene)) if authored else None

    def open_world(scene: str, wake: Callable[[], None]) -> World:
        """Attach authoring when testing durable batch transactions."""
        if authoring is None:
            return opener(scene, wake)
        world = World.open(
            authoring.compose(Path(scene).read_text()), scene=scene, rate=RationalRate(60), on_capture_submit=wake
        )
        world.authoring = authoring
        world.authoring_revision = authoring.revision
        return world

    paths = ["/World/Cube", "/Other"]
    with AppHost(open_world=open_world, scene=str(scene)) as host:
        control_route, actor = simulation_route(host), session(host)
        route = control_route + "/world-state"
        if run_state != "stopped":
            assert call(host, "POST", control_route + f":resume?session={actor}", {})[0] == 204
        if run_state == "paused":
            assert call(host, "POST", control_route + f":pause?session={actor}", {})[0] == 204
        deadline = time.monotonic() + 2
        while host.simulation.run_state.value != run_state and time.monotonic() < deadline:
            time.sleep(0.01)
        assert host.simulation.run_state.value == run_state
        with host.simulation.data_access() as world:
            metadata = {row["name"]: row for row in host.stage.prim_metadata(world, paths)["attributes"]}
        edits = [
            (
                "xformOp:translate",
                {"kind": "set_component", "component": 0, "value": 10},
                "packed_double3",
                [[10, 0, 3], [10, 5, 6]],
            ),
            ("size", {"kind": "set", "value": 3}, "packed_double", [3, 3]),
            ("visibility", {"kind": "set", "value": "invisible"}, "packed_token", ["invisible", "invisible"]),
        ]
        for name, operation, packed, expected in edits:
            body = {
                "write": [
                    {
                        "update": {
                            "keys": {"packed_string": {"values": paths}},
                            "attributes": [name],
                            "columns": [
                                {
                                    packed: {
                                        "values": (
                                            [[10, 999, 999], [10, 999, 999]]
                                            if operation["kind"] == "set_component"
                                            else expected
                                        )
                                    }
                                }
                            ],
                        }
                    }
                ]
            }
            endpoint = write_path(host, actor) + f"&command_id={name}"
            if operation["kind"] == "set_component":
                endpoint += f"&component={operation['component']}"
            status, receipt = call(host, "POST", endpoint, body)
            assert metadata[name]["writable"]
            assert (status, receipt) == (200, {})
            at = call(host, "POST", route + ":read-simulation-time", {})[1]["simulation_time_ns"]
            status, result = call(host, "POST", route + ":read", read_body(at, [name], paths))
            assert status == 200, result
            observed = {}
            for group in result["result_sets"]:
                columns = dict(zip(group["attributes"], group["columns"], strict=True))
                observed.update(
                    zip(columns["usd-path"]["packed_string"]["values"], columns[name][packed]["values"], strict=True)
                )
            assert observed == dict(zip(paths, expected, strict=True))
        # Transform recomposition must publish both local matrices in the same edit.
        with host.simulation.reading() as world:
            translations = [[10, 0, 3], [10, 5, 6]]
            for path, translation in zip(paths, translations, strict=True):
                matrix = host.stage.read_one(world, path, "omni:xform")
                assert list(matrix.reshape(4, 4)[3, :3]) == translation


def test_stage_up_axis_is_readable_from_populated_root_metadata(tmp_path: Path) -> None:
    """Viewport clients read authored stage metadata through the standard data endpoint."""
    scene = tmp_path / "up-axis.usda"
    scene.write_text(STAGE)
    axis = "Z"
    with AppHost(open_world=opener, scene=str(scene)) as host:
        route = resource(host)
        at = call(host, "POST", route + ":read-simulation-time", {})[1]["simulation_time_ns"]
        status, body = call(host, "POST", route + ":read", read_body(at, ["usd-metadata:upAxis"], ["/"]))
        assert status == 200, body
        assert body["result_sets"][0]["attributes"] == ["usd-path", "usd-metadata:upAxis"]
        assert body["result_sets"][0]["columns"][1]["packed_token"]["values"] == [axis]


def test_custom_string_attributes_read_as_text(tmp_path: Path) -> None:
    """Text the runtime interns without a text semantic reads as text and leaves other values intact."""
    scene = tmp_path / "strings.usda"
    scene.write_text(
        STAGE.replace(
            "double size = 1",
            'double size = 1\n        custom string label = "hello"\n        custom string[] labels = ["a", "b"]\n'
            '        custom token kind = "box"\n        custom string animated.timeSamples = {0: "start", 10: "later"}',
        )
    )
    authoring = AuthoringSession(str(scene))

    def open_world(scene: str, wake: Callable[[], None]) -> World:
        """Attach the authoring session that declares the attribute types."""
        world = World.open(
            authoring.compose(Path(scene).read_text()), scene=scene, rate=RationalRate(60), on_capture_submit=wake
        )
        world.authoring = authoring
        world.authoring_revision = authoring.revision
        return world

    names = ["label", "labels", "kind", "animated", "size"]
    with AppHost(open_world=open_world, scene=str(scene)) as host:
        route, actor = resource(host), session(host)
        at = call(host, "POST", route + ":read-simulation-time", {})[1]["simulation_time_ns"]
        status, body = call(host, "POST", route + ":read", read_body(at, names))
        assert status == 200, body
        columns = {
            name: column
            for group in body["result_sets"]
            for name, column in zip(group["attributes"], group["columns"], strict=True)
        }
        assert columns["label"] == {"packed_string": {"values": ["hello"]}}
        assert columns["labels"] == {"packed_string_array": {"values": [["a", "b"]]}}
        assert columns["kind"] == {"packed_token": {"values": ["box"]}}
        # Without a default value, the text is the sample the runtime populated.
        assert columns["animated"] == {"packed_string": {"values": ["start"]}}
        assert columns["size"] == {"packed_double": {"values": [1]}}
        # A value-only projection decodes its text the same way, without the paths.
        status, body = call(
            host, "POST", route + ":read", filtered(at, ["label"], [predicate("usd-path", "IN", "/World/Cube")])
        )
        assert status == 200, body
        assert body["result_sets"][0]["attributes"] == ["label"]
        assert body["result_sets"][0]["columns"] == [{"packed_string": {"values": ["hello"]}}]
        with host.simulation.data_access() as world:
            rows = {row["name"]: row for row in host.stage.prim_metadata(world, ["/World/Cube"])["attributes"]}
        assert (rows["label"]["value_type"], rows["label"]["is_array"]) == ("string", False)
        assert (rows["labels"]["value_type"], rows["labels"]["is_array"]) == ("string", True)
        assert rows["label"]["readable"] and not rows["label"]["writable"]
        assert (rows["animated"]["value_type"], rows["animated"]["readable"]) == ("string", True)
        status, error = call(
            host, "POST", write_path(host, actor), property_body("/World/Cube", "label", "x", "string")
        )
        assert (status, error["code"]) == (400, "INVALID_ARGUMENT"), error
        assert "interned" in error["message"]


def test_declared_string_attributes_read_as_text_and_stay_read_only(tmp_path: Path) -> None:
    """Strings that Isaac's schemas declare read as text; the host refuses any edit of them before writing anything."""
    from isaacsim.application.host.impl.stage_access import DECLARED_STRING_REASON

    scene = tmp_path / "declared.usda"
    scene.write_text(
        STAGE.replace(
            "double size = 1",
            'double size = 1\n        string isaac:description = "robot"\n'
            '        string[] isaac:changelog = ["a", "bb"]\n        custom uint64 isaac:version = 0',
        )
    )
    authoring = AuthoringSession(str(scene))

    def open_world(scene: str, wake: Callable[[], None]) -> World:
        """Attach the authoring session that declares the attribute types."""
        world = World.open(
            authoring.compose(Path(scene).read_text()), scene=scene, rate=RationalRate(60), on_capture_submit=wake
        )
        world.authoring = authoring
        world.authoring_revision = authoring.revision
        return world

    with AppHost(open_world=open_world, scene=str(scene)) as host:
        route, actor = resource(host), session(host)
        at = call(host, "POST", route + ":read-simulation-time", {})[1]["simulation_time_ns"]
        status, body = call(host, "POST", route + ":read", read_body(at, ["isaac:description", "isaac:changelog"]))
        assert status == 200, body
        columns = {
            name: column
            for group in body["result_sets"]
            for name, column in zip(group["attributes"], group["columns"], strict=True)
        }
        assert columns["isaac:description"] == {"packed_string": {"values": ["robot"]}}
        assert columns["isaac:changelog"] == {"packed_string_array": {"values": [["a", "bb"]]}}
        # An authored uint64 under a declared name reads as text (id 0 is ""), which its numeric column cannot carry:
        # the value is left out, as any value JSON cannot represent is, and so is the prim, which has no other value.
        status, body = call(host, "POST", route + ":read", read_body(at, ["isaac:version"]))
        assert (status, body) == (200, {"result_sets": []})
        with host.simulation.data_access() as world:
            rows = {row["name"]: row for row in host.stage.prim_metadata(world, ["/World/Cube"])["attributes"]}
        assert rows["isaac:description"]["readable"] and not rows["isaac:description"]["writable"]
        assert rows["isaac:description"]["write_reason"] == DECLARED_STRING_REASON
        assert rows["isaac:changelog"]["write_reason"] == DECLARED_STRING_REASON
        revision = authoring.revision
        batch = property_body("/World/Cube", "size", 2)
        batch["write"].append(property_body("/World/Cube", "isaac:description", "x", "string")["write"][0])
        for body in (property_body("/World/Cube", "isaac:description", "x", "string"), batch):
            status, error = call(host, "POST", write_path(host, actor), body)
            assert (status, error["code"]) == (400, "INVALID_ARGUMENT"), error
            assert DECLARED_STRING_REASON in error["message"]
        # Nothing of the batch was written, and the command participant still takes edits.
        assert authoring.revision == revision
        at = call(host, "POST", route + ":read-simulation-time", {})[1]["simulation_time_ns"]
        status, body = call(host, "POST", route + ":read", read_body(at, ["size", "isaac:description"]))
        assert status == 200, body
        columns = {
            name: column
            for group in body["result_sets"]
            for name, column in zip(group["attributes"], group["columns"], strict=True)
        }
        assert columns["size"] == {"packed_double": {"values": [1]}}
        assert columns["isaac:description"] == {"packed_string": {"values": ["robot"]}}
        assert call(host, "POST", write_path(host, actor), property_body("/World/Cube", "size", 2)) == (200, {})


def test_runtime_string_updates_read_as_current_text(tmp_path: Path) -> None:
    """Interned identifiers resolve in the runtime stage, so a runtime-only update is not read as authored text.

    Without the authoring session that declares the text, the identifiers stay ``uint64`` values.
    """
    import numpy as np
    import ovstage
    from isaacsim.application.host.impl.worldstate_served import ServedReads
    from isaacsim.usd.ovstage import borrow_stage

    scene = tmp_path / "strings.usda"
    scene.write_text(
        STAGE.replace(
            "double size = 1",
            'double size = 1\n        custom string label = "authored text"\n        custom string[] labels = ["a", "b"]',
        )
    )
    authoring = AuthoringSession(str(scene))
    world = World.open(authoring.compose(scene.read_text()), scene=str(scene), rate=RationalRate(60))
    try:
        world.authoring = authoring
        context = world.local_context
        with borrow_stage(context.stage_pointer) as stage, ovstage.PathDictionary(stage) as paths:
            label = paths.intern_token("runtime text").raw_id
            labels = [paths.intern_token(text).raw_id for text in ("x", "y", "z")]
        context.write(["/World/Cube"], "label", np.array([label], np.uint64))
        context.write(["/World/Cube"], "labels", [np.array(labels, np.uint64)])
        world.step_frame()

        def columns() -> list[dict]:
            result = ServedReads(world).read(read_body(world.current_time, ["label", "labels"]))
            return sorted((group["columns"][1] for group in result["result_sets"]), key=lambda column: list(column))

        assert columns() == [
            {"packed_string": {"values": ["runtime text"]}},
            {"packed_string_array": {"values": [["x", "y", "z"]]}},
        ]
        # The authored stage keeps the text it was opened with.
        assert authoring.stage.GetPrimAtPath("/World/Cube").GetAttribute("label").Get() == "authored text"
        world.authoring = None
        assert columns() == [
            {"packed_uint64": {"values": [label]}},
            {"packed_uint64_array": {"values": [labels]}},
        ]
    finally:
        world.close()


def test_values_json_cannot_represent_leave_the_prims_other_values() -> None:
    """One unrepresentable value is left out like an absent one instead of failing the whole read."""
    from types import SimpleNamespace

    import numpy as np
    from isaacsim.application.host.impl.worldstate import WorldState

    def read_with_timestamps(paths: list[str], name: str, time: int) -> tuple[Any, list[int]]:
        return np.array([float("nan") if name == "mass" else 2.0]), [5]

    published = SimpleNamespace(read_with_timestamps=read_with_timestamps)
    clock = SimpleNamespace(current_time=5)
    state = WorldState(SimpleNamespace(current_time=5, authoring=None, published=published, simulation=clock))
    result = state.read(read_body(5, ["mass", "size"]))
    assert result == {
        "result_sets": [
            {
                "simulation_time_ns": 5,
                "attributes": ["usd-path", "size"],
                "columns": [{"packed_string": {"values": ["/World/Cube"]}}, {"packed_double": {"values": [2.0]}}],
            }
        ]
    }


def test_host_reads_leave_out_values_json_cannot_represent(tmp_path: Path) -> None:
    """A non-finite value is left out with its path; the prim's other values and its neighbours' stay."""
    scene = tmp_path / "limits.usda"
    scene.write_text(
        STAGE.replace("double size = 1", "double size = 1\n        custom float physxRigidBody:maxLinearVelocity = inf")
        + 'def Xform "Other"\n{\n    custom float physxRigidBody:maxLinearVelocity = 5\n}\n'
    )
    names = ["size", "physxRigidBody:maxLinearVelocity"]
    with AppHost(open_world=opener, scene=str(scene)) as host:
        at = watermark(host)
        status, result = call(host, "POST", resource(host) + ":read", read_body(at, names, ["/World/Cube", "/Other"]))
    assert status == 200, result
    cells = {
        (path, group["attributes"][1]): next(iter(group["columns"][1].values()))["values"][index]
        for group in result["result_sets"]
        for index, path in enumerate(group["columns"][0]["packed_string"]["values"])
    }
    assert cells == {("/World/Cube", "size"): 1.0, ("/Other", "physxRigidBody:maxLinearVelocity"): 5.0}


def test_host_has_and_projections_are_the_shared_handlers(tmp_path: Path) -> None:
    """HAS, computed projections and path enumeration answer as the shared handler, typeless prims included.

    A HAS on a computed name answers 501, one name per family. An empty projection still evaluates its predicates,
    and a path list that names no prim answers no sets.
    """
    scene = tmp_path / "structure.usda"
    scene.write_text(STAGE + 'def Scope "Empty"\n{\n}\ndef "Typeless"\n{\n    float v = 7\n}\n')
    with AppHost(open_world=opener, scene=str(scene)) as host:
        route, at = resource(host), watermark(host)

        def read(names: list[str], predicates: list[dict]) -> tuple[int, dict]:
            return call(host, "POST", route + ":read", filtered(at, names, predicates))

        def has(name: str) -> list[str] | int:
            status, result = read(["usd-path"], [predicate(name, "HAS")])
            return paths_of(result) if status == 200 else status

        assert has("usd-children") == ["/World"]
        for name in ("usd-active", "usd-prim-type-hierarchy"):
            assert {"/Empty", "/Typeless", "/World", "/World/Cube"} <= set(has(name)), name
        assert has("usd-schemas-hierarchy") == 501
        assert has("v") == ["/Typeless"]
        for name in (
            "rigid-body:masses",
            "rigid-body:transforms",
            "xform:world:position",
            "articulation:dof-names",
            "articulation:dof-stiffnesses:masked",
        ):
            assert has(name) == 501, name
        assert read([], [predicate("usd-active", "HAS")]) == (200, {"result_sets": []})
        assert read([], [predicate("rigid-body:masses", "HAS")])[0] == 501
        assert read(["size"], [predicate("usd-path", "IN", "/bad path", "/a//b")]) == (200, {"result_sets": []})
        status, result = read(
            ["usd-path", "rigid-body:transforms"], [predicate("usd-path", "IN", "/World/Cube", "/Missing")]
        )
        assert status == 200, result
        assert [(group["attributes"], paths_of({"result_sets": [group]})) for group in result["result_sets"]] == [
            (["usd-path", "rigid-body:transforms"], ["/World/Cube"])
        ]
        status, result = read(["usd-path"], [predicate("usd-path", "IN", "/Typeless", "/", "/Missing")])
        assert status == 200, result
        assert paths_of(result) == ["/", "/Typeless"]
