# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Serve the read-only stage and property panes from the viewport's context."""

from __future__ import annotations

import json
import threading
import time
from collections.abc import Callable, Iterator
from contextlib import closing
from types import SimpleNamespace
from typing import Any
from urllib.parse import parse_qs, urlsplit

import numpy as np
import pytest
from cameras import PRODUCT, define_camera
from isaacsim.application.host import WORLD_STATE_SCHEMA_VERSION
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports.adapters import CallbackSource, RenderProductSource, Viewport
from isaacsim_test import SIMULATION_STAGE_HEADER
from viewer_http import request

STAGE_PANELS = ViewerConfig(title="Cube scene", panels=("viewports", "stage", "property"), desktop=False)

# Translated children of a translated parent, so poses must compose ancestors.
SCENE = SIMULATION_STAGE_HEADER + """def Xform "World" {
    double3 xformOp:translate = (1, 2, 3)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    def Cube "Cube" {
        double size = 2
        double3 xformOp:translate = (1, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def Cube "Other" {
        double size = 3
        double3 xformOp:translate = (0, 4, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
"""


@pytest.fixture
def context() -> Iterator[Any]:
    """Author two translated cubes under a translated parent, and a viewport, in a finalized context.

    Yields:
        The context, closed after the test.
    """
    from isaacsim.context.local import make_local_context

    with closing(make_local_context()) as stage:
        stage.create_from_string(SCENE)
        define_camera(stage)
        stage.finalize()
        yield stage


def inspect(viewer: Viewer, session: str, paths: list[str]) -> dict:
    """Request a property inspection of ``paths``.

    Args:
        viewer: Running viewer.
        session: Connected session.
        paths: Inspected prims.

    Returns:
        Inspection snapshot.
    """
    status, snapshot, _ = request(viewer, f"/prim/inspection?session={session}", {"paths": paths, "generation": 1})
    assert status == 200, snapshot
    return snapshot


def serve(viewer: Viewer, call: Callable[[], Any]) -> Any:
    """Run ``call`` on an HTTP client thread while this producer thread runs the viewer's control phase.

    Args:
        viewer: Started viewer in direct mode.
        call: Requests to make.

    Returns:
        What ``call`` returned.
    """
    result: dict[str, Any] = {}

    def client() -> None:
        try:
            result["value"] = call()
        except BaseException as error:  # noqa: BLE001 - re-raised on the test thread
            result["error"] = error

    thread = threading.Thread(target=client)
    thread.start()
    while thread.is_alive():
        viewer.control(interval=0.005)
    thread.join()
    if "error" in result:
        raise result["error"]
    return result["value"]


def connect(viewer: Viewer) -> str:
    """Open an observer session.

    Args:
        viewer: Running viewer.

    Returns:
        Session identifier.
    """
    token = parse_qs(urlsplit(viewer.url).query)["token"][0]
    return request(viewer, "/connect", {"role": "observer", "token": token})[1]["session_id"]


def read_body(at: int, names: list[str], paths: list[str]) -> dict:
    """Build a world-state read of ``names`` on ``paths``.

    Args:
        at: Simulation time [ns] to read at.
        names: Selected attributes.
        paths: Prim paths.

    Returns:
        Read request body.
    """
    predicate = {"attribute": "usd-path", "op": "IN", "values": {"packed_string": {"values": paths}}}
    return {
        "read": {
            "select": ["usd-path", *names],
            "simulation_time_range": {"simulation_time_ns": at},
            "filter": {"predicates": [predicate]},
        }
    }


def test_panels_need_a_context_that_reads_simulation_data(context: Any) -> None:
    """Stage and property panes need a data context; the content browser stays unavailable."""
    with Viewport(RenderProductSource(context, PRODUCT)) as viewport:
        unread = SimpleNamespace(
            source_id=viewport.source_id, source=SimpleNamespace(context=object()), navigation=None, closed=False
        )
        with pytest.raises(ValueError, match="reads simulation data"):
            Viewer(unread, STAGE_PANELS)
        with pytest.raises(ValueError, match="content panel"):
            Viewer(viewport, ViewerConfig(panels=("viewports", "content"), desktop=False))
        # Stage panels need no custom renderer entry.
        Viewer(viewport, STAGE_PANELS).close()
        # A callback viewport reads no context, so stage panels read the other viewport's, wherever it is listed.
        with Viewport(CallbackSource(lambda: None), source_id="drawn") as drawn:
            with Viewer([drawn, viewport], STAGE_PANELS) as viewer:
                assert request(viewer, "/simulations")[1]["total"] == 1
            with pytest.raises(ValueError, match="reads simulation data"):
                Viewer(drawn, STAGE_PANELS)
    # A closed viewport has released its context, and is refused as closed rather than as one without a context.
    with pytest.raises(RuntimeError, match="closed"):
        Viewer(viewport, STAGE_PANELS)


def test_direct_control_serves_the_stage_read_only(context: Any) -> None:
    """Discovery, hierarchy, metadata and inspection read the context in control(); writes are refused."""
    with Viewport(RenderProductSource(context, PRODUCT)) as viewport, Viewer(viewport, STAGE_PANELS) as viewer:
        state = request(viewer, "/state")[1]
        assert state["scene"] == {"path": "Cube scene", "loading": False, "error": None}
        assert state["data_api"]["schema_version"] == WORLD_STATE_SCHEMA_VERSION
        assert (state["run_state"], state["generation"], state["views"]) == ("playing", 1, [])
        listing = request(viewer, "/simulations")[1]
        assert listing["total"] == 1
        resource = "/simulations/" + listing["simulations"][0]["simulation_id"] + "/world-state"
        session = connect(viewer)

        def browse() -> tuple:
            at = request(viewer, resource + ":read-simulation-time", {})[1]["simulation_time_ns"]
            tree = request(viewer, resource + ":read", read_body(at, ["usd-children", "usd-prim-type"], ["/World"]))
            cube = request(viewer, resource + ":read", read_body(at, ["size"], ["/World/Cube"]))
            metadata = request(viewer, "/prim/metadata?path=/World/Cube&path=/World/Other")
            axis = request(viewer, resource + ":read", read_body(at, ["usd-metadata:upAxis"], ["/"]))
            return tree, cube, metadata, axis

        tree, cube, metadata, axis = serve(viewer, browse)
        # Values carry the stored type the context names: the up axis is a token.
        assert axis[0] == 200 and axis[1]["result_sets"][0]["columns"][1] == {"packed_token": {"values": ["Z"]}}
        assert tree[0] == 200 and "/World/Other" in json.dumps(tree[1])
        assert cube[0] == 200 and cube[1]["result_sets"][0]["attributes"] == ["usd-path", "size"]
        assert metadata[0] == 200 and metadata[1]["valid"]
        assert metadata[1]["paths"] == ["/World/Cube", "/World/Other"]
        rows = {row["name"]: row for row in metadata[1]["attributes"]}
        assert rows["size"]["readable"]
        assert not any(row["writable"] for row in rows.values())
        assert metadata[1]["simulation_id"] == listing["simulations"][0]["simulation_id"]

        first = serve(viewer, lambda: inspect(viewer, session, ["/World/Cube", "/World/Other"]))
        assert first["state"] == "ready"
        assert first["objects"]["/World/Cube"]["pose"]["position"] == [2.0, 2.0, 3.0]
        assert first["objects"]["/World/Other"]["transform"]["position"] == [1.0, 6.0, 3.0]
        # Without a simulation clock, control calls date the reads, so the client reads changed values again.
        context.write(["/World/Cube"], "size", np.asarray([5.0]))

        def reread() -> tuple:
            snapshot = inspect(viewer, session, ["/World/Cube"])
            at = int(snapshot["time_ns"])
            return snapshot, request(viewer, resource + ":read", read_body(at, ["size"], ["/World/Cube"]))

        second, size = serve(viewer, reread)
        assert int(second["time_ns"]) > int(first["time_ns"])
        assert size[0] == 200
        (column,) = size[1]["result_sets"][0]["columns"][1].values()
        assert np.ravel(column["values"]).tolist() == [5.0]
        assert request(viewer, f"/prim/inspection?session={session}", {"paths": [], "generation": 2})[0] == 409
        status, error, _ = request(viewer, resource + f":write?session={session}", {"write": []})
        assert (status, error["code"]) == (403, "PERMISSION_DENIED")
        assert request(viewer, "/simulations/unknown/world-state:read", {})[0] == 404
        assert request(viewer, "/prim/metadata")[0] == 400


def test_malformed_stage_requests_are_refused_before_reading(context: Any) -> None:
    """Malformed world-state bodies and inspected paths answer 400 without waiting for control()."""
    from urllib.error import HTTPError
    from urllib.request import Request, urlopen

    with Viewport(RenderProductSource(context, PRODUCT)) as viewport, Viewer(viewport, STAGE_PANELS) as viewer:
        base = urlsplit(viewer.url)
        resource = "/simulations/" + request(viewer, "/simulations")[1]["simulations"][0]["simulation_id"]
        for operation in ("read", "read-simulation-time"):
            malformed = Request(
                f"{base.scheme}://{base.netloc}{resource}/world-state:{operation}",
                data=b"{",
                headers={"Content-Type": "application/json"},
            )
            with pytest.raises(HTTPError) as refused:
                urlopen(malformed, timeout=10)
            with refused.value:
                assert refused.value.status == 400
                assert json.loads(refused.value.read())["code"] == "INVALID_ARGUMENT"
        session = connect(viewer)
        for paths in ("/World/Cube", ["World/Cube"], [1], ["/World"] * 33):
            status, error, _ = request(viewer, f"/prim/inspection?session={session}", {"paths": paths, "generation": 1})
            assert (status, error["code"]) == (400, "bad_inspection")


def test_reads_wait_for_the_control_phase(context: Any) -> None:
    """HTTP threads never read the context; a read fails when control() does not run."""
    with Viewport(RenderProductSource(context, PRODUCT)) as viewport, Viewer(viewport, STAGE_PANELS) as viewer:
        started = time.monotonic()
        status, error, _ = request(viewer, "/prim/metadata?path=/World/Cube")
        assert (status, error["code"]) == (504, "producer_timeout")
        assert time.monotonic() - started >= 4


def test_scheduled_control_reads_through_the_activation_view(context: Any) -> None:
    """Attached control reads the simulation's view and dates the stage with simulation time."""
    from isaacsim.simulation import make_simulation

    with make_simulation(context.stage_id) as simulation:
        simulation.create()
        with Viewport(RenderProductSource(context, PRODUCT)) as viewport, Viewer(viewport, STAGE_PANELS) as viewer:
            simulation.attach_participant("viewer_control", viewer.control, position=1)
            resource = "/simulations/" + request(viewer, "/simulations")[1]["simulations"][0]["simulation_id"]

            session = connect(viewer)

            def browse() -> tuple:
                at = request(viewer, resource + "/world-state:read-simulation-time", {})[1]["simulation_time_ns"]
                cube = request(viewer, resource + "/world-state:read", read_body(at, ["size"], ["/World/Cube"]))
                metadata = request(viewer, "/prim/metadata?path=/World/Cube")
                return at, cube, metadata, inspect(viewer, session, ["/World/Cube"])

            result: dict[str, Any] = {}
            thread = threading.Thread(target=lambda: result.update(value=browse()))
            thread.start()
            while thread.is_alive():
                simulation.step(10_000_000)
            thread.join()
            at, cube, metadata, snapshot = result["value"]
            assert cube[0] == 200 and cube[1]["result_sets"][0]["attributes"] == ["usd-path", "size"]
            assert metadata[0] == 200 and metadata[1]["valid"]
            assert snapshot["objects"]["/World/Cube"]["pose"]["position"] == [2.0, 2.0, 3.0]
            # Each control activation dates the stage with the view's simulation time.
            simulation.step(50_000_000)
            assert request(viewer, "/state")[1]["sim_time_ns"] > at
