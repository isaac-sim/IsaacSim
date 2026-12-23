# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Control-plane discovery and confirmed playback transitions over real HTTP."""

from __future__ import annotations

import http.client
import json
import threading
import time
from collections.abc import Iterator
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path
from typing import Any

import pytest
from isaacsim.application.host import WORLD_STATE_SCHEMA_VERSION
from isaacsim.application.host.impl.application_host import ApplicationHost
from isaacsim.application.host.impl.commands import Command
from isaacsim.application.host.impl.service import AppHost
from test_service import STAGE, call, opener, session


@pytest.fixture
def control_host(tmp_path: Path) -> Iterator[AppHost]:
    """Serve an isolated CPU world.

    Args:
        tmp_path: Directory for the scene.

    Yields:
        Running HTTP host with initially stopped simulation playback.
    """
    scene = tmp_path / "control.usda"
    scene.write_text(STAGE)
    with AppHost(open_world=opener, scene=str(scene)) as host:
        yield host


def action(host: AppHost, path: str, body: Any = None) -> tuple[int, bytes]:
    """Send a control action, retaining the empty success body.

    Args:
        host: Running server.
        path: Resource action including session query parameter.
        body: Optional JSON request value.

    Returns:
        HTTP status and raw response body.
    """
    connection = http.client.HTTPConnection("127.0.0.1", int(host.url.rsplit(":", 1)[1]), timeout=5)
    try:
        connection.request(
            "POST", path, None if body is None else json.dumps(body), {"Content-Type": "application/json"}
        )
        response = connection.getresponse()
        return response.status, response.read()
    finally:
        connection.close()


def simulation_route(host: AppHost) -> str:
    """Discover the simulation route without using viewer state.

    Args:
        host: Running server.

    Returns:
        Route of the current simulation.
    """
    status, result = call(host, "GET", "/simulations")
    assert status == 200
    return "/simulations/" + result["simulations"][0]["simulation_id"]


def test_discovery_and_data_share_identity(control_host: AppHost) -> None:
    """Discover a simulation and access standard data without viewer-specific discovery.

    Args:
        control_host: Isolated host.
    """
    host = control_host
    status, listing = call(host, "GET", "/simulations")
    assert status == 200
    assert (listing["total"], listing["limit"], listing["offset"]) == (1, 10, 0)
    summary = listing["simulations"][0]
    assert summary["status"] == "PAUSED"
    assert summary["started_at"] is None and summary["completed_at"] is None
    assert datetime.fromisoformat(summary["created_at"]).utcoffset().total_seconds() == 0
    route = simulation_route(host)
    assert call(host, "GET", route) == (200, summary)
    data_api = call(host, "GET", "/state")[1]["data_api"]
    assert "simulation_id" not in data_api
    # Hosts that borrow their simulation, such as the viewer, advertise the same version through this constant.
    assert data_api["schema_version"] == WORLD_STATE_SCHEMA_VERSION
    assert call(host, "POST", route + "/world-state:read-simulation-time", {})[0] == 200
    assert call(host, "GET", "/simulations?status=RUNNING")[1]["total"] == 0
    assert call(host, "GET", "/simulations?status=PAUSED&limit=1")[1]["simulations"] == [summary]
    page = call(host, "GET", "/simulations?offset=1&limit=1")[1]
    assert page == {"simulations": [], "total": 1, "limit": 1, "offset": 1}


@pytest.mark.parametrize(
    "query", ["status=stopped", "limit=0", "limit=101", "limit=1.5", "offset=-1", "limit=1&limit=2"]
)
def test_invalid_filters(control_host: AppHost, query: str) -> None:
    """Reject invalid control query parameters.

    Args:
        control_host: Isolated host.
        query: Invalid query string.
    """
    status, error = call(control_host, "GET", "/simulations?" + query)
    assert (status, error["code"]) == (400, "INVALID_ARGUMENT")


@pytest.mark.parametrize("role", ["operator", "constructor"])
def test_pause_resume_confirmed_and_idempotent(control_host: AppHost, role: str) -> None:
    """Confirm playback before 204 and keep identity and timestamps across repeated actions.

    Args:
        control_host: Isolated host.
        role: Authorized control role.
    """
    host = control_host
    route, actor = simulation_route(host), session(host, role)
    assert action(host, route + f":pause?session={actor}") == (204, b"")
    assert host.simulation.run_state.value == "stopped"
    before = host.simulation.progress
    assert action(host, route + f":resume?session={actor}") == (204, b"")
    first = call(host, "GET", route)[1]
    assert first["status"] == "RUNNING"
    assert first["started_at"] is not None
    host.simulation.wait_for_progress(before.steps + 1, 2)
    assert action(host, route + f":resume?session={actor}", {}) == (204, b"")
    assert action(host, route + f":pause?session={actor}") == (204, b"")
    paused = call(host, "GET", route)[1]
    assert paused == {**first, "status": "PAUSED"}
    with host.simulation.reading() as world:
        assert not world.running
    frozen = host.simulation.progress.sim_time_ns
    assert frozen > before.sim_time_ns
    time.sleep(0.05)
    assert host.simulation.progress.sim_time_ns == frozen
    assert action(host, route + f":pause?session={actor}") == (204, b"")
    assert call(host, "GET", route)[1] == paused


def test_permissions_validation_and_unknown_resources(control_host: AppHost) -> None:
    """Reject unauthorized or malformed mutations and preserve data route dispatch.

    Args:
        control_host: Isolated host.
    """
    host = control_host
    route = simulation_route(host)
    observer = session(host, "observer")
    actor = session(host)
    for suffix, expected in (("", 401), (f"?session={observer}", 403), ("?session=missing", 401)):
        assert action(host, route + ":resume" + suffix)[0] == expected
    for body in ({"time": 123}, [], "resume"):
        status, data = action(host, route + f":resume?session={actor}", body)
        assert (status, json.loads(data)["code"]) == (400, "INVALID_ARGUMENT")
    for path in ("/simulations/missing", route + "/extra", route + ":pause"):
        assert call(host, "GET", path)[0] == 404
    assert action(host, f"/simulations/missing:resume?session={actor}")[0] == 404
    assert action(host, route + f":unknown?session={actor}")[0] == 404
    assert call(host, "POST", route + "/world-state:read-simulation-time", {})[0] == 200
    assert call(host, "POST", route + "/world-state:write", {})[0] == 401
    assert call(host, "POST", route + f"/world-state:write?session={actor}", {})[1]["code"] == "INVALID_ARGUMENT"
    assert host.simulation.run_state.value == "stopped"


def test_pause_waits_for_an_inflight_step(control_host: AppHost, monkeypatch: pytest.MonkeyPatch) -> None:
    """Do not acknowledge pause until the preceding step has finished.

    Args:
        control_host: Isolated host.
        monkeypatch: Scoped method replacement.
    """
    host = control_host
    route, actor = simulation_route(host), session(host)
    entered, release, requested = threading.Event(), threading.Event(), threading.Event()
    original_step = host.simulation._step
    original_control = host.simulation.control_simulation

    def step(*args: Any, **kwargs: Any) -> None:
        """Hold a simulation step until the test releases it.

        Args:
            *args: Host step arguments.
            **kwargs: Host step options.
        """
        if kwargs.get("simulate"):
            entered.set()
            assert release.wait(3)
        original_step(*args, **kwargs)

    def control(**kwargs: Any) -> None:
        """Report arrival before waiting for the execution boundary.

        Args:
            **kwargs: Playback request.
        """
        requested.set()
        original_control(**kwargs)

    monkeypatch.setattr(host.simulation, "_step", step)
    assert action(host, route + f":resume?session={actor}") == (204, b"")
    with ThreadPoolExecutor(max_workers=1) as worker:
        try:
            assert entered.wait(2)
            monkeypatch.setattr(host.simulation, "control_simulation", control)
            pending = worker.submit(action, host, route + f":pause?session={actor}")
            assert requested.wait(2)
            assert not pending.done()
            release.set()
            assert pending.result(3) == (204, b"")
            assert call(host, "GET", route)[1]["status"] == "PAUSED"
        finally:
            release.set()


def test_reset_invalidates_control_and_data_identity(control_host: AppHost) -> None:
    """A viewer reset replaces the resource and resets its lifecycle timestamps.

    Args:
        control_host: Isolated host.
    """
    host = control_host
    route, actor = simulation_route(host), session(host)
    assert action(host, route + f":resume?session={actor}") == (204, b"")
    assert action(host, route + f":stop?session={actor}") == (202, b"")
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        next_route = simulation_route(host)
        record = call(host, "GET", next_route)[1]
        if next_route != route and record["status"] == "PAUSED":
            break
        time.sleep(0.01)
    assert next_route != route and record["status"] == "PAUSED"
    assert record["started_at"] is None
    assert call(host, "GET", route)[0] == 404
    assert action(host, route + f":resume?session={actor}")[0] == 404
    assert call(host, "POST", route + "/world-state:read-simulation-time", {})[0] == 404


def test_pause_follows_older_internal_commands(control_host: AppHost, monkeypatch: pytest.MonkeyPatch) -> None:
    """An older queued Play must not undo an acknowledged control-plane pause.

    Args:
        control_host: Isolated host.
        monkeypatch: Scoped method replacement.
    """
    host = control_host
    route, actor = simulation_route(host), session(host)
    requested = threading.Event()
    original = host.simulation.control_simulation

    def control(**kwargs: Any) -> None:
        """Signal HTTP arrival before admitting the control action.

        Args:
            **kwargs: Playback request.
        """
        requested.set()
        original(**kwargs)

    monkeypatch.setattr(host.simulation, "control_simulation", control)
    with ThreadPoolExecutor(max_workers=1) as worker:
        with host.simulation._execution_gate.hold():
            for _ in range(2):
                host.inbox.submit(Command("play"))
            pending = worker.submit(action, host, route + f":pause?session={actor}")
            assert requested.wait(2)
        assert pending.result(3) == (204, b"")
    time.sleep(0.05)
    record = call(host, "GET", route)[1]
    assert record["status"] == "PAUSED"
    assert record["started_at"] is not None


def test_failed_execution_is_reported_and_cannot_resume(control_host: AppHost, monkeypatch: pytest.MonkeyPatch) -> None:
    """Report a terminal step error through the standard status and error record.

    Args:
        control_host: Isolated host.
        monkeypatch: Scoped method replacement.
    """
    host = control_host
    route, actor = simulation_route(host), session(host)
    with host.simulation.reading() as world:

        def fail() -> None:
            """Simulate a failing participant."""
            raise RuntimeError("participant failed")

        monkeypatch.setattr(world, "step_simulation_frame", fail)
    assert action(host, route + f":resume?session={actor}") == (204, b"")
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        record = call(host, "GET", route)[1]
        if record["status"] == "FAILED":
            break
        time.sleep(0.01)
    assert record["status"] == "FAILED"
    assert record["errors"][0]["error"]["message"] == "RuntimeError: participant failed"
    assert record["completed_at"] == record["errors"][0]["context"]["wall_clock_time"]
    assert call(host, "GET", "/simulations?status=FAILED")[1]["total"] == 1
    assert action(host, route + f":resume?session={actor}")[0] == 400
    assert action(host, route + f":pause?session={actor}")[0] == 400
    assert action(host, route + f":step?session={actor}")[0] == 400
    assert action(host, route + f":stop?session={actor}") == (202, b"")
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        next_route = simulation_route(host)
        record = call(host, "GET", next_route)[1]
        if next_route != route and record["status"] == "PAUSED":
            break
        time.sleep(0.01)
    assert next_route != route and record["status"] == "PAUSED"
    assert host.simulation.progress.sim_time_ns == 0


def test_discovery_before_world_initialization() -> None:
    """Serve an empty collection before the first world exists."""
    host = AppHost(open_world=opener, scene="unused")
    try:
        ApplicationHost.start(host)
        assert call(host, "GET", "/simulations") == (200, {"simulations": [], "total": 0, "limit": 10, "offset": 0})
        assert call(host, "GET", "/simulations/missing")[0] == 404
    finally:
        host.stop()


def test_loading_is_visible_and_cannot_be_resumed(tmp_path: Path) -> None:
    """Expose loading without blocking discovery or acknowledging a premature resume.

    Args:
        tmp_path: Directory for the scene.
    """
    scene = tmp_path / "loading.usda"
    scene.write_text(STAGE)
    entered, release = threading.Event(), threading.Event()

    def open_world(*args: Any) -> Any:
        """Hold world creation while HTTP requests inspect it.

        Args:
            *args: Scene path and wake callback.

        Returns:
            Initialized CPU world.
        """
        entered.set()
        assert release.wait(3)
        return opener(*args)

    host = AppHost(open_world=open_world, scene=str(scene))
    try:
        ApplicationHost.start(host)
        actor = session(host)
        with ThreadPoolExecutor(max_workers=1) as worker:
            start = worker.submit(host.simulation.start)
            try:
                assert entered.wait(2)
                route = simulation_route(host)
                assert call(host, "GET", route)[1]["status"] == "CREATED"
                status, body = action(host, route + f":resume?session={actor}")
                assert (status, json.loads(body)["code"]) == (503, "UNAVAILABLE")
            finally:
                release.set()
            start.result(3)
        assert call(host, "GET", route)[1]["status"] == "PAUSED"
    finally:
        release.set()
        host.stop()


@pytest.mark.parametrize("operation", ["resume", "pause", "step", "stop"])
def test_reset_between_lookup_and_control_cannot_mutate_replacement(
    control_host: AppHost, monkeypatch: pytest.MonkeyPatch, operation: str
) -> None:
    """Recheck generation inside the execution boundary after a concurrent reset.

    Args:
        control_host: Isolated host.
        monkeypatch: Scoped method replacement.
        operation: Generation-bound control action.
    """
    host = control_host
    route, actor = simulation_route(host), session(host)
    original = host.simulation.control_simulation

    def replace_before_control(**kwargs: Any) -> None:
        """Replace the world after HTTP lookup and before the transition locks it.

        Args:
            **kwargs: Playback request.
        """
        with host.simulation._execution_gate.hold():
            host.simulation._replace_world(host.simulation.scene_state()["path"], fallback=None)
        original(**kwargs)

    monkeypatch.setattr(host.simulation, "control_simulation", replace_before_control)
    status, body = action(host, route + f":{operation}?session={actor}")
    assert (status, json.loads(body)["code"]) == (404, "NOT_FOUND")
    assert simulation_route(host) != route
    assert host.simulation.run_state.value == "stopped"


@pytest.mark.parametrize(
    ("error", "status", "code"),
    [
        (TimeoutError("the run did not answer"), 504, "DEADLINE_EXCEEDED"),
        (RuntimeError("the run failed"), 500, "INTERNAL"),
    ],
)
def test_control_failures_map_to_http_errors(
    control_host: AppHost, monkeypatch: pytest.MonkeyPatch, error: Exception, status: int, code: str
) -> None:
    """A control call that times out or fails answers its own status and code with the failure's message.

    Args:
        control_host: Isolated host.
        monkeypatch: Scoped method replacement.
        error: Failure the control call raises.
        status: Expected HTTP status.
        code: Expected JSON code.
    """
    host = control_host
    route, actor = simulation_route(host), session(host)

    def fail(**kwargs: Any) -> None:
        """Fail the control call.

        Args:
            **kwargs: Playback request.

        Raises:
            Exception: The parametrized failure.
        """
        raise error

    monkeypatch.setattr(host.simulation, "control_simulation", fail)
    answered, body = action(host, route + f":resume?session={actor}")
    assert (answered, json.loads(body)["code"], json.loads(body)["message"]) == (status, code, str(error))


@pytest.mark.parametrize("verb", ["play", "pause", "resume", "step", "stop"])
def test_playback_is_not_a_legacy_http_command(control_host: AppHost, verb: str) -> None:
    """Playback is exposed only through the simulation control routes.

    Args:
        control_host: Isolated host.
        verb: Removed or unsupported command name.
    """
    actor = session(control_host)
    assert call(control_host, "POST", f"/command?session={actor}", {"verb": verb})[0] == 404
    assert control_host.simulation.run_state.value == "stopped"


@pytest.mark.parametrize("body,count", [({}, 1), ({"count": 3}, 3)])
def test_step_extension_advances_exact_frames(control_host: AppHost, body: dict[str, int], count: int) -> None:
    """Schedule the requested frames and leave playback paused.

    Args:
        control_host: Isolated host.
        body: Step request fields.
        count: Expected number of frames.
    """
    host = control_host
    route, actor = simulation_route(host), session(host)
    before = host.simulation.status()["step_count"]
    assert action(host, route + f":step?session={actor}", body) == (202, b"")
    deadline = time.monotonic() + 3
    while host.simulation.status()["step_count"] < before + count and time.monotonic() < deadline:
        time.sleep(0.01)
    time.sleep(0.05)
    assert host.simulation.status()["step_count"] == before + count
    assert call(host, "GET", route)[1]["status"] == "PAUSED"
    with host.simulation.reading() as world:
        assert not world.running


@pytest.mark.parametrize(
    "body", [{"count": 0}, {"count": 1001}, {"count": True}, {"count": 1.5}, {"count": "2"}, {"extra": 1}]
)
def test_step_extension_rejects_invalid_fields(control_host: AppHost, body: dict[str, Any]) -> None:
    """Invalid step requests cannot enqueue simulation work.

    Args:
        control_host: Isolated host.
        body: Invalid step fields.
    """
    host = control_host
    route, actor = simulation_route(host), session(host)
    status, raw = action(host, route + f":step?session={actor}", body)
    assert (status, json.loads(raw)["code"]) == (400, "INVALID_ARGUMENT")
    assert host.simulation.progress.sim_time_ns == 0
    assert host.simulation.run_state.value == "stopped"


@pytest.mark.parametrize("operation", ["step", "stop"])
def test_extension_permissions_and_identity(control_host: AppHost, operation: str) -> None:
    """Host extensions enforce the same session and resource checks as standard actions.

    Args:
        control_host: Isolated host.
        operation: Extension action.
    """
    host = control_host
    route, actor = simulation_route(host), session(host)
    observer = session(host, "observer")
    assert action(host, route + f":{operation}")[0] == 401
    assert action(host, route + f":{operation}?session={observer}")[0] == 403
    assert action(host, f"/simulations/stale:{operation}?session={actor}")[0] == 404
    assert action(host, route + f":{operation}?session={actor}", {"at_ns": 1})[0] == 400
    assert host.simulation.run_state.value == "stopped"
