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

"""The assembled host over a CPU-only world: lifecycle, shared routes, route error mapping, and transform edits."""

from __future__ import annotations

import gc
import http.client
import json
import re
import socket
import threading
import time
import weakref
from collections.abc import Callable, Iterator
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import replace
from http import HTTPStatus
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import isaacsim.context.usd  # noqa: F401 - a declared dependency; a broken install fails the suite
import numpy as np
import pytest
from fakes import STAGE, call, opener, session
from isaacsim.application.host.impl import service, transport
from isaacsim.application.host.impl.application_host import ApplicationHost
from isaacsim.application.host.impl.run_loop import _WorldGate
from isaacsim.application.host.impl.service import AppHost
from isaacsim.application.host.impl.streams import StreamId
from isaacsim.application.host.impl.viewports import ViewportSpec
from isaacsim.application.host.impl.world import RendererMode, RendererPlan, World
from isaacsim.viewports.adapters import EmbeddedVisualizer


def test_stop_rejects_requests_before_viewports_teardown(monkeypatch: pytest.MonkeyPatch) -> None:
    """Close admission before teardown, including new requests on an existing browser connection."""
    instance = AppHost(
        open_world=lambda *_: None,
        scene="unused",
        viewports=[ViewportSpec(index=0, product="/Render/Product", camera="/Camera")],
    )
    calls = []
    instance.router.add("GET", "/probe", lambda request: calls.append(True) or {})
    ApplicationHost.start(instance)
    port = int(instance.url.rsplit(":", 1)[1])
    connection = http.client.HTTPConnection("127.0.0.1", port, timeout=2)
    original_stop = instance.viewports.stop

    def stop_viewports() -> None:
        assert instance._closed
        assert instance._session_stop.is_set()
        assert instance._session_thread is None
        with pytest.raises((ConnectionRefusedError, TimeoutError)):
            socket.create_connection(("127.0.0.1", port), timeout=2)
        connection.request("GET", "/probe")
        response = connection.getresponse()
        assert response.status == HTTPStatus.SERVICE_UNAVAILABLE
        assert json.loads(response.read())["code"] == "stopping"
        assert not calls
        original_stop()

    try:
        connection.request("GET", "/health")
        assert connection.getresponse().read()
        with monkeypatch.context() as patch:
            patch.setattr(instance.viewports, "stop", stop_viewports)
            instance.stop()
    finally:
        connection.close()
        instance.stop()


def test_stopped_host_releases_waiting_image_stream(monkeypatch: pytest.MonkeyPatch) -> None:
    """A desktop's idle image fallback must not retain the host during Python shutdown."""
    instance = AppHost(
        open_world=lambda *_: None,
        scene="unused",
        viewports=[ViewportSpec(index=0, product="/Render/Product", camera="/Camera")],
    )
    stream = StreamId("/Render/Product", "LdrColor")
    instance.streams.register(stream)
    mailbox = instance.streams._mailboxes[stream]
    waiting = threading.Event()
    original_wait = mailbox._condition.wait

    def wait(timeout: float | None = None) -> bool:
        waiting.set()
        return original_wait(timeout)

    monkeypatch.setattr(mailbox._condition, "wait", wait)
    instance.router.add("GET", "/test-stream", instance.viewports._stream_route)
    # Exercise real HTTP/native host lifetimes without starting a renderer or simulation.
    ApplicationHost.start(instance)
    connection = http.client.HTTPConnection("127.0.0.1", int(instance.url.rsplit(":", 1)[1]), timeout=2)
    reference = weakref.ref(instance)
    try:
        connection.request("GET", f"/test-stream?id={stream}")
        response = connection.getresponse()
        assert response.status == 200
        assert waiting.wait(2)
        instance.stop()
        assert response.read() == b""
    finally:
        connection.close()
        instance.stop()
    del instance
    gc.collect()
    assert reference() is None


@pytest.mark.parametrize("simulation", [False, True])
def test_host_releases_resources_after_http_drain_failure(monkeypatch: pytest.MonkeyPatch, simulation: bool) -> None:
    """A reported request timeout must not leave sessions or the simulation running."""
    instance = AppHost(open_world=lambda *_: None, scene="unused") if simulation else ApplicationHost()
    ApplicationHost.start(instance)
    session(instance, role="observer")
    server = instance._server

    def fail() -> None:
        raise RuntimeError("Request drain failed")

    try:
        with monkeypatch.context() as patch:
            patch.setattr(server._server, "drain_requests", fail)
            with pytest.raises(RuntimeError, match="Request drain failed"):
                instance.stop()
        assert instance._server is server  # Retain unfinished HTTP cleanup for a retry.
        assert instance._session_thread is None
        assert instance._session_stop.is_set()
        assert not instance.sessions.all()
        assert instance.viewport_manager.wait_stopped(1)
        if simulation:
            assert instance.simulation._stopping.is_set()
    finally:
        instance.stop()
    assert instance._server is None


def test_stop_cancels_http_wait_for_simulation_publication(monkeypatch: pytest.MonkeyPatch) -> None:
    """Cancel publication waits before HTTP drain, even when simulation time cannot advance."""
    monkeypatch.setattr(transport, "REQUEST_SHUTDOWN_SECONDS", 0.1)
    instance = AppHost(open_world=lambda *_: None, scene="unused")
    waiting, finished = threading.Event(), threading.Event()
    generation = instance.simulation.progress.generation

    def wait_for_publication(request: Any) -> dict:
        waiting.set()
        try:
            instance.simulation.wait_for_time(10**12, generation, 30)
            return {}
        finally:
            finished.set()

    instance.router.add("GET", "/test-publication", wait_for_publication)
    ApplicationHost.start(instance)
    connection = http.client.HTTPConnection("127.0.0.1", int(instance.url.rsplit(":", 1)[1]), timeout=2)
    try:
        connection.request("GET", "/test-publication")
        assert waiting.wait(2)
        instance.stop()
        assert finished.is_set()
    finally:
        # Also release the request if a regression prevents stop from canceling it.
        with instance.simulation._progress_condition:
            instance.simulation._progress = replace(instance.simulation._progress, generation=generation + 1)
            instance.simulation._progress_condition.notify_all()
        connection.close()
        instance.stop()


def test_render_modes_start_with_the_first_mode_of_the_named_renderer() -> None:
    """Plan the first world with the first mode of ``renderer_name``, preloads after it, and offer every mode."""
    modes = (
        RendererMode("full.rtx", "RealTimePathTracing"),
        RendererMode("lite.gl", "OpenGL"),
        RendererMode("lite.gl", "Lit"),
    )
    instance = AppHost(
        open_world=lambda *_, **__: None,
        scene="unused",
        viewports=[ViewportSpec(index=0, product="/Render/Product", camera="/Camera")],
        renderer_name="lite.gl",
        renderer_modes=modes,
        preload_renderer_modes=(modes[0],),
    )
    try:
        assert instance.simulation.renderer_plan == RendererPlan((modes[1], modes[0]))
        # The host plans later worlds from its viewports.
        assert instance.simulation._plans() == (RendererPlan((modes[1], modes[0])),) * 2  # noqa: SLF001
        state = instance.viewports.renderer_state(0)
        assert (state["current"], state["renderer"]) == ("OpenGL", "lite.gl")
        assert [entry["label"] for entry in state["modes"]] == [
            "RealTimePathTracing (full.rtx)",
            "OpenGL (lite.gl)",
            "Lit (lite.gl)",
        ]
        assert instance.viewports.renderer_name == "lite.gl"
    finally:
        instance.stop()


@pytest.mark.parametrize(
    ("modes", "message"),
    [
        ((RendererMode("lite.gl", "OpenGL"),), "offers no mode of full.rtx"),
        ((RendererMode("full.rtx", "RealTimePathTracing"),) * 2, "must not repeat a mode"),
    ],
)
def test_render_modes_must_be_distinct_and_include_the_named_renderer(
    modes: tuple[RendererMode, ...], message: str
) -> None:
    """Refuse modes that repeat, or that cannot start the named renderer, before creating anything."""
    with pytest.raises(ValueError, match=message):
        AppHost(open_world=lambda *_: None, scene="unused", renderer_modes=modes)


def test_preloaded_modes_must_be_offered() -> None:
    """Refuse to preload a mode clients cannot select."""
    with pytest.raises(ValueError, match="preload_renderer_modes must be offered"):
        AppHost(
            open_world=lambda *_: None,
            scene="unused",
            renderer_modes=(RendererMode("full.rtx", "RealTimePathTracing"),),
            preload_renderer_modes=(RendererMode("lite.gl", "OpenGL"),),
        )


def test_preloading_modes_that_share_a_participant_opens_that_participant_once() -> None:
    """Open one participant for modes that share it, with the default's settings, beside other preloaded renderers."""
    lit, diffuse, unlit = (RendererMode("lite.vk", mode, settings=mode) for mode in ("Lit", "Diffuse", "Unlit"))
    traced = RendererMode("full.rtx", "RealTimePathTracing")
    instance = AppHost(
        open_world=lambda *_: None,
        scene="unused",
        renderer_name="lite.vk",
        renderer_modes=(lit, diffuse, unlit, traced),
        preload_renderer_modes=(diffuse, unlit, traced),
    )
    try:
        assert instance.simulation.renderer_plan == RendererPlan((lit, traced))
    finally:
        instance.stop()


def test_a_host_without_render_modes_keeps_its_renderer() -> None:
    """Call the opener without a plan, so existing openers keep working, and refuse reloading renderers."""
    instance = AppHost(open_world=lambda *_: None, scene="unused")
    try:
        assert instance.simulation.renderer_plan is None
        with pytest.raises(ValueError, match="no renderer planner"):
            instance.simulation.reload_renderers()
    finally:
        instance.stop()


#: Phases the Electron shell labels (``LABELS`` in the client's electron/startup-phase.cts).
SHELL_PHASES = {"runtime", "scene", "world", "service", "first_frame"}


def _startup_phases(output: str) -> list[str]:
    """Parse the startup markers a host printed, checking the grammar and clock that startup-phase.cts expects.

    Args:
        output: Captured standard output.

    Returns:
        The phases in print order.
    """
    lines = [line for line in output.splitlines() if line.startswith(service.STARTUP_MARKER)]
    # The grammar startup-phase.cts matches: the marker, a word phase and non-negative decimal seconds.
    markers = [re.fullmatch(r"STARTUP (\w+) ([0-9]+\.[0-9]{2})", line) for line in lines]
    assert all(markers), lines
    seconds = [float(marker[2]) for marker in markers]
    assert seconds == sorted(seconds)
    phases = [marker[1] for marker in markers]
    assert set(phases) <= SHELL_PHASES
    return phases


def test_startup_prints_the_phase_markers_the_shell_parses(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """Starting a host without viewports prints ``STARTUP <phase> <seconds>`` for each of its phases, in order.

    Args:
        tmp_path: Directory for the scene.
        capsys: Captures the host's standard output.
    """
    scene = tmp_path / "scene.usda"
    scene.write_text(STAGE)
    capsys.readouterr()
    with AppHost(open_world=opener, scene=str(scene)) as started:
        deadline = time.monotonic() + 30
        while started.simulation.status()["scene"]["loading"]:
            assert time.monotonic() < deadline
            time.sleep(0.05)
    assert _startup_phases(capsys.readouterr().out) == ["runtime", "service", "scene", "world"]


def test_startup_prints_the_first_frame_marker_when_a_viewport_presents(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """Starting a host with viewports wires their first-frame callback to the ``first_frame`` marker.

    Args:
        tmp_path: Directory for the scene.
        capsys: Captures the host's standard output.
    """

    class FirstFrameViewports:
        """Viewports that present their first frame when the test says so."""

        on_first_frame: Callable[[], None] | None = None

        def start(self) -> None:
            """Start presenting."""

        def stop(self) -> None:
            """Stop presenting."""

    scene = tmp_path / "scene.usda"
    scene.write_text(STAGE)
    instance = AppHost(open_world=opener, scene=str(scene))
    viewports = FirstFrameViewports()
    instance.viewports = viewports
    capsys.readouterr()
    try:
        instance.start()
        assert viewports.on_first_frame is not None
        viewports.on_first_frame()
    finally:
        instance.stop()
    phases = _startup_phases(capsys.readouterr().out)
    assert phases[:3] == ["runtime", "service", "scene"] and phases.count("first_frame") == 1


@pytest.fixture(scope="module")
def host(tmp_path_factory: pytest.TempPathFactory) -> Iterator[AppHost]:
    """Provide host behavior for the test.

    Args:
        tmp_path_factory: Test input for tmp path factory.

    Yields:
        The initialized test resource, released after the test.
    """
    scene = tmp_path_factory.mktemp("scene") / "scene.usda"
    scene.write_text(STAGE)
    instance = AppHost(open_world=opener, scene=str(scene))
    instance.add_state("extra", lambda: {"answer": 42})
    instance.start()
    yield instance
    instance.stop()


def read_world_state_values(host: AppHost, paths: list[str], names: list[str]) -> dict:
    """Read current world-state attributes grouped by prim path.

    Args:
        host: Running viewer host.
        paths: Absolute prim paths to read.
        names: Attribute names to project.

    Returns:
        Attribute values keyed by prim path and attribute name.
    """
    identity = call(host, "GET", "/simulations")[1]["simulations"][0]["simulation_id"]
    route = f"/simulations/{identity}/world-state"
    at = call(host, "POST", route + ":read-simulation-time", {})[1]["simulation_time_ns"]
    status, result = call(
        host,
        "POST",
        route + ":read",
        {
            "read": {
                "select": ["usd-path", *names],
                "filter": {
                    "predicates": [
                        {
                            "attribute": "usd-path",
                            "op": "IN",
                            "values": {"packed_string": {"values": paths}},
                        }
                    ]
                },
                "simulation_time_range": {"simulation_time_ns": at},
            }
        },
    )
    assert status == 200, result
    rows = {}
    for group in result["result_sets"]:
        columns = {
            name: next(iter(column.values()))["values"]
            for name, column in zip(group["attributes"], group["columns"], strict=True)
        }
        for index, path in enumerate(columns.pop("usd-path")):
            rows.setdefault(path, {}).update({name: values[index] for name, values in columns.items()})
    return rows


def test_visualizer_scene_commit_uses_the_host_authoring_path(tmp_path: Path) -> None:
    """Verify visualizer scene commit uses the host authoring path.

    Args:
        tmp_path: Temporary directory for this test.
    """
    scene = tmp_path / "visualizer.usda"
    scene.write_text(STAGE)
    with AppHost(open_world=opener, scene=str(scene)) as instance:
        instance.visualizers.register(
            "debug", lambda: EmbeddedVisualizer("http://127.0.0.1:8080"), label="Debug", provider="test"
        )
        instance.visualizers.put_object("debug", "cube", {"value": [0, 0, 3]})
        instance.visualizers.bind_property("debug", "cube", path="/World/Cube", attribute="xformOp:translate")
        actor = session(instance)
        status, edit = call(instance, "POST", f"/visualizer/begin?session={actor}", {"name": "debug", "object": "cube"})
        assert status == 200
        body = {"name": "debug", "edit": edit["edit"], "value": [4, 5, 6]}
        assert call(instance, "POST", f"/visualizer/update?session={actor}", body)[0] == 200
        status, receipt = call(instance, "POST", f"/visualizer/commit?session={actor}", body)
        assert status == 200 and receipt["applied"]
        with instance.simulation.reading() as world:
            local = np.asarray(world.published.read(["/World/Cube"], "omni:xform").numpy()).reshape(4, 4)
        assert np.allclose(local[3, :3], [4, 5, 6])


def test_state_and_capabilities_without_viewports(host: AppHost) -> None:
    """Verify state and capabilities without viewports.

    Args:
        host: Test input for host.
    """
    status, state = call(host, "GET", "/state")
    assert status == 200 and state["views"] == [] and state["extra"] == {"answer": 42}
    capabilities = call(host, "GET", "/capabilities")[1]
    assert capabilities["renderer"] is None and capabilities["view_capacity"] == 0
    assert call(host, "GET", "/camera")[0] == 404


def test_inspection_route_preserves_runtime_transforms_and_velocities(
    host: AppHost, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Deliver computed simulation values without duplicating ordinary data-API attributes.

    Args:
        host: Running CPU test host.
        monkeypatch: Fixture restoring the world's inspection adapter.
    """
    from types import SimpleNamespace

    transform = {
        "matrix": np.eye(4).reshape(-1).tolist(),
        "position": [0, 0, 0],
        "rotation": [0, 0, 0],
        "scale": [1, 1, 1],
    }
    values = {"physics:velocity": [0, 0, -3], "physics:angularVelocity": [0, 45, 0]}
    snapshot = {
        "state": "ready",
        "time_ns": "1",
        "objects": {"/World/Cube": {"pose": None, "transform": transform, "values": {**values, "size": 1}}},
    }
    with host.simulation.reading() as world:
        monkeypatch.setattr(
            world, "inspection", SimpleNamespace(request=lambda *args, **kwargs: snapshot), raising=False
        )
    actor = session(host)
    status, result = call(
        host,
        "POST",
        f"/prim/inspection?session={actor}",
        {"paths": ["/World/Cube"], "generation": host.simulation.progress.generation},
    )
    assert status == 200, result
    assert result["objects"]["/World/Cube"] == {"pose": None, "transform": transform, "values": values}


@pytest.mark.parametrize(
    ("body", "status", "code"),
    [
        ({"role": "admin"}, 400, "unknown_role"),
        ({"role": "observer", "needs": "viewport"}, 400, "bad_needs"),
        ({"role": "observer", "client_info": [1]}, 400, "bad_client_info"),
        ({"role": "observer", "needs": ["viewport"]}, 409, "need_unavailable"),
    ],
)
def test_connect_refusals(host: AppHost, body: dict, status: int, code: str) -> None:
    """Verify connect refusals.

    Args:
        host: Test input for host.
        body: Test input for body.
        status: HTTP response status.
        code: Test input for code.
    """
    answer, payload = call(host, "POST", "/connect", body)
    assert answer == status and payload["code"] == code


def test_legacy_command_route_is_removed(host: AppHost) -> None:
    """Even registered internal verbs are not exposed through a generic HTTP endpoint.

    Args:
        host: Running test host.
    """
    host.inbox.register("custom", lambda command: "done")
    operator = session(host, "operator")
    assert call(host, "POST", f"/command?session={operator}", {"verb": "custom"})[0] == 404


def test_stage_reads(host: AppHost) -> None:
    """Verify stage reads.

    Args:
        host: Test input for host.
    """
    assert "/World" in read_world_state_values(host, ["/"], ["usd-children"])["/"]["usd-children"]
    assert call(host, "GET", "/prim/metadata")[1]["code"] == "no_path"
    assert call(host, "GET", "/prim/metadata?path=/Missing")[1]["valid"] is False
    metadata = call(host, "GET", "/prim/metadata?path=/World/Cube&path=/World/Cube")[1]
    assert metadata["simulation_id"]
    assert all("value" not in row and "ambiguous" not in row for row in metadata["attributes"])
    assert read_world_state_values(host, ["/World/Cube"], ["size"])["/World/Cube"]["size"] == 1.0


def property_body(path: str, name: str, value: object, kind: str = "double") -> dict:
    """Build a standard one-row property update."""
    return {
        "write": [
            {
                "update": {
                    "keys": {"packed_string": {"values": [path]}},
                    "attributes": [name],
                    "columns": [{f"packed_{kind}": {"values": [value]}}],
                }
            }
        ]
    }


def write_path(host: AppHost, actor: str) -> str:
    """Discover the current standard write resource for this session."""
    identifier = call(host, "GET", "/simulations")[1]["simulations"][0]["simulation_id"]
    return f"/simulations/{identifier}/world-state:write?session={actor}"


def test_property_edits(host: AppHost) -> None:
    """Property updates use the standard route and update the rendered transform."""
    constructor = session(host)
    path = write_path(host, constructor)
    assert call(host, "POST", path, property_body("/World/Cube", "xformOp:rotateZ", 90, "float")) == (200, {})
    with host.simulation.reading() as world:
        local = np.asarray(world.published.read(["/World/Cube"], "omni:xform").numpy()).reshape(4, 4)
    assert np.allclose(local[0, :3], [0.0, 1.0, 0.0], atol=1e-6) and np.allclose(local[3, :3], [0.0, 0.0, 3.0])
    assert call(host, "POST", path, {})[1]["code"] == "INVALID_ARGUMENT"
    assert call(host, "POST", path, property_body("/World/Cube", "nope", 1))[1]["code"] == "NOT_FOUND"
    assert call(host, "POST", path, property_body("/World/Cube", "size", "x"))[1]["code"] == "INVALID_ARGUMENT"
    assert (
        call(host, "POST", write_path(host, session(host, "operator")), property_body("/World/Cube", "size", 2))[0]
        == 403
    )
    assert call(host, "POST", f"/prim/property?session={constructor}", {})[0] == 404


def test_command_receipts(host: AppHost) -> None:
    """Keep external edit receipts scoped to their author and world generation."""
    author = session(host)
    generation = host.simulation.progress.generation
    write = write_path(host, author) + "&command_id=edit-1"
    receipt = f"/prim/command?id=edit-1&generation={generation}&session={author}&source=external"
    body = property_body("/World/Cube", "xformOp:rotateZ", 90, "float")
    assert call(host, "POST", write, body)[0] == 200
    status, applied = call(host, "GET", receipt)
    assert status == 200 and applied["state"] == "applied"
    assert call(host, "POST", write, body)[0] == 200
    assert call(host, "GET", receipt)[1] == applied
    assert call(host, "POST", write, property_body("/World/Cube", "xformOp:rotateZ", 45, "float"))[0] == 409
    other = receipt.replace(author, session(host))
    assert call(host, "GET", other)[1] == {"state": "unknown"}
    stale = receipt.replace(f"generation={generation}", f"generation={generation + 1}")
    assert call(host, "GET", stale)[1] == {"state": "unknown"}
    assert call(host, "GET", f"/prim/command?id=edit-1&session={author}")[0] == 400
    unknown = call(host, "GET", receipt.replace("source=external", "source=renderer"))
    assert (unknown[0], unknown[1]["code"], unknown[1]["message"]) == (
        400,
        "INVALID_ARGUMENT",
        "Unknown property command source",
    )
    observer = receipt.replace(author, session(host, "observer"))
    assert call(host, "GET", observer)[0] == 403


def test_browsing_and_content_edits(host: AppHost, tmp_path: Path) -> None:
    """Verify browsing and content edits.

    Args:
        host: Test input for host.
        tmp_path: Temporary directory for this test.
    """
    constructor = session(host)
    assert call(host, "GET", "/roots")[1]["roots"]
    assert call(host, "GET", "/browse")[1]["code"] == "no_path"
    assert call(host, "GET", f"/browse?path={tmp_path / 'missing'}")[1]["code"] == "not_found"
    (tmp_path / "file.txt").write_text("x")
    assert call(host, "GET", f"/browse?path={tmp_path / 'file.txt'}")[1]["code"] == "not_a_directory"
    made = call(host, "POST", f"/content/mkdir?session={constructor}", {"parent": str(tmp_path), "name": "made"})
    assert made == (200, {"path": str(tmp_path / "made")})
    again = call(host, "POST", f"/content/mkdir?session={constructor}", {"parent": str(tmp_path), "name": "made"})
    assert again[0] == 409 and again[1]["code"] == "exists"
    refused = call(host, "POST", f"/content/mkdir?session={constructor}", {"parent": str(tmp_path), "name": "a/b"})
    assert refused[1]["code"] == "refused"
    assert (
        call(host, "POST", f"/content/mkdir?session={constructor}", {"parent": str(tmp_path)})[1]["code"]
        == "missing_argument"
    )
    assert call(host, "POST", f"/content/explode?session={constructor}", {})[1]["code"] == "unknown_route"
    assert call(host, "POST", f"/content/delete?session={session(host, 'operator')}", {"path": str(tmp_path)})[0] == 403
    listing = call(host, "GET", f"/browse?path={tmp_path}&dirs_only=1")[1]
    assert [entry["name"] for entry in listing["entries"]] == ["made"]


@pytest.fixture(scope="module")
def route_host(tmp_path_factory: pytest.TempPathFactory) -> Iterator[AppHost]:
    """Run a CPU host that is private to this module."""
    scene = tmp_path_factory.mktemp("routes") / "scene.usda"
    scene.write_text(STAGE)
    with AppHost(open_world=opener, scene=str(scene)) as instance:
        yield instance


def raiser(error: Exception) -> Callable[..., Any]:
    """Build a function that always raises the given error."""

    def fail(*_args: Any, **_kwargs: Any) -> Any:
        raise error

    return fail


def test_simulation_control_rejects_absolute_time_and_policy(route_host: AppHost) -> None:
    """Reject scheduling fields on simulation control actions."""
    operator = session(route_host, "operator")
    identity = call(route_host, "GET", "/simulations")[1]["simulations"][0]["simulation_id"]
    body = {"at_ns": 10**15, "late_policy": "reject"}
    status, result = call(route_host, "POST", f"/simulations/{identity}:pause?session={operator}", body)
    assert (status, result["code"]) == (400, "INVALID_ARGUMENT")


def test_inspection_rejects_a_mismatched_generation(route_host: AppHost) -> None:
    """Refuse inspection for any scene generation other than the current one."""
    actor = session(route_host)
    mismatched = route_host.simulation.progress.generation + 1
    status, error = call(
        route_host,
        "POST",
        f"/prim/inspection?session={actor}",
        {"paths": [], "generation": mismatched},
    )
    assert (status, error["code"]) == (409, "scene_changed")


def test_inspection_reports_unsupported_without_an_adapter(
    route_host: AppHost, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Report an unsupported state when the world has no inspection adapter."""
    actor = session(route_host)
    generation = route_host.simulation.progress.generation
    with route_host.simulation.reading() as world:
        monkeypatch.setattr(world, "inspection", None, raising=False)
    status, result = call(
        route_host,
        "POST",
        f"/prim/inspection?session={actor}",
        {"paths": [], "generation": generation},
    )
    assert (status, result) == (200, {"state": "unsupported", "generation": generation})


def test_inspection_maps_adapter_value_errors_to_bad_requests(
    route_host: AppHost, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Return the adapter's validation message as a bad_inspection error."""
    actor = session(route_host)
    generation = route_host.simulation.progress.generation
    adapter = SimpleNamespace(request=raiser(ValueError("too many paths")))
    with route_host.simulation.reading() as world:
        monkeypatch.setattr(world, "inspection", adapter, raising=False)
    status, error = call(
        route_host,
        "POST",
        f"/prim/inspection?session={actor}",
        {"paths": ["/A"], "generation": generation},
    )
    assert (status, error["code"], error["message"]) == (
        400,
        "bad_inspection",
        "too many paths",
    )


@pytest.mark.parametrize("missing", ["keys", "attributes", "columns"])
def test_property_write_validation_errors(route_host: AppHost, missing: str) -> None:
    """Reject incomplete typed property writes before touching the stage."""
    actor = session(route_host)
    body = property_body("/World/Cube", "size", 2)
    del body["write"][0]["update"][missing]
    status, error = call(route_host, "POST", write_path(route_host, actor), body)
    assert (status, error["code"]) == (400, "INVALID_ARGUMENT")


def test_property_write_timeout_reports_possible_application(
    route_host: AppHost, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Map an uncertain publication to 408 and warn that the edit may still apply."""
    actor = session(route_host)
    pending = SimpleNamespace(result=raiser(TimeoutError("no receipt")))
    with route_host.simulation.reading() as world:
        monkeypatch.setattr(world.external_client, "write", lambda *args, **kwargs: pending)
    body = property_body("/World/Cube", "size", 2)
    status, error = call(route_host, "POST", write_path(route_host, actor), body)
    assert (status, error["code"]) == (408, "TIMEOUT")
    assert "may still apply" in error["message"]


@pytest.mark.parametrize("identifier", ["", "x" * 65])
def test_command_receipt_requires_a_bounded_identifier(route_host: AppHost, identifier: str) -> None:
    """Reject receipt lookups whose identifier is empty or longer than 64 characters."""
    actor = session(route_host)
    generation = route_host.simulation.progress.generation
    status, error = call(
        route_host,
        "GET",
        f"/prim/command?id={identifier}&generation={generation}&session={actor}",
    )
    assert (status, error["code"]) == (400, "invalid_command")
    assert error["message"] == "A command identifier is required"


def test_browse_maps_permission_errors_to_forbidden(route_host: AppHost, monkeypatch: pytest.MonkeyPatch) -> None:
    """Report an unreadable directory as 403 access_denied."""
    monkeypatch.setattr(service.content, "list_directory", raiser(PermissionError("no access")))
    status, error = call(route_host, "GET", "/browse?path=/anywhere")
    assert (status, error["code"], error["message"]) == (
        403,
        "access_denied",
        "no access",
    )


def test_content_copy_honors_an_optional_name(route_host: AppHost, tmp_path: Path) -> None:
    """Copy an entry under the optional name, and ignore a null name."""
    actor = session(route_host)
    (tmp_path / "source.txt").write_text("data")
    (tmp_path / "target").mkdir()
    url = f"/content/copy?session={actor}"
    body = {
        "source": str(tmp_path / "source.txt"),
        "destination": str(tmp_path / "target"),
        "name": "renamed.txt",
    }
    assert call(route_host, "POST", url, body) == (
        200,
        {"path": str(tmp_path / "target" / "renamed.txt")},
    )
    assert (tmp_path / "target" / "renamed.txt").read_text() == "data"
    status, result = call(route_host, "POST", url, {**body, "name": None})
    assert (status, result) == (200, {"path": str(tmp_path / "target" / "source.txt")})


@pytest.mark.parametrize("name", ["", 5])
def test_content_copy_rejects_an_invalid_optional_name(route_host: AppHost, tmp_path: Path, name: object) -> None:
    """Refuse a present but empty or non-string optional name."""
    actor = session(route_host)
    (tmp_path / "source.txt").write_text("data")
    body = {
        "source": str(tmp_path / "source.txt"),
        "destination": str(tmp_path),
        "name": name,
    }
    status, error = call(route_host, "POST", f"/content/copy?session={actor}", body)
    assert (status, error["code"], error["message"]) == (
        400,
        "missing_argument",
        "'name' must be a non-empty string",
    )


def test_content_edits_map_filesystem_errors(route_host: AppHost, tmp_path: Path) -> None:
    """Map missing sources to 404 and a file used as a destination directory to 400."""
    actor = session(route_host)
    (tmp_path / "plain.txt").write_text("x")
    url = f"/content/move?session={actor}"
    status, error = call(
        route_host,
        "POST",
        url,
        {"source": str(tmp_path / "missing"), "destination": str(tmp_path)},
    )
    assert (status, error["code"]) == (404, "not_found")
    status, error = call(
        route_host,
        "POST",
        url,
        {
            "source": str(tmp_path / "plain.txt"),
            "destination": str(tmp_path / "plain.txt"),
        },
    )
    assert (status, error["code"]) == (400, "not_a_directory")


@pytest.mark.parametrize(
    ("failure", "status", "code"),
    [
        (PermissionError("denied"), 403, "access_denied"),
        (OSError("disk full"), 500, "io_error"),
    ],
)
def test_content_edits_map_permission_and_io_errors(
    route_host: AppHost,
    monkeypatch: pytest.MonkeyPatch,
    failure: OSError,
    status: int,
    code: str,
) -> None:
    """Map permission failures to 403 and any other OS failure to 500."""
    actor = session(route_host)
    monkeypatch.setitem(service._CONTENT_EDITS, "delete", (raiser(failure), ("path",), ()))
    answer, error = call(route_host, "POST", f"/content/delete?session={actor}", {"path": "/anywhere"})
    assert (answer, error["code"], error["message"]) == (status, code, str(failure))


def test_scene_switches(host: AppHost, tmp_path: Path) -> None:
    """Verify scene switches.

    Args:
        host: Test input for host.
        tmp_path: Temporary directory for this test.
    """
    constructor = session(host)
    assert call(host, "POST", f"/scene?session={constructor}", {})[1]["code"] == "no_path"
    assert call(host, "POST", f"/scene?session={constructor}", {"path": str(tmp_path / "x.usda")})[0] == 404
    other = tmp_path / "other.usda"
    other.write_text(STAGE.replace("double size = 1", "double size = 4"))
    status, result = call(host, "POST", f"/scene?session={constructor}", {"path": str(other)})
    assert status == 202 and result["accepted"]
    deadline = time.monotonic() + 30
    while call(host, "GET", "/state")[1]["scene"]["loading"]:
        assert time.monotonic() < deadline
        time.sleep(0.05)
    assert read_world_state_values(host, ["/World/Cube"], ["size"])["/World/Cube"]["size"] == 4.0


def test_the_constructor_role_needs_the_launch_token(host: AppHost) -> None:
    """Verify the constructor role needs the launch token.

    Args:
        host: Test input for host.
    """
    for body in (
        {"role": "constructor"},
        {"role": "constructor", "token": "wrong"},
        {"role": "constructor", "token": 7},
    ):
        status, error = call(host, "POST", "/connect", body)
        assert status == 403 and error["code"] == "token_required"
    assert call(host, "POST", "/connect", {"role": "operator"})[0] == 201
    assert call(host, "POST", "/connect", {"role": "constructor", "token": host.token})[1]["role"] == "constructor"


def test_read_only_hosts_refuse_writes(tmp_path: Path) -> None:
    """Verify read only hosts refuse writes.

    Args:
        tmp_path: Temporary directory for this test.
    """
    scene = tmp_path / "scene.usda"
    scene.write_text(STAGE)
    with AppHost(open_world=opener, scene=str(scene), content_writes=False, stage_writes=False, token="t" * 32) as host:
        constructor = session(host)
        status, error = call(
            host, "POST", f"/content/mkdir?session={constructor}", {"parent": str(tmp_path), "name": "x"}
        )
        assert status == 503 and error["code"] == "no_content_edit"
        edit = property_body("/World/Cube", "size", 2)
        status, error = call(host, "POST", write_path(host, constructor), edit)
        assert status == 403 and error["code"] == "PERMISSION_DENIED"
        assert host.token == "t" * 32


@pytest.mark.parametrize("stage_writes", [False, True])
def test_stage_write_policy_applies_to_capabilities_and_property_metadata(tmp_path: Path, stage_writes: bool) -> None:
    """Advertise host policy and suppress writable metadata without suppressing inspection."""
    scene = tmp_path / "scene.usda"
    scene.write_text(STAGE)
    with AppHost(open_world=opener, scene=str(scene), stage_writes=stage_writes) as host:
        assert call(host, "GET", "/capabilities")[1]["stage_writes"] is stage_writes
        status, connection = call(host, "POST", "/connect", {"role": "constructor", "token": host.token})
        assert status == 201
        assert connection["capabilities"]["stage_writes"] is stage_writes
        status, metadata = call(host, "GET", "/prim/metadata?path=/World/Cube")
        assert status == 200 and metadata["valid"]
        size = next(row for row in metadata["attributes"] if row["name"] == "size")
        assert size["readable"] and size["writable"] is stage_writes
        if not stage_writes:
            assert all(not row["writable"] for row in metadata["attributes"])
            assert size["write_reason"] == "This host serves the stage read-only"
        assert read_world_state_values(host, ["/World/Cube"], ["size"])["/World/Cube"]["size"] == 1.0


def test_a_failed_start_leaves_nothing_running(tmp_path: Path) -> None:
    """Verify a failed start leaves nothing running.

    Args:
        tmp_path: Temporary directory for this test.
    """
    host = AppHost(open_world=opener, scene=str(tmp_path / "missing.usda"))
    with pytest.raises(RuntimeError):
        host.start()
    host.stop()


def test_the_world_gate_prefers_a_waiting_writer() -> None:
    """Verify the world gate prefers a waiting writer."""
    gate = _WorldGate()
    order: list[str] = []
    reading = threading.Event()

    def writer() -> None:
        """Provide writer for the test."""
        with gate.write():
            order.append("writer")

    def late_reader() -> None:
        """Provide late reader for the test."""
        with gate.read():
            order.append("late reader")

    with gate.read():
        reading.set()
        writing = threading.Thread(target=writer)
        writing.start()
        time.sleep(0.05)
        late = threading.Thread(target=late_reader)
        late.start()
        time.sleep(0.05)
        assert order == []
    writing.join(5)
    late.join(5)
    assert order == ["writer", "late reader"]


def test_listening_callback_can_serve_loading_state_before_opening(tmp_path: Path) -> None:
    """Clients can load the application before the first scene is initialized.

    Args:
        tmp_path: Temporary scene directory.
    """
    scene = tmp_path / "scene.usda"
    scene.write_text(STAGE)
    observed = []
    instance = AppHost(open_world=opener, scene=str(scene))

    def on_listening() -> None:
        """Provide on listening for the test."""
        status, state = call(instance, "GET", "/state")
        assert status == 200
        assert state["scene"]["loading"]
        observed.append(state)

    try:
        instance.start(on_listening=on_listening)
        assert len(observed) == 1
        assert not instance.state()["scene"]["loading"]
    finally:
        instance.stop()


@pytest.mark.parametrize("action", ["activate", "close", "expire", "reopen", "reset"])
def test_open_view_during_first_step(tmp_path: Path, monkeypatch: pytest.MonkeyPatch, action: str) -> None:
    """Open and resize a pending pane over HTTP before the first simulation step finishes.

    Args:
        tmp_path: Temporary scene directory.
        monkeypatch: Fixture for holding the first step.
        action: What happens to the pending subscription before the step finishes.
    """
    scene = tmp_path / "scene.usda"
    scene.write_text(STAGE + """def Camera "Free" {}
def RenderProduct "Product" {
    rel camera = </Free>
}
""")
    specs = []
    host = AppHost(
        open_world=opener,
        scene=str(scene),
        viewports=specs,
        viewport_factory=lambda i: ViewportSpec(index=i, product="/Product", camera="/Free"),
    )
    entered, release = threading.Event(), threading.Event()
    step = host.simulation._step
    created = []

    def create(spec: ViewportSpec) -> Future:
        """Simulate successful publication without a renderer."""
        created.append(spec)
        done = Future()
        done.set_result(None)
        return done

    def fail() -> int:
        raise RuntimeError("first frame failed")

    def held_step(world: World, *, simulate: bool = False) -> None:
        """Hold the actual world gate as a cold renderer would."""
        world.create_viewport = create
        if action == "reset" and not entered.is_set():
            world.step_frame = fail
        entered.set()
        assert release.wait(15)
        step(world, simulate=simulate)

    monkeypatch.setattr(host.simulation, "_step", held_step)
    try:
        with ThreadPoolExecutor() as pool:
            startup = pool.submit(host.start)
            try:
                assert entered.wait(10)
                owner = session(host)
                path = f"/managed-viewports/open?session={owner}"
                status, pane = pool.submit(call, host, "POST", path, {"source": "full.rtx"}).result(timeout=3)
                assert status == 200 and pane["phase"] == "starting"
                update = {"id": pane["id"], "visible": True, "width": 320, "height": 240}
                path = f"/managed-viewports/update?session={owner}"
                assert pool.submit(call, host, "POST", path, update).result(timeout=3)[0] == 200
                if action == "close":
                    path = f"/managed-viewports/close?session={owner}"
                    assert pool.submit(call, host, "POST", path, {"id": pane["id"]}).result(timeout=3)[0] == 200
                elif action in {"expire", "reopen"}:
                    host.viewport_manager.expire(idle_seconds=0)
                    if action == "reopen":
                        request = {"id": pane["id"], "source": "full.rtx"}
                        path = f"/managed-viewports/open?session={owner}"
                        assert pool.submit(call, host, "POST", path, request).result(timeout=3)[0] == 200
                if action in {"close", "expire"}:
                    deadline = time.monotonic() + 3
                    while host.viewports.allocated_count:
                        assert time.monotonic() < deadline, "Pane was not released while loading"
                        time.sleep(0.01)
                assert not created and not specs
            finally:
                release.set()
            startup.result(timeout=5)
        if action == "reset":
            assert "first frame failed" in host.simulation.status()["failure"]
            assert not created
            host.simulation.control_simulation(generation=host.simulation.progress.generation, action="stop")
        if action in {"close", "expire"}:
            assert not created and not specs
            return
        deadline = time.monotonic() + 5
        while not host.viewports.active_views():
            assert time.monotonic() < deadline, "Pane did not activate after the first step"
            time.sleep(0.01)
        assert len(created) == 1 and specs == created
        assert created[0].index == (1 if action == "reopen" else 0)
    finally:
        host.stop()


@pytest.mark.parametrize("reopen", [False, True])
def test_retire_pane_during_reset(tmp_path: Path, reopen: bool) -> None:
    """Retire the old product after a reset that already restored it.

    Args:
        tmp_path: Temporary scene directory.
        reopen: Expire the subscription and reuse its ID, or explicitly close it.
    """
    scene = tmp_path / "scene.usda"
    scene.write_text(
        STAGE
        + "".join(
            f'def Camera "Camera{i}" {{}}\ndef RenderProduct "Product{i}" {{\n    rel camera = </Camera{i}>\n}}\n'
            for i in range(2)
        )
    )
    specs, removed = [], []
    entered, release, retired = threading.Event(), threading.Event(), threading.Event()

    def create(spec: ViewportSpec) -> Future:
        done = Future()
        done.set_result(None)
        return done

    def remove(spec: ViewportSpec) -> None:
        removed.append(spec.index)
        retired.set()

    def open_world(scene: str, wake: Callable[[], None]) -> World:
        world = opener(scene, wake)
        world.viewport_specs = tuple(specs)
        world.create_viewport = create
        world.remove_viewport = remove
        if specs:
            step = world.step_frame

            def first_step() -> int:
                entered.set()
                assert release.wait(15)
                return step()

            world.step_frame = first_step
        return world

    host = AppHost(
        open_world=open_world,
        scene=str(scene),
        viewports=specs,
        viewport_factory=lambda i: ViewportSpec(index=i, product=f"/Product{i}", camera=f"/Camera{i}"),
    )
    try:
        host.start()
        owner = session(host)
        path = f"/managed-viewports/open?session={owner}"
        request = {"id": "pane", "source": "full.rtx"}
        assert call(host, "POST", path, request)[0] == 200
        deadline = time.monotonic() + 5
        while not host.viewports.active_views():
            assert time.monotonic() < deadline
            time.sleep(0.01)
        host.simulation.control_simulation(generation=host.simulation.progress.generation, action="stop")
        assert entered.wait(5)
        if reopen:
            host.viewport_manager.expire(idle_seconds=0)
        else:
            path = f"/managed-viewports/close?session={owner}"
            request = {"id": "pane"}
        with ThreadPoolExecutor() as pool:
            try:
                status, pane = pool.submit(call, host, "POST", path, request).result(timeout=3)
                assert status == 200
                assert pane["phase"] == "starting" if reopen else pane["closed"]
                assert not removed
            finally:
                release.set()
        assert retired.wait(5)
        if reopen:
            deadline = time.monotonic() + 5
            while not host.viewports.active_views():
                assert time.monotonic() < deadline
                time.sleep(0.01)
        assert removed == [0]
        assert [spec.index for spec in specs] == ([1] if reopen else [])
    finally:
        release.set()
        host.stop()


def test_command_status_does_not_wait_for_world_load(host: AppHost) -> None:
    """Command polling returns a retryable error while the world gate is held.

    Args:
        host: Running host serving the test scene.
    """
    token = session(host)
    with ThreadPoolExecutor(max_workers=1) as requests:
        with host.simulation._gate.write():  # noqa: SLF001
            status, body = requests.submit(
                call, host, "GET", f"/prim/command?id=pending&generation=1&session={token}"
            ).result(timeout=2)
    assert status == 503
    assert body["code"] == "reloading"


def test_session_reaper_survives_cleanup_failure() -> None:
    """Process later sessions and later expiry batches after a cleanup exception."""
    from unittest.mock import Mock

    sessions = [SimpleNamespace(session_id=str(index)) for index in range(3)]
    stub_host = SimpleNamespace(
        _session_stop=Mock(),
        sessions=Mock(),
        _release_session=Mock(side_effect=[RuntimeError("Cleanup failed"), None, None]),
    )
    stub_host._session_stop.wait.side_effect = [False, False, True]
    stub_host.sessions.expire.side_effect = [sessions[:2], sessions[2:]]
    AppHost._expire_sessions(stub_host)
    assert [call.args[0] for call in stub_host._release_session.call_args_list] == sessions


def test_static_host_does_not_advertise_a_viewport_factory(tmp_path: Path) -> None:
    """Do not offer client allocations when the host only supplies static specifications.

    Args:
        tmp_path: Temporary scene directory.
    """
    from isaacsim.application.host.impl.viewports import ViewportSpec

    scene = tmp_path / "scene.usda"
    scene.write_text(STAGE)
    with AppHost(
        open_world=opener,
        scene=str(scene),
        viewports=[ViewportSpec(index=0, product="/Render/Product", camera="/Camera")],
    ) as instance:
        status, capabilities = call(instance, "GET", "/capabilities")
        assert status == 200
        assert capabilities["view_capacity"] == 0
        assert capabilities["viewport_sources"] == []
        status, sources = call(instance, "GET", "/viewport-sources")
        assert status == 200
        assert sources["sources"] == []


def test_client_view_sessions_follow_the_scene_and_release_on_disconnect() -> None:
    """Attach client views to a new session with the scene path, and release them on disconnect."""
    instance = AppHost(
        open_world=lambda *_: None,
        scene="unused",
        viewports=[ViewportSpec(index=0, product="/Render/Product", camera="/Camera")],
    )
    attached, released = [], []
    original_attach, original_release = (
        instance.client_views.attach,
        instance.client_views.release,
    )

    def attach(item: Any) -> Any:
        """Record the attached session, then attach normally."""
        attached.append(item.session_id)
        return original_attach(item)

    def release(item: Any) -> Any:
        """Record the released session, then release normally."""
        released.append(item.session_id)
        return original_release(item)

    instance.client_views.attach = attach
    instance.client_views.release = release
    ApplicationHost.start(instance)
    try:
        actor = session(instance, "observer")
        assert attached == [actor]
        assert instance.sessions.get(actor).scene == instance.simulation.status()["scene"]["path"]
        assert call(instance, "POST", f"/disconnect?session={actor}")[0] == 200
        assert released == [actor]
    finally:
        instance.stop()
