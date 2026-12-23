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

"""Allocated viewports: lifecycle, streams, resizing, render vars, world restore, HTTP routes, frame publisher."""

from __future__ import annotations

import json
import struct
import sys
import time
from collections.abc import Callable, Iterator
from concurrent.futures import Future, ThreadPoolExecutor
from contextlib import contextmanager
from dataclasses import replace
from http import HTTPStatus
from io import BytesIO
from types import SimpleNamespace
from typing import Any
from unittest.mock import Mock, call

import numpy as np
import pytest
from fakes import FakeHost, FakeStage, FakeWorld, set_default_renderer
from isaacsim.application.host.impl import picking
from isaacsim.application.host.impl import viewports as viewports_module
from isaacsim.application.host.impl.run_loop import Progress, SimulationHost, _WorldGate
from isaacsim.application.host.impl.streams import StreamId, StreamRegistry
from isaacsim.application.host.impl.transport import (
    NoSuchViewError,
    RawResponse,
    ReloadingError,
    Router,
    ServiceError,
    StreamResponse,
    ViewportInactiveError,
)
from isaacsim.application.host.impl.viewports import ViewportSet, ViewportSpec
from isaacsim.application.host.impl.world import AttachedRenderer, RendererMode, RendererPlan
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.viewports.adapters import RendererOutput
from isaacsim.viewports.manager import ViewportFrame, to_rgba8
from isaacsim.viewports.presentation import FrameEncoder


def viewport_spec(index: int) -> ViewportSpec:
    """Create unique test output paths for a newly allocated pane.

    Args:
        index: Physical viewport identity.

    Returns:
        Camera and product specification for that pane.
    """
    return ViewportSpec(index=index, product=f"/Render/Viewport_{index}", camera=f"/ViewerCameras/Camera_{index}")


@pytest.fixture
def viewports() -> Iterator[tuple[ViewportSet, FakeHost, FakeStage, StreamRegistry]]:
    """Open two independent panes, with only the first visible.

    Yields:
        Viewports, host, stage, and stream registry.
    """
    host, stage, streams = FakeHost(), FakeStage(), StreamRegistry()
    product = viewport_spec(0).product
    stage.values[(product, "orderedVars")] = [f"{product}/LdrColor", f"{product}/Albedo", f"{product}/Depth"]
    for name, data_type in (("LdrColor", "color4f"), ("Albedo", "color4f"), ("Depth", "float")):
        stage.values[(f"{product}/{name}", "dataType")] = [data_type]
        stage.values[(f"{product}/{name}", "sourceName")] = name

    def create(spec: ViewportSpec) -> Future:
        ready = Future()
        ready.set_result(None)
        return ready

    host.world.create_viewport = Mock(side_effect=create)
    host.world.remove_viewport = Mock()
    host.world.set_render_product_enabled = Mock()
    views = ViewportSet(host, stage, streams, [], encoder=FrameEncoder("png"), factory=viewport_spec)
    assert views.allocated_count == 0 and views.states() == []
    for index in (0, 1):
        assert views.allocate_view("client") == index
        views.prepare_view(index)
    views.set_demand(0, "pane", True)
    yield views, host, stage, streams
    views.stop()


def test_stopped_viewports_reject_new_panes(viewports: tuple) -> None:
    """A final HTTP request must not start a publisher during host shutdown."""
    views, _, _, _ = viewports
    count = views.allocated_count
    views.stop()
    with pytest.raises(RuntimeError, match="stopping"):
        views.allocate_view("client")
    assert views.allocated_count == count


def stream_names(streams: StreamRegistry) -> list[str]:
    """Provide stream names behavior for the test.

    Args:
        streams: Test input for streams.

    Returns:
        Value supplied by the test fixture.
    """
    return [str(stream) for stream in streams.streams()]


STREAM = StreamId(viewport_spec(0).product, "LdrColor")


def make_request(
    body: dict[str, Any] | None = None,
    params: dict[str, str] | None = None,
    view: int = 0,
) -> SimpleNamespace:
    """Build a request double that exposes what the viewport routes read.

    Args:
        body: JSON payload.
        params: Query parameters.
        view: Physical viewport number.

    Returns:
        Request test double.
    """
    params = params or {}
    return SimpleNamespace(
        session=None,
        view=lambda: view,
        json=lambda: body if body is not None else {},
        param=lambda key, default=None: params.get(key, default),
    )


def route(views: ViewportSet, method: str, path: str) -> Callable[[Any], Any]:
    """Register the viewport routes and return one handler.

    Args:
        views: Viewports whose routes to register.
        method: HTTP method.
        path: Route path.

    Returns:
        The route handler.
    """
    router = Router()
    views.register_routes(router)
    return router.resolve(method, path).handler


def serve_frames(host: FakeHost, reads: list[int] | None = None) -> None:
    """Make the fake world render a small RGBA frame whose id counts the reads.

    Args:
        host: Host whose world renders.
        reads: Optional list that receives one entry per frame read.
    """
    reads = [] if reads is None else reads
    host.world.frames_stepped = 1

    def read() -> ViewportFrame:
        reads.append(1)
        return ViewportFrame(np.zeros((2, 2, 4), np.uint8), len(reads))

    host.world.renderer_output = lambda path, product: RendererOutput(read)


def wait_until(condition: Callable[[], bool], what: str) -> None:
    """Poll a condition driven by a background thread.

    Args:
        condition: Predicate to wait for.
        what: Failure description.
    """
    deadline = time.monotonic() + 5
    while not condition():
        assert time.monotonic() < deadline, f"Timed out waiting for {what}"
        time.sleep(0.001)


def publish_frame(streams: StreamRegistry) -> None:
    """Publish one encoded frame for the first pane's stream.

    Args:
        streams: Stream registry the viewports publish to.
    """
    streams.publish(
        STREAM,
        b"png-bytes",
        sim_time_ns=7,
        width=2,
        height=2,
        encoding="png",
        capture={"sequence": "3"},
    )


@pytest.mark.parametrize(
    ("kwargs", "message"),
    [
        ({"specs": [viewport_spec(1)]}, "indexed 0..N-1"),
        ({"renderer_name": "metal"}, "unsupported renderer: metal"),
        ({"renderer_modes": [RendererMode("lite.gl", "OpenGL")]}, "renderer_modes offers no mode of full.rtx"),
        ({"preload_modes": [RendererMode("lite.gl", "OpenGL")]}, "preload_modes must be offered by renderer_modes"),
        (
            {"presentation": "carrier-pigeon"},
            "Unsupported presentation: carrier-pigeon",
        ),
    ],
)
def test_construction_rejects_invalid_configuration(kwargs: dict[str, Any], message: str) -> None:
    """Reject mis-indexed specs, unknown or unoffered renderers and unknown presentation modes up front."""
    options = {"specs": [], "renderer_name": "full.rtx", "presentation": "http"} | kwargs
    specs = options.pop("specs")
    with pytest.raises(ValueError, match=message):
        ViewportSet(FakeHost(), FakeStage(), StreamRegistry(), specs, **options)


def test_allocation_requires_a_factory() -> None:
    """A host created with a fixed set of panes cannot allocate more."""
    views = ViewportSet(FakeHost(), FakeStage(), StreamRegistry(), [viewport_spec(0)])
    with pytest.raises(ValueError, match="dynamic viewports"):
        views.allocate_view("client")
    assert views.allocated_count == 1


def test_panes_allocated_after_start_get_a_running_publisher(
    viewports: tuple,
) -> None:
    """Start the publisher of a pane allocated while the set is already running."""
    views, host, _, _ = viewports
    host.wait_for_progress = lambda steps, timeout_s: time.sleep(0.001) or host.progress
    views.start()
    index = views.allocate_view("client")
    assert views._slot(index).publisher.alive  # noqa: SLF001
    views.stop()
    assert not views._slot(index).publisher.alive  # noqa: SLF001


def test_close_pending_pane_during_loading(viewports: tuple, monkeypatch: pytest.MonkeyPatch) -> None:
    """Retiring a waiting pane must cancel its provider before the world becomes available.

    Args:
        viewports: Viewports with two prepared panes.
        monkeypatch: Fixture for closing a pane between attempts.
    """
    views, host, _, _ = viewports
    host.reloading = True
    host.reading = Mock(side_effect=ReloadingError("loading"))
    index = views.allocate_view("client")
    assert [spec.index for spec in views._specs] == [0, 1]

    def close_during_wait(timeout: float) -> None:
        """Close on the first retry and fail immediately on any further wait."""
        assert views.allocated_count == 3
        views.remove_view(index)

    monkeypatch.setattr(views._stopping, "wait", close_during_wait)
    with pytest.raises(NoSuchViewError):
        views.prepare_view(index)
    assert views.allocated_count == 2
    host.world.remove_viewport.assert_not_called()


def test_failed_world_rejects_new_panes(viewports: tuple) -> None:
    """A failed scene load with no fallback must reject allocation immediately.

    Args:
        viewports: Viewport fixture.
    """
    views, host, _, _ = viewports
    host.world_load_state = Mock(return_value=(False, "missing layer"))
    with pytest.raises(ReloadingError, match="missing layer"):
        views.allocate_view("client")
    assert views.allocated_count == 2


def test_prepare_view_stops_when_the_set_is_stopping(
    viewports: tuple,
) -> None:
    """Refuse to create the runtime subtree once shutdown has begun."""
    views, _, _, _ = viewports
    views.stop()
    with pytest.raises(RuntimeError, match="stopping"):
        views.prepare_view(0)


def test_prepare_view_explains_a_world_without_viewport_creation(viewports: tuple) -> None:
    """A host with a viewport factory whose world was not given a viewport template refuses clearly.

    Args:
        viewports: Viewports, host, stage, and stream registry.
    """
    views, host, _, _ = viewports
    host.world.create_viewport = None
    with pytest.raises(RuntimeError, match="viewport template"):
        views.prepare_view(0)


@pytest.mark.parametrize(("loading", "deadline"), [(False, 30), (True, 600)])
def test_prepare_view_gives_up_after_the_reload_deadline(
    viewports: tuple, monkeypatch: pytest.MonkeyPatch, loading: bool, deadline: int
) -> None:
    """Retry while the world reloads, then surface the reload error once the deadline has passed."""
    views, host, _, _ = viewports
    host.reloading = loading
    ticks = iter([0.0, deadline])
    monkeypatch.setattr(viewports_module, "time", SimpleNamespace(monotonic=lambda: next(ticks)))
    attempts = []

    def reloading(*, wait: bool = True) -> Any:
        attempts.append(wait)
        raise ReloadingError("world is rebuilding")

    host.reading = reloading
    with pytest.raises(ReloadingError, match="rebuilding"):
        views.prepare_view(0)
    assert attempts == [False]


@pytest.mark.parametrize("already_loading", [True, False])
def test_prepare_view_waits_for_the_first_render_before_timing_publication(
    viewports: tuple, monkeypatch: pytest.MonkeyPatch, already_loading: bool
) -> None:
    """Allow a cold first frame to take longer than publication of the runtime viewport."""
    views, host, _, _ = viewports
    host.world_load_state = Mock(side_effect=[(already_loading, None), (not already_loading, None), (False, None)])
    ticks = iter([0.0, 510.0])
    monkeypatch.setattr(viewports_module, "time", SimpleNamespace(monotonic=lambda: next(ticks)))
    host.reading = Mock(side_effect=[ReloadingError("compiling shaders"), host.reading(wait=False)])
    pending = Mock()
    host.world.create_viewport = Mock(return_value=pending)
    views.prepare_view(0)
    pending.result.assert_called_once_with(timeout=30)


@pytest.mark.parametrize("late_provider", [False, True])
def test_pending_pane_survives_a_failed_first_step(
    viewports: tuple, monkeypatch: pytest.MonkeyPatch, late_provider: bool
) -> None:
    """Keep the subscription pending until reset without submitting to a failed world.

    Args:
        viewports: Viewports and host with a working renderer.
        monkeypatch: Fixture for advancing startup and reset between retries.
        late_provider: Start preparation after the first step has already failed.
    """
    views, fake_host, _, _ = viewports
    host = SimulationHost(Mock(), "scene.usda")
    views._host = host
    failed = FakeWorld()
    failed.create_viewport = Mock(side_effect=ReloadingError("closed"))
    host._world = failed
    host._rebuilding = True

    ticks = iter([0.0, 75.0] if late_provider else [0.0, 1.0, 75.0])
    monkeypatch.setattr(viewports_module, "time", SimpleNamespace(monotonic=lambda: next(ticks)))

    def fail_then_reset(timeout: float) -> None:
        if host._rebuilding:
            host._rebuilding = False
            host._scene["loading"] = False
            host._failure = "renderer failed"
        else:
            assert host._failure == "renderer failed"
            host._failure = None
            host._world = fake_host.world

    if late_provider:
        fail_then_reset(0)
    monkeypatch.setattr(views._stopping, "wait", fail_then_reset)
    fake_host.world.create_viewport.reset_mock()
    views.prepare_view(0)
    failed.create_viewport.assert_not_called()
    fake_host.world.create_viewport.assert_called_once_with(viewport_spec(0))


def test_prepare_view_reports_scene_load_failure(viewports: tuple) -> None:
    """Report a failed scene load without waiting for the cold-start deadline."""
    views, host, _, _ = viewports
    host.world_load_state = Mock(side_effect=[(True, None), (False, "missing layer")])
    host.reading = Mock(side_effect=ReloadingError("no world"))
    with pytest.raises(ReloadingError, match="missing layer"):
        views.prepare_view(0)
    host.reading.assert_called_once_with(wait=False)


@pytest.mark.parametrize("during_switch", [False, True])
def test_prepare_view_retries_a_rebuild_after_fallback(
    viewports: tuple, monkeypatch: pytest.MonkeyPatch, during_switch: bool
) -> None:
    """Retry a rebuild that temporarily has no world but still reports the last scene switch error."""
    views, fake_host, _, _ = viewports
    host = SimulationHost(Mock(), "scene.usda")
    views._host = host

    def rebuilding() -> None:
        # A failed switch reopened the original scene. Stop now rebuilds it with the error still visible.
        host._scene.update(loading=False, error="missing layer")
        host._rebuilding = True
        host._world = None

    def ready() -> None:
        host._scene.update(loading=False, error=None)
        host._rebuilding = False
        host._world = fake_host.world

    # Stop and physics resets can spend more than 30 seconds opening the replacement.
    ticks = iter([0.0, 45.0, 90.0])
    monkeypatch.setattr(viewports_module, "time", SimpleNamespace(monotonic=lambda: next(ticks)))
    if not during_switch:
        rebuilding()
    # Advance on each retry so the test exercises both entry points without a race with the simulation loop.
    transitions = iter([rebuilding, ready] if during_switch else [ready])
    monkeypatch.setattr(views._stopping, "wait", lambda timeout: next(transitions)())
    fake_host.world.create_viewport.reset_mock()
    views.prepare_view(0)
    fake_host.world.create_viewport.assert_called_once_with(viewport_spec(0))


def test_prepare_view_retries_while_the_world_reloads(
    viewports: tuple,
) -> None:
    """A reload before the deadline is retried until the viewport can be created."""
    views, host, _, _ = viewports
    world, attempts = host.world, []
    real_reading = host.reading

    def flaky(*, wait: bool = True) -> Any:
        attempts.append(wait)
        if len(attempts) == 1:
            raise ReloadingError("world is rebuilding")
        return real_reading(wait=wait)

    host.reading = flaky
    views.prepare_view(0)
    assert len(attempts) == 2
    assert world.create_viewport.call_count == 3  # Two fixture panes plus this retry.


def test_removal_reports_publisher_failure_but_still_retires_the_pane(
    viewports: tuple,
) -> None:
    """A publisher that cannot stop must not leave the pane's output behind."""
    views, host, _, _ = viewports
    publisher = views._slot(1).publisher  # noqa: SLF001
    publisher.stop = Mock(side_effect=RuntimeError("thread is stuck"))
    with pytest.raises(ExceptionGroup) as failure:
        views.remove_view(1)
    assert [str(error) for error in failure.value.exceptions] == ["thread is stuck"]
    host.world.remove_viewport.assert_called_once_with(viewport_spec(1))
    assert views.allocated_count == 1


def test_removal_yields_to_a_concurrent_removal_of_the_same_pane(
    viewports: tuple,
) -> None:
    """Retire a pane only once even when another caller removed it while its publisher was stopping."""
    views, host, _, _ = viewports
    publisher = views._slot(1).publisher  # noqa: SLF001
    stops = []

    def stop_while_another_caller_removes() -> None:
        """Let a second caller remove the same pane during the first stop only."""
        stops.append(None)
        if len(stops) == 1:
            views.remove_view(1)

    publisher.stop = stop_while_another_caller_removes
    views.remove_view(1)
    assert len(stops) == 2
    host.world.remove_viewport.assert_called_once_with(viewport_spec(1))
    assert views.allocated_count == 1


def test_routes_include_the_presenters_that_exist(
    viewports: tuple,
) -> None:
    """Presentation back ends contribute their own routes to the shared router."""
    views, _, _, _ = viewports
    views._gpu, views._media = Mock(), Mock()  # noqa: SLF001
    router = Router()
    views.register_routes(router)
    views._gpu.register_routes.assert_called_once_with(router)  # noqa: SLF001
    views._media.register_routes.assert_called_once_with(router)  # noqa: SLF001


def test_first_frame_callback_runs_once(viewports: tuple) -> None:
    """Notify the application of the first frame only the first time."""
    views, _, _, _ = viewports
    callback = Mock()
    views.on_first_frame = callback
    views._first_frame()  # noqa: SLF001
    views._first_frame()  # noqa: SLF001
    callback.assert_called_once_with()
    assert views.on_first_frame is None


def test_world_restore_removes_outputs_of_panes_that_no_longer_exist(
    viewports: tuple,
) -> None:
    """A rebuilt world may still hold viewport subtrees that this set closed; remove only those."""
    views, host, _, _ = viewports
    stale = viewport_spec(5)
    host.world.viewport_specs = [viewport_spec(0), viewport_spec(1), stale]
    views._restore(host.world)  # noqa: SLF001
    host.world.remove_viewport.assert_called_once_with(stale)


@pytest.mark.parametrize("in_snapshot", [True, False])
def test_reset_reconciles_a_close_before_restore(viewports: tuple, in_snapshot: bool) -> None:
    """A later world must retire each stale camera in its snapshot exactly once.

    Args:
        viewports: Viewports and host with two cameras.
        in_snapshot: Whether the opener captured the retiring pane before it closed.
    """
    views, host, _, _ = viewports
    host.reading = Mock(side_effect=ReloadingError("rebuilding"))
    views.remove_view(1)
    assert not host.world.remove_viewport.called
    host.world.viewport_specs = [viewport_spec(0), viewport_spec(1)] if in_snapshot else [viewport_spec(0)]
    views._restore(host.world)
    for listener in host.ready_listeners:
        listener(host.world)
    if in_snapshot:
        host.world.remove_viewport.assert_called_once_with(viewport_spec(1))
    else:
        host.world.remove_viewport.assert_not_called()


@pytest.mark.parametrize("shared", ["camera", "product", "both"])
@pytest.mark.parametrize("timing", ["before_restore", "before_ready", "after_ready", "cancel"])
def test_reset_orders_removal_before_reusing_paths(viewports: tuple, shared: str, timing: str) -> None:
    """A closed pane must retire before a factory can recreate its camera or render product.

    Args:
        viewports: Viewports and host with two cameras.
        shared: Paths the replacement reuses.
        timing: When the replacement opens or whether it closes before creation.
    """
    views, host, _, _ = viewports
    old = viewport_spec(1)
    host.world.viewport_specs = [viewport_spec(0), old]
    operations = Mock()
    operations.attach_mock(host.world.remove_viewport, "remove")
    operations.attach_mock(host.world.create_viewport, "create")
    if timing != "before_restore":
        views._restore(host.world)
    reading = host.reading
    host.reading = Mock(side_effect=ReloadingError("rebuilding"))
    views.remove_view(1)
    paths = {key: getattr(old, key) for key in ("camera", "product") if shared in (key, "both")}
    views._factory = lambda index: replace(viewport_spec(index), **paths)
    replacement = views.allocate_view("client")
    if timing == "before_restore":
        views._restore(host.world)
    host.reading = reading
    if timing == "cancel":
        views.remove_view(replacement)
    elif timing == "before_ready":
        views.prepare_view(replacement)
    for listener in host.ready_listeners:
        listener(host.world)
    if timing in ("before_restore", "after_ready"):
        views.prepare_view(replacement)
    expected = [call.remove(old)]
    if timing != "cancel":
        expected.append(call.create(replace(viewport_spec(replacement), **paths)))
    assert operations.mock_calls == expected


def test_selection_uses_backend_capability_and_redraws(viewports: tuple) -> None:
    """Forward normalized selection to any supporting backend, including while paused.

    Args:
        viewports: Allocated viewport fixture.
    """
    views, host, _, _ = viewports
    renderer = SimpleNamespace(supports_selection_outline=True, set_selection_outline=Mock())
    set_default_renderer(host.world, participant=renderer)
    views.renderer_name = "lite.gl"  # Capability, not a renderer-name special case, determines support.
    before = host.redraws
    for paths in (["/World/Cube", "/World/Cube"], []):
        response = views._selection_route(SimpleNamespace(json=lambda: {"paths": paths}))  # noqa: SLF001
        assert response == {"paths": list(dict.fromkeys(paths)), "views": 1, "supported": True}
        renderer.set_selection_outline.assert_called_with(response["paths"])
    assert host.redraws == before + 2
    assert views.renderer_state(0)["selection_outline"] is True


def test_selection_reports_unsupported_backend(viewports: tuple) -> None:
    """Keep logical selection available when the renderer cannot draw an outline.

    Args:
        viewports: Allocated viewport fixture.
    """
    views, host, _, _ = viewports
    renderer = SimpleNamespace(supports_selection_outline=False, set_selection_outline=Mock())
    set_default_renderer(host.world, participant=renderer)
    before = host.redraws
    response = views._selection_route(SimpleNamespace(json=lambda: {"paths": ["/World/Cube"]}))  # noqa: SLF001
    assert response == {"paths": ["/World/Cube"], "views": 0, "supported": False}
    renderer.set_selection_outline.assert_not_called()
    assert host.redraws == before


@pytest.mark.parametrize("paths", ["/World/Cube", ["relative/path"]])
def test_selection_route_rejects_invalid_paths(viewports: tuple, paths: Any) -> None:
    """A malformed selection is a bad request and leaves the shared selection untouched."""
    views, _, _, _ = viewports
    with pytest.raises(ServiceError) as failure:
        route(views, "POST", "/selection")(make_request({"paths": paths}))
    assert (failure.value.status, failure.value.code) == (
        HTTPStatus.BAD_REQUEST,
        "bad_selection",
    )
    assert views.selection.paths == []


def test_selection_is_forwarded_to_the_gizmo_capture(
    viewports: tuple,
) -> None:
    """Capture participants learn the selection even when the renderer cannot outline it."""
    views, host, _, _ = viewports
    host.world.gizmo_capture = SimpleNamespace(select=Mock())
    before = host.redraws
    response = route(views, "POST", "/selection")(make_request({"paths": ["/World/Cube"]}))
    assert response == {"paths": ["/World/Cube"], "views": 0, "supported": False}
    host.world.gizmo_capture.select.assert_called_once_with(["/World/Cube"])
    assert host.redraws == before + 1


TRACED = RendererMode("full.rtx", "RealTimePathTracing")
LIT = RendererMode("lite.gl", "OpenGL")
LIT_RTX = RendererMode("full.rtx", "OpenGL")
#: Modes with settings of one renderer, which share its participant.
LITE_LIT = RendererMode("lite.vk", "Lit", settings="lit")
LITE_DIFFUSE = RendererMode("lite.vk", "Diffuse", settings="diffuse")
LITE_UNLIT = RendererMode("lite.vk", "Unlit", settings="unlit")


def switchable(views: ViewportSet, host: FakeHost, *modes: RendererMode, preload: tuple = ()) -> ViewportSet:
    """Rebuild ``views`` with render modes, the first being the default, and two panes.

    Args:
        views: Fixture viewports whose host, stage and streams to reuse.
        host: Fake host that reloads renderers.
        *modes: Render modes offered.
        preload: Render modes every world opens.

    Returns:
        Viewports with two allocated panes.
    """
    views.stop()
    set_default_renderer(host.world, mode=modes[0])
    switching = ViewportSet(
        host,
        views._stage,  # noqa: SLF001
        views._streams,  # noqa: SLF001
        [],
        factory=viewport_spec,
        renderer_name=modes[0].renderer,
        renderer_modes=modes,
        preload_modes=preload,
    )
    assert switching.allocate_view("client") == 0
    assert switching.allocate_view("client") == 1
    return switching


def run_renderer(host: FakeHost, mode: RendererMode, *, outline: bool = False) -> AttachedRenderer:
    """Add a renderer of ``mode`` to the fake world, rendering no product yet.

    Args:
        host: Host whose world runs the renderer.
        mode: Render mode of the renderer.
        outline: Whether it supports selection outlines.

    Returns:
        The attached renderer.
    """
    attached = AttachedRenderer(
        mode,
        SimpleNamespace(supports_selection_outline=outline, set_selection_outline=Mock()),
        SimpleNamespace(capabilities={"point": True}, pick=Mock(return_value={"hits": []})),
    )
    host.world.renderers = (*host.world.renderers, attached)
    return attached


def fake_moves(host: FakeHost) -> list[Future]:
    """Make the fake world move products like the real one: a published move records the product's renderer.

    Args:
        host: Host whose world moves viewports.

    Returns:
        The futures of the moves requested so far, in order; complete them to publish the moves.
    """
    futures: list[Future] = []

    def move(spec: ViewportSpec, mode: RendererMode) -> Future:
        future: Future = Future()

        def publish(done: Future) -> None:
            if done.exception() is None:
                attached = next(attached for attached in host.world.renderers if attached.mode == mode)
                if attached is host.world.renderers[0]:
                    host.world.product_renderers.pop(spec.product, None)
                else:
                    host.world.product_renderers[spec.product] = attached

        # Registered before the viewport set's own callback, as the real world publishes before resolving.
        future.add_done_callback(publish)
        futures.append(future)
        return future

    host.world.move_viewport = Mock(side_effect=move)
    return futures


def renderer_phase(views: ViewportSet, view: int) -> tuple:
    """Summarize a pane's renderer block.

    Args:
        views: Viewports to read.
        view: Pane index.

    Returns:
        Current mode and renderer, requested mode, phase and error.
    """
    state = views.renderer_state(view)
    return state["current"], state["renderer"], state["requested"], state["phase"], state["error"]


@pytest.mark.parametrize(
    ("renderer_name", "mode", "label"),
    [("full.rtx", "RealTimePathTracing", "RealTimePathTracing (full.rtx)"), ("lite.gl", "OpenGL", "OpenGL (lite.gl)")],
)
def test_renderer_state_reports_the_mode_of_a_host_without_render_modes(
    renderer_name: str, mode: str, label: str
) -> None:
    """Report the renderer's own mode, labelled with its renderer, when the host offers no modes."""
    views = ViewportSet(FakeHost(), FakeStage(), StreamRegistry(), [viewport_spec(0)], renderer_name=renderer_name)
    state = views.renderer_state(0)
    # The fake world runs no renderer, so it does not report the mode as loaded.
    assert state["modes"] == [{"mode": mode, "renderer": renderer_name, "label": label, "loaded": False}]
    assert (state["current"], state["renderer"], state["interactive"]) == (mode, renderer_name, mode)
    assert (state["requested"], state["requested_renderer"], state["pending"], state["phase"], state["error"]) == (
        None,
        None,
        False,
        "idle",
        None,
    )


def test_renderer_route_only_accepts_the_current_mode_without_render_modes(
    viewports: tuple,
) -> None:
    """Keep the current mode as a no-op and reject anything else when the host offers no modes."""
    views, host, _, _ = viewports
    handler = route(views, "POST", "/renderer")
    with pytest.raises(ServiceError) as missing:
        handler(make_request({}))
    assert (missing.value.status, missing.value.code) == (
        HTTPStatus.BAD_REQUEST,
        "no_renderer_mode",
    )
    current = views.renderer_state(0)["current"]
    state, status = handler(make_request({"mode": current}))
    assert status == HTTPStatus.OK
    assert state["accepted"] is False and state["reason"] == "already-current" and state["current"] == current
    with pytest.raises(ServiceError) as unsupported:
        handler(make_request({"mode": "PathTracing"}))
    assert (unsupported.value.status, unsupported.value.code) == (
        HTTPStatus.BAD_REQUEST,
        "bad_renderer_mode",
    )
    assert "'PathTracing'" in unsupported.value.message
    assert host.reloads == 0


def test_a_switch_to_a_mode_the_world_does_not_run_reloads_only_that_viewport(viewports: tuple) -> None:
    """Reload with the requested mode planned for one pane, report it loading, and settle once the world reopens."""
    views, host, _, _ = viewports
    views = switchable(views, host, TRACED, LIT)
    try:
        assert views.renderer_state(0)["modes"] == [
            {
                "mode": "RealTimePathTracing",
                "renderer": "full.rtx",
                "label": "RealTimePathTracing (full.rtx)",
                "loaded": True,
            },
            {"mode": "OpenGL", "renderer": "lite.gl", "label": "OpenGL (lite.gl)", "loaded": False},
        ]
        state, status = route(views, "POST", "/renderer")(make_request({"mode": "OpenGL"}))
        assert status == HTTPStatus.ACCEPTED and state["accepted"] is True and host.reloads == 1
        assert (state["current"], state["renderer"], state["requested_renderer"], state["pending"]) == (
            "RealTimePathTracing",
            "full.rtx",
            "lite.gl",
            True,
        )
        assert renderer_phase(views, 0) == ("RealTimePathTracing", "full.rtx", "OpenGL", "loading", None)
        assert renderer_phase(views, 1) == ("RealTimePathTracing", "full.rtx", None, "idle", None)
        product = viewport_spec(0).product
        assert views.renderer_plan(True) == RendererPlan((TRACED, LIT), {product: LIT})
        assert views.renderer_plan(False) == RendererPlan((TRACED,))
        # The reopened world renders the pane with the requested renderer while its first frame is pending.
        host.world.product_renderers[product] = run_renderer(host, LIT)
        host.listeners[-1](host.world)
        assert renderer_phase(views, 0) == ("OpenGL", "lite.gl", "OpenGL", "loading", None)
        assert [entry["loaded"] for entry in views.renderer_state(0)["modes"]] == [True, True]
        host.reloading = False
        assert renderer_phase(views, 0) == ("OpenGL", "lite.gl", None, "idle", None)
        assert renderer_phase(views, 1) == ("RealTimePathTracing", "full.rtx", None, "idle", None)
        assert views.renderer_plan(False) == RendererPlan((TRACED, LIT), {product: LIT})
        # Switching the pane back moves it within this world rather than reloading.
        host.world.move_viewport = Mock(return_value=Future())
        state, status = route(views, "POST", "/renderer")(make_request({"mode": "RealTimePathTracing"}))
        assert status == HTTPStatus.ACCEPTED and host.reloads == 1
    finally:
        views.stop()


def test_a_failed_reload_reports_the_error_on_the_switching_viewport(viewports: tuple) -> None:
    """Keep the pane on its mode and report the reload's error there, and only there."""
    views, host, _, _ = viewports
    views = switchable(views, host, TRACED, LIT)
    try:
        route(views, "POST", "/renderer")(make_request({"mode": "OpenGL"}))
        # The world reopened with the fallback plan, so the pane still renders with its old mode.
        host.listeners[-1](host.world)
        host.reloading, host.renderer_error = False, "RuntimeError: no device"
        assert renderer_phase(views, 0) == ("RealTimePathTracing", "full.rtx", None, "idle", "RuntimeError: no device")
        assert renderer_phase(views, 1) == ("RealTimePathTracing", "full.rtx", None, "idle", None)
        # Without a reported reason, the pane still says which mode failed; the other pane keeps its own error.
        host.renderer_error = None
        route(views, "POST", "/renderer")(make_request({"mode": "OpenGL"}, view=1))
        assert renderer_phase(views, 0)[4] == "RuntimeError: no device"
        host.reloading = False
        assert renderer_phase(views, 1)[4] == "OpenGL (lite.gl) could not be loaded"
    finally:
        views.stop()


def test_a_switch_to_a_mode_the_world_runs_moves_the_viewport_without_a_reload(viewports: tuple) -> None:
    """Move the pane's product within the world, then refresh native presentation and redraw once it moved."""
    views, host, _, _ = viewports
    gpu = Mock()
    views = switchable(views, host, TRACED, LIT)
    views._gpu = gpu  # noqa: SLF001 - observe the presenter's demand invalidation
    try:
        run_renderer(host, LIT)
        moves = fake_moves(host)
        redraws = host.redraws
        state, status = route(views, "POST", "/renderer")(make_request({"mode": "OpenGL"}))
        assert status == HTTPStatus.ACCEPTED and host.reloads == 0
        host.world.move_viewport.assert_called_once_with(viewport_spec(0), LIT)
        assert renderer_phase(views, 0) == ("RealTimePathTracing", "full.rtx", "OpenGL", "preparing", None)
        assert views.renderer_plan(True).mode_of(viewport_spec(0).product) == LIT
        moves[-1].set_result(5)
        assert renderer_phase(views, 0) == ("OpenGL", "lite.gl", None, "idle", None)
        gpu.invalidate_demand.assert_called_with(0)
        assert host.redraws == redraws + 1
        # A move that fails leaves the pane on its mode and reports why.
        route(views, "POST", "/renderer")(make_request({"mode": "RealTimePathTracing"}))
        moves[-1].set_exception(RuntimeError("renderer closed"))
        assert renderer_phase(views, 0) == ("OpenGL", "lite.gl", None, "idle", "RuntimeError: renderer closed")
        # A move that applied before a later command in its frame failed reports where the product renders.
        route(views, "POST", "/renderer")(make_request({"mode": "RealTimePathTracing"}))
        host.world.product_renderers.pop(viewport_spec(0).product)
        moves[-1].set_exception(ReloadingError("Scene command failed; reset required"))
        assert renderer_phase(views, 0) == ("RealTimePathTracing", "full.rtx", None, "idle", None)
    finally:
        views.stop()


def test_a_move_cut_short_by_a_world_replacement_settles_with_the_new_world(viewports: tuple) -> None:
    """Wait for the replacement world, which places the product itself, instead of failing the switch."""
    views, host, _, _ = viewports
    views = switchable(views, host, TRACED, LIT)
    try:
        lit = run_renderer(host, LIT)
        moving: Future = Future()
        host.world.move_viewport = Mock(return_value=moving)
        route(views, "POST", "/renderer")(make_request({"mode": "OpenGL"}))
        # A reset closes the world: the generation advances and the queued move fails.
        host.progress = Progress(2, 1, 1, 1)
        moving.set_exception(ReloadingError("The simulation is not running"))
        assert renderer_phase(views, 0) == ("RealTimePathTracing", "full.rtx", "OpenGL", "preparing", None)
        # The reset planned the requested mode, so the new world renders the pane with it.
        host.world.product_renderers[viewport_spec(0).product] = lit
        host.listeners[-1](host.world)
        assert renderer_phase(views, 0) == ("OpenGL", "lite.gl", None, "idle", None)
    finally:
        views.stop()


def test_a_finished_reload_is_not_planned_again_without_a_poll(viewports: tuple) -> None:
    """Plan the next reset from the modes panes render with, even when no client read state after a failed reload."""
    views, host, _, _ = viewports
    views = switchable(views, host, TRACED, LIT)
    try:
        route(views, "POST", "/renderer")(make_request({"mode": "OpenGL"}))
        # The reload fell back: the world reopened without OpenGL, and nobody polls before the next reset.
        host.listeners[-1](host.world)
        host.reloading, host.renderer_error = False, "RuntimeError: no device"
        assert views.renderer_plan(True) == RendererPlan((TRACED,))
        assert renderer_phase(views, 0) == ("RealTimePathTracing", "full.rtx", None, "idle", "RuntimeError: no device")
    finally:
        views.stop()


def test_native_copies_are_enabled_on_the_renderer_a_viewport_moved_to(viewports: tuple) -> None:
    """Enable export on the new renderer after a move, even if demand was refreshed against the old one meanwhile."""
    views, host, _, _ = viewports
    product = views._slot(0).spec.product  # noqa: SLF001
    old = SimpleNamespace(set_product_gpu_presentation=Mock(), render_products=[product])
    set_default_renderer(host.world, participant=old)
    assert views.set_gpu_demand(0, True) is True
    new = SimpleNamespace(set_product_gpu_presentation=Mock(), render_products=[product])
    host.world.product_renderers[product] = AttachedRenderer(LIT_RTX, new, None)
    # No invalidation in between: the cached demand must not hide the renderer change.
    assert views.set_gpu_demand(0, True) is True
    new.set_product_gpu_presentation.assert_called_once_with(product, True)
    assert views.set_gpu_demand(0, True) is True
    assert new.set_product_gpu_presentation.call_count == 1 and old.set_product_gpu_presentation.call_count == 1


def test_native_copies_are_enabled_again_after_a_failed_move_or_a_round_trip(viewports: tuple) -> None:
    """Enable export again on the same renderer after a move re-registered the product there."""
    views, host, _, _ = viewports
    views = switchable(views, host, TRACED, LIT)
    try:
        product = views._slot(0).spec.product  # noqa: SLF001
        setter = Mock()
        set_default_renderer(
            host.world,
            participant=SimpleNamespace(
                supports_selection_outline=False, set_product_gpu_presentation=setter, render_products=[product]
            ),
        )
        run_renderer(host, LIT)
        moves = fake_moves(host)
        assert views.set_gpu_demand(0, True) is True and setter.call_count == 1
        # A failed move re-adds the product to the same renderer, which dropped its export.
        route(views, "POST", "/renderer")(make_request({"mode": "OpenGL"}))
        moves[-1].set_exception(RuntimeError("renderer closed"))
        assert views.set_gpu_demand(0, True) is True and setter.call_count == 2
        # So does a move away and back with no refresh in between.
        for mode in ("OpenGL", "RealTimePathTracing"):
            route(views, "POST", "/renderer")(make_request({"mode": mode}))
            moves[-1].set_result(0)
        assert views.set_gpu_demand(0, True) is True and setter.call_count == 3
    finally:
        views.stop()


def test_menus_keep_the_last_known_loaded_modes_while_a_world_reopens(viewports: tuple) -> None:
    """Keep marking only the modes the last world ran while the next one loads, rather than every mode."""
    views, host, _, _ = viewports
    views = switchable(views, host, TRACED, LIT)
    try:
        assert [entry["loaded"] for entry in views.renderer_state(1)["modes"]] == [True, False]

        @contextmanager
        def reloading(*, wait: bool = True) -> Iterator[FakeWorld]:
            raise ReloadingError("the world is loading")
            yield host.world

        host.reading = reloading
        assert [entry["loaded"] for entry in views.renderer_state(1)["modes"]] == [True, False]
    finally:
        views.stop()


def test_a_failed_reload_keeps_another_viewports_move_and_reports_only_on_its_own_viewport(viewports: tuple) -> None:
    """Keep a move in progress through another pane's failed reload, and report that reload only on its own pane."""
    views, host, _, _ = viewports
    views = switchable(views, host, TRACED, LIT, LIT_RTX)
    try:
        lit = run_renderer(host, LIT)
        moves = fake_moves(host)
        route(views, "POST", "/renderer")(make_request({"mode": "OpenGL", "renderer": "lite.gl"}, view=1))
        route(views, "POST", "/renderer")(make_request({"mode": "OpenGL", "renderer": "full.rtx"}))
        assert host.reloads == 1 and not moves[0].done()
        # The fallback plan keeps pane 1's move, whose renderer the world already runs.
        fallback = views.renderer_plan(False)
        assert fallback == RendererPlan((TRACED, LIT), {viewport_spec(1).product: LIT})
        # The reload fails; the world reopens with the fallback plan, closing the queued move.
        host.progress = Progress(2, 1, 1, 1)
        moves[0].set_exception(ReloadingError("The simulation is not running"))
        host.world.product_renderers[viewport_spec(1).product] = lit
        host.listeners[-1](host.world)
        host.reloading, host.renderer_error = False, "RuntimeError: no device"
        assert renderer_phase(views, 0) == ("RealTimePathTracing", "full.rtx", None, "idle", "RuntimeError: no device")
        assert renderer_phase(views, 1) == ("OpenGL", "lite.gl", None, "idle", None)
        # A move the replacement dropped reports that, not the other pane's error.
        route(views, "POST", "/renderer")(make_request({"mode": "RealTimePathTracing"}, view=1))
        route(views, "POST", "/renderer")(make_request({"mode": "OpenGL", "renderer": "full.rtx"}))
        host.progress = Progress(3, 1, 1, 1)
        moves[-1].set_exception(ReloadingError("The simulation is not running"))
        host.listeners[-1](host.world)
        host.reloading = False
        assert renderer_phase(views, 1)[4] == "the world was replaced before the switch finished"
    finally:
        views.stop()


def test_a_renderer_attached_with_a_mode_the_host_does_not_offer_is_reported_not_adopted(
    viewports: tuple, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Adopt offered modes, keep viewports on an unoffered one at their mode, and warn once per viewport and mode."""
    views, host, _, _ = viewports
    views = switchable(views, host, TRACED, LIT)
    logger = Mock()
    monkeypatch.setattr(viewports_module, "_LOGGER", logger)
    try:
        lit = run_renderer(host, LIT)
        host.world.product_renderers[viewport_spec(1).product] = lit
        set_default_renderer(host.world, mode=RendererMode("full.rtx", "Lit"))
        for _ in range(2):  # A reset reopens the same world.
            views._restore(host.world)  # noqa: SLF001
        assert (views.renderer_state(0)["current"], views.renderer_state(1)["current"]) == (
            "RealTimePathTracing",
            "OpenGL",
        )
        assert logger.warning.call_count == 1
        assert (
            "Viewport 0 renders with Lit (full.rtx), which the host does not offer" in logger.warning.call_args.args[0]
        )
        # Each viewport is warned about its own unoffered mode.
        unoffered = AttachedRenderer(RendererMode("lite.gl", "Lit"), lit.participant, lit.picker)
        host.world.product_renderers[viewport_spec(1).product] = unoffered
        views._restore(host.world)  # noqa: SLF001
        assert (
            logger.warning.call_count == 2
            and "Viewport 1 renders with Lit (lite.gl)" in logger.warning.call_args.args[0]
        )
        host.world.product_renderers[viewport_spec(1).product] = lit
        # A move that settles on such a renderer does not adopt its mode either.
        moves = fake_moves(host)
        route(views, "POST", "/renderer")(make_request({"mode": "OpenGL"}))
        moves[-1].set_exception(RuntimeError("renderer closed"))
        assert views.renderer_state(0)["current"] == "RealTimePathTracing"
        assert views.renderer_plan(False).mode_of(viewport_spec(0).product) == TRACED
    finally:
        views.stop()


def test_renderer_route_names_the_renderer_when_two_offer_a_mode(viewports: tuple) -> None:
    """Require ``renderer`` for a mode name two renderers share, and use it to choose between them."""
    views, host, _, _ = viewports
    views = switchable(views, host, TRACED, LIT, LIT_RTX)
    handler = route(views, "POST", "/renderer")
    try:
        with pytest.raises(ServiceError) as ambiguous:
            handler(make_request({"mode": "OpenGL"}))
        assert (ambiguous.value.status, ambiguous.value.code) == (HTTPStatus.BAD_REQUEST, "ambiguous_renderer_mode")
        with pytest.raises(ServiceError) as unknown:
            handler(make_request({"mode": "RealTimePathTracing", "renderer": "lite.gl"}))
        assert (unknown.value.status, unknown.value.code) == (HTTPStatus.BAD_REQUEST, "bad_renderer_mode")
        assert "by 'lite.gl'" in unknown.value.message
        state, status = handler(make_request({"mode": "RealTimePathTracing", "renderer": "full.rtx"}))
        assert status == HTTPStatus.OK and state["reason"] == "already-current"
        state, status = handler(make_request({"mode": "OpenGL", "renderer": "full.rtx"}))
        assert status == HTTPStatus.ACCEPTED and host.reloads == 1
        assert views.renderer_plan(True).mode_of(viewport_spec(0).product) == LIT_RTX
    finally:
        views.stop()


def test_renderer_route_refuses_a_switch_it_cannot_start(viewports: tuple) -> None:
    """Answer 409 for a refused reload, a pane already switching or showing an authored output, or a loading world."""
    views, host, _, _ = viewports
    views = switchable(views, host, TRACED, LIT)
    handler = route(views, "POST", "/renderer")

    def refused(body: dict, view: int = 0) -> str:
        with pytest.raises(ServiceError) as error:
            handler(make_request(body, view=view))
        assert (error.value.status, error.value.code) == (HTTPStatus.CONFLICT, "renderer_switch_refused")
        return error.value.message

    try:
        host.reload_result = {"accepted": False, "reason": "the world is being replaced"}
        assert refused({"mode": "OpenGL"}) == "the world is being replaced"
        # The refused pane is not left switching, so it plans its current mode.
        assert renderer_phase(views, 0)[2:4] == (None, "idle")
        assert views.renderer_plan(True) == RendererPlan((TRACED,))
        host.reload_result = {"accepted": True}
        handler(make_request({"mode": "OpenGL"}))
        assert refused({"mode": "RealTimePathTracing"}) == "this viewport is already switching renderers"
        views._slot(1).output = {"result_id": "authored"}  # noqa: SLF001 - pane 1 shows a scene camera's output
        assert refused({"mode": "OpenGL"}, view=1) == "an authored camera output renders with the default renderer"
        assert views.renderer_state(1)["current"] == "RealTimePathTracing"
        with pytest.raises(NoSuchViewError):
            handler(make_request({"mode": "OpenGL"}, view=7))
        assert host.reloads == 2
    finally:
        views.stop()


def test_a_switch_without_an_open_world_retries_through_a_reload(viewports: tuple) -> None:
    """Reload rather than refuse when no world is open, so a switch can recover after every plan failed to open."""
    views, host, _, _ = viewports
    views = switchable(views, host, TRACED, LIT)

    @contextmanager
    def closed(*, wait: bool = True) -> Iterator[FakeWorld]:
        raise ReloadingError("the world is loading")
        yield host.world

    try:
        host.reading = closed
        # The host refuses while a replacement is still running, and the pane is not left switching.
        host.reload_result = {"accepted": False, "reason": "the world is being replaced"}
        with pytest.raises(ServiceError, match="the world is being replaced"):
            route(views, "POST", "/renderer")(make_request({"mode": "OpenGL"}))
        assert host.reloads == 1
        assert renderer_phase(views, 0)[2:4] == (None, "idle")
        # Once the failed replacement finished, the host admits the reload with the requested plan.
        host.reload_result = {"accepted": True}
        assert route(views, "POST", "/renderer")(make_request({"mode": "OpenGL"}))[1] == HTTPStatus.ACCEPTED
        assert host.reloads == 2
        assert views.renderer_plan(True) == RendererPlan((TRACED, LIT), {viewport_spec(0).product: LIT})
        # Nothing renders the mode a pane last showed, so choosing it reloads rather than answering already-current.
        assert route(views, "POST", "/renderer")(make_request({"mode": "RealTimePathTracing"}, view=1))[1] == (
            HTTPStatus.ACCEPTED
        )
        assert host.reloads == 3
        # That retry fails as well; the pane reports the failure although its mode did not change.
        host.reloading, host.renderer_error = False, "RuntimeError: cannot create ovrtx"
        assert renderer_phase(views, 1) == (
            "RealTimePathTracing",
            "full.rtx",
            None,
            "idle",
            "RuntimeError: cannot create ovrtx",
        )
    finally:
        views.stop()


def test_renderer_route_rejects_a_switch_on_a_host_that_cannot_reload(viewports: tuple) -> None:
    """Report a configuration where the viewports offer modes but the host cannot reload renderers as a bad request."""
    views, host, _, _ = viewports
    views = switchable(views, host, TRACED, LIT)
    host.reload_renderers = Mock(side_effect=ValueError("this host has no renderer planner"))
    try:
        with pytest.raises(ServiceError) as error:
            route(views, "POST", "/renderer")(make_request({"mode": "OpenGL"}))
        assert (error.value.status, error.value.code) == (HTTPStatus.BAD_REQUEST, "bad_renderer_mode")
        assert renderer_phase(views, 0)[2] is None
    finally:
        views.stop()


def fake_settings_moves(host: FakeHost) -> list[Future]:
    """Make the fake world switch a shared participant's settings like the real one before it moves a product.

    Args:
        host: Host whose world moves viewports.

    Returns:
        The futures of the moves requested so far; complete them to publish the moves.
    """
    futures: list[Future] = []

    def move(spec: ViewportSpec, mode: RendererMode) -> Future:
        future: Future = Future()

        def publish(done: Future) -> None:
            if done.exception() is not None:
                return
            world = host.world
            source = next(a for a in world.renderers if a.mode == mode or a.mode.shares_participant(mode))
            target = AttachedRenderer(mode, source.participant, source.picker)
            world.renderers = tuple(target if a is source else a for a in world.renderers)
            for product, attached in tuple(world.product_renderers.items()):
                if attached is source:
                    world.product_renderers[product] = target
            if target is world.renderers[0]:
                world.product_renderers.pop(spec.product, None)
            else:
                world.product_renderers[spec.product] = target

        future.add_done_callback(publish)
        futures.append(future)
        return future

    host.world.move_viewport = Mock(side_effect=move)
    return futures


def test_a_switch_to_a_mode_that_shares_a_running_participant_switches_its_viewports_without_a_reload(
    viewports: tuple,
) -> None:
    """Move a pane onto a sibling mode in place, relabel the panes its participant renders, and plan it from then on."""
    views, host, _, _ = viewports
    views = switchable(views, host, TRACED, LITE_LIT, LITE_DIFFUSE, preload=(LITE_LIT,))
    try:
        lite = run_renderer(host, LITE_LIT)
        host.world.product_renderers[viewport_spec(1).product] = lite
        host.listeners[-1](host.world)
        assert renderer_phase(views, 1) == ("Lit", "lite.vk", None, "idle", None)
        # A sibling of a running participant switches without reopening the world.
        assert [entry["loaded"] for entry in views.renderer_state(0)["modes"]] == [True, True, True]
        moves = fake_settings_moves(host)
        state, status = route(views, "POST", "/renderer")(make_request({"mode": "Diffuse"}))
        assert status == HTTPStatus.ACCEPTED and host.reloads == 0
        host.world.move_viewport.assert_called_once_with(viewport_spec(0), LITE_DIFFUSE)
        assert renderer_phase(views, 0) == ("RealTimePathTracing", "full.rtx", "Diffuse", "preparing", None)
        moves[-1].set_result(5)
        assert renderer_phase(views, 0) == ("Diffuse", "lite.vk", None, "idle", None)
        # The other pane rendered by that participant switched with it.
        assert renderer_phase(views, 1) == ("Diffuse", "lite.vk", None, "idle", None)
        # The next world opens the participant with the settings panes render with, not the preloaded ones.
        products = {viewport_spec(0).product: LITE_DIFFUSE, viewport_spec(1).product: LITE_DIFFUSE}
        assert views.renderer_plan(False) == RendererPlan((TRACED, LITE_DIFFUSE), products)
        # A pane switching back requests the other settings for every pane on the participant.
        route(views, "POST", "/renderer")(make_request({"mode": "Lit"}, view=1))
        assert views.renderer_plan(True) == RendererPlan((TRACED, LITE_LIT), dict.fromkeys(products, LITE_LIT))
        moves[-1].set_exception(RuntimeError("settings rejected"))
        assert renderer_phase(views, 1) == ("Diffuse", "lite.vk", None, "idle", "RuntimeError: settings rejected")
        assert renderer_phase(views, 0) == ("Diffuse", "lite.vk", None, "idle", None)
    finally:
        views.stop()


def test_settings_that_applied_before_a_failed_move_relabel_every_viewport_of_the_participant(
    viewports: tuple,
) -> None:
    """Report the settings a shared participant runs on every pane it renders, even when the move then failed."""
    views, host, _, _ = viewports
    views = switchable(views, host, TRACED, LITE_LIT, LITE_DIFFUSE, preload=(LITE_LIT,))
    try:
        host.world.product_renderers[viewport_spec(1).product] = run_renderer(host, LITE_LIT)
        host.listeners[-1](host.world)
        moves = fake_settings_moves(host)
        route(views, "POST", "/renderer")(make_request({"mode": "Diffuse"}))
        # The world applied the settings, then failed to move pane 0's product onto the participant.
        world = host.world
        lite = next(attached for attached in world.renderers if attached.mode == LITE_LIT)
        switched = AttachedRenderer(LITE_DIFFUSE, lite.participant, lite.picker)
        world.renderers = tuple(switched if attached is lite else attached for attached in world.renderers)
        world.product_renderers[viewport_spec(1).product] = switched
        moves[-1].set_exception(RuntimeError("renderer closed"))
        assert renderer_phase(views, 0) == (
            "RealTimePathTracing",
            "full.rtx",
            None,
            "idle",
            "RuntimeError: renderer closed",
        )
        assert renderer_phase(views, 1) == ("Diffuse", "lite.vk", None, "idle", None)
    finally:
        views.stop()


def test_panes_switching_to_different_settings_of_one_participant_settle_on_the_settings_applied_last(
    viewports: tuple,
) -> None:
    """Settle two concurrent switches between modes of one participant on the settings the world applied last."""
    views, host, _, _ = viewports
    views = switchable(views, host, LITE_LIT, LITE_DIFFUSE, LITE_UNLIT)
    try:
        moves = fake_settings_moves(host)
        route(views, "POST", "/renderer")(make_request({"mode": "Diffuse"}))
        route(views, "POST", "/renderer")(make_request({"mode": "Unlit"}, view=1))
        # The capture participant applies the moves in order: each switch succeeds, and the second one's settings win.
        moves[0].set_result(5)
        assert renderer_phase(views, 0) == ("Diffuse", "lite.vk", None, "idle", None)
        # A pane with its own switch in progress keeps its label until that switch settles.
        assert renderer_phase(views, 1) == ("Lit", "lite.vk", "Unlit", "preparing", None)
        moves[1].set_result(6)
        assert renderer_phase(views, 1) == ("Unlit", "lite.vk", None, "idle", None)
        assert renderer_phase(views, 0) == ("Unlit", "lite.vk", None, "idle", None)
        assert views.renderer_plan(False) == RendererPlan((LITE_UNLIT,))
    finally:
        views.stop()


def test_a_pane_showing_an_authored_output_follows_the_settings_of_its_products_participant(
    viewports: tuple,
) -> None:
    """Relabel a pane that shows an authored output when its own product's participant switches settings."""
    views, host, _, _ = viewports
    views = switchable(views, host, LITE_LIT, LITE_DIFFUSE, TRACED)
    try:
        # Pane 0 shows an authored camera output; the default participant still renders its own product.
        views._slots[0].output = {"resolution": (64, 48), "result_id": "authored"}
        moves = fake_settings_moves(host)
        route(views, "POST", "/renderer")(make_request({"mode": "Diffuse"}, view=1))
        moves[-1].set_result(5)
        assert views._slots[0].renderer_mode == LITE_DIFFUSE
        # A later world keeps the settings every viewport renders with, not the ones pane 0 started with.
        assert views.renderer_plan(False).modes[0] == LITE_DIFFUSE
        views._slots[0].output = None
        assert renderer_phase(views, 0)[0] == "Diffuse"
    finally:
        views.stop()


def test_a_plan_built_while_sibling_switches_are_pending_keeps_the_settings_requested_last(viewports: tuple) -> None:
    """Plan the settings of the last requested switch, which the world applies last, not those of the first pane."""
    views, host, _, _ = viewports
    views = switchable(views, host, LITE_LIT, LITE_DIFFUSE, LITE_UNLIT)
    try:
        fake_settings_moves(host)
        # Pane 0 asks first, so pane 1's settings are the ones the world ends up with.
        route(views, "POST", "/renderer")(make_request({"mode": "Diffuse"}))
        route(views, "POST", "/renderer")(make_request({"mode": "Unlit"}, view=1))
        assert views.renderer_plan(True) == RendererPlan((LITE_UNLIT,))
    finally:
        views.stop()


def test_a_default_mode_with_settings_plans_the_settings_its_viewports_render_with(viewports: tuple) -> None:
    """Plan the default participant with the sibling a pane switched it to, and report that for authored outputs."""
    views, host, _, _ = viewports
    views = switchable(views, host, LITE_LIT, LITE_DIFFUSE, TRACED)
    try:
        assert views.renderer_plan(False) == RendererPlan((LITE_LIT,))
        moves = fake_settings_moves(host)
        route(views, "POST", "/renderer")(make_request({"mode": "Diffuse"}))
        moves[-1].set_result(5)
        assert renderer_phase(views, 0) == ("Diffuse", "lite.vk", None, "idle", None)
        assert renderer_phase(views, 1) == ("Diffuse", "lite.vk", None, "idle", None)
        assert views.renderer_plan(False) == RendererPlan((LITE_DIFFUSE,))
        # A world that cannot move panes reloads, planning the requested settings for every pane on the participant.
        host.world.move_viewport = None
        route(views, "POST", "/renderer")(make_request({"mode": "Lit"}, view=1))
        assert host.reloads == 1
        assert views.renderer_plan(True) == RendererPlan((LITE_LIT,))
        assert views.renderer_plan(False) == RendererPlan((LITE_DIFFUSE,))
    finally:
        views.stop()


def test_the_renderer_plan_opens_used_and_preloaded_modes_in_offered_order(viewports: tuple) -> None:
    """Open the default mode first, then preloaded and used modes in offered order, assigning only moved panes."""
    views, host, _, _ = viewports
    views = switchable(views, host, LIT, LIT_RTX, TRACED, preload=(TRACED,))
    try:
        assert views.renderer_plan(True) == RendererPlan((LIT, TRACED))
        views._slot(1).renderer_mode = LIT_RTX  # noqa: SLF001 - pane 1 renders with another renderer
        plan = views.renderer_plan(False)
        assert plan == RendererPlan((LIT, LIT_RTX, TRACED), {viewport_spec(1).product: LIT_RTX})
        assert plan.mode_of(viewport_spec(0).product) == LIT
    finally:
        views.stop()


def test_picking_and_outlines_follow_each_viewports_renderer(viewports: tuple) -> None:
    """Pick with, and report the outline support of, the renderer of each pane's product; outline in every renderer."""
    views, host, _, _ = viewports
    views = switchable(views, host, TRACED, LIT)
    try:
        default_picker = SimpleNamespace(capabilities={"point": True, "region": True}, pick=Mock())
        set_default_renderer(host.world, picker=default_picker)
        set_default_renderer(
            host.world, participant=SimpleNamespace(supports_selection_outline=True, set_selection_outline=Mock())
        )
        lit = run_renderer(host, LIT)
        host.world.product_renderers[viewport_spec(1).product] = lit
        views.set_demand(0, "a", True)
        views.set_demand(1, "b", True)
        assert views.renderer_state(0)["pick_capabilities"]["region"] is True
        assert views.renderer_state(1)["pick_capabilities"]["region"] is False
        assert (views.renderer_state(0)["selection_outline"], views.renderer_state(1)["selection_outline"]) == (
            True,
            False,
        )
        views.pick(1, {"x": 0.5, "y": 0.5})
        lit.picker.pick.assert_called_once()
        default_picker.pick.assert_not_called()
        assert lit.picker.pick.call_args.args[1] == viewport_spec(1).product
        response = route(views, "POST", "/selection")(make_request({"paths": ["/World/Cube"]}))
        assert response["supported"] is True
        host.world.renderers[0].participant.set_selection_outline.assert_called_with(["/World/Cube"])
        # A renderer without outlines is left alone.
        lit.participant.set_selection_outline.assert_not_called()
    finally:
        views.stop()


def test_native_copy_demand_redraws_once_and_is_restored_after_reset(viewports: tuple) -> None:
    """Export only requested products, without continuously redrawing a paused native pane.

    Args:
        viewports: Allocated viewport fixture.
    """
    views, host, _, _ = viewports
    setter = Mock()
    set_default_renderer(host.world, participant=SimpleNamespace())
    assert views.set_gpu_demand(0, True) is False
    set_default_renderer(
        host.world,
        participant=SimpleNamespace(set_product_gpu_presentation=setter, render_products=[views._slot(0).spec.product]),
    )
    before = host.redraws
    assert views.set_gpu_demand(0, True) is True
    product = views._slot(0).spec.product
    setter.assert_called_once_with(product, True)
    assert views.set_gpu_demand(0, True) is True
    assert setter.call_count == 1 and host.redraws == before + 1
    host.progress = replace(host.progress, generation=host.progress.generation + 1)
    views.set_gpu_demand(0, True)
    assert setter.call_count == 2 and host.redraws == before + 2
    views.set_gpu_demand(0, False)
    setter.assert_called_with(product, False)
    assert host.redraws == before + 2


@pytest.mark.parametrize("message", ["CUDA storage is required", "Unknown render product: renamed renderer failure"])
def test_native_copy_demand_distinguishes_registration_and_permanent_errors(viewports: tuple, message: str) -> None:
    """Registration state controls retries independently of the setter's error wording."""
    views, host, _, _ = viewports
    setter = Mock(side_effect=ValueError(message))
    renderer = SimpleNamespace(set_product_gpu_presentation=setter, render_products=[])
    set_default_renderer(host.world, participant=renderer)
    before = host.redraws
    assert views.set_gpu_demand(0, True) is None
    setter.assert_not_called()
    renderer.render_products.append(views._slot(0).spec.product)
    with pytest.raises(ValueError) as failure:
        views.set_gpu_demand(0, True)
    assert str(failure.value) == message
    assert host.redraws == before
    setter.side_effect = None
    assert views.set_gpu_demand(0, True) is True
    assert host.redraws == before + 1


@pytest.mark.parametrize("registered", [False, True])
def test_native_copy_demand_rejects_authored_output_and_retires_previous_demand(
    viewports: tuple, registered: bool
) -> None:
    """Selecting an authored output disables the preview's copies and fails native probing immediately."""
    views, host, _, _ = viewports
    setter = Mock()
    set_default_renderer(
        host.world,
        participant=SimpleNamespace(set_product_gpu_presentation=setter, render_products=[views._slot(0).spec.product]),
    )
    assert views.set_gpu_demand(0, True) is True
    slot = views._slot(0)
    views._replace_output(slot, "/Render/Authored", "LdrColor", None)
    if not registered:
        host.world.renderers[0].participant.render_products.clear()
    with pytest.raises(ValueError, match="Authored camera outputs"):
        views.set_gpu_demand(0, True)
    if registered:
        setter.assert_called_with(slot.spec.product, False)
    else:
        setter.assert_called_once_with(slot.spec.product, True)


@pytest.mark.parametrize("name", ["Depth", "Albedo"])
@pytest.mark.parametrize("registered", [False, True])
def test_native_copy_demand_rejects_non_rgba8_preview_output(viewports: tuple, name: str, registered: bool) -> None:
    """Switching to a depth or floating-point preview disables native copies and falls back immediately."""
    views, host, _, _ = viewports
    slot = views._slot(0)
    setter = Mock()
    set_default_renderer(
        host.world,
        participant=SimpleNamespace(set_product_gpu_presentation=setter, render_products=[slot.spec.product]),
    )
    assert views.set_gpu_demand(0, True) is True
    views._replace_output(slot, slot.spec.product, name, None)
    if not registered:
        host.world.renderers[0].participant.render_products.clear()
    with pytest.raises(ValueError, match="requires RGBA8 color output"):
        views.set_gpu_demand(0, True)
    if registered:
        setter.assert_called_with(slot.spec.product, False)
    else:
        setter.assert_called_once_with(slot.spec.product, True)


def test_native_copy_demand_accepts_rgba8_output_alias(viewports: tuple) -> None:
    """An explicitly byte-sized color output can use native presentation without a special variable name."""
    views, host, stage, _ = viewports
    slot = views._slot(0)
    setter = Mock()
    set_default_renderer(
        host.world,
        participant=SimpleNamespace(set_product_gpu_presentation=setter, render_products=[slot.spec.product]),
    )
    stage.values[(f"{slot.spec.product}/Albedo", "dataType")] = "uchar4"
    views._replace_output(slot, slot.spec.product, "Albedo", None)
    assert views.set_gpu_demand(0, True) is True
    setter.assert_called_once_with(slot.spec.product, True)


def test_native_demand_cache_is_invalidated_by_output_changes_and_world_restore(viewports: tuple) -> None:
    """Existing GPU sessions reapply demand after either renderer replacement or source selection."""
    from isaacsim.application.host.impl.gpu_presentation import GpuPresenter

    views, host, _, _ = viewports
    setter = Mock()
    set_default_renderer(
        host.world,
        participant=SimpleNamespace(
            set_product_gpu_presentation=setter,
            render_products=[views._slot(0).spec.product],
            supports_selection_outline=False,
        ),
    )
    presenter = GpuPresenter(views)
    views._gpu = presenter
    try:
        presenter._sessions["viewer"] = ("client", 0, 0)
        presenter._frames["viewer"] = {}
        assert presenter._refresh_demand(0) is True
        presenter._read({"id": "viewer"})
        assert setter.call_count == 1
        host.progress = replace(host.progress, generation=host.progress.generation + 1)
        views._restore(host.world)
        presenter._read({"id": "viewer"})
        assert setter.call_count == 2
        slot = views._slot(0)
        views._replace_output(slot, "/Render/Authored", "LdrColor", None)
        with pytest.raises(ValueError, match="Authored camera outputs"):
            presenter._read({"id": "viewer"})
        setter.assert_called_with(slot.spec.product, False)
    finally:
        presenter.stop()
        views._gpu = None


@pytest.mark.parametrize(
    "failure",
    [
        ReloadingError("reloading"),
        StatusError("gone", StatusCode.NOT_FOUND),
        KeyError("x"),
    ],
)
def test_native_frame_read_is_empty_while_the_world_cannot_serve_it(viewports: tuple, failure: Exception) -> None:
    """A world that is rebuilding or lacks the output yields no frame instead of an error."""
    views, host, _, _ = viewports

    def broken(path: str, product: str) -> None:
        raise failure

    host.world.renderer_output = broken
    assert views.read_frame(0) is None


def test_native_demand_for_a_closed_pane_is_not_applied(
    viewports: tuple,
) -> None:
    """Demand for a slot that no longer exists reports that no hook is available."""
    views, _, _, _ = viewports
    assert views.set_gpu_demand(99, True) is False


def test_native_demand_is_deferred_while_the_world_reloads(
    viewports: tuple,
) -> None:
    """Report pending (None) rather than failing when the world is rebuilding."""
    views, host, _, _ = viewports

    def reloading(*, wait: bool = True) -> Any:
        raise ReloadingError("rebuilding")

    host.reading = reloading
    assert views.set_gpu_demand(0, True) is None


def test_video_reader_waits_for_each_step_and_converts_to_display_rgba(
    viewports: tuple,
) -> None:
    """Each video session owns a cursor and receives frames converted to 8-bit RGBA on the CPU."""
    views, host, _, _ = viewports
    waits: list[tuple[int, float]] = []
    host.wait_for_progress = lambda steps, timeout_s: waits.append((steps, timeout_s)) or host.progress
    host.world.renderer_output = lambda path, product: RendererOutput(
        lambda: ViewportFrame(np.full((2, 2, 4), 0.5, np.float32), 4)
    )
    read = views._video_reader(0)  # noqa: SLF001
    frame = read()
    host.progress = Progress(1, 6, 1, 1)
    read()
    assert waits == [(-1, 0.25), (1, 0.25)]
    assert frame.memory == "cpu" and frame.pixels.dtype == np.uint8 and frame.pixels.shape == (2, 2, 4)
    assert frame.source == str(STREAM)


def test_video_read_is_empty_without_a_frame(viewports: tuple) -> None:
    """No renderer frame means no video frame."""
    views, _, _, _ = viewports
    assert views._read_video_frame(0) is None  # noqa: SLF001


def test_video_read_passes_device_rgba8_frames_through(
    viewports: tuple,
) -> None:
    """Device-resident RGBA8 frames reach the video encoder without a CPU copy."""
    views, _, _, _ = viewports
    pixels = SimpleNamespace(dtype=np.uint8, shape=(2, 2, 4))
    device_frame = ViewportFrame(pixels, 1, memory="cuda")
    views.read_frame = lambda view: device_frame
    assert views._read_video_frame(0) is device_frame  # noqa: SLF001


def test_viewport_state_remains_available_during_world_loading(viewports: tuple) -> None:
    """Return state without waiting on a scene rebuild, then rediscover the renderer's capability.

    Args:
        viewports: Allocated viewport fixture.
    """
    views, fake_host, _, _ = viewports
    host = SimulationHost(Mock(), "scene.usda")
    views._host = host  # noqa: SLF001 - exercise real world-read synchronization without starting a renderer

    set_default_renderer(fake_host.world, participant=SimpleNamespace(supports_selection_outline=True))
    host._world = fake_host.world  # noqa: SLF001
    assert all(state["renderer"]["selection_outline"] for state in views.states())

    with ThreadPoolExecutor(max_workers=1) as requests:
        with host._gate.write():  # noqa: SLF001 - hold the same gate as a slow scene load
            states = requests.submit(views.states).result(timeout=2)
            assert len(states) == 2
            assert all(not state["renderer"]["selection_outline"] for state in states)
    assert all(state["renderer"]["selection_outline"] for state in views.states())

    # No world exists yet during initial startup or after a failed load.
    host._world = None  # noqa: SLF001
    assert all(not state["renderer"]["selection_outline"] for state in views.states())


@pytest.mark.parametrize("operation", ["pick", "render_vars", "select_render_var", "selection"])
def test_viewport_requests_do_not_wait_for_loading(viewports: tuple, operation: str) -> None:
    """World-dependent requests fail promptly instead of holding HTTP threads during loading.

    Args:
        viewports: Viewport set and its fake world.
        operation: Request to make while the world gate is held.
    """
    views, fake_host, _, _ = viewports
    host = SimulationHost(Mock(), "scene.usda")
    host._world = fake_host.world  # noqa: SLF001
    views._host = host  # noqa: SLF001
    requests_by_name = {
        "pick": lambda: views.pick(0, {"x": 0.5, "y": 0.5}),
        "render_vars": lambda: views.render_vars(0),
        "select_render_var": lambda: views.select_render_var(0, None),
        "selection": lambda: views._selection_route(SimpleNamespace(json=lambda: {"paths": []})),  # noqa: SLF001
    }
    with ThreadPoolExecutor(max_workers=1) as requests:
        with host._gate.write():  # noqa: SLF001
            with pytest.raises(ReloadingError):
                requests.submit(requests_by_name[operation]).result(timeout=2)


def test_demand_during_loading_is_restored(viewports: tuple) -> None:
    """Restore subscription visibility after loading without changing product resolution.

    Args:
        viewports: Viewport set and its fake world.
    """
    views, fake_host, _, _ = viewports
    host = SimulationHost(Mock(), "scene.usda")
    views._host = host  # noqa: SLF001
    host._world = fake_host.world  # noqa: SLF001
    with ThreadPoolExecutor(max_workers=1) as requests:
        with host._gate.write():  # noqa: SLF001
            requests.submit(views.set_demand, 0, "pane", (True, 1920, 1080)).result(timeout=2)
    fake_host.world.commands.submit = Mock()
    views._restore(fake_host.world)  # noqa: SLF001
    writes = fake_host.world.commands.submit.call_args_list
    assert all(call.args[1] != "resolution" for call in writes)
    assert views.viewport_state(0)["width"] == 1280
    fake_host.world.set_render_product_enabled.assert_any_call(viewport_spec(0).product, True)


def test_demand_for_a_loading_world_activates_the_pane_without_restoring_it(
    viewports: tuple,
) -> None:
    """Activating a pane while the world reloads is not an error; the restore after the reload finishes it."""
    views, host, _, streams = viewports

    def reloading(*, wait: bool = True) -> Any:
        raise ReloadingError("rebuilding")

    host.reading = reloading
    views.set_demand(1, "pane", True)
    assert views._slot(1).active  # noqa: SLF001
    assert str(StreamId(viewport_spec(1).product, "LdrColor")) in [str(stream) for stream in streams.streams()]


def test_selection_restores_after_reset_and_clears_for_another_scene(viewports: tuple) -> None:
    """A replacement renderer gets the saved selection only when reopening the same scene.

    Args:
        viewports: Allocated viewport fixture.
    """
    views, host, _, _ = viewports
    views._restore(host.world)  # noqa: SLF001
    views.selection.replace(["/World/Cube"])
    replacement = FakeWorld(host.world.scene)
    set_default_renderer(
        replacement, participant=SimpleNamespace(supports_selection_outline=True, set_selection_outline=Mock())
    )
    views._restore(replacement)  # noqa: SLF001
    replacement.renderers[0].participant.set_selection_outline.assert_called_once_with(["/World/Cube"])
    replacement.scene = "another.usda"
    views._restore(replacement)  # noqa: SLF001
    replacement.renderers[0].participant.set_selection_outline.assert_called_with([])
    assert views.selection.paths == []


def test_only_visible_allocated_panes_publish_streams(viewports: tuple) -> None:
    """Allocation alone does not activate a pane; only visible demand publishes frames.

    Args:
        viewports: Application-owned viewport outputs.
    """
    views, _, _, streams = viewports
    assert views.allocated_count == 2 and views.active_views() == (0,) and views.encodings == ("png",)
    assert views.view_streams() == ({"index": 0, "stream": "/Render/Viewport_0:LdrColor"},)
    assert stream_names(streams) == ["/Render/Viewport_0:LdrColor"]
    states = views.states()
    assert [state["phase"] for state in states] == ["active", "inactive"]
    assert states[0]["cameras"]["free"] == "/ViewerCameras/Camera_0"


def test_independent_demand_do_not_release_each_other(viewports: tuple) -> None:
    """Verify independent demand do not release each other.

    Args:
        viewports: Application-owned viewport outputs.
    """
    views, _, _, streams = viewports
    views.set_demand(0, "managed", True)
    views.set_demand(0, "pane", None)
    assert views.active_views() == (0,)
    assert views.viewport_state(0)["width"] == 1280
    views.set_demand(0, "pane", True)
    views.set_demand(0, "managed", None)
    assert views.active_views() == (0,)
    assert views.viewport_state(0)["width"] == 1280
    views.set_demand(0, "pane", None)
    assert views.active_views() == () and stream_names(streams) == []


def test_hidden_managed_consumers_preserve_other_demand(viewports: tuple) -> None:
    """Verify hidden managed consumers preserve other demand.

    Args:
        viewports: Application-owned viewport outputs.
    """
    views, _, _, _ = viewports
    views.set_demand(1, "a", True)
    views.set_demand(1, "b", True)
    assert views.active_views() == (0, 1)
    views.set_demand(1, "a", False)
    assert views.active_views() == (0, 1)
    views.set_demand(1, "b", None)
    assert views.active_views() == (0,)


def test_activation_registers_streams_and_renders_at_full_size(viewports: tuple) -> None:
    """Verify activation registers streams and renders at full size.

    Args:
        viewports: Application-owned viewport outputs.
    """
    views, host, _, streams = viewports
    views.set_demand(1, "pane", True)
    assert "/Render/Viewport_1:LdrColor" in stream_names(streams)
    assert all(attribute != "resolution" for _, attribute, _ in host.world.commands.writes)
    views.set_demand(1, "pane", None)
    assert "/Render/Viewport_1:LdrColor" not in stream_names(streams)
    host.world.set_render_product_enabled.assert_called_with(viewport_spec(1).product, False)
    assert views.allocated_count == 2  # Hiding preserves the pane and its camera.
    assert all(attribute != "resolution" for _, attribute, _ in host.world.commands.writes)


def test_unknown_and_hidden_viewports(viewports: tuple) -> None:
    """An unallocated identity differs from an existing hidden pane.

    Args:
        viewports: Application-owned viewport outputs.
    """
    views, _, _, _ = viewports
    with pytest.raises(NoSuchViewError):
        views.renderer_state(2)
    with pytest.raises(ViewportInactiveError):
        views.viewport_state(1)


def test_resize_preserves_the_product_resolution(viewports: tuple) -> None:
    """Pane dimensions never change the product, even with extreme aspect ratios.

    Args:
        viewports: Application-owned viewport outputs.
    """
    views, host, _, _ = viewports
    views.set_demand(0, "pane", True)
    assert views.viewport_state(0) == {
        "width": 1280,
        "height": 720,
        "renderer": views.renderer_state(0),
        "cameras": {
            "active": viewport_spec(0).camera,
            "free": viewport_spec(0).camera,
            "view": "perspective",
            "orthographic": False,
            "world_up": [0.0, 0.0, 1.0],
        },
    }
    assert all(attribute != "resolution" for _, attribute, _ in host.world.commands.writes)


def test_render_var_selection_moves_the_stream(viewports: tuple) -> None:
    """Verify render var selection moves the stream.

    Args:
        viewports: Application-owned viewport outputs.
    """
    views, host, _, streams = viewports
    report = views.render_vars(0)
    assert report["sources"]["presentation"]
    assert [(entry["name"], entry["source"], entry["selectable"]) for entry in report["vars"]] == [
        ("LdrColor", "presentation", True),
        ("Albedo", "stage", True),
        ("Depth", "stage", False),
    ]
    assert views.select_render_var(0, "/Render/Viewport_0/Albedo")["accepted"]
    assert stream_names(streams) == ["/Render/Viewport_0:Albedo"]
    assert views.view_streams()[0]["stream"] == "/Render/Viewport_0:Albedo" and host.redraws == 1
    with pytest.raises(ValueError):
        views.select_render_var(0, "/Render/Viewport_0/Depth")
    assert views.select_render_var(0, None)["accepted"]
    assert views.select_render_var(0, None)["reason"] == "already-current"
    assert stream_names(streams) == ["/Render/Viewport_0:LdrColor"]
    views.set_demand(0, "pane", None)
    assert stream_names(streams) == []


def test_render_var_route_reports_acceptance_and_errors(
    viewports: tuple,
) -> None:
    """A changed output is accepted (202), an unchanged one is not (200), and bad ids are rejected."""
    views, _, _, _ = viewports
    handler = route(views, "POST", "/rendervars")
    with pytest.raises(ServiceError) as missing:
        handler(make_request({}))
    assert (missing.value.status, missing.value.code) == (
        HTTPStatus.BAD_REQUEST,
        "no_result_id",
    )
    with pytest.raises(ServiceError) as unknown:
        handler(make_request({"result_id": "/Render/Viewport_0/Depth"}))
    assert (unknown.value.status, unknown.value.code) == (
        HTTPStatus.BAD_REQUEST,
        "bad_render_output",
    )
    with pytest.raises(ServiceError) as wrong_type:
        handler(make_request({"result_id": 7}))
    assert "must be a string" in wrong_type.value.message
    result, status = handler(make_request({"result_id": "/Render/Viewport_0/Albedo"}))
    assert status == HTTPStatus.ACCEPTED and result["accepted"] is True
    result, status = handler(make_request({"result_id": "/Render/Viewport_0/Albedo"}))
    assert status == HTTPStatus.OK and result["reason"] == "already-current"


@pytest.mark.parametrize(
    ("values", "reason"),
    [
        ({"sourceName": ""}, "RenderVar has no sourceName"),
        (
            {"sourceName": "CustomAov", "dataType": ""},
            "RenderVar has no color dataType; numeric previews are not supported",
        ),
        (
            {"sourceName": "CustomAov", "dataType": "float3"},
            "float3 is not a displayable color",
        ),
    ],
)
def test_render_var_listing_explains_why_an_output_cannot_be_previewed(
    camera_outputs: tuple, values: dict[str, str], reason: str
) -> None:
    """Each unsupported authored RenderVar is listed as unselectable with the reason a client can show."""
    views, _, stage, _ = camera_outputs
    stage.values[("/Vars/Normal", "sourceName")] = values["sourceName"]
    stage.values[("/Vars/Normal", "dataType")] = values.get("dataType", "color3f")
    entries = [entry for entry in views.render_vars(0)["vars"] if entry["output"] == "/Vars/Normal"]
    assert len(entries) == 2
    assert all(not entry["selectable"] and entry["unsupported_reason"] == reason for entry in entries)
    assert [entry["selectable"] for entry in views.render_vars(0)["vars"] if entry["output"] == "/Vars/Color"] == [
        True,
        True,
    ]


def test_render_var_listing_survives_a_product_without_vars(
    viewports: tuple,
) -> None:
    """A product whose variable list cannot be read lists no outputs instead of failing."""
    views, _, stage, _ = viewports
    stage.read_one = Mock(side_effect=KeyError("orderedVars"))
    assert views.render_vars(0)["vars"] == []


@pytest.mark.parametrize(
    ("body", "message"),
    [
        ([], "must be an object"),
        ({"x": 0.5, "y": 0.5, "left": 0}, "cannot mix"),
        ({"x": 0.5}, "within \\[0, 1\\]"),
        ({"x": True, "y": 0.5}, "within \\[0, 1\\]"),
        ({"x": "0.5", "y": 0.5}, "within \\[0, 1\\]"),
        ({"x": float("nan"), "y": 0.5}, "within \\[0, 1\\]"),
        ({"x": 1.5, "y": 0.5}, "within \\[0, 1\\]"),
        ({"x": 0.5, "y": -0.1}, "within \\[0, 1\\]"),
    ],
)
def test_pick_rejects_malformed_requests(viewports: tuple, body: Any, message: str) -> None:
    """Reject non-object bodies, mixed point and region, and out-of-range or non-finite coordinates."""
    views, host, _, _ = viewports
    set_default_renderer(host.world, picker=SimpleNamespace(pick=Mock()))
    with pytest.raises(ValueError, match=message):
        views.pick(0, body)
    host.world.renderers[0].picker.pick.assert_not_called()


def test_pick_needs_a_supported_output_and_a_picker(
    viewports: tuple,
) -> None:
    """Report a missing output as a bad request and a missing picker as not implemented."""
    views, _, _, _ = viewports
    with pytest.raises(ServiceError) as unsupported:
        views.pick(0, {"x": 0.5, "y": 0.5})
    assert (unsupported.value.status, unsupported.value.code) == (
        HTTPStatus.NOT_IMPLEMENTED,
        "unsupported_pick",
    )
    views._slot(0).product = None  # noqa: SLF001
    with pytest.raises(ValueError, match="no supported render output"):
        views.pick(0, {"x": 0.5, "y": 0.5})


def test_pick_translates_provider_without_support_to_not_implemented(
    viewports: tuple,
) -> None:
    """A picker that rejects the request as unsupported surfaces its own message with status 501."""
    views, host, _, _ = viewports
    set_default_renderer(
        host.world, picker=SimpleNamespace(pick=Mock(side_effect=NotImplementedError("no region picks")))
    )
    with pytest.raises(ServiceError) as failure:
        views.pick(0, {"left": 0, "top": 0, "right": 1, "bottom": 1})
    assert (failure.value.status, failure.value.code, failure.value.message) == (
        HTTPStatus.NOT_IMPLEMENTED,
        "unsupported_pick",
        "no region picks",
    )


@pytest.mark.parametrize(
    ("error", "status", "code"),
    [
        (
            picking.PickSupersededError("newer pick answered"),
            HTTPStatus.CONFLICT,
            "pick_superseded",
        ),
        (TimeoutError("no answer"), HTTPStatus.GATEWAY_TIMEOUT, "pick_timeout"),
        (ValueError("bad region"), HTTPStatus.BAD_REQUEST, "bad_pick_region"),
        (KeyError("left"), HTTPStatus.BAD_REQUEST, "bad_pick_region"),
    ],
)
def test_pick_route_maps_failures_to_wire_errors(
    viewports: tuple, error: Exception, status: HTTPStatus, code: str
) -> None:
    """Each pick failure keeps a distinct HTTP status and machine-readable code."""
    views, host, _, _ = viewports
    set_default_renderer(host.world, picker=SimpleNamespace(pick=Mock(side_effect=error)))
    with pytest.raises(ServiceError) as failure:
        route(views, "POST", "/pick")(make_request({"x": 0.5, "y": 0.5}))
    assert (failure.value.status, failure.value.code) == (status, code)
    assert str(error.args[0]) in failure.value.message


@pytest.fixture
def camera_outputs(viewports: tuple, preview_output: RendererOutput) -> tuple:
    """Author multiple products, shared RenderVars, and another camera's output.

    Args:
        viewports: Allocated viewport fixture.
        preview_output: Renderer-neutral output adapter for pixel preview conversion.

    Returns:
        Viewport fixture with discoverable authored outputs.
    """
    views, host, stage, streams = viewports
    output = Mock(wraps=preview_output)
    output.read_frame.return_value = ViewportFrame(np.zeros((2, 2, 4), np.uint8), 1)
    host.world.renderer_output = lambda path, product: output
    camera = stage.cameras[0]
    host.world.scene_render_products = ("/Sensors/Main", "/Sensors/Second", "/Sensors/Other")
    for product, bound in (("/Sensors/Main", camera), ("/Sensors/Second", camera), ("/Sensors/Other", "/Other")):
        stage.values[(product, "camera")] = [bound]
        stage.values[(product, "orderedVars")] = ["/Vars/Color", "/Vars/Depth", "/Vars/Normal"]
        stage.values[(product, "resolution")] = [640, 360]
    stage.values[("/Vars/Color", "sourceName")] = "LdrColor"
    stage.values[("/Vars/Depth", "sourceName")] = "DepthSD"
    stage.values[("/Vars/Depth", "dataType")] = "color3f"  # Schema default when the scene omits the type.
    stage.values[("/Vars/Normal", "sourceName")] = "NormalSD"
    stage.values[("/Vars/Normal", "dataType")] = "color3f"
    views._slots[0].camera.apply({"bind": camera})
    return views, host, stage, streams


def test_bound_camera_discovers_only_its_authored_outputs(camera_outputs: tuple) -> None:
    """Discover all matching products, including non-child vars and products outside Render.

    Args:
        camera_outputs: Viewport fixture with authored sensor outputs.
    """
    views, _, _, _ = camera_outputs
    authored = [entry for entry in views.render_vars(0)["vars"] if entry["product"].startswith("/Sensors/")]
    assert [(entry["product"], entry["name"], entry["selectable"]) for entry in authored] == [
        (product, name, selectable)
        for product in ("/Sensors/Main", "/Sensors/Second")
        for name, selectable in (("LdrColor", True), ("DepthSD", True), ("NormalSD", True))
    ]
    assert {entry["name"]: entry["data_type"] for entry in authored if entry["name"] != "LdrColor"} == {
        "DepthSD": "float",
        "NormalSD": "normal3f",
    }
    assert len({entry["result_id"] for entry in authored}) == 6
    assert all(entry["source"] == "stage" for entry in authored)
    assert views.render_vars(0)["vars"] == authored
    assert not views.render_vars(0)["sources"]["presentation"]


@pytest.mark.parametrize(
    "resolution", [None, [], [640], [640, 0], [640, -1], [640, 360, 4], [640.5, 360], ["bad", "size"]]
)
def test_malformed_product_resolution_does_not_hide_valid_outputs(camera_outputs: tuple, resolution: object) -> None:
    """Keep valid products selectable when another product has an unreadable or invalid resolution.

    Args:
        camera_outputs: Authored camera outputs and viewport test doubles.
        resolution: Invalid resolution, or None to omit the attribute.
    """
    views, _, stage, _ = camera_outputs
    key = ("/Sensors/Main", "resolution")
    if resolution is None:
        del stage.values[key]
    else:
        stage.values[key] = resolution
    entries = views.render_vars(0)["vars"]
    invalid = [entry for entry in entries if entry["product"] == "/Sensors/Main"]
    valid = [entry for entry in entries if entry["product"] == "/Sensors/Second"]
    assert invalid and all(not entry["selectable"] for entry in invalid)
    assert all("Invalid render product resolution" in entry["unsupported_reason"] for entry in invalid)
    assert valid and all(entry["selectable"] for entry in valid)
    assert views.select_render_var(0, valid[0]["result_id"])["accepted"]


def test_camera_selects_its_first_output_when_frames_arrive(camera_outputs: tuple) -> None:
    """Retry initial camera selection during discovery, but respect an explicit clear.

    Args:
        camera_outputs: Authored camera outputs and viewport test doubles.
    """
    views, host, stage, _ = camera_outputs
    factory = host.world.renderer_output
    host.world.renderer_output = lambda path, product: Mock(describe_preview=lambda *args: {}, read_frame=lambda: None)
    slot = views._slots[0]  # noqa: SLF001 - inspect pending camera selection
    slot.camera.apply({"bind": None})
    request = SimpleNamespace(
        view=lambda: 0,
        session=SimpleNamespace(role=SimpleNamespace(may_author=True)),
        json=lambda: {"camera": stage.cameras[0]},
    )
    views._viewport_route(request)  # noqa: SLF001 - exercise HTTP selection
    assert slot.stream_id is None
    assert not any(entry["selectable"] for entry in views.render_vars(0)["vars"])
    host.world.renderer_output = factory
    report = views.render_vars(0)
    assert report["vars"][0]["active"]
    assert slot.stream_id == StreamId("/Sensors/Main", "/Vars/Color")
    views.select_render_var(0, None)
    views.render_vars(0)
    assert slot.stream_id is None


@pytest.mark.parametrize("leave_during", ["lookup", "wait"])
def test_frame_request_reports_stream_removed_during_read(
    viewports: tuple, monkeypatch: pytest.MonkeyPatch, leave_during: str
) -> None:
    """Return a missing-stream error when selection changes during a frame request.

    Args:
        viewports: Viewport set and host test doubles.
        monkeypatch: Test patch fixture.
        leave_during: Whether the stream disappears before slot lookup or during the frame wait.
    """
    views, _, _, streams = viewports
    stream = StreamId(viewport_spec(0).product, "LdrColor")
    streams.publish(stream, b"frame", sim_time_ns=0, width=2, height=2, encoding="jpeg")
    original = streams.latest

    def latest(*args: object, **kwargs: object) -> object:
        """Provide latest for the test.

        Args:
            *args: Positional test inputs.
            **kwargs: Keyword test inputs.

        Returns:
            Value supplied by the test helper.
        """
        waiting = bool(kwargs.get("timeout_s"))
        if leave_during == "wait" and waiting:
            # Leave before the real wait, which would otherwise block for its whole timeout.
            views.set_demand(0, "pane", None)
            raise KeyError(str(stream))
        frame = original(*args, **kwargs)
        if leave_during == "lookup":
            views.set_demand(0, "pane", None)
        return frame

    monkeypatch.setattr(streams, "latest", latest)
    request = SimpleNamespace(param=lambda name: str(stream) if name == "id" else None)
    with pytest.raises(ServiceError) as error:
        views._frame_route(request)  # noqa: SLF001 - deterministic interleaving of route and selection
    assert error.value.status == 404
    assert error.value.code == "unknown_stream"


def test_authored_output_selection_reads_the_original_product(camera_outputs: tuple) -> None:
    """Subscribe to the original product and exact non-child RenderVar without copying AOVs.

    Args:
        camera_outputs: Viewport fixture with authored sensor outputs.
    """
    views, host, _, streams = camera_outputs
    output = next(entry for entry in views.render_vars(0)["vars"] if entry["product"] == "/Sensors/Main")
    host.world.commands.writes.clear()
    assert views.select_render_var(0, output["result_id"])["accepted"]
    assert stream_names(streams) == ["/Sensors/Main:/Vars/Color"]
    assert not host.world.commands.writes
    views.set_demand(0, "pane", True)
    host.world.set_render_product_enabled.assert_called_with(viewport_spec(0).product, False)
    assert views.viewport_state(0)["width"] == 640
    assert views.viewport_state(0)["height"] == 360
    assert views.states()[0]["render_product_path"] == "/Sensors/Main"
    assert views.states()[0]["output"]["result_id"] == output["result_id"]
    assert [entry["result_id"] for entry in views.render_vars(0)["vars"] if entry["active"]] == [output["result_id"]]
    assert views.select_render_var(0, output["result_id"])["reason"] == "already-current"
    assert views.select_render_var(0, None)["accepted"]
    # The bound camera has no viewer product to fall back to, so it stays suspended.
    host.world.set_render_product_enabled.assert_called_with(viewport_spec(0).product, False)
    assert views.states()[0]["output"] is None
    assert stream_names(streams) == [], "a bound camera must not fall back to a viewer product"


def test_shared_authored_stream_survives_one_pane_leaving(camera_outputs: tuple) -> None:
    """Retain the mailbox while another pane watches the same authored output.

    Args:
        camera_outputs: Viewport fixture with authored sensor outputs.
    """
    views, _, stage, streams = camera_outputs
    output = views.render_vars(0)["vars"][0]
    views.select_render_var(0, output["result_id"])
    views.set_demand(1, "second", True)
    views._slots[1].camera.apply({"bind": stage.cameras[0]})
    views.select_render_var(1, output["result_id"])
    stream = StreamId("/Sensors/Main", "/Vars/Color")
    frame = streams.publish(stream, b"frame", sim_time_ns=0, width=640, height=360, encoding="jpeg")
    views.select_render_var(0, None)
    assert streams.latest(stream) is frame
    views.set_demand(1, "second", None)
    assert stream_names(streams) == []


def test_direct_output_reads_exact_path_and_distinguishes_products(
    camera_outputs: tuple, preview_output: RendererOutput
) -> None:
    """Do not join an absolute RenderVar path or reuse another product's encoded frame.

    Args:
        camera_outputs: Viewport fixture with authored sensor outputs.
        preview_output: Renderer-neutral output adapter for pixel preview conversion.
    """
    views, host, _, streams = camera_outputs
    host.world.frames_stepped = 1
    paths = []

    def renderer_output(path: str, *, product: str) -> Mock:
        paths.append((product, path))
        output = Mock(wraps=preview_output)
        output.read_frame.return_value = ViewportFrame(np.ones((2, 3, 1), np.float32), 1)
        return output

    host.world.renderer_output = renderer_output
    for entry in (item for item in views.render_vars(0)["vars"] if item["name"] == "DepthSD"):
        views.select_render_var(0, entry["result_id"])
        stream = views._slots[0].stream_id
        paths.clear()
        views._slots[0].publisher._publish_newest(stream)
        assert streams.latest(stream).capture["source"] == str(stream)
        assert paths == [(entry["product"], "/Vars/Depth")]


def test_reselecting_an_unchanged_capture_repopulates_the_mailbox(camera_outputs: tuple) -> None:
    """A cached static frame must be encoded again if selection recreated its stream.

    Args:
        camera_outputs: Viewport fixture with authored sensor outputs.
    """
    views, host, _, streams = camera_outputs
    host.world.frames_stepped = 1
    host.world.renderer_output = lambda path, product: RendererOutput(
        lambda: ViewportFrame(np.zeros((2, 2, 4), np.uint8), 1)
    )
    output = views.render_vars(0)["vars"][0]
    for _ in range(2):
        views.select_render_var(0, output["result_id"])
        stream = views._slots[0].stream_id
        views._slots[0].publisher._publish_newest(stream)
        assert streams.latest(stream) is not None
        views.select_render_var(0, None)


def test_aov_inspection_is_limited_to_the_selected_camera(
    camera_outputs: tuple, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Free views never inspect scene AOVs; selecting a camera only reads its products.

    Args:
        camera_outputs: Viewport fixture with authored sensor outputs.
        monkeypatch: Scoped replacement of output discovery.
    """
    views, host, stage, _ = camera_outputs
    reads = []
    original_read = stage.read_one

    def read(world: object, path: str, attribute: str) -> object:
        """Provide read for the test.

        Args:
            world: Current simulation world.
            path: USD prim path.
            attribute: Test fixture or input value.

        Returns:
            Value supplied by the test helper.
        """
        reads.append((path, attribute))
        return original_read(world, path, attribute)

    monkeypatch.setattr(stage, "read_one", read)
    views._slots[0].camera.apply({"bind": None})
    views.render_vars(0)
    assert not any(path.startswith(("/Sensors/", "/Vars/")) for path, _ in reads)
    views._slots[0].camera.apply({"bind": stage.cameras[0]})
    reads.clear()
    views.render_vars(0)
    assert ("/Sensors/Main", "orderedVars") in reads
    assert ("/Sensors/Other", "orderedVars") not in reads
    assert host.world.commands.writes[-1][1] == "camera", "discovery must not author output settings"


def test_output_selection_rejects_unsupported_and_other_camera_results(camera_outputs: tuple) -> None:
    """Reject unavailable backend outputs and stale selections after changing camera.

    Args:
        camera_outputs: Viewport fixture with authored sensor outputs.
    """
    views, host, _, _ = camera_outputs
    host.world.renderer_output = lambda path, product: RendererOutput(lambda: None)
    entries = [entry for entry in views.render_vars(0)["vars"] if entry["product"] == "/Sensors/Main"]
    host.world.commands.writes.clear()
    assert all(not entry["selectable"] for entry in entries)
    for entry in entries:
        with pytest.raises(ValueError, match="displayable RenderVar"):
            views.select_render_var(0, entry["result_id"])
    assert host.world.commands.writes == []
    views._slots[0].camera.apply({"bind": None})
    assert all(entry["product"] == viewport_spec(0).product for entry in views.render_vars(0)["vars"])
    with pytest.raises(ValueError, match="displayable RenderVar"):
        views.select_render_var(0, entries[0]["result_id"])


def test_world_reset_returns_authored_output_to_viewport_color(camera_outputs: tuple) -> None:
    """Discard authored-output selection when its world is replaced.

    Args:
        camera_outputs: Viewport fixture with authored sensor outputs.
    """
    views, host, _, streams = camera_outputs
    output = next(entry for entry in views.render_vars(0)["vars"] if entry["product"] == "/Sensors/Main")
    views.select_render_var(0, output["result_id"])
    host.listeners[0](FakeWorld("another.usda"))
    assert views.states()[0]["output"] is None
    assert stream_names(streams) == [f"{viewport_spec(0).product}:LdrColor"]


def test_stop_retains_direct_output_and_keeps_the_viewer_product_free(camera_outputs: tuple) -> None:
    """Reopening the same scene preserves the subscription without rebinding a viewer camera product.

    Args:
        camera_outputs: Viewport fixture with authored sensor outputs.
    """
    views, host, stage, streams = camera_outputs
    views._scene = host.world.scene
    output = views.render_vars(0)["vars"][0]
    views.select_render_var(0, output["result_id"])
    host.world.commands.writes.clear()
    host.listeners[0](host.world)
    assert stream_names(streams) == ["/Sensors/Main:/Vars/Color"]
    assert views.states()[0]["cameras"]["active"] == stage.cameras[0]
    for paths, attribute, values in host.world.commands.writes:
        if attribute == "camera":
            index = int(paths[0].rsplit("_", 1)[1])
            assert values == [[viewport_spec(index).camera]]


@pytest.mark.parametrize(
    ("error", "status", "code"),
    [
        (ValueError("bad distance"), HTTPStatus.BAD_REQUEST, "bad_viewport_config"),
        (TypeError("bad type"), HTTPStatus.BAD_REQUEST, "bad_viewport_config"),
        (KeyError("view"), HTTPStatus.BAD_REQUEST, "bad_viewport_config"),
    ],
)
def test_viewport_route_maps_binding_failures_to_wire_errors(
    viewports: tuple, error: Exception, status: HTTPStatus, code: str
) -> None:
    """Camera failures keep their cause visible through distinct statuses and codes."""
    views, _, _, _ = viewports
    views._slot(0).camera.apply = Mock(side_effect=error)  # noqa: SLF001
    with pytest.raises(ServiceError) as failure:
        route(views, "POST", "/viewport")(make_request({"camera": None}))
    assert (failure.value.status, failure.value.code) == (status, code)
    if code == "bad_viewport_config":
        assert failure.value.message.startswith(type(error).__name__)


def test_viewport_binding_selects_cameras_without_writing_scene_poses() -> None:
    """Binding selects a scene camera while leaving its pose unchanged."""
    host, stage = FakeHost(), FakeStage()
    spec = viewport_spec(0)
    views = ViewportSet(host, stage, StreamRegistry(), [spec])
    try:
        views.set_demand(0, "pane", True)
        configure = route(views, "POST", "/viewport")
        request = make_request({"camera": stage.cameras[0]})
        host.world.commands.writes.clear()
        host.world.external_client.writes.clear()
        assert configure(request)["cameras"]["active"] == stage.cameras[0]
        assert not host.world.external_client.writes
        assert all(attribute != "omni:xform" for _, attribute, _ in host.world.commands.writes)
        request = make_request({"camera": None})
        assert configure(request)["cameras"]["active"] == spec.camera
    finally:
        views.stop()


def test_reset_restores_visible_cameras_and_keeps_hidden_panes_suspended(viewports: tuple) -> None:
    """Restore existing visible panes without rendering hidden panes.

    Args:
        viewports: Application-owned viewport outputs.
    """
    views, host, _, _ = viewports
    host.world.commands.writes.clear()
    host.world.external_client.writes.clear()
    host.listeners[0](host.world)
    by_attribute = {}
    for paths, attribute, values in host.world.external_client.writes:
        by_attribute.setdefault(attribute, []).append((paths[0], values))
    assert [path for path, _ in by_attribute["omni:xform"]] == ["/ViewerCameras/Camera_0"]
    assert host.world.commands.writes == [(["/Render/Viewport_0"], "camera", [["/ViewerCameras/Camera_0"]])]
    host.world.commands.writes.clear()
    host.world.external_client.writes.clear()
    views.set_demand(1, "client", True)
    assert host.world.commands.last("camera")[2] == [["/ViewerCameras/Camera_1"]]
    assert host.world.external_client.last("omni:xform")[0] == ["/ViewerCameras/Camera_1"]
    assert "resolution" not in by_attribute
    assert host.world.create_viewport.call_count == 2


def test_reset_restores_every_visible_camera_in_one_batch(viewports: tuple) -> None:
    """Restore all visible panes' cameras in one pose write and one binding command, in pane order.

    Args:
        viewports: Application-owned viewport outputs.
    """
    views, host, _, _ = viewports
    assert views.allocate_view("client") == 2
    views.prepare_view(2)
    views.set_demand(1, "client", True)
    host.world.commands.writes.clear()
    host.world.commands.commands.clear()
    host.world.external_client.writes.clear()
    host.listeners[0](host.world)
    poses = [paths for paths, attribute, _ in host.world.external_client.writes if attribute == "omni:xform"]
    assert poses == [["/ViewerCameras/Camera_0", "/ViewerCameras/Camera_1"]]
    assert host.world.commands.writes == [
        (["/Render/Viewport_0"], "camera", [["/ViewerCameras/Camera_0"]]),
        (["/Render/Viewport_1"], "camera", [["/ViewerCameras/Camera_1"]]),
    ]
    assert len(host.world.commands.commands) == 1


def test_viewports_refuse_a_camera_or_product_another_viewport_uses() -> None:
    """Refuse static or allocated viewports that share a free camera or RenderProduct, which one restore cannot hold."""
    host, stage, streams = FakeHost(), FakeStage(), StreamRegistry()
    for duplicate in (
        replace(viewport_spec(1), camera=viewport_spec(0).camera),
        replace(viewport_spec(1), product=viewport_spec(0).product),
    ):
        with pytest.raises(ValueError, match="reuses the camera or RenderProduct of viewport 0"):
            ViewportSet(host, stage, streams, [viewport_spec(0), duplicate])
    shared = {"camera": viewport_spec(0).camera}

    def factory(index: int) -> ViewportSpec:
        return replace(viewport_spec(index), **shared)

    views = ViewportSet(host, stage, streams, [viewport_spec(0)], factory=factory)
    try:
        with pytest.raises(ValueError, match="reuses the camera or RenderProduct of viewport 0"):
            views.allocate_view("client")
        # A refused spec does not use up its index.
        shared.clear()
        assert views.allocate_view("client") == 1
    finally:
        views.stop()


def test_stream_ids_name_product_and_var() -> None:
    """Verify stream ids name product and var."""
    assert str(StreamId(viewport_spec(0).product, "LdrColor")) == "/Render/Viewport_0:LdrColor"


def test_frames_are_converted_to_rgba8() -> None:
    """Verify frames are converted to rgba8."""
    rgba = np.zeros((2, 2, 4), np.uint8)
    assert to_rgba8(rgba) is rgba or np.array_equal(to_rgba8(rgba), rgba)
    floats = np.array([[[0.0, 0.5, 2.0, 1.0]]], np.float32)
    assert to_rgba8(floats).tolist() == [[[0, 128, 255, 255]]]
    rgb = to_rgba8(np.full((1, 1, 3), 7, np.uint8))
    assert rgb.shape == (1, 1, 4) and rgb[0, 0, 3] == 255
    half = to_rgba8(np.full((1, 1, 4), np.nan, np.float16))
    assert half.dtype == np.uint8 and half.tolist() == [[[0, 0, 0, 0]]]
    for bad in (np.zeros((2, 2), np.uint8), np.zeros((1, 1, 4), np.int32), np.zeros((1, 1, 2), np.uint8)):
        with pytest.raises(ValueError):
            to_rgba8(bad)


def test_a_new_scene_restarts_cameras_in_its_own_units_and_up_axis(viewports: tuple) -> None:
    """Verify a new scene restarts cameras in its own units and up axis.

    Args:
        viewports: Application-owned viewport outputs.
    """
    views, host, _, _ = viewports
    host.listeners[0](host.world)
    camera = views._slots[0].camera  # noqa: SLF001 - the rig is internal to the slot
    camera.reset(world_up=(0, 0, 1), distance=30, standard_view="perspective")
    host.listeners[0](host.world)
    assert host.world.external_client.last("focusDistance")[2] == pytest.approx([30])
    centimeters = FakeWorld(scene="other.usda", up=(0.0, 1.0, 0.0), meters_per_unit=0.01)
    host.listeners[0](centimeters)
    assert centimeters.external_client.last("focusDistance")[2] == pytest.approx([viewport_spec(0).distance / 0.01])
    # The default target is the origin; a Y-up pose places the eye above it along +Y.
    matrix = np.asarray(centimeters.external_client.last("omni:xform")[2]).reshape(4, 4)
    assert matrix[3, 1] > 0
    # Clients orbit around the axis the host restores poses around, whatever the stage metadata says.
    views.set_demand(0, "pane", True)
    assert views.viewport_state(0)["cameras"]["world_up"] == [0.0, 1.0, 0.0]


def test_a_frame_is_labelled_with_the_step_it_was_read_after(viewports: tuple, monkeypatch: pytest.MonkeyPatch) -> None:
    """Verify a frame is labelled with the step it was read after.

    Args:
        viewports: Application-owned viewport outputs.
        monkeypatch: Fixture for isolated dependency overrides.
    """
    views, host, _, streams = viewports
    host.world.frames_stepped = 1
    reads: list[int] = []

    def read_frame() -> ViewportFrame:
        # A completed step replaces the first capture while publication is in flight.
        """Provide read frame for the test.

        Returns:
            Value supplied by the test helper.
        """
        reads.append(1)
        if len(reads) == 1:
            host.progress = Progress(1, 2, 200, 201)
        return ViewportFrame(np.zeros((2, 2, 4), np.uint8), len(reads), input_ordinal=4, output_ordinal=5)

    host.world.renderer_output = lambda path, product: RendererOutput(read_frame)
    stream = StreamId(viewport_spec(0).product, "LdrColor")
    views._slots[0].publisher._publish_newest(stream)  # noqa: SLF001 - one publish, without the thread
    assert len(reads) == 2 and streams.latest(stream).sim_time_ns == 200


def test_published_capture_metadata_matches_the_encoded_image(
    viewports: tuple, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Carry producer identity through encoding and idle retransmission.

    Args:
        viewports: Test host and viewport registry.
        monkeypatch: Isolated renderer override.
    """
    views, host, _, streams = viewports
    host.world.frames_stepped = 1
    host.world.renderer_output = lambda path, product: RendererOutput(
        lambda: ViewportFrame(np.zeros((2, 2, 4), np.uint8), 12, input_ordinal=2**60)
    )
    stream = StreamId(viewport_spec(0).product, "LdrColor")
    publisher = views._slots[0].publisher
    publisher._publish_newest(stream)
    first = streams.latest(stream)
    assert first.capture["sequence"] == "12"
    assert first.capture["input_ordinal"] == str(2**60)
    publisher._publish_newest(stream)
    assert streams.latest(stream).capture == first.capture


@pytest.mark.parametrize(
    ("params", "status", "code"),
    [
        ({}, HTTPStatus.BAD_REQUEST, "no_stream"),
        ({"id": "no-separator"}, HTTPStatus.BAD_REQUEST, "malformed_stream_id"),
        ({"id": "/Render/Missing:LdrColor"}, HTTPStatus.NOT_FOUND, "unknown_stream"),
    ],
)
@pytest.mark.parametrize("path", ["/frame", "/stream"])
def test_stream_routes_validate_the_stream_id(
    viewports: tuple,
    path: str,
    params: dict[str, str],
    status: HTTPStatus,
    code: str,
) -> None:
    """Both frame routes require the id of a registered stream, and list the available streams when it is absent."""
    views, _, _, _ = viewports
    with pytest.raises(ServiceError) as failure:
        route(views, "GET", path)(make_request(params=params))
    assert (failure.value.status, failure.value.code) == (status, code)
    if code == "no_stream":
        assert failure.value.details["streams"] == [str(STREAM)]


@pytest.mark.parametrize("timeout", ["soon", "-1", "nan", "inf-x"])
def test_frame_route_rejects_bad_timeouts(viewports: tuple, timeout: str) -> None:
    """A timeout must be a non-negative number."""
    views, _, _, _ = viewports
    with pytest.raises(ServiceError) as failure:
        route(views, "GET", "/frame")(make_request(params={"id": str(STREAM), "timeout_s": timeout}))
    assert (failure.value.status, failure.value.code) == (
        HTTPStatus.BAD_REQUEST,
        "bad_query",
    )


def test_frame_route_returns_the_frame_with_its_identity_headers(
    viewports: tuple,
) -> None:
    """The payload is served with the frame's identity as headers, and capture metadata only in the JSON header."""
    views, _, _, streams = viewports
    publish_frame(streams)
    response = route(views, "GET", "/frame")(make_request(params={"id": str(STREAM), "newer_than": "-1"}))
    assert isinstance(response, RawResponse)
    assert (response.body, response.content_type, response.status) == (
        b"png-bytes",
        "image/png",
        HTTPStatus.OK,
    )
    assert response.headers["Cache-Control"] == "no-store"
    assert response.headers["X-Frame-sim-time-ns"] == "7"
    assert "X-Frame-Capture" not in response.headers
    metadata = json.loads(response.headers["X-Frame-Metadata"])
    assert metadata["capture"] == {"sequence": "3"} and metadata["sim_time_ns"] == 7


def test_frame_route_serves_the_newest_frame_without_waiting_when_it_is_current(
    viewports: tuple,
) -> None:
    """A reader that names no cursor gets the newest frame at once when the publisher is up to date."""
    views, host, _, streams = viewports
    serve_frames(host)
    views._slot(0).publisher._publish_newest(STREAM)  # noqa: SLF001
    assert views._slot(0).publisher.current  # noqa: SLF001
    response = route(views, "GET", "/frame")(make_request(params={"id": str(STREAM)}))
    assert (response.status, response.body) == (
        HTTPStatus.OK,
        streams.latest(STREAM).payload,
    )


def test_frame_route_has_no_content_when_nothing_is_newer(
    viewports: tuple,
) -> None:
    """A poll for a frame newer than the last one returns 204 without waiting."""
    views, _, _, streams = viewports
    publish_frame(streams)
    newest = streams.latest(STREAM).frame_id
    response = route(views, "GET", "/frame")(make_request(params={"id": str(STREAM), "newer_than": str(newest)}))
    assert (response.status, response.body) == (HTTPStatus.NO_CONTENT, b"")


@pytest.mark.parametrize(
    ("params", "code"),
    [
        ({"policy": "oldest-first"}, "bad_policy"),
        ({"max_rate_hz": "fast"}, "bad_max_rate_hz"),
        ({"max_rate_hz": "0"}, "bad_max_rate_hz"),
        ({"max_rate_hz": "-5"}, "bad_max_rate_hz"),
        ({"max_rate_hz": "1000.5"}, "bad_max_rate_hz"),
        ({"max_rate_hz": "nan"}, "bad_max_rate_hz"),
    ],
)
def test_stream_route_rejects_bad_subscription_options(viewports: tuple, params: dict[str, str], code: str) -> None:
    """Only the newest-wins policy and rates in (0, MAX] are accepted, without subscribing."""
    views, _, _, streams = viewports
    with pytest.raises(ServiceError) as failure:
        route(views, "GET", "/stream")(make_request(params={"id": str(STREAM)} | params))
    assert (failure.value.status, failure.value.code) == (HTTPStatus.BAD_REQUEST, code)
    if code == "bad_policy":
        assert failure.value.details["policies"] == ["newest-wins"]
    assert streams.subscriber_count(STREAM) == 0


def stream_request(wfile: Any, check_stream: Callable[[], None] | None = None) -> SimpleNamespace:
    """Build the connection side of a streamed request.

    Args:
        wfile: Object receiving the framed bytes.
        check_stream: Optional liveness check, as the transport provides.

    Returns:
        Request test double with ``send_headers`` recorded in ``sent``.
    """
    request = SimpleNamespace(wfile=wfile, sent=[])
    request.send_headers = lambda status, headers: request.sent.append((status, headers))
    if check_stream is not None:
        request.check_stream = check_stream
    return request


def decode_frames(data: bytes) -> list[tuple[dict[str, Any], bytes]]:
    """Split the application/x-isaacsim-frames body into metadata and payload.

    Args:
        data: Bytes written to the stream.

    Returns:
        One ``(metadata, payload)`` pair per frame.
    """
    frames, offset = [], 0
    while offset < len(data):
        meta_size, payload_size = struct.unpack_from("!II", data, offset)
        offset += 8
        metadata = json.loads(data[offset : offset + meta_size])
        payload = data[offset + meta_size : offset + meta_size + payload_size]
        frames.append((metadata, payload))
        offset += meta_size + payload_size
    return frames


class StoppingFile(BytesIO):
    """Byte sink that ends the stream through the viewport set after the first flush."""

    def __init__(self, views: ViewportSet) -> None:
        super().__init__()
        self._views = views

    def flush(self) -> None:
        """End the stream once a frame has been written."""
        self._views._stopping.set()  # noqa: SLF001


def test_stream_route_frames_each_published_image_and_releases_its_subscription(
    viewports: tuple,
) -> None:
    """Write a length-prefixed metadata/payload record per frame, advertising the requested rate."""
    views, _, _, streams = viewports
    publish_frame(streams)
    sink = StoppingFile(views)
    request = stream_request(sink, check_stream=Mock())
    response = route(views, "GET", "/stream")(make_request(params={"id": str(STREAM), "max_rate_hz": "500"}))
    assert isinstance(response, StreamResponse)
    response.write(request)
    status, headers = request.sent[0]
    assert status == HTTPStatus.OK
    assert headers["Content-Type"] == "application/x-isaacsim-frames"
    assert headers["X-Subscription-policy"] == "newest-wins"
    assert headers["X-Subscription-max-rate-hz"] == "500.0"
    [(metadata, payload)] = decode_frames(sink.getvalue())
    assert payload == b"png-bytes" and metadata["sim_time_ns"] == 7
    assert request.check_stream.call_count == 2
    assert streams.subscriber_count(STREAM) == 0


def test_stream_route_skips_empty_polls_and_works_without_a_liveness_check(
    viewports: tuple, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A poll that times out without a frame is retried; the first frame that arrives is written."""
    views, _, _, streams = viewports
    publish_frame(streams)
    frame = streams.latest(STREAM)
    answers = iter([None, frame])
    monkeypatch.setattr(streams, "latest", lambda stream, newer_than=None, timeout_s=None: next(answers))
    sink = StoppingFile(views)
    request = stream_request(sink)
    route(views, "GET", "/stream")(make_request(params={"id": str(STREAM)})).write(request)
    assert "X-Subscription-max-rate-hz" not in request.sent[0][1]
    assert [payload for _, payload in decode_frames(sink.getvalue())] == [b"png-bytes"]
    assert next(answers, "exhausted") == "exhausted"


def test_stream_route_ends_when_the_viewports_stop_during_the_liveness_check(
    viewports: tuple,
) -> None:
    """Stopping the viewports ends an idle stream instead of waiting for the next frame."""
    views, _, _, streams = viewports
    sink = BytesIO()
    request = stream_request(sink, check_stream=lambda: views._stopping.set())  # noqa: SLF001
    route(views, "GET", "/stream")(make_request(params={"id": str(STREAM)})).write(request)
    assert sink.getvalue() == b""
    assert streams.subscriber_count(STREAM) == 0


def test_stream_route_ends_quietly_when_the_client_disconnects(
    viewports: tuple,
) -> None:
    """A reset connection ends the stream and still releases the subscription."""
    views, _, _, streams = viewports
    publish_frame(streams)

    class Disconnected(BytesIO):
        def write(self, data: Any) -> int:
            raise ConnectionResetError("client went away")

    route(views, "GET", "/stream")(make_request(params={"id": str(STREAM)})).write(stream_request(Disconnected()))
    assert streams.subscriber_count(STREAM) == 0


def test_idle_publisher_skips_read_but_world_generation_invalidates_cache(viewports: tuple) -> None:
    """Verify idle publisher skips read but world generation invalidates cache.

    Args:
        viewports: Application-owned viewport outputs.
    """
    views, host, _, streams = viewports
    host.world.frames_stepped = 1
    reads = []

    def read() -> ViewportFrame:
        """Provide read for the test.

        Returns:
            Value supplied by the test helper.
        """
        reads.append(1)
        return ViewportFrame(np.zeros((2, 2, 4), dtype=np.uint8), len(reads))

    host.world.renderer_output = lambda path, product: RendererOutput(read)
    publisher = views._slots[0].publisher  # noqa: SLF001 - deterministic publisher lifecycle
    stream = StreamId(viewport_spec(0).product, "LdrColor")
    publisher._publish_newest(stream)  # noqa: SLF001
    publisher._publish_newest(stream)  # noqa: SLF001
    assert len(reads) == 1
    progress = host.progress
    host.progress = Progress(progress.generation + 1, progress.steps, progress.sim_time_ns, progress.owner_time_ns)
    publisher._publish_newest(stream)  # noqa: SLF001
    assert len(reads) == 2


def test_video_converts_hdr_color_without_mutating_native_frame(viewports: tuple) -> None:
    """Video uses the same preview conversion as HTTP while retaining native source data.

    Args:
        viewports: Viewport set and host test doubles.
    """
    views, host, _, _ = viewports
    pixels = np.array([[[2.0, 0.5, -1.0, 1.0]]], dtype=np.float32)
    native = ViewportFrame(pixels, 7, memory="cpu")
    host.world.renderer_output = lambda path, product: SimpleNamespace(read_frame=lambda: native)
    preview = views._read_video_frame(0)  # noqa: SLF001 - exercise presentation conversion
    assert preview.frame_id == 7
    assert preview.pixels.tolist() == [[[255, 128, 0, 255]]]
    assert views.read_frame(0).owner is native.owner
    assert views.read_frame(0).source == str(StreamId(viewport_spec(0).product, "LdrColor"))
    assert native.pixels.dtype == np.float32


@pytest.fixture
def preview_output() -> RendererOutput:
    """Provide the shared renderer-neutral preview conversion without a renderer.

    Returns:
        Output adapter whose frames are supplied by each test.
    """
    return RendererOutput(lambda: None)


@pytest.mark.parametrize("operation", ["allocate", "prepare"])
def test_open_waiting_for_demand_does_not_block_reset(
    viewports: tuple, operation: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Allow reset to finish while opening waits for another pane's demand lock.

    Args:
        viewports: Viewport fixture.
        operation: Allocation or creation phase of opening a pane.
        monkeypatch: Restore the real lock before fixture shutdown.
    """
    import threading

    views, host, _, _ = viewports
    gate = _WorldGate()
    demand_lock = views._demand_lock
    waiting, reset = threading.Event(), threading.Event()

    @contextmanager
    def reading(*, wait: bool = True) -> Iterator[FakeWorld]:
        with gate.read(wait=wait) as entered:
            assert entered
            yield host.world

    @contextmanager
    def demand() -> Iterator[None]:
        waiting.set()
        with demand_lock:
            yield

    def rebuild() -> None:
        with gate.write():
            reset.set()

    monkeypatch.setattr(host, "reading", reading)
    monkeypatch.setattr(views, "_demand_lock", demand())
    with ThreadPoolExecutor(max_workers=2) as workers:
        # Model a demand update paused before requesting world access. A pane
        # waiting for that lock must not retain a read lease that blocks reset.
        with demand_lock:
            opening = (
                workers.submit(views.allocate_view, "client")
                if operation == "allocate"
                else workers.submit(views.prepare_view, 0)
            )
            assert waiting.wait(5)
            rebuilding = workers.submit(rebuild)
            completed = reset.wait(5)
        opening.result(timeout=5)
        rebuilding.result(timeout=5)
    assert completed, "Opening retained the world read gate while waiting for demand"


def test_close_serializes_with_creation_submission(viewports: tuple) -> None:
    """Remove only after creation is submitted, without waiting for publication.

    Args:
        viewports: Viewport fixture.
    """
    import threading

    views, host, _, _ = viewports
    entered, submit, removing = threading.Event(), threading.Event(), threading.Event()
    published = Future()
    operations = []

    def create(spec: ViewportSpec) -> Future:
        entered.set()
        assert submit.wait(5)
        operations.append("create")
        return published

    def close() -> None:
        removing.set()
        views.remove_view(0)

    host.world.create_viewport = create
    host.world.remove_viewport = lambda spec: operations.append("remove")
    with ThreadPoolExecutor(max_workers=2) as workers:
        opening = workers.submit(views.prepare_view, 0)
        try:
            assert entered.wait(5)
            closing = workers.submit(close)
            assert removing.wait(5)
            submit.set()
            closing.result(timeout=5)
            assert not opening.done()  # Close must not wait for the publication future.
            assert operations == ["create", "remove"]
        finally:
            submit.set()
            published.set_result(None)
        opening.result(timeout=5)
    assert views.allocated_count == 1
    with pytest.raises(NoSuchViewError):
        views.prepare_view(0)
    assert operations == ["create", "remove"]


def test_removal_continues_after_one_presenter_fails(viewports: tuple) -> None:
    """Stop the other transport and publisher after a failed transport teardown.

    Args:
        viewports: Viewport fixture.
    """
    views, _, _, _ = viewports
    views._gpu = Mock()
    views._gpu.close_view.side_effect = RuntimeError("GPU close failed")
    views._media = Mock()
    publisher = views._slot(0).publisher
    publisher.stop = Mock()
    with pytest.raises(ExceptionGroup):
        views.remove_view(0)
    views._media.close_view.assert_called_once_with(0)
    publisher.stop.assert_called_once()


@pytest.mark.parametrize("renderer", ["lite.gl", "full.rtx"])
@pytest.mark.parametrize("presentation", ["auto", "gpu", "http", "webrtc"])
@pytest.mark.parametrize("codec", ["jpeg", "png"])
def test_presentation_offers(renderer: str, presentation: str, codec: str, monkeypatch: pytest.MonkeyPatch) -> None:
    """Offer remote-only video in auto mode while preserving explicit modes and PNG.

    Args:
        renderer: Renderer backend name.
        presentation: Requested transport policy.
        codec: Image codec for the fallback stream.
        monkeypatch: Test patch fixture.
    """
    import isaacsim.application.host.impl.presentation as media

    presenter = Mock()
    monkeypatch.setattr(media, "WebRtcPresenter", presenter)
    views = ViewportSet(
        FakeHost(),
        FakeStage(),
        StreamRegistry(),
        [],
        factory=viewport_spec,
        renderer_name=renderer,
        presentation=presentation,
        encoder=FrameEncoder(codec),
    )
    try:
        views.allocate_view("client")
        views.set_demand(0, "pane", True)
        video = presentation == "webrtc" or (presentation == "auto" and codec != "png")
        assert presenter.called == video
        assert views.native_textures == (sys.platform == "linux" and presentation in {"auto", "gpu"} and codec != "png")
        assert views.presentations() == (
            ({"index": 0, "codecs": ["h264", "vp8"], "encoder": "auto", "remote_only": presentation == "auto"},)
            if video
            else ()
        )
    finally:
        views.stop()


@pytest.mark.parametrize("error", [ImportError, OSError])
def test_auto_without_video_provider(error: type[Exception], monkeypatch: pytest.MonkeyPatch) -> None:
    """Keep image fallback available when the optional video provider cannot load.

    Args:
        error: Failure raised when loading the native video provider.
        monkeypatch: Test patch fixture.
    """
    import isaacsim.application.host.impl.presentation as media

    monkeypatch.setattr(media, "WebRtcPresenter", Mock(side_effect=error("Video unavailable")))
    for mode in ("auto", "webrtc"):
        if mode == "webrtc":
            with pytest.raises(error, match="Video unavailable"):
                ViewportSet(FakeHost(), FakeStage(), StreamRegistry(), [], factory=viewport_spec, presentation=mode)
        else:
            views = ViewportSet(FakeHost(), FakeStage(), StreamRegistry(), [], factory=viewport_spec, presentation=mode)
            try:
                assert views.presentations() == ()
            finally:
                views.stop()


def test_custom_camera_paths_preserve_authored_camera_choices() -> None:
    """Private cameras are hidden by ownership, without hiding their authored siblings."""
    host, stage = FakeHost(), FakeStage()
    owned = "/World/Viewer/Camera"
    authored = "/World/Rig/Camera"
    template = "/World/Templates/Camera"
    sibling = "/World/TemplatesOther/Camera"
    stage.cameras = [owned, authored, template, sibling]
    views = ViewportSet(
        host,
        stage,
        StreamRegistry(),
        [],
        factory=lambda index: ViewportSpec(index=index, product=f"/Render/{index}", camera=owned),
        private_camera_roots=("/World/Templates",),
    )
    try:
        views.allocate_view("client")
        assert views.states()[0]["cameras"]["available"] == [authored, sibling]
        camera = views._slots[0].camera
        camera.apply({"bind": authored})
        with pytest.raises(ValueError, match="Another viewport owns"):
            camera.apply({"bind": template})
    finally:
        views.stop()


def test_output_constructor_failure_does_not_hide_other_products(
    camera_outputs: tuple,
) -> None:
    """A real context StatusError from one factory remains local to its dropdown entry."""
    from isaacsim.context.usd import Backend, make_usd_context

    views, host, _, _ = camera_outputs
    factory = host.world.renderer_output
    context = make_usd_context(Backend.OVSTAGE)
    context.create()

    def output(path: str, product: str) -> object:
        if product == "/Sensors/Main":
            context.read("/Missing", "sourceName")
        return factory(path, product=product)

    host.world.renderer_output = output
    try:
        with pytest.raises(StatusError):
            output("/Vars/Color", "/Sensors/Main")
        entries = views.render_vars(0)["vars"]
        assert all(not entry["selectable"] for entry in entries if entry["product"] == "/Sensors/Main")
        assert any(entry["selectable"] for entry in entries if entry["product"] == "/Sensors/Second")
    finally:
        host.world.renderer_output = factory
        context.close()


def test_removal_stops_the_publisher_before_retiring_outputs(viewports: tuple) -> None:
    """Stop a pane's publisher before its world outputs are released, so none is re-created for the product."""
    views, host, _, _ = viewports
    publisher = views._slot(0).publisher
    stopped_at_removal = []
    host.world.remove_viewport = lambda spec: stopped_at_removal.append(publisher._stop.is_set())
    views.remove_view(0)
    assert stopped_at_removal == [True]
    views.remove_view(0)  # Removing again is a no-op.
    assert stopped_at_removal == [True]


def test_publisher_waits_for_an_output_that_is_still_being_registered(viewports: tuple) -> None:
    """Treat a missing output as no frame yet, while still surfacing other output failures."""
    views, host, _, streams = viewports
    host.world.frames_stepped = 1
    stream = StreamId(viewport_spec(0).product, "LdrColor")
    publisher = views._slots[0].publisher  # noqa: SLF001 - one publish, without the thread

    def missing(path: str, product: str) -> None:
        raise StatusError("RenderVar does not exist yet", StatusCode.NOT_FOUND)

    host.world.renderer_output = missing
    publisher._publish_newest(stream)  # noqa: SLF001
    assert streams.latest(stream) is None

    def broken(path: str, product: str) -> None:
        raise StatusError("renderer failed", StatusCode.INTERNAL_ERROR)

    host.world.renderer_output = broken
    with pytest.raises(StatusError):
        publisher._publish_newest(stream)  # noqa: SLF001


def test_native_consumer_authorization_preserves_output_configuration(viewports: tuple) -> None:
    """Reject other owners and authored outputs without reaching into the renderer.

    Args:
        viewports: Viewport set and host test doubles.
    """
    views, host, _, _ = viewports
    views.assign_view(0, "owner")
    views.authorize_gpu("owner", 0)
    with pytest.raises(ValueError, match="another session"):
        views.authorize_gpu("other", 0)
    slot = views._slots[0]
    slot.product = "/Render/Authored"
    with pytest.raises(ValueError, match="HTTP previews"):
        views.authorize_gpu("owner", 0)
    host.world.renderer_output = Mock()
    assert views.read_frame(0) is None
    host.world.renderer_output.assert_not_called()


@pytest.fixture
def ticking(viewports: tuple) -> tuple:
    """Let the publisher thread spin quickly, counting its wake-ups.

    Args:
        viewports: Allocated viewport fixture.

    Returns:
        Viewports, host, streams and the list of wake-ups.
    """
    views, host, _, streams = viewports
    ticks: list[int] = []

    def wait_for_progress(steps: int, timeout_s: float) -> Progress:
        ticks.append(1)
        time.sleep(0.001)
        return host.progress

    host.wait_for_progress = wait_for_progress
    return views, host, streams, ticks


def test_publisher_thread_encodes_a_watched_stream_and_survives_failures(
    ticking: tuple,
) -> None:
    """Publish when watched, count a failing renderer read without dying, and recover afterwards."""
    views, host, streams, _ = ticking
    publisher = views._slot(0).publisher  # noqa: SLF001
    streams.note_demand(STREAM)
    host.world.frames_stepped = 1
    host.world.renderer_output = Mock(side_effect=RuntimeError("renderer exploded"))
    publisher.start()
    wait_until(lambda: publisher.failed >= 1, "a failed publication")
    assert publisher.last_error == "RuntimeError: renderer exploded"
    assert publisher.completed == 0 and publisher.alive
    serve_frames(host)
    wait_until(lambda: publisher.completed >= 1, "a published frame")
    assert streams.latest(STREAM).encoding == "png" and publisher.last_error is None


def test_publisher_thread_ignores_a_world_that_is_reloading(ticking: tuple) -> None:
    """A reload is not a failure: the publisher keeps polling without counting an error."""
    views, host, _, ticks = ticking
    publisher = views._slot(0).publisher  # noqa: SLF001
    attempts: list[bool] = []

    def reloading(*, wait: bool = True) -> Any:
        attempts.append(wait)
        raise ReloadingError("rebuilding")

    host.reading = reloading
    publisher.start()
    wait_until(lambda: len(attempts) >= 3, "repeated attempts during the reload")
    assert not any(attempts)
    assert (publisher.failed, publisher.completed, publisher.last_error) == (0, 0, None)


def test_publisher_thread_skips_panes_without_a_stream(ticking: tuple) -> None:
    """A hidden pane has no stream, so its publisher never reads the renderer."""
    views, host, _, ticks = ticking
    host.world.renderer_output = Mock()
    publisher = views._slot(1).publisher  # noqa: SLF001
    publisher.start()
    first = len(ticks)
    wait_until(lambda: len(ticks) >= first + 3, "publisher wake-ups")
    host.world.renderer_output.assert_not_called()
    assert publisher.completed == 0


def test_publisher_thread_idles_once_nobody_watches(ticking: tuple, monkeypatch: pytest.MonkeyPatch) -> None:
    """After its first frame an unwatched stream is not read again, and the skips are counted."""
    views, host, streams, _ = ticking
    reads: list[int] = []
    serve_frames(host, reads)
    watched = [True]
    monkeypatch.setattr(streams, "wanted", lambda stream: watched[0])
    publisher = views._slot(0).publisher  # noqa: SLF001
    publisher.start()
    wait_until(lambda: publisher.completed >= 1, "the first frame")
    watched[0] = False
    host.progress = Progress(1, 5, 5, 5)
    wait_until(lambda: publisher.idle_skipped >= 1, "an idle skip")
    assert len(reads) == 1


def test_publisher_thread_honors_the_requested_interval(ticking: tuple, monkeypatch: pytest.MonkeyPatch) -> None:
    """A rate-limited subscriber gets no further reads before its interval has elapsed."""
    views, host, streams, ticks = ticking
    reads: list[int] = []
    serve_frames(host, reads)
    monkeypatch.setattr(streams, "wanted", lambda stream: True)
    monkeypatch.setattr(streams, "publish_interval", lambda stream: 3600.0)
    publisher = views._slot(0).publisher  # noqa: SLF001
    publisher.start()
    wait_until(lambda: publisher.completed >= 1, "the first frame")
    host.progress = Progress(1, 9, 9, 9)
    first = len(ticks)
    wait_until(lambda: len(ticks) >= first + 5, "publisher wake-ups")
    assert len(reads) == 1 and publisher.completed == 1


def test_publication_waits_for_the_first_simulated_frame(
    viewports: tuple,
) -> None:
    """The renderer's initial frame predates the captured edits, so it is not published."""
    views, host, _, streams = viewports
    host.world.frames_stepped = 0
    host.world.renderer_output = Mock()
    views._slot(0).publisher._publish_newest(STREAM)  # noqa: SLF001
    host.world.renderer_output.assert_not_called()
    assert streams.latest(STREAM) is None


def test_publication_ignores_an_output_without_pixels(
    viewports: tuple,
) -> None:
    """An output that has produced nothing yet publishes nothing."""
    views, host, _, streams = viewports
    host.world.frames_stepped = 1
    host.world.renderer_output = lambda path, product: RendererOutput(lambda: None)
    views._slot(0).publisher._publish_newest(STREAM)  # noqa: SLF001
    assert streams.latest(STREAM) is None


def test_publication_retries_later_while_steps_keep_completing(
    viewports: tuple,
) -> None:
    """A frame that cannot be matched to one step is dropped instead of being mislabelled."""
    views, host, _, streams = viewports
    host.world.frames_stepped = 1
    reads: list[int] = []

    def read() -> ViewportFrame:
        reads.append(1)
        host.progress = Progress(1, 1 + len(reads), 10 * len(reads), 10 * len(reads))
        return ViewportFrame(np.zeros((2, 2, 4), np.uint8), len(reads))

    host.world.renderer_output = lambda path, product: RendererOutput(read)
    views._slot(0).publisher._publish_newest(STREAM)  # noqa: SLF001
    assert len(reads) == 3 and streams.latest(STREAM) is None


def test_publication_is_dropped_for_a_stream_the_pane_no_longer_shows(
    viewports: tuple,
) -> None:
    """A capture for another output of the pane is not published under the pane's stream."""
    views, host, _, streams = viewports
    serve_frames(host)
    other = StreamId(viewport_spec(0).product, "Albedo")
    streams.register(other)
    views._slot(0).publisher._publish_newest(other)  # noqa: SLF001
    assert streams.latest(other) is None and streams.latest(STREAM) is None


def test_unchanged_capture_is_not_encoded_again_after_a_step(
    viewports: tuple,
) -> None:
    """A step that leaves the capture identical only advances the publisher's step cursor."""
    views, host, _, streams = viewports
    serve_frames(host)
    host.world.renderer_output = lambda path, product: RendererOutput(
        lambda: ViewportFrame(np.zeros((2, 2, 4), np.uint8), 1)
    )
    publisher = views._slot(0).publisher  # noqa: SLF001
    publisher._publish_newest(STREAM)  # noqa: SLF001
    assert publisher.completed == 1
    host.progress = Progress(1, 2, 1, 1)
    assert not publisher.current
    publisher._publish_newest(STREAM)  # noqa: SLF001
    assert publisher.completed == 1 and publisher.current
    assert streams.latest(STREAM).frame_id == 0


def test_publication_is_dropped_when_the_pane_changes_output_while_encoding(
    viewports: tuple,
) -> None:
    """An image encoded for a stream the pane has just left is discarded."""
    views, host, _, streams = viewports
    serve_frames(host)
    slot = views._slot(0)  # noqa: SLF001

    class SwitchingEncoder:
        encoding = "png"

        def encode(self, pixels: Any) -> tuple[bytes, str]:
            slot.render_var = "Albedo"
            return b"late", "png"

    publisher = slot.publisher
    publisher._encoder = SwitchingEncoder()  # noqa: SLF001
    publisher._publish_newest(STREAM)  # noqa: SLF001
    assert streams.latest(STREAM) is None and publisher.completed == 0
