# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Two clients must never share mutable presentation state or renderer demand."""

import threading
import time
from collections.abc import Iterator
from concurrent.futures import Future
from contextlib import contextmanager
from types import SimpleNamespace
from typing import Any
from unittest.mock import Mock

import pytest
from fakes import FakeHost, FakeStage, route_request, set_default_renderer
from isaacsim.application.host.impl.client_viewports import ClientViewports
from isaacsim.application.host.impl.renderer_adapter import RendererViewportAdapter
from isaacsim.application.host.impl.session import Capabilities, SessionRegistry
from isaacsim.application.host.impl.streams import StreamRegistry
from isaacsim.application.host.impl.transport import ReloadingError, Router, ServiceError
from isaacsim.application.host.impl.viewports import ViewportSet, ViewportSpec
from isaacsim.viewports.manager import ViewportManager
from isaacsim.viewports.presentation import FrameEncoder


@pytest.fixture
def clients() -> Iterator[SimpleNamespace]:
    """Connect two sessions, then explicitly open two panes for each.

    Yields:
        Host, source manager, session registry, and ownership boundary.
    """
    host, stage = FakeHost(), FakeStage()
    set_default_renderer(
        host.world, participant=SimpleNamespace(supports_selection_outline=True, set_selection_outline=Mock())
    )
    host.world.gizmo_capture = SimpleNamespace(select=Mock())

    def create(spec: ViewportSpec) -> Future:
        done = Future()
        done.set_result(None)
        return done

    host.world.create_viewport = create
    host.world.remove_viewport = Mock()
    views = ViewportSet(
        host,
        stage,
        StreamRegistry(),
        [],
        encoder=FrameEncoder("png"),
        factory=lambda i: ViewportSpec(index=i, product=f"/Render/Viewport_{i}", camera=f"/ViewerCameras/Camera_{i}"),
    )
    manager = ViewportManager()
    pool = ClientViewports(views, manager)
    registry = SessionRegistry(Capabilities)
    a, b = registry.connect(), registry.connect()
    pool.attach(a)
    pool.attach(b)
    router = Router()
    pool.register_routes(router)
    assert views.allocated_count == 0
    for session in (a, b):
        pool.open(session, "full.rtx", f"{session.session_id}-first")
        pool.open(session, "full.rtx", f"{session.session_id}-second")
        views.set_demand(session.view_indices[0], "pane", True, owner=session.session_id)
    deadline = time.monotonic() + 5
    while not all(view["phase"] == "ready" for session in (a, b) for view in manager.states(owner=session.session_id)):
        assert time.monotonic() < deadline, "Viewport providers did not initialize"
        time.sleep(0.001)
    yield SimpleNamespace(
        pool=pool, host=host, stage=stage, views=views, manager=manager, registry=registry, a=a, b=b, router=router
    )
    manager.stop()
    views.stop()


def test_same_view_number_has_independent_camera_and_source(clients: SimpleNamespace) -> None:
    """Keep local viewport zero independent in both sessions.

    Args:
        clients: Two-client viewport fixture.
    """
    c = clients
    before = c.pool.states(c.b)[0]["cameras"]
    c.router.resolve("POST", "/viewport").handler(route_request(c.a, {"camera": "/World/Rig/Camera"}))
    assert c.pool.states(c.a)[0]["cameras"]["active"] == "/World/Rig/Camera"
    assert c.pool.states(c.b)[0]["cameras"] == before
    assert c.a.view_indices[0] != c.b.view_indices[0]
    assert [view["index"] for view in c.pool.states(c.b)] == [0, 1]
    assert c.pool.states(None) == []
    assert c.pool.streams(c.a).isdisjoint(c.pool.streams(c.b))
    with pytest.raises(ServiceError):
        c.pool.physical_view(c.a, 2)


def test_shared_highlight_unions_client_selections_without_sharing_gizmo_targets(clients: SimpleNamespace) -> None:
    """Share outlines while keeping selection and gizmo targets independent.

    Args:
        clients: Two-client viewport fixture.
    """
    c = clients
    select = c.router.resolve("POST", "/selection").handler
    result = select(route_request(c.a, {"paths": ["/World/A"]}))
    assert result == {"paths": ["/World/A"], "supported": True, "views": 2}
    select(route_request(c.b, {"paths": ["/World/B"]}))
    assert c.a.selection.paths == ["/World/A"]
    assert c.b.selection.paths == ["/World/B"]
    renderer = c.host.world.renderers[0].participant
    renderer.set_selection_outline.assert_called_with(["/World/A", "/World/B"])
    select(route_request(c.a, {"paths": []}))
    assert c.b.selection.paths == ["/World/B"]
    c.host.world.gizmo_capture.select.assert_called_with([], owner=c.a.session_id)
    renderer.set_selection_outline.assert_called_with(["/World/B"])
    select(route_request(c.a, {"paths": ["/World/B"]}))
    c.registry.close(c.b.session_id)
    c.pool.release(c.b)
    renderer.set_selection_outline.assert_called_with(["/World/B"])
    select(route_request(c.a, {"paths": []}))
    renderer.set_selection_outline.assert_called_with([])


def test_media_rejects_another_clients_stream_and_released_session(clients: SimpleNamespace) -> None:
    """Reject foreign media and disconnected requests.

    Args:
        clients: Two-client viewport fixture.
    """
    c = clients
    foreign = str(next(iter(c.pool.streams(c.b))))
    with pytest.raises(ServiceError, match="not bound"):
        c.router.resolve("GET", "/frame").handler(route_request(c.a, params={"id": foreign}))
    c.registry.close(c.a.session_id)
    with pytest.raises(ServiceError, match="disconnected"):
        c.router.resolve("GET", "/viewport").handler(route_request(c.a))


def test_disconnect_releases_resources_and_ignores_late_provider_callbacks(clients: SimpleNamespace) -> None:
    """Reclaim resources without applying stale callbacks to the next owner.

    Args:
        clients: Two-client viewport fixture.
    """
    c = clients
    old = RendererViewportAdapter(c.views, 0, owner=c.a.session_id)
    c.router.resolve("POST", "/viewport").handler(route_request(c.a, {"camera": "/World/Rig/Camera"}))
    c.registry.close(c.a.session_id)
    c.pool.release(c.a)
    new = c.registry.connect()
    c.pool.attach(new)
    assert not new.view_indices
    c.pool.open(new, "full.rtx", "first")
    # New panes are visible by default; settle their own demand before testing stale callbacks. The manager pushes demand
    # to the provider on its own thread. It sets the phase "ready" after its first push and never resets it on an
    # update, so "ready" may come from the open's visible push while the update's hidden push is still pending: read the
    # phase first, then a fresh state that shows the hidden push applied. The provider ignores sizes, so the slot's
    # size cannot tell the two pushes apart.
    c.manager.update("first", owner=new.session_id, visible=False, width=1280, height=720)

    def settled() -> bool:
        if c.manager.state("first", owner=new.session_id)["phase"] != "ready":
            return False
        return not c.pool.states(new)[0]["active"]

    deadline = time.monotonic() + 5
    while not settled():
        assert time.monotonic() < deadline, "The replacement viewport's provider did not take its hidden demand"
        time.sleep(0.001)
    assert new.view_indices[0] > c.b.view_indices[-1]
    assert c.pool.states(new)[0]["cameras"]["view"] == "perspective"
    assert not c.pool.states(new)[0]["active"]
    old.set_demand(visible=True, width=4000, height=3000)
    # A retired session's adapter cannot activate the pane that replaced it.
    assert not c.pool.states(new)[0]["active"]
    c.views.set_demand(new.view_indices[0], "new", True, owner=new.session_id)
    old.close()
    assert c.pool.states(new)[0]["viewport"] == {"width": 1280, "height": 720}
    assert c.pool.states(new)[0]["active"]
    assert c.pool.states(c.b)[0]["active"]


def test_reset_preserves_each_selection_but_new_scene_clears_them(clients: SimpleNamespace) -> None:
    """Preserve presentation on reset and invalidate it for a different scene.

    Args:
        clients: Two-client viewport fixture.
    """
    c = clients
    for session, path in ((c.a, "/World/A"), (c.b, "/World/B")):
        session.scene = c.host.world.scene
        session.selection.replace([path])
    c.pool.restore_selection(c.host.world, [c.a, c.b])
    assert c.a.selection.paths == ["/World/A"] and c.b.selection.paths == ["/World/B"]
    c.host.world.scene = "another.usda"
    c.pool.restore_selection(c.host.world, [c.a, c.b])
    assert not c.a.selection.paths and not c.b.selection.paths
    c.host.world.renderers[0].participant.set_selection_outline.assert_called_with([])


def test_expired_client_releases_viewports_during_world_replacement(clients: SimpleNamespace) -> None:
    """Reclaim idle UI state even while the simulation world is unavailable.

    Args:
        clients: Two-client viewport fixture.
    """
    c = clients
    c.a.last_seen -= 120
    expired = c.registry.expire()
    assert expired == [c.a] and not c.a.active and c.b.active

    @contextmanager
    def loading(*, wait: bool = True) -> Iterator[None]:
        raise ReloadingError("World is loading")
        yield

    c.host.reading = loading
    c.pool.release(c.a)
    replacement = c.registry.connect()
    c.pool.attach(replacement)
    assert replacement.view_indices == c.a.view_indices
    assert c.views.active_views() == c.b.view_indices


def test_two_perspective_panes_in_one_client_are_independent(clients: SimpleNamespace) -> None:
    """Opening the same renderer twice must allocate independent cameras and sizes.

    Args:
        clients: Two-client viewport fixture.
    """
    c = clients
    c.views.set_demand(c.a.view_indices[1], "pane", True, owner=c.a.session_id)
    camera = c.router.resolve("POST", "/viewport").handler
    camera(route_request(c.a, {"camera": None}, view=0))
    camera(route_request(c.a, {"camera": None}, view=1))
    before = c.pool.states(c.a)[1]
    camera(route_request(c.a, {"camera": "/World/Rig/Camera"}, view=0))
    assert c.pool.states(c.a)[1] == before
    assert c.pool.states(c.a)[0]["cameras"]["free"] != before["cameras"]["free"]
    physical = c.a.view_indices[0]
    c.pool.close(c.a, f"{c.a.session_id}-first")
    assert physical not in c.views._slots
    assert c.pool.states(c.a)[0] is None
    assert c.pool.states(c.a)[1] == before
    c.pool.open(c.a, "full.rtx", "third")
    assert c.a.view_indices[0] != physical
    assert c.pool.states(c.a)[0]["cameras"]["view"] == "perspective"


@pytest.mark.parametrize("reopen", [False, True])
def test_expiry_during_viewport_publication(clients: SimpleNamespace, reopen: bool) -> None:
    """Release only the expired camera when its subscription lapses during publication.

    Args:
        clients: Two-client viewport fixture.
        reopen: Reopen the same pane ID before its original creation finishes.
    """
    c = clients
    pending = Future()
    submitted = threading.Event()
    removed = threading.Event()

    def create(spec: ViewportSpec) -> Future:
        submitted.set()
        return pending

    original_create = c.host.world.create_viewport
    c.host.world.create_viewport = create
    c.host.world.remove_viewport.side_effect = lambda spec: removed.set()
    before = c.a.view_indices
    try:
        c.pool.open(c.a, "full.rtx", "waiting")
        assert submitted.wait(3)
        old = c.a.view_indices[-1]
        c.manager.expire(idle_seconds=0)
        if reopen:
            c.host.world.create_viewport = original_create
            c.pool.open(c.a, "full.rtx", "waiting")
    finally:
        pending.set_result(None)
    assert removed.wait(3)
    if reopen:
        deadline = time.monotonic() + 5
        while c.manager.state("waiting", owner=c.a.session_id)["phase"] != "ready":
            assert time.monotonic() < deadline
            time.sleep(0.001)
        # Join the original provider too, so late cleanup cannot invalidate the assertions.
        c.manager.stop()
        assert c.manager.wait_stopped(5)
        assert c.a.view_indices[:-1] == before
        assert c.a.view_indices[-1] > old
    else:
        assert c.a.view_indices == before
        assert (c.a.session_id, "waiting") not in c.pool._panes
    c.host.world.remove_viewport.assert_called_once()
    assert c.host.world.remove_viewport.call_args.args[0].index == old


def test_disconnect_reclaims_panes_already_expired_by_manager(clients: SimpleNamespace) -> None:
    """Release viewport allocations even if the subscription lease expired first.

    Args:
        clients: Two-client viewport fixture.
    """
    c = clients
    retired = c.a.view_indices
    c.manager.expire(idle_seconds=0)
    c.registry.close(c.a.session_id)
    c.pool.release(c.a)
    assert not c.a.view_indices
    assert all(index not in c.views._slots for index in retired)
    assert all(owner != c.a.session_id for owner, _ in c.pool._panes)


def test_connections_and_open_panes_have_no_reserved_bank_limit(clients: SimpleNamespace) -> None:
    """Extra connections allocate nothing; one client can open more than the old two panes.

    Args:
        clients: Two-client viewport fixture.
    """
    c = clients
    initial_count = c.views.allocated_count
    sessions = [c.registry.connect() for _ in range(17)]
    for session in sessions:
        c.pool.attach(session)
        assert session.view_indices == () and c.pool.states(session) == []
    assert c.views.allocated_count == initial_count
    for _ in range(5):
        c.pool.open(sessions[0], "full.rtx")
    states = c.pool.states(sessions[0])
    assert len(states) == 5 and c.views.allocated_count == initial_count + 5
    assert len({state["cameras"]["free"] for state in states}) == 5
    assert all(state["cameras"]["view"] == "perspective" for state in states)
    c.registry.close(sessions[0].session_id)
    c.pool.release(sessions[0])
    assert c.views.allocated_count == initial_count


@pytest.mark.parametrize("path", ["/presentation/close", "/presentation/stats", "/presentation/gpu/close"])
def test_token_routes_do_not_require_first_pane(clients: SimpleNamespace, path: str) -> None:
    """Route token requests after pane zero closes without bypassing presenter ownership checks.

    Args:
        clients: Connected client fixture.
        path: Token-authorized presentation endpoint.
    """
    c = clients
    c.pool.close(c.a, f"{c.a.session_id}-first")
    handler = Mock(return_value={"closed": True})
    route = SimpleNamespace(path=path, handler=handler)
    original = route_request(c.a, {"id": "owned-token"})
    assert c.pool._handler(route)(original) == {"closed": True}
    handler.assert_called_once_with(original)
    handler.side_effect = PermissionError("Presentation belongs to another session")
    with pytest.raises(PermissionError):
        c.pool._handler(route)(route_request(c.b, {"id": "owned-token"}))


def test_failed_pane_cleanup_still_releases_other_panes_and_selection(clients: SimpleNamespace) -> None:
    """Continue session cleanup after native removal fails for one pane.

    Args:
        clients: Connected client fixture.
    """
    c = clients
    c.a.selection.replace(["/World/A"])
    c.pool._apply_selection(c.a)
    physical = c.a.view_indices
    publishers = [c.views._slot(index).publisher for index in physical]
    for publisher in publishers:
        publisher.stop = Mock()
    c.host.world.remove_viewport = Mock(side_effect=[RuntimeError("Native removal failed"), None])
    c.pool.release(c.a)
    assert c.a.view_indices == ()
    assert c.a.selection.paths == []
    assert c.a.session_id not in c.pool._selections
    assert c.views.allocated_count == 2  # The other client's panes survive.
    assert c.host.world.remove_viewport.call_count == 2
    for publisher in publishers:
        publisher.stop.assert_called_once()
    assert c.manager.states(owner=c.a.session_id) == []


@pytest.mark.parametrize("route", ["frame", "pick", "managed-pick"])
@pytest.mark.parametrize("during_wait", ["reset", "close", "disconnect"])
def test_waiting_requests_allow_reset_and_reject_released_panes(
    clients: SimpleNamespace, monkeypatch: pytest.MonkeyPatch, route: str, during_wait: str
) -> None:
    """Let reset and cleanup advance while frames or picks wait for simulation progress.

    Args:
        clients: Connected client fixture.
        monkeypatch: Scoped provider overrides.
        route: Blocking frame or picking endpoint.
        during_wait: Lifecycle operation performed before the provider returns.
    """
    from concurrent.futures import ThreadPoolExecutor

    from isaacsim.application.host.impl.viewport_routes import ViewportRoutes

    c = clients
    entered, produced = threading.Event(), threading.Event()

    def wait_for_result(*args: Any, **kwargs: Any) -> Any:
        entered.set()
        assert produced.wait(5), "Test did not release the waiting provider"
        return None if route == "frame" else {"hits": []}

    if route == "frame":
        stream = str(c.views._slot(c.a.view_indices[0]).stream_id)
        monkeypatch.setattr(c.views._streams, "latest", wait_for_result)
        handler = c.router.resolve("GET", "/frame").handler
        req = route_request(c.a, params={"id": stream, "newer_than": "1", "timeout_s": "30"})
    else:
        set_default_renderer(c.host.world, picker=SimpleNamespace(capabilities={"point": True}, pick=wait_for_result))
        req = route_request(c.a, {"x": 0.5, "y": 0.5})
        handler = c.router.resolve("POST", "/pick").handler
        if route == "managed-pick":
            handler = ViewportRoutes(c.manager, c.pool)._change_route
            req = route_request(c.a, {"id": f"{c.a.session_id}-first", "request": {"x": 0.5, "y": 0.5}})
            req.path = "/managed-viewports/pick"

    def advance_lifecycle() -> None:
        if during_wait == "reset":
            c.pool.restore_selection(c.host.world, [c.a])
        elif during_wait == "close":
            c.pool.close(c.a, f"{c.a.session_id}-first")
        else:
            c.registry.close(c.a.session_id)
            c.pool.release(c.a)

    with ThreadPoolExecutor(max_workers=2) as workers:
        waiting = workers.submit(handler, req)
        try:
            assert entered.wait(2), "Request did not reach the blocking provider"
            lifecycle = workers.submit(advance_lifecycle)
            lifecycle.result(timeout=2)
        finally:
            produced.set()
        if during_wait == "reset":
            waiting.result(timeout=2)
        else:
            with pytest.raises(ServiceError):
                waiting.result(timeout=2)


def test_non_renderer_sources_open_through_the_shared_manager(clients: SimpleNamespace) -> None:
    """External sources bypass renderer allocation and are owned by the opening session."""
    c = clients
    manager = Mock()
    manager.open.return_value = {"id": "external-pane"}
    pool = ClientViewports(c.views, manager)
    before = c.views.allocated_count
    assert pool.open(c.a, "visualizer:debug", "external-pane") == {"id": "external-pane"}
    manager.open.assert_called_once_with("visualizer:debug", owner=c.a.session_id, viewport_id="external-pane")
    manager.register.assert_not_called()
    assert c.views.allocated_count == before


def test_reopening_a_pane_is_idempotent(clients: SimpleNamespace) -> None:
    """Opening an existing pane identifier returns its state without allocating another view."""
    c = clients
    pane_id = f"{c.a.session_id}-first"
    indices, count = c.a.view_indices, c.views.allocated_count
    again = c.pool.open(c.a, "full.rtx", pane_id)
    assert again["id"] == pane_id
    assert again["presentation"]["view"] == 0
    assert c.a.view_indices == indices and c.views.allocated_count == count


def test_pane_source_connects_a_prepared_adapter_owned_by_the_session(clients: SimpleNamespace) -> None:
    """The registered source prepares its private view and returns an owner-scoped renderer adapter."""
    c = clients
    manager = Mock()
    manager.open.return_value = {"id": "late"}
    pool = ClientViewports(c.views, manager)
    session = c.registry.connect()
    pool.attach(session)
    pool.open(session, "full.rtx", "late")
    source = manager.register.call_args.args[0]
    assert source.source_id == f"full.rtx:{session.session_id}:late"
    assert source.provider == "full.rtx" and source.clock == "simulation"
    prepared = Mock()
    c.views.prepare_view = prepared
    adapter = source.connect()
    prepared.assert_called_once()
    assert prepared.call_args.args == (session.view_indices[0],)
    assert prepared.call_args.kwargs["subscribed"]()
    manager.has_subscription.assert_called_with("late", owner=session.session_id, source_id=source.source_id)
    manager.state.assert_not_called()
    assert isinstance(adapter, RendererViewportAdapter)
    pool.close(session, "late")


def test_failed_open_releases_the_allocated_view_and_source(clients: SimpleNamespace) -> None:
    """A manager failure after registration rolls back the local slot, source, and physical view."""
    c = clients
    manager = Mock()
    manager.open.side_effect = RuntimeError("Provider failed")
    pool = ClientViewports(c.views, manager)
    session = c.registry.connect()
    pool.attach(session)
    before = c.views.allocated_count
    with pytest.raises(RuntimeError, match="Provider failed"):
        pool.open(session, "full.rtx", "broken")
    assert session.view_indices == () and pool._panes == {}
    assert c.views.allocated_count == before
    manager.unregister.assert_called_once_with(f"full.rtx:{session.session_id}:broken")


def test_closing_an_unknown_pane_leaves_allocations_untouched(clients: SimpleNamespace) -> None:
    """Retiring a pane that was never allocated or already retired is a no-op."""
    c = clients
    indices, count = c.a.view_indices, c.views.allocated_count
    c.pool._retire(c.a, "never-opened")
    assert c.a.view_indices == indices and c.views.allocated_count == count


def test_presenter_cleanup_failures_do_not_stop_release(clients: SimpleNamespace, monkeypatch: Any) -> None:
    """Every presenter is asked to close the owner even when an earlier presenter fails."""
    c = clients
    logger = Mock()
    monkeypatch.setattr("isaacsim.application.host.impl.client_viewports._LOGGER", logger)
    gpu = Mock(close_owner=Mock(side_effect=RuntimeError("GPU close failed")))
    media = Mock()
    monkeypatch.setattr(c.views, "_gpu", gpu)
    monkeypatch.setattr(c.views, "_media", media)
    c.pool.release(c.a)
    gpu.close_owner.assert_called_once_with(c.a.session_id)
    media.close_owner.assert_called_once_with(c.a.session_id)
    assert c.a.view_indices == ()
    message = logger.error.call_args.args[0]
    assert "presentation cleanup failed" in message and "GPU close failed" in message


def test_physical_view_rejects_disconnected_session_and_closed_panes(clients: SimpleNamespace) -> None:
    """Local indices resolve only for active sessions and only to open panes."""
    c = clients
    assert c.pool.physical_view(c.a, 1) == c.a.view_indices[1]
    c.pool.close(c.a, f"{c.a.session_id}-first")
    with pytest.raises(ServiceError, match="No client viewport 0") as closed:
        c.pool.physical_view(c.a, 0)
    assert closed.value.code == "unknown_view"
    c.registry.close(c.a.session_id)
    with pytest.raises(ServiceError, match="disconnected") as inactive:
        c.pool.physical_view(c.a, 1)
    assert inactive.value.code == "unknown_session"


def test_pane_translates_renderer_view_and_hides_internal_source(clients: SimpleNamespace) -> None:
    """Managed descriptors expose the client-local view number and the public renderer name."""
    c = clients
    physical = c.b.view_indices[1]
    state = {
        "id": "x",
        "source": f"full.rtx:{c.b.session_id}:x",
        "presentation": {"type": "renderer", "view": physical},
    }
    translated = c.pool.pane(c.b, state)
    assert translated["presentation"] == {"type": "renderer", "view": 1}
    assert translated["source"] == "full.rtx"
    assert state["presentation"]["view"] == physical  # The managed descriptor is not mutated.
    external = {"id": "y", "source": "visualizer:debug", "presentation": {"type": "embedded"}}
    assert c.pool.pane(c.b, external) == external


def test_restore_selection_skips_disconnected_sessions(clients: SimpleNamespace) -> None:
    """A reset does not reapply selection for a session that has already disconnected."""
    c = clients
    c.a.selection.replace(["/World/A"])
    c.registry.close(c.a.session_id)
    c.host.world.gizmo_capture.select.reset_mock()
    c.pool.restore_selection(c.host.world, [c.a])
    c.host.world.gizmo_capture.select.assert_not_called()
    assert c.a.selection.paths == ["/World/A"]


@pytest.mark.parametrize("paths", ["/World/A", ["relative/path"], 5], ids=["string", "relative", "scalar"])
def test_selection_route_rejects_malformed_paths(clients: SimpleNamespace, paths: Any) -> None:
    """Invalid selections are bad requests and leave the stored selection unchanged."""
    c = clients
    c.a.selection.replace(["/World/Keep"])
    with pytest.raises(ServiceError) as info:
        c.router.resolve("POST", "/selection").handler(route_request(c.a, {"paths": paths}))
    assert (info.value.status, info.value.code) == (400, "bad_selection")
    assert c.a.selection.paths == ["/World/Keep"]


def test_streams_route_lists_only_the_callers_streams(clients: SimpleNamespace) -> None:
    """The streams listing and counters are restricted to outputs bound to the calling session."""
    c = clients
    own, foreign = c.pool.streams(c.a), c.pool.streams(c.b)
    result = c.router.resolve("GET", "/streams").handler(route_request(c.a))
    assert result["streams"] == sorted(map(str, own))
    assert set(result["stats"]) <= set(map(str, own))
    assert set(result["stats"]).isdisjoint(map(str, foreign))


def test_stream_stats_filter_foreign_and_missing_sessions(clients: SimpleNamespace, monkeypatch: Any) -> None:
    """Frame counters for streams the caller does not own are never reported."""
    c = clients
    own = sorted(map(str, c.pool.streams(c.a)))
    stats = {**{stream: {"frames": 1} for stream in own}, "foreign": {"frames": 9}}
    monkeypatch.setattr(c.views._streams, "stats", lambda: stats)
    assert c.pool.stream_stats(c.a) == {stream: {"frames": 1} for stream in own}
    assert c.pool.stream_stats(None) == {}


def test_streaming_response_rechecks_ownership_while_writing(clients: SimpleNamespace) -> None:
    """Streaming handlers receive the physical view and a check that fails once the session disconnects."""
    from isaacsim.application.host.impl.transport import StreamResponse

    c = clients
    stream = str(next(iter(c.pool.streams(c.a))))
    seen: list[Any] = []
    route = SimpleNamespace(path="/other-stream", handler=lambda scoped: StreamResponse(seen.append))
    handler = c.pool._handler(route)
    response = handler(route_request(c.a, view=1, params={"id": stream}))
    assert isinstance(response, StreamResponse)
    raw = route_request(c.a, params={"id": stream})
    response.write(raw)
    scoped = seen[0]
    assert scoped.view() == c.a.view_indices[1]
    assert scoped.param("id") == stream  # Other attributes pass through to the transport request.
    scoped.check_stream()
    c.registry.close(c.a.session_id)
    with pytest.raises(ServiceError, match="not bound") as info:
        scoped.check_stream()
    assert info.value.code == "unknown_stream"


@pytest.mark.parametrize("dynamic", [True, False])
def test_sources_advertise_factory_only_when_views_are_dynamic(
    clients: SimpleNamespace, monkeypatch: Any, dynamic: bool
) -> None:
    """Per-pane renderer sources are hidden; one factory is advertised only if panes can be created."""
    c = clients
    monkeypatch.setattr(type(c.views), "supports_dynamic_views", property(lambda self: dynamic))
    sources = c.pool.sources()
    assert not any(entry["id"].startswith("full.rtx:") for entry in sources)
    factories = [entry for entry in sources if entry["id"] == "full.rtx"]
    if dynamic:
        assert factories == [
            {
                "id": "full.rtx",
                "label": "Viewport",
                "provider": "full.rtx",
                "capabilities": ["camera", "picking", "render-vars"],
                "clock": "simulation",
            }
        ]
    else:
        assert factories == []


def test_spectator_write_lookup_is_owned_and_expires_with_the_pane(clients: SimpleNamespace) -> None:
    c = clients
    path = c.views._slot(c.a.view_indices[0]).camera.free_camera
    assert c.views.spectator_camera(c.a.session_id, path) is not None
    assert c.views.spectator_camera(c.b.session_id, path) is None
    c.pool.close(c.a, f"{c.a.session_id}-first")
    assert c.views.spectator_camera(c.a.session_id, path) is None
