# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Viewport and visualizer routes: dispatch, ownership scoping, and error mapping, over mock managers and real HTTP."""

from __future__ import annotations

import http.client
import json
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from http import HTTPStatus
from types import SimpleNamespace
from typing import Any
from unittest.mock import MagicMock, Mock

import pytest
from isaacsim.application.host.impl.application_host import ApplicationHost
from isaacsim.application.host.impl.picking import PickSupersededError
from isaacsim.application.host.impl.renderer_adapter import RendererViewportAdapter
from isaacsim.application.host.impl.session import Capabilities, SessionRegistry
from isaacsim.application.host.impl.transport import Access, HttpServer, Router, ServiceError
from isaacsim.application.host.impl.viewport_routes import ViewportRoutes, VisualizerRoutes
from isaacsim.viewports.manager import ViewportManager, ViewportSource
from isaacsim.viewports.visualizers import VisualizerManager


def make_session(active: bool = True) -> SimpleNamespace:
    """Construct a session double with the lock and identity the routes use."""
    return SimpleNamespace(session_id="owner", lock=threading.RLock(), active=active)


def make_request(
    action: str, body: dict[str, Any] | None = None, *, session: Any = None, prefix: str = "/managed-viewports"
) -> SimpleNamespace:
    """Construct a request double for a change route."""
    return SimpleNamespace(
        path=f"{prefix}/{action}",
        session=session or make_session(),
        json=lambda: body or {},
        param=lambda key, default=None: "scene" if key == "name" else default,
    )


def test_registered_routes_declare_their_access_levels() -> None:
    """Source discovery is public, viewport and visualizer reads need a session, and visualizer edits need authoring."""
    router = Router()
    ViewportRoutes(Mock()).register_routes(router)
    VisualizerRoutes(Mock()).register_routes(router)
    access = {(route.method, route.path): route.access for route in router.routes()}
    assert access[("GET", "/viewport-sources")] is Access.PUBLIC
    assert access[("GET", "/managed-viewports")] is Access.SESSION
    assert access[("POST", "/managed-viewports/pick")] is Access.SESSION
    assert access[("GET", "/visualizer")] is Access.SESSION
    assert access[("POST", "/visualizer/put")] is Access.AUTHOR


@pytest.mark.parametrize("use_clients", [False, True], ids=["manager", "clients"])
def test_source_discovery_prefers_client_sources(use_clients: bool) -> None:
    """Discovery lists the client-aware sources when a client pool exists."""
    manager = Mock(sources=Mock(return_value=["manager"]))
    clients = Mock(sources=Mock(return_value=["clients"])) if use_clients else None
    router = Router()
    ViewportRoutes(manager, clients).register_routes(router)
    result = router.resolve("GET", "/viewport-sources").handler(make_request("x"))
    assert result == {"sources": ["clients" if use_clients else "manager"]}


def test_list_rejects_disconnected_session() -> None:
    """Listing owned viewports fails once the session has disconnected."""
    routes = ViewportRoutes(Mock())
    with pytest.raises(ServiceError, match="disconnected") as info:
        routes._list_route(make_request("", session=make_session(active=False)))
    assert info.value.status == HTTPStatus.UNAUTHORIZED


def test_list_translates_and_describes_only_owned_panes() -> None:
    """Owned panes are translated to client-local indices, then described for frame delivery."""
    manager = Mock(states=Mock(return_value=[{"id": "a"}, {"id": "b"}]))
    clients = Mock(pane=Mock(side_effect=lambda session, state: {**state, "local": True}))
    frames = Mock(describe=Mock(side_effect=lambda session, pane: {**pane, "described": True}))
    routes = ViewportRoutes(manager, clients, frames=frames)
    request = make_request("")
    result = routes._list_route(request)
    manager.states.assert_called_once_with(owner="owner")
    assert result == {
        "viewports": [{"id": pane, "local": True, "described": True} for pane in ("a", "b")],
    }


def test_list_without_clients_or_frames_returns_manager_states() -> None:
    """A bare manager's states are returned unchanged."""
    routes = ViewportRoutes(Mock(states=Mock(return_value=[{"id": "a"}])))
    assert routes._list_route(make_request("")) == {"viewports": [{"id": "a"}]}


def test_open_and_close_use_client_pool_when_present() -> None:
    """Opening and closing go through the client pool so local indices stay private."""
    manager, clients = Mock(), Mock()
    clients.open.return_value = {"id": "pane"}
    routes = ViewportRoutes(manager, clients)
    request = make_request("open", {"source": "full.rtx", "id": "pane"})
    assert routes._change_route(request) == {"id": "pane"}
    clients.open.assert_called_once_with(request.session, "full.rtx", "pane")
    assert routes._change_route(make_request("close", {"id": "pane"}, session=request.session)) == {"closed": True}
    clients.close.assert_called_once_with(request.session, "pane")
    manager.open.assert_not_called()
    manager.close.assert_not_called()


def test_open_without_clients_uses_manager() -> None:
    """Without a client pool the manager opens the source for the session owner."""
    manager = Mock()
    manager.open.return_value = {"id": "pane"}
    result = ViewportRoutes(manager)._change_route(make_request("open", {"source": "external", "id": "pane"}))
    assert result == {"id": "pane"}
    manager.open.assert_called_once_with("external", owner="owner", viewport_id="pane")


def test_picking_capabilities_are_scoped_to_owner() -> None:
    """Picking capabilities are queried for the requesting owner only."""
    manager = Mock(picking_capabilities=Mock(return_value={"point": True}))
    result = ViewportRoutes(manager)._change_route(make_request("picking-capabilities", {"id": "pane"}))
    assert result == {"point": True}
    manager.picking_capabilities.assert_called_once_with("pane", owner="owner")


@pytest.mark.parametrize("use_clients", [False, True], ids=["manager", "clients"])
def test_update_returns_state_translated_for_the_client(use_clients: bool) -> None:
    """Updates forward visibility and size, and translate the state only for client pools."""
    manager = Mock(update=Mock(return_value={"id": "pane", "view": 7}))
    clients = Mock(pane=Mock(return_value={"id": "pane", "view": 0})) if use_clients else None
    body = {"id": "pane", "visible": True, "width": 640, "height": 480}
    result = ViewportRoutes(manager, clients)._change_route(make_request("update", body))
    manager.update.assert_called_once_with("pane", owner="owner", visible=True, width=640, height=480)
    assert result == {"id": "pane", "view": 0 if use_clients else 7}


@pytest.mark.parametrize(
    ("action", "body", "error", "status", "code"),
    [
        ("pick", {"id": "p", "request": {}}, PickSupersededError("newer"), HTTPStatus.CONFLICT, "pick_superseded"),
        ("pick", {"id": "p", "request": {}}, TimeoutError("late"), HTTPStatus.GATEWAY_TIMEOUT, "pick_timeout"),
        ("pick", {"id": "p", "request": {}}, PermissionError("not yours"), HTTPStatus.FORBIDDEN, "viewport_owner"),
        ("pick", {"id": "p", "request": {}}, ValueError("bad"), HTTPStatus.BAD_REQUEST, "bad_viewport"),
        ("close", {"id": "p"}, KeyError("p"), HTTPStatus.BAD_REQUEST, "bad_viewport"),
        ("update", {"id": "p"}, None, HTTPStatus.BAD_REQUEST, "bad_viewport"),
    ],
    ids=["superseded", "timeout", "permission", "value", "key", "missing-fields"],
)
def test_change_errors_map_to_http_statuses(
    action: str, body: dict[str, Any], error: Exception | None, status: HTTPStatus, code: str
) -> None:
    """Manager failures and malformed bodies become stable service errors."""
    manager = Mock()
    manager.pick.side_effect = error
    manager.close.side_effect = error
    with pytest.raises(ServiceError) as info:
        ViewportRoutes(manager)._change_route(make_request(action, body))
    assert (info.value.status, info.value.code) == (status, code)


def test_pick_rejects_session_that_disconnects_while_waiting() -> None:
    """A pick result is discarded when its session disconnected during the provider call."""
    session = make_session()
    manager = Mock()

    def pick(pane: str, *, owner: str, request: dict[str, Any]) -> dict[str, Any]:
        session.active = False
        return {"hits": []}

    manager.pick.side_effect = pick
    with pytest.raises(ServiceError, match="disconnected") as info:
        ViewportRoutes(manager)._change_route(make_request("pick", {"id": "p", "request": {}}, session=session))
    assert info.value.status == HTTPStatus.UNAUTHORIZED


@pytest.mark.parametrize(
    ("action", "body", "method", "expected_args", "result"),
    [
        ("put", {"name": "scene", "object": "o", "value": 1}, "put_object", ("scene", "o", 1), {"accepted": True}),
        ("remove", {"name": "scene", "object": "o"}, "remove_object", ("scene", "o"), {"accepted": True}),
        ("cancel", {"name": "scene", "edit": "e1"}, "cancel_edit", ("scene", "e1"), {"accepted": True}),
    ],
)
def test_visualizer_edits_dispatch_to_manager(
    action: str, body: dict[str, Any], method: str, expected_args: tuple, result: dict[str, Any]
) -> None:
    """Put, remove, and cancel forward their arguments and acknowledge acceptance."""
    manager = Mock()
    routes = VisualizerRoutes(manager)
    assert routes._change_route(make_request(action, body, prefix="/visualizer")) == result
    kwargs = {"owner": "owner"} if action == "cancel" else {}
    getattr(manager, method).assert_called_once_with(*expected_args, **kwargs)


@pytest.mark.parametrize(
    ("error", "status", "code"),
    [
        (PermissionError("not yours"), HTTPStatus.FORBIDDEN, "visualizer_owner"),
        (KeyError("edit"), HTTPStatus.CONFLICT, "visualizer_edit"),
        (ValueError("stale"), HTTPStatus.CONFLICT, "visualizer_edit"),
        (TypeError("bad"), HTTPStatus.CONFLICT, "visualizer_edit"),
    ],
)
def test_visualizer_failures_map_to_http_statuses(error: Exception, status: HTTPStatus, code: str) -> None:
    """Ownership failures are forbidden; stale or malformed edits conflict."""
    manager = Mock()
    manager.cancel_edit.side_effect = error
    with pytest.raises(ServiceError) as info:
        VisualizerRoutes(manager)._change_route(
            make_request("cancel", {"name": "scene", "edit": "e"}, prefix="/visualizer")
        )
    assert (info.value.status, info.value.code) == (status, code)


def test_visualizer_snapshot_reads_named_scene() -> None:
    """The visualizer snapshot route forwards the requested scene name."""
    manager = Mock(snapshot=Mock(return_value={"objects": {}}))
    router = Router()
    VisualizerRoutes(manager).register_routes(router)
    assert router.resolve("GET", "/visualizer").handler(make_request("")) == {"objects": {}}
    manager.snapshot.assert_called_once_with("scene")


def test_change_rejects_disconnected_session_without_touching_manager() -> None:
    """A disconnected session cannot change viewports."""
    manager = Mock()
    with pytest.raises(ServiceError, match="disconnected") as info:
        ViewportRoutes(manager)._change_route(make_request("close", {"id": "p"}, session=make_session(active=False)))
    assert info.value.status == HTTPStatus.UNAUTHORIZED
    manager.close.assert_not_called()


def test_pick_returns_provider_result_without_waking_frames() -> None:
    """A successful pick returns the manager result and does not wake frame delivery."""
    frames = Mock()
    manager = Mock(pick=Mock(return_value={"hits": [1]}))
    result = ViewportRoutes(manager, frames=frames)._change_route(
        make_request("pick", {"id": "p", "request": {"x": 1}})
    )
    assert result == {"hits": [1]}
    manager.pick.assert_called_once_with("p", owner="owner", request={"x": 1})
    frames.panes_changed.assert_not_called()


@pytest.mark.parametrize("fails", [False, True])
def test_subscription_changes_wake_frame_delivery(fails: bool) -> None:
    """Subscription edits wake image delivery, including when a partially applied change fails.

    Args:
        fails: Whether the manager rejects the change after receiving it.
    """
    woken = []

    def close(pane: str, *, owner: str) -> None:
        if fails:
            raise KeyError(pane)

    manager = SimpleNamespace(close=close, pick=lambda pane, *, owner, request: {"hits": []})
    routes = ViewportRoutes(manager, frames=SimpleNamespace(panes_changed=lambda: woken.append(True)))
    session = SimpleNamespace(session_id="owner", lock=threading.RLock(), active=True)

    def request(action: str, body: dict[str, Any]) -> Any:
        return SimpleNamespace(path=f"/managed-viewports/{action}", session=session, json=lambda: body)

    if fails:
        with pytest.raises(ServiceError):
            routes._change_route(request("close", {"id": "pane"}))
    else:
        assert routes._change_route(request("close", {"id": "pane"})) == {"closed": True}
    assert woken == [True]
    routes._change_route(request("pick", {"id": "pane", "request": {}}))
    assert woken == [True]


def test_visualizer_begin_update_and_commit_are_owner_scoped() -> None:
    """Interactive edits pass the session owner and return edit handles and commit results."""
    manager = Mock(begin_edit=Mock(return_value="e1"), commit_edit=Mock(return_value={"applied": True}))
    routes = VisualizerRoutes(manager)
    session = make_session()
    assert routes._change_route(
        make_request("begin", {"name": "scene", "object": "o"}, session=session, prefix="/visualizer")
    ) == {"edit": "e1"}
    manager.begin_edit.assert_called_once_with("scene", "o", owner="owner")
    update = make_request("update", {"name": "scene", "edit": "e1", "value": 5}, session=session, prefix="/visualizer")
    assert routes._change_route(update) == {"accepted": True}
    manager.update_edit.assert_called_once_with("scene", "e1", 5, owner="owner")
    commit = make_request("commit", {"name": "scene", "edit": "e1"}, session=session, prefix="/visualizer")
    assert routes._change_route(commit) == {"applied": True}
    manager.commit_edit.assert_called_once_with("scene", "e1", owner="owner")


class Backend:
    """Test double for Backend."""

    def __init__(self) -> None:
        self.closed = threading.Event()
        self.demands: list[dict[str, Any]] = []
        self.objects: dict[str, Any] = {}
        self.pick_error: Exception | None = None

    def describe(self) -> dict[str, Any]:
        """Provide describe behavior for the test.

        Returns:
            Presentation metadata describing the supported client surface.
        """
        return {"type": "embedded", "url": "http://127.0.0.1:8080"}

    def set_demand(self, **demand: Any) -> None:
        """Provide set demand behavior for the test.

        Args:
            **demand: Requested output demand, or None to release the subscription.
        """
        self.demands.append(demand)

    def replace_scene(self, objects: dict[str, Any]) -> None:
        """Provide replace scene behavior for the test.

        Args:
            objects: Complete debug scene keyed by stable object identifiers.
        """
        self.objects = objects

    def picking_capabilities(self) -> dict[str, bool]:
        """Support point picks for error propagation checks.

        Returns:
            Supported picking operations.
        """
        return {"point": True}

    def pick(self, request: dict[str, Any]) -> dict[str, Any]:
        """Raise the configured provider failure or return a miss.

        Args:
            request: Picking request from the manager.

        Returns:
            Empty hit list.
        """
        if self.pick_error is not None:
            raise self.pick_error
        return {"hits": []}

    def close(self) -> None:
        """Provide close behavior for the test."""
        self.closed.set()


def test_http_authorization_and_subscription_ownership() -> None:
    """Verify http authorization and subscription ownership."""
    manager = ViewportManager()
    visualizers = VisualizerManager(manager)
    backend = Backend()
    visualizers.register("debug", lambda: backend, label="Debug", provider="test")
    manager.register(ViewportSource("direct", "Direct", "test", lambda: backend))
    visualizers.put_object("debug", "object", {"value": 0})
    sessions = SessionRegistry(lambda: Capabilities())
    observer = sessions.connect(role="observer").session_id
    author = sessions.connect(role="constructor").session_id
    router = Router()
    ViewportRoutes(manager).register_routes(router)
    VisualizerRoutes(visualizers).register_routes(router)
    server = HttpServer(router, sessions).start()

    def post(path: str, session: str, body: dict[str, Any]) -> tuple[int, Any]:
        """Provide post for the test.

        Args:
            path: USD prim path.
            session: Test fixture or input value.
            body: Test fixture or input value.

        Returns:
            Value supplied by the test helper.
        """
        connection = http.client.HTTPConnection("127.0.0.1", server.port, timeout=5)
        try:
            connection.request(
                "POST", f"{path}?session={session}", json.dumps(body), {"Content-Type": "application/json"}
            )
            response = connection.getresponse()
            return response.status, json.loads(response.read())
        finally:
            connection.close()

    try:
        status, pane = post("/managed-viewports/open", observer, {"source": "visualizer:debug"})
        assert status == 200
        assert post("/managed-viewports/close", author, {"id": pane["id"]})[0] == 403
        body = {"name": "debug", "object": "object"}
        assert post("/visualizer/begin", observer, body)[0] == 403
        status, edit = post("/visualizer/begin", author, body)
        assert status == 200
        assert post("/visualizer/update", author, {"name": "debug", "edit": edit["edit"], "value": 42})[0] == 200
        assert post("/visualizer/commit", author, {"name": "debug", "edit": edit["edit"]})[1]["applied"]
        assert visualizers.snapshot("debug")["objects"]["object"]["value"] == 42
        # A missing visualizer object is a conflict like a missing edit, not an internal error.
        for action, body in (("remove", {"object": "missing"}), ("begin", {"object": "missing"})):
            status, error = post(f"/visualizer/{action}", author, {"name": "debug", **body})
            assert status == 409 and "Unknown object 'missing'" in error["message"], (action, status, error)
        for source in ("direct", "visualizer:debug"):
            status, picked = post("/managed-viewports/open", observer, {"source": source})
            assert status == 200
            request = {"id": picked["id"], "request": {"x": 0.5, "y": 0.5}}
            deadline = time.monotonic() + 5
            while post("/managed-viewports/pick", observer, request)[0] != 200:
                assert time.monotonic() < deadline, "Pick source did not become ready"
                time.sleep(0.01)
            for error, expected in ((PickSupersededError("stale capture"), 409), (TimeoutError("pick timed out"), 504)):
                backend.pick_error = error
                assert post("/managed-viewports/pick", observer, request)[0] == expected
            backend.pick_error = None
    finally:
        manager.stop()
        server.stop()


@pytest.mark.parametrize("renderer", ["lite.gl", "full.rtx"])
def test_renderer_sources_share_a_client_presentation(renderer: str) -> None:
    """Backend identity must not require a separate client presenter registration.

    Args:
        renderer: Test input for renderer.
    """
    source = RendererViewportAdapter(SimpleNamespace(renderer_name=renderer), 0)
    assert source.describe() == {"type": "renderer", "renderer": renderer, "view": 0}


@pytest.mark.parametrize("cleanup", ["disconnect", "expiry"])
def test_external_session_cleanup_waits_for_inflight_open(cleanup: str) -> None:
    """Reclaim an external pane inserted after its session becomes inactive.

    Args:
        cleanup: Explicit disconnect or idle-session expiry.
    """
    entered, insert, releasing = threading.Event(), threading.Event(), threading.Event()
    sessions = SessionRegistry(Capabilities)
    session = sessions.connect()
    panes = {}
    original_lock = session.lock

    def enter_lock() -> Any:
        if entered.is_set():
            releasing.set()
        return original_lock.__enter__()

    session.lock = MagicMock()
    session.lock.__enter__.side_effect = enter_lock
    session.lock.__exit__.side_effect = original_lock.__exit__

    def open_pane(source: str, *, owner: str, viewport_id: str) -> dict[str, str]:
        entered.set()
        assert insert.wait(5), "Test did not release the opening request"
        pane = {"id": viewport_id}
        panes[viewport_id] = pane
        return pane

    manager = Mock()
    manager.open.side_effect = open_pane
    manager.states.side_effect = lambda **kwargs: list(panes.values())
    manager.close.side_effect = lambda pane_id, **kwargs: panes.pop(pane_id)
    service = SimpleNamespace(client_views=None, viewport_manager=manager, sessions=sessions, _session_cleanup=[])
    service._release_session = lambda current: ApplicationHost._release_session(service, current)
    routes = ViewportRoutes(manager)
    req = SimpleNamespace(
        session=session, path="/managed-viewports/open", json=lambda: {"source": "external", "id": "late-pane"}
    )

    def release() -> None:
        service._release_session(session)

    with ThreadPoolExecutor(max_workers=2) as workers:
        opening = workers.submit(routes._change_route, req)
        try:
            assert entered.wait(2)
            if cleanup == "disconnect":
                assert sessions.close(session.session_id)
            else:
                assert sessions.expire(idle_seconds=0) == [session]
            closing = workers.submit(release)
            assert releasing.wait(2)
            # Cleanup cannot take its pane snapshot while the opening route owns this lock.
            assert not closing.done()
        finally:
            insert.set()
        opening.result(timeout=2)
        closing.result(timeout=2)
    assert panes == {}
    manager.close.assert_called_once_with("late-pane", owner=session.session_id)
    with pytest.raises(ServiceError, match="disconnected"):
        routes._change_route(req)
