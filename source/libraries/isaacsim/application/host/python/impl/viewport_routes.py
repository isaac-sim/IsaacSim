# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Session authorization and HTTP routes for the shared viewport library."""

from __future__ import annotations

from http import HTTPStatus
from typing import Any

from isaacsim.application.host.impl.picking import PickSupersededError
from isaacsim.application.host.impl.transport import Access, Request, Router, ServiceError
from isaacsim.viewports.manager import ViewportManager
from isaacsim.viewports.visualizers import VisualizerManager


class ViewportRoutes:
    """Expose the manager through the application session and permission model.

    Args:
        manager: Manager receiving the registered viewport sources.
        clients: Optional session ownership boundary for renderer slots.
        frames: Optional managed image delivery notified when subscriptions change.
    """

    def __init__(self, manager: ViewportManager, clients: Any = None, *, frames: Any = None) -> None:
        self.manager = manager
        self.clients = clients
        self.frames = frames

    def register_routes(self, router: Router) -> None:
        """Register discovery and owner-scoped subscription routes.

        Args:
            router: Application route registry.
        """
        router.add(
            "GET",
            "/viewport-sources",
            lambda request: {"sources": self.clients.sources() if self.clients else self.manager.sources()},
        )
        router.add("GET", "/managed-viewports", self._list_route, access=Access.SESSION)
        for action in ("open", "update", "close", "pick", "picking-capabilities"):
            router.add("POST", f"/managed-viewports/{action}", self._change_route, access=Access.SESSION)

    def _list_route(self, request: Request) -> dict[str, Any]:
        with request.session.lock:
            if not request.session.active:
                raise ServiceError(HTTPStatus.UNAUTHORIZED, "unknown_session", "Session has disconnected")
            return self._list_owned(request)

    def _list_owned(self, request: Request) -> dict[str, Any]:
        states = self.manager.states(owner=request.session.session_id)
        if self.clients:
            states = [self.clients.pane(request.session, state) for state in states]
        if self.frames is not None:
            states = [self.frames.describe(request.session, pane) for pane in states]
        return {"viewports": states}

    def _change_route(self, request: Request) -> dict[str, Any]:
        with request.session.lock:
            if not request.session.active:
                raise ServiceError(HTTPStatus.UNAUTHORIZED, "unknown_session", "Session has disconnected")
            action = request.path.rsplit("/", 1)[1]
            if action != "pick":
                try:
                    return self._change_owned(request)
                finally:
                    # A partially applied change may still alter delivery, so wake it even when the change fails.
                    if self.frames is not None and action in {"open", "update", "close"}:
                        self.frames.panes_changed()
        # The manager validates pane ownership before and after the provider call.
        # Do not block reset's selection restoration while awaiting a pick result.
        result = self._change_owned(request)
        with request.session.lock:
            if not request.session.active:
                raise ServiceError(HTTPStatus.UNAUTHORIZED, "unknown_session", "Session has disconnected")
        return result

    def _change_owned(self, request: Request) -> dict[str, Any]:
        body = request.json()
        owner = request.session.session_id
        try:
            action = request.path.rsplit("/", 1)[1]
            if action == "open":
                if self.clients:
                    return self.clients.open(request.session, body["source"], body.get("id"))
                return self.manager.open(body["source"], owner=owner, viewport_id=body.get("id"))
            if action == "pick":
                return self.manager.pick(body["id"], owner=owner, request=body["request"])
            if action == "picking-capabilities":
                return self.manager.picking_capabilities(body["id"], owner=owner)
            if action == "close":
                if self.clients:
                    self.clients.close(request.session, body["id"])
                else:
                    self.manager.close(body["id"], owner=owner)
                return {"closed": True}
            state = self.manager.update(
                body["id"], owner=owner, visible=body["visible"], width=body["width"], height=body["height"]
            )
            return self.clients.pane(request.session, state) if self.clients else state
        except PickSupersededError as error:
            raise ServiceError(HTTPStatus.CONFLICT, "pick_superseded", str(error)) from error
        except TimeoutError as error:
            raise ServiceError(HTTPStatus.GATEWAY_TIMEOUT, "pick_timeout", str(error)) from error
        except PermissionError as error:
            raise ServiceError(HTTPStatus.FORBIDDEN, "viewport_owner", str(error)) from error
        except (KeyError, ValueError, TypeError) as error:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_viewport", str(error)) from error


class VisualizerRoutes:
    """Expose the manager through the application session and permission model.

    Args:
        manager: Manager receiving the registered viewport sources.
    """

    def __init__(self, manager: VisualizerManager) -> None:
        self.manager = manager

    def register_routes(self, router: Router) -> None:
        """Expose authorized object edits and transactional interactions.

        Args:
            router: Application route registry.
        """
        router.add("GET", "/visualizer", lambda r: self.manager.snapshot(r.param("name")), access=Access.SESSION)
        for action in ("put", "remove", "begin", "update", "commit", "cancel"):
            router.add("POST", f"/visualizer/{action}", self._change_route, access=Access.AUTHOR)

    def _change_route(self, request: Request) -> dict[str, Any]:
        body = request.json()
        action = request.path.rsplit("/", 1)[1]
        name = body.get("name")
        owner = request.session.session_id
        try:
            if action == "put":
                self.manager.put_object(name, body["object"], body["value"])
            elif action == "remove":
                self.manager.remove_object(name, body["object"])
            elif action == "begin":
                return {"edit": self.manager.begin_edit(name, body["object"], owner=owner)}
            elif action == "update":
                self.manager.update_edit(name, body["edit"], body["value"], owner=owner)
            elif action == "commit":
                return self.manager.commit_edit(name, body["edit"], owner=owner)
            else:
                self.manager.cancel_edit(name, body["edit"], owner=owner)
            return {"accepted": True}
        except PermissionError as error:
            raise ServiceError(HTTPStatus.FORBIDDEN, "visualizer_owner", str(error)) from error
        except (KeyError, TypeError, ValueError) as error:
            raise ServiceError(HTTPStatus.CONFLICT, "visualizer_edit", str(error)) from error
