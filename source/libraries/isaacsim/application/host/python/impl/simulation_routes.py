# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""OV Sim control discovery and playback, with host-specific step and stop actions."""

from __future__ import annotations

import re
from http import HTTPStatus
from typing import TYPE_CHECKING, Any
from urllib.parse import unquote

from isaacsim.application.host.impl.run_loop import MAX_STEP_COUNT
from isaacsim.application.host.impl.transport import RawResponse, ReloadingError, Request, ServiceError

if TYPE_CHECKING:
    from isaacsim.application.host.impl.service import AppHost

__all__ = ["SimulationRoutes"]

_DETAIL = re.compile(r"^/simulations/([^/:]+)$")
_ACTION = re.compile(r"^/simulations/([^/:]+):(pause|resume|step|stop)$")
_STATUSES = {"CREATED", "RUNNING", "COMPLETED", "FAILED", "PAUSED"}


class SimulationRoutes:
    """Expose the host's current execution through the standard control resource.

    Args:
        host: Application owning the world and its data resource identity.
    """

    def __init__(self, host: AppHost) -> None:
        self.host = host

    def register(self) -> None:
        """Register control routes and dispatch data operations in the shared namespace."""
        self.host.router.add("GET", "/simulations", self.list_simulations)
        self.host.router.add("GET", "/simulations/", self.get_simulation, prefix=True)
        self.host.router.add("POST", "/simulations/", self.dispatch, prefix=True)

    def _snapshot(self) -> tuple[dict[str, Any], dict[str, Any]]:
        """Capture a consistent host generation and its standard execution record.

        Returns:
            Host status and the corresponding control record, empty before initial loading.
        """
        state = self.host.simulation.status()
        if state["created_at"] is None:
            return state, {}
        failure = state["failure"] or (state["scene"]["error"] if state["completed_at"] else None)
        if state["resetting"] or state["scene"]["loading"]:
            status = "CREATED"
        elif failure:
            status = "FAILED"
        else:
            status = "RUNNING" if state["run_state"] == "playing" else "PAUSED"
        record = {
            "simulation_id": self.host.world_state.resource_id(state["generation"]),
            "status": status,
            "created_at": state["created_at"],
            "started_at": state["started_at"],
            "completed_at": state["completed_at"],
        }
        return state, record

    def list_simulations(self, request: Request) -> dict[str, Any]:
        """List the current execution with standard status filtering and pagination.

        Args:
            request: Optional status, limit and offset query parameters.

        Returns:
            Simulation summaries and the filtered total before pagination.

        Raises:
            ServiceError: A filter or pagination parameter is invalid.
        """
        for name in ("status", "limit", "offset"):
            if len(request.query.get(name, [])) > 1:
                raise ServiceError(HTTPStatus.BAD_REQUEST, "INVALID_ARGUMENT", f"Specify {name} at most once")
        status = request.param("status")
        if status is not None and status not in _STATUSES:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "INVALID_ARGUMENT", "Unknown simulation status")
        try:
            limit = int(request.param("limit", "10"))
            offset = int(request.param("offset", "0"))
        except ValueError as error:
            raise ServiceError(
                HTTPStatus.BAD_REQUEST, "INVALID_ARGUMENT", "limit and offset must be integers"
            ) from error
        if not 1 <= limit <= 100 or offset < 0:
            raise ServiceError(
                HTTPStatus.BAD_REQUEST, "INVALID_ARGUMENT", "limit must be 1..100 and offset must be nonnegative"
            )
        _, record = self._snapshot()
        records = [record] if record and (status is None or record["status"] == status) else []
        return {
            "simulations": records[offset : offset + limit],
            "total": len(records),
            "limit": limit,
            "offset": offset,
        }

    def get_simulation(self, request: Request) -> dict[str, Any]:
        """Describe one execution using the same identity as world-state reads.

        Args:
            request: Simulation resource path.

        Returns:
            Execution status and lifecycle timestamps.

        Raises:
            ServiceError: The resource path or simulation identity is unknown.
        """
        match = _DETAIL.fullmatch(request.path)
        state, record = self._snapshot()
        if match is None or not record or unquote(match[1]) != record["simulation_id"]:
            raise ServiceError(HTTPStatus.NOT_FOUND, "NOT_FOUND", "The simulation does not exist")
        failure = state["failure"] or (state["scene"]["error"] if state["completed_at"] else None)
        if record["status"] == "FAILED":
            record["errors"] = [
                {
                    "error": {"code": 13, "message": failure},
                    "context": {
                        "event_id": f"{record['simulation_id']}:failure",
                        "event_group": "host",
                        "publish_sim_time_ns": state["sim_time_ns"],
                        "sim_frame_idx": state["step_count"],
                        "wall_clock_time": state["completed_at"],
                    },
                }
            ]
        return record

    def dispatch(self, request: Request) -> dict[str, Any] | RawResponse:
        """Apply a control action or forward a world-state operation to its handler.

        Args:
            request: Control action or standard data request.

        Returns:
            An empty 204 for pause/resume, 202 for scheduled step/stop, or a data response.

        Raises:
            ServiceError: Authorization, resource, validation or transition failed.
        """
        match = _ACTION.fullmatch(request.path)
        if match is None:
            return self.host.world_state.dispatch(request)
        if request.session is None:
            raise ServiceError(
                HTTPStatus.UNAUTHORIZED, "UNAUTHENTICATED", "An operator or constructor session is required"
            )
        if not request.session.role.may_command:
            raise ServiceError(
                HTTPStatus.FORBIDDEN, "PERMISSION_DENIED", "This session cannot control simulation playback"
            )
        try:
            body = request.json()
        except ServiceError as error:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "INVALID_ARGUMENT", error.message) from error
        action = match[2]
        if body.keys() - ({"count"} if action == "step" else set()):
            raise ServiceError(HTTPStatus.BAD_REQUEST, "INVALID_ARGUMENT", f"Unexpected fields for {action}")
        count = body.get("count", 1)
        if type(count) is not int or not 1 <= count <= MAX_STEP_COUNT:
            raise ServiceError(
                HTTPStatus.BAD_REQUEST, "INVALID_ARGUMENT", f"step count must be between 1 and {MAX_STEP_COUNT}"
            )
        state, record = self._snapshot()
        if not record or unquote(match[1]) != record["simulation_id"]:
            raise ServiceError(HTTPStatus.NOT_FOUND, "NOT_FOUND", "The simulation does not exist")
        try:
            self.host.simulation.control_simulation(generation=state["generation"], action=action, count=count)
        except LookupError as error:
            raise ServiceError(HTTPStatus.NOT_FOUND, "NOT_FOUND", str(error)) from error
        except ReloadingError as error:
            raise ServiceError(HTTPStatus.SERVICE_UNAVAILABLE, "UNAVAILABLE", str(error)) from error
        except ValueError as error:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "PRECONDITION_FAILED", str(error)) from error
        except TimeoutError as error:
            raise ServiceError(HTTPStatus.GATEWAY_TIMEOUT, "DEADLINE_EXCEEDED", str(error)) from error
        except RuntimeError as error:
            raise ServiceError(HTTPStatus.INTERNAL_SERVER_ERROR, "INTERNAL", str(error)) from error
        status = HTTPStatus.ACCEPTED if action in {"step", "stop"} else HTTPStatus.NO_CONTENT
        return RawResponse(b"", "application/json", status)
