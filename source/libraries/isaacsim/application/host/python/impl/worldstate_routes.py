# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""OV Sim Data API HTTP boundary, separate from viewer authoring and presentation routes.

See "Read simulation data and submit edits" in the "Build an application host" guide for supported
operations.
Untimed writes are queued through the external_client participant; authoring and manipulation retain their own
command lifecycles.
"""

from __future__ import annotations

import json
import re
import secrets
from http import HTTPStatus
from typing import TYPE_CHECKING, Any
from urllib.parse import unquote

from isaacsim.application.host.impl.scene_commands import CommandRejectedError
from isaacsim.application.host.impl.transport import ReloadingError, Request, ServiceError
from isaacsim.application.host.impl.worldstate import WORLD_STATE_SCHEMA_VERSION

if TYPE_CHECKING:
    from isaacsim.application.host.impl.service import AppHost

__all__ = ["WorldStateRoutes"]


_PATH = re.compile(r"^/simulations/([^/]+)/world-state:(read|read-simulation-time|write)$")


class WorldStateRoutes:
    """Serve standard world-state operations over the host's existing guarded HTTP transport.

    Args:
        host: Application owning simulation lifetimes, sessions, and the route registry.

    Example:

        .. code-block:: python

            routes = WorldStateRoutes(host)
            resource = routes.describe()
    """

    def __init__(self, host: AppHost) -> None:
        self.host = host
        self._instance = secrets.token_hex(12)

    def resource_id(self, generation: int) -> str:
        """Name one world generation consistently across data and control routes.

        Args:
            generation: World generation from a host snapshot.

        Returns:
            Process-unique, generation-scoped simulation identity.

        Example:

            .. code-block:: python

                generation = host.simulation.progress.generation
                simulation_id = host.world_state.resource_id(generation)
                worldstate_route = f"/simulations/{simulation_id}/world-state"
                print(worldstate_route)
        """
        return f"{self._instance}-{generation}"

    def describe(self) -> dict[str, Any]:
        """Describe the generation-scoped resource without requiring a loaded world.

        Returns:
            Supported operations, time domain, retention policy, generation,
            and roots hidden by the viewer. Discover simulation identity through GET /simulations.

        Example:

            .. code-block:: python

                metadata = routes.describe()
        """
        generation = self.host.simulation.progress.generation
        return {
            "generation": generation,
            "transport": "http",
            "schema_version": WORLD_STATE_SCHEMA_VERSION,
            "conformant": False,
            "time_domain": "owner",
            "operations": ["read", "read-simulation-time", "write"],
            "write_timing": "next-activation",
            "history": "latest-value",
            "hidden_roots": sorted(self.host.stage.hidden_roots),
        }

    def dispatch(self, request: Request) -> dict[str, Any]:
        """Validate the resource and dispatch one standard operation.

        Args:
            request: Guarded HTTP request.

        Returns:
            Standard operation response.

        Raises:
            ServiceError: The request is invalid, its simulation identity is stale, the world is
                unavailable or failed, or the requested read cannot be served.

        Example:

            .. code-block:: python

                response = routes.dispatch(request)
        """
        match = _PATH.fullmatch(request.path)
        if match is None:
            raise ServiceError(HTTPStatus.NOT_FOUND, "NOT_FOUND", "Unknown world-state resource")
        identity, operation = unquote(match[1]), match[2]
        try:
            body = request.json()
        except ServiceError as error:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "INVALID_ARGUMENT", error.message) from error
        if operation == "write":
            return self.write(request, identity, body)
        from isaacsim.application.host.impl.worldstate_served import ServedReads

        try:
            with self.host.simulation.data_access() as world:
                if identity != self.resource_id(self.host.simulation.progress.generation):
                    raise ServiceError(
                        HTTPStatus.NOT_FOUND,
                        "NOT_FOUND",
                        "The simulation no longer exists",
                    )
                adapter = ServedReads(world)
                if operation == "read":
                    return adapter.read(body)
                return adapter.read_simulation_time(body)
        except ReloadingError as error:
            raise ServiceError(HTTPStatus.SERVICE_UNAVAILABLE, "UNAVAILABLE", str(error)) from error
        except RuntimeError as error:
            raise ServiceError(HTTPStatus.PRECONDITION_FAILED, "PRECONDITION_FAILED", str(error)) from error

    def write(self, request: Request, identity: str, body: dict) -> dict:
        """Queue an authenticated batch and wait outside the world gate for publication.

        Args:
            request: Request carrying the client session.
            identity: Generation-scoped simulation resource.
            body: Untimed typed Update batch.

        Returns:
            Empty standard success response after all writes publish.

        Raises:
            ServiceError: Authorization, validation, publication, or resource-lifetime failure.

        Example:

            .. code-block:: python

                response = routes.write(request, simulation_id, body)
        """
        from .external_client import validate_writes
        from .property_write import prepare_properties
        from .stage_access import LOCAL_MATRIX_ATTRIBUTE, reset_pose_columns
        from .worldstate_served import ServedReads
        from .worldstate_write import decode_writes

        if request.session is None:
            raise ServiceError(HTTPStatus.UNAUTHORIZED, "UNAUTHENTICATED", "A client session is required")
        writes = decode_writes(body)
        identifier = request.param("command_id")
        if identifier is not None and not 1 <= len(identifier.encode("utf-8")) <= 64:
            raise ServiceError(
                HTTPStatus.BAD_REQUEST, "INVALID_ARGUMENT", "command_id must contain between 1 and 64 UTF-8 bytes"
            )
        raw_component = request.param("component")
        component = None
        if raw_component is not None:
            if not raw_component.isdecimal() or len(raw_component) > 4 or len(writes) != 1:
                raise ServiceError(
                    HTTPStatus.BAD_REQUEST, "INVALID_ARGUMENT", "component requires one column and a nonnegative index"
                )
            component = int(raw_component)
        paths = {path for item in writes for path in item.paths}
        spectator = None
        if self.host.viewports is not None and len(paths) == 1:
            spectator = self.host.viewports.spectator_camera(request.session.session_id, next(iter(paths)))
        if spectator is not None:
            kinds = {item.attribute: item.kind for item in writes}
            pose_kinds = {"omni:xform": "matrix4d", "focusDistance": "float", "omni:resetXformStack": "bool"}
            if component is not None or kinds != pose_kinds:
                raise ServiceError(
                    HTTPStatus.BAD_REQUEST,
                    "INVALID_ARGUMENT",
                    "Spectator writes require a world matrix, focusDistance, and reset-stack flag",
                )
        camera = None
        camera_view = request.param("camera_view")
        if camera_view is not None:
            if not camera_view.isdecimal() or len(camera_view) > 10:
                raise ServiceError(
                    HTTPStatus.BAD_REQUEST, "INVALID_ARGUMENT", "camera_view requires a nonnegative viewport index"
                )
            if spectator is not None or component is not None or len(writes) != 1 or len(paths) != 1:
                raise ServiceError(
                    HTTPStatus.BAD_REQUEST, "INVALID_ARGUMENT", "Scene navigation requires one camera matrix"
                )
            if writes[0].attribute != "omni:xform" or writes[0].kind != "matrix4d":
                raise ServiceError(
                    HTTPStatus.BAD_REQUEST, "INVALID_ARGUMENT", "Scene navigation requires a local matrix4d"
                )
            if self.host.client_views is None:
                raise ServiceError(
                    HTTPStatus.PRECONDITION_FAILED,
                    "PRECONDITION_FAILED",
                    "This host has no client viewports",
                    reason="viewport_unavailable",
                )
            try:
                physical = self.host.client_views.physical_view(request.session, int(camera_view))
            except ServiceError as error:
                if error.code == "unknown_view":
                    raise ServiceError(
                        HTTPStatus.PRECONDITION_FAILED,
                        "PRECONDITION_FAILED",
                        error.message,
                        reason="viewport_unavailable",
                    ) from error
                if error.code == "unknown_session":
                    raise ServiceError(HTTPStatus.UNAUTHORIZED, "UNAUTHENTICATED", error.message) from error
                raise
            camera = self.host.viewports.navigation_camera(request.session.session_id, physical)
            if camera is None:
                raise ServiceError(
                    HTTPStatus.PRECONDITION_FAILED,
                    "PRECONDITION_FAILED",
                    "The navigation viewport is not active or no longer owned by this session",
                    reason="viewport_unavailable",
                )
        signature = json.dumps([identity, component, camera_view, body], sort_keys=True, allow_nan=False)

        def authorize() -> None:
            if not request.session.active:
                raise ServiceError(HTTPStatus.UNAUTHORIZED, "UNAUTHENTICATED", "The client disconnected")
            if spectator is not None:
                current = self.host.viewports.spectator_camera(request.session.session_id, spectator.free_camera)
                if current is not spectator:
                    raise ServiceError(HTTPStatus.FORBIDDEN, "PERMISSION_DENIED", "The spectator viewport has closed")
                return
            if self.host.viewports is not None and any(self.host.viewports.is_private_camera(path) for path in paths):
                raise ServiceError(
                    HTTPStatus.FORBIDDEN, "PERMISSION_DENIED", "Private viewer resources cannot be edited"
                )
            if not self.host._stage_writes:
                raise ServiceError(
                    HTTPStatus.FORBIDDEN,
                    "PERMISSION_DENIED",
                    "This host serves the stage read-only",
                    reason="read_only",
                )
            try:
                request.session.require_authoring_rights()
            except PermissionError as error:
                raise ServiceError(HTTPStatus.FORBIDDEN, "PERMISSION_DENIED", str(error)) from error
            if camera is not None:
                if self.host.viewports.navigation_camera(request.session.session_id, physical) is not camera:
                    raise ServiceError(HTTPStatus.FORBIDDEN, "PERMISSION_DENIED", "The navigation viewport has closed")
                try:
                    camera.require_scene_navigation(writes[0].paths[0])
                except ValueError as error:
                    raise ServiceError(HTTPStatus.PRECONDITION_FAILED, "PRECONDITION_FAILED", str(error)) from error
            if any(
                path == root or path.startswith(root.rstrip("/") + "/")
                for item in writes
                for path in item.paths
                for root in self.host.stage.hidden_roots
            ):
                raise ServiceError(
                    HTTPStatus.FORBIDDEN, "PERMISSION_DENIED", "Private viewer resources cannot be edited"
                )

        def authorize_publication() -> None:
            # Only pre-write refusals are recoverable; errors from staging writes remain fail-closed.
            try:
                authorize()
            except ServiceError as error:
                raise CommandRejectedError(error) from error

        authorize()
        try:
            with self.host.simulation.data_access() as world:
                if identity != self.resource_id(self.host.simulation.progress.generation):
                    raise ServiceError(HTTPStatus.NOT_FOUND, "NOT_FOUND", "The simulation no longer exists")
                generation = self.host.simulation.progress.generation
                command_id = f"{request.session.session_id}:{identifier}" if identifier is not None else None
                arms = {}
                # A retry keeps its receipt or conflict, so only a new command looks up the stored kinds; a failed
                # lookup leaves the declaration and the value's own type to decide.
                if command_id is None or world.external_client.command_status(command_id)["state"] == "unknown":
                    # One lookup per target list, with its own attributes, so the lookup covers only written pairs.
                    groups: dict[tuple[str, ...], list[str]] = {}
                    for item in writes:
                        groups.setdefault(item.paths, []).append(item.attribute)
                    for targets, names in groups.items():
                        arms.update(ServedReads(world).arms(list(targets), names))

                def prepare(view: Any, batch: Any) -> Any:
                    authorize()
                    if spectator is not None:
                        validate_writes(view, batch, arms)
                        publish_pose = spectator.prepare_data_pose(batch)
                        columns = {item.attribute: item for item in batch}
                        matrix = columns[LOCAL_MATRIX_ATTRIBUTE]
                        pose_columns = reset_pose_columns(view, list(matrix.paths), matrix.values)
                        focus = columns["focusDistance"]

                        def publish() -> None:
                            authorize_publication()
                            for paths, attribute, values in pose_columns:
                                view.write(paths, attribute, values)
                            view.write(list(focus.paths), focus.attribute, focus.values)
                            publish_pose()

                        return publish
                    if camera is not None:
                        validate_writes(view, batch, arms)
                        try:
                            publish_pose = camera.prepare_scene_pose(view, batch[0])
                        except ValueError as error:
                            raise ServiceError(
                                HTTPStatus.PRECONDITION_FAILED, "PRECONDITION_FAILED", str(error)
                            ) from error

                        def publish_scene() -> None:
                            authorize_publication()
                            try:
                                publish_pose()
                            except CommandRejectedError as error:
                                raise CommandRejectedError(
                                    ServiceError(
                                        HTTPStatus.PRECONDITION_FAILED, "PRECONDITION_FAILED", str(error.error)
                                    )
                                ) from error

                        return publish_scene
                    authoring = world.authoring if self.host.simulation.run_state.value == "stopped" else None
                    return prepare_properties(
                        self.host.stage, world, view, batch, authoring=authoring, component=component, arms=arms
                    )

                derived = (
                    ("omni:xform", "omni:resetXformStack")
                    if any(item.attribute.startswith("xformOp:") for item in writes)
                    else ()
                )
                try:
                    future = world.external_client.write(
                        writes,
                        prepare=prepare,
                        extra_columns=derived,
                        command_id=command_id,
                        signature=signature,
                    )
                except ValueError as error:
                    # Only synchronous admission can report command-id reuse. Errors
                    # raised later by the activation are validation failures instead.
                    raise ServiceError(HTTPStatus.CONFLICT, "WRITE_CONFLICT", str(error)) from error
            applied_at = future.result(timeout=10)
            self.host.simulation.wait_for_time(applied_at, generation, 10)
            return {}
        except ReloadingError as error:
            raise ServiceError(HTTPStatus.SERVICE_UNAVAILABLE, "UNAVAILABLE", str(error)) from error
        except (ValueError, TypeError, OverflowError) as error:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "INVALID_ARGUMENT", str(error)) from error
        except TimeoutError as error:
            raise ServiceError(
                HTTPStatus.REQUEST_TIMEOUT, "TIMEOUT", "Write publication was not confirmed; it may still apply"
            ) from error
        except RuntimeError as error:
            raise ServiceError(HTTPStatus.PRECONDITION_FAILED, "PRECONDITION_FAILED", str(error)) from error
