# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Authenticated, generation-scoped public authoring and live manipulation routes."""

from __future__ import annotations

import json
from http import HTTPStatus
from typing import Any

from isaacsim.application.host.impl.selection import normalize_paths
from isaacsim.application.host.impl.transport import Access, ServiceError
from isaacsim.viewports.authoring import GestureCommands, pose_values, scale_factors
from isaacsim.viewports.visualizers import CommandLedger

__all__ = ["EditingRoutes"]


class EditingRoutes:
    """Register optional editing capabilities supplied by an application's world.

    Args:
        host: Application host that owns the routes and simulation.
    """

    def __init__(self, host: Any) -> None:
        self.host = host
        # Exports have external side effects: retain their receipts across world replacement.
        self._authoring_commands = CommandLedger()

    def register(self) -> None:
        """Register editing inspection, manipulation, export, and receipt routes.

        Example:

            .. code-block:: python

                routes = EditingRoutes(host)
                routes.register()  # Call once while constructing the host router.
        """
        add = self.host.router.add
        add("GET", "/editing", self.inspect)
        add("POST", "/manipulation", self.submit, access=Access.AUTHOR)
        add("GET", "/manipulation/command", self.receipt, access=Access.AUTHOR)
        add("POST", "/authoring", self.author, access=Access.AUTHOR)
        add("GET", "/authoring/command", self.author_receipt, access=Access.AUTHOR)

    def inspect(self, request: Any) -> dict[str, Any]:
        """Report explicit capability and authoring restrictions for the selected prim.

        Args:
            request: Request containing the operation parameters.

        Returns:
            Capability and authoring state of the selected prim.

        Raises:
            ReloadingError: If no world is open, or one is being loaded or replaced.
        """  # noqa: DOC501
        with self.host.simulation.reading(wait=False) as world:
            live = world.manipulation
            authoring = world.authoring
            selected = normalize_paths(request.params("path"))
            path = selected[-1] if selected else ""
            paths = getattr(getattr(live, "backend", None), "paths", ())
            stopped = self.host.simulation.run_state.value == "stopped"
            allowed = self.host._stage_writes
            reason = "Drag a world-axis handle to move or rotate; Escape cancels"
            if not allowed:
                reason = "This host serves the stage read-only"
            elif stopped:
                reason = "Drag a handle to author the starting pose; Escape cancels"
            elif path not in paths:
                reason = "Live poses require an independent dynamic body; static, jointed, and articulated prims are unsupported"
            result = {
                "generation": self.host.simulation.progress.generation,
                "paths": selected,
                "roots": [],
                "pivot_key": None,
                "world_matrix": None,
                "live": False,
                "reason": reason,
                "authoring": bool(allowed and authoring and stopped),
                "transform": False,
            }
            if selected:
                try:
                    if authoring is None:
                        raise ValueError("Selection transforms require a scene authoring session")
                    frame = authoring.selection_frame(selected)
                    result.update(paths=frame["paths"], roots=frame["roots"], pivot_key=frame["pivot_key"])
                    result["transform"] = bool(allowed and stopped)
                    result["live"] = bool(
                        allowed
                        and not stopped
                        and live is not None
                        and all(target in paths for target in frame["roots"])
                    )
                    if allowed and not stopped and not result["live"]:
                        result["reason"] = "Every effective selection member must be an independent dynamic body"
                except (ValueError, RuntimeError) as error:
                    if allowed:
                        result["reason"] = str(error)
            # The stage matrix is an inspection value, never a physics tensor read on HTTP threads.
            if path and live and path in paths:
                result["world_matrix"] = self.host.stage.world_matrix(world, path).reshape(-1).tolist()
            return result

    def submit(self, request: Any) -> tuple[dict[str, Any], HTTPStatus]:
        """Accept an ordered live command at the API's explicit immediate-execution value.

        Args:
            request: Request containing the operation parameters.

        Returns:
            Response body and HTTP status: the applied result or ``{"state": "failed", "error"}`` with 200 when the
            command finishes within 50 ms, otherwise an acceptance body with 202.

        Raises:
            ServiceError: With status 400 if ``Content-Length`` is malformed or the body is not valid JSON or not
                a JSON object, with status 413 if the body is too large, or with status 409 if the host is
                read-only, a body field is missing or invalid, the scene generation or run state changed, or the
                world cannot apply the requested transform.
            ReloadingError: If no world is open, or one is being loaded or replaced.
        """  # noqa: DOC501
        body = request.json()
        try:
            if not self.host._stage_writes:
                raise ValueError("This host serves the stage read-only")
            if body.get("action") not in {"begin", "update", "heartbeat", "end", "cancel"}:
                raise ValueError("Expected begin, update, heartbeat, end, or cancel")
            for field in ("command_id", "gesture"):
                if not isinstance(body.get(field), str) or not 1 <= len(body[field]) <= 64:
                    raise ValueError(f"{field} must be a nonempty identifier of at most 64 characters")
            if "paths" not in body:
                raise ValueError("paths is required: the list of prim paths to transform")
            selected = body["paths"]
            if not isinstance(selected, list) or not all(isinstance(item, str) for item in selected):
                raise ValueError("Group paths must be a list of prim paths")
            selected = normalize_paths(selected)
            if not 1 <= len(selected) <= 128 or any("\0" in item for item in selected):
                raise ValueError("Group transforms require between 1 and 128 prim paths")
            body["paths"] = selected
            body["path"] = selected[-1]
            if body.get("space", "Local") not in ("Local", "World"):
                raise ValueError("Transform space must be Local or World")
            if type(body.get("generation")) is not int or type(body.get("sequence")) is not int or body["sequence"] < 0:
                raise ValueError("Integer generation and nonnegative sequence are required")
            if "at_ns" not in body or body["at_ns"] is not None:
                raise ValueError("Live gestures require at_ns: null (earliest achievable simulation activation)")
            if body["action"] == "update":
                if "scale" in body:
                    if body.get("authoring") is not True:
                        raise ValueError("Live scaling is unsupported; author scale while stopped")
                    scale_factors(body["scale"])
                pose_values(body.get("position"), body.get("orientation"))
            with self.host.simulation.reading(wait=False) as world:
                if body["generation"] != self.host.simulation.progress.generation:
                    raise ValueError("The scene generation changed")
                authored = body.get("authoring", False)
                if type(authored) is not bool:
                    raise ValueError("authoring must be a boolean")
                if self.host.simulation.run_state.value == "stopped" and not authored:
                    raise ValueError("Live manipulation requires Play or Pause; stopped edits are authored separately")
                if authored:
                    if self.host.simulation.run_state.value != "stopped":
                        raise ValueError("Authoring transforms requires a stopped simulation")
                    if world.authoring is None or world.authoring_sync is None:
                        raise ValueError("This world has no authoring transform capability")
                elif world.manipulation is None:
                    raise ValueError("This world has no live manipulation capability")
                owner = request.session.session_id

                def apply(owner: str, body: dict[str, Any], view: Any) -> dict[str, Any]:
                    if authored:

                        def publish(path: str, local: Any) -> None:
                            try:
                                world.authoring_sync.publish_transform(view, path, local)
                            except Exception as error:  # noqa: BLE001 - partial runtime writes require a reset
                                world.simulation.fail(f"Transform publication failed; reset required: {error}")
                                raise

                        pose = world.authoring.transform(
                            owner,
                            body,
                            apply=publish,
                        )
                    else:
                        # Physics applies a live pose at its next step, or at resume while the world is paused.
                        pose = {
                            **world.manipulation.apply(owner, body, view),
                            "scheduled": "next_step" if world.running else "on_resume",
                        }
                    return {"activation_time_ns": str(view.current_time), "sim_time_ns": str(world.sim_time_ns), **pose}

                def validate(view: Any) -> None:
                    if (self.host.simulation.run_state.value == "stopped") != authored:
                        raise ValueError("Simulation state changed before the transform applied")

                worker = world.commands if authored else world.manipulation_worker
                commands = GestureCommands(
                    worker,
                    apply,
                    columns=(
                        ("omni:xform", "omni:resetXformStack", "xformOpOrder", "xformOp:transform")
                        if authored
                        else ("live-pose",)
                    ),
                    validate=validate,
                )
                future = commands.submit(owner, body)
        except (ValueError, TypeError) as error:
            raise ServiceError(HTTPStatus.CONFLICT, "manipulation_rejected", str(error)) from error
        # Wait outside the world gate so replacement and participant activation remain free to proceed.
        # Fast activations return their receipt in one round trip; busy workers retain the polling path.
        try:
            result = future.result(timeout=0.05)
        except TimeoutError:
            pass
        except Exception as error:  # noqa: BLE001 - queued command failures are receipts
            return {"state": "failed", "error": str(error)}, HTTPStatus.OK
        else:
            return {**result, "state": "applied"}, HTTPStatus.OK
        return {
            "accepted": True,
            "command_id": body["command_id"],
            "generation": body["generation"],
            "at_ns": None,
        }, HTTPStatus.ACCEPTED

    def receipt(self, request: Any) -> dict[str, Any]:
        """Read an owner-scoped command receipt; another generation has no matching command.

        Args:
            request: Request containing the operation parameters.

        Returns:
            Command state, or ``unknown`` when no command matches.

        Raises:
            ReloadingError: If no world is open, or one is being loaded or replaced.
        """
        with self.host.simulation.reading(wait=False) as world:
            if request.param("generation") != str(self.host.simulation.progress.generation):
                return {"state": "unknown"}
            worker = world.commands if request.param("authoring") == "true" else world.manipulation_worker
            if worker is None:
                return {"state": "unknown"}
            result = worker.ledger.status(json.dumps([request.session.session_id, request.param("id", "")]))
            if "result" in result:
                result.update(result.pop("result"))
            return result

    def author_receipt(self, request: Any) -> dict[str, Any]:
        """Return an owner-scoped export receipt.

        Args:
            request: Request containing the operation parameters.

        Returns:
            Export receipt state.
        """
        return self._authoring_commands.status(f"{request.session.session_id}:{request.param('id', '')}")

    def author(self, request: Any) -> tuple[dict[str, Any], HTTPStatus]:
        """Queue a stopped-only export at the explicitly requested immediate time.

        Args:
            request: Request containing the operation parameters.

        Returns:
            Receipt body and HTTP status.

        Raises:
            ServiceError: With status 400 if ``Content-Length`` is malformed, the body is not valid JSON or not
                a JSON object, or the command identifier, ``at_ns``, action, or generation is invalid; with status
                413 if the body is too large; or with status 409 if the command key is longer than 128 UTF-8
                bytes, the command identifier was reused for a different request, or too many commands are
                pending.
            ValueError: If the body contains a non-finite number.
        """
        body = request.json()
        identifier = body.get("command_id")
        if not isinstance(identifier, str) or not 1 <= len(identifier) <= 64:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_command", "A command identifier is required")
        if "at_ns" not in body or body["at_ns"] is not None:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_time", "Authoring requires at_ns: null")
        if body.get("action") != "save":
            raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_action", "Expected save")
        if type(body.get("generation")) is not int:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_generation", "An integer generation is required")
        key = f"{request.session.session_id}:{identifier}"
        signature = json.dumps(body, sort_keys=True, allow_nan=False)
        try:
            receipt, first = self._authoring_commands.reserve(key, signature)
        except ValueError as error:
            raise ServiceError(HTTPStatus.CONFLICT, "command_conflict", str(error)) from error
        if first:
            try:
                with self.host.simulation.reading(wait=False) as world:
                    authoring = world.authoring
                    if not self.host._stage_writes or authoring is None:
                        raise ValueError("Durable authoring is unavailable")
                    if body.get("generation") != self.host.simulation.progress.generation:
                        raise ValueError("The scene changed")

                    def apply(view: Any) -> None:
                        if self.host.simulation.run_state.value != "stopped":
                            raise ValueError("Stop the simulation before authoring")
                        authoring.require_idle()
                        authoring.export(body["path"])

                    future = world.commands.submit_command(
                        key, signature, ("authoring-export",), apply, fail_closed=False
                    )

                    def completed(result: Any) -> None:
                        try:
                            receipt.set_result({"activation_time_ns": str(result.result()), "sim_time_ns": 0})
                        except Exception as error:
                            receipt.set_exception(error)

                    future.add_done_callback(completed)
            except Exception as error:
                receipt.set_exception(error)
        return {"accepted": True, "command_id": identifier, "at_ns": None}, HTTPStatus.ACCEPTED
