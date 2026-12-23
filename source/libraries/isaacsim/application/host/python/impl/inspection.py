# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Reduced-rate, world-scoped property snapshots captured after physics."""

from __future__ import annotations

import math
from collections.abc import Callable
from typing import TYPE_CHECKING, Any

import numpy as np
from isaacsim.application.host.impl.gizmo_capture import world_matrix
from isaacsim.application.host.impl.stage_access import InternedText
from isaacsim.common.exceptions import StatusError
from isaacsim.common.profiling import ovpc
from isaacsim.viewports.authoring import PropertyInspection as InspectionCore
from isaacsim.viewports.authoring import read_capture_value

if TYPE_CHECKING:
    from isaacsim.context.local import LocalContext


class PropertyInspection:
    """Sample session-owned selections on a borrowed inspection participant.

    Args:
        worker: Dedicated participant attached after physics and before rendering.
        bodies: Rigid bodies whose live world matrices come from physics.
        local_context: Owning local context used for live physics reads inside this participant.
        clock: Monotonic clock in seconds used to expire disconnected inspectors, or None for the native steady
            clock.
        authoring: Returns the world's authoring session, or None. Its declared types tell text the runtime holds
            as interned identifiers from ``uint64`` values; the runtime stage resolves the identifiers.
    """

    def __init__(
        self,
        worker: Any,
        bodies: set[str],
        local_context: LocalContext,
        *,
        clock: Callable[[], float] | None = None,
        authoring: Callable[[], Any] | None = None,
    ) -> None:
        self._authoring = authoring
        self._local_context = local_context
        self._worker = worker
        self._bodies = bodies
        self._core = InspectionCore(clock=clock)
        self._entities: dict[str, Any] = {}
        worker.add_reader("properties", self.capture)

    def request(self, owner: str, paths: list[str], names: list[str], *, refresh: bool = False) -> dict[str, Any]:
        """Renew bounded inspection demand and return the last completed snapshot.

        Args:
            owner: Authenticated session identity.
            paths: Selected absolute prim paths; empty releases this client's demand.
            names: Attribute names to sample alongside the live world pose.
            refresh: Schedule one activation while paused, without advancing physics.

        Returns:
            Immutable-to-the-caller snapshot, or a pending state for a new selection.

        Raises:
            ValueError: If ``paths`` is not a list of at most 32 absolute prim paths of at most 1024 characters, or
                ``names`` is not a list of at most 256 nonempty attribute names of at most 256 characters.
        """
        if (
            not isinstance(paths, list)
            or len(paths) > 32
            or any(not isinstance(path, str) or not path.startswith("/") or len(path) > 1024 for path in paths)
        ):
            raise ValueError("Inspection requires at most 32 absolute prim paths")
        if (
            not isinstance(names, list)
            or len(names) > 256
            or any(not isinstance(name, str) or not name or len(name) > 256 for name in names)
        ):
            raise ValueError("Inspection requires at most 256 attribute names")
        snapshot, wake = self._core.request(owner, paths, names, refresh)
        if wake:
            # Keep paused worlds advancing presentation only until this sampler runs.
            self._worker.submit(owner, "inspection", lambda view: None)
        return snapshot

    def capture(self, view: Any) -> dict[str, Any]:
        """Publish coherent property values from this participant's activation view.

        Args:
            view: Orchestration view at the inspection participant's time.

        Returns:
            Number of active inspectors, for participant diagnostics.
        """
        demands = self._core.collect()
        selected = {path for demand in demands for path in demand.paths}
        self._entities = {path: entity for path, entity in self._entities.items() if path in selected}
        for demand in demands:
            try:
                self._core.publish(demand, self._capture_selection(view, demand))
            except Exception as error:  # noqa: BLE001 - isolate adapter failures between inspection clients
                self._core.publish(demand, {"state": "error", "message": str(error)})
        return {"selections": len(demands)}

    @ovpc.profile(
        name="PropertyInspection._capture_selection",
        category="isaacsim.application.host",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def _capture_selection(self, view: Any, demand: Any) -> dict[str, Any]:
        """Sample one selection; the caller publishes failures and releases its pending wake.

        Args:
            view: Simulation view or viewport being inspected.
            demand: Current property inspection demand.

        Returns:
            Captured attribute values and world poses for the selection.
        """
        paths = demand.paths
        objects = {path: {"values": {}, "pose": None, "transform": None} for path in paths}
        authoring = self._authoring() if self._authoring is not None else None
        declared: dict[str, dict[str, Any]] = {}

        def sample(path: str, name: str, value: Any) -> Any:
            # OVStage interns string values as uint64 identifiers without a text semantic. The declared type tells
            # them from uint64 values, and the runtime stage resolves them to its current text.
            if authoring is not None and getattr(value, "dtype", None) == np.uint64:
                if path not in declared:
                    declared[path] = authoring.attributes(path)
                text = decoder.decode(value, declared[path].get(name, {}).get("type_name"))
                if text is not None:
                    value = text
            return self._describe(name, value)

        with InternedText(self._local_context) as decoder:
            for name in demand.names:
                try:
                    # Cross the orchestration/tensor boundary once per column, not per object.
                    values = view.read(paths, name)
                    if hasattr(values, "numpy"):
                        values = values.numpy()
                    for path, value in zip(paths, values, strict=True):
                        objects[path]["values"][name] = sample(path, name, value)
                except (StatusError, RuntimeError, ValueError, IndexError, KeyError):
                    # Mixed selections can contain missing attributes. Preserve valid objects.
                    for path in paths:
                        try:
                            objects[path]["values"][name] = sample(path, name, read_capture_value(view, path, name))
                        except (StatusError, RuntimeError, ValueError, IndexError, KeyError):
                            continue
        for path in paths:
            if path in self._bodies:
                # USD velocity attributes are initial conditions, not the engine's current state.
                # Sample on the participant thread and keep USD angular units (degrees/second).
                values = objects[path]["values"]
                values.update({"physics:velocity": None, "physics:angularVelocity": None})
                try:
                    from isaacsim.client.prims.physics import RigidBody

                    if path not in self._entities:
                        self._entities[path] = RigidBody(self._local_context, [path])
                    linear, angular = self._entities[path].get_velocities()
                    values["physics:velocity"] = linear.numpy()[0].tolist()
                    values["physics:angularVelocity"] = np.rad2deg(angular.numpy()[0]).tolist()
                except (StatusError, RuntimeError, ValueError, IndexError, KeyError):
                    pass  # Do not present initial velocities as live values when physics cannot supply them.
            objects[path]["pose"], objects[path]["transform"] = self.read_pose(view, path, self._bodies)
        return {"state": "ready", "time_ns": str(view.current_time), "objects": objects}

    @staticmethod
    def read_pose(view: Any, path: str, bodies: set[str] | None = None) -> tuple[Any, Any]:
        """Read a prim's world pose and its decomposed transform for the property pane.

        Args:
            view: Simulation view or context to read.
            path: Absolute prim path.
            bodies: Rigid bodies whose world matrices come from physics.

        Returns:
            ``{"position", "orientation"}`` and ``{"matrix", "position", "rotation", "scale"}``, or two ``None``
            when the prim or its transform cannot be read.
        """
        try:
            # Validate existence; absent ancestors must not fabricate an identity pose.
            view.read([path], "usd-prim-type")
            matrix = world_matrix(view, path, bodies)
            from pxr import Gf

            transform = Gf.Transform(Gf.Matrix4d(*matrix.reshape(-1)))
            rotation = transform.GetRotation().GetQuat()
            angles = transform.GetRotation().Decompose(Gf.Vec3d.ZAxis(), Gf.Vec3d.YAxis(), Gf.Vec3d.XAxis())
        except (StatusError, RuntimeError, ValueError, IndexError, KeyError):
            return None, None
        pose = {"position": matrix[3, :3].tolist(), "orientation": [*rotation.GetImaginary(), rotation.GetReal()]}
        return pose, {
            "matrix": matrix.reshape(-1).tolist(),
            "position": list(transform.GetTranslation()),
            "rotation": list(reversed(angles)),
            "scale": list(transform.GetScale()),
        }

    @staticmethod
    def _describe(name: str, value: Any) -> Any:
        if isinstance(value, np.generic):
            value = value.item()
        if isinstance(value, np.ndarray):
            value = value.item() if value.ndim == 0 else value.reshape(-1).tolist()
        if isinstance(value, list):
            if name == "camera":
                return value[0] if value else ""
            items = [repr(item) if isinstance(item, float) and not math.isfinite(item) else item for item in value]
            return {"elided": True, "length": len(items), "head": items[:16]} if len(items) > 16 else items
        return repr(value) if isinstance(value, float) and not math.isfinite(value) else value
