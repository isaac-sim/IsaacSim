# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Coordinate live group poses while retaining a native lease for every member."""

from __future__ import annotations

import hashlib
from collections import OrderedDict
from typing import Any

import numpy as np
from isaacsim.common.profiling import ovpc
from isaacsim.viewports.authoring import pose_values, rotation, world_matrix


class SelectionManipulation:
    """Add shared-pivot gestures to an existing live controller on its owning worker.

    Args:
        live: Native live manipulation controller.
        authoring: Scene authoring session used to resolve hierarchy and geometry bounds.
    """

    def __init__(self, live: Any, authoring: Any) -> None:
        self.live = live
        self.backend = live.backend
        self.authoring = authoring
        self._groups: dict[tuple[str, str], dict[str, Any]] = {}
        self._gestures: OrderedDict[tuple[str, str], None] = OrderedDict()

    def tick(self, view: Any) -> dict:
        """Refresh native leases and retire expired group records.

        Args:
            view: Active manipulation participant view.

        Returns:
            Paths held by the native controller.
        """
        self._expire(view)
        return self.live.tick(view)

    def _expire(self, view: Any) -> dict:
        """Retire expired groups without publishing poses before this activation's commands.

        Args:
            view: Active manipulation view for releasing surviving group members.

        Returns:
            Remaining held paths.
        """
        result = self.live.release_expired()
        held = set(result["held"])
        for key, group in list(self._groups.items()):
            if not set(group["roots"]).issubset(held):
                for index, path in enumerate(group["roots"]):
                    if path in held:
                        self.live.apply(key[0], self._member(group, index, "end", group["sequence"] + 1), view)
                        held.remove(path)
                del self._groups[key]
        return {**result, "held": sorted(held)}

    @staticmethod
    def _member(group: dict, index: int, action: str, sequence: int) -> dict:
        return {
            "path": group["roots"][index],
            "gesture": group["gestures"][index],
            "action": action,
            "sequence": sequence,
        }

    @ovpc.profile(
        name="SelectionManipulation.apply", category="isaacsim.application.host", modes=ovpc.InstrumentationMode.NVTX
    )
    def apply(self, owner: str, body: dict, view: Any) -> dict:
        """Validate and apply a group command in one manipulation activation.

        Args:
            owner: Authenticated client identifier.
            body: Ordered gesture with paths, action, and optional group pose.
            view: Active manipulation participant view.

        Returns:
            Current group pivot position and orientation.

        Raises:
            ValueError: A member is unsupported, busy, or the gesture expired.
        """
        from pxr import Gf

        if "scale" in body:
            raise ValueError("Live group scaling is unsupported")
        key = (owner, body["gesture"])
        # tick() flushes paused world matrices. Run it only after the command batch,
        # or an update would publish the old and new pose in the same activation.
        held = set(self._expire(view)["held"])
        action, sequence = body["action"], body["sequence"]
        if action == "begin":
            if key in self._groups or key in self._gestures:
                raise ValueError("This group gesture already began; use a new gesture identifier")
            frame = self.authoring.selection_frame(body["paths"])
            roots = frame["roots"]
            if any(path not in self.backend.paths for path in roots):
                raise ValueError("Every group member must be an independent dynamic body")
            if held.intersection(roots):
                raise ValueError("A group member is already being manipulated")
            matrices = {path: world_matrix(view, path, set(self.backend.paths)) for path in body["paths"]}
            # Reject an invalid transform before any member begins; the pivot comes from the members' begin poses.
            for matrix in matrices.values():
                rotation(matrix)
            group = {
                "paths": list(body["paths"]),
                "roots": roots,
                "gestures": [hashlib.sha256(f'{body["gesture"]}:{path}'.encode()).hexdigest() for path in roots],
                "initial": [],
                "sequence": sequence,
            }
            try:
                for index in range(len(roots)):
                    group["initial"].append(self.live.apply(owner, self._member(group, index, "begin", sequence), view))
                # Members begin from their latest filed poses, which the published poses show only once physics
                # applies them: move each selected path's published matrix by its root's published-to-begin offset.
                offsets = {}
                for root, initial in zip(roots, group["initial"], strict=True):
                    x, y, z, w = map(float, initial["orientation"])
                    begun = np.eye(4)
                    begun[:3, :3] = np.asarray(Gf.Matrix3d(Gf.Quatd(w, Gf.Vec3d(x, y, z))))
                    begun[3, :3] = initial["position"]
                    # The rotation selection_frame takes from a matrix, which holds for tiny scales too.
                    published = np.eye(4)
                    published[:3, :3] = rotation(matrices[root])
                    published[3, :3] = matrices[root][3, :3]
                    offsets[root] = np.linalg.inv(published) @ begun
                for path, matrix in matrices.items():
                    root = max((root for root in roots if path == root or path.startswith(f"{root}/")), key=len)
                    matrices[path] = matrix @ offsets[root]
                pivot = np.asarray(self.authoring.selection_frame(body["paths"], matrices)["matrix"]).reshape(4, 4)
                q = Gf.Matrix3d(*pivot[:3, :3].reshape(-1)).ExtractRotation().GetQuat()
                group.update(pivot=pivot, position=pivot[3, :3].tolist(), orientation=[*q.GetImaginary(), q.GetReal()])
            except Exception as acquisition_error:
                try:
                    for index in range(len(group["initial"])):
                        self.live.apply(owner, self._member(group, index, "cancel", sequence + 1), view)
                except Exception as error:
                    self.backend.world.simulation.fail(f"Group acquisition rollback failed; reset required: {error}")
                # The failed native begin may already have changed this body's velocity or pose.
                # Only completed acquisitions have a cancellation receipt, so rollback cannot prove recovery.
                self.backend.world.simulation.fail(f"Selection acquisition failed; reset required: {acquisition_error}")
                raise
            self._groups[key] = group
            # Each group starts at least one native member gesture, so retaining the same
            # number of group identifiers covers the native history even after retirement.
            self._gestures[key] = None
            if len(self._gestures) > self.live.gesture_history_limit:
                self._gestures.popitem(last=False)
            return {"position": group["position"], "orientation": group["orientation"]}
        group = self._groups.get(key)
        if group is None or group["paths"] != body["paths"]:
            raise ValueError("The group gesture expired or belongs to another client")
        if sequence <= group["sequence"]:
            raise ValueError("Manipulation sequence must increase")
        poses = []
        if action == "update":
            position, orientation = pose_values(body["position"], body["orientation"])
            x, y, z, w = map(float, orientation[0])
            desired = np.asarray(Gf.Matrix3d(Gf.Quatd(w, Gf.Vec3d(x, y, z))))
            delta = group["pivot"][:3, :3].T @ desired
            for initial in group["initial"]:
                x, y, z, w = map(float, initial["orientation"])
                rotated = np.asarray(Gf.Matrix3d(Gf.Quatd(w, Gf.Vec3d(x, y, z)))) @ delta
                q = Gf.Matrix3d(*rotated.reshape(-1)).ExtractRotation().GetQuat()
                point = (np.asarray(initial["position"]) - group["pivot"][3, :3]) @ delta + position[0]
                poses.append({"position": point.tolist(), "orientation": [*q.GetImaginary(), q.GetReal()]})
        try:
            for index in range(len(group["roots"])):
                command = self._member(group, index, action, sequence)
                self.live.apply(owner, command | (poses[index] if poses else {}), view)
        except Exception as error:
            self.backend.world.simulation.fail(f"Group pose publication failed; reset required: {error}")
            raise
        group["sequence"] = sequence
        if action == "update":
            group["position"], group["orientation"] = position[0].tolist(), orientation[0].tolist()
        if action in ("cancel", "end"):
            del self._groups[key]
        return {"position": group["position"], "orientation": group["orientation"]}
