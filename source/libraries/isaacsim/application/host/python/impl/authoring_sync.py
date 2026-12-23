# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Apply authored USD transforms to a stopped simulation activation."""

from __future__ import annotations

from typing import Any

import numpy as np

__all__ = ["AuthoringSync"]


class AuthoringSync:
    """Synchronize authored transforms with a stopped simulation world.

    Invoke publication methods from an authoring callback inside the capture activation.

    Args:
        stage: Composed authored stage retained for this world.

    Example:

        .. code-block:: python

            from isaacsim.application.host.impl.authoring_sync import AuthoringSync

            sync = AuthoringSync(session.stage)
            print(sorted(sync.body_paths))  # Prim paths whose runtime world matrices need publication.
    """

    def __init__(self, stage: Any) -> None:
        from pxr import UsdPhysics

        self.stage = stage
        self.body_paths = frozenset(
            str(prim.GetPath()) for prim in stage.Traverse() if prim.HasAPI(UsdPhysics.RigidBodyAPI)
        )

    def publish_transform(self, view: Any, path: str, local: np.ndarray) -> None:
        """Publish an authored operation stack and refresh affected runtime transforms.

        Args:
            view: Active capture participant simulation view.
            path: Authored prim path.
            local: Row-vector local transform matrix.

        Example:

            .. code-block:: python

                # Inside the capture participant command callback, with its active `view`.
                pose = session.transform("editor", update_command,
                    apply=lambda path, local: sync.publish_transform(view, path, local))
                print(pose["position"])
        """
        from pxr import UsdGeom

        xform = UsdGeom.Xformable(self.stage.GetPrimAtPath(path))
        written = set()
        for op in xform.GetOrderedXformOps():
            name = op.GetAttr().GetName()
            if name in written:
                continue
            written.add(name)
            value = op.Get()
            if value is None:
                # A declared operation without a value, such as an unauthored ``xformOp:orient``, has nothing to
                # publish; the runtime keeps the value it loaded for it.
                continue
            if hasattr(value, "GetImaginary"):
                value = [*value.GetImaginary(), value.GetReal()]
            view.write([path], name, np.asarray(value).reshape(1, -1))
        # An unauthored operation order, as after restoring a prim that had no transform operations, reads as None.
        order = xform.GetXformOpOrderAttr().Get()
        view.write([path], "xformOpOrder", [[] if order is None else list(order)])
        if path not in self.body_paths:
            # A body's omni:xform holds its world pose, which publish_world_poses writes.
            view.write([path], "omni:xform", local.reshape(1, 16))
        self.publish_world_poses(view, path)

    def publish_world_poses(self, view: Any, path: str) -> None:
        """Refresh descendant body poses and attached cameras after an edit.

        Args:
            view: Active capture participant simulation view.
            path: Edited prim path, including the root of any affected subtree.

        Example:

            .. code-block:: python

                # After publishing a property edit and its local matrix during the capture activation.
                sync.publish_world_poses(view, "/World/Cube")
                # Attached cameras retain their runtime local poses and refresh on the next render.
        """
        for paths, name, values in self.world_pose_columns(view, [path]):
            view.write(paths, name, values)

    def world_pose_columns(
        self, view: Any, roots: list[str], *, local_paths: set[str] | frozenset[str] = frozenset()
    ) -> list[tuple[list[str], str, Any]]:
        """Collect each affected body and camera once across an authored transform batch.

        Args:
            view: Active participant view supplying runtime camera locals.
            roots: Edited subtree roots in the composed authored stage.
            local_paths: Prims whose local matrices are already being published, including bodies.

        Returns:
            Body poses, published as physics publishes them, and camera local matrices, grouped by attribute.

        Example:

            .. code-block:: python

                columns = sync.world_pose_columns(view, ["/World/A", "/World/A/B"])
                for paths, name, values in columns:
                    view.write(paths, name, values)
        """
        from isaacsim.application.host.impl.stage_access import reset_pose_columns
        from pxr import Usd, UsdGeom

        paths = sorted(
            body
            for body in self.body_paths
            if body not in local_paths and any(body == root or body.startswith(root + "/") for root in roots)
        )
        columns = []
        if paths:
            cache = UsdGeom.XformCache()
            matrices = [np.asarray(cache.GetLocalToWorldTransform(self.stage.GetPrimAtPath(body))) for body in paths]
            columns.extend(reset_pose_columns(view, paths, np.asarray(matrices)))
        cameras = sorted(
            {
                str(prim.GetPath())
                for root in roots
                for prim in Usd.PrimRange(self.stage.GetPrimAtPath(root))
                if prim.IsA(UsdGeom.Camera) and str(prim.GetPath()) != root and str(prim.GetPath()) not in local_paths
            }
        )
        if cameras:
            columns.append((cameras, "omni:xform", view.read(cameras, "omni:xform")))
        return columns
