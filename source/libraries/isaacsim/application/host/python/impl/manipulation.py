# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Physics pose adapter borrowing the application world lifetime."""

from __future__ import annotations

from typing import Any

import numpy as np


class RigidBodyPoseBackend:
    """Manipulate independent dynamic bodies through the public physics rigid-body API.

    Args:
        paths: Allowlist excluding articulated, jointed, and kinematic bodies.
        world: Owning world; entity operations require a manipulation participant activation, except
            :meth:`file_held`, which the world calls on the run-loop thread as it resumes.

    Example:

        .. code-block:: python

            from isaacsim.application.host.impl.manipulation import RigidBodyPoseBackend

            backend = RigidBodyPoseBackend.from_stage(stage, world)
            print(sorted(backend.paths))  # Bodies available for live manipulation.
    """

    def __init__(self, paths: set[str], world: Any) -> None:
        self.paths = frozenset(paths)
        self.world = world
        self._entities: dict[str, Any] = {}
        self._paused_poses: dict[str, tuple[np.ndarray, np.ndarray]] = {}
        # While the world is not running, the latest pose and velocities of each held body; filed at resume.
        self._held: dict[str, tuple[np.ndarray, ...]] = {}
        # What was filed while running or at resume, which reads of physics do not show until physics applies it, and
        # the run's count of settled writes when the record began.
        self._filed: dict[str, tuple[np.ndarray, ...]] = {}
        self._filed_mark = 0

    @classmethod
    def from_stage(cls, stage: Any, world: Any) -> RigidBodyPoseBackend:
        """Discover independent dynamic bodies and construct their pose backend.

        Args:
            stage: Composed USD stage used to initialize the world.
            world: Owning simulation world.

        Returns:
            A backend excluding disabled, kinematic, jointed, and articulated bodies.

        Example:

            .. code-block:: python

                backend = RigidBodyPoseBackend.from_stage(stage, world)
                print("/World/Cube" in backend.paths)
        """
        from pxr import UsdPhysics

        jointed = set()
        for prim in stage.Traverse():
            if prim.IsA(UsdPhysics.Joint):
                joint = UsdPhysics.Joint(prim)
                jointed.update(map(str, (*joint.GetBody0Rel().GetTargets(), *joint.GetBody1Rel().GetTargets())))
        paths = set()
        for prim in stage.Traverse():
            if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
                continue
            api = UsdPhysics.RigidBodyAPI(prim)
            if not api.GetRigidBodyEnabledAttr().Get() or api.GetKinematicEnabledAttr().Get():
                continue
            current, articulated = prim, False
            while current and not current.IsPseudoRoot():
                articulated |= current.HasAPI(UsdPhysics.ArticulationRootAPI)
                current = current.GetParent()
            path = str(prim.GetPath())
            if not articulated and path not in jointed:
                paths.add(path)
        return cls(paths, world)

    def _entity(self, path: str) -> Any:
        if path not in self.paths:
            raise ValueError("Live manipulation requires an independent dynamic rigid body; scaling is unsupported")
        if path not in self._entities:
            from isaacsim.client.prims.physics import RigidBody

            self._entities[path] = RigidBody(self.world.local_context, [path])
        return self._entities[path]

    def capture(self, path: str) -> tuple[np.ndarray, ...]:
        """Read a supported body pose and velocities.

        Returns the pose held while paused, otherwise the last pose filed for the body until physics applied it,
        otherwise physics' pose.

        Args:
            path: Supported body path.

        Returns:
            Copies of position, xyzw orientation, linear velocity, and angular velocity arrays.

        Raises:
            ValueError: The body is outside the allowlist.

        Example:

            .. code-block:: python

                # Inside the manipulation participant activation.
                initial = backend.capture("/World/Cube")
                print(initial[0].shape, initial[1].shape)  # (1, 3) (1, 4)
        """
        entity = self._entity(path)
        if self._filed and self._settled() != self._filed_mark:
            self._filed.clear()
        held = self._held.get(path) or self._filed.get(path)
        if held is not None:
            return tuple(value.copy() for value in held)
        return tuple(value.numpy().copy() for value in (*entity.get_world_poses(), *entity.get_velocities()))

    def hold(self, path: str, position: np.ndarray, orientation: np.ndarray, view: Any) -> None:
        """Hold a pose with zero velocities while preserving authored scale.

        While the world is not running, physics is suspended: the pose is kept for :meth:`file_held` and displayed by
        :meth:`flush`, and nothing is written to physics.

        Args:
            path: Supported body path.
            position: World position with shape (1, 3).
            orientation: Unit xyzw orientation with shape (1, 4).
            view: Active manipulation participant simulation view.

        Example:

            .. code-block:: python

                from isaacsim.viewports.authoring import pose_values

                # Inside the manipulation participant activation.
                position, orientation = pose_values([0, 0, 5], [0, 0, 0, 1])
                backend.hold("/World/Cube", position, orientation, view)
                backend.flush(view)
        """
        zero = np.zeros((1, 3), dtype=np.float32)
        self._set(path, position, orientation, zero, zero)

    def _set(
        self, path: str, position: np.ndarray, orientation: np.ndarray, linear: np.ndarray, angular: np.ndarray
    ) -> None:
        entity = self._entity(path)
        values = tuple(np.array(value, dtype=np.float32) for value in (position, orientation, linear, angular))
        if self.world.running:
            entity.set_world_poses(positions=position, orientations=orientation)
            entity.set_velocities(linear_velocities=linear, angular_velocities=angular)
            self._record(path, values)
            return
        self._held[path] = values
        self._paused_poses[path] = (position.copy(), orientation.copy())

    def file_held(self) -> None:
        """File the pose and velocities of each body held while the world was not running, then forget them.

        The world calls this as it resumes, before physics does, so physics applies them before its first resumed step.
        A body that refuses its pose or velocities raises, which fails the resume as any refusal of physics does; the
        bodies filed before it keep their writes and the rest are forgotten, so the world then needs a reset.
        :meth:`capture` returns the filed pose until physics applied it. Call it on the thread that steps the
        simulation, as the backend's other methods are: whether a pose is held or written depends on the world's running
        state, which that thread changes.

        Example:

            .. code-block:: python

                # On the run-loop thread, while physics is still suspended.
                backend.file_held()
        """
        held, self._held = self._held, {}
        for path, values in held.items():
            position, orientation, linear, angular = values
            entity = self._entity(path)
            entity.set_world_poses(positions=position, orientations=orientation)
            entity.set_velocities(linear_velocities=linear, angular_velocities=angular)
            self._record(path, values)

    def _record(self, path: str, values: tuple[np.ndarray, ...]) -> None:
        # Reads of physics do not show a filed pose until physics applies it; keep it for capture() until then.
        # Read the settled count after filing: a count that moved since the record began means physics took every
        # write filed before it, so the record restarts; otherwise earlier entries are still pending and stay.
        # Independent activations do not run concurrently (simulation guide, "Current limitations"), so physics
        # cannot step between the filing and this read.
        settled = self._settled()
        if settled != self._filed_mark:
            self._filed.clear()
            self._filed_mark = settled
        self._filed[path] = values

    def _settled(self) -> int:
        # Physics takes every pending write at once, and settles at least one while the filed writes, or writes that
        # superseded them, are pending; the settled count changes only then, or when the run ends or physics detaches.
        from isaacsim.context.local import run_command_statistics

        statistics = run_command_statistics(self.world.local_context.stage_id)
        return sum(statistics[name] for name in ("applied", "failed", "dropped_at_run_end", "dropped_at_detach"))

    def flush(self, view: Any) -> None:
        """Publish accumulated paused poses to the active simulation view.

        Args:
            view: Active manipulation participant simulation view.

        Example:

            .. code-block:: python

                # After pose commands in the manipulation participant activation.
                backend.flush(view)
        """
        if not self._paused_poses:
            return
        from isaacsim.application.host.impl.stage_access import reset_pose_columns

        paths = list(self._paused_poses)
        matrices = [self._paused_matrix(path, *self._paused_poses[path], view) for path in paths]
        for columns in reset_pose_columns(view, paths, np.asarray(matrices)):
            view.write(*columns)
        self._paused_poses.clear()

    def restore(self, path: str, captured: Any, view: Any) -> None:
        """Restore captured pose and velocities when a gesture is cancelled.

        Args:
            path: Supported body path.
            captured: Position, orientation, and velocities returned by capture.
            view: Active manipulation participant simulation view.

        Example:

            .. code-block:: python

                # Inside the manipulation participant activation.
                backend.restore("/World/Cube", initial, view)
                backend.flush(view)
        """
        self._set(path, *captured)

    def _paused_matrix(self, path: str, position: np.ndarray, orientation: np.ndarray, view: Any) -> np.ndarray:
        # Physics is suspended while paused. Publish the pose for rendering as physics would,
        # without advancing physics or editing xformOp values in the authored scene.
        from pxr import Gf

        result = view.read([path], "omni:fabric:worldMatrix")
        old = np.asarray(result.numpy(), dtype=float).reshape(4, 4)
        # Preserve scale/shear independently of the new rigid rotation.
        u, singular, _ = np.linalg.svd(old[:3, :3])
        stretch = (u * singular) @ u.T
        x, y, z, w = map(float, orientation[0])
        rotation = np.array(Gf.Matrix3d(Gf.Quatd(w, Gf.Vec3d(x, y, z))))
        posed = np.eye(4)
        posed[:3, :3] = stretch @ rotation
        posed[3, :3] = position[0]
        return posed
