# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Per-viewport binding and published camera pose state.

The client computes navigation poses and publishes them through the data API. This rig retains orbit state for
viewport discovery and restoration. The renderer reads ``omni:xform``; writing
``xformOp:*`` attributes alone does not move a rendered prim. Binding a scene camera retargets the RenderProduct's
``camera`` relationship. Client navigation changes that scene camera's runtime pose for every
client, which needs the authoring role.
"""

from __future__ import annotations

import contextlib
import threading
import uuid
from collections import Counter
from collections.abc import Callable, Sequence
from concurrent.futures import Future
from typing import TYPE_CHECKING, Any

import numpy as np
from isaacsim.application.host.impl.external_client import ExternalWrite, validate_writes
from isaacsim.application.host.impl.scene_commands import CommandRejectedError
from isaacsim.application.host.impl.stage_access import (
    LOCAL_MATRIX_ATTRIBUTE,
    RESET_XFORM_STACK_ATTRIBUTE,
    reset_pose_columns,
)
from isaacsim.application.host.impl.transport import ReloadingError
from isaacsim.common.logging import Logger
from isaacsim.viewports.authoring import (
    OrbitCamera,
    standard_view_angles,
)

if TYPE_CHECKING:
    from isaacsim.application.host.impl.run_loop import SimulationHost
    from isaacsim.application.host.impl.stage_access import StageAccess
    from isaacsim.application.host.impl.world import World

__all__ = ["CameraRig"]

_LOGGER = Logger(__name__)


#: Orbit defaults of a free camera.
DEFAULT_TARGET = (0.0, 0.0, 0.0)
DEFAULT_DISTANCE = 15.0


class CameraRig:
    """Orbit-camera state of one viewport. Thread-safe.

    Args:
        host: The simulation host.
        stage: Stage access, for poses and transform orders.
        product: RenderProduct this viewport renders.
        free_camera: Viewer-owned camera prim.
        standard_view: Initial built-in view.
        world_up: Stage up axis.
        distance: Initial orbit radius, in stage units.
        bind_product: Rebind the viewer product when selecting a scene camera. Disable for direct scene outputs.
        is_private_camera: Predicate identifying cameras reserved by the application.
    """

    def __init__(
        self,
        host: SimulationHost,
        stage: StageAccess,
        *,
        product: str,
        free_camera: str,
        standard_view: str = "perspective",
        world_up: tuple[float, float, float] = (0.0, 0.0, 1.0),
        distance: float = DEFAULT_DISTANCE,
        bind_product: bool = True,
        is_private_camera: Callable[[str], bool] | None = None,
    ) -> None:
        self._host = host
        self._stage = stage
        self.product = product
        self.free_camera = free_camera
        self._bind_product = bind_product
        self._is_private_camera = is_private_camera
        self._lock = threading.Lock()
        # Serializes whole operations, so concurrent requests cannot lose an update between compute and write.
        self._operation_lock = threading.RLock()
        self._world_up = world_up
        azimuth, elevation = standard_view_angles(standard_view)
        self._camera = OrbitCamera(DEFAULT_TARGET, float(distance), azimuth, elevation, world_up)
        self._standard_view = standard_view
        self._free_pose: tuple[OrbitCamera, str] | None = None
        self._bound = ""

    def reset(self, *, world_up: tuple[float, float, float], distance: float, standard_view: str) -> None:
        """Return to the free camera at a built-in view, for a newly opened scene.

        Args:
            world_up: The scene's up axis.
            distance: Orbit radius in stage units.
            standard_view: Built-in view to start from.
        """
        azimuth, elevation = standard_view_angles(standard_view)
        with self._operation_lock, self._lock:
            self._world_up = tuple(world_up)
            self._camera = OrbitCamera(DEFAULT_TARGET, float(distance), azimuth, elevation, self._world_up)
            self._standard_view = standard_view
            self._free_pose = None
            self._bound = ""

    @property
    def bound_camera(self) -> str:
        """The scene camera this viewport looks through, or ``""`` for its free camera."""
        with self._lock:
            return self._bound

    def restore(self, world: World) -> None:
        """Write this rig's pose and binding into a new world before its first frame.

        Args:
            world: Open simulation world owning the stage and participants.
        """
        CameraRig.restore_all(world, [self])

    @staticmethod
    def restore_all(world: World, rigs: Sequence[CameraRig]) -> None:
        """Write the poses and bindings of several rigs into a new world before its first frame.

        All rigs publish in the same activation, so every viewport's first frame shows its own camera. Separate
        writes of the same columns would publish one rig per activation.

        Args:
            world: Open simulation world owning the stage and participants.
            rigs: Rigs to restore, in a fixed order, each with its own free camera and product.

        Raises:
            ValueError: Two rigs share a free camera or product; one batch cannot write the same prim twice.
        """
        if not rigs:
            return
        for kind, paths in (
            ("free camera", [rig.free_camera for rig in rigs]),
            ("product", [rig.product for rig in rigs]),
        ):
            shared = sorted(path for path, count in Counter(paths).items() if count > 1)
            if shared:
                raise ValueError(
                    f"restored rigs must not share a free camera or product; shared {kind}: {', '.join(shared)}"
                )
        with contextlib.ExitStack() as stack:
            for rig in rigs:
                stack.enter_context(rig._operation_lock)
            # A new scene resets every rig, so only a restore that keeps a bound camera needs the stage walk.
            bound = any(rig._bound for rig in rigs)
            # Every rig of a world shares its stage access, so one lookup serves them all.
            scene_cameras = set(rigs[0]._stage.scene_cameras(world)) if bound else set()
            states = [rig._restore_state(scene_cameras) for rig in rigs]
            _write_free_poses(world, [(rig.free_camera, camera) for rig, (camera, _) in zip(rigs, states, strict=True)])
            _write_bindings(world, [(rig.product, binding) for rig, (_, binding) in zip(rigs, states, strict=True)])

    def _restore_state(self, scene_cameras: set[str]) -> tuple[OrbitCamera, str]:
        """Drop a binding to a camera the new world lacks, and return the free pose and the camera to bind.

        Args:
            scene_cameras: Scene cameras of the new world.

        Returns:
            The free camera's pose and the camera the product renders through.
        """
        with self._lock:
            if self._bound and self._bound not in scene_cameras:
                self._bound = ""
                if self._free_pose is not None:
                    self._camera, self._standard_view = self._free_pose
            bound, camera = self._bound, self._camera
        pose = camera if not bound else self._free_pose_camera()
        return pose, self._binding_target(bound or self.free_camera)

    def _binding_target(self, camera_path: str) -> str:
        """Return the camera the product renders through when binding ``camera_path``.

        Args:
            camera_path: Camera to bind.

        Returns:
            ``camera_path``, or the free camera for a rig that does not bind its product to scene cameras.
        """
        return camera_path if self._bind_product else self.free_camera

    def prepare_data_pose(self, writes: Any) -> Callable[[], None]:
        """Validate a spectator pose and return its presentation-state publication callback.

        Args:
            writes: World matrix, focus distance, and true reset-stack columns decoded from a data write.

        Returns:
            Callback to retain the published pose across world replacement.

        Raises:
            ValueError: The matrix, focus distance, or reset-stack value is invalid.
            KeyError: A required matrix or focus-distance column is missing.
        """
        columns = {item.attribute: item for item in writes}
        reset = columns.get(RESET_XFORM_STACK_ATTRIBUTE)
        if reset is None or not bool(reset.values[0]):
            raise ValueError("Spectator poses require omni:resetXformStack=true")
        matrix = np.asarray(columns[LOCAL_MATRIX_ATTRIBUTE].values, dtype=np.float64).reshape(4, 4)
        distance = float(columns["focusDistance"].values[0])
        if not OrbitCamera.MIN_DISTANCE <= distance <= OrbitCamera.MAX_DISTANCE:
            raise ValueError("Spectator focusDistance is outside navigation limits")
        if not np.allclose(matrix[:, 3], [0, 0, 0, 1]):
            raise ValueError("Spectator pose must be an affine matrix")
        camera = OrbitCamera.from_matrix(matrix.reshape(-1), world_up=self._world_up, distance=distance)
        standard = next(
            (
                name
                for name in ("perspective", "top", "front", "left", "right")
                for azimuth, elevation in [standard_view_angles(name)]
                if np.isclose(camera.azimuth_deg, azimuth % 360) and np.isclose(camera.elevation_deg, elevation)
            ),
            "perspective",
        )

        def publish() -> None:
            with self._lock:
                if self._bound:
                    self._free_pose = (camera, standard)
                else:
                    self._camera = camera
                    self._standard_view = standard

        return publish

    def require_scene_navigation(self, path: str) -> None:
        """Check that this viewport still has the requested scene camera bound.

        Args:
            path: Scene camera targeted by a pending data write.

        Raises:
            ValueError: The viewport is no longer bound to this camera.
        """
        with self._lock:
            self._check_scene_navigation(path)

    def _check_scene_navigation(self, path: str) -> None:
        if not path or self._bound != path:
            raise ValueError("The viewport is no longer bound to this camera")

    def prepare_scene_pose(self, view: Any, write: Any) -> Callable[[], None]:
        """Prepare a local scene-camera pose without changing its lens or transform stack.

        Args:
            view: Activation-scoped participant view used for publication.
            write: Validated local matrix column for the bound camera.

        Returns:
            Callback that rechecks the binding under the camera lock before publishing the pose.
            If the binding changed, the callback raises ``CommandRejectedError`` wrapping ``ValueError``
            before writing; publication errors propagate unchanged.

        Raises:
            ValueError: The pose is not affine or the viewport is no longer bound to the camera.
        """
        path = write.paths[0]
        self.require_scene_navigation(path)
        local = np.asarray(write.values, dtype=np.float64).reshape(4, 4)
        if not np.allclose(local[:, 3], [0, 0, 0, 1]):
            raise ValueError("Camera pose must be an affine matrix")

        def publish() -> None:
            with self._lock:
                try:
                    self._check_scene_navigation(path)
                except ValueError as error:
                    raise CommandRejectedError(error) from error
                view.write([path], LOCAL_MATRIX_ATTRIBUTE, write.values)

        return publish

    def cameras(self) -> dict[str, Any]:
        """Return this viewport's camera identities, selected built-in view, and orbit up axis.

        Returns:
            Current and free-camera paths, built-in view name, projection kind, and the up axis that clients must
            orbit around so restored poses match their navigation.
        """
        with self._lock:
            return {
                "active": self._bound or self.free_camera,
                "free": self.free_camera,
                "view": self._standard_view,
                "orthographic": False,
                "world_up": [float(component) for component in self._world_up],
            }

    def apply(self, operations: dict[str, Any]) -> None:
        """Change the viewport's camera binding.

        Args:
            operations: A binding update. Navigation poses use the data API.

        Raises:
            ValueError: The operation is unsupported or its binding is invalid.
        """
        if not isinstance(operations, dict) or set(operations) - {"bind"}:
            raise ValueError("Camera navigation uses world-state writes; only bind is supported here")
        with self._operation_lock:
            if "bind" in operations:
                self._bind(operations["bind"])

    def _free_pose_camera(self) -> OrbitCamera:
        with self._lock:
            return self._free_pose[0] if self._free_pose is not None else self._camera

    def _bind(self, path: Any) -> None:
        target = str(path or "")
        with self._host.reading() as world:
            if target and target != self.free_camera:
                if self._is_private_camera is not None and self._is_private_camera(target):
                    raise ValueError("Another viewport owns that free camera")
                if target not in self._stage.scene_cameras(world):
                    raise ValueError(f"{target} is not a camera of this stage")
                with self._lock:
                    if not self._bound:
                        self._free_pose = (self._camera, self._standard_view)
                    self._bound = target
                self._write_binding(world, target)
            else:
                with self._lock:
                    if self._free_pose is not None:
                        self._camera, self._standard_view = self._free_pose
                    self._free_pose = None
                    self._bound = ""
                    camera = self._camera
                self._write_free_pose(world, camera)
                self._write_binding(world, self.free_camera)

    def _write_free_pose(self, world: World, camera: OrbitCamera) -> None:
        _write_free_poses(world, [(self.free_camera, camera)])

    def _write_binding(self, world: World, camera_path: str) -> None:
        _write_bindings(world, [(self.product, self._binding_target(camera_path))])


def _writable_indices(view: Any, batch: Sequence[ExternalWrite]) -> tuple[list[int], list[str]]:
    """Validate each row of a batch on its own, so one camera that cannot take the write does not reject the others.

    Args:
        view: Activation-scoped data view.
        batch: Columns that share their paths, one row per path.

    Returns:
        Indices of the rows that validated, in order, and each rejected path with its reason.
    """
    writable, rejected = [], []
    for index, path in enumerate(batch[0].paths):
        try:
            validate_writes(
                view, [ExternalWrite((path,), write.attribute, write.values[[index]], write.kind) for write in batch]
            )
        except Exception as error:  # noqa: BLE001 - a missing or incompatible camera is skipped, not fatal
            rejected.append(f"{path} ({error})")
            continue
        writable.append(index)
    return writable, rejected


def _log_failure(future: Future, operation: str) -> None:
    """Log a failed camera write, whose future no caller waits on.

    Args:
        future: Completed write.
        operation: What the write did.
    """
    error = future.exception() if not future.cancelled() else None
    # A closed queue fails pending writes when the world is replaced or stops, and a failed fail-closed command fails
    # the others in its batch, which it reports itself; neither is a camera failure.
    if error is not None and not isinstance(error, ReloadingError):
        _LOGGER.warning(f"Could not {operation}: {error}")


def _write_free_poses(world: World, poses: Sequence[tuple[str, OrbitCamera]]) -> None:
    """Publish free-camera poses in one external write; cameras the stage lacks or rejects are skipped.

    Args:
        world: Open simulation world.
        poses: Free camera path and orbit pose of each camera.
    """
    paths = tuple(path for path, _ in poses)
    matrices = np.asarray([camera.matrix() for _, camera in poses], dtype=np.float64).reshape(len(poses), 16)
    distances = np.asarray([camera.distance for _, camera in poses], dtype=np.float32)
    resets = np.ones(len(poses), dtype=bool)
    writes = [
        ExternalWrite(paths, LOCAL_MATRIX_ATTRIBUTE, matrices, "matrix4d"),
        ExternalWrite(paths, "focusDistance", distances, "float"),
        ExternalWrite(paths, RESET_XFORM_STACK_ATTRIBUTE, resets, "bool"),
    ]

    def prepare(view: Any, batch: Any) -> Callable[[], None]:
        # One missing or incompatible camera must not keep the other viewports at their default pose.
        kept, rejected = _writable_indices(view, batch)
        if rejected:
            _LOGGER.warning(f"Skipping the poses of free cameras that cannot be written: {', '.join(rejected)}")
        kept_paths = [paths[index] for index in kept]
        columns = reset_pose_columns(view, kept_paths, matrices[kept]) if kept_paths else []

        def publish() -> None:
            for column_paths, attribute, values in columns:
                view.write(column_paths, attribute, values)
            if kept_paths:
                view.write(kept_paths, "focusDistance", distances[kept])

        return publish

    # Restoration and client navigation share one queue so their pose writes cannot collide at the same time.
    world.external_client.write(writes, prepare=prepare).add_done_callback(
        lambda future: _log_failure(future, "restore free camera poses")
    )


def _write_bindings(world: World, bindings: Sequence[tuple[str, str]]) -> None:
    """Point RenderProducts at their cameras in one command; products the stage lacks are skipped.

    Args:
        world: Open simulation world.
        bindings: RenderProduct path and camera path of each binding.
    """
    products = [product for product, _ in bindings]
    cameras = [[camera] for _, camera in bindings]
    if len(bindings) == 1:
        # A later binding of the same product replaces this one before it publishes.
        world.commands.submit(
            products[0], "camera", lambda view: view.write(products, "camera", cameras)
        ).add_done_callback(lambda future: _log_failure(future, "bind the viewport camera"))
        return

    def apply(view: Any) -> None:
        # Each product is written alone, so one the stage lacks fails only its own binding.
        failed = []
        for product, camera in zip(products, cameras, strict=True):
            try:
                view.write([product], "camera", [camera])
            except Exception as error:  # noqa: BLE001 - a missing product is skipped, not fatal
                failed.append(f"{product} ({error})")
        if failed:
            _LOGGER.warning(
                f"Skipping the camera bindings of RenderProducts that could not be written: {', '.join(failed)}"
            )

    # Several products publish together; a command is never replaced, so a later binding of one of them follows it.
    # Not fail-closed: apply writes each product alone and skips one that fails, so a partial restore is intended,
    # and an unexpected error should be logged rather than stop the simulation.
    identifier = f"camera-bindings-{uuid.uuid4().hex}"
    world.commands.submit_command(identifier, identifier, ("camera",), apply, fail_closed=False).add_done_callback(
        lambda future: _log_failure(future, "restore camera bindings")
    )
