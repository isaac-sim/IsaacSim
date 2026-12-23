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

"""Direct OvPhysX stepping and state checks for the O3dyn benchmark."""

from __future__ import annotations

from typing import Any

import numpy as np
import ovstage
import warp as wp
from isaacsim.usd.ovstage import borrow_stage
from ovphysx import PhysX
from ovphysx.types import SimObjectType


class NativePhysics:
    """Own the native engine while borrowing the benchmark's populated stage.

    Args:
        context: Populated USD context; it must outlive this engine.

    Example:

    .. code-block:: python

        >>> from native import NativePhysics

        >>> # context contains the placed O3dyn at /Robots/Robot_0 and a physics scene.
        >>> physics = NativePhysics(context)
    """

    def __init__(self, context: Any) -> None:
        self.stage = borrow_stage(context.stage_pointer)
        self.physx = PhysX()
        self._dictionary = ovstage.PathDictionary(self.stage)
        self._wheel_targets = {}
        self._initial_positions = {}
        self._robot_paths: tuple[str, ...] = ()

    def _read(self, kind: SimObjectType, attribute: str) -> dict[str, np.ndarray]:
        """Copy one attribute for the requested robots from a completed native read session.

        Args:
            kind: Native simulation object type.
            attribute: Attribute to read.

        Returns:
            Independent arrays indexed by prim path.

        Raises:
            RuntimeError: The attribute does not have one fixed-layout tensor per group.
        """
        values = {}
        with self.physx.read_sync(kind, [attribute]) as session:
            for group in session.groups:
                if len(group.tensors) != 1:
                    raise RuntimeError(f"Expected one fixed-layout tensor for {attribute}")
                paths = self._dictionary.get_path_strings(group.prim_list)
                values.update(
                    (path, value)
                    for path, value in zip(paths, group.tensors[0].numpy().copy(), strict=True)
                    if any(path == robot or path.startswith(robot + "/") for robot in self._robot_paths)
                )
        return values

    def _write(self, kind: SimObjectType, attribute: str, values: dict[str, np.ndarray]) -> None:
        """Write only the supplied prim paths and commit on the tensor device's stream.

        Args:
            kind: Native simulation object type.
            attribute: Attribute to write.
            values: Values indexed by the loaded prim paths.

        Raises:
            RuntimeError: No values were supplied, or the attribute does not have one fixed-layout tensor per group.
        """
        if not values:
            raise RuntimeError(f"No robot values to write for {attribute}")
        paths_to_write = [self._dictionary.intern_path(path) for path in values]
        with self.physx.write_sync(kind, [attribute], prim_paths=paths_to_write) as session:
            for group in session.groups:
                if len(group.tensors) != 1:
                    raise RuntimeError(f"Expected one fixed-layout tensor for {attribute}")
                paths = self._dictionary.get_path_strings(group.prim_list)
                tensor = group.tensors[0]
                tensor.assign(np.asarray([values[path] for path in paths], dtype=np.float32).reshape(tensor.shape))
                if tensor.device.is_cuda:
                    with wp.ScopedDevice(tensor.device):
                        session.commit_sync(group, cuda_stream=int(wp.get_stream(tensor.device).cuda_stream or 1))
                else:
                    session.commit_sync(group)

    def initialize(self, positions: np.ndarray, wheel_names: list[str], velocities: list[float]) -> None:
        """Attach, warm the native engine, and reset loaded robots before benchmark warmup.

        Args:
            positions: Requested grid positions, one per robot.
            wheel_names: Joint names receiving rotation commands after benchmark warmup.
            velocities: Wheel targets in radians per second.

        Raises:
            RuntimeError: Loaded roots do not match the grid or named wheels are missing.
            ValueError: Wheel names and velocities have different lengths.

        Example:

        .. code-block:: python

            >>> import numpy as np

            >>> physics.initialize(
            ...     np.array([[3.0, 0.0, 0.1]], dtype=np.float32),
            ...     ["wheel_fr_joint", "wheel_fl_joint", "wheel_rr_joint", "wheel_rl_joint"],
            ...     [5.0, -5.0, 5.0, -5.0],
            ... )
        """
        self._robot_paths = tuple(f"/Robots/Robot_{index}" for index in range(len(positions)))
        self.physx.wait_task(self.physx.attach_ovstage(self.stage, read_ordinal=1))
        self.physx.warmup()
        roots = self._read(SimObjectType.ARTICULATION, "rootPosition")
        expected = {}
        for index, robot in enumerate(self._robot_paths):
            matches = [path for path in roots if path == robot or path.startswith(robot + "/")]
            if len(matches) != 1:
                raise RuntimeError(f"Expected one loaded articulation for {robot}, found {len(matches)}")
            expected[matches[0]] = positions[index]
        for path, value in roots.items():
            if not np.allclose(value, expected[path], atol=0.02, rtol=0):
                raise RuntimeError(f"Physics did not initialize {path} at its grid position")
        self._write(SimObjectType.ARTICULATION, "rootPosition", expected)
        for name in ("rootLinearVelocity", "rootAngularVelocity"):
            self._write(SimObjectType.ARTICULATION, name, {path: np.zeros(3) for path in roots})
        joints = self._read(SimObjectType.ARTICULATION_JOINT, "jointPosition")
        if not joints:
            raise RuntimeError("Requested robots have no loaded joints")
        for name in ("jointPosition", "jointPositionTarget"):
            self._write(SimObjectType.ARTICULATION_JOINT, name, joints)
        zeros = {path: np.zeros_like(value) for path, value in joints.items()}
        for name in ("jointVelocity", "jointVelocityTarget", "jointActuationForce"):
            self._write(SimObjectType.ARTICULATION_JOINT, name, zeros)
        # The native session API uses degrees; the public articulation API uses radians.
        targets = dict(zip(wheel_names, np.rad2deg(velocities), strict=True))
        self._targets = {
            path: np.full_like(value, targets.get(path.rsplit("/", 1)[-1], 0.0)) for path, value in joints.items()
        }
        self._wheel_targets = {path: value for path, value in self._targets.items() if np.any(value)}
        for index in range(len(positions)):
            names = {
                path.rsplit("/", 1)[-1] for path in self._wheel_targets if path.startswith(f"/Robots/Robot_{index}/")
            }
            if names != set(wheel_names):
                raise RuntimeError(f"Robot {index} does not contain every commanded wheel")

    def start_rotation(self) -> None:
        """Set wheel targets and capture joint positions outside the measured step.

        Example:

        .. code-block:: python

            >>> physics.start_rotation()
        """
        self._write(SimObjectType.ARTICULATION_JOINT, "jointVelocityTarget", self._targets)
        self._initial_positions = self._read(SimObjectType.ARTICULATION_JOINT, "jointPosition")

    def validate(self) -> bool:
        """Check finite robot state and rotation of every commanded wheel.

        Returns:
            Whether all selected robot states are finite and every commanded wheel moved in its target direction.

        Example:

        .. code-block:: python

            >>> # After start_rotation() and the measured physics steps:
            >>> physics.validate()
            True
        """
        positions = self._read(SimObjectType.ARTICULATION_JOINT, "jointPosition")
        velocities = self._read(SimObjectType.ARTICULATION_JOINT, "jointVelocity")
        roots = self._read(SimObjectType.ARTICULATION, "rootPosition")
        orientations = self._read(SimObjectType.ARTICULATION, "rootOrientation")
        return bool(
            self._wheel_targets
            and all(
                np.isfinite(value).all()
                for group in (positions, velocities, roots, orientations)
                for value in group.values()
            )
            and all(
                np.all(velocities[path] * target > 0)
                and np.all(np.abs(positions[path] - self._initial_positions[path]) > 1e-5)
                for path, target in self._wheel_targets.items()
            )
        )

    def close(self) -> None:
        """Detach and release the engine before the stage owner releases its context.

        Example:

        .. code-block:: python

            >>> physics.close()
        """
        try:
            if self.physx.is_stage_attached(self.stage):
                self.physx.wait_task(self.physx.detach_ovstage())
        finally:
            self.physx.destroy()
