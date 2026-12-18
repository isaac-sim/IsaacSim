# SPDX-FileCopyrightText: Copyright (c) 2024-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Isolate Newton's viewer picking implementation from simulation and Kit input."""

from __future__ import annotations

import newton
import warp as wp
from newton.viewer import Picking


class _CollisionShapePickingModel:
    """Model view that hides non-colliding shapes from the picking raycast.

    Newton's picking raycast tests every shape, so visual-only geometry (render meshes, debug
    overlays) would occlude the bodies behind it. Like PhysX, only collision shapes are pickable.

    Args:
        model: Newton model to expose.
    """

    def __init__(self, model: newton.Model) -> None:
        self._model = model
        self.shape_type = model.shape_type
        if model.shape_count > 0:
            shape_type = model.shape_type.numpy().copy()
            colliding = (model.shape_flags.numpy() & int(newton.ShapeFlags.COLLIDE_SHAPES)) != 0
            shape_type[~colliding] = int(newton.GeoType.NONE)
            self.shape_type = wp.array(shape_type, dtype=model.shape_type.dtype, device=model.device)

    def __getattr__(self, name: str) -> object:
        return getattr(self._model, name)


class NewtonPicking:
    """Adapt Newton's public picking implementation for one initialized model.

    All coordinates use meters. The interaction provider owns input semantics and
    stage-unit conversion; this adapter owns the collision mask and GPU buffers.

    Args:
        model: Model whose bodies can be picked.
    """

    def __init__(self, model: newton.Model) -> None:
        self._picking = Picking(_CollisionShapePickingModel(model))

    def pick(self, state: newton.State, origin: wp.vec3, direction: wp.vec3) -> None:
        """Pick the first colliding body along a ray.

        Args:
            state: Current simulation state.
            origin: Ray origin in meters.
            direction: Normalized ray direction.
        """
        self._picking.pick(state, origin, direction)

    def update(self, origin: wp.vec3, direction: wp.vec3) -> None:
        """Move the target of an existing pick.

        Args:
            origin: Ray origin in meters.
            direction: Normalized ray direction.
        """
        self._picking.update(origin, direction)

    def release(self) -> None:
        """Release the body while retaining buffers referenced by a captured graph."""
        self._picking.release()

    def apply_forces(self, state: newton.State) -> None:
        """Accumulate picking forces before a solver substep.

        Launch even when released so graph replay observes later presses through
        the same buffers.

        Args:
            state: Input state for this substep, including its force accumulator.
        """
        self._picking.apply_force(state)

    def get_points(self) -> tuple[tuple[float, float, float], tuple[float, float, float]] | None:
        """Read the cursor target and grabbed point in meters.

        Returns:
            A host snapshot of ``(target, grabbed)``, or None when nothing is picked.
        """
        target = self._picking.pick_target
        grabbed = self._picking.pick_point
        if target is None or grabbed is None:
            return None
        return tuple(float(v) for v in target), tuple(float(v) for v in grabbed)
