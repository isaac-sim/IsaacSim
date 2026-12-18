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

"""Interaction callbacks shared by the physics registry and Newton's viewport UI."""

from __future__ import annotations

import math
from typing import TYPE_CHECKING

import carb
import warp as wp

if TYPE_CHECKING:
    import newton

    from .newton_stage import NewtonStage
    from .picking import NewtonPicking


class NewtonInteraction:
    """Own interactive picking for a Newton runtime independently of viewport gestures.

    Resources are allocated on the first valid press. Creating or discarding a
    picker invalidates the stage's CUDA graph; releasing a pick retains its buffers
    so the existing graph can safely replay. Call from the simulation's owning thread.

    Args:
        stage: Runtime supplying the current model, state, units, and graph lifecycle.
    """

    def __init__(self, stage: NewtonStage) -> None:
        self._stage = stage
        self._picker: NewtonPicking | None = None
        self._has_input = False

    @property
    def has_input(self) -> bool:
        """Whether a press is held, including a press that missed every body."""
        return self._has_input

    def cancel(self) -> None:
        """End any input session, including one started outside the viewport UI."""
        self._has_input = False
        if self._picker is not None:
            self._picker.release()

    def reset(self) -> None:
        """Invalidate captured work and discard resources before replacing the model."""
        self._stage.graph = None
        self.cancel()
        self._picker = None

    def handle_raycast(self, origin: carb.Float3 | None, direction: carb.Float3 | None, has_input: bool) -> bool:
        """Begin, move, or release a pick through the physics interaction contract.

        The first press selects a body; subsequent held-input calls only move the
        target, even if the press missed. Legacy bindings that deliver scalar ray
        components are rejected here, at the Kit boundary.

        Args:
            origin: Ray origin in stage units, or None on release.
            direction: Ray direction, or None on release.
            has_input: Whether the input control is held.

        Returns:
            True when the request was handled, including a ray that missed.
        """
        if not has_input:
            self.cancel()
            return True
        stage = self._stage
        if not stage.initialized or not stage.playing or stage.model is None or stage.state_0 is None:
            self.cancel()
            return False
        if not all(hasattr(vector, "z") for vector in (origin, direction)):
            return False
        ray_origin = (origin.x, origin.y, origin.z)
        ray_direction = (direction.x, direction.y, direction.z)
        if not all(math.isfinite(value) for value in (*ray_origin, *ray_direction)):
            return False
        length = math.sqrt(sum(value * value for value in ray_direction))
        if length == 0.0:
            return False
        ray_start = wp.vec3(*(value / stage.scene_scale for value in ray_origin))
        ray_dir = wp.vec3(*(value / length for value in ray_direction))
        try:
            if self._picker is None:
                # Import and allocate only when interaction is used, outside graph capture.
                from .picking import NewtonPicking

                self._picker = NewtonPicking(stage.model)
                stage.graph = None
            if self._has_input:
                self._picker.update(ray_start, ray_dir)
            else:
                self._picker.pick(stage.state_0, ray_start, ray_dir)
                self._has_input = True
            return True
        except Exception as error:
            self.cancel()
            carb.log_error(f"[Newton] Picking failed: {error}")
            return False

    def apply_forces(self, state: newton.State) -> None:
        """Accumulate forces inside every substep, including CUDA graph capture.

        Args:
            state: Current substep input state; never cache a ping-pong state pointer.
        """
        if self._picker is not None:
            self._picker.apply_forces(state)

    def get_pick_points(self) -> tuple[tuple[float, float, float], tuple[float, float, float]] | None:
        """Read a host snapshot for viewport feedback.

        Returns:
            ``(target, grabbed)`` in stage units, or None when nothing is picked.
        """
        if self._picker is None or not self._stage.initialized:
            return None
        points = self._picker.get_points()
        if points is None:
            return None
        scale = self._stage.scene_scale
        target, grabbed = points
        return tuple(value * scale for value in target), tuple(value * scale for value in grabbed)
