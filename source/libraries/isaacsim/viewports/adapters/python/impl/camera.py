# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Navigation of a viewport's camera prim and where that navigation starts."""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from isaacsim.viewports.authoring import OrbitCamera, angles_for_forward

#: Default eye, the pose of ``OrbitCamera((0, 0, 0), 6, -37, 22)``: six units from the origin and 22 degrees above
#: the XY plane, so a scene at the origin is seen from above and to the side.
_DEFAULT_EYE = (-4.442892, 3.347959, 2.247640)


@dataclass(frozen=True)
class CameraNavigation:
    """Let a viewport navigate an existing camera prim, starting from a world-space pose; navigation orbits the target.

    Pass it to ``Viewport(navigation=...)``. A viewport without one shows the camera's authored pose and cannot move it.

    The eye and target are world-space points. Their separation must be within the
    supported navigation range, and the viewing direction must stay at least one
    degree away from the world-up axis.

    Raises:
        ValueError: The path is not an absolute prim path, a vector does not have three finite
            coordinates, ``world_up`` is not a unit vector, the eye-to-target distance is outside the
            supported range, or the viewing direction is within one degree of the world-up axis.
    """

    #: Existing scene camera prim to navigate, the one the RenderProduct uses; closing the viewport never deletes it.
    path: str
    #: World-space position of the camera.
    eye: tuple[float, float, float] = _DEFAULT_EYE
    #: World-space point to look at.
    target: tuple[float, float, float] = (0.0, 0.0, 0.0)
    #: Unit vector defining the world vertical axis; float32 rounding is accepted.
    world_up: tuple[float, float, float] = (0.0, 0.0, 1.0)

    _initial_orbit: OrbitCamera = field(init=False, repr=False, compare=False)

    @property
    def orbit(self) -> OrbitCamera:
        """Validated initial navigation state."""
        return self._initial_orbit

    def __post_init__(self) -> None:
        """Validate the camera fields and derive the initial orbit state.

        Raises:
            ValueError: A field is invalid; see the class docstring.
        """
        if (
            not isinstance(self.path, str)
            or not self.path.startswith("/")
            or self.path.endswith("/")
            or "//" in self.path
        ):
            raise ValueError(f"Camera path must be an absolute prim path, got {self.path!r}")
        for name in ("eye", "target", "world_up"):
            value = getattr(self, name)
            try:
                vector = tuple(float(coordinate) for coordinate in value)
            except (TypeError, ValueError):
                vector = ()
            if len(vector) != 3 or not all(math.isfinite(coordinate) for coordinate in vector):
                raise ValueError(f"Camera {name} must have three finite coordinates, got {value!r}")
            object.__setattr__(self, name, vector)
        up_length = math.hypot(*self.world_up)
        if not math.isclose(up_length, 1.0, rel_tol=1e-6):
            raise ValueError(f"Camera world_up must be a unit vector, got {self.world_up}")
        world_up = tuple(coordinate / up_length for coordinate in self.world_up)
        distance = math.dist(self.eye, self.target)
        if not OrbitCamera.MIN_DISTANCE <= distance <= OrbitCamera.MAX_DISTANCE:
            raise ValueError("Camera eye-to-target distance is outside the supported range")
        forward = tuple(target - eye for target, eye in zip(self.target, self.eye, strict=True))
        azimuth, elevation = angles_for_forward(forward, world_up)
        if abs(elevation) > OrbitCamera.MAX_ELEVATION_DEG:
            raise ValueError("Camera viewing direction is too close to the world-up axis")
        object.__setattr__(self, "_initial_orbit", OrbitCamera(self.target, distance, azimuth, elevation, world_up))
