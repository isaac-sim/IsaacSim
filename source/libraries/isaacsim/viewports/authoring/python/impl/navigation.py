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

"""Pure orbit-camera math: no stage, no simulation, no I/O.

A camera is ``(target, distance, azimuth, elevation)`` around the stage's up axis, so orbit, pan and dolly compose
without drifting the up vector. Matrices are row-major with the translation in the last row (USD convention); the
camera looks down its local -Z with +Y up.
"""

from __future__ import annotations

import itertools
import math
import numbers
from collections.abc import Mapping, Sequence
from collections.abc import Set as AbstractSet
from dataclasses import dataclass, replace
from typing import Any, ClassVar, Final

__all__ = [
    "OrbitCamera",
    "angles_for_forward",
    "apply_navigation",
    "framing_distance",
    "standard_view_angles",
]

Vector3 = tuple[float, float, float]


def _dot(a: Vector3, b: Vector3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a: Vector3, b: Vector3) -> Vector3:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _normalized(v: Vector3) -> Vector3:
    length = math.sqrt(_dot(v, v))
    if length <= 1.0e-9:
        raise ValueError("cannot normalize a near-zero vector")
    return (v[0] / length, v[1] / length, v[2] / length)


def _add(a: Vector3, b: Vector3, scale: float = 1.0) -> Vector3:
    return (a[0] + b[0] * scale, a[1] + b[1] * scale, a[2] + b[2] * scale)


def _horizon(world_up: Vector3) -> tuple[Vector3, Vector3]:
    """Return ``(east, north)`` spanning the plane perpendicular to ``world_up``.

    Args:
        world_up: Unit vector defining the world vertical axis.

    Returns:
        Perpendicular east and north unit vectors.
    """
    reference = (1.0, 0.0, 0.0) if abs(world_up[0]) < 0.9 else (0.0, 1.0, 0.0)
    east = _normalized(_cross(world_up, reference))
    return east, _cross(world_up, east)


def _finite(*values: float) -> None:
    if not all(math.isfinite(value) for value in values):
        raise ValueError("camera operations take finite numbers")


def _real(name: str, value: float) -> float:
    """Convert a real number to a float, rejecting strings, bools and other types.

    Args:
        name: Field name for the error message.
        value: Real number.

    Returns:
        The value as a float.

    Raises:
        TypeError: The value is not a real number.
        ValueError: The value is too large for a float.
    """
    if not isinstance(value, numbers.Real) or isinstance(value, bool):
        raise TypeError(f"OrbitCamera {name} must be a real number, got {type(value).__name__}")
    try:
        return float(value)
    except OverflowError as error:
        raise ValueError(f"OrbitCamera {name} does not fit a float, got {value!r}") from error


def _vector(name: str, value: Sequence[float]) -> Vector3:
    """Convert a 3-vector field to finite floats.

    Args:
        name: Field name for the error message.
        value: Sequence of three real numbers; sets and mappings are rejected.

    Returns:
        The vector as a tuple of floats.

    Raises:
        ValueError: The vector does not have three finite coordinates.
        TypeError: The vector is a string, set, mapping or not iterable, or a coordinate is not a real number.
    """
    # Strings are sequences of characters, and sets and mappings have no order.
    if isinstance(value, (str, bytes, AbstractSet, Mapping)):
        raise TypeError(f"OrbitCamera {name} must be a sequence of three numbers, got {type(value).__name__}")
    try:
        # A fourth component is enough to reject the length, also for an endless iterator.
        components = list(itertools.islice(value, 4))
    except TypeError as error:
        raise TypeError(
            f"OrbitCamera {name} must be a sequence of three numbers, got {type(value).__name__}"
        ) from error
    vector = tuple(_real(name, component) for component in components)
    if len(vector) != 3 or not all(math.isfinite(component) for component in vector):
        raise ValueError(f"OrbitCamera {name} requires three finite coordinates, got {value!r}")
    return vector


@dataclass(frozen=True, slots=True)
class OrbitCamera:
    """A camera orbiting a target.

    The constructor converts the vectors and angles to floats but does not limit the distance to
    ``MIN_DISTANCE`` and ``MAX_DISTANCE``: ``dolly`` and ``framing_distance`` clamp to them. ``orbit``,
    ``look`` and ``from_matrix`` clamp the elevation to ``MAX_ELEVATION_DEG``.

    Raises:
        ValueError: ``target`` or ``world_up`` does not have three finite coordinates, ``world_up`` is not a unit
            vector, ``distance`` is not finite and positive, an angle is not finite, or the elevation magnitude
            exceeds ``MAX_ELEVATION_DEG``.
        TypeError: A field is not a real number or a sequence of real numbers; strings and bools are rejected.
    """

    #: World point the camera looks at.
    target: Vector3
    #: Eye-to-target distance.
    distance: float
    #: Rotation around ``world_up``, in degrees.
    azimuth_deg: float
    #: Tilt above the horizon, in degrees, kept away from the poles.
    elevation_deg: float
    #: Stage up axis.
    world_up: Vector3 = (0.0, 0.0, 1.0)

    #: Smallest supported eye-to-target distance; dolly and framing clamp to it.
    MIN_DISTANCE: ClassVar[float] = 0.05
    #: Largest supported eye-to-target distance; dolly and framing clamp to it.
    MAX_DISTANCE: ClassVar[float] = 10_000.0
    #: Largest elevation magnitude, in degrees; orbit and look clamp to it.
    MAX_ELEVATION_DEG: ClassVar[float] = 89.0

    def __post_init__(self) -> None:
        """Validate the fields and store them as floats.

        Raises:
            ValueError: A field is out of range; see the class docstring.
            TypeError: A field is not a number or a sequence of numbers.
        """
        target, world_up = _vector("target", self.target), _vector("world_up", self.world_up)
        # Callers derive the up axis from float32 stage data; accept that rounding and store the unit vector.
        length = math.sqrt(_dot(world_up, world_up))
        if not math.isclose(length, 1.0, rel_tol=1.0e-6):
            raise ValueError(f"OrbitCamera world_up must be a unit vector, got {self.world_up!r}")
        distance = _real("distance", self.distance)
        azimuth, elevation = _real("azimuth_deg", self.azimuth_deg), _real("elevation_deg", self.elevation_deg)
        if not math.isfinite(distance) or distance <= 0.0:
            raise ValueError(f"OrbitCamera distance must be finite and positive, got {self.distance!r}")
        if not math.isfinite(azimuth) or not math.isfinite(elevation):
            raise ValueError("OrbitCamera angles must be finite")
        if abs(elevation) > self.MAX_ELEVATION_DEG:
            raise ValueError(
                f"OrbitCamera elevation must be within {self.MAX_ELEVATION_DEG} degrees of the horizon, got {elevation}"
            )
        for name, value in (
            ("target", target),
            ("world_up", tuple(component / length for component in world_up)),
            ("distance", distance),
            ("azimuth_deg", azimuth),
            ("elevation_deg", elevation),
        ):
            object.__setattr__(self, name, value)

    @classmethod
    def from_matrix(cls, matrix: Sequence[float], *, world_up: Vector3, distance: float) -> OrbitCamera:
        """Adopt the pose of a row-major camera transform, keeping ``distance`` as the orbit radius.

        Args:
            matrix: 16 row-major values.
            world_up: Stage up axis.
            distance: Orbit radius to keep; a matrix does not say how far the point of interest is.

        Returns:
            The camera.

        Raises:
            ValueError: The matrix does not have 16 values or its viewing direction is zero, or ``world_up`` or
                ``distance`` is invalid for the constructor.
        """
        values = [float(value) for value in matrix]
        if len(values) != 16:
            raise ValueError("camera matrix must contain 16 values")
        eye = (values[12], values[13], values[14])
        forward = _normalized((-values[8], -values[9], -values[10]))
        azimuth, elevation = angles_for_forward(forward, world_up)
        # A camera looking straight along the up axis has no orbit basis; keep it just off the pole, at the same eye.
        elevation = max(-cls.MAX_ELEVATION_DEG, min(cls.MAX_ELEVATION_DEG, elevation))
        placed = cls(eye, distance, azimuth, elevation, world_up)
        return replace(placed, target=_add(eye, placed._basis()[0], distance))

    @property
    def eye(self) -> Vector3:
        """World-space eye position."""
        return self._basis()[3]

    def orbit(self, d_azimuth_deg: float, d_elevation_deg: float) -> OrbitCamera:
        """Return a copy rotated around the target.

        Args:
            d_azimuth_deg: Horizontal rotation delta in degrees.
            d_elevation_deg: Vertical rotation delta in degrees.

        Returns:
            A camera with the updated orbit angles.

        Raises:
            ValueError: An argument is not finite.
        """
        _finite(d_azimuth_deg, d_elevation_deg)
        elevation = max(-self.MAX_ELEVATION_DEG, min(self.MAX_ELEVATION_DEG, self.elevation_deg + d_elevation_deg))
        return replace(self, azimuth_deg=(self.azimuth_deg + d_azimuth_deg) % 360.0, elevation_deg=elevation)

    def look(self, d_azimuth_deg: float, d_elevation_deg: float) -> OrbitCamera:
        """Return a copy turned in place: the eye stays and the target swings around it.

        Args:
            d_azimuth_deg: Horizontal rotation delta in degrees.
            d_elevation_deg: Vertical rotation delta in degrees.

        Returns:
            A camera rotated around its fixed eye position.

        Raises:
            ValueError: An argument is not finite.
        """
        _finite(d_azimuth_deg, d_elevation_deg)
        eye = self.eye
        turned = self.orbit(d_azimuth_deg, d_elevation_deg)
        return replace(turned, target=_add(eye, turned._basis()[0], self.distance))

    def dolly(self, factor: float) -> OrbitCamera:
        """Return a copy moved toward (factor < 1) or away from (factor > 1) the target.

        Args:
            factor: Positive multiplier for the eye-to-target distance.

        Returns:
            A camera with the scaled target distance, clamped to ``MIN_DISTANCE`` and ``MAX_DISTANCE``.

        Raises:
            ValueError: ``factor`` is not finite or is not positive.
        """
        _finite(factor)
        if factor <= 0.0:
            raise ValueError("dolly factor must be positive")
        distance = max(self.MIN_DISTANCE, min(self.MAX_DISTANCE, self.distance * factor))
        return replace(self, distance=distance)

    def pan(self, dx_fraction: float, dy_fraction: float) -> OrbitCamera:
        """Return a copy with the target moved in the view plane by fractions of the viewport, scaled by distance.

        Args:
            dx_fraction: Horizontal motion as a fraction of viewport width.
            dy_fraction: Vertical motion as a fraction of viewport height.

        Returns:
            A camera translated within its view plane.

        Raises:
            ValueError: An argument is not finite.
        """
        _finite(dx_fraction, dy_fraction)
        _, right, up, _ = self._basis()
        target = _add(self.target, right, -dx_fraction * self.distance)
        return replace(self, target=_add(target, up, dy_fraction * self.distance))

    def fly(self, right_units: float, up_units: float, forward_units: float) -> OrbitCamera:
        """Return a copy translated along its own axes by world units, eye and target together.

        Args:
            right_units: Translation along camera right in world units.
            up_units: Translation along camera up in world units.
            forward_units: Translation along the look direction in world units.

        Returns:
            A camera translated along its local axes.

        Raises:
            ValueError: An argument is not finite.
        """
        _finite(right_units, up_units, forward_units)
        forward, right, up, _ = self._basis()
        target = _add(_add(_add(self.target, right, right_units), up, up_units), forward, forward_units)
        return replace(self, target=target)

    def matrix(self) -> tuple[float, ...]:
        """Return the row-major camera-to-world transform.

        Returns:
            Row-major camera-to-world transform.
        """
        forward, right, up, eye = self._basis()
        return (*right, 0.0, *up, 0.0, -forward[0], -forward[1], -forward[2], 0.0, *eye, 1.0)

    def as_dict(self) -> dict[str, Any]:
        """Return the camera pose and orbit parameters as a dictionary.

        Returns:
            Eye and target coordinates as lists, with distance, azimuth, and elevation.

        Example:

            .. code-block:: python

                >>> OrbitCamera((0, 0, 0), 5.0, 45, 30).as_dict()["distance"]
                5.0
        """
        return {
            "eye": list(self.eye),
            "target": list(self.target),
            "distance": self.distance,
            "azimuth_deg": self.azimuth_deg,
            "elevation_deg": self.elevation_deg,
        }

    def _basis(self) -> tuple[Vector3, Vector3, Vector3, Vector3]:
        """Return ``(forward, right, up, eye)``.

        Returns:
            Forward, right, up, and eye vectors.
        """
        azimuth = math.radians(self.azimuth_deg)
        elevation = math.radians(self.elevation_deg)
        east, north = _horizon(self.world_up)
        horizontal = _add(tuple(axis * math.sin(azimuth) for axis in east), north, -math.cos(azimuth))
        forward = _normalized(
            _add(tuple(axis * math.cos(elevation) for axis in horizontal), self.world_up, -math.sin(elevation))
        )
        right = _normalized(_cross(forward, self.world_up))
        up = _cross(right, forward)
        return forward, right, up, _add(self.target, forward, -self.distance)


# Built-in views as ``(azimuth, elevation)``. All are perspective: orthographic projection is not offered.
_STANDARD_VIEW_ANGLES: Final[dict[str, tuple[float, float]]] = {
    "perspective": (45.0, 30.0),
    "top": (0.0, 89.0),
    "front": (0.0, 0.0),
    "left": (-90.0, 0.0),
    "right": (90.0, 0.0),
}


def standard_view_angles(name: str) -> tuple[float, float]:
    """Return the angles of a built-in view.

    Args:
        name: ``"perspective"``, ``"top"``, ``"front"``, ``"left"`` or ``"right"``.

    Returns:
        ``(azimuth_deg, elevation_deg)``.

    Raises:
        ValueError: Unknown view.
    """
    try:
        return _STANDARD_VIEW_ANGLES[name]
    except KeyError:
        raise ValueError(f"unknown standard view: {name!r}") from None


def angles_for_forward(forward: Vector3, world_up: Vector3) -> tuple[float, float]:
    """Return ``(azimuth_deg, elevation_deg)`` for a look direction; the inverse of the orbit basis.

    Args:
        forward: Camera look direction.
        world_up: Unit vector defining the world vertical axis.

    Returns:
        Azimuth and elevation in degrees.
    """
    east, north = _horizon(world_up)
    unit = _normalized(forward)
    sine = max(-1.0, min(1.0, -_dot(unit, world_up)))
    elevation = math.degrees(math.asin(sine))
    horizontal = _add(unit, world_up, sine)
    if _dot(horizontal, horizontal) < 1e-12:
        return 0.0, elevation
    flat = _normalized(horizontal)
    return math.degrees(math.atan2(_dot(flat, east), -_dot(flat, north))) % 360.0, elevation


#: Vertical field of view assumed when framing.
FRAMING_VERTICAL_FOV_RADIANS: Final[float] = 0.75

#: Slack around a framed selection.
FRAMING_MARGIN: Final[float] = 1.25


def framing_distance(radius: float) -> float:
    """Return the eye distance that fits a sphere of ``radius`` in view, clamped to the camera's limits.

    Args:
        radius: World radius to fit; zero frames a unit sphere.

    Returns:
        The distance.

    Raises:
        ValueError: The radius is negative or not finite.
    """
    if not math.isfinite(radius) or radius < 0.0:
        raise ValueError("framing radius must be a finite, non-negative number")
    fitted = (radius or 1.0) / math.sin(FRAMING_VERTICAL_FOV_RADIANS / 2.0) * FRAMING_MARGIN
    return max(OrbitCamera.MIN_DISTANCE, min(OrbitCamera.MAX_DISTANCE, fitted))


def apply_navigation(camera: OrbitCamera, operations: dict[str, Any]) -> OrbitCamera:
    """Apply validated relative camera gestures without touching a stage.

    The operations are applied in the fixed order orbit, look, pan, dolly, fly, whatever the order of the
    dictionary's keys.

    Args:
        camera: Current orbit state.
        operations: Orbit, look, pan, dolly and fly operations from the shared client. ``dolly`` is one number;
            ``orbit``, ``look`` and ``pan`` are two, and ``fly`` is three.

    Returns:
        Updated camera state.

    Raises:
        ValueError: ``operations`` is not a dict, names an unsupported operation, or gives an operation
            the wrong number of values, a string that does not parse as a number, or a non-finite value; or
            ``dolly`` is not positive.
        TypeError: An operation value is neither a number nor a string (for example None or a list), or a
            multi-value operation is not iterable.
    """
    counts = {"orbit": 2, "look": 2, "pan": 2, "dolly": 1, "fly": 3}  # Insertion order is the application order.
    if not isinstance(operations, dict) or set(operations) - counts.keys():
        raise ValueError("Unsupported camera navigation operation")
    for name, count in counts.items():
        if name not in operations:
            continue
        raw = [operations[name]] if name == "dolly" else operations[name]
        values = [float(value) for value in raw]
        if len(values) != count or not all(math.isfinite(value) for value in values):
            raise ValueError(f"{name} requires {count} finite numbers")
        camera = getattr(camera, name)(*values)
    return camera
