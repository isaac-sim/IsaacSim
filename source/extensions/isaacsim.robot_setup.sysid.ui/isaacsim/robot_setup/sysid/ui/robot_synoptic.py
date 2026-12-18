# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Pure-data layout of a robot synoptic: link silhouettes and joint markers in one projected view.

Ported from the Robot Rigger joint synoptic (``isaacsim.util.joint_placement.synoptic``). Nothing
here touches USD or the UI, so the layout can be tested without a stage.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field

import numpy as np

ProjectionAxes = tuple[int, int] | tuple[tuple[float, ...], tuple[float, ...]]


def mass_heat_color(mass, minimum, maximum):
    """Linear per-link mass scale: blue, cyan, yellow, red; invalid mass is gray."""
    if mass is None or not math.isfinite(mass) or mass <= 0:
        return (0.38, 0.40, 0.43, 0.45)
    fraction = 0.5 if maximum <= minimum else max(0.0, min(1.0, (mass - minimum) / (maximum - minimum)))
    stops = ((0.18, 0.40, 0.95), (0.12, 0.76, 0.86), (0.98, 0.80, 0.22), (0.94, 0.22, 0.16))
    segment = min(int(fraction * 3), 2)
    blend = fraction * 3 - segment
    return tuple(a + (b - a) * blend for a, b in zip(stops[segment], stops[segment + 1])) + (0.48,)


@dataclass(frozen=True)
class SynopticNode:
    """One joint positioned in normalized synoptic coordinates."""

    row_index: int
    name: str
    x: float
    y: float
    kind: str
    side: str
    created: bool


@dataclass(frozen=True)
class SynopticBody:
    """One link's convex silhouette, in projected or normalized coordinates."""

    path: str
    points: tuple[tuple[float, float], ...]
    side: str
    world_points: object = field(default=None, repr=False, compare=False)


@dataclass(frozen=True)
class SynopticLayout:
    """Normalized nodes and the parent/child connections between them."""

    nodes: tuple[SynopticNode, ...]
    edges: tuple[tuple[int, int], ...]
    projection: str
    bodies: tuple[SynopticBody, ...] = ()


def _convex_hull(points: np.ndarray) -> tuple[tuple[float, float], ...]:
    """Return a compact 2D hull without adding a SciPy dependency."""
    if points.shape[0] < 3:
        return ()
    rounded = np.unique(np.round(points, decimals=8), axis=0)
    if rounded.shape[0] > 12000:
        step = int(math.ceil(rounded.shape[0] / 12000))
        extrema = np.array(
            [
                rounded[np.argmin(rounded[:, 0])],
                rounded[np.argmax(rounded[:, 0])],
                rounded[np.argmin(rounded[:, 1])],
                rounded[np.argmax(rounded[:, 1])],
            ]
        )
        rounded = np.unique(np.vstack((rounded[::step], extrema)), axis=0)
    ordered = [tuple(float(value) for value in point) for point in rounded]

    def cross(origin, first, second):
        """Return the z component of the cross product of the vectors from origin to first and from origin to second."""
        return (first[0] - origin[0]) * (second[1] - origin[1]) - (first[1] - origin[1]) * (second[0] - origin[0])

    lower = []
    for point in ordered:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0:
            lower.pop()
        lower.append(point)
    upper = []
    for point in reversed(ordered):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0:
            upper.pop()
        upper.append(point)
    hull = tuple(lower[:-1] + upper[:-1])
    return hull if len(hull) >= 3 else ()


def project_points(points, axes):
    """Project world coordinates with either legacy axis indices or a camera basis."""
    points = np.asarray(points, dtype=np.float64)
    basis = np.asarray(axes)
    if basis.shape == (2,):
        return points[..., basis.astype(int)]
    return points @ basis.T


def axes_from_view_matrix(view):
    """USD row-vector view matrices store camera right/up in their columns."""
    matrix = np.asarray(view, dtype=np.float64)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError("Invalid viewport view matrix")
    basis = matrix[:3, :2].T
    if not np.allclose(basis @ basis.T, np.eye(2), atol=1e-5):
        raise ValueError("Viewport camera basis is not orthonormal")
    return tuple(tuple(float(v) for v in axis) for axis in basis)


def reproject_silhouettes(bodies, axes):
    """Rebuild cached outlines without changing joint identity or stage data."""
    if not bodies or any(getattr(body, "world_points", None) is None for body in bodies):
        raise ValueError("Run Analyze Robot once to cache geometry for Match Viewport")
    depth = np.cross(*np.asarray(axes))
    ordered = sorted(bodies, key=lambda body: float(np.mean(body.world_points, axis=0) @ depth))
    return tuple(
        SynopticBody(body.path, _convex_hull(project_points(body.world_points, axes)), body.side, body.world_points)
        for body in ordered
    )


def build_link_silhouettes(
    meshes: Mapping[str, object], up_axis: int
) -> tuple[ProjectionAxes, tuple[SynopticBody, ...]]:
    """Use an elevated three-quarter orthographic view shared with all overlays."""
    up_axis = up_axis if up_axis in (0, 1, 2) else 2
    available = [mesh for mesh in meshes.values() if getattr(mesh, "points", None) is not None]
    if not available:
        return ((0 if up_axis != 0 else 1), up_axis), ()
    mins = np.min(np.vstack([mesh.points.min(axis=0) for mesh in available]), axis=0)
    maxs = np.max(np.vstack([mesh.points.max(axis=0) for mesh in available]), axis=0)
    horizontal_axes = [axis for axis in (0, 1, 2) if axis != up_axis]
    horizontal = max(horizontal_axes, key=lambda axis: maxs[axis] - mins[axis])
    depth_axis = next(axis for axis in horizontal_axes if axis != horizontal)
    azimuth, elevation = math.radians(35), math.radians(20)
    right = np.zeros(3)
    right[horizontal], right[depth_axis] = math.cos(azimuth), -math.sin(azimuth)
    depth = np.zeros(3)
    depth[horizontal], depth[depth_axis] = math.sin(azimuth), math.cos(azimuth)
    up = -math.sin(elevation) * depth
    up[up_axis] = math.cos(elevation)
    camera_depth = np.cross(right, up)
    axes = (tuple(right), tuple(up))
    bodies = []
    # Draw distant links first so near links retain their outline.
    ordered = sorted(
        meshes.items(),
        key=lambda item: float(np.mean(item[1].points, axis=0) @ camera_depth),
    )
    for path, mesh in ordered:
        points = project_points(mesh.points, axes)
        hull = _convex_hull(points)
        if hull:
            bodies.append(SynopticBody(path, hull, _side_from_text(path), mesh.points))
    return axes, tuple(bodies)


def _edges(rows: Sequence[object]) -> tuple[tuple[int, int], ...]:
    """Connect joints that touch the same rigid link, regardless of graph orientation."""
    bodies = []
    for row in rows:
        bodies.append(
            {
                path
                for path in (
                    getattr(row, "parent_path", None),
                    getattr(row, "child_path", None),
                )
                if path
            }
        )
    result = []
    for first_index in range(len(rows)):
        for second_index in range(first_index + 1, len(rows)):
            if bodies[first_index] & bodies[second_index]:
                result.append((first_index, second_index))
    return tuple(result)


def _side_from_text(text: str) -> str:
    """Classify text as "left", "right", or "center" from side tokens in prim paths; both or neither gives "center"."""
    text = text.lower()
    left = any(token in text for token in ("/l_", "/left", "_left"))
    right = any(token in text for token in ("/r_", "/right", "_right"))
    if left and not right:
        return "left"
    if right and not left:
        return "right"
    return "center"


def _side(row: object) -> str:
    """Classify a joint row as "left", "right", or "center" from its parent and child body paths."""
    text = " ".join(
        str(value).lower()
        for value in (
            getattr(row, "parent_path", ""),
            getattr(row, "child_path", ""),
        )
    )
    return _side_from_text(text)


def _topology_points(rows: Sequence[object], edges) -> tuple[tuple[float, float], ...]:
    """Layer the graph when joint origins do not provide a useful projection."""
    incoming = {index: [] for index in range(len(rows))}
    for first, second in edges:
        incoming[second].append(first)

    depths = [0] * len(rows)
    for _ in range(len(rows)):
        changed = False
        for index, parents in incoming.items():
            depth = max((depths[parent] + 1 for parent in parents), default=0)
            if depth > depths[index]:
                depths[index] = depth
                changed = True
        if not changed:
            break

    layers = {}
    for index, depth in enumerate(depths):
        layers.setdefault(depth, []).append(index)
    max_depth = max(depths, default=0)
    points = [(0.0, 0.0)] * len(rows)
    for depth, indices in layers.items():
        y = 0.78 if max_depth == 0 else 0.78 - 1.56 * depth / max_depth
        count = len(indices)
        for place, index in enumerate(indices):
            x = 0.0 if count == 1 else -0.72 + 1.44 * place / (count - 1)
            points[index] = (x, y)
    return tuple(points)


def _separate_overlaps(points: Sequence[tuple[float, float]]) -> tuple[tuple[float, float], ...]:
    """Spread joints that project to the same pixel-scale position."""
    groups = {}
    for index, (x, y) in enumerate(points):
        groups.setdefault((round(x, 2), round(y, 2)), []).append(index)
    adjusted = list(points)
    for indices in groups.values():
        if len(indices) < 2:
            continue
        for place, index in enumerate(indices):
            offset = (place - (len(indices) - 1) / 2.0) * 0.15
            x, y = adjusted[index]
            adjusted[index] = (max(-0.9, min(0.9, x + offset)), y)
    return tuple(adjusted)


def build_synoptic_layout(
    rows: Sequence[object],
    up_axis: int = 2,
    silhouettes: Sequence[SynopticBody] = (),
    silhouette_axes: ProjectionAxes = (),
) -> SynopticLayout:
    """Project joints with the mesh camera and fit both into one shared view."""
    rows = tuple(rows or ())
    if not rows:
        return SynopticLayout((), (), "empty")

    edges = _edges(rows)
    origins = []
    valid = True
    for row in rows:
        try:
            point = tuple(float(value) for value in row.origin())
        except Exception:  # noqa: BLE001 - stale hot-reload rows are treated as no geometry.
            valid = False
            break
        if len(point) < 3 or not all(math.isfinite(value) for value in point[:3]):
            valid = False
            break
        origins.append(point[:3])

    up_axis = up_axis if up_axis in (0, 1, 2) else 2
    horizontal_axes = [axis for axis in (0, 1, 2) if axis != up_axis]
    projection = "topology"
    points = ()
    normalized_bodies = ()
    if valid and origins and silhouettes and len(silhouette_axes) == 2:
        horizontal, silhouette_up = silhouette_axes
        all_points = [point for body in silhouettes for point in body.points]
        x_min = min(point[0] for point in all_points)
        x_max = max(point[0] for point in all_points)
        y_min = min(point[1] for point in all_points)
        y_max = max(point[1] for point in all_points)
        scale = max(x_max - x_min, y_max - y_min)
        if scale > 1e-8:
            x_mid = (x_max + x_min) / 2.0
            y_mid = (y_max + y_min) / 2.0

            def normalize(point):
                """Map a point into the layout's centered, uniformly scaled drawing coordinates."""
                return (
                    1.68 * (point[0] - x_mid) / scale,
                    1.68 * (point[1] - y_mid) / scale,
                )

            points = [normalize(point) for point in project_points(origins, silhouette_axes)]
            body_centers = {
                body.path: (
                    sum(point[0] for point in body.points) / len(body.points),
                    sum(point[1] for point in body.points) / len(body.points),
                )
                for body in silhouettes
                if body.points
            }
            # Fixed rows have no rotational pivot, so their authoring origin is intentionally
            # zero. In a spatial synoptic, place them between the two rigid bodies they lock.
            for index, row in enumerate(rows):
                if str(getattr(row, "kind", "")) != "fixed" or getattr(row, "source", "inferred") == "authored":
                    continue
                parent = body_centers.get(str(getattr(row, "parent_path", "")))
                child = body_centers.get(str(getattr(row, "child_path", "")))
                if parent is not None and child is not None:
                    points[index] = normalize(
                        (
                            (parent[0] + child[0]) / 2.0,
                            (parent[1] + child[1]) / 2.0,
                        )
                    )
            points = tuple(points)
            normalized_bodies = tuple(
                SynopticBody(
                    body.path,
                    tuple(normalize(point) for point in body.points),
                    body.side,
                )
                for body in silhouettes
            )
            projection = (
                "mesh-three-quarter"
                if np.asarray(silhouette_axes).shape == (2, 3)
                else f"mesh-axis-{horizontal}-by-{silhouette_up}"
            )
    elif valid and origins:
        spans = [max(point[axis] for point in origins) - min(point[axis] for point in origins) for axis in range(3)]
        horizontal = max(horizontal_axes, key=lambda axis: spans[axis])
        scale = max(spans[up_axis], spans[horizontal])
        if scale > 1e-8:
            x_mid = (max(point[horizontal] for point in origins) + min(point[horizontal] for point in origins)) / 2.0
            y_mid = (max(point[up_axis] for point in origins) + min(point[up_axis] for point in origins)) / 2.0
            points = tuple(
                (
                    1.6 * (point[horizontal] - x_mid) / scale,
                    1.6 * (point[up_axis] - y_mid) / scale,
                )
                for point in origins
            )
            projection = f"axis-{horizontal}-by-{up_axis}"

    if not points:
        points = _topology_points(rows, edges)
    # Spatial markers must stay on their actual pivots, even when coincident.
    if not normalized_bodies:
        points = _separate_overlaps(points)
    nodes = tuple(
        SynopticNode(
            row_index=index,
            name=str(getattr(row, "name", f"J{index + 1}")),
            x=points[index][0],
            y=points[index][1],
            kind=str(getattr(row, "kind", "revolute")),
            side=_side(row),
            created=bool(getattr(row, "created", False)),
        )
        for index, row in enumerate(rows)
    )
    return SynopticLayout(
        nodes,
        edges,
        projection,
        normalized_bodies,
    )
