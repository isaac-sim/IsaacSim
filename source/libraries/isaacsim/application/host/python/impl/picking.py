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

"""Pick regions: turning a click into the normalized rectangle a Viewport pick request takes.

A pick covers a region, not a point, and the renderer rejects an empty one; the tolerance around a click is one tested
rule here rather than one per front end.
"""

from __future__ import annotations

import math
from typing import Any

__all__ = ["DEFAULT_TOLERANCE", "PickSupersededError", "normalized_rect", "pick_payload", "rect_from_point"]

#: Half-extent of the region around a click, as a fraction of the viewport (about 4 px on a 720p view).
DEFAULT_TOLERANCE = 0.006


class PickSupersededError(RuntimeError):
    """A newer pick on the same product was answered first; retry."""


def _finite(value: Any, name: str) -> float:
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be a finite number")
    return number


def rect_from_point(x: Any, y: Any, tolerance: Any = DEFAULT_TOLERANCE) -> tuple[float, float, float, float]:
    """Return a nonempty normalized rectangle centred on a normalized click.

    The rectangle slides, rather than shrinks, at the viewport edges so a corner click stays a valid pick.

    Args:
        x: Horizontal position, 0 at the left edge and 1 at the right.
        y: Vertical position, 0 at the top edge and 1 at the bottom.
        tolerance: Half-extent of the region as a fraction of the viewport.

    Returns:
        ``(left, top, right, bottom)`` within ``[0, 1]`` with ``left < right`` and ``top < bottom``.

    Raises:
        ValueError: A value is not finite, or the tolerance is not positive.
    """
    px, py = _finite(x, "x"), _finite(y, "y")
    half = _finite(tolerance, "tolerance")
    if half <= 0.0:
        raise ValueError("tolerance must be positive; the renderer rejects an empty pick region")
    half = min(half, 0.5)
    px, py = min(max(px, 0.0), 1.0), min(max(py, 0.0), 1.0)

    def span(centre: float) -> tuple[float, float]:
        low, high = centre - half, centre + half
        if low < 0.0:
            return 0.0, 2.0 * half
        if high > 1.0:
            return 1.0 - 2.0 * half, 1.0
        return low, high

    left, right = span(px)
    top, bottom = span(py)
    return left, top, right, bottom


def normalized_rect(body: dict[str, Any]) -> tuple[float, float, float, float]:
    """Return the region a ``/pick`` body asks for.

    Args:
        body: ``{x, y[, tolerance]}`` or ``{left, top, right, bottom}``, normalized to the rendered frame.

    Returns:
        ``(left, top, right, bottom)``.

    Raises:
        ValueError: Neither form is present, or the rectangle is empty or out of range.
    """
    if "x" in body or "y" in body:
        return rect_from_point(body.get("x", 0.0), body.get("y", 0.0), body.get("tolerance", DEFAULT_TOLERANCE))
    missing = [key for key in ("left", "top", "right", "bottom") if key not in body]
    if missing:
        raise ValueError(f"pick needs either {{x, y}} or {{left, top, right, bottom}}; missing {', '.join(missing)}")
    left, top, right, bottom = (_finite(body[key], key) for key in ("left", "top", "right", "bottom"))
    if any(value < 0.0 or value > 1.0 for value in (left, top, right, bottom)):
        raise ValueError("pick region must lie within the normalized viewport [0, 1]")
    if left >= right or top >= bottom:
        raise ValueError("pick region must be nonempty")
    return left, top, right, bottom


def pick_payload(request_id: int, paths: list[str], *, maximum_hits: int, sim_time_ns: int) -> dict[str, Any]:
    """Return the wire form of an answered pick.

    The renderer reports hit paths nearest first and no hit positions, so ``world_position`` is absent.

    Args:
        request_id: Identifier of the answered request.
        paths: Hit prim paths, nearest first.
        maximum_hits: Most hits to return.
        sim_time_ns: Simulation time of the frame that answered.

    Returns:
        ``{"hits": [{"object_id", "prim_path"}], "total_hit_count", "truncated", "pick_id", "sim_time_ns"}``.
    """
    return {
        "hits": [{"object_id": path, "prim_path": path} for path in paths[:maximum_hits]],
        "total_hit_count": len(paths),
        "truncated": len(paths) > maximum_hits,
        "pick_id": int(request_id),
        "sim_time_ns": int(sim_time_ns),
    }
