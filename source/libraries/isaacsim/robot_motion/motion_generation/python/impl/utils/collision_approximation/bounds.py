# SPDX-FileCopyrightText: Copyright (c) 2021-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Provides utilities for computing bounding boxes and collision approximations for USD prims."""

import numpy as np
from isaacsim.context.usd import UsdContext
from pxr import Usd, UsdGeom

from ..._stage import get_stage
from .bounding_geometries import AABB, OBB


def compute_obb(
    context: UsdContext,
    bbox_cache: UsdGeom.BBoxCache,
    prim_path: str,
) -> OBB:
    """Compute an oriented bounding box for a prim path.

    Args:
        context: OpenUSD simulation context that owns the queried stage.
        bbox_cache: Bounding box cache for prim queries.
        prim_path: USD prim path to compute bounds for.

    Returns:
        Oriented bounding box for the prim.

    Example:

    .. code-block:: python

        >>> from pxr import Usd
        >>> from isaacsim.robot_motion.motion_generation.impl.utils.collision_approximation import (
        ...     compute_obb,
        ...     create_bbox_cache,
        ... )
        >>> bbox_cache = create_bbox_cache(Usd.TimeCode.Default())
        >>> prim_path = "/World/SomePrim"
        >>> _ = compute_obb(context, bbox_cache=bbox_cache, prim_path=prim_path)  # doctest: +SKIP
    """
    bound = bbox_cache.ComputeUntransformedBound(get_stage(context).GetPrimAtPath(prim_path))
    # Gf rotation extraction already accounts for USD's row-vector matrix convention.
    quaternion = bound.GetMatrix().ExtractRotation().GetQuat()
    rotation = np.array([*quaternion.GetImaginary(), quaternion.GetReal()])
    return OBB(
        rotation=rotation,
        center=np.array(bound.ComputeCentroid()),
        half_side_lengths=np.array(bound.GetRange().GetSize()) * 0.5,
    )


def compute_world_aabb(
    context: UsdContext,
    bbox_cache: UsdGeom.BBoxCache,
    prim_path: str,
) -> AABB:
    """Compute a world-space axis-aligned bounding box for a prim path.

    Args:
        context: OpenUSD simulation context that owns the queried stage.
        bbox_cache: Bounding box cache for prim queries.
        prim_path: USD prim path to compute bounds for.

    Returns:
        Axis-aligned bounding box for the prim in world coordinates.

    Example:

    .. code-block:: python

        >>> from pxr import Usd
        >>> from isaacsim.robot_motion.motion_generation.impl.utils.collision_approximation import (
        ...     compute_world_aabb,
        ...     create_bbox_cache,
        ... )
        >>> bbox_cache = create_bbox_cache(Usd.TimeCode.Default())
        >>> prim_path = "/World/SomePrim"
        >>> _ = compute_world_aabb(context, bbox_cache=bbox_cache, prim_path=prim_path)  # doctest: +SKIP
    """
    bounds = bbox_cache.ComputeWorldBound(get_stage(context).GetPrimAtPath(prim_path)).ComputeAlignedRange()
    return AABB(min_bounds=np.array(bounds.GetMin()), max_bounds=np.array(bounds.GetMax()))


def create_bbox_cache(
    time: Usd.TimeCode = Usd.TimeCode.Default(), *, use_extents_hint: bool = True
) -> UsdGeom.BBoxCache:
    """Create a default-purpose bounding cache for the requested time.

    Args:
        time: Time at which to evaluate bounds.
        use_extents_hint: Whether to use authored extent hints.

    Returns:
        A bounding cache for default-purpose geometry.
    """
    return UsdGeom.BBoxCache(time, [UsdGeom.Tokens.default_], useExtentsHint=use_extents_hint)
