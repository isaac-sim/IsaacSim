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

"""Utilities for determining USD prim shape types in the Isaac Sim robot motion generation system."""

from isaacsim.client.prims.meshes import Mesh
from isaacsim.client.prims.shapes import Capsule, Cone, Cube, Cylinder, Plane, Shape, Sphere
from isaacsim.context.usd import UsdContext

from ..._stage import get_stage


def get_shape_type(context: UsdContext, prim_path: str) -> type[Shape]:
    """Return the supported Shape type for a prim path.

    Args:
        context: OpenUSD simulation context that owns the queried stage.
        prim_path: USD prim path to classify.

    Returns:
        Shape type associated with the prim path.

    Raises:
        RuntimeError: Raised when the prim type is not supported.

    Example:

    .. code-block:: python

        >>> from isaacsim.robot_motion.motion_generation.impl.utils.prims import get_shape_type
        >>> prim_path = "/World/SomeShape"
        >>> _ = get_shape_type(context, prim_path)  # doctest: +SKIP
    """
    prim = get_stage(context).GetPrimAtPath(prim_path)

    if prim.IsA("Sphere"):
        return Sphere

    if prim.IsA("Cube"):
        return Cube

    if prim.IsA("Cone"):
        return Cone

    if prim.IsA("Plane"):
        return Plane

    if prim.IsA("Capsule"):
        return Capsule

    if prim.IsA("Cylinder"):
        return Cylinder

    if prim.IsA("Mesh"):
        return Mesh

    raise RuntimeError(
        f"Prim path {prim_path} does not point to a supported shape type. Supported shape types are: "
        "Sphere, Cube, Cone, Plane, Capsule, Cylinder, Mesh."
    )
