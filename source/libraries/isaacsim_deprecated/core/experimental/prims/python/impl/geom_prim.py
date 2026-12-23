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

"""Deprecated ``GeomPrim`` wrapper that preserves the experimental construction semantics.

The Kit-independent :class:`isaacsim.client.prims.physics.ColliderBody` only wraps prims on construction, and applies
the USD/PhysX collision APIs through its static ``apply`` method. The deprecated
``isaacsim.core.experimental.prims.GeomPrim`` it replaces took construction arguments instead, defaulting to
``apply_collision_apis=False`` - it wrapped *existing* prims read-only and did not author collision schemas. This
subclass restores those arguments and that default so existing code (for example motion generation, which only reads
:meth:`isaacsim.client.prims.physics.ColliderBody.get_enabled_collisions`) keeps working without
authoring collision APIs, and without requiring the PhysX USD schemas to be registered in a Kit-free runtime.
"""

from __future__ import annotations

from isaacsim.client.prims.physics import ColliderBody
from isaacsim.core.experimental.utils.impl.stage import _get_simulation_context

from ._context_arguments import preserve_context_free_statics
from ._scalar_first_poses import preserve_scalar_first_poses
from ._transform_arguments import preserve_transform_arguments

__all__ = ["GeomPrim"]


@preserve_context_free_statics
@preserve_transform_arguments
@preserve_scalar_first_poses
class GeomPrim(ColliderBody):
    """Deprecated collider wrapper with non-destructive construction semantics.

    Quaternions are ordered ``wxyz`` on every pose method, as the deprecated experimental wrapper documented,
    rather than the ``xyzw`` of :class:`isaacsim.client.prims.Xform`.

    All other behavior, including
    :meth:`isaacsim.client.prims.physics.ColliderBody.get_enabled_collisions`, is inherited from
    :class:`isaacsim.client.prims.physics.ColliderBody`.

    Args:
        paths: Prim path or paths to wrap.
        apply_collision_apis: Whether to apply collision APIs during construction.
        reset_xform_op_properties: Whether to replace existing transform operations with the standard operation set.
        approximations: Collision approximation name or per-prim names to set, or ``None`` to preserve authored
            values.

    Raises:
        ValueError: If there is no current stage (see ``isaacsim.core.experimental.utils.stage``).
    """

    def __init__(
        self,
        paths: str | list[str],
        *,
        apply_collision_apis: bool = False,
        reset_xform_op_properties: bool = False,
        approximations: str | list[str] | None = None,
    ) -> None:
        super().__init__(_get_simulation_context(), paths)
        if apply_collision_apis:
            self.apply_collision_apis()
        if approximations is not None:
            self.set_collision_approximations(approximations)
        if reset_xform_op_properties:
            self.reset_xform_op_properties()
