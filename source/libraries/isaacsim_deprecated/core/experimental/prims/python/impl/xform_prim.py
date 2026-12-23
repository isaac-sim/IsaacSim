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

"""Deprecated ``XformPrim`` wrapper that preserves experimental construction and quaternion semantics."""

from __future__ import annotations

import warnings

from isaacsim.client.prims import Xform
from isaacsim.core.experimental.utils.impl.stage import _get_simulation_context

from ._context_arguments import preserve_context_free_statics
from ._scalar_first_poses import preserve_scalar_first_poses
from ._transform_arguments import preserve_transform_arguments

__all__ = ["XformPrim"]


@preserve_context_free_statics
@preserve_transform_arguments
@preserve_scalar_first_poses
class XformPrim(Xform):
    """Deprecated transform wrapper with non-destructive construction semantics.

    Prims at non-existing paths are created as USD Xform prims before being wrapped, as the deprecated
    experimental wrapper did.

    Quaternions are ordered ``wxyz`` on every pose method, as the deprecated experimental wrapper documented,
    rather than the ``xyzw`` of :class:`isaacsim.client.prims.Xform`. The placement keyword arguments are
    injected by ``preserve_transform_arguments``.

    Args:
        paths: Prim path or paths to create or wrap.
        resolve_paths: Deprecated and ignored; paths are always resolved. Passing ``False`` emits a warning.
        reset_xform_op_properties: Whether to replace existing transform operations with the standard operation set.

    Keyword Args:
        positions: Positions in the world frame. Mutually exclusive with ``translations``.
        translations: Translations in the local frame. Mutually exclusive with ``positions``.
        orientations: Orientations in the local frame (shape ``(N, 4)``, quaternion ``wxyz``); they are applied
            after any ``positions``.
        scales: Scales to apply to the prims.

    Raises:
        ValueError: If both ``positions`` and ``translations`` are specified, or there is no current stage (see
            ``isaacsim.core.experimental.utils.stage``).
    """

    def __init__(
        self,
        paths: str | list[str],
        *,
        resolve_paths: bool = True,
        reset_xform_op_properties: bool = False,
    ) -> None:
        if not resolve_paths:
            warnings.warn(
                "'resolve_paths' is ignored: paths are always resolved, and non-existing prims are created",
                DeprecationWarning,
                stacklevel=2,
            )
        # The deprecated wrapper created the prims at non-existing paths, which the client class leaves to 'define'.
        context = _get_simulation_context()
        if Xform.resolve_paths(context, paths)[1]:
            Xform.define(context, paths)
        # The placement arguments are added by the decorator, which forwards the rest here.
        super().__init__(context, paths)
        if reset_xform_op_properties:
            self.reset_xform_op_properties()
