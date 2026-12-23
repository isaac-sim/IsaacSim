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

"""Deprecated prim wrapper that keeps the context-free signatures of the experimental API."""

from __future__ import annotations

from isaacsim.client.prims import Prim as _ClientPrim
from isaacsim.core.experimental.utils.impl.stage import _get_simulation_context

from ._context_arguments import preserve_context_free_statics

__all__ = ["Prim"]


@preserve_context_free_statics
class Prim(_ClientPrim):
    """Deprecated prim wrapper whose constructor and ``resolve_paths`` take no simulation data context.

    .. deprecated::
        Use :class:`isaacsim.client.prims.Prim` instead.

    Args:
        paths: Prim path or paths, optionally containing regular expressions.
        resolve_paths: Whether to resolve and validate the paths during construction.

    Raises:
        ValueError: If there is no current stage (see ``isaacsim.core.experimental.utils.stage``).
    """

    def __init__(self, paths: str | list[str], *, resolve_paths: bool = True) -> None:
        super().__init__(_get_simulation_context(), paths, resolve_paths=resolve_paths)
