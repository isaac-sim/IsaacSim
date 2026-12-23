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

"""The scene every context case authors: one prim of each concrete shape and light class."""

from __future__ import annotations

from isaacsim.client.prims import lights, shapes
from isaacsim.client.stage import Stage

# Abstract bases have no prim type of their own to define.
_ABSTRACT = frozenset({"Shape", "Light"})

# Every concrete prim class the scene defines, in definition order.
PRIM_CLASSES = tuple(
    getattr(package, name) for package in (shapes, lights) for name in package.__all__ if name not in _ABSTRACT
)


def prim_path(prim_class: type) -> str:
    """Return the path of a prim class's prim in the scene.

    Args:
        prim_class: A class of :data:`PRIM_CLASSES`.

    Returns:
        The prim's path.
    """
    return f"/World/{prim_class.__name__}"


def author(context: object) -> None:
    """Define the scene's prims in a context that is authoring.

    Args:
        context: A context in its authoring phase.
    """
    Stage(context).define_prim("/World")
    for prim_class in PRIM_CLASSES:
        prim_class.define(context, prim_path(prim_class))
