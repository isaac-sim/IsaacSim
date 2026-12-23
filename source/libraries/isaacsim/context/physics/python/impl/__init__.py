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

"""Physics engine data behind the common simulation stage interface."""

from __future__ import annotations

from isaacsim.common.exceptions import StatusCode, StatusError  # isort: skip
from isaacsim.common.interfaces import IPrim as _IPrim, IStage as _IStage  # isort: skip
import isaacsim.physics.manager  # noqa: F401  # isort: skip
from isaacsim.context.physics.bindings._bindings import PhysicsContext, make_physics_context  # isort: skip

_IPrim.register(PhysicsContext)
_IStage.register(PhysicsContext)

__all__ = [
    "PhysicsContext",
    "StatusCode",
    "StatusError",
    "make_physics_context",
]
