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

"""USD stage behind the common simulation stage interface."""

from __future__ import annotations

from .scene_root import make_scene_root_layer

# Load the exceptions, interfaces and USD backend packages before the bindings: they register the StatusError
# translator and the interface base types, and preload the native USD runtimes the bindings resolve at import.
from isaacsim.common.exceptions import StatusCode, StatusError  # isort: skip
from isaacsim.common.interfaces import IPrim as _IPrim, IStage as _IStage  # isort: skip
import isaacsim.usd.openusd  # noqa: F401  # isort: skip
import isaacsim.usd.ovstage  # noqa: F401  # isort: skip
from isaacsim.context.usd.bindings._bindings import Backend, UsdContext, make_usd_context  # isort: skip

_IPrim.register(UsdContext)
_IStage.register(UsdContext)

__all__ = [
    "Backend",
    "StatusCode",
    "StatusError",
    "UsdContext",
    "make_scene_root_layer",
    "make_usd_context",
]
