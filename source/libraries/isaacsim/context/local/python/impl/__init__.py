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

"""Local context that authors through OpenUSD and simulates through OVStage and physics."""

from __future__ import annotations

from isaacsim.common.exceptions import StatusCode, StatusError  # isort: skip
from isaacsim.common.interfaces import IPrim as _IPrim, IStage as _IStage  # isort: skip
import isaacsim.context.physics  # noqa: F401  # isort: skip
import isaacsim.context.usd  # noqa: F401  # isort: skip
from isaacsim.context.local.bindings._bindings import (  # isort: skip
    LocalContext,
    make_local_context,
    run_command_statistics,
)

_IPrim.register(LocalContext)
_IStage.register(LocalContext)

__all__ = [
    "LocalContext",
    "StatusCode",
    "StatusError",
    "make_local_context",
    "run_command_statistics",
]
