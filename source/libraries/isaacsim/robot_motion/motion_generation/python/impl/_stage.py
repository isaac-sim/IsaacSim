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

"""Resolve an explicitly owned OpenUSD simulation context."""

from isaacsim.context.usd import Backend, UsdContext
from pxr import Usd, UsdUtils


def get_stage(context: UsdContext) -> Usd.Stage:
    """Get the live stage of an OpenUSD simulation context.

    Args:
        context: Created OpenUSD context retained by the caller.

    Returns:
        The context's live USD stage.

    Raises:
        ValueError: If the context is not an open OpenUSD stage.
    """
    if context.backend != Backend.OPENUSD:
        raise ValueError("Motion-generation geometry queries require an OpenUSD UsdContext context.")
    stage = UsdUtils.StageCache.Get().Find(Usd.StageCache.Id.FromLongInt(context.stage_id))
    if not stage:
        raise ValueError("The motion-generation simulation context has no open stage.")
    return stage
