# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Small Kit widget lifetime helpers shared by the authoring adapters."""

from __future__ import annotations

import asyncio

import omni.kit.app
import omni.ui as ui


def defer_window_destroy(window: ui.Window) -> None:
    """Hide a window during its callback and destroy it after the next frame.

    Args:
        window: Owned Kit window to close.
    """
    window.visible = False

    async def destroy_after_frame() -> None:
        await omni.kit.app.get_app().next_update_async()
        window.destroy()

    asyncio.ensure_future(destroy_after_frame())
