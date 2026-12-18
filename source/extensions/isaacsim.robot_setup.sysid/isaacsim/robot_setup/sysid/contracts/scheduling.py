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

"""Cooperative scheduling for long-running SysID loops.

Optimizers and rollout loops call :func:`yield_control` between steps so the host
application stays responsive. The host installs how to yield (Isaac Sim updates the Kit
application); without a host, control returns to the asyncio event loop.
"""

from __future__ import annotations

import asyncio
from collections.abc import Awaitable, Callable

YieldHook = Callable[[], Awaitable[None]]


async def _yield_to_event_loop() -> None:
    """Suspend once so other tasks on the event loop can run."""
    await asyncio.sleep(0)


_default_yield: YieldHook = _yield_to_event_loop
_yield_hook: YieldHook | None = None


def set_default_yield(hook: YieldHook) -> None:
    """Install the host application's way of yielding.

    Args:
        hook: Awaitable callback used when no override is set.
    """
    global _default_yield
    _default_yield = hook


def set_yield_hook(hook: YieldHook | None) -> None:
    """Override cooperative scheduling for tests or an embedding application.

    Args:
        hook: Awaitable callback, or ``None`` to restore the host's default yielding.
    """
    global _yield_hook
    _yield_hook = hook


async def yield_control() -> None:
    """Yield to the configured scheduling hook, or to the host's default."""
    await (_yield_hook or _default_yield)()
