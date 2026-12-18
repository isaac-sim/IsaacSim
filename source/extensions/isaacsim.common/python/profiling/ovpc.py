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

"""Deprecated no-op stand-in for the profiling decorator that Isaac Sim 6.3 libraries used.

:func:`profile` accepts the released arguments and returns the decorated function unchanged, so no zone is
recorded. New code uses ``carb.profiler.profile(zone_name=...)``.
"""

from __future__ import annotations

import enum
from collections.abc import Callable
from typing import Any, ParamSpec, TypeVar, overload

from ..impl.deprecation import warn_once

__all__ = ["InstrumentationMode", "profile"]

warn_once(__name__, "carb.profiler.profile(zone_name=...)")

_P = ParamSpec("_P")
_R = TypeVar("_R")


class InstrumentationMode(enum.IntFlag):
    """Profiling operations a caller could request. The compatibility decorator performs none of them.

    Example:

    .. code-block:: python

        >>> from isaacsim.common.profiling.ovpc import InstrumentationMode

        >>> InstrumentationMode.ALL == InstrumentationMode.TIMING | InstrumentationMode.RECORD | InstrumentationMode.NVTX
        True
    """

    TIMING = 1
    """Elapsed-time measurement."""
    RECORD = 2
    """Recording into a collection session."""
    NVTX = 4
    """NVTX ranges."""
    ALL = TIMING | RECORD | NVTX
    """Every operation."""


@overload
def profile(
    function: Callable[_P, _R],
    *,
    name: str | None = None,
    category: Any = None,
    modes: int = InstrumentationMode.ALL,
    domain: int = 0,
    color: int = 0,
    on_timing: Callable[..., Any] | None = None,
) -> Callable[_P, _R]: ...


@overload
def profile(
    function: None = None,
    *,
    name: str | None = None,
    category: Any = None,
    modes: int = InstrumentationMode.ALL,
    domain: int = 0,
    color: int = 0,
    on_timing: Callable[..., Any] | None = None,
) -> Callable[[Callable[_P, _R]], Callable[_P, _R]]: ...


def profile(
    function: Callable[_P, _R] | None = None,
    *,
    name: str | None = None,
    category: Any = None,
    modes: int = InstrumentationMode.ALL,
    domain: int = 0,
    color: int = 0,
    on_timing: Callable[..., Any] | None = None,
) -> Callable[_P, _R] | Callable[[Callable[_P, _R]], Callable[_P, _R]]:
    """Accept the released profiling decorator's arguments and leave the function unwrapped.

    Use it bare (``@profile``) or with arguments (``@profile(name=...)``). The arguments are ignored.

    Args:
        function: Function to decorate when used without arguments.
        name: Ignored zone name.
        category: Ignored category.
        modes: Ignored instrumentation modes.
        domain: Ignored NVTX domain.
        color: Ignored NVTX color.
        on_timing: Ignored timing callback.

    Returns:
        ``function`` itself when it is given, otherwise a decorator that returns its argument unchanged.

    Example:

    .. code-block:: python

        >>> from isaacsim.common.profiling import ovpc

        >>> def step() -> None: ...
        >>> ovpc.profile(name="step")(step) is step
        True
    """

    def decorate(original: Callable[_P, _R]) -> Callable[_P, _R]:
        return original

    return decorate if function is None else decorate(function)
