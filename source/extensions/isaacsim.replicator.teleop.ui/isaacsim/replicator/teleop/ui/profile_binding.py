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

"""Bind completed panel edits to core profile state without callback recursion."""

from collections.abc import Callable, Iterator
from contextlib import contextmanager
from functools import wraps
from typing import Any


class ProfilePanelMixin:
    """State the profile decorators read, supplied by the owning window at construction.

    Panels call :meth:`_init_profile_panel` first in ``__init__``. A window that renders the shared
    profile into the panels passes its runtime and the panel's profile section name, and builds the
    panel with ``rendering_profile=True`` so widget creation never reaches the controllers; it then
    calls :meth:`enable_profile_edits` once the widgets exist.
    """

    def _init_profile_panel(
        self, runtime: Any = None, profile_section: str = "", rendering_profile: bool = False
    ) -> None:
        """Initialise the profile-binding state.

        Args:
            runtime: Shared interactive runtime, or None for a standalone panel.
            profile_section: Name of this panel's section in the teleop profile.
            rendering_profile: Whether widget edits are suppressed until :meth:`enable_profile_edits`.
        """
        self._runtime = runtime
        self._profile_section = profile_section
        self._rendering_profile = rendering_profile
        self._profile_edit_depth = 0

    def enable_profile_edits(self) -> None:
        """Start publishing widget edits to the runtime profile."""
        self._rendering_profile = False

    @contextmanager
    def _rendering(self) -> Iterator[None]:
        """Suppress widget callbacks while widgets are hydrated from the profile."""
        previous = self._rendering_profile
        self._rendering_profile = True
        try:
            yield
        finally:
            self._rendering_profile = previous


def profile_edit(method: Callable) -> Callable:
    """Suppress edits while rendering; publish the outermost completed edit.

    Args:
        method: Panel method to wrap.

    Returns:
        Wrapped panel method.
    """

    @wraps(method)
    def edit(self: Any, *args: Any, **kwargs: Any) -> Any:
        runtime = self._runtime
        if self._rendering_profile:
            return None
        depth = self._profile_edit_depth
        self._profile_edit_depth = depth + 1
        try:
            return method(self, *args, **kwargs)
        finally:
            self._profile_edit_depth = depth
            if depth == 0 and runtime is not None:
                _publish_panel(self, runtime)

    return edit


def profile_values(method: Callable) -> Callable:
    """Group widget hydration so intermediate values cannot be published."""

    @wraps(method)
    def update(self: Any, *args: Any, **kwargs: Any) -> Any:
        depth = self._profile_edit_depth
        self._profile_edit_depth = depth + 1
        try:
            return method(self, *args, **kwargs)
        finally:
            self._profile_edit_depth = depth
            runtime = self._runtime
            if depth == 0 and runtime is not None and not self._rendering_profile:
                _publish_panel(self, runtime)

    return update


def _publish_panel(panel: object, runtime: object) -> None:
    name = panel._profile_section
    if name in ("floating", "ik"):
        runtime.configured[name] = dict(panel._configured)
    elif name == "grasp":
        runtime.configured[name] = {side: panel._ss(side).is_configured for side in ("left", "right")}
    elif name == "locomotion":
        runtime.locomotion_configured = panel._configured
    runtime.record_section(name, panel.collect_profile())
