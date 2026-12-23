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

"""Simulation data context argument, which the deprecated wrappers did not take.

The ``isaacsim.client`` classes take a simulation data context as the first argument of their static
``are_of_type`` and ``resolve_paths`` methods. The deprecated ``isaacsim.core.experimental`` wrappers took only the
paths, so this module restores those signatures, passing a context attached to the current stage of
``isaacsim.core.experimental.utils.stage``.
"""

from __future__ import annotations

from typing import Any, TypeVar

from isaacsim.core.experimental.utils.impl.stage import _get_simulation_context

__all__ = ["preserve_context_free_statics"]

_T = TypeVar("_T", bound=type)


def _replace(cls: type, name: str, replacement: Any) -> None:
    """Install a context-free static method on the class, unless it already inherits one."""
    if getattr(getattr(cls, name, None), "_context_free", False):
        return
    replacement._context_free = True
    replacement.__qualname__ = f"{cls.__qualname__}.{name}"
    replacement.__module__ = cls.__module__
    setattr(cls, name, staticmethod(replacement))


def preserve_context_free_statics(cls: _T) -> _T:
    """Replace the class ``are_of_type`` and ``resolve_paths`` methods with ones that take no context.

    Args:
        cls: Class deriving from an ``isaacsim.client`` wrapper.

    Returns:
        The same class, with its static methods replaced.
    """
    original_resolve_paths = cls.resolve_paths

    def resolve_paths(paths: str | list[str], raise_on_mixed_paths: bool = True) -> tuple[list[str], list[str]]:
        """Resolve literal and regular-expression paths against the current stage.

        Args:
            paths: Prim path or paths, optionally containing regular expressions.
            raise_on_mixed_paths: Whether to raise when existing and non-existing paths are mixed.

        Returns:
            The existing paths and the non-existing paths.

        Raises:
            ValueError: If there is no current stage (see ``isaacsim.core.experimental.utils.stage``).
        """
        return original_resolve_paths(_get_simulation_context(), paths, raise_on_mixed_paths=raise_on_mixed_paths)

    _replace(cls, "resolve_paths", resolve_paths)

    original_are_of_type = getattr(cls, "are_of_type", None)
    if original_are_of_type is not None:

        def are_of_type(paths: str | list[str]) -> Any:
            """Check whether the prims at the given paths are of the type handled by this class.

            Args:
                paths: Prim path or paths, optionally containing regular expressions.

            Returns:
                Boolean flags (shape ``(N, 1)``), one per resolved prim.

            Raises:
                ValueError: If there is no current stage (see ``isaacsim.core.experimental.utils.stage``).
            """
            return original_are_of_type(_get_simulation_context(), paths)

        _replace(cls, "are_of_type", are_of_type)
    return cls
