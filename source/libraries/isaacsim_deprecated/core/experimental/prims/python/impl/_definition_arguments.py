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

"""Create-or-wrap construction, which the client classes split into a constructor and ``define``.

The deprecated ``isaacsim.core.experimental`` wrappers created the prims when the given paths did not exist and
wrapped them otherwise, taking initialization arguments (``sizes``, ``colors``, ...) on construction in both cases.
The ``isaacsim.client`` classes that replace them only wrap existing prims on construction and create new ones
through the static ``define`` method, which alone takes the initialization arguments. This module puts the
deprecated behavior back.
"""

from __future__ import annotations

from collections.abc import Callable
from typing import Any, TypeVar

from isaacsim.client.prims import Prim
from isaacsim.core.experimental.utils.impl.stage import _get_simulation_context

__all__ = ["preserve_create_or_wrap"]

_T = TypeVar("_T", bound=type)


def preserve_create_or_wrap(**setters: str | None) -> Callable[[_T], _T]:
    """Make a wrapper's constructor create the prims at non-existing paths before wrapping them.

    New prims are created through the class ``define`` method, which receives every initialization argument.
    Existing prims are wrapped, and each initialization argument is then applied through its setter.

    Args:
        **setters: Name of the setter method that applies each initialization argument to existing prims, or
            ``None`` for arguments that only apply when creating prims.

    Returns:
        Class decorator that replaces the constructor in place.
    """

    def decorator(cls: _T) -> _T:
        original = cls.__init__

        def __init__(  # noqa: D417
            self: Any, paths: str | list[str], *, reset_xform_op_properties: bool = False, **kwargs: Any
        ) -> None:
            """Create the prims if the paths do not exist, then wrap them.

            Args:
                paths: Prim path or paths to create or wrap.
                reset_xform_op_properties: Whether to replace existing transform operations with the standard set.
                    Prims created here always get the standard set.
                **kwargs: Initialization arguments accepted by the class ``define`` method.

            Raises:
                TypeError: If an initialization argument is not supported by the class.
            """
            unexpected = set(kwargs) - set(setters)
            if unexpected:
                raise TypeError(f"{cls.__name__}() got unexpected keyword arguments: {sorted(unexpected)}")
            context = _get_simulation_context()
            _, nonexistent_paths = Prim.resolve_paths(context, paths)
            if nonexistent_paths:
                cls.define(context, paths, **kwargs)
                original(self, context, paths)
                return
            original(self, context, paths)
            if reset_xform_op_properties:
                self.reset_xform_op_properties()
            for name, value in kwargs.items():
                if value is not None and setters[name] is not None:
                    getattr(self, setters[name])(value)

        cls.__init__ = __init__
        cls._create_or_wrap_setters = setters
        return cls

    return decorator
