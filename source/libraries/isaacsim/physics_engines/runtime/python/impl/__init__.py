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

"""Prepare the installed physics engine runtimes, and resolve prim paths and check schemas on OVStage stages.

Call :func:`setup` before stage population to register physics schemas and load
all installed engine runtimes. Generic OVStage loading belongs to
:ref:`isaacsim.usd.ovstage <isaacsim-usd-ovstage>`. Engine facades call setup before
their bindings load. Setup does not import or modify the process-wide ``pxr`` package.

    >>> from isaacsim.physics_engines.runtime import setup
    >>> setup()
"""

from typing import Any

from .runtime import setup

__all__ = ["count_applied_schemas_in_prim_range", "have_applied_schemas", "resolve_paths", "setup"]

_NATIVE_ATTRIBUTES = frozenset({"count_applied_schemas_in_prim_range", "have_applied_schemas", "resolve_paths"})


def __getattr__(name: str) -> Any:
    """Load the native stage queries on first use, so :func:`setup` stays importable without them.

    Args:
        name: Attribute requested from the module.

    Returns:
        The requested attribute.

    Raises:
        AttributeError: If the module has no such attribute.

    """
    if name in _NATIVE_ATTRIBUTES:
        from isaacsim.physics_engines.runtime.bindings import _bindings

        return getattr(_bindings, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
