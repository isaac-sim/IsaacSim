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

"""The full-tier RTX renderer library, exposed when its runtime package is installed.

It renders every camera output, path tracing, and lidar, radar and acoustic sensors.
"""

from __future__ import annotations

from importlib import import_module
from importlib.util import find_spec
from typing import Any

#: The RTX renderer's ID, ``"full.rtx"``, which keys its render provider in a sensor participant. It needs no runtime
#: package.
RENDERER_ID = "full.rtx"

__all__ = ["RENDERER_ID", "RtxConfig"]


def __getattr__(name: str) -> Any:
    """Load the RTX renderer library's configuration on demand.

    Args:
        name: Public API name.

    Returns:
        Requested API.

    Raises:
        AttributeError: If the name is not a public API.
        ModuleNotFoundError: If the OVRTX runtime package is not installed.
    """
    if name not in __all__:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    if name in globals():
        return globals()[name]
    value = getattr(import_module(".api", __name__), name)
    globals()[name] = value
    return value


def __dir__() -> list[str]:
    """List public APIs without loading the OVRTX runtime.

    Returns:
        Public API names.
    """
    return sorted(__all__)


# Installed renderers register schemas on import, before consumers populate their first stage.
# Without the runtime package (for example after --no-deps), keep the facade importable and diagnose API access.
if find_spec("ovrtx") is not None:
    _implementation = import_module(".api", __name__)
    for _name in __all__:
        globals()[_name] = getattr(_implementation, _name)
    del _implementation, _name
