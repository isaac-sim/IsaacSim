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

"""Emit the compatibility packages' one-time deprecation warnings."""

from __future__ import annotations

import carb

_warned_packages: set[str] = set()


def deprecation_message(package: str, replacement: str) -> str:
    """Return the deprecation warning text for one compatibility package.

    Args:
        package: Import name of the deprecated package.
        replacement: API that new code should use instead.

    Returns:
        Warning text naming the package and its replacement.

    Example:

    .. code-block:: python

        >>> deprecation_message("isaacsim.common.logging", "carb.log_warn")
        'isaacsim.common.logging is deprecated and will be removed in a future release. Use carb.log_warn instead.'
    """
    return f"{package} is deprecated and will be removed in a future release. Use {replacement} instead."


def warn_once(package: str, replacement: str) -> None:
    """Log the deprecation warning for a package the first time it is imported in this process.

    The record uses the package name as its Carbonite source and has warning level.

    Args:
        package: Import name of the deprecated package.
        replacement: API that new code should use instead.

    Example:

    .. code-block:: python

        >>> warn_once("isaacsim.common.logging", "carb.log_warn")
    """
    if package in _warned_packages:
        return
    _warned_packages.add(package)
    carb.log(package, carb.logging.LEVEL_WARN, "", "", 0, deprecation_message(package, replacement))
