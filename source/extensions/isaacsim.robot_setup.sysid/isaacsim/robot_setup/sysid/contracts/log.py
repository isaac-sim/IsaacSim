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

"""Diagnostic logging for SysID code that runs without a host application.

Calibration and ingest code log through :func:`log_info` and :func:`log_warn`. The host
installs where messages go (Isaac Sim routes them to the Carbonite log); without a host,
they go to the standard ``logging`` module.
"""

from __future__ import annotations

import logging
from collections.abc import Callable

LogFunction = Callable[[str], None]

_logger = logging.getLogger("isaacsim.robot_setup.sysid")
_log_info: LogFunction = _logger.info
_log_warn: LogFunction = _logger.warning


def set_log_functions(*, info: LogFunction, warn: LogFunction) -> None:
    """Install the host application's informational and warning log functions.

    Args:
        info: Receives informational messages.
        warn: Receives warnings.
    """
    global _log_info, _log_warn
    _log_info = info
    _log_warn = warn


def log_info(message: str) -> None:
    """Log an informational message through the installed host logger.

    Args:
        message: Message text.
    """
    _log_info(message)


def log_warn(message: str) -> None:
    """Log a warning through the installed host logger.

    Args:
        message: Message text.
    """
    _log_warn(message)
