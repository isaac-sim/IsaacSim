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

"""Configure LEAPP dependency logging for Kit."""

from __future__ import annotations

import logging
import warnings
from functools import cache


@cache
def configure_dependency_logging() -> None:
    """Use Kit's Python logging bridge for LEAPP console messages."""
    logger = logging.getLogger("leapp")
    reported_cpu_fallback = False

    def filter_record(record: logging.LogRecord) -> bool:
        nonlocal reported_cpu_fallback

        # LEAPP installs a new stderr handler on every `start()`. Its file handler
        # and Kit's root handler already provide file and console logging.
        for handler in list(logger.handlers):
            if isinstance(handler, logging.StreamHandler) and not isinstance(handler, logging.FileHandler):
                logger.removeHandler(handler)
                handler.close()
        if record.levelname in ("SYSTEM", "SECTION", "FATAL"):
            record.levelno = logging.ERROR if record.levelname == "FATAL" else logging.INFO
            record.levelname = logging.getLevelName(record.levelno)
        if record.getMessage() == "CUDA execution provider not available. Falling back to CPU.":
            if reported_cpu_fallback:
                return False
            reported_cpu_fallback = True
        return True

    logger.addFilter(filter_record)
    logging.getLogger("torch.utils.flop_counter").addFilter(
        lambda record: record.getMessage() != "triton not found; flop counting will not work for triton kernels"
    )
    warnings.filterwarnings(
        "ignore",
        message=r"`isinstance\(treespec, LeafSpec\)` is deprecated,",
        category=FutureWarning,
    )
