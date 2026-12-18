# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Finite-number checks shared by teleop definitions and profiles."""

from __future__ import annotations

import math
from typing import Any


def is_finite_number(value: Any, *, allow_numeric_strings: bool = False) -> bool:
    """Reject booleans, nonnumeric values, overflow, NaN, and infinity.

    Args:
        value: Scalar value to inspect.
        allow_numeric_strings: Accept definition values normalized through float.

    Returns:
        Whether the value represents a finite scalar number.
    """
    if isinstance(value, bool) or (isinstance(value, str) and not allow_numeric_strings):
        return False
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError, OverflowError):
        return False
