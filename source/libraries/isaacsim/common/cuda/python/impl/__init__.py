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

"""Query the optional CUDA driver and locate CUDA Toolkit libraries.

Importing this package never requires CUDA: without a driver, :func:`is_available` returns ``False``.

>>> from isaacsim.common.cuda import get_device_count, is_available
>>> get_device_count() if is_available() else 0  # doctest: +NO_CHECK
1
"""

from isaacsim.common.cuda.bindings._bindings import ToolkitLibrary as ToolkitLibrary
from isaacsim.common.cuda.bindings._bindings import find_device as find_device
from isaacsim.common.cuda.bindings._bindings import get_device_count as get_device_count
from isaacsim.common.cuda.bindings._bindings import is_available as is_available
from isaacsim.common.cuda.bindings._bindings import is_integrated_device as is_integrated_device

from .toolkit_library import get_toolkit_library_candidates

__all__ = [
    "ToolkitLibrary",
    "find_device",
    "get_device_count",
    "get_toolkit_library_candidates",
    "is_available",
    "is_integrated_device",
]
