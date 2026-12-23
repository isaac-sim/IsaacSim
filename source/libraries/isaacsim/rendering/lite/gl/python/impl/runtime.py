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

"""Initialize the OmniClient runtime owned by the ``ovstage`` dependency."""

from __future__ import annotations

import importlib
import sys

from isaacsim.common.system import (
    add_dll_directories,
    find_package_directory,
    get_shared_library_file_name,
    load_shared_library,
)

_is_initialized = False


def setup() -> None:
    """Load OVStage and its OmniClient libraries before the viewport binding.

    Raises:
        RuntimeError: If the required OVStage or OmniClient runtime is missing.
    """
    global _is_initialized
    if _is_initialized:
        return

    # The Foundation adapter owns OVStage initialization, including its loader
    # hint and complete Windows plugin search path.
    importlib.import_module("isaacsim.usd.ovstage")

    omni_client_directory = find_package_directory("ovstage") / "bin" / "plugins" / "omni.client.lib"
    if sys.platform == "win32" and not add_dll_directories([omni_client_directory]):
        raise RuntimeError(f"Required native dependency directory was not found: {omni_client_directory}")

    load_shared_library(omni_client_directory / get_shared_library_file_name("omniclient"))
    _is_initialized = True
