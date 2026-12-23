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

"""Load the renderer runtime owned by the ``ovrtx`` dependency."""

from __future__ import annotations

import importlib
import importlib.util

from isaacsim.common.system import (
    add_dll_directories,
    find_package_directory,
    get_shared_library_file_name,
    load_shared_library,
)

_is_initialized = False


def setup() -> None:
    """Load OVStage and the OVRTX renderer runtime.

    Windows also registers the runtime directory so the renderer can find its plugins.

    Raises:
        ModuleNotFoundError: If the OVRTX runtime package is not installed.
        RuntimeError: If the installed renderer package is invalid or a shared library cannot be loaded.
    """
    global _is_initialized
    if _is_initialized:
        return

    if importlib.util.find_spec("ovrtx") is None:
        raise ModuleNotFoundError(
            "OVRTX rendering requires the ovrtx package. Reinstall isaacsim-rendering-full-rtx with its dependencies.",
            name="ovrtx",
        )

    # The OVStage adapter owns OVStage initialization, which the renderer attaches to.
    importlib.import_module("isaacsim.usd.ovstage")

    binary_directory = find_package_directory("ovrtx") / "bin"
    add_dll_directories([binary_directory])
    load_shared_library(binary_directory / get_shared_library_file_name("ovrtx-dynamic"))
    _is_initialized = True
