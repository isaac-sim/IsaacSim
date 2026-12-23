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

"""Create simulation participants that run the sensors of any sensor library with ovsensors."""

from __future__ import annotations

from isaacsim.common.system import (
    add_dll_directories,
    find_package_directory,
    get_shared_library_file_name,
    load_shared_library,
)

# Load the OVStage runtime the participant binding links before the binding is imported.
import isaacsim.usd.ovstage  # noqa: F401  # isort: skip


def _load_ovsensors_runtime() -> None:
    """Load the native library of the ``ovsensors`` package before the participant binding needs it.

    Do nothing if the ``ovsensors`` package is not installed. The binding then finds the library by itself, for
    example in a build tree.

    Raises:
        RuntimeError: If the package is installed without its native library, or the library cannot be loaded.
    """
    try:
        runtime = find_package_directory("ovsensors") / "bin"
    except RuntimeError:
        return
    add_dll_directories([runtime])
    load_shared_library(runtime / get_shared_library_file_name("ovsensors"))


_load_ovsensors_runtime()

from isaacsim.sensors.participant.bindings._bindings import make_participant  # noqa: E402

__all__ = [
    "make_participant",
]
