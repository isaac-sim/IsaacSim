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

"""The lite-tier Vulkan renderer library, a lightweight raster camera renderer, and its settings.

It renders color and depth. For lidars, radars and path tracing, use ``isaacsim.rendering.full.rtx``.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

# The renderer participant renders with Vulkan; importing it initializes OVStage.
import isaacsim.rendering.manager  # noqa: F401
from isaacsim.rendering.lite.vk.bindings._bindings import (
    RENDERER_ID,
    AmbientOcclusionSettings,
    ShadingMode,
    ShadingSettings,
    VkConfig,
)


def provider_library() -> Path:
    """Return the Vulkan provider library installed with this package's native module.

    ``VkConfig`` names it by default; native hosts get the same path from their default ``VkConfig``.

    Returns:
        Absolute path of the provider library.
    """
    return Path(VkConfig().library)


def _name_the_mdl_runtime() -> None:
    """Name the bundled MDL runtime to the provider on Windows, unless the environment already names one.

    On Linux the provider loads the MDL runtime from the ``mdl`` directory beside itself; on Windows it reads these
    variables, so they must be set before the first renderer loads its materials.
    """
    if sys.platform != "win32":
        return
    runtime = provider_library().parent / "mdl"
    for variable, name in (
        ("OVR_MDL_LIBRARY", "libmdl_sdk.dll"),
        ("OVR_MDL_DISTILLER", "mdl_distiller.dll"),
        ("OVR_MDL_IMAGE_PLUGIN", "nv_openimageio.dll"),
    ):
        # The provider treats an empty value as unset.
        if not os.environ.get(variable):
            os.environ[variable] = str(runtime / name)


_name_the_mdl_runtime()

__all__ = [
    "RENDERER_ID",
    "AmbientOcclusionSettings",
    "VkConfig",
    "ShadingMode",
    "ShadingSettings",
    "provider_library",
]
