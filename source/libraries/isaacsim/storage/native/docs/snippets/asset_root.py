# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Join an asset-relative path to the configured asset root."""

import os

os.environ["ISAACSIM_ASSET_ROOT"] = "  /data/isaac-assets/  "

# [start-join]
import posixpath

from isaacsim.storage.native import get_asset_root_path

robot_path = posixpath.join(
    get_asset_root_path(),
    "Isaac/Robots/IsaacSim/SimpleArticulation/simple_articulation.usd",
)
# [end-join]

assert robot_path == "/data/isaac-assets/Isaac/Robots/IsaacSim/SimpleArticulation/simple_articulation.usd", robot_path

del os.environ["ISAACSIM_ASSET_ROOT"]
default_root = get_asset_root_path()
assert default_root.startswith("https://") and not default_root.endswith("/"), default_root
