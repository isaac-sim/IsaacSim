# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Register codeless contact, IMU, joint state, and physics raycast schemas for OpenUSD.

Import before creating a stage or querying Usd.SchemaRegistry. The packaged
OmniSensor resources provide the common prim type and sensor API.
"""

from pathlib import Path

from pxr import Plug

_root = Path(__file__).resolve().parent
_registry = Plug.Registry()
_registry.RegisterPlugins(str(_root / "dependencies" / "omni_sensors"))
_registry.RegisterPlugins(str(_root / "sensor_schema"))
_plugin = _registry.GetPluginWithName("isaacSensorSchema")
if _plugin is None or _plugin.metadata.get("IsaacPhysicsSensorSchemaVersion") != 1:
    raise RuntimeError(
        "Incompatible isaacSensorSchema plugin is already registered. "
        "Remove legacy sensor schema plugins (including older isaacsim-robot-schema packages) "
        "and restart the process. Existing sensor USD assets do not need to be removed."
    )

__all__: list[str] = []
