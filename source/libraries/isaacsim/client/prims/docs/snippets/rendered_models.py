# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Create lidars with the default and an explicit model schema, then wrap a mixed batch."""

# [start-models]
from isaacsim.client.prims.sensors.rendered import LidarSensor
from isaacsim.context.usd import make_usd_context

context = make_usd_context()
context.create()

wpm = LidarSensor.define(context, "/World/Wpm")
core = LidarSensor.define(
    context,
    "/World/Core",
    model_schema="OmniSensorGenericLidarCoreAPI",
)
mixed = LidarSensor(context, ["/World/Core", "/World/Wpm"])
model_schemas = mixed.get_model_schemas()

assert model_schemas == ["OmniSensorGenericLidarCoreAPI", "OmniSensorGenericLidarWpmAPI"]
assert isinstance(core, LidarSensor) and wpm.get_model_schemas() == ["OmniSensorGenericLidarWpmAPI"]
context.close()
# [end-models]
