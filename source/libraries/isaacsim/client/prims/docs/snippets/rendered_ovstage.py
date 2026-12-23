# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Author an RTX lidar directly on OVStage with explicit typed attributes."""

import numpy as np
from isaacsim.client.prims.sensors.rendered import LidarSensor
from isaacsim.common.interfaces import RationalRate
from isaacsim.context.usd import Backend, make_usd_context

context = make_usd_context(Backend.OVSTAGE)
context.create()

# [start-ovstage]
lidar = LidarSensor.define(context, "/World/Lidar", frame_rate=RationalRate(10))
name = "omni:sensor:LidarWpm:nearRangeM"
lidar.create_attribute(name, "float")
lidar.set_attribute_values(name, np.array([0.5]))
# [end-ovstage]

assert lidar.get_frame_rates() == [RationalRate(10)]
assert lidar.get_attribute_values(name).numpy().tolist() == [[0.5]]
context.close()
