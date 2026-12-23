# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Register the sensor publication schema for standalone OpenUSD, then apply it to a prim."""

# [start-register]
from isaacsim.sensors.schema import register_schema_paths

register_schema_paths()
from pxr import Usd

stage = Usd.Stage.CreateInMemory()
sensor = stage.DefinePrim("/Sensor")
sensor.ApplyAPI("IsaacSensorPublicationAPI")
# [end-register]

assert sensor.HasAPI("IsaacSensorPublicationAPI")
assert sensor.GetAttribute("isaac:sensor:enabled").Get() is True
assert sensor.HasAttribute("isaac:sensor:provider")
