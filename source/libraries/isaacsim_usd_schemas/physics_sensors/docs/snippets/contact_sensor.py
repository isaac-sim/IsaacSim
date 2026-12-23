# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Define a contact sensor prim with the physics sensor schema."""

# [start-define]
import isaacsim.sensors.physics.schema  # Registers the schema.
from pxr import Usd

stage = Usd.Stage.CreateInMemory()
sensor = stage.DefinePrim("/Contact", "IsaacContactSensor")
sensor.GetAttribute("omni:sensor:frameRate").Set((240.0, 1.0))
# [end-define]

# The registered schema gives the prim its type, the built-in model API, and the frame-rate attribute.
assert sensor.IsA(Usd.Typed)
assert "IsaacContactSensorAPI" in sensor.GetAppliedSchemas()
assert tuple(sensor.GetAttribute("omni:sensor:frameRate").Get()) == (240, 1)
