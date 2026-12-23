# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Create, wrap, and configure RTX lidars and cameras, and add a lidar firing pattern."""

# [start-create]
import numpy as np
from isaacsim.client.prims.sensors.rendered import LidarSensor
from isaacsim.common.interfaces import RationalRate
from isaacsim.context.usd import make_usd_context

context = make_usd_context()
context.create()
lidar = LidarSensor.define(
    context,
    ["/World/LidarA", "/World/LidarB"],
    outputs=["PointCloud"],
    output_channels={"PointCloud": ["Coordinates", "Counts", "Intensity"]},
    frame_rate=RationalRate(30000, 1001),
)
lidar.set_local_poses(translations=np.array([[0.0, 0.0, 1.0]]))
lidar.set_configuration("omni:sensor:LidarWpm:elementsCoordsType", "CARTESIAN")
products = lidar.get_render_products()
variables = lidar.get_render_vars("PointCloud")

# Wrapping validates the sensor/output associations without authoring opinions.
wrapped = LidarSensor(context, lidar.paths)
# [end-create]

from isaacsim.common.exceptions import StatusError

assert lidar.get_frame_rates() == [RationalRate(30000, 1001)] * 2
assert products.get_camera_paths() == ["/World/LidarA", "/World/LidarB"]
assert variables.paths == ["/World/LidarA/RenderProduct/PointCloud", "/World/LidarB/RenderProduct/PointCloud"]
assert lidar.get_attribute_values("omni:sensor:LidarWpm:elementsCoordsType") == ["CARTESIAN", "CARTESIAN"]
assert wrapped.paths == lidar.paths

# [start-cameras]
from isaacsim.client.prims.sensors.rendered import CameraSensor

cameras = CameraSensor.define(
    context,
    ["/World/CameraA", "/World/CameraB"],
    outputs=["LdrColor", "NormalSD"],
)
normals = cameras.get_render_vars("NormalSD")
# [end-cameras]

assert normals.paths == ["/World/CameraA/RenderProduct/NormalSD", "/World/CameraB/RenderProduct/NormalSD"]

# [start-firing-pattern]
# Use the default pattern p001's emitter azimuths, shifted by half a degree.
azimuths = lidar.get_attribute_values("omni:sensor:LidarWpm:firingPattern:p001:azimuthDeg").numpy()[0] + 0.5
selected = np.array([1])
lidar.apply_sensor_api(
    "OmniSensorGenericLidarWpmFiringPatternAPI",
    instance_name="p002",
    indices=selected,
)
lidar.set_configuration(
    "omni:sensor:LidarWpm:firingPattern:p002:azimuthDeg",
    azimuths[None, :],
    indices=selected,
)
# [end-firing-pattern]

written = lidar.get_attribute_values("omni:sensor:LidarWpm:firingPattern:p002:azimuthDeg", indices=selected)
assert np.allclose(written.numpy(), azimuths[None, :])
try:  # The unselected LidarA did not receive the second pattern.
    lidar.get_attribute_values("omni:sensor:LidarWpm:firingPattern:p002:azimuthDeg", indices=np.array([0]))
except StatusError:
    pass
else:
    raise AssertionError("LidarA has the p002 firing pattern")
assert lidar.get_model_schemas() == ["OmniSensorGenericLidarWpmAPI"] * 2
context.close()
