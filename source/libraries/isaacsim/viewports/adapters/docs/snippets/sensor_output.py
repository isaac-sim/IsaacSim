# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Show the color output that a camera sensor publishes, with navigation and click rays."""

from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.context.local import make_local_context

context = make_local_context()
context.create()
CameraSensor.define(context, "/Viewer/Camera")
context.finalize()

# [start-sensor-output]
from isaacsim.viewports.adapters import CameraNavigation, SensorOutputSource, Viewport

# In a viewer process, `context` is the stage-free RemoteContext of the run, such as
# make_remote_context(connection, simulation_id, stage_free=True); the sensor renders in another process.
clicks = []
viewport = Viewport(
    SensorOutputSource(context, "/Viewer/Camera/RenderProduct"),
    navigation=CameraNavigation(path="/Viewer/Camera", eye=(4.0, -6.0, 3.0)),
    on_click=lambda origin, direction: clicks.append(direction),
)
# [end-sensor-output]

assert viewport.source.render_var == "/Viewer/Camera/RenderProduct/LdrColor"
assert viewport.read_publication() == (0, 0), "no frame is published before the sensor runs"
viewport.navigate({"click": [0.5, 0.5]})
assert len(clicks) == 1
viewport.close()
context.close()
