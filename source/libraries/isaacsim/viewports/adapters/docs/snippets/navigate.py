# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Navigate a RenderProduct's camera without a viewer, starting from a configured pose."""

import numpy as np
from isaacsim.client.prims import Xform
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.context.local import make_local_context
from isaacsim.rendering.lite.gl import RENDERER_ID

context = make_local_context()
context.create()
CameraSensor.define(context, "/Viewer/Camera", provider=RENDERER_ID)

# [start-navigate]
from isaacsim.viewports.adapters import CameraNavigation, RenderProductSource, Viewport

navigation = CameraNavigation(path="/Viewer/Camera", eye=(-4, 3, 2), target=(0, 0, 0))
with Viewport(RenderProductSource(context, "/Viewer/Camera/RenderProduct"), navigation=navigation) as viewport:
    viewport.flush_camera()  # Writes the initial pose; a Viewer does this in control().
    initial = viewport.navigation_state()
    viewport.navigate({"orbit": [30, 0]})  # Gestures only queue the new pose.
    viewport.navigate({"dolly": 0.8})
    assert viewport.flush_camera()  # One write for both gestures.
    assert not viewport.flush_camera()  # Nothing is pending now.
    moved = viewport.navigation_state()
# [end-navigate]

positions, _ = Xform(context, "/Viewer/Camera").get_world_poses()
assert moved != initial, "navigate() changed the orbit state"
assert not np.allclose(np.asarray(positions)[0], (-4, 3, 2), atol=1e-4), "flush_camera() wrote the navigated pose"
np.testing.assert_allclose(np.asarray(positions)[0], np.asarray(moved["eye"]), atol=1e-4)
context.close()
