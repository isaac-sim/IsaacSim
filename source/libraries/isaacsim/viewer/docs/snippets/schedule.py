# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Run viewer control and an OpenGL renderer as participants of a simulation that the loop steps."""

# doc-snippet: requires=cuda,display

import threading
import time

from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.client.prims.shapes import Cube
from isaacsim.context.local import make_local_context
from isaacsim.rendering.lite.gl import RENDERER_ID, GlConfig
from isaacsim.rendering.manager import RendererConfig, make_renderer
from isaacsim.simulation import make_simulation
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports import CameraNavigation, RenderProductSource, Viewport


def close_window_when_drawn() -> None:
    """Stand in for the user: close the Electron window once it has drawn an image, or after two minutes.

    Viewer.close() must run on the viewer's own thread, so this closes the Electron process as the user would.
    """
    # The two minutes start when the viewer exists, so a slow renderer start does not use them up.
    while getattr(globals().get("viewer"), "_desktop", None) is None:
        time.sleep(0.1)
    viewer_ = globals()["viewer"]
    deadline = time.monotonic() + 120
    while time.monotonic() < deadline and not viewer_.ready:
        time.sleep(0.1)
    viewer_._desktop.close()


context = make_local_context()
context.create()
Cube.define(context, "/Cube", sizes=1.0)
camera = CameraSensor.define(context, "/Camera", product_paths=["/Product"], provider=RENDERER_ID).get_cameras()
camera.set_fields_of_view([60.0])
camera.set_local_poses(translations=[0.0, 0.0, 7.0], orientations=[0.0, 0.0, 0.0, 1.0])
context.finalize()
config = RendererConfig()
config.provider_config = GlConfig()
config.render_products = ["/Product"]
config.gpu_presentation = True
renderer = make_renderer(config)
simulation = make_simulation(context.stage_id, startup_timeout_ns=420_000_000_000)
simulation.create()
threading.Thread(target=close_window_when_drawn, daemon=True).start()

# [start-schedule]
from isaacsim.simulation import RationalRate

# context is the finalized local context, and simulation is created on its stage; renderer is a renderer
# participant configured for /Product.
try:
    with (
        Viewport(
            RenderProductSource(context, "/Product", render_var="/Product/LdrColor"),
            navigation=CameraNavigation(path="/Camera"),
        ) as viewport,
        Viewer(viewport, ViewerConfig(rate=RationalRate(60))) as viewer,
    ):
        simulation.attach_participant("viewer_control", viewer.control, position=1)
        simulation.attach_participant("renderer", renderer, position=2)
        while viewer.alive:
            simulation.step(16_666_667)
finally:
    # The viewer and viewport are closed; now close the simulation and its renderer.
    simulation.close()
# [end-schedule]

assert viewer.ready, "Electron never drew an image"
assert simulation.current_time > 0
renderer.close()
context.close()
