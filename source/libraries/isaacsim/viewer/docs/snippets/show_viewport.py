# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Render a cube with OpenGL and show it in an Electron viewer until the window closes."""

# doc-snippet: requires=cuda,display

import threading
import time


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


threading.Thread(target=close_window_when_drawn, daemon=True).start()

# [start-show]
from contextlib import closing

from isaacsim.client.prims.lights import DomeLight
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.client.prims.shapes import Cube
from isaacsim.context.local import make_local_context
from isaacsim.rendering.lite.gl import RENDERER_ID, GlConfig
from isaacsim.rendering.manager import RendererConfig, StageRenderer
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports import CameraNavigation, RenderProductSource, Viewport

CAMERA = "/Viewer/Camera"
PRODUCT = f"{CAMERA}/RenderProduct"

with closing(make_local_context()) as context:
    context.create()
    Cube.define(context, "/Cube", sizes=1.0)
    DomeLight.define(context, "/Light").set_intensities([1000.0])
    camera = CameraSensor.define(context, CAMERA, provider=RENDERER_ID)
    camera.get_render_products().set_resolutions([960, 540])
    camera.get_cameras().set_fields_of_view([60.0])
    context.finalize()

    navigation = CameraNavigation(path=CAMERA, eye=(-3.7, 2.8, 1.9), target=(0, 0, 0))
    config = RendererConfig()
    config.provider_config = GlConfig()
    config.render_products = [PRODUCT]
    config.gpu_presentation = True
    config.cpu_readback = False
    with (
        StageRenderer(context.stage_id, config) as renderer,
        Viewport(RenderProductSource(context, PRODUCT), navigation=navigation) as viewport,
        Viewer(viewport, ViewerConfig(title="My simulation")) as viewer,
    ):
        while viewer.control(interval=1 / 60):
            if viewer.should_render():
                renderer.render()
# [end-show]

assert viewer.ready, "Electron never drew an image"
assert not viewer.alive
