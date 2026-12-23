# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Keep rendering an Electron viewer while the loop changes the scene each iteration."""

# doc-snippet: requires=cuda,display

import threading
import time
from contextlib import ExitStack, closing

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
renders_while_ready = []


class CountingRenderer:
    """Forward to the renderer and count renders after a client has drawn."""

    def __init__(self, renderer: StageRenderer) -> None:
        self.renderer = renderer

    def render(self) -> None:
        """Render, and count the render when a client has already drawn."""
        self.renderer.render()
        if viewer.ready:
            renders_while_ready.append(time.monotonic())


def close_window_after_scene_changes() -> None:
    """Stand in for the user: close the Electron window after it has shown several changed scenes."""
    deadline = time.monotonic() + 120
    while len(renders_while_ready) < 10 and time.monotonic() < deadline:
        time.sleep(0.05)
    # Viewer.close() must run on the viewer's own thread, so close the Electron process as the user would.
    viewer._desktop.close()


stack = ExitStack()
context = stack.enter_context(closing(make_local_context()))
context.create()
Cube.define(context, "/Cube", sizes=1.0)
DomeLight.define(context, "/Light").set_intensities([1000.0])
CameraSensor.define(context, CAMERA, provider=RENDERER_ID).get_cameras().set_fields_of_view([60.0])
context.finalize()
config = RendererConfig()
config.provider_config = GlConfig()
config.render_products = [PRODUCT]
config.gpu_presentation = True
config.cpu_readback = False
renderer = CountingRenderer(stack.enter_context(StageRenderer(context.stage_id, config)))
navigation = CameraNavigation(path=CAMERA, eye=(-3.7, 2.8, 1.9), target=(0, 0, 0))
viewport = stack.enter_context(Viewport(RenderProductSource(context, PRODUCT), navigation=navigation))
viewer = stack.enter_context(Viewer(viewport, ViewerConfig(title="My simulation")))
threading.Thread(target=close_window_after_scene_changes, daemon=True).start()

# [start-scene-changed]
scene_changed = False
while viewer.control(interval=1 / 60):
    if viewer.ready:
        # Advance your simulation here.
        scene_changed = True
    if viewer.should_render(scene_changed):
        renderer.render()
        scene_changed = False
# [end-scene-changed]

stack.close()
assert len(renders_while_ready) >= 10, "Scene changes did not keep the viewer rendering"
