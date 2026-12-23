# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Show two cameras of one scene side by side in an Electron viewer."""

# doc-snippet: requires=cuda,display

import threading
import time

from isaacsim.client.prims.lights import DomeLight
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.client.prims.shapes import Cube
from isaacsim.context.local import make_local_context
from isaacsim.rendering.lite.gl import RENDERER_ID, GlConfig
from isaacsim.rendering.manager import RendererConfig, StageRenderer
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports import CameraNavigation, RenderProductSource, Viewport

published = {}
window_shows = {}


def close_window_when_both_shown() -> None:
    """Stand in for the user: close the window once it has drawn and both viewports have frames, or after two minutes.

    A separate subscription to each source reads its frames. Viewer.close() must run on the viewer's own thread, so
    this closes the Electron process as the user would.
    """
    # The two minutes start when the viewer exists, so a slow renderer start does not use them up.
    while getattr(globals().get("viewer"), "_desktop", None) is None:
        time.sleep(0.1)
    deadline = time.monotonic() + 120
    panes = {}
    try:
        while time.monotonic() < deadline:
            shown = globals().get("viewer")
            if shown is not None and shown.alive and shown.ready:
                # Record what the window's own panes request before the check subscriptions add demand.
                if not window_shows:
                    visible = {v.source_id: shown.manager.is_visible(v.source_id) for v in (left, right)}
                    if all(visible.values()) or time.monotonic() > deadline - 60:
                        window_shows.update(visible)
                if window_shows:
                    for viewport in (left, right):
                        if viewport.source_id not in panes:
                            pane = shown.manager.open(viewport.source_id, owner="check")["id"]
                            shown.manager.update(pane, owner="check", visible=True, width=96, height=54)
                            panes[viewport.source_id] = pane
                        frame = shown.manager.read_frame(panes[viewport.source_id], owner="check")
                        if frame is not None:
                            published[viewport.source_id] = frame.read_pixels()
                    if len(published) == 2:
                        break
            time.sleep(0.1)
    finally:
        desktop = getattr(globals().get("viewer"), "_desktop", None)
        if desktop is not None:
            desktop.close()


context = make_local_context()
context.create()
Cube.define(context, "/Cube", sizes=1.0)
# A red marker near the right camera and far from the left one, so it looks bigger from the right.
Cube.define(context, "/Marker", sizes=0.5, colors=[[1.0, 0.0, 0.0]]).set_local_poses(translations=[2.0, 0.0, 0.0])
DomeLight.define(context, "/Light").set_intensities([1000.0])
threading.Thread(target=close_window_when_both_shown, daemon=True).start()

# [start-several]
cameras = CameraSensor.define(context, ["/Viewer/Left", "/Viewer/Right"], provider=RENDERER_ID)
cameras.get_cameras().set_fields_of_view([60.0, 60.0])
context.finalize()

left_product, right_product = "/Viewer/Left/RenderProduct", "/Viewer/Right/RenderProduct"
config = RendererConfig()
config.provider_config = GlConfig()
config.render_products = [left_product, right_product]
with (
    StageRenderer(context.stage_id, config) as renderer,
    Viewport(
        RenderProductSource(context, left_product),
        navigation=CameraNavigation(path="/Viewer/Left", eye=(-5, 3, 3), target=(0, 0, 0)),
        label="Left",
    ) as left,
    Viewport(
        RenderProductSource(context, right_product),
        navigation=CameraNavigation(path="/Viewer/Right", eye=(5, 3, 3), target=(0, 0, 0)),
        label="Right",
    ) as right,
    Viewer([left, right], ViewerConfig(title="Two cameras")) as viewer,
):
    while viewer.control(interval=1 / 60):
        if viewer.should_render():
            renderer.render()
# [end-several]

assert viewer.ready and not viewer.alive
assert window_shows == {left.source_id: True, right.source_id: True}, f"Window panes visible: {window_shows}"
for source_id in (left.source_id, right.source_id):
    pixels = published.get(source_id)
    assert pixels is not None, f"{source_id} published no frame"
    assert pixels[..., :3].max() > pixels[..., :3].min(), f"{source_id} shows no cube"
assert (left.source_id, right.source_id) == (f"{left_product}/LdrColor", f"{right_product}/LdrColor")
# Each viewport shows its own camera: a shared or swapped camera would not make the marker bigger on the right.
left_red, right_red = (
    ((pixels[..., 0].astype(int) - pixels[..., 1:3].max(axis=-1)) > 64).sum()
    for pixels in (published[left.source_id], published[right.source_id])
)
assert left_red > 0 and 2 * left_red < right_red, f"Red marker pixels: left {left_red}, right {right_red}"
context.close()
