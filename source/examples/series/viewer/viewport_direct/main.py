# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Display a cube by calling the renderer and viewer directly."""

from __future__ import annotations

import argparse
import itertools
from contextlib import ExitStack

from isaacsim.client.prims.lights import DomeLight
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.client.prims.shapes import Cube
from isaacsim.context.local import make_local_context
from isaacsim.rendering.lite.gl import RENDERER_ID, GlConfig
from isaacsim.rendering.manager import RendererConfig, StageRenderer
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports import CameraNavigation, RenderProductSource, Viewport

CAMERA_PATH = "/Viewer/Camera"
PRODUCT_PATH = f"{CAMERA_PATH}/RenderProduct"


def main() -> None:
    """Author the scene, then apply input and render on demand for independent presentation."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Render without opening Electron.")
    parser.add_argument(
        "--frames", type=int, help="Stop after this many loop iterations; default: until the window closes."
    )
    args = parser.parse_args()
    if args.frames is not None and args.frames <= 0:
        parser.error("--frames must be positive")

    frame_limit = args.frames if args.frames is not None else (300 if args.headless else None)
    frames = range(frame_limit) if frame_limit is not None else itertools.count()

    with ExitStack() as cleanup:
        context = make_local_context()
        context.create()
        cleanup.callback(context.close)
        Cube.define(context, "/Cube", sizes=1.0)
        DomeLight.define(context, "/Light").set_intensities([1000.0])
        # `CameraSensor.define` also defines the camera's RenderProduct, with an LdrColor output, at PRODUCT_PATH.
        camera = CameraSensor.define(context, CAMERA_PATH, provider=RENDERER_ID)
        camera.get_render_products().set_resolutions([320, 240])
        # A wide field of view, so the cube fills the view from the navigation distance.
        camera.get_cameras().set_fields_of_view([60.0])
        context.finalize()

        # Render with OpenGL when the application asks, without a simulation schedule.
        config = RendererConfig()
        config.provider_config = GlConfig()
        config.render_products = [PRODUCT_PATH]
        config.gpu_presentation = True
        config.cpu_readback = args.headless
        renderer = StageRenderer(context.stage_id, config)
        cleanup.enter_context(renderer)
        viewport = Viewport(
            RenderProductSource(context, PRODUCT_PATH),
            navigation=CameraNavigation(path=CAMERA_PATH, eye=(-3.70241, 2.789966, 1.873033), target=(0, 0, 0)),
        )
        cleanup.enter_context(viewport)
        viewer = Viewer(viewport, ViewerConfig(title="Direct viewport", desktop=not args.headless))
        cleanup.enter_context(viewer)
        for _ in frames:
            if not viewer.control(interval=0.0 if args.headless else 1 / 60):
                break
            if args.headless or viewer.should_render():
                renderer.render()
        # Cleanup closes the viewer, viewport and renderer before their borrowed context.
    print("Rendered lite.gl through the direct viewport")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
