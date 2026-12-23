# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Display one scene through an OpenGL and an OVRTX viewport, side by side in one viewer."""

from __future__ import annotations

import argparse
import itertools
from contextlib import ExitStack

from isaacsim.client.prims.lights import DomeLight
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.client.prims.shapes import Cube
from isaacsim.context.local import make_local_context

# Import both backends before creating the stage, so their schemas are registered.
from isaacsim.rendering import manager
from isaacsim.rendering.full import rtx
from isaacsim.rendering.lite import gl
from isaacsim.simulation import FrameClock, RationalRate, make_simulation
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports import CameraNavigation, RenderProductSource, Viewport

LITE_GL_CAMERA_PATH = "/Viewer/OpenGL"
LITE_GL_PRODUCT_PATH = f"{LITE_GL_CAMERA_PATH}/RenderProduct"
FULL_RTX_CAMERA_PATH = "/Viewer/Ovrtx"
FULL_RTX_PRODUCT_PATH = f"{FULL_RTX_CAMERA_PATH}/RenderProduct"


def main() -> None:
    """Give each renderer its own camera and RenderProduct, and show both in one window."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Render without opening Electron.")
    parser.add_argument("--frames", type=int, help="Stop after this many frames; default: until the window closes.")
    args = parser.parse_args()
    if args.frames is not None and args.frames <= 0:
        parser.error("--frames must be positive")

    rate = RationalRate(60)
    frame_limit = args.frames if args.frames is not None else (300 if args.headless else None)
    frames = range(frame_limit) if frame_limit is not None else itertools.count()

    with ExitStack() as cleanup:
        context = make_local_context()
        context.create()
        cleanup.callback(context.close)
        Cube.define(context, "/Cube", sizes=1.0)
        DomeLight.define(context, "/Light").set_intensities([1000.0])
        # Each renderer renders only its own RenderProduct, so each viewport needs its own camera and product.
        # `CameraSensor.define` gives each camera a RenderProduct at <camera>/RenderProduct with an LdrColor output.
        cameras = CameraSensor.define(context, [LITE_GL_CAMERA_PATH, FULL_RTX_CAMERA_PATH])
        # Each product's provider token names the renderer that draws it: OpenGL draws the first, and RTX, define()'s
        # default, the second.
        cameras.get_render_products().set_publication(provider=gl.RENDERER_ID, indices=[0])
        cameras.get_render_products().set_resolutions([[320, 240], [320, 240]])
        # A wide field of view, so the cube fills the view from the navigation distance.
        cameras.get_cameras().set_fields_of_view([60.0, 60.0])
        context.finalize()

        # Each renderer participant renders with the library its provider config names: OpenGL, and the RTX renderer.
        lite_gl_config = manager.RendererConfig()
        lite_gl_config.provider_config = gl.GlConfig()
        lite_gl_config.render_products = [LITE_GL_PRODUCT_PATH]
        lite_gl_config.rate = rate
        lite_gl_config.gpu_presentation = not args.headless
        lite_gl_config.cpu_readback = args.headless
        full_rtx_config = manager.RendererConfig()
        full_rtx_config.render_products = [FULL_RTX_PRODUCT_PATH]
        full_rtx_config.rate = rate
        full_rtx_config.provider_config = rtx.RtxConfig()
        lite_gl_renderer = manager.make_renderer(lite_gl_config)
        cleanup.callback(lite_gl_renderer.close)
        full_rtx_renderer = manager.make_renderer(full_rtx_config)
        cleanup.callback(full_rtx_renderer.close)
        simulation = make_simulation(context.stage_id, startup_timeout_ns=420_000_000_000)
        cleanup.enter_context(simulation)
        simulation.create()
        lite_gl_view = Viewport(
            RenderProductSource(context, LITE_GL_PRODUCT_PATH),
            navigation=CameraNavigation(path=LITE_GL_CAMERA_PATH, eye=(-3.70241, 2.789966, 1.873033), target=(0, 0, 0)),
            label="OpenGL",
        )
        cleanup.enter_context(lite_gl_view)
        full_rtx_view = Viewport(
            RenderProductSource(context, FULL_RTX_PRODUCT_PATH),
            navigation=CameraNavigation(
                path=FULL_RTX_CAMERA_PATH, eye=(-3.70241, 2.789966, 1.873033), target=(0, 0, 0)
            ),
            label="OVRTX",
        )
        cleanup.enter_context(full_rtx_view)
        # The viewer opens the viewports side by side, in the order given.
        viewer = Viewer(
            [lite_gl_view, full_rtx_view],
            ViewerConfig(title="OpenGL and OVRTX viewports", desktop=not args.headless, rate=rate),
        )
        cleanup.enter_context(viewer)
        # Viewer control applies both viewports' camera input before either renderer runs in a step.
        simulation.attach_participant("viewer_control", viewer.control, position=1)
        simulation.attach_participant("lite_gl", lite_gl_renderer, position=2)
        simulation.attach_participant("full_rtx", full_rtx_renderer, position=3)
        clock = FrameClock(rate, realtime=not args.headless)
        for _ in frames:
            if not viewer.alive:
                break
            simulation.step(clock.next_interval_ns())
    print("Rendered OpenGL and OVRTX viewports of one scene")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
