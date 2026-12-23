# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Show an OpenGL viewport of a scene beside images the application draws itself, in one viewer."""

from __future__ import annotations

import argparse
import itertools
import threading
from contextlib import ExitStack

import numpy as np
from isaacsim.client.prims.lights import DomeLight
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.client.prims.shapes import Cube
from isaacsim.context.local import make_local_context
from isaacsim.rendering import manager
from isaacsim.rendering.lite import gl
from isaacsim.simulation import FrameClock, RationalRate, make_simulation
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports import CallbackSource, CameraNavigation, RenderProductSource, Viewport, ViewportFrame

CAMERA_PATH = "/Viewer/Camera"
PRODUCT_PATH = f"{CAMERA_PATH}/RenderProduct"


class Canvas:
    """Images the application draws, at the size the viewer last asked for.

    The viewer calls ``read`` and ``resize`` from its own threads, so both share a lock with ``draw``.
    """

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.width, self.height = 320, 240
        self.frame: ViewportFrame | None = None

    def resize(self, *, visible: bool, width: int, height: int) -> None:
        """Draw later images at the size of the pane that shows them.

        Args:
            visible: Whether a pane shows the canvas.
            width: Pane width in pixels.
            height: Pane height in pixels.
        """
        # Hidden or closed demands carry no new pane size; keep drawing at the last visible one.
        if visible:
            with self.lock:
                self.width, self.height = width, height

    def draw(self, frame: int) -> None:
        """Draw the image for one step.

        Args:
            frame: Index of the step that just ran.
        """
        with self.lock:
            width, height = self.width, self.height
        # Diagonal stripes that move one pixel per frame, as RGBA with a top-left origin.
        x, y = np.meshgrid(np.arange(width), np.arange(height))
        stripes = ((x + y + frame) // 16) % 2 == 0
        pixels = np.zeros((height, width, 4), dtype=np.uint8)
        pixels[..., :3] = np.where(stripes[..., None], (230, 120, 40), (30, 30, 60))
        pixels[..., 3] = 255
        # Frame ids start at one, so no image looks like the (0, 0) publication reported before the first one.
        image = ViewportFrame(pixels=pixels, frame_id=frame + 1)
        with self.lock:
            self.frame = image

    def read(self) -> ViewportFrame | None:
        """Return the newest image, or None before the first step.

        Returns:
            The newest image, or None before the first step.
        """
        with self.lock:
            return self.frame


def main() -> None:
    """Render a cube with OpenGL in one viewport, and show the application's own images in another."""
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
        # `CameraSensor.define` also defines the camera's RenderProduct, with an LdrColor output, at PRODUCT_PATH.
        camera = CameraSensor.define(context, CAMERA_PATH, provider=gl.RENDERER_ID)
        camera.get_render_products().set_resolutions([320, 240])
        # A wide field of view, so the cube fills the view from the navigation distance.
        camera.get_cameras().set_fields_of_view([60.0])
        context.finalize()

        # The renderer participant renders with the library its provider config names, here OpenGL.
        config = manager.RendererConfig()
        config.provider_config = gl.GlConfig()
        config.render_products = [PRODUCT_PATH]
        config.rate = rate
        config.gpu_presentation = not args.headless
        config.cpu_readback = args.headless
        canvas = Canvas()
        renderer = manager.make_renderer(config)
        cleanup.callback(renderer.close)
        simulation = make_simulation(context.stage_id, startup_timeout_ns=420_000_000_000)
        cleanup.enter_context(simulation)
        simulation.create()
        # Frames that OpenGL publishes into the simulation; the viewer can move this camera.
        scene = Viewport(
            RenderProductSource(context, PRODUCT_PATH),
            navigation=CameraNavigation(path=CAMERA_PATH, eye=(-3.70241, 2.789966, 1.873033), target=(0, 0, 0)),
            label="Scene",
        )
        cleanup.enter_context(scene)
        # Frames that the application returns from a callback; the viewer only displays them, so this
        # viewport has no navigation and needs its own source_id.
        drawn = Viewport(CallbackSource(canvas.read, demand=canvas.resize), source_id="canvas", label="Canvas")
        cleanup.enter_context(drawn)
        viewer = Viewer([scene, drawn], ViewerConfig(title="Callback viewport", desktop=not args.headless, rate=rate))
        cleanup.enter_context(viewer)
        simulation.attach_participant("viewer_control", viewer.control, position=1)
        simulation.attach_participant("lite_gl", renderer, position=2)
        clock = FrameClock(rate, realtime=not args.headless)
        for frame in frames:
            if not viewer.alive:
                break
            simulation.step(clock.next_interval_ns())
            # Draw after each step; the viewer shows the newest image whenever a pane next reads.
            canvas.draw(frame)
    print("Rendered a scene viewport and a callback viewport")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
