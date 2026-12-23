# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Display a cube with scheduled control and rendering, and independent presentation."""

from __future__ import annotations

import argparse
import itertools
from contextlib import ExitStack

from isaacsim.client.prims.lights import DomeLight
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.client.prims.shapes import Cube
from isaacsim.context.local import make_local_context
from isaacsim.simulation import FrameClock, RationalRate, make_simulation
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports import CameraNavigation, RenderProductSource, Viewport

CAMERA_PATH = "/Viewer/Camera"
PRODUCT_PATH = f"{CAMERA_PATH}/RenderProduct"


def main() -> None:
    """Attach the three phases explicitly and let the simulation schedule them."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=("lite.gl", "full.rtx"), default="lite.gl")
    parser.add_argument("--headless", action="store_true", help="Render without opening Electron.")
    parser.add_argument("--frames", type=int, help="Stop after this many frames; default: until the window closes.")
    args = parser.parse_args()
    if args.frames is not None and args.frames <= 0:
        parser.error("--frames must be positive")

    # Import the backend before creating the stage so its schemas are registered.
    from isaacsim.rendering.manager import RendererConfig, make_renderer

    if args.backend == "lite.gl":
        from isaacsim.rendering.lite.gl import RENDERER_ID
        from isaacsim.rendering.lite.gl import GlConfig as ProviderConfig
    else:
        from isaacsim.rendering.full.rtx import RENDERER_ID
        from isaacsim.rendering.full.rtx import RtxConfig as ProviderConfig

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
        camera = CameraSensor.define(context, CAMERA_PATH, provider=RENDERER_ID)
        camera.get_render_products().set_resolutions([320, 240])
        # A wide field of view, so the cube fills the view from the navigation distance.
        camera.get_cameras().set_fields_of_view([60.0])
        context.finalize()

        config = RendererConfig()
        config.render_products = [PRODUCT_PATH]
        config.rate = rate
        # The participant renders with the library its provider config names.
        config.provider_config = ProviderConfig()
        if args.backend == "lite.gl":
            config.gpu_presentation = not args.headless
            config.cpu_readback = args.headless
        renderer = make_renderer(config)
        cleanup.callback(renderer.close)
        simulation = make_simulation(context.stage_id, startup_timeout_ns=420_000_000_000)
        cleanup.enter_context(simulation)
        simulation.create()
        viewport = Viewport(
            RenderProductSource(context, PRODUCT_PATH),
            navigation=CameraNavigation(path=CAMERA_PATH, eye=(-3.70241, 2.789966, 1.873033), target=(0, 0, 0)),
        )
        cleanup.enter_context(viewport)
        viewer = Viewer(viewport, ViewerConfig(title="Orchestrated viewport", desktop=not args.headless, rate=rate))
        cleanup.enter_context(viewer)
        simulation.attach_participant("viewer_control", viewer.control, position=1)
        simulation.attach_participant("renderer", renderer, position=2)
        clock = FrameClock(rate, realtime=not args.headless)
        for _ in frames:
            if not viewer.alive:
                break
            simulation.step(clock.next_interval_ns())
    print(f"Rendered {args.backend} through the orchestrated viewport")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
