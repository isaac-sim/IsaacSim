# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Open a USD file in the shared Electron viewer."""

from __future__ import annotations

import argparse
import math
import time
from contextlib import ExitStack
from dataclasses import replace
from pathlib import Path
from urllib.parse import urlsplit

from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.context.usd import make_scene_root_layer
from isaacsim.rendering.lite.gl import RENDERER_ID, GlConfig
from isaacsim.rendering.manager import RendererConfig, make_renderer
from isaacsim.simulation import FrameClock, RationalRate, make_simulation
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports import CameraNavigation, RenderProductSource, Viewport
from pxr import Sdf, Tf, Usd, UsdGeom, UsdUtils

CAMERA_PATH = "/IsaacSimViewer/Camera"
PRODUCT_PATH = "/IsaacSimViewer/Product"


def check_scene(scene: str) -> str:
    """Check a USD source before the viewer composes it, and make a local path absolute.

    The viewer's stage composes the source on OpenUSD, which skips a sublayer that it cannot open, so a URL that
    OpenUSD does not open is refused here rather than shown as an empty scene.

    Args:
        scene: Local USD file, ``file://`` URL, or URL that OpenUSD's resolver opens.

    Returns:
        The source, with a local path made absolute.

    Raises:
        FileNotFoundError: A local file does not exist.
        RuntimeError: OpenUSD cannot open the URL.
    """
    scheme = urlsplit(scene).scheme
    if scheme == "file":
        return scene
    if scheme in {"http", "https", "omni", "omniverse"}:
        try:
            opened = Sdf.Layer.FindOrOpen(scene) is not None
        except Tf.ErrorException:
            opened = False
        if not opened:
            raise RuntimeError(f"Could not open USD source: {scene}")
        return scene
    path = Path(scene).expanduser().resolve()
    if not path.is_file():
        raise FileNotFoundError(f"USD file does not exist: {path}")
    return str(path)


def add_viewer_camera(context: LocalContext) -> CameraNavigation:
    """Add a viewer camera and its render product, framing the geometry of the context's stage.

    Args:
        context: Authoring context whose stage holds the scene.

    Returns:
        Navigation of the viewer camera, starting from a framing of the scene.
    """
    stage = UsdUtils.StageCache.Get().Find(Usd.StageCache.Id.FromLongInt(context.stage_id))
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    extent = bounds.ComputeWorldBound(stage.GetPseudoRoot()).ComputeAlignedRange()
    navigation = CameraNavigation(path=CAMERA_PATH, world_up=(0.0, 0.0, 1.0))
    if not extent.IsEmpty():
        target = tuple(extent.GetMidpoint())
        distance = max(2.0, extent.GetSize().GetLength() * 1.5)
        direction = (-1.0, 1.0, 0.5)
        eye = tuple(center + distance * axis / 1.5 for center, axis in zip(target, direction, strict=True))
        navigation = replace(navigation, eye=eye, target=target)
    camera = CameraSensor.define(context, navigation.path, product_paths=[PRODUCT_PATH], provider=RENDERER_ID)
    camera.get_render_products().set_resolutions([960, 540])
    # A wide field of view, so the scene fits in view from the eye chosen above.
    camera.get_cameras().set_fields_of_view([60.0])
    return navigation


def main() -> None:
    """Display the selected file until the viewer closes or its run limit is reached."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "scene",
        nargs="?",
        default=str(Path(__file__).with_name("scene.usda")),
        help="USD file, or a URL that OpenUSD opens",
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--browser", action="store_true", help="Serve the viewer without launching Electron")
    mode.add_argument("--headless", action="store_true", help="Read rendered images without a desktop or browser")
    parser.add_argument("--frames", type=int, default=0, help="Stop after this many rendered frames; zero is unlimited")
    parser.add_argument("--seconds", type=float, default=0, help="Stop after this many seconds; zero is unlimited")
    args = parser.parse_args()
    if args.frames < 0 or not math.isfinite(args.seconds) or args.seconds < 0:
        parser.error("--frames and --seconds must be finite and nonnegative")
    rate = RationalRate(60)
    config = RendererConfig()
    config.provider_config = GlConfig()
    config.render_products = [PRODUCT_PATH]
    config.rate = rate
    config.gpu_presentation = not (args.browser or args.headless)
    config.cpu_readback = args.browser or args.headless
    with ExitStack() as cleanup:
        context = make_local_context()
        # The stage sublayers the scene, so that its references and textures keep their asset anchors, and carries the
        # scene's own stage metadata, which does not compose through sublayers.
        context.create_from_string(make_scene_root_layer(check_scene(args.scene)).ExportToString())
        cleanup.callback(context.close)
        navigation = add_viewer_camera(context)
        # The simulation stage convention check refuses a scene that is not Z-up in meters and kilograms.
        context.finalize()
        renderer = make_renderer(config)
        cleanup.callback(renderer.close)
        simulation = make_simulation(context.stage_id, startup_timeout_ns=420_000_000_000)
        cleanup.enter_context(simulation)
        simulation.create()
        viewport = Viewport(RenderProductSource(context, PRODUCT_PATH), navigation=navigation)
        cleanup.enter_context(viewport)
        viewer = Viewer(
            viewport, ViewerConfig(title="USD Viewer", desktop=not (args.browser or args.headless), rate=rate)
        )
        cleanup.enter_context(viewer)
        simulation.attach_participant("viewer_control", viewer.control, position=1)
        simulation.attach_participant("renderer", renderer, position=2)
        print("USD scene ready.", flush=True)
        if args.browser:
            print(f"Open {viewer.url}", flush=True)
        started = time.monotonic()
        clock = FrameClock(rate, realtime=not args.headless)
        frames = 0
        while viewer.alive:
            simulation.step(clock.next_interval_ns())
            if args.headless or (viewport.visible and viewer.ready):
                frames += 1
                if args.frames and frames >= args.frames:
                    break
            if args.seconds and time.monotonic() - started >= args.seconds:
                break
        if frames:
            print(f"Rendered {frames} frame(s).", flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
