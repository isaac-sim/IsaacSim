# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Wire reusable stage and property panels to a scene-aware viewer."""

from __future__ import annotations

import argparse
import math
import time
from collections.abc import Callable
from contextlib import ExitStack
from pathlib import Path

from isaacsim.application.client import renderer_directory, start_desktop
from isaacsim.application.host import (
    AppHost,
    NativeParticipant,
    PipelinePositions,
    RendererMode,
    ViewportSpec,
    World,
    attach_inspection,
    attach_viewports,
)
from isaacsim.rendering.lite.gl import GlConfig
from isaacsim.rendering.manager import RendererConfig, make_renderer
from isaacsim.simulation import RationalRate
from pxr import Sdf


def build_host() -> AppHost:
    """Create a read-only host with hierarchy, inspection, and viewport services."""
    directory = Path(__file__).resolve().parent
    scene = directory / "scene.usda"
    specs: list[ViewportSpec] = []
    positions = PipelinePositions()
    rate = RationalRate(60)

    def viewport_spec(index: int) -> ViewportSpec:
        """Allocate camera and product paths for one client viewport."""
        root = f"/Viewer/View_{index}"
        return ViewportSpec(index, f"{root}/Product", f"{root}/Camera", resolution=(960, 540), distance=5.0)

    def open_world(scene_path: str, wake: Callable[[], None]) -> World:
        """Reopen the example scene and restore existing viewport slots."""
        initial_specs = tuple(specs)
        layer = Sdf.Layer.CreateAnonymous("scene-inspector.usda")
        layer.ImportFromString(scene.read_text(encoding="utf-8"))
        # On reset, reconstruct the private viewports before attaching the renderer.
        for spec in initial_specs:
            root = spec.camera.rsplit("/", 1)[0]
            Sdf.CopySpec(layer, "/Viewer/Template", layer, root)
            layer.GetRelationshipAtPath(f"{spec.product}.camera").targetPathList.explicitItems = [Sdf.Path(spec.camera)]
            layer.GetRelationshipAtPath(f"{spec.product}.orderedVars").targetPathList.explicitItems = [
                Sdf.Path(f"{spec.product}/{spec.render_var}")
            ]
        config = RendererConfig()
        config.provider_config = GlConfig()
        config.rate = rate
        config.render_products = [spec.product for spec in initial_specs]
        config.gpu_presentation = False
        config.cpu_readback = True
        renderer = make_renderer(config)
        world = None
        try:
            world = World.open(
                layer.ExportToString(),
                scene=scene_path,
                rate=rate,
                participants=lambda: [NativeParticipant("renderer", renderer, positions.renderer)],
                capture_position=positions.capture,
                clock_position=positions.clock,
                on_capture_submit=wake,
            )
            attach_viewports(
                world,
                renderers={RendererMode("lite.gl", "OpenGL"): renderer},
                viewport_specs=initial_specs,
                viewport_template="/Viewer/Template",
            )
            attach_inspection(world, wake=wake, positions=positions)
            return world
        except BaseException:
            if world is not None:
                world.close()
            renderer.close()
            raise

    return AppHost(
        open_world=open_world,
        scene=str(scene),
        viewports=specs,
        viewport_factory=viewport_spec,
        renderer_name="lite.gl",
        hidden_roots=("/Viewer",),
        content_writes=False,
        stage_writes=False,
        client_roots=[("/app/", directory / "renderer"), ("/", renderer_directory())],
    )


def main() -> None:
    """Open the viewer until its window closes or the optional time limit passes."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--browser", action="store_true", help="Serve the viewer without launching Electron")
    parser.add_argument("--seconds", type=float, default=0, help="Stop after this many seconds; zero is unlimited")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds < 0:
        parser.error("--seconds must be finite and nonnegative")

    with ExitStack() as stack:
        host = build_host()
        stack.callback(host.stop)
        host.start()
        print("Scene inspector ready.", flush=True)
        desktop = None
        if args.browser:
            print(f"Open {host.url}/index.html?entry=index.js&token={host.token}", flush=True)
        else:
            desktop = start_desktop(
                {
                    "title": "Scene inspector",
                    "rendererDir": str(Path(__file__).resolve().parent / "renderer"),
                    "envPrefix": "SCENE_INSPECTOR",
                },
                environment={"SCENE_INSPECTOR_ATTACH_URL": host.url, "SCENE_INSPECTOR_ATTACH_TOKEN": host.token},
            )
            stack.callback(desktop.close)
        started = time.monotonic()
        while desktop is None or desktop.returncode is None:
            if args.seconds and time.monotonic() - started >= args.seconds:
                break
            time.sleep(0.05)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
