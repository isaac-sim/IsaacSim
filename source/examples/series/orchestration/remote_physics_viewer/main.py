# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Watch a falling cube in the viewer's process while PhysX simulates it in a second process, physics.py."""

from __future__ import annotations

import argparse
import subprocess
import sys
import threading
from contextlib import ExitStack
from pathlib import Path

from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.rendering.lite.gl import RENDERER_ID, GlConfig
from isaacsim.rendering.manager import RendererConfig, make_renderer
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import FrameClock, RationalRate, make_simulation
from isaacsim.transport.grpc import GrpcListener, GrpcListenerConfig
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports import CameraNavigation, RenderProductSource, Viewport
from scene import RATE, SIMULATION_ID, author_scene

STEPS = 120


def cube_height(context: LocalContext) -> float:
    """Read the cube's height through the viewer process's context, from the pose the physics process publishes.

    Args:
        context: The viewer process's context over its stage.

    Returns:
        Height of the cube's center in meters.
    """
    return float(context.read("/World/Cube", "omni:fabric:worldMatrix").numpy().reshape(16)[14])


def run_viewer(visible: bool) -> None:
    """Own the stage and the run, render and show it, and serve physics to its own process.

    Args:
        visible: Whether to open Electron; headless runs render CPU images and finish after the drop.

    Raises:
        RuntimeError: The physics process failed.
    """
    # Headless checks need sampled images, not a desktop stream.
    render_rate = RATE if visible else RationalRate(2)
    render_config = RendererConfig()
    render_config.provider_config = GlConfig()
    render_config.render_products = ["/Viewer/Product"]
    render_config.rate = render_rate
    render_config.gpu_presentation = visible
    render_config.cpu_readback = not visible

    with ExitStack() as cleanup:
        context = make_local_context()
        context.create()
        cleanup.callback(context.close)
        author_scene(context)
        navigation = CameraNavigation(path="/Viewer/Camera", eye=(-5.2, 3.9, 3.4), target=(0.0, 0.0, 0.75))
        camera = CameraSensor.define(context, navigation.path, product_paths=["/Viewer/Product"], provider=RENDERER_ID)
        camera.get_render_products().set_resolutions([960, 540])
        # A wide field of view, so the scene fits in view from the navigation eye.
        camera.get_cameras().set_fields_of_view([60.0])
        context.finalize()
        renderer = make_renderer(render_config)
        cleanup.callback(renderer.close)
        simulation = make_simulation(context.stage_id, startup_timeout_ns=420_000_000_000)
        cleanup.enter_context(simulation)
        simulation.create()
        viewport = Viewport(RenderProductSource(context, "/Viewer/Product"), navigation=navigation)
        cleanup.enter_context(viewport)
        viewer = Viewer(
            viewport,
            ViewerConfig(title="Falling Cube, Physics in Another Process", desktop=visible, rate=render_rate),
        )
        cleanup.enter_context(viewer)
        simulation.attach_participant("viewer_control", viewer.control, position=1)
        # Physics runs in the other process; its initialization activation publishes its initial state.
        simulation.attach_participant("physics", position=2, initialization=True)
        simulation.attach_participant("renderer", renderer, position=3)
        listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
        config = SimulationServerConfig(
            SIMULATION_ID,
            [listener],
            bind_participant=simulation.endpoint_binder(RATE),
        )
        # The viewer's context also serves the reads of the contexts that join it.
        server = SimulationServer.start(simulation, context, config)
        cleanup.enter_context(server)
        script = Path(__file__).with_name("physics.py")
        physics = subprocess.Popen([sys.executable, str(script), f"127.0.0.1:{listener.port}"])

        # A physics process that exits early fails the run instead of stalling it.
        def watch() -> None:
            if physics.wait() != 0:
                simulation.fail("The physics process failed")

        watcher = threading.Thread(target=watch, name="watch")
        watcher.start()
        try:
            # Keep the cube still while Electron opens.
            if visible:
                viewer.wait_until_ready(simulation, suspend=("physics",))
            start_height = None
            clock = FrameClock(RATE, realtime=visible)
            for _ in range(STEPS + 1):
                simulation.step(clock.next_interval_ns())
                if start_height is None:
                    start_height = cube_height(context)
                    print("Dropping the cube now.", flush=True)
                if not viewer.alive:
                    break
            print(f"Cube height: {start_height:.3f} -> {cube_height(context):.3f}.", flush=True)
            # Leave the landed cube available for camera navigation.
            if visible:
                viewer.hold_until_closed(simulation, suspend=("physics",))
        finally:
            # A physics process that never joined the run does not see it end, so it is stopped after a
            # while.
            simulation.stop()
            watcher.join(timeout=60.0)
            if watcher.is_alive():
                physics.kill()
                watcher.join()
        if physics.returncode != 0:
            raise RuntimeError("The physics process failed")


def main(*, visible: bool = True) -> None:
    """Run the viewer's process, which starts the physics process.

    Args:
        visible: Whether the viewer's process opens Electron.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Render CPU images without opening Electron.")
    arguments = parser.parse_args()
    run_viewer(visible and not arguments.headless)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
