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

"""Visualize the falling-cube simulation with the shared Electron viewer."""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import ExitStack

import isaacsim.physics_engines.physx  # noqa: F401
from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.lights import DistantLight
from isaacsim.client.prims.physics import ColliderBody, RigidBody
from isaacsim.client.prims.physics_scenes import PhysxScene
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.client.prims.shapes import Cube
from isaacsim.client.stage import Stage
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.rendering.lite.gl import RENDERER_ID, GlConfig
from isaacsim.rendering.manager import RendererConfig, make_renderer
from isaacsim.simulation import FrameClock, PythonParticipant, RationalRate, make_simulation
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports import CameraNavigation, RenderProductSource, Viewport

RATE = RationalRate(60)
_CAMERA_PATH = "/Viewer/Camera"
_PRODUCT_PATH = f"{_CAMERA_PATH}/RenderProduct"

_SIMULATION_STEPS = 120


def _author_stage(context: LocalContext) -> None:
    """Author the simulated and rendered scene.

    Args:
        context: Local context in its authoring phase.
    """
    Stage(context).define_prim("/World")

    GroundPlane.define(context, "/World/Ground", sizes=10.0)
    Cube.define(context, "/World/Cube", sizes=1.0).set_local_poses(translations=[0.0, 0.0, 2.0])

    scene = PhysxScene.define(context, "/World/PhysicsScene")
    scene.set_enabled_gpu_dynamics(False)
    scene.set_broadphase_types("MBP")
    ColliderBody.apply(context, "/World/Cube")
    RigidBody.apply(context, "/World/Cube")

    light = DistantLight.define(context, "/World/KeyLight")
    light.set_intensities([[3000.0]])
    light.set_colors([[1.0, 0.92, 0.78]])

    # `CameraSensor.define` also defines the camera's RenderProduct, with an LdrColor output, at _PRODUCT_PATH.
    camera = CameraSensor.define(context, _CAMERA_PATH, provider=RENDERER_ID)
    camera.get_render_products().set_resolutions([1280, 720])
    # A wide field of view, so the scene fits in view from the navigation eye.
    camera.get_cameras().set_fields_of_view([60.0])


def _run(context: LocalContext) -> Iterator[None]:
    """Observe the cube before and after 120 scheduled physics steps.

    Args:
        context: Finalized scene context used by the physics clients.

    Yields:
        Control to the next physics and rendering activation.
    """
    cube = RigidBody(context, "/World/Cube")
    initial_height = float(cube.get_world_poses()[0].numpy()[0, 2])
    print("Dropping the cube now.")
    # Time zero publishes the initialized state; integration starts on the next activation.
    yield
    for _ in range(_SIMULATION_STEPS):
        yield
    final_height = float(cube.get_world_poses()[0].numpy()[0, 2])
    print(f"Cube height: {initial_height:.3f} -> {final_height:.3f}.")


def main(*, visible: bool = True) -> None:
    """Run the example with explicitly scheduled control, physics and rendering.

    Args:
        visible: Whether to open Electron; headless runs finish after the task completes.
    """
    physics_config = PhysicsConfig()
    physics_config.rate = RATE
    # Headless checks need sampled images, not a desktop stream.
    render_rate = RATE if visible else RationalRate(2)
    render_config = RendererConfig()
    render_config.provider_config = GlConfig()
    render_config.render_products = [_PRODUCT_PATH]
    render_config.rate = render_rate
    render_config.gpu_presentation = visible
    render_config.cpu_readback = not visible

    with ExitStack() as cleanup:
        context = make_local_context()
        context.create()
        cleanup.callback(context.close)
        _author_stage(context)
        context.finalize()
        renderer = make_renderer(render_config)
        cleanup.callback(renderer.close)
        simulation = make_simulation(context.stage_id, startup_timeout_ns=420_000_000_000)
        cleanup.enter_context(simulation)
        simulation.create()
        control = PythonParticipant(lambda _: _run(context), rate=RATE)
        viewport = Viewport(
            RenderProductSource(context, _PRODUCT_PATH),
            navigation=CameraNavigation(
                path=_CAMERA_PATH, eye=(-5.183374, 3.905952, 3.372246), target=(0.0, 0.0, 0.75)
            ),
        )
        cleanup.enter_context(viewport)
        viewer = Viewer(
            viewport,
            ViewerConfig(
                title="Falling Cube Simulation",
                desktop=visible,
                rate=render_rate,
                clicks=False,
                layout_editing=False,
            ),
        )
        cleanup.enter_context(viewer)
        simulation.attach_participant("viewer_control", viewer.control, position=1)
        simulation.attach_participant("control", control, position=2)
        simulation.attach_participant("physics", make_physics(physics_config), position=3)
        simulation.attach_participant("renderer", renderer, position=4)

        # Keep the initial scene still while Electron opens.
        if visible:
            viewer.wait_until_ready(simulation, suspend=("control", "physics"))

        clock = FrameClock(RATE, realtime=visible)
        while viewer.alive and not control.done:
            simulation.step(clock.next_interval_ns())

        # Leave completed scenes available for camera navigation.
        if visible:
            viewer.hold_until_closed(simulation, suspend=("control", "physics"))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
