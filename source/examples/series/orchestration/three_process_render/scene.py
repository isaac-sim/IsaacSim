# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""What the three processes share: the simulation's identity and rates, and the scene the host and renderer author."""

from __future__ import annotations

from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.lights import DistantLight
from isaacsim.client.prims.physics import ColliderBody, RigidBody
from isaacsim.client.prims.physics_scenes import PhysxScene
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.client.prims.shapes import Cube
from isaacsim.client.stage import Stage
from isaacsim.common.interfaces import IStage
from isaacsim.simulation import RationalRate

SIMULATION_ID = "three-process-render"
# The environment variable through which the host hands its access token to the processes it starts.
TOKEN_VARIABLE = "THREE_PROCESS_RENDER_TOKEN"
PHYSICS_RATE = RationalRate(60)
RENDER_HZ = 30
RENDER_RATE = RationalRate(RENDER_HZ)
# The controller runs the simulation this long; the cube lands after about 0.6 s.
DURATION_NS = 1_000_000_000
CUBE = "/World/Cube"
PRODUCT = "/Render/Product"
COLOR = f"{PRODUCT}/LdrColor"
# The host's limit for startup and for each activation. OVRTX compiles the renderer's shaders when the camera's
# participant attaches to the stage at startup, which the startup limit bounds and takes minutes against a cold cache.
TIMEOUT_NS = 420_000_000_000
FRAME_WIDTH = 480
FRAME_HEIGHT = 320


def author_scene(context: IStage, provider: str | None = None) -> None:
    """Author the scene in the host and the renderer, so prim paths and initial values agree.

    Only the renderer's process passes ``provider``, so only its camera product names a provider token and carries
    ``IsaacSensorPublicationAPI``; the host authors neither.

    The renderer's process reads only the cube's transform from the host as the run goes; the ground, light, camera
    and render product keep the values authored here.

    Args:
        context: Simulation context in its authoring phase.
        provider: Token of the provider that renders the camera, its renderer's ID, in the process that renders it;
            None authors none.
    """
    Stage(context).define_prim("/World")
    GroundPlane.define(context, "/World/Ground", sizes=10.0)
    Cube.define(context, CUBE, sizes=1.0).set_local_poses(translations=[0.0, 0.0, 2.0])
    scene = PhysxScene.define(context, "/World/PhysicsScene")
    scene.set_enabled_gpu_dynamics(False)
    scene.set_broadphase_types("MBP")
    ColliderBody.apply(context, CUBE)
    # The rigid body makes the cube a physics body, whose transform the camera sensor declares as an input.
    RigidBody.apply(context, CUBE)
    light = DistantLight.define(context, "/World/Light")
    light.set_intensities([4000.0])
    light.set_angles([1.0])
    light.set_local_poses(orientations=[0.4545, 0.0801, 0.1540, 0.8733])
    # A camera sensor, which samples at the renderer's rate.
    sensor = CameraSensor.define(
        context, "/World/Camera", product_paths=[PRODUCT], provider=provider, frame_rate=RENDER_RATE
    )
    sensor.get_render_products().set_resolutions([FRAME_WIDTH, FRAME_HEIGHT])
    camera = sensor.get_cameras()
    camera.set_focal_lengths([2.4])
    camera.set_local_poses(translations=[7.0, -7.0, 5.0], orientations=[0.5166, 0.2140, 0.3171, 0.7658])
