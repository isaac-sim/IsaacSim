# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Run two IMUs on a falling cube with a sensor participant that physics triggers, and read a sample."""

# doc-snippet: requires=cuda
# doc-snippet: locks=physics_backend

from contextlib import closing

import isaacsim.physics_engines.physx
import isaacsim.usd.ovstage  # noqa: F401 - register the USD backend
import numpy as np
from isaacsim.client.prims.physics import ColliderBody, RigidBody
from isaacsim.client.prims.physics_scenes import PhysicsScene
from isaacsim.client.prims.sensors.physics import ImuSensor
from isaacsim.client.prims.shapes import Cube
from isaacsim.client.stage import Stage
from isaacsim.common.interfaces import RationalRate
from isaacsim.context.local import make_local_context
from isaacsim.physics.manager import PhysicsManager, make_physics
from isaacsim.simulation import make_simulation

assert PhysicsManager.get_instance().switch_physics_engine("physx")
physics = make_physics()
stage = make_local_context()
stage.create()
Stage(stage).define_prim("/World")
Cube.define(stage, ["/World/Cube"], sizes=1.0).set_local_poses(translations=[[0.0, 0.0, 10.0]])
PhysicsScene.define(stage, "/World/PhysicsScene").set_gravities([0.0, 0.0, -9.81])
ColliderBody.apply(stage, ["/World/Cube"])
RigidBody.apply(stage, ["/World/Cube"], masses=[[1.0]])
products = []
# Both IMU providers below claim the IMU schema, so each IMU names its provider with a token.
for path, token in [("/World/Cube/Imu", "ideal"), ("/World/Cube/NoisyImu", "noisy")]:
    imu = ImuSensor.define(stage, [path], provider=token, frame_rate=RationalRate(60))
    products.append(imu.get_render_products().paths[0])
product = products[0]
stage.finalize()

with closing(physics), closing(stage), make_simulation(stage.stage_id) as simulation:
    simulation.create()
    # [start-participant]
    from isaacsim.sensors.participant import make_participant
    from isaacsim.sensors.physics.sensor import Imu, NoisyImu, make_physics_provider

    noisy = NoisyImu(linear_acceleration_stddev=0.2, angular_velocity_stddev=0.02, seed=1)
    imus = make_participant(
        context=stage,
        rate=None,  # attached reactively, triggered by physics
        name="isaacsim.example.imu",
        providers={
            "ideal": make_physics_provider(models=[Imu()]),
            "noisy": make_physics_provider(models=[noisy]),
        },
    )
    # [end-participant]
    # [start-attach]
    simulation.attach_participant("physics", physics, position=1)
    simulation.attach_participant("ovsensors", imus, position=2, reactive=True, trigger_producers=["physics"])
    # [end-attach]
    simulation.step(500_000_000)

    # [start-read]
    from isaacsim.sensors.outputs import read_output_frames

    # SpecificForce is an output of its own, which the product's SpecificForce RenderVar publishes.
    frame = read_output_frames(stage, [f"{product}/SpecificForce"]).frames[0]
    valid = frame.valid
    end_time = frame.end_time
    sample = frame.field().numpy().reshape(-1) if valid else None
    # [end-read]

    # The ideal IMU sampled at the end of the step; a falling cube has no specific force.
    assert valid
    assert end_time == 500_000_000
    assert sample is not None and sample.shape == (3,) and np.all(np.abs(sample) < 0.1), sample
    simulation.stop()
