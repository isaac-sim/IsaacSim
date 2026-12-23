# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""What the host and the sensor process share: the simulation's identity and rates, and the scene both author."""

from __future__ import annotations

import math

import numpy as np
from isaacsim.client.prims import Prim
from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.physics import ColliderBody, RigidBody
from isaacsim.client.prims.physics_scenes import PhysxScene
from isaacsim.client.prims.sensors.physics import ContactSensor, ImuSensor
from isaacsim.client.prims.shapes import Cube
from isaacsim.client.stage import Stage
from isaacsim.common.interfaces import IStage
from isaacsim.simulation import RationalRate

SIMULATION_ID = "remote-sensor-sampling"
# Physics and the sensor participant both run at 60 Hz. The sensors sample at 60 or 30 Hz; at 30 Hz they hold their
# sample on every other activation of the participant.
RATE_HZ = 60
RATE = RationalRate(RATE_HZ)
SENSOR_RATES_HZ = (60, 30)
# The host runs one second, one physics step at a time. The cube lands after about 0.45 s and then rests.
TICKS = RATE_HZ

CUBE = "/World/Cube"
IMU = f"{CUBE}/Imu"
CONTACT = f"{CUBE}/ContactSensor"
CUBE_SIZE = 1.0  # m
CUBE_MASS = 1.0  # kg
DROP_HEIGHT = CUBE_SIZE / 2 + 1.0  # m
# A spin about the vertical axis keeps the drop flat, so the cube lands on its face, and gives the IMU a non-zero
# angular velocity to measure.
SPIN = (0.0, 0.0, math.radians(90.0))  # rad/s

# The outputs the sensors compute. The IMU's orientation is left out: the example compares raw sensor values, and its
# two outputs here come from engine values alone. Contact records and a contact radius are left out too: they need
# the engine's raw contact data, which the host does not serve to other processes.
IMU_OUTPUTS = (ImuSensor.SPECIFIC_FORCE, ImuSensor.ANGULAR_VELOCITY)
CONTACT_OUTPUTS = (ContactSensor.FORCE_MAGNITUDE, ContactSensor.IN_CONTACT)

# The host's limit for startup and for each activation. The sensor slot's initialization starts with a process that
# imports ovsensors and joins the run, which takes far longer than a physics step.
TIMEOUT_NS = 420_000_000_000


def author_scene(context: IStage, sensor_rate_hz: int) -> list[str]:
    """Author the scene, the same in the host and the sensor process, so prim paths and initial values agree.

    Args:
        context: Simulation context in its authoring phase.
        sensor_rate_hz: Rate at which both sensors sample.

    Returns:
        The RenderProduct paths of the IMU and the contact sensor, in that order.
    """
    Stage(context).define_prim("/World")
    GroundPlane.define(context, "/World/Ground", sizes=100.0)
    Cube.define(context, [CUBE], sizes=CUBE_SIZE).set_local_poses(translations=[[0.0, 0.0, DROP_HEIGHT]])
    scene = PhysxScene.define(context, "/World/PhysicsScene")
    scene.set_enabled_gpu_dynamics(False)
    scene.set_broadphase_types("MBP")
    ColliderBody.apply(context, [CUBE])
    body = RigidBody.apply(context, [CUBE], masses=[[CUBE_MASS]])
    body.set_velocities(angular_velocities=np.array([SPIN]))
    # A body at rest falls asleep, and PhysX then reports no contacts for it. A sleep threshold of 0 keeps the cube
    # awake, so the contact sensor keeps reporting its weight once it rests.
    body.set_sleep_thresholds(np.array([[0.0]]))
    # PhysX reports the contacts of the bodies that carry this schema.
    Prim(context, [CUBE]).apply_api("PhysxContactReportAPI")

    # Each sensor is a child of the body it reads, with a RenderProduct and a RenderVar for each output.
    rate = RationalRate(sensor_rate_hz)
    imu = ImuSensor.define(context, [IMU], outputs=list(IMU_OUTPUTS), frame_rate=rate)
    contact = ContactSensor.define(context, [CONTACT], outputs=list(CONTACT_OUTPUTS), frame_rate=rate)
    return [imu.get_render_products().paths[0], contact.get_render_products().paths[0]]
