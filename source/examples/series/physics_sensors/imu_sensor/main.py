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

"""Measure orientation, angular velocity, and specific force with the ideal IMU model."""

from __future__ import annotations

import argparse
from collections.abc import Generator
from contextlib import ExitStack

import isaacsim.physics_engines.physx  # noqa: F401
import warp as wp
from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.physics import ColliderBody, RigidBody
from isaacsim.client.prims.physics_scenes import PhysxScene
from isaacsim.client.prims.shapes import Cube
from isaacsim.client.stage import Stage
from isaacsim.common.logging import Logger
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.sensors.models import ImuModel, ImuSample
from isaacsim.simulation import FrameClock, PythonParticipant, RationalRate, SimulationView, make_simulation

LOGGER = Logger("isaacsim.examples.physics_sensors.imu_sensor")

BODY_PATH = "/World/Body"

# Match the default stage gravity when compensating the model's world-frame acceleration.
GRAVITY = (0.0, 0.0, -9.81)

# Dropped while spinning about world Z. It lands at step 33 and settles before the last step.
RATE = RationalRate(60)
STEP_COUNT = 180
BODY_SIZE = 1.0
DROP_HEIGHT = 2.0
INITIAL_ANGULAR_VELOCITY = (0.0, 0.0, 3.0)

# Airborne: the body has been falling for a few steps and has not touched the ground.
FREE_FALL_STEP = 25


def _author_stage(context: LocalContext) -> None:
    """Author a cube above a ground plane, simulated as a rigid body.

    Args:
        context: Local context in its authoring phase.

    """
    Stage(context).define_prim("/World")

    GroundPlane.define(context, "/World/Ground")
    Cube.define(context, BODY_PATH, sizes=BODY_SIZE).set_local_poses(translations=[0.0, 0.0, DROP_HEIGHT])

    scene = PhysxScene.define(context, "/World/PhysicsScene")
    scene.set_enabled_gpu_dynamics(False)
    scene.set_broadphase_types("MBP")
    ColliderBody.apply(context, BODY_PATH)
    RigidBody.apply(context, BODY_PATH)


def _float64(values: list[float]) -> wp.array:
    """Wrap a list of numbers as the float64 array that the model takes.

    Args:
        values: Components of one vector or quaternion.

    Returns:
        A float64 Warp array on the default Warp device.

    """
    return wp.array(values, dtype=wp.float64)


def _measure(model: ImuModel, body: RigidBody) -> ImuSample:
    """Measure the IMU at the origin of a single rigid body, from the state of its last step.

    Args:
        model: Ideal IMU model.
        body: Rigid body wrapping exactly one prim over a finalized local context.

    Returns:
        The sample, with its vectors in the frame of the body.

    """
    # The model takes the world-frame state that the engine reports. The orientation is (x, y, z, w), as the rigid
    # body returns it, and the acceleration includes gravity: a body in free fall reports the gravity vector.
    _, orientations = body.get_world_poses()
    _, angular_velocities = body.get_velocities()
    linear_accelerations, _ = body.get_accelerations()
    return model.measure(
        _float64(orientations[0].list()),
        _float64(linear_accelerations[0].list()),
        _float64(angular_velocities[0].list()),
    )


def _format_vector(values: wp.array) -> str:
    """Format a short array of numbers for display.

    Args:
        values: Numbers to format.

    Returns:
        A bracketed, comma-separated string.

    """
    return "[" + ", ".join(f"{float(value): .3f}" for value in values.numpy()) + "]"


def _print_sample(label: str, time: float, sample: ImuSample) -> None:
    """Print one sample.

    Args:
        label: Phase name shown above the sample.
        time: Simulation time of the sample, in seconds.
        sample: Sample to print.

    """
    LOGGER.report(f"{label} at t = {time:.3f} s:")
    LOGGER.report(f"  world orientation (xyzw)     {_format_vector(sample.orientation)}")
    LOGGER.report(f"  sensor angular velocity      {_format_vector(sample.angular_velocity)} rad/s")
    LOGGER.report(f"  sensor specific force        {_format_vector(sample.specific_force)} m/s^2")
    LOGGER.report(f"  sensor coordinate accel.     {_format_vector(sample.coordinate_acceleration)} m/s^2")


def _run(context: LocalContext, view: SimulationView) -> Generator[None, None, None]:
    """Spin and drop the body, then measure the IMU in free fall and at rest.

    Physics runs before this participant, so both samples use the state of the step that just completed.

    Args:
        context: Local context in its simulation phase.
        view: Activation view providing the current simulation time.

    Yields:
        Control to the next physics activation.

    """
    # Time zero publishes the initial state without integrating, so the spin applies from the first step.
    body = RigidBody(context, BODY_PATH)
    body.set_velocities(angular_velocities=list(INITIAL_ANGULAR_VELOCITY))

    # The model keeps no state: each sample depends only on the body state of one step.
    model = ImuModel(_float64(list(GRAVITY)))

    LOGGER.report(f"Ideal IMU at the origin of {BODY_PATH}, with the axes of the body.")
    LOGGER.report("Reporting specific force, the proper acceleration.")

    for step in range(STEP_COUNT + 1):
        yield
        if step == FREE_FALL_STEP:
            _print_sample("Free fall", view.current_time / 1e9, _measure(model, body))
    _print_sample("At rest", view.current_time / 1e9, _measure(model, body))


def main() -> None:
    """Simulate a spinning falling body and report the samples of an ideal IMU on it."""
    physics_config = PhysicsConfig()
    physics_config.rate = RATE

    with ExitStack() as cleanup:
        context = make_local_context()
        context.create()
        cleanup.callback(context.close)
        _author_stage(context)
        # Move the authored stage to OVStage, which the physics participant simulates.
        context.finalize()
        simulation = make_simulation(context.stage_id)
        cleanup.enter_context(simulation)
        simulation.create()
        control = PythonParticipant(lambda view: _run(context, view), rate=RATE)
        simulation.attach_participant("physics", make_physics(physics_config), position=1)
        simulation.attach_participant("control", control, position=2)

        clock = FrameClock(RATE)
        while not control.done:
            simulation.step(clock.next_interval_ns())


if __name__ == "__main__":
    try:
        argparse.ArgumentParser(description=__doc__).parse_args()
        main()
    except KeyboardInterrupt:
        pass
