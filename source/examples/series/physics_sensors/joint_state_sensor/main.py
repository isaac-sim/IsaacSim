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

"""Read the position, velocity, and effort of every degree of freedom of an articulation."""

from __future__ import annotations

import argparse
import posixpath
from collections.abc import Generator
from contextlib import ExitStack

import isaacsim.physics_engines.physx  # noqa: F401
import warp as wp
from isaacsim.client.prims.physics import Articulation
from isaacsim.client.prims.physics_scenes import PhysxScene
from isaacsim.client.stage import Stage
from isaacsim.common.logging import Logger
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.sensors.models import JointStateSample
from isaacsim.simulation import FrameClock, PythonParticipant, RationalRate, SimulationView, make_simulation
from isaacsim.storage.native import get_asset_root_path

# SimpleArticulation has one revolute and one prismatic DOF on a meter-and-kilogram stage. Its
# default prim is the articulation, which the example references at the same path.
ASSET_ROOT = get_asset_root_path()
ROBOT_USD = posixpath.join(ASSET_ROOT, "Isaac/Robots/IsaacSim/SimpleArticulation/simple_articulation.usd")

ROBOT_PATH = "/Articulation"

LOGGER = Logger("isaacsim.examples.physics_sensors.joint_state_sensor")

SPIN_DOF = "RevoluteJoint"
SLIDE_DOF = "PrismaticJoint"

RATE = RationalRate(60)
STEP_COUNT = 180
# Command both joints at a constant rate, in radians per second or meters per second.
SPIN_RATE = 0.5
SLIDE_RATE = 0.5
# Stiff enough that each drive holds its rate against the load the other one puts on it.
DRIVE_DAMPING = 1.0e6
# The slider covers its meter of travel in two seconds, then parks on its limit for the rest.
MOVING_STEP = 40

# The fixed asset has these two joints. Its stage uses meters, so no unit scaling is needed.
DOF_UNITS = {
    SPIN_DOF: ("rotation", "rad", "rad/s", "N*m"),
    SLIDE_DOF: ("translation", "m", "m/s", "N"),
}


def _read_joint_state(robot: Articulation) -> JointStateSample:
    """Read the joint state of a single articulation into a joint state sample.

    Args:
        robot: Articulation wrapping exactly one prim over a finalized local context.

    Returns:
        The joint state, in articulation DOF order.

    Raises:
        RuntimeError: If the engine returned a joint state that the model rejects.

    """

    # Each getter returns one row per articulation; the model takes the row of this one as float64.
    def row(values: wp.array) -> wp.array:
        return wp.array(values[0].list(), dtype=wp.float64)

    # Projected joint forces are measured on each DOF axis; get_dof_efforts() reports commanded actuation, which is zero
    # for these velocity drives.
    state = JointStateSample(
        row(robot.get_dof_positions()),
        row(robot.get_dof_velocities()),
        row(robot.get_dof_projected_joint_forces()),
    )
    if not state.is_usable(robot.num_dofs):
        raise RuntimeError("The engine returned a joint state that is not finite or has the wrong DOF count.")
    return state


def _report(robot: Articulation, time: float, label: str) -> None:
    """Read and report each joint's position, velocity, and measured effort.

    Args:
        robot: Articulation wrapping the SimpleArticulation asset.
        time: Current simulation time, in seconds.
        label: Phase name shown above the reading.
    """
    state = _read_joint_state(robot)
    positions = state.positions.numpy()
    velocities = state.velocities.numpy()
    efforts = state.efforts.numpy()
    LOGGER.report(f"{label} at t = {time:.3f} s:")
    for index, name in enumerate(robot.dof_names):
        kind, position_unit, velocity_unit, effort_unit = DOF_UNITS[name]
        LOGGER.report(
            f"  {name:<14} ({kind:<11})"
            f"  position {positions[index]: .4f} {position_unit:<8}"
            f"  velocity {velocities[index]: .4f} {velocity_unit:<8}"
            f"  effort {efforts[index]: .4f} {effort_unit}"
        )


def _author_stage(context: LocalContext) -> None:
    """Reference the robot and author its physics scene.

    Only the asset's default prim is referenced, so its own physics scene is not used. This scene uses its solver
    settings and the stage's default Earth gravity.

    Args:
        context: Local context in its authoring phase.
    """
    Stage(context).add_reference(ROBOT_USD, ROBOT_PATH)
    scene = PhysxScene.define(context, "/physicsScene")
    scene.set_enabled_gpu_dynamics(False)
    scene.set_broadphase_types("MBP")
    scene.set_solver_types("TGS")
    scene.set_enabled_ccds([True])
    scene.set_enabled_stabilizations([True])


def _run(context: LocalContext, view: SimulationView) -> Generator[None, None, None]:
    """Drive both DOFs at a constant rate and report the joint state while moving and once parked.

    Physics runs before this participant, so both samples use the state of the step that just completed.

    Args:
        context: Local context in its simulation phase.
        view: Activation view providing the current simulation time.

    Yields:
        Control to the next physics activation.

    Raises:
        ValueError: If the robot has a DOF other than its revolute and prismatic joints.

    """
    robot = Articulation(context, ROBOT_PATH)

    # Zero position stiffness and high damping make both joints velocity drives.
    order = list(robot.dof_names)
    for name in order:
        if name not in DOF_UNITS:
            raise ValueError(f"DOF {name!r} names neither a revolute nor a prismatic joint.")
    targets = [0.0] * len(order)
    targets[order.index(SPIN_DOF)] = SPIN_RATE
    targets[order.index(SLIDE_DOF)] = SLIDE_RATE
    robot.set_dof_gains(
        stiffnesses=wp.array([[0.0] * len(order)], dtype=wp.float32, device="cpu"),
        dampings=wp.array([[DRIVE_DAMPING] * len(order)], dtype=wp.float32, device="cpu"),
    )
    robot.set_dof_velocity_targets(wp.array([targets], dtype=wp.float32, device="cpu"))

    LOGGER.report(f"Joint state of the articulation at {ROBOT_PATH}.")
    LOGGER.report("Reporting measured joint effort, not commanded actuation.")
    LOGGER.report("The stage is authored in meters, so the raw DOF values are already SI.")

    for _ in range(MOVING_STEP + 1):
        yield
    _report(robot, view.current_time / 1e9, "Moving")
    for _ in range(STEP_COUNT - MOVING_STEP):
        yield
    _report(robot, view.current_time / 1e9, "Slider parked on its limit")


def main() -> None:
    """Simulate a two-DOF robot and report the joint state of both of its degrees of freedom."""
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
