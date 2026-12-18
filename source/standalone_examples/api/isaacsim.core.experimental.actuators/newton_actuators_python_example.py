# SPDX-FileCopyrightText: Copyright (c) 2022-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Run the Newton actuators Python tutorial snippets end to end.

This file contains code snippets that are displayed in the Newton Actuators
"Adding Actuators from Python" tutorial.  Keep the
``<start-...-snippet>`` / ``<end-...-snippet>`` markers in sync with
``docs/isaacsim/newton_actuators_tutorials/newton_actuators_python.rst``.

Runs end-to-end as a standalone script:

    ./python.sh standalone_examples/api/isaacsim.core.experimental.actuators/newton_actuators_python_example.py

Pass ``--non-ideal`` to swap the default ideal PD actuators for the
non-ideal variant (PD + per-joint effort clamp + 2-step input delay):

    ./python.sh standalone_examples/api/isaacsim.core.experimental.actuators/newton_actuators_python_example.py --non-ideal
"""

from __future__ import annotations

# ============================================================================
# 1. Parse arguments and launch Simulation App
# ============================================================================
import argparse

_parser = argparse.ArgumentParser(description="Newton actuators Python tutorial example.")
_parser.add_argument("--test", action="store_true", help="Run headless for native Python testing.")
_parser.add_argument(
    "--non-ideal",
    action="store_true",
    help=(
        "Use non-ideal actuators (PD + per-joint effort clamp + 2-step input delay) "
        "instead of the default ideal PD actuators."
    ),
)
args, _ = _parser.parse_known_args()

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": args.test, "disable_viewport_updates": args.test})

import isaacsim.core.experimental.utils.stage as stage_utils
import omni.kit.app
import omni.timeline
from isaacsim.core.experimental.utils.stage import add_reference_to_stage
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.storage.native import get_assets_root_path_async

FRANKA_USD_REL_PATH = "Isaac/Robots_Multiphysics/FrankaRobotics/FrankaPanda/franka/franka.usda"
FRANKA_PRIM_PATH = "/World/Franka"
ARM_JOINTS = [f"panda_joint{i}" for i in range(1, 8)]


async def setup_stage_with_franka() -> None:
    """Create a fresh stage with a PhysicsScene and reference in a Franka Panda.

    Async so the kit app stays responsive while the Franka USD is fetched
    (especially from Nucleus).  Drive it via ``simulation_app.run_coroutine``.
    """
    await stage_utils.create_new_stage_async(template="default stage")
    stage_utils.define_prim("/World/PhysicsScene", "PhysicsScene")
    assets_root_path = await get_assets_root_path_async()
    usd_path = f"{assets_root_path}/{FRANKA_USD_REL_PATH}"
    add_reference_to_stage(usd_path, FRANKA_PRIM_PATH)
    await omni.kit.app.get_app().next_update_async()


# ============================================================================
# 2. Building a stock PD actuator config
# ============================================================================
# <start-build-pd-config-snippet>
def build_pd_actuator_config(n_robots: int, kp: list[float], kd: list[float]) -> ActuatorConfig:
    """Build an ActuatorConfig with a Newton ``ActuatorControlPD``.

    Args:
        n_robots: Number of robot instances covered by the actuator group.
        kp: Per-joint proportional gains in target name order, repeated for each robot.
        kd: Per-joint derivative gains in target name order, repeated for each robot.

    Returns:
        Actuator configuration containing the gains for every robot and target joint.
    """
    import warp as wp
    from isaacsim.core.experimental.actuators import ActuatorConfig
    from newton.actuators import ActuatorControlPD

    # Each array has `n_robots * len(kp)` entries. For this single Franka,
    # supply one gain per joint; joints in the same group can have different gains.
    pd_config = ActuatorConfig(
        controller=ActuatorControlPD(
            kp=wp.array(kp * n_robots, dtype=wp.float32),
            kd=wp.array(kd * n_robots, dtype=wp.float32),
        )
    )
    return pd_config


# <end-build-pd-config-snippet>


# ============================================================================
# 3. Adding clamping and delay to an actuator config
# ============================================================================
# <start-build-pd-with-clamping-snippet>
def build_pd_with_clamping_and_delay(
    n_robots: int, kp: list[float], kd: list[float], max_effort: list[float]
) -> ActuatorConfig:
    """Build an ActuatorConfig with PD control plus a max-effort clamp and an input delay.

    Each list describes the target joints on one robot, in target name order.
    Repeat the whole list for every robot instance.

    Args:
        n_robots: Number of robot instances covered by the actuator group.
        kp: Per-joint proportional gains in target name order, repeated for each robot.
        kd: Per-joint derivative gains in target name order, repeated for each robot.
        max_effort: Per-joint effort limits in target name order, repeated for each robot.

    Returns:
        Actuator configuration containing PD control, effort clamping, and a two-step input delay.
    """
    import warp as wp
    from isaacsim.core.experimental.actuators import ActuatorConfig
    from newton.actuators import ActuatorControlPD, ClampingMaxEffort, CommandInterfaceDelay

    config = ActuatorConfig(
        controller=ActuatorControlPD(
            kp=wp.array(kp * n_robots, dtype=wp.float32),
            kd=wp.array(kd * n_robots, dtype=wp.float32),
        ),
        clamping=[
            ClampingMaxEffort(max_effort=wp.array(max_effort * n_robots, dtype=wp.float32)),
        ],
        delay=CommandInterfaceDelay(
            delay_steps=wp.array([2] * (n_robots * len(kp)), dtype=wp.int32),
            max_delay=2,
        ),
    )
    return config


# <end-build-pd-with-clamping-snippet>


# ============================================================================
# 4. Constructing ArticulationActuators with the configs
# ============================================================================
# <start-joint-gains-snippet>
# Entries follow `panda_joint1` through `panda_joint7` order.
# `KP_GAINS[3] = 16.0` applies to `panda_joint4`, the fourth joint in the group.
# One actuator group can use different gains and effort limits for every joint.
KP_GAINS = [32.0, 30.0, 28.0, 16.0, 24.0, 22.0, 20.0]
KD_GAINS = [8.0, 7.5, 7.0, 6.5, 6.0, 5.5, 5.0]
MAX_EFFORTS = [90.0, 85.0, 80.0, 75.0, 20.0, 18.0, 16.0]
# <end-joint-gains-snippet>


def construct_articulation_actuators() -> ArticulationActuators:
    """Group the seven Franka arm actuators under one PD drive configuration.

    Returns:
        Franka articulation and its single PD actuator group.
    """
    # <start-construct-from-actuators-snippet>
    from isaacsim.core.experimental.actuators import ArticulationActuators
    from isaacsim.core.experimental.prims import Articulation

    # One Franka, so `n_robots` is 1 and each gain array has seven entries.
    n_robots = len(Articulation(FRANKA_PRIM_PATH))
    # Parameter arrays follow this joint-name order, not the articulation DOF index order.
    arm_joints = [f"panda_joint{i}" for i in range(1, 8)]
    config = build_pd_actuator_config(n_robots, KP_GAINS, KD_GAINS)

    actuated = ArticulationActuators.from_actuators(
        FRANKA_PRIM_PATH,
        actuators=[(config, arm_joints)],
    )

    print(f"Actuator groups: {len(actuated.actuators)}, arm joints: {len(arm_joints)}.")

    # A small armature on every DOF improves numerical stability when joints
    # are driven externally (the Newton-actuator effort can excite high-frequency
    # modes that the implicit USD drive would normally damp).  Real motors and
    # gearboxes also carry rotor inertia, so a non-zero armature is closer to
    # physical reality regardless of stability concerns.
    actuated.articulation.set_dof_armatures(0.1)
    # <end-construct-from-actuators-snippet>
    return actuated


def construct_articulation_actuators_non_ideal() -> ArticulationActuators:
    """Construct `ArticulationActuators` with per-joint clamping and a 2-step input delay.

    Returns:
        Franka articulation and its single actuator group with clamping and delay.
    """
    from isaacsim.core.experimental.actuators import ArticulationActuators
    from isaacsim.core.experimental.prims import Articulation

    n_robots = len(Articulation(FRANKA_PRIM_PATH))
    config = build_pd_with_clamping_and_delay(n_robots, KP_GAINS, KD_GAINS, MAX_EFFORTS)

    actuated = ArticulationActuators.from_actuators(
        FRANKA_PRIM_PATH,
        actuators=[(config, ARM_JOINTS)],
    )
    actuated.articulation.set_dof_armatures(0.1)
    return actuated


# ============================================================================
# 5. Driving the robot to a position target
# ============================================================================
def drive_to_target(actuated: ArticulationActuators, num_steps: int = 240) -> None:
    """Set position targets and step the simulation to watch the robot converge.

    Args:
        actuated: Franka articulation and actuator models to drive.
        num_steps: Number of simulation steps to advance after setting the target.
    """
    # <start-drive-to-target-snippet>
    articulation = actuated.articulation

    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    simulation_app.update()

    # Send a per-DOF position target. The PD drive reads it each tick.
    # Values match the Franka robot descriptor's default_q (home pose).
    target_positions = [0.8, -1.3, 0.0, -2.87, 0.0, 2.0, 0.75]
    arm_dof_indices = articulation.get_dof_indices(ARM_JOINTS)
    articulation.set_dof_position_targets(
        positions=target_positions,
        dof_indices=arm_dof_indices,
    )

    for _ in range(num_steps):  # ~4 seconds at 60 Hz
        simulation_app.update()
    # <end-drive-to-target-snippet>

    # <start-feedforward-effort-snippet>
    # Feedforward effort is added on top of the drive output every tick.
    # With kp = kd = 0 it becomes the entire output — a pure open-loop torque drive.
    feedforward_efforts = [50.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    actuated.set_dof_feedforward_effort_targets(
        feedforward_efforts,
        dof_indices=arm_dof_indices,
    )
    # <end-feedforward-effort-snippet>

    for _ in range(num_steps):
        simulation_app.update()


# ============================================================================
# Entry point
# ============================================================================
def main() -> None:
    """Run the selected actuator tutorial workflow."""
    SimulationManager.set_physics_dt(1.0 / 60.0)
    simulation_app.run_coroutine(setup_stage_with_franka())
    if args.non_ideal:
        print("Using non-ideal actuators (PD + per-joint effort clamp + 2-step delay).")
        construct = construct_articulation_actuators_non_ideal
    else:
        construct = construct_articulation_actuators
    try:
        # <start-context-manager-snippet>
        # Recommended teardown pattern: construct ``ArticulationActuators`` inside
        # the ``with`` statement so the wrapper's lifetime is bounded by the block.
        # ``__exit__`` calls ``actuated.close()``, which deregisters every
        # ``SimulationManager`` lifecycle callback owned by the instance and is
        # guaranteed to run even if the body raises.
        with construct() as actuated:
            drive_to_target(actuated, num_steps=10 if args.test else 240)
        # <end-context-manager-snippet>
    finally:
        omni.timeline.get_timeline_interface().stop()
    print("Newton actuators Python example complete.")


if __name__ == "__main__":
    main()
    simulation_app.close()
