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

"""Import a URDF robot and drive its joints to position targets with OvPhysX."""

from __future__ import annotations

import argparse
import multiprocessing
import tempfile
from collections.abc import Generator
from concurrent.futures import ProcessPoolExecutor
from contextlib import ExitStack
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from isaacsim.context.local import LocalContext

_ROBOT_PATH = "/World/Robot"
# The importer nests links under ``Geometry`` and places the articulation root on the URDF root link.
_ARTICULATION_PATH = f"{_ROBOT_PATH}/Geometry/base_link"
_JOINT_TARGETS = {"shoulder": 0.6, "elbow": -0.8}
_PHYSICS_RATE_HZ = 60
_SIMULATION_STEPS = 240

_URDF = """<?xml version="1.0"?>
<robot name="two_link_arm">
  <link name="base_link">
    <inertial><mass value="2.0"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
    <visual><geometry><box size="0.2 0.2 0.1"/></geometry></visual>
    <collision><geometry><box size="0.2 0.2 0.1"/></geometry></collision>
  </link>
  <link name="upper_arm">
    <inertial>
      <origin xyz="0 0 0.2"/><mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.001"/>
    </inertial>
    <visual><origin xyz="0 0 0.2"/><geometry><cylinder radius="0.04" length="0.4"/></geometry></visual>
    <collision><origin xyz="0 0 0.2"/><geometry><cylinder radius="0.04" length="0.4"/></geometry></collision>
  </link>
  <link name="forearm">
    <inertial>
      <origin xyz="0 0 0.15"/><mass value="0.5"/>
      <inertia ixx="0.005" ixy="0" ixz="0" iyy="0.005" iyz="0" izz="0.0005"/>
    </inertial>
    <visual><origin xyz="0 0 0.15"/><geometry><cylinder radius="0.03" length="0.3"/></geometry></visual>
    <collision><origin xyz="0 0 0.15"/><geometry><cylinder radius="0.03" length="0.3"/></geometry></collision>
  </link>
  <joint name="shoulder" type="revolute">
    <parent link="base_link"/><child link="upper_arm"/>
    <origin xyz="0 0 0.05"/><axis xyz="0 1 0"/>
    <limit lower="-1.57" upper="1.57" effort="50" velocity="2"/>
  </joint>
  <joint name="elbow" type="revolute">
    <parent link="upper_arm"/><child link="forearm"/>
    <origin xyz="0 0 0.4"/><axis xyz="0 1 0"/>
    <limit lower="-2.0" upper="2.0" effort="20" velocity="3"/>
  </joint>
</robot>
"""


def _import_robot(work_dir: Path) -> str:
    """Import the URDF with position drives so the joints can track targets.

    Args:
        work_dir: Directory for the URDF and imported package.

    Returns:
        Path to the imported robot's USD file.
    """
    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig

    urdf_path = work_dir / "two_link_arm.urdf"
    urdf_path.write_text(_URDF, encoding="utf-8")
    config = URDFImporterConfig(
        urdf_path=str(urdf_path),
        usd_path=str(work_dir / "usd"),
        fix_base=True,
        joint_drive_type="force",
        joint_target_type="position",
        override_joint_stiffness=1000.0,
        override_joint_damping=100.0,
        # The default asset-transformer profile creates the Physics variants that the scene selects.
        run_asset_transformer=True,
    )
    return URDFImporter(config).import_urdf()


def _author_scene(context: LocalContext, robot_usd: str) -> None:
    """Author a scene that references the imported robot with its PhysX variant selected.

    Args:
        context: Local context in its authoring phase.
        robot_usd: Path to the imported robot's USD file.
    """
    from isaacsim.client.prims.composites import GroundPlane
    from isaacsim.client.prims.physics_scenes import PhysxScene
    from isaacsim.client.stage import Stage

    stage = Stage(context)
    stage.define_prim("/World")
    GroundPlane.define(context, "/World/Ground", sizes=4.0)
    scene = PhysxScene.define(context, "/World/PhysicsScene")
    scene.set_enabled_gpu_dynamics(False)
    scene.set_broadphase_types("MBP")
    stage.add_reference(robot_usd, _ROBOT_PATH, variants={"Physics": "physx"})


def _run(context: LocalContext) -> Generator[None, None, dict[str, float]]:
    """Command the joint targets, then read the joint positions after the scheduled physics steps.

    Physics runs first at each time, so time zero commands the targets once the engine has attached. Each ``yield``
    hands control to the next physics activation.

    Args:
        context: Local context in its simulation phase.

    Returns:
        Final position of each joint, in radians.

    Raises:
        RuntimeError: If the arm articulation is not found.
    """
    from isaacsim.client.prims.physics import Articulation

    arm = Articulation(context, _ARTICULATION_PATH)
    if len(arm.paths) != 1:
        raise RuntimeError(f"The arm articulation was not found at {_ARTICULATION_PATH}.")
    dof_names = list(arm.dof_names)
    targets = np.asarray([[_JOINT_TARGETS[name] for name in dof_names]], dtype=np.float32)
    arm.set_dof_position_targets(targets)
    for _ in range(_SIMULATION_STEPS):
        yield
    return dict(zip(dof_names, arm.get_dof_positions().numpy()[0].tolist(), strict=True))


def main(output_dir: str | None = None) -> dict[str, float]:
    """Import the arm, simulate it, and report the final joint positions.

    Args:
        output_dir: Directory for the URDF and imported package. A new temporary directory is used when omitted.

    Returns:
        Final position of each joint, in radians.
    """
    work_dir = Path(output_dir or tempfile.mkdtemp(prefix="simulate_robot_"))
    work_dir.mkdir(parents=True, exist_ok=True)
    print(f"Writing the URDF and imported package to {work_dir}.")
    # The importer loads OpenUSD modules such as UsdSkel from its own OpenUSD build, and OvPhysX registers the same
    # modules from a different build; both in one process abort at load time. Import in a fresh process so only the
    # written USD files cross over.
    with ProcessPoolExecutor(max_workers=1, mp_context=multiprocessing.get_context("spawn")) as executor:
        robot_usd = executor.submit(_import_robot, work_dir).result()

    import isaacsim.physics_engines.physx  # noqa: F401
    from isaacsim.context.local import make_local_context
    from isaacsim.physics.manager import PhysicsConfig, make_physics
    from isaacsim.simulation import FrameClock, PythonParticipant, RationalRate, make_simulation

    rate = RationalRate(_PHYSICS_RATE_HZ)
    physics_config = PhysicsConfig()
    physics_config.rate = rate

    with ExitStack() as cleanup:
        context = make_local_context()
        context.create()
        cleanup.callback(context.close)
        _author_scene(context, robot_usd)
        # Move the authored stage to OVStage, which the physics participant simulates.
        context.finalize()
        simulation = make_simulation(context.stage_id)
        cleanup.enter_context(simulation)
        simulation.create()
        control = PythonParticipant(lambda _: _run(context), rate=rate)
        simulation.attach_participant("physics", make_physics(physics_config), position=1)
        simulation.attach_participant("control", control, position=2)

        clock = FrameClock(rate)
        while not control.done:
            simulation.step(clock.next_interval_ns())

    positions = control.result
    for name, position in positions.items():
        print(f"{name}: target {_JOINT_TARGETS[name]:+.3f} rad, reached {position:+.3f} rad.")
    return positions


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", help="Directory for the URDF and imported USD package.")
    arguments = parser.parse_args()
    try:
        main(arguments.output_dir)
    except KeyboardInterrupt:
        pass
