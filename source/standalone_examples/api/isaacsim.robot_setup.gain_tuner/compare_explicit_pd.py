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

"""Compare explicit PD gains using Gain Tuner's shared bounded comparison API."""

from __future__ import annotations

import argparse
import platform
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path


def main(output_dir: str | Path, steps: int = 120) -> dict:
    """Run two fresh-state Franka trials with one explicit PD owner.

    Args:
        output_dir: Directory for raw samples and comparison metrics.
        steps: Measured physics advances per candidate.

    Returns:
        Comparison report; incomplete trials are failures with retained diagnostics.
    """
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True, "disable_viewport_updates": True})
    try:
        import omni.kit.app
        import omni.timeline

        manager = omni.kit.app.get_app().get_extension_manager()
        manager.set_extension_enabled_immediate("isaacsim.robot_setup.gain_tuner", True)
        manager.set_extension_enabled_immediate("isaacsim.core.experimental.actuators", True)

        import isaacsim.core.experimental.utils.stage as stage_utils
        import warp as wp
        from isaacsim.core.experimental.actuators import (
            ActuatorConfig,
            ArticulationActuators,
        )
        from isaacsim.core.experimental.prims import Articulation
        from isaacsim.core.simulation_manager import SimulationManager
        from isaacsim.robot_setup.gain_tuner import (
            GainCandidate,
            GainTrial,
            JointSample,
            compare_gains,
            format_gain_report,
        )
        from isaacsim.storage.native import get_assets_root_path_async
        from newton.actuators import ActuatorControlPD, ClampingMaxEffort

        timeline = omni.timeline.get_timeline_interface()
        root = app.run_coroutine(get_assets_root_path_async())
        asset = f"{root}/Isaac/Robots_Multiphysics/FrankaRobotics/FrankaPanda/franka/franka.usda"
        robot_path = "/World/Franka"

        async def setup() -> None:
            """Create a fresh stage without changing the shared asset."""
            await stage_utils.create_new_stage_async(template="default stage")
            stage_utils.define_prim("/World/PhysicsScene", "PhysicsScene")
            stage_utils.add_reference_to_stage(asset, robot_path)
            await omni.kit.app.get_app().next_update_async()

        class Trial:
            """Kit actuator adapter; only the caller steps its explicit PD owner."""

            joint_names = ("panda_joint1",)
            position_units = ("rad",)

            def read_parameters(self) -> dict[str, float]:
                """Read active Newton drive gains, not the disabled implicit drive.

                Returns:
                    Active proportional and derivative gains.
                """
                drive = self.owner.actuators[0].control
                return {
                    "kp": float(drive.kp.numpy()[0]),
                    "kd": float(drive.kd.numpy()[0]),
                }

            def step(self) -> JointSample:
                """Compute the actuator once, advance physics once, then measure.

                Returns:
                    Post-physics state and actual saturation observation.
                """
                self.owner.step_actuators(1 / 60)
                SimulationManager.step(steps=1)
                effort = float(self.robot.get_dof_efforts(dof_indices=self.indices).numpy()[0, 0])
                return JointSample(
                    time=SimulationManager.get_simulation_time() - self.origin,
                    positions=self.robot.get_dof_positions(dof_indices=self.indices).numpy()[0].tolist(),
                    velocities=self.robot.get_dof_velocities(dof_indices=self.indices).numpy()[0].tolist(),
                    targets=[self.target],
                    efforts=[effort],
                    saturated=[abs(effort) >= self.max_effort * (1 - 1e-6)],
                )

        @contextmanager
        def create_trial(candidate: GainCandidate) -> Iterator[GainTrial]:
            """Reset the stage and bound actuator ownership.

            Args:
                candidate: Active PD parameters for this trial.

            Yields:
                Adapter with initialized state and exclusive explicit actuator ownership.
            """
            timeline.stop()
            app.run_coroutine(setup())
            SimulationManager.set_physics_dt(1 / 60)
            timeline.play()
            app.update()  # Physics/tensors ready; not part of the measured interval.
            try:
                robot = Articulation(robot_path)
                indices = robot.get_dof_indices(["panda_joint1"])
                max_effort = float(robot.get_dof_max_efforts(dof_indices=indices).numpy()[0, 0])
                before_kp, before_kd = robot.get_dof_gains()
                config = ActuatorConfig(
                    controller=ActuatorControlPD(
                        kp=wp.array([candidate.parameters["kp"]], dtype=wp.float32),
                        kd=wp.array([candidate.parameters["kd"]], dtype=wp.float32),
                    ),
                    clamping=[ClampingMaxEffort(max_effort=wp.array([max_effort], dtype=wp.float32))],
                )
                with ArticulationActuators.from_actuators(
                    robot_path,
                    actuators=[(config, ["panda_joint1"])],
                    auto_step_pre_physics=False,
                ) as owner:
                    owner.reset()
                    robot.set_dof_velocities(0.0, dof_indices=indices)
                    trial = Trial()
                    trial.robot, trial.owner, trial.indices = robot, owner, indices
                    trial.max_effort = max_effort
                    trial.initial_positions = robot.get_dof_positions(dof_indices=indices).numpy()[0].tolist()
                    trial.initial_velocities = robot.get_dof_velocities(dof_indices=indices).numpy()[0].tolist()
                    trial.target = trial.initial_positions[0] + 0.02
                    robot.set_dof_position_targets([trial.target], dof_indices=indices)
                    trial.origin = SimulationManager.get_simulation_time()
                    after_kp, after_kd = robot.get_dof_gains()
                    selected = int(indices.numpy()[0])
                    for index in range(robot.num_dofs):
                        expected = (
                            (0.0, 0.0)
                            if index == selected
                            else (
                                float(before_kp.numpy()[0, index]),
                                float(before_kd.numpy()[0, index]),
                            )
                        )
                        actual = (
                            float(after_kp.numpy()[0, index]),
                            float(after_kd.numpy()[0, index]),
                        )
                        if actual != expected:
                            raise ValueError("Explicit controller changed unexpected implicit gains")
                    trial.metadata = {
                        "asset_root": root,
                        "asset": asset,
                        "solver": "PhysX",
                        "owner": "ArticulationActuators",
                        "auto_step": False,
                        "python_version": platform.python_version(),
                        "kit_version": omni.kit.app.get_app().get_build_version(),
                        "max_effort": max_effort,
                        "other_dof_gains_preserved": True,
                    }
                    yield trial
            finally:
                timeline.stop()

        candidates = [
            GainCandidate("pd_20_2", {"kp": 20.0, "kd": 2.0}),
            GainCandidate("pd_40_4", {"kp": 40.0, "kd": 4.0}),
        ]
        report = compare_gains(
            candidates,
            create_trial,
            output_dir,
            steps=steps,
            timestep=1 / 60,
            max_displacement=0.2,
            target_kind="position",
            timeout_seconds=300,
        )
        print(format_gain_report(report))
        return report
    finally:
        app.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", default="gain-comparison")
    parser.add_argument("--steps", type=int, default=120)
    args, _ = parser.parse_known_args()
    report = main(args.output, args.steps)
    print("Gain comparison complete" if report["complete"] else "Gain comparison incomplete; inspect metrics.json")
    raise SystemExit(0 if report["complete"] else 1)
