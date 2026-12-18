# SPDX-FileCopyrightText: Copyright (c) 2021-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Tutorial 9, Part 5: Pick and Place (PINK IK).

A self-contained pick-and-place controller using PINK differential IK and an 8-phase state machine.
"""

import argparse

from isaacsim import SimulationApp

parser = argparse.ArgumentParser()
parser.add_argument("--test", action="store_true", help="Verify the cube finishes within 5 cm of the placement goal")
parser.add_argument("--device", choices=["cpu", "cuda"], default="cuda")
parser.add_argument("--headless", action="store_true")
parser.add_argument("--urdf", type=str, default=None, help="Path to a custom URDF; omit to use the built-in ur10 model")
args, _ = parser.parse_known_args()

simulation_app = SimulationApp({"headless": args.headless, "hide_ui": False})

if args.headless and not args.test:
    from isaacsim.core.experimental.utils.app import enable_extension

    simulation_app.set_setting("/app/window/drawMouse", True)
    enable_extension("omni.kit.livestream.app")

import omni.kit.app

omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate("isaacsim.robot_motion.pink", True)

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import isaacsim.robot_motion.experimental.motion_generation as mg
import numpy as np
import warp as wp
from isaacsim.core.experimental.objects import Cube, DomeLight, GroundPlane
from isaacsim.core.experimental.prims import Articulation, GeomPrim, RigidPrim
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.core.utils.viewports import set_camera_view
from isaacsim.robot_motion.pink import PinkIKController, PinkRobot, load_pink_robot, load_pink_supported_robot
from isaacsim.storage.native import get_assets_root_path_async

# ========================================================


# <start-pick-place-pink-sequence-snippet>
class UR10ePickPlace:
    """Pick-and-place controller for the UR10e + 2F-140 gripper using PINK differential IK.

    Phases:
        0  Pre-grasp  — arm moves above the cube
        1  Approach   — arm descends to grasp height
        2  Grasp      — gripper closes
        3  Lift       — arm rises with the cube
        4  Transport  — arm moves above the target location
        5  Lower      — arm descends to place height
        6  Release    — gripper opens
        7  Retract    — arm lifts away

    Args:
        urdf_path: Path to the robot description to load, or None to load the supported UR10 model. Tool and
            end-effector frame names follow the module's CLI ``--urdf`` selection made at import time, so
            programmatic callers should keep the two selections consistent.
        cube_position: Initial world-space cube position, or None to use the tutorial's pickup location.
        target_position: World-space placement position, or None to use the tutorial's drop-off location.
        events_dt: Maximum frame count for each of the eight phases; an omitted or empty list uses the tutorial limits.
    """

    _ROBOT_PRIM_PATH = "/World/ur10e_robot"
    _CUBE_PRIM_PATH = "/World/cube"
    _EE_LINK_NAME = "tool0" if args.urdf is None else "wrist_3_link"
    _GRIPPER_JOINT = "finger_joint"
    _TOOL_FRAME = "tool0" if args.urdf is None else "wrist_3_link"

    _OPEN_POS: float = 0.0
    _CLOSED_POS: float = 0.5

    _ABOVE_HEIGHT: float = 0.30
    _NEAR_HEIGHT: float = 0.185
    _TOOL_OFFSET: dict[str, float] = {
        "tool0": 0.0,
        "wrist_3_link": 0.035,
    }
    _EE_THRESHOLD: float = 0.05
    _GRIPPER_THRESHOLD: float = 0.05
    _MIN_STEPS: int = 30
    _WARMUP_FRAMES: int = 120
    _PHYSICS_DT: float = 1.0 / 60.0

    _POSITION_COST: float = 0.5
    _ORIENTATION_COST: float = 1.0
    _POSTURE_COST: float = 1e-3

    _ELBOW_UP_ARM: np.ndarray = np.array([-np.pi, -np.pi / 2, -np.pi / 2, -np.pi / 2, np.pi / 2, 0.0])
    _DOWN_ORI: np.ndarray = np.array([0.0, 0.0, 1.0, 0.0])

    _PHASE_LABELS: tuple[str, ...] = (
        "Pre-grasp: moving above cube",
        "Approach: descending to cube",
        "Grasp: closing gripper",
        "Lift: raising arm",
        "Transport: moving to target",
        "Lower: descending to place",
        "Release: opening gripper",
        "Retract: lifting arm away",
    )

    def __init__(
        self,
        urdf_path: str | None = None,
        cube_position: np.ndarray | None = None,
        target_position: np.ndarray | None = None,
        events_dt: list[int] | None = None,
    ) -> None:
        self._urdf_path = urdf_path
        self.cube_position = cube_position if cube_position is not None else np.array([0.5, 0.0, 0.025])
        self.target_position = target_position if target_position is not None else np.array([0.5, 0.5, 0.05])
        self.events_dt = events_dt or [80, 80, 20, 40, 130, 40, 20, 40]

        self._event: int = 0
        self._step: int = 0
        self._t: float = 0.0
        self._warmup_remaining: int = self._WARMUP_FRAMES

        self._articulation: Articulation | None = None
        self._cube: RigidPrim | None = None
        self._ee_prim: GeomPrim | None = None
        self._finger_idx: int | None = None
        self._pink_robot: PinkRobot | None = None
        self._controller: PinkIKController | None = None
        self._tool_frame: str | None = None

    async def setup_scene(self) -> None:
        """Build the scene and initialize the PINK IK controller."""
        assets_root_path = await get_assets_root_path_async()
        stage_utils.add_reference_to_stage(
            usd_path=assets_root_path
            + "/Isaac/Samples/Rigging/Manipulator/configure_manipulator/ur10e/ur/ur_gripper.usd",
            path=self._ROBOT_PRIM_PATH,
        )

        GroundPlane("/World/GroundPlane")
        DomeLight("/World/DomeLight").set_intensities(1000)

        cube_obj = Cube(
            paths=self._CUBE_PRIM_PATH, positions=[self.cube_position], sizes=1.0, scales=[0.05, 0.05, 0.05]
        )
        self._cube = RigidPrim(paths=cube_obj.paths)
        GeomPrim(paths=cube_obj.paths, apply_collision_apis=True)

        await omni.kit.app.get_app().next_update_async()
        set_camera_view(eye=[1.5, 1.5, 1.0], target=[0.5, 0.0, 0.2], camera_prim_path="/OmniverseKit_Persp")

        self._articulation = Articulation(self._ROBOT_PRIM_PATH)
        await omni.kit.app.get_app().next_update_async()

        n_dofs = len(self._articulation.dof_names)
        self._articulation.set_default_state(
            dof_positions=np.concatenate([self._ELBOW_UP_ARM, np.zeros(max(0, n_dofs - 6))])
        )

        if self._urdf_path is not None:
            self._pink_robot = load_pink_robot(urdf_path=self._urdf_path)
        else:
            self._pink_robot = load_pink_supported_robot("ur10")
        if self._TOOL_FRAME not in self._TOOL_OFFSET:
            raise ValueError(
                f"Tool frame '{self._TOOL_FRAME}' has no entry in _TOOL_OFFSET. "
                f"Add it: {list(self._TOOL_OFFSET.keys())}"
            )
        self._init_pink_q0()

        self._robot_spec = mg.RobotSpec(joint_space=self._articulation.dof_names, site_space=[self._TOOL_FRAME])
        self._controller = PinkIKController(
            pink_robot=self._pink_robot,
            robot_spec=self._robot_spec,
            tool_frame=self._TOOL_FRAME,
            position_cost=self._POSITION_COST,
            orientation_cost=self._ORIENTATION_COST,
            posture_cost=self._POSTURE_COST,
            solver="osqp",
            dt=self._PHYSICS_DT,
        )

        # Increase arm drive damping for this tutorial's UR10e asset to reduce descent oscillation.
        arm_indices = self._articulation.get_dof_indices(self._pink_robot.controlled_joint_names)
        stiffnesses, _ = self._articulation.get_dof_gains(dof_indices=arm_indices)
        self._articulation.set_dof_gains(
            dampings=stiffnesses.numpy() / 30.0,
            dof_indices=arm_indices,
        )

    def initialize_after_play(self) -> None:
        """Resolve EE link and gripper DOF index. Call once after physics starts."""
        link_names = self._articulation.link_names
        if self._EE_LINK_NAME in link_names:
            self._ee_prim = GeomPrim(paths=self._articulation.link_paths[0][link_names.index(self._EE_LINK_NAME)])
        else:
            print(f"WARNING: '{self._EE_LINK_NAME}' not found. Available: {link_names}")

        dof_names = self._articulation.dof_names
        if self._GRIPPER_JOINT in dof_names:
            self._finger_idx = dof_names.index(self._GRIPPER_JOINT)
        else:
            print(f"WARNING: '{self._GRIPPER_JOINT}' not found. Available: {dof_names}")

        self._articulation.reset_to_default_state()

    def _init_pink_q0(self) -> None:
        """Set pink_robot.q0 to elbow-up for PostureTask regularization."""
        import pinocchio as pin

        elbow_up_map = {
            "shoulder_pan_joint": -np.pi / 2,
            "shoulder_lift_joint": -np.pi / 2,
            "elbow_joint": -np.pi / 2,
            "wrist_1_joint": -np.pi / 2,
            "wrist_2_joint": np.pi / 2,
            "wrist_3_joint": 0.0,
        }
        q0 = pin.neutral(self._pink_robot.model)
        for name, angle in elbow_up_map.items():
            if self._pink_robot.model.existJointName(name):
                jid = self._pink_robot.model.getJointId(name)
                q0[self._pink_robot.model.joints[jid].idx_q] = angle
        self._pink_robot.q0 = q0

    def _phase_ee_target(self) -> np.ndarray:
        c, p = self.cube_position, self.target_position
        offset = self._TOOL_OFFSET[self._TOOL_FRAME]
        hi = self._ABOVE_HEIGHT + offset
        lo = self._NEAR_HEIGHT + offset
        targets = {
            0: [c[0], c[1], c[2] + hi],
            1: [c[0], c[1], c[2] + lo],
            2: [c[0], c[1], c[2] + lo],
            3: [c[0], c[1], c[2] + hi],
            4: [p[0], p[1], p[2] + hi],
            5: [p[0], p[1], p[2] + lo],
            6: [p[0], p[1], p[2] + lo],
            7: [p[0], p[1], p[2] + hi],
        }
        return np.array(targets[self._event], dtype=np.float32)

    def _set_gripper(self, pos: float) -> None:
        if self._finger_idx is not None:
            self._articulation.set_dof_position_targets(
                wp.array([pos], dtype=wp.float32), dof_indices=[self._finger_idx]
            )

    def _ee_near_target(self) -> bool:
        if self._ee_prim is None:
            return False
        ee_pos = self._ee_prim.get_world_poses()[0].numpy()[0]
        return bool(np.linalg.norm(ee_pos - self._phase_ee_target()) < self._EE_THRESHOLD)

    def _gripper_at(self, target: float) -> bool:
        if self._finger_idx is None:
            return False
        pos = float(self._articulation.get_dof_positions().numpy().flatten()[self._finger_idx])
        return abs(pos - target) < self._GRIPPER_THRESHOLD

    def _phase_converged(self) -> bool:
        if self._step < self._MIN_STEPS:
            return False
        if self._event == 2:
            return self._gripper_at(self._CLOSED_POS)
        if self._event == 6:
            return self._gripper_at(self._OPEN_POS)
        return self._ee_near_target()

    def forward(self) -> bool:
        """Advance the warmup or active pick-and-place phase by one simulation frame.

        Returns:
            True when a warmup or phase command was issued, or False if the sequence was already complete.

        Raises:
            RuntimeError: If the PINK IK controller rejects a phase reset.
        """
        if self.is_done():
            return False

        if self._warmup_remaining > 0:
            n_dofs = len(self._articulation.dof_names)
            targets = np.concatenate([self._ELBOW_UP_ARM, np.zeros(max(0, n_dofs - 6))])
            self._articulation.set_dof_position_targets(
                wp.array(targets, dtype=wp.float32), dof_indices=list(range(n_dofs))
            )
            self._warmup_remaining -= 1
            if np.abs(self._articulation.get_dof_positions().numpy().flatten()[:6] - self._ELBOW_UP_ARM).max() < 0.1:
                self._warmup_remaining = 0
            return True

        if self._step == 0:
            print(f"  Phase {self._event}: {self._PHASE_LABELS[self._event]}")
            if self._event in (0, 3, 7):
                if not self._controller.reset(
                    estimated_state=self._robot_spec.joint_state(
                        names=self._articulation.dof_names,
                        positions=self._articulation.get_dof_positions(),
                        as_robot_state=True,
                    ),
                    t=0.0,
                ):
                    raise RuntimeError("PinkIKController reset failed.")
                self._t = 0.0

        if self._event == 2:
            self._set_gripper(self._CLOSED_POS)
        elif self._event == 6:
            self._set_gripper(self._OPEN_POS)
        else:
            desired = self._controller.forward(
                estimated_state=self._robot_spec.joint_state(
                    names=self._articulation.dof_names,
                    positions=self._articulation.get_dof_positions(),
                    as_robot_state=True,
                ),
                setpoint_state=self._robot_spec.spatial_state(
                    positions=wp.array([self._phase_ee_target().tolist()], dtype=wp.float32),
                    orientations=wp.array([self._DOWN_ORI.tolist()], dtype=wp.float32),
                    as_robot_state=True,
                ),
                t=self._t,
            )
            if desired is not None and desired.joints.positions is not None:
                self._articulation.set_dof_position_targets(
                    positions=desired.joints.positions, dof_indices=desired.joints.position_indices
                )

        self._t += self._PHYSICS_DT
        self._step += 1
        converged = self._phase_converged()
        if converged or self._step >= self.events_dt[self._event]:
            if not converged:
                print(f"  Phase {self._event} timed out after {self.events_dt[self._event]} frames")
            self._event += 1
            self._step = 0

        return True

    def is_done(self) -> bool:
        """Return whether all pick-and-place phases have completed.

        Returns:
            True once the controller has advanced beyond every configured phase, otherwise False.
        """
        return self._event >= len(self.events_dt)

    def validate_result(self) -> None:
        """Verify the completed sequence leaves the cube within 5 cm of the placement goal.

        Raises:
            RuntimeError: If the sequence is incomplete or the cube is outside the goal tolerance.
        """
        if not self.is_done():
            raise RuntimeError("Pick-and-place sequence did not complete")
        cube_position = self._cube.get_world_poses()[0].numpy()[0]
        distance = np.linalg.norm(cube_position - self.target_position)
        if not np.isfinite(distance) or distance > 0.05:
            raise RuntimeError(f"Cube placement failed: expected near {self.target_position}, got {cube_position}")

    def reset(self) -> None:
        """Reset the pick-and-place phase state."""
        self._event = 0
        self._step = 0
        self._t = 0.0
        self._warmup_remaining = self._WARMUP_FRAMES


# <end-pick-place-pink-sequence-snippet>


# ========================================================


def main(args: argparse.Namespace, app: SimulationApp) -> None:
    """Run the PINK pick-and-place tutorial.

    Args:
        args: Parsed options controlling device, custom URDF, headless mode, and functional test mode.
        app: Running simulation application used for asynchronous setup and frame updates.
    """
    SimulationManager.setup_simulation(dt=1.0 / 60.0, device=args.device)

    scenario = UR10ePickPlace(urdf_path=args.urdf)
    app.run_coroutine(scenario.setup_scene())
    app.update()

    if args.headless and not args.test:
        print("Headless mode: simulation is paused. Press Play in the livestream UI to begin.")
    else:
        app_utils.play()
        app.update()
        scenario.initialize_after_play()

    needs_reset = True
    initialized = not args.headless or args.test
    settling_frames = 0
    while app.is_running():
        app.update()
        if app_utils.is_playing() and SimulationManager.is_simulating():
            if not initialized:
                scenario.initialize_after_play()
                initialized = True
            if needs_reset:
                scenario.reset()
                settling_frames = 0
                needs_reset = False
            if args.test and scenario.is_done():
                settling_frames += 1
                if settling_frames >= 60:
                    scenario.validate_result()
                    print("Pick-and-place functional test passed")
                    return
            else:
                scenario.forward()
        elif not app_utils.is_playing():
            needs_reset = True

    if args.test:
        raise RuntimeError("Application closed before the functional test completed")


if __name__ == "__main__":
    exit_code = 0
    try:
        main(args, simulation_app)
    except Exception:
        exit_code = 1 if args.test else 0
        import traceback

        traceback.print_exc()
    except KeyboardInterrupt:
        exit_code = 130 if args.test else 0
        print("\nExiting...")
    finally:
        simulation_app.close(exit_code=exit_code)
    raise SystemExit(exit_code)
