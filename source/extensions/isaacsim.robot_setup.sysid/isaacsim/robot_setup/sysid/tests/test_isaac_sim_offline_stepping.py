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

"""Tests for direct SimulationManager stepping in the Isaac Sim bridge."""

from __future__ import annotations

import asyncio
from unittest.mock import Mock, call, patch

import numpy as np
import omni.kit.test
import omni.timeline
import omni.usd
import torch
from isaacsim.robot_setup.sysid.run_spec import SysIdRunSpec
from pxr import Gf, UsdGeom, UsdPhysics

from ..contracts.parameter_types import SysIdParameterEntry, SysIdParameterType
from ..contracts.rollout_result import SysIdRolloutResult
from ..contracts.trajectory import TrajectoryDataset
from ..host.preflight import preflight_sysid_run_spec
from ..runtimes.isaac_sim import IsaacSimSysIdBridge


class TestIsaacSimOfflineStepping(omni.kit.test.AsyncTestCase):
    """Validate offline stepping configuration and bridge behavior."""

    async def test_preflight_requires_play_only_for_interactive_stepping(self) -> None:
        """Verify only interactive stepping requires a playing timeline."""
        spec = SysIdRunSpec()
        offline = preflight_sysid_run_spec(
            spec,
            timeline_playing=False,
            allow_empty_parameters=True,
        )
        self.assertFalse([issue for issue in offline.errors if issue.code == "timeline_not_playing"])

        spec.simulation.offline_stepping = False
        interactive = preflight_sysid_run_spec(
            spec,
            timeline_playing=False,
            allow_empty_parameters=True,
        )
        self.assertTrue([issue for issue in interactive.errors if issue.code == "timeline_not_playing"])

    async def test_offline_loop_steps_warmup_and_sample_intervals_without_kit_updates(self) -> None:
        """Verify offline rollouts step warmup and sample intervals directly."""
        bridge = object.__new__(IsaacSimSysIdBridge)
        bridge.fabric_clones = False
        bridge._rollout_warmup_remaining = 3
        bridge._rollout_active = True
        bridge._rollout_cancel_requested = False
        bridge._rollout_csv_index = 0
        bridge._rollout_num_steps = 3
        bridge._rollout_done = asyncio.Event()
        bridge._rollout_error = None
        bridge._articulation = object()

        events: list[str] = []
        bridge._reapply_trajectory_initial_state = lambda: events.append("reset")
        bridge._steps_per_csv_sample = lambda: 2

        def record() -> None:
            events.append(f"record_{bridge._rollout_csv_index}")
            bridge._rollout_csv_index += 1
            if bridge._rollout_csv_index >= bridge._rollout_num_steps:
                bridge._rollout_active = False
                bridge._rollout_done.set()

        bridge._record_rollout_sample = record

        timeline = Mock()
        timeline.is_playing.side_effect = [True, False]
        timeline.pause.side_effect = lambda: events.append("pause")
        with (
            patch(
                "isaacsim.robot_setup.sysid.runtimes.isaac_sim.omni.timeline.get_timeline_interface",
                return_value=timeline,
            ),
            patch("isaacsim.robot_setup.sysid.runtimes.isaac_sim.runtime.step_simulation") as step,
        ):
            step.side_effect = lambda **_kwargs: events.append("step")
            await bridge._run_rollout_offline_async(num_steps=3, num_envs=1)

        timeline.pause.assert_called_once_with()
        self.assertEqual(
            step.call_args_list,
            [
                call(steps=3, update_fabric=False),
                call(steps=2, update_fabric=False),
                call(steps=2, update_fabric=False),
            ],
        )
        self.assertEqual(
            events,
            ["pause", "step", "reset", "record_0", "step", "record_1", "step", "record_2"],
        )
        self.assertEqual(bridge._rollout_warmup_remaining, 0)
        self.assertIsNone(bridge._rollout_error)

    async def test_physx_rollout_resets_state_and_applies_drive_parameters(self) -> None:
        """Run the public bridge against a local one-joint USD articulation."""
        context = omni.usd.get_context()
        timeline = omni.timeline.get_timeline_interface()
        timeline.stop()
        await context.new_stage_async()
        stage = context.get_stage()
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdPhysics.Scene.Define(stage, "/World/physicsScene").CreateGravityMagnitudeAttr(0.0)
        robot_path = "/World/envs/env_0/Robot"
        robot = UsdGeom.Xform.Define(stage, robot_path).GetPrim()
        UsdPhysics.ArticulationRootAPI.Apply(robot)
        for name in ("base", "link"):
            prim = UsdGeom.Xform.Define(stage, f"{robot_path}/{name}").GetPrim()
            UsdPhysics.RigidBodyAPI.Apply(prim)
            mass = UsdPhysics.MassAPI.Apply(prim)
            mass.CreateMassAttr(1.0)
            mass.CreateDiagonalInertiaAttr(Gf.Vec3f(1.0))
        fixed = UsdPhysics.FixedJoint.Define(stage, f"{robot_path}/fixed")
        fixed.CreateBody1Rel().SetTargets([f"{robot_path}/base"])
        joint = UsdPhysics.RevoluteJoint.Define(stage, f"{robot_path}/joint")
        joint.CreateBody0Rel().SetTargets([f"{robot_path}/base"])
        joint.CreateBody1Rel().SetTargets([f"{robot_path}/link"])
        joint.CreateAxisAttr("Z")
        drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
        drive.CreateStiffnessAttr(10.0)
        drive.CreateDampingAttr(1.0)
        trajectory = TrajectoryDataset(
            times=np.arange(8, dtype=np.float64) / 60.0,
            positions=np.zeros((8, 1)),
            velocities=np.zeros((8, 1)),
            commands=np.ones((8, 1)),
        )
        bridge = IsaacSimSysIdBridge(robot_prim_path=robot_path, source_env_path="/World/envs/env_0")
        try:
            bridge.set_trajectory(trajectory)
            entries = [SysIdParameterEntry(SysIdParameterType.JOINT_STIFFNESS, 0)]
            commands = torch.as_tensor(trajectory.commands, dtype=torch.float32)

            async def rollout(scale: float) -> SysIdRolloutResult:
                return await bridge.run_rollout_async(torch.tensor([[scale]]), entries, commands, len(commands))

            slow = await rollout(1.0)
            fast = await rollout(4.0)
            repeated = await rollout(1.0)
            self.assertEqual(tuple(slow.positions.shape), (1, 8, 1))
            torch.testing.assert_close(slow.positions[:, 0], torch.zeros((1, 1)), atol=1e-6, rtol=0)
            self.assertTrue(torch.isfinite(fast.positions).all())
            self.assertGreater(float(fast.positions[0, -1, 0]), float(slow.positions[0, -1, 0]))
            torch.testing.assert_close(repeated.positions, slow.positions, atol=1e-5, rtol=1e-4)
        finally:
            await bridge.cleanup_async()
            timeline.stop()
            await context.close_stage_async()
