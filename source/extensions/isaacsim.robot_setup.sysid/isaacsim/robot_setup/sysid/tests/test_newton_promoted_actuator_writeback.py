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

# ruff: noqa: ANN001, ANN202, D101, D102

"""The Newton MuJoCo bridge commits promoted actuators to the layer the caller is editing."""

from __future__ import annotations

from types import SimpleNamespace

import omni.kit.test
import torch
from pxr import Sdf, Usd, UsdPhysics

from ..contracts.parameter_types import SysIdParameterEntry, SysIdParameterType
from ..runtimes.newton_mujoco import NewtonSysIdBridge

_ROBOT = "/World/Robot"
_JOINT = f"{_ROBOT}/joint"
_PHYSICS_DT = 0.01
_ENTRIES = [
    SysIdParameterEntry(SysIdParameterType.JOINT_INTEGRAL_GAIN, 0),
    SysIdParameterEntry(SysIdParameterType.ACTUATOR_COMMAND_DELAY_SECONDS, 0),
]
# Integral gain 1.5 and a 24 ms delay, which is 2 steps at the 10 ms actuator step.
_THETA = torch.tensor([1.5, 0.024], dtype=torch.float32)


def _stage_with_sublayer() -> tuple[Usd.Stage, Sdf.Layer]:
    """Build a robot in the root layer of a stage that also has an empty sublayer.

    Returns:
        The stage and its sublayer.
    """
    stage = Usd.Stage.CreateInMemory()
    sublayer = Sdf.Layer.CreateAnonymous("tuning.usda")
    stage.GetRootLayer().subLayerPaths.append(sublayer.identifier)
    stage.DefinePrim(_ROBOT, "Xform")
    UsdPhysics.RevoluteJoint.Define(stage, _JOINT)
    return stage, sublayer


def _bridge_with_promoted_actuator(stage: Usd.Stage) -> tuple[NewtonSysIdBridge, str]:
    """Promote the joint to a temporary session-layer actuator through the bridge.

    Only the Newton model build is stubbed; the promotion and the writeback are
    the bridge's own code.

    Args:
        stage: Stage holding the robot.

    Returns:
        The bridge and the path of the promoted actuator prim.
    """
    bridge = NewtonSysIdBridge.__new__(NewtonSysIdBridge)
    bridge.stage = stage
    bridge.robot_prim_path = _ROBOT
    bridge.explicit_actuator_policy = "promote_selected"
    bridge.newton_config = SimpleNamespace(
        actuator_source="drive_defaults",
        controller="pd",
        effort_clamp="max_effort",
    )
    bridge._joint_paths = [_JOINT]
    bridge._joint_baselines = []
    bridge._num_joints = 1
    bridge._physics_dt = _PHYSICS_DT
    bridge._actuator_configs = []
    bridge._actuator_specs = []
    bridge._actuator_promotions = []
    bridge._promoted_target_paths = set()
    bridge._mujoco_cache = {}
    bridge._build_actuators = lambda: None
    bridge._ensure_stateful_actuator_targets(_ENTRIES)
    return bridge, str(bridge._actuator_promotions[0].prim_path)


class NewtonPromotedActuatorWritebackLayerTests(omni.kit.test.AsyncTestCase):
    async def test_promotion_starts_in_the_session_layer_only(self) -> None:
        stage, sublayer = _stage_with_sublayer()

        bridge, actuator_path = _bridge_with_promoted_actuator(stage)

        self.assertEqual(len(bridge._actuator_promotions), 1)
        self.assertIsNotNone(stage.GetSessionLayer().GetPrimAtPath(actuator_path))
        self.assertIsNone(stage.GetRootLayer().GetPrimAtPath(actuator_path))
        self.assertIsNone(sublayer.GetPrimAtPath(actuator_path))

    async def test_promoted_actuator_and_gains_land_in_the_targeted_sublayer(self) -> None:
        stage, sublayer = _stage_with_sublayer()
        bridge, actuator_path = _bridge_with_promoted_actuator(stage)
        root_before = stage.GetRootLayer().ExportToString()

        with Usd.EditContext(stage, sublayer):
            written = bridge.write_parameters_to_usd(stage, _ENTRIES, _THETA)

        self.assertTrue(written)
        spec = sublayer.GetPrimAtPath(actuator_path)
        self.assertIsNotNone(spec, msg="promoted actuator prim is missing from the targeted sublayer")
        self.assertAlmostEqual(spec.attributes["newton:ki"].default, 1.5, places=6)
        self.assertEqual(spec.attributes["newton:delaySteps"].default, 2)
        self.assertEqual(list(spec.relationships["newton:targets"].targetPathList.explicitItems), [Sdf.Path(_JOINT)])
        applied = set(spec.GetInfo("apiSchemas").GetAddedOrExplicitItems())
        self.assertIn("NewtonPIDControlAPI", applied)
        self.assertIn("NewtonActuatorDelayAPI", applied)

        # Nothing about the promotion reached the root layer, and the temporary copy is gone.
        self.assertIsNone(stage.GetRootLayer().GetPrimAtPath(actuator_path))
        self.assertIsNone(stage.GetRootLayer().GetPrimAtPath(Sdf.Path(actuator_path).GetParentPath()))
        self.assertEqual(stage.GetRootLayer().ExportToString(), root_before)
        self.assertIsNone(stage.GetSessionLayer().GetPrimAtPath(actuator_path))
        self.assertEqual(bridge._actuator_promotions, [])

        # The composed stage still resolves the accepted values, now from the sublayer.
        actuator = stage.GetPrimAtPath(actuator_path)
        self.assertTrue(actuator.IsValid())
        self.assertAlmostEqual(actuator.GetAttribute("newton:ki").Get(), 1.5, places=6)
        self.assertEqual(actuator.GetAttribute("newton:delaySteps").Get(), 2)
        self.assertEqual(stage.GetEditTarget().GetLayer(), stage.GetRootLayer())

    async def test_promoted_actuator_defaults_to_the_root_layer_without_an_edit_context(self) -> None:
        stage, sublayer = _stage_with_sublayer()
        bridge, actuator_path = _bridge_with_promoted_actuator(stage)

        written = bridge.write_parameters_to_usd(stage, _ENTRIES, _THETA)

        self.assertTrue(written)
        spec = stage.GetRootLayer().GetPrimAtPath(actuator_path)
        self.assertIsNotNone(spec)
        self.assertAlmostEqual(spec.attributes["newton:ki"].default, 1.5, places=6)
        self.assertEqual(spec.attributes["newton:delaySteps"].default, 2)
        self.assertIsNone(sublayer.GetPrimAtPath(actuator_path))
        self.assertTrue(sublayer.empty)
        self.assertIsNone(stage.GetSessionLayer().GetPrimAtPath(actuator_path))

    async def test_session_layer_edit_target_falls_back_to_a_durable_layer(self) -> None:
        """Committing onto the session layer would let the follow-up discard delete the only copy."""
        stage, sublayer = _stage_with_sublayer()
        bridge, actuator_path = _bridge_with_promoted_actuator(stage)

        with Usd.EditContext(stage, stage.GetSessionLayer()):
            written = bridge.write_parameters_to_usd(stage, _ENTRIES, _THETA)

        self.assertTrue(written)
        spec = stage.GetRootLayer().GetPrimAtPath(actuator_path)
        self.assertIsNotNone(spec)
        self.assertAlmostEqual(spec.attributes["newton:ki"].default, 1.5, places=6)
        self.assertIsNone(stage.GetSessionLayer().GetPrimAtPath(actuator_path))
        self.assertTrue(sublayer.empty)
