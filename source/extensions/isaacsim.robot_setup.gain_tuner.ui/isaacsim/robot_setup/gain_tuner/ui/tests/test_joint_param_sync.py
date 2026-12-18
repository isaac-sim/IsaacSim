# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""The retired backend-copy API cannot overwrite shared or legacy data."""

from __future__ import annotations

from types import SimpleNamespace

import omni.kit.test
from isaacsim.robot_setup.gain_tuner import copy_joint_param_to_backend, joint_param_spec
from isaacsim.robot_setup.gain_tuner.ui.joint_param_sync import (
    CopyJointParamsToOtherBackendCommand,
    JointParamCopyTarget,
    copy_joint_params_to_other_backend,
    copy_summary_text,
    joint_param_copy_targets,
)
from pxr import Sdf, Usd, UsdPhysics


class TestSharedParameterCopyCompatibility(omni.kit.test.AsyncTestCase):
    """Compatibility calls and stale selections preserve the complete stage."""

    async def test_legacy_and_shared_values_are_never_copied_over_each_other(self) -> None:
        stage = Usd.Stage.CreateInMemory()
        joint = UsdPhysics.RevoluteJoint.Define(stage, "/Joint").GetPrim()
        joint.CreateAttribute("physxJoint:jointFriction", Sdf.ValueTypeNames.Float).Set(0.5)
        joint.CreateAttribute("newton:friction", Sdf.ValueTypeNames.Float).Set(2.0)
        joint.CreateAttribute("physxJoint:armature", Sdf.ValueTypeNames.Float).Set(0.8)
        before = stage.GetRootLayer().ExportToString()
        entry = SimpleNamespace(joint=joint, display_name="Joint")
        for backend in ("PhysX", "NewtonAPI", "remotesim"):
            self.assertEqual(joint_param_copy_targets([entry], backend, "xpbd"), [])
            self.assertIsNone(copy_joint_param_to_backend(joint, joint_param_spec("joint_friction"), 0.5, backend))
            stale_target = JointParamCopyTarget("/Joint", "Joint", ())
            result = copy_joint_params_to_other_backend(stage, [stale_target], backend, "xpbd")
            self.assertTrue(result.wrote_nothing)
            self.assertIn("shared", copy_summary_text(result))
        self.assertEqual(stage.GetRootLayer().ExportToString(), before)

    async def test_legacy_command_do_and_undo_preserve_axis_data(self) -> None:
        stage = Usd.Stage.CreateInMemory()
        joint = UsdPhysics.Joint.Define(stage, "/Joint").GetPrim()
        for axis, value in (("rotX", 1.0), ("rotY", 2.0)):
            joint.CreateAttribute(f"physxJointAxis:{axis}:armature", Sdf.ValueTypeNames.Float).Set(value)
        before = stage.GetRootLayer().ExportToString()
        command = CopyJointParamsToOtherBackendCommand(stage, "/Joint", "PhysX")
        self.assertTrue(command.do().wrote_nothing)
        command.undo()
        self.assertEqual(stage.GetRootLayer().ExportToString(), before)
