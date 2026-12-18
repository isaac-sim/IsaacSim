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

"""Exercise mimic repairs through the profile's composition and routing stages."""

from __future__ import annotations

import json
import math
import tempfile
from pathlib import Path

import omni.kit.test
from isaacsim.asset.transformer import AssetTransformerManager, RuleProfile
from isaacsim.asset.transformer.rules import DEFAULT_PROFILE_PATH, discover_rule_classes, register_all_rules
from pxr import Sdf, Usd, UsdGeom, UsdPhysics

# Register the built-in rules' real schema providers before another test can
# construct USD's schema registry; later plugin registration is not sufficient.
register_all_rules()


class TestMimicJointProfile(omni.kit.test.AsyncTestCase):
    """Verify behavior against the original and updated profile stages."""

    def test_profile_order_and_exported_values(self) -> None:
        """A selected PhysX variant is repaired before its schemas are routed."""
        register_all_rules()
        discovered = {f"{rule.__module__}.{rule.__qualname__}" for rule in discover_rule_classes()}
        prefix = "isaacsim.asset.transformer.rules.isaac_sim.mimic_joints."
        self.assertIn(prefix + "MimicJointLimitsRule", discovered)
        self.assertIn(prefix + "MimicJointDrivesRule", discovered)
        data = json.loads(Path(DEFAULT_PROFILE_PATH).read_text())
        names = [rule["name"] for rule in data["rules"]]
        for name in ("Derive Missing Mimic Joint Limits", "Disable Conflicting Mimic Joint Drives"):
            self.assertLess(names.index("Flatten Base"), names.index(name))
            self.assertLess(names.index(name), names.index("Route PhysX Schemas"))
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "robot.usda"
            stage = Usd.Stage.CreateNew(str(source))
            robot = UsdGeom.Xform.Define(stage, "/Robot").GetPrim()
            stage.SetDefaultPrim(robot)
            variants = robot.GetVariantSets().AddVariantSet("Physics")
            variants.AddVariant("PhysX")
            variants.SetVariantSelection("PhysX")
            with variants.GetVariantEditContext():
                master = UsdPhysics.RevoluteJoint.Define(stage, "/Robot/master")
                master.CreateLowerLimitAttr(-10)
                master.CreateUpperLimitAttr(20)
                follower = UsdPhysics.RevoluteJoint.Define(stage, "/Robot/follower").GetPrim()
                follower.AddAppliedSchema("PhysxMimicJointAPI:rotZ")
                follower.CreateRelationship("physxMimicJoint:rotZ:referenceJoint").SetTargets(["/Robot/master"])
                follower.CreateAttribute("physxMimicJoint:rotZ:gearing", Sdf.ValueTypeNames.Float).Set(-1)
                drive = UsdPhysics.DriveAPI.Apply(follower, "angular")
                drive.CreateStiffnessAttr(100)
                drive.CreateDampingAttr(5)
            stage.GetRootLayer().Save()
            original = stage.GetRootLayer().ExportToString()
            selected_names = {
                "Route Variants",
                "Flatten Base",
                "Derive Missing Mimic Joint Limits",
                "Disable Conflicting Mimic Joint Drives",
                "Route PhysX Schemas",
                "Route PhysX Properties",
                "Route Physics Schemas",
                "Route Physics Prims",
                "Generate Interface",
            }
            for fixed in (False, True):
                profile_data = dict(data)
                profile_data["rules"] = [
                    rule
                    for rule in data["rules"]
                    if rule["name"] in selected_names and (fixed or ".mimic_joints." not in rule["type"])
                ]
                output = Path(directory) / str(fixed)
                report = AssetTransformerManager().run(str(source), RuleProfile.from_dict(profile_data), str(output))
                self.assertTrue(all(result.success for result in report.results))
                self.assertEqual(report.composition_errors, [])
                composed = Usd.Stage.Open(str(output / "payloads/Physics/physx.usda"))
                joint = UsdPhysics.RevoluteJoint(composed.GetPrimAtPath("/Robot/follower"))
                drive = UsdPhysics.DriveAPI(joint.GetPrim(), "angular")
                expected = (-10, 20, 0, 0) if fixed else (-math.inf, math.inf, 100, 5)
                self.assertEqual(
                    (
                        joint.GetLowerLimitAttr().Get(),
                        joint.GetUpperLimitAttr().Get(),
                        drive.GetStiffnessAttr().Get(),
                        drive.GetDampingAttr().Get(),
                    ),
                    expected,
                )
            self.assertEqual(stage.GetRootLayer().ExportToString(), original)

    def test_full_profile_derives_newton_limits_after_initial_property_routing(self) -> None:
        """Keep Newton coupling and derived bounds in both packaged physics variants."""
        register_all_rules()
        profile = RuleProfile.from_json(Path(DEFAULT_PROFILE_PATH).read_text())
        self.assertEqual(profile.rules[0].name, "Route Newton Mimic Properties")
        for enabled in (True, False):
            with self.subTest(enabled=enabled), tempfile.TemporaryDirectory() as directory:
                source = Path(directory) / "newton.usda"
                stage = Usd.Stage.CreateNew(str(source))
                robot = UsdGeom.Xform.Define(stage, "/Robot").GetPrim()
                stage.SetDefaultPrim(robot)
                UsdPhysics.ArticulationRootAPI.Apply(robot)
                for name in ("base", "master_link", "follower_link"):
                    UsdPhysics.RigidBodyAPI.Apply(UsdGeom.Xform.Define(stage, "/Robot/" + name).GetPrim())
                master = UsdPhysics.RevoluteJoint.Define(stage, "/Robot/master")
                master.CreateBody0Rel().SetTargets(["/Robot/base"])
                master.CreateBody1Rel().SetTargets(["/Robot/master_link"])
                master.CreateLowerLimitAttr(-10)
                master.CreateUpperLimitAttr(20)
                follower = UsdPhysics.RevoluteJoint.Define(stage, "/Robot/follower")
                follower.CreateBody0Rel().SetTargets(["/Robot/base"])
                follower.CreateBody1Rel().SetTargets(["/Robot/follower_link"])
                prim = follower.GetPrim()
                prim.AddAppliedSchema("NewtonMimicAPI")
                prim.AddAppliedSchema("MjcEqualityJointAPI")
                prim.CreateRelationship("newton:mimicJoint").SetTargets(["/Robot/master"])
                prim.CreateAttribute("newton:mimicCoef0", Sdf.ValueTypeNames.Float).Set(90)
                prim.CreateAttribute("newton:mimicCoef1", Sdf.ValueTypeNames.Float).Set(-2)
                prim.CreateAttribute("newton:mimicEnabled", Sdf.ValueTypeNames.Bool).Set(enabled)
                drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
                drive.CreateStiffnessAttr(100)
                drive.CreateDampingAttr(5)
                stage.GetRootLayer().Save()
                original = stage.GetRootLayer().ExportToString()
                output = Path(directory) / "output"
                report = AssetTransformerManager().run(str(source), profile, str(output))
                self.assertTrue(all(result.success for result in report.results), report.results)
                self.assertEqual(report.composition_errors, [])
                for variant in ("physx", "mujoco"):
                    packaged = Usd.Stage.Open(report.output_stage_path)
                    variants = packaged.GetDefaultPrim().GetVariantSet("Physics")
                    self.assertIn(variant, variants.GetVariantNames())
                    self.assertTrue(variants.SetVariantSelection(variant))
                    joint = UsdPhysics.RevoluteJoint(packaged.GetPrimAtPath("/Robot/follower"))
                    self.assertTrue(joint)
                    prim = joint.GetPrim()
                    self.assertIn("NewtonMimicAPI", prim.GetAppliedSchemas())
                    self.assertEqual(
                        prim.GetRelationship("newton:mimicJoint").GetTargets(), [Sdf.Path("/Robot/master")]
                    )
                    self.assertEqual(prim.GetAttribute("newton:mimicCoef0").Get(), 90)
                    self.assertEqual(prim.GetAttribute("newton:mimicCoef1").Get(), -2)
                    self.assertEqual(prim.GetAttribute("newton:mimicEnabled").Get(), enabled)
                    expected = (50, 110) if enabled else (-math.inf, math.inf)
                    self.assertEqual((joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get()), expected)
                    if variant == "physx":
                        drive = UsdPhysics.DriveAPI(prim, "angular")
                        self.assertEqual(drive.GetStiffnessAttr().Get(), 0 if enabled else 100)
                        self.assertEqual(drive.GetDampingAttr().Get(), 0 if enabled else 5)
                    else:
                        self.assertFalse(prim.HasAPI(UsdPhysics.DriveAPI, "angular"))
                    self.assertEqual(packaged.GetCompositionErrors(), [])
                self.assertEqual(stage.GetRootLayer().ExportToString(), original)
