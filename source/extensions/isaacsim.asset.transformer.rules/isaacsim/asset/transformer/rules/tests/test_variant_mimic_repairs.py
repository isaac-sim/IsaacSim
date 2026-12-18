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

"""Verify full-context repairs of unselected, locally authored and referenced variants."""

from __future__ import annotations

import json
import tempfile
from pathlib import Path

import omni.kit.test
from isaacsim.asset.transformer import AssetTransformerManager, RuleProfile
from isaacsim.asset.transformer.rules import DEFAULT_PROFILE_PATH, register_all_rules
from isaacsim.asset.transformer.rules.structure.variants import VariantRoutingRule
from pxr import Sdf, Usd, UsdGeom, UsdPhysics


def _follower(stage: Usd.Stage, path: str, reference: str, newton: bool = False) -> Usd.Prim:
    """Author a follower with missing limits and conflicting drive gains.

    Args:
        stage: Stage receiving the follower joint.
        path: Absolute follower joint path.
        reference: Absolute master joint path.
        newton: Whether to author Newton instead of PhysX mimic opinions.

    Returns:
        Authored follower joint prim.
    """
    prim = UsdPhysics.RevoluteJoint.Define(stage, path).GetPrim()
    if newton:
        prim.AddAppliedSchema("NewtonMimicAPI")
        prim.CreateRelationship("newton:mimicJoint").SetTargets([reference])
        prim.CreateAttribute("newton:mimicCoef0", Sdf.ValueTypeNames.Float).Set(0)
        prim.CreateAttribute("newton:mimicCoef1", Sdf.ValueTypeNames.Float).Set(1)
    else:
        prim.AddAppliedSchema("PhysxMimicJointAPI:rotZ")
        prim.CreateRelationship("physxMimicJoint:rotZ:referenceJoint").SetTargets([reference])
        prim.CreateAttribute("physxMimicJoint:rotZ:gearing", Sdf.ValueTypeNames.Float).Set(-1)
    drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
    drive.CreateStiffnessAttr(100)
    drive.GetStiffnessAttr().Set(200, 1)
    drive.GetStiffnessAttr().Set(0, 2)
    drive.GetStiffnessAttr().SetMetadata("documentation", "Preserve controller metadata")
    drive.GetStiffnessAttr().SetCustomDataByKey("controller", "test")
    drive.GetStiffnessAttr().AddConnection(reference + ".controllerGain")
    drive.CreateDampingAttr(5)
    drive.CreateTargetPositionAttr(12)
    drive.CreateMaxForceAttr(50)
    return prim


class TestVariantMimicRepairs(omni.kit.test.AsyncTestCase):
    """Preserve source state and shared joints while repairing alternate followers."""

    def _source(self, directory: Path) -> tuple[Usd.Stage, Usd.VariantSet]:
        """Create a robot with a shared master and an initially absent gripper.

        Args:
            directory: Directory receiving the source layer.

        Returns:
            Source stage and its gripper variant set.
        """
        stage = Usd.Stage.CreateNew(str(directory / "source.usda"))
        root = UsdGeom.Xform.Define(stage, "/Robot").GetPrim()
        stage.SetDefaultPrim(root)
        master = UsdPhysics.RevoluteJoint.Define(stage, "/Robot/master")
        master.CreateLowerLimitAttr(-10)
        master.CreateUpperLimitAttr(20)
        _follower(stage, "/Robot/common", "/Robot/master")
        variants = root.GetVariantSets().AddVariantSet("Gripper")
        variants.AddVariant("None")
        variants.AddVariant("Bad")
        variants.SetVariantSelection("None")
        return stage, variants

    def _route(self, stage: Usd.Stage, directory: Path, enabled: bool | None) -> tuple[Sdf.Layer, VariantRoutingRule]:
        """Run variant routing with its production default or explicit repair flag.

        Args:
            stage: Source stage whose gripper variants are routed.
            directory: Package directory receiving the routed layers.
            enabled: Repair flag, or None to exercise the production default.

        Returns:
            Routed gripper layer and the executed rule.
        """
        params = {"collect_dependencies": False}
        if enabled is not None:
            params["repair_mimic_joints"] = enabled
        destination = "fixed" if enabled else "baseline"
        rule = VariantRoutingRule(stage, str(directory), destination, {"params": params})
        rule.process_rule()
        return Sdf.Layer.FindOrOpen(str(directory / destination / "Gripper/bad.usda")), rule

    def _assert_repaired(
        self, layer: Sdf.Layer, bounds: bool = True, lower_limit: float = -10, preserve_metadata: bool = False
    ) -> None:
        """Check serialized repair values and preserved control/API metadata.

        Args:
            layer: Routed layer containing the follower.
            bounds: Whether to check repaired position bounds.
            lower_limit: Expected repaired lower bound.
            preserve_metadata: Whether authored controller metadata must remain.
        """
        stage = Usd.Stage.Open(layer)
        follower = stage.GetPrimAtPath("/Robot/follower")
        self.assertTrue(follower.HasAPI(UsdPhysics.DriveAPI, "angular"))
        self.assertIn("PhysicsDriveAPI:angular", follower.GetAppliedSchemas())
        if bounds:
            self.assertEqual(follower.GetAttribute("physics:lowerLimit").Get(), lower_limit)
            self.assertEqual(follower.GetAttribute("physics:upperLimit").Get(), 20)
        drive = UsdPhysics.DriveAPI(follower, "angular")
        self.assertEqual(drive.GetStiffnessAttr().Get(), 0)
        self.assertEqual(drive.GetStiffnessAttr().Get(1), 0)
        self.assertEqual(drive.GetStiffnessAttr().Get(2), 0)
        if preserve_metadata:
            self.assertEqual(drive.GetStiffnessAttr().GetTimeSamples(), [1, 2])
            self.assertEqual(drive.GetStiffnessAttr().GetMetadata("documentation"), "Preserve controller metadata")
            self.assertEqual(drive.GetStiffnessAttr().GetCustomDataByKey("controller"), "test")
            self.assertEqual(drive.GetStiffnessAttr().GetConnections(), [Sdf.Path("/Robot/master.controllerGain")])
        self.assertEqual(drive.GetDampingAttr().Get(), 0)
        self.assertEqual(drive.GetTargetPositionAttr().Get(), 12)
        self.assertEqual(drive.GetMaxForceAttr().Get(), 50)
        self.assertIsNone(layer.GetPrimAtPath("/Robot/common"))
        self.assertIsNone(layer.GetPrimAtPath("/Robot/master"))

    def test_alternate_local_variant_is_opt_in_and_preserves_source_state(self) -> None:
        """A hidden follower uses its shared master without exporting shared repairs."""
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            stage, variants = self._source(directory)
            variants.SetVariantSelection("Bad")
            with variants.GetVariantEditContext():
                _follower(stage, "/Robot/follower", "/Robot/master")
            variants.SetVariantSelection("None")
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                stage.GetDefaultPrim().SetCustomDataByKey("preserve", True)
                stage.GetPrimAtPath("/Robot/master").GetAttribute("physics:lowerLimit").Set(-12)
            stage.GetRootLayer().Save()
            source_before = stage.GetRootLayer().ExportToString()
            session_before = stage.GetSessionLayer().ExportToString()
            baseline, _ = self._route(stage, directory, None)
            self.assertEqual(
                baseline.GetAttributeAtPath("/Robot/follower.drive:angular:physics:stiffness").default, 100
            )
            self.assertIsNone(baseline.GetAttributeAtPath("/Robot/follower.physics:lowerLimit"))
            repaired, _ = self._route(stage, directory, True)
            self._assert_repaired(repaired, lower_limit=-12)
            self.assertEqual(source_before, stage.GetRootLayer().ExportToString())
            self.assertEqual(session_before, stage.GetSessionLayer().ExportToString())
            self.assertEqual(variants.GetVariantSelection(), "None")

    def test_referenced_variant_resolves_master_outside_emitted_layer(self) -> None:
        """Payload descendants retain variant ownership through composition nodes."""
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            stage, variants = self._source(directory)
            gripper = Usd.Stage.CreateNew(str(directory / "gripper.usda"))
            root = UsdGeom.Xform.Define(gripper, "/Robot").GetPrim()
            gripper.SetDefaultPrim(root)
            _follower(gripper, "/Robot/follower", "/Robot/master")
            gripper.GetRootLayer().Save()
            gripper_before = gripper.GetRootLayer().ExportToString()
            variants.SetVariantSelection("Bad")
            with variants.GetVariantEditContext():
                stage.GetDefaultPrim().GetPayloads().AddPayload("./gripper.usda")
            variants.SetVariantSelection("None")
            stage.GetRootLayer().Save()
            repaired, _ = self._route(stage, directory, True)
            self._assert_repaired(repaired, preserve_metadata=True)
            self.assertEqual(gripper_before, gripper.GetRootLayer().ExportToString())

    def test_missing_reference_keeps_variant_values_and_reports_skip(self) -> None:
        """Incomplete context never replaces a working drive with zero gains."""
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            stage, variants = self._source(directory)
            variants.SetVariantSelection("Bad")
            with variants.GetVariantEditContext():
                _follower(stage, "/Robot/follower", "/Robot/missing")
            variants.SetVariantSelection("None")
            baseline, _ = self._route(stage, directory, False)
            before = baseline.ExportToString()
            output, rule = self._route(stage, directory, True)
            self.assertEqual(before, output.ExportToString())
            self.assertTrue(any("reference joint type" in message for message in rule.get_operation_log()))

    def test_child_api_list_operations_compose_with_copied_source(self) -> None:
        """Preserve prepend/delete behavior instead of dropping copied APIs."""
        source = Sdf.Layer.CreateAnonymous()
        delta = Sdf.CreatePrimInLayer(source, "/Robot/follower")
        schemas = Sdf.TokenListOp()
        schemas.prependedItems = ["PhysxMimicJointAPI:rotZ"]
        schemas.deletedItems = ["PhysicsRigidBodyAPI"]
        delta.SetInfo("apiSchemas", schemas)
        output = Sdf.Layer.CreateAnonymous()
        existing = Sdf.CreatePrimInLayer(output, "/Robot/follower")
        existing.SetInfo(
            "apiSchemas", Sdf.TokenListOp.CreateExplicit(["PhysicsRigidBodyAPI", "PhysicsDriveAPI:angular"])
        )
        stage = Usd.Stage.CreateInMemory()
        rule = VariantRoutingRule(stage, "", "", {})
        rule._apply_child_prim_deltas(delta, output, "/Robot/follower", "", "", {}, {})
        self.assertEqual(
            existing.GetInfo("apiSchemas").GetAppliedItems(), ["PhysxMimicJointAPI:rotZ", "PhysicsDriveAPI:angular"]
        )

    def test_newton_variant_reads_original_context_after_property_routing(self) -> None:
        """Moved common relationships remain available through the original input."""
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            source, variants = self._source(directory)
            variants.SetVariantSelection("Bad")
            with variants.GetVariantEditContext():
                _follower(source, "/Robot/follower", "/Robot/master", newton=True)
            variants.SetVariantSelection("None")
            source.GetRootLayer().Save()
            before = source.GetRootLayer().ExportToString()
            working_layer = Sdf.Layer.CreateAnonymous()
            working_layer.TransferContent(source.GetRootLayer())
            working = Usd.Stage.Open(working_layer)
            follower = working_layer.GetPrimAtPath("/Robot{Gripper=Bad}follower")
            for name in ("newton:mimicJoint", "newton:mimicCoef0", "newton:mimicCoef1"):
                follower.RemoveProperty(follower.properties[name])
            rule = VariantRoutingRule(
                working,
                str(directory),
                "fixed",
                {"params": {"collect_dependencies": False, "repair_mimic_joints": True}, "input_stage": source},
            )
            rule.process_rule()
            output = Sdf.Layer.FindOrOpen(str(directory / "fixed/Gripper/bad.usda"))
            self._assert_repaired(output)
            self.assertEqual(before, source.GetRootLayer().ExportToString())

    def test_shipped_profile_repairs_unselected_gripper_and_reopens_composed_interface(self) -> None:
        """The default None gripper cannot hide the repaired alternate payload."""
        register_all_rules()
        profile = json.loads(Path(DEFAULT_PROFILE_PATH).read_text())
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
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            source, variants = self._source(directory)
            variants.SetVariantSelection("Bad")
            with variants.GetVariantEditContext():
                _follower(source, "/Robot/follower", "/Robot/master")
            variants.SetVariantSelection("None")
            source.GetRootLayer().Save()
            before = source.GetRootLayer().ExportToString()
            for enabled in (False, True):
                data = dict(profile)
                data["rules"] = [
                    dict(rule, params=dict(rule.get("params", {})))
                    for rule in profile["rules"]
                    if rule["name"] in selected_names
                ]
                for rule in data["rules"]:
                    if rule["name"] == "Route Variants":
                        rule["params"]["repair_mimic_joints"] = enabled
                output = directory / str(enabled)
                report = AssetTransformerManager().run(source, RuleProfile.from_dict(data), str(output))
                self.assertTrue(all(result.success for result in report.results))
                self.assertEqual(report.composition_errors, [])
                stage = Usd.Stage.Open(report.output_stage_path)
                root = stage.GetDefaultPrim()
                self.assertTrue(root.GetVariantSet("Gripper").SetVariantSelection("bad"))
                self.assertTrue(root.GetVariantSet("Physics").SetVariantSelection("physx"))
                follower = UsdPhysics.RevoluteJoint(stage.GetPrimAtPath("/Robot/follower"))
                self.assertTrue(follower)
                self.assertEqual(
                    UsdPhysics.DriveAPI(follower.GetPrim(), "angular").GetStiffnessAttr().Get(), 0 if enabled else 100
                )
                self.assertEqual(follower.GetLowerLimitAttr().Get(), -10 if enabled else float("-inf"))
                self.assertEqual(follower.GetUpperLimitAttr().Get(), 20 if enabled else float("inf"))
                self.assertEqual(stage.GetCompositionErrors(), [])
            self.assertEqual(before, source.GetRootLayer().ExportToString())

    def test_unselected_newton_gripper_derives_bounds_in_original_context(self) -> None:
        """Repair an alternate Newton follower while preserving its source and coupling metadata."""
        register_all_rules()
        profile = RuleProfile.from_json(Path(DEFAULT_PROFILE_PATH).read_text())
        self.assertEqual(profile.rules[0].name, "Route Newton Mimic Properties")
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            source, variants = self._source(directory)
            variants.SetVariantSelection("Bad")
            with variants.GetVariantEditContext():
                follower = _follower(source, "/Robot/follower", "/Robot/master", newton=True)
                follower.GetAttribute("newton:mimicCoef0").Set(90)
                follower.GetAttribute("newton:mimicCoef1").Set(-2)
            variants.SetVariantSelection("None")
            source.GetRootLayer().Save()
            original = source.GetRootLayer().ExportToString()
            report = AssetTransformerManager().run(str(directory / "source.usda"), profile, str(directory / "out"))
            self.assertTrue(all(result.success for result in report.results), report.results)
            self.assertEqual(report.composition_errors, [])
            packaged = Usd.Stage.Open(report.output_stage_path)
            root = packaged.GetDefaultPrim()
            for name, selection in (("Physics", "physx"), ("Gripper", "bad")):
                variant = root.GetVariantSet(name)
                self.assertIn(selection, variant.GetVariantNames())
                self.assertTrue(variant.SetVariantSelection(selection))
            joint = UsdPhysics.RevoluteJoint(packaged.GetPrimAtPath("/Robot/follower"))
            self.assertEqual((joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get()), (50, 110))
            prim = joint.GetPrim()
            self.assertEqual(prim.GetRelationship("newton:mimicJoint").GetTargets(), [Sdf.Path("/Robot/master")])
            self.assertEqual(prim.GetAttribute("newton:mimicCoef0").Get(), 90)
            self.assertEqual(prim.GetAttribute("newton:mimicCoef1").Get(), -2)
            self.assertEqual(UsdPhysics.DriveAPI(prim, "angular").GetStiffnessAttr().Get(), 0)
            self.assertEqual(UsdPhysics.DriveAPI(prim, "angular").GetStiffnessAttr().Get(1), 0)
            self.assertEqual(packaged.GetCompositionErrors(), [])
            self.assertEqual(source.GetRootLayer().ExportToString(), original)
