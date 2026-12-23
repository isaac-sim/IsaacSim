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

"""Adversarial plain USD selective-save regressions."""

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from isaacsim.asset.transformer.authoring.save_preview import preview_targeted_save_plan
from isaacsim.asset.transformer.authoring.targeted_save import (
    AuthoringBaseline,
    SaveConflictError,
    ValidatedSave,
    _attribute_spec_text,
    collect_authored_deltas,
    commit_targeted_save,
    plan_targeted_save,
    retry_targeted_save,
    validate_targeted_save,
)
from isaacsim.asset.transformer.models import RuleProfile, RuleSpec
from pxr import Sdf, Usd, UsdPhysics


class TestSaveRegressions(unittest.TestCase):
    """Exercise destination and cleanup persistence under adverse conditions."""

    def setUp(self) -> None:
        """Allocate one temporary asset directory per test."""
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        # Cleanups run in reverse order: release USD crate mappings before files.
        self.addCleanup(setattr, self, "shared", None)
        self.addCleanup(setattr, self, "stage", None)
        self.root = Path(temporary.name)

    def _make_asset(self, source_extension: str = ".usda", destination_extension: str = ".usda") -> None:
        """Create an eligible package, base, engine and shared physics layer.

        Args:
            source_extension: File extension for the source package.
            destination_extension: File extension for the shared destination.
        """
        physics_dir = self.root / "payloads" / "Physics"
        physics_dir.mkdir(parents=True)
        base = Usd.Stage.CreateNew(str(self.root / "base.usda"))
        base.SetDefaultPrim(base.DefinePrim("/Robot", "Xform"))
        base.GetRootLayer().Save()
        shared_path = physics_dir / f"physics{destination_extension}"
        shared = Usd.Stage.CreateNew(str(shared_path))
        shared.SetDefaultPrim(shared.DefinePrim("/Robot", "Xform"))
        shared.GetPrimAtPath("/Robot").CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).Set(0.5)
        shared.GetRootLayer().Save()
        engine = Usd.Stage.CreateNew(str(physics_dir / "physx.usda"))
        engine.SetDefaultPrim(engine.DefinePrim("/Robot", "Xform"))
        engine.GetRootLayer().subLayerPaths.append(shared_path.name)
        engine.GetRootLayer().Save()
        source_path = self.root / f"asset{source_extension}"
        self.stage = Usd.Stage.CreateNew(str(source_path))
        robot = self.stage.DefinePrim("/Robot", "Xform")
        self.stage.SetDefaultPrim(robot)
        robot.GetReferences().AddReference("base.usda")
        robot.GetReferences().AddReference("payloads/Physics/physx.usda")
        robot.CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).Set(1.0)
        self.stage.GetRootLayer().Save()
        self.source_path = source_path
        self.destination_path = shared_path
        self.shared = shared.GetRootLayer()
        self.profile = RuleProfile(
            "Adversarial",
            rules=[
                RuleSpec(
                    "Physics",
                    "test.PropertyRoutingRule",
                    "payloads/Physics",
                    {"stage_name": shared_path.name, "properties": ["physics:mass"]},
                )
            ],
        )

    def _review(self, baseline: AuthoringBaseline) -> ValidatedSave:
        """Plan the one changed source default and validate its save images.

        Args:
            baseline: Captured stage state before the edit.

        Returns:
            Reviewed, revision-checked selective save images.
        """
        self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(2.0)
        deltas = collect_authored_deltas(self.stage, baseline)
        plans = plan_targeted_save(self.stage, baseline, deltas, self.profile)
        selected = [
            delta.id for delta in deltas if delta.spec_path == "/Robot.physics:mass" and delta.field == "attributeSpec"
        ]
        self.assertEqual(len(selected), 1)
        self.assertEqual(next(plan for plan in plans if plan.delta.id == selected[0]).status, "ready")
        return validate_targeted_save(self.stage, baseline, plans, selected)

    def test_profile_base_rule_must_match_detected_asset_base(self) -> None:
        """A declared base path is authoritative and cannot silently pick another layer."""
        for configured in ("missing.usda", "payloads/Physics/physics.usda"):
            with self.subTest(configured=configured):
                folder = tempfile.TemporaryDirectory()
                self.addCleanup(folder.cleanup)
                self.root = Path(folder.name)
                self._make_asset()
                self.profile.rules.append(
                    RuleSpec(
                        "Generate Interface",
                        "test.InterfaceConnectionRule",
                        "",
                        {"base_layer": configured},
                    )
                )
                baseline = AuthoringBaseline.capture(self.stage)
                self.stage.GetPrimAtPath("/Robot").SetCustomDataByKey("review", "yes")
                plans = plan_targeted_save(
                    self.stage, baseline, collect_authored_deltas(self.stage, baseline), self.profile
                )
                metadata = next(plan for plan in plans if plan.delta.field == "customData")
                self.assertEqual(metadata.status, "unresolved")
                self.assertIn("Profile base layer", metadata.reason)

    def test_path_bearing_deferred_value_and_masked_samples_stay_unavailable(self) -> None:
        """Asset paths and stronger defaults retain precise read-only diagnostics."""
        self._make_asset()
        robot = self.stage.GetPrimAtPath("/Robot")
        robot.CreateAttribute("asset:uri", Sdf.ValueTypeNames.Asset, custom=True).Set(Sdf.AssetPath("a.png"))
        self.stage.GetRootLayer().Save()
        baseline = AuthoringBaseline.capture(self.stage)
        robot.GetAttribute("asset:uri").Set(Sdf.AssetPath("b.png"))
        robot.GetAttribute("physics:mass").Set(3.0, Usd.TimeCode(1.0))
        deltas = collect_authored_deltas(self.stage, baseline)
        asset = next(
            delta for delta in deltas if delta.spec_path == "/Robot.asset:uri" and delta.field == "attributeSpec"
        )
        self.assertEqual(asset.status, "unsupported")
        self.assertIn("relocation", asset.reason)
        plans = plan_targeted_save(self.stage, baseline, deltas, self.profile)
        samples = next(plan for plan in plans if plan.delta.spec_path == "/Robot.physics:mass")
        self.assertEqual(samples.status, "ready", samples.reason)

    def test_time_sample_offset_difference_is_explicitly_unavailable(self) -> None:
        """Do not copy raw sample times through a reference with a different time map."""
        self._make_asset()
        robot = self.stage.GetPrimAtPath("/Robot")
        robot.GetReferences().ClearReferences()
        robot.GetReferences().AddReference("base.usda")
        robot.GetReferences().AddReference("payloads/Physics/physx.usda", layerOffset=Sdf.LayerOffset(10.0, 2.0))
        self.stage.GetRootLayer().GetAttributeAtPath("/Robot.physics:mass").ClearInfo("default")
        self.stage.GetRootLayer().Save()
        baseline = AuthoringBaseline.capture(self.stage)
        robot.GetAttribute("physics:mass").Set(3.0, Usd.TimeCode(1.0))
        plans = plan_targeted_save(self.stage, baseline, collect_authored_deltas(self.stage, baseline), self.profile)
        samples = next(plan for plan in plans if plan.delta.field == "attributeSpec")
        self.assertEqual(samples.status, "unresolved")
        self.assertIn("time offsets", samples.reason)

    def test_sublayer_offset_difference_is_explicitly_unavailable(self) -> None:
        """The sample guard includes a destination sublayer's time map."""
        from isaacsim.asset.transformer.authoring.targeted_save import _time_mapping_reason

        with tempfile.TemporaryDirectory() as folder:
            root = Sdf.Layer.CreateNew(str(Path(folder) / "root.usda"))
            sub = Sdf.Layer.CreateNew(str(Path(folder) / "sub.usda"))
            Sdf.CreatePrimInLayer(root, "/Robot")
            Sdf.CreatePrimInLayer(sub, "/Robot")
            root.defaultPrim = "Robot"
            root.subLayerPaths.append("./sub.usda")
            root.subLayerOffsets[0] = Sdf.LayerOffset(10.0, 2.0)
            sub.Save()
            root.Save()
            stage = Usd.Stage.Open(root.identifier)
            reason = _time_mapping_reason(stage.GetPrimAtPath("/Robot"), root, sub)
            self.assertIn("different composition time offsets", reason)

    def test_prim_metadata_saves_to_base_without_attribute_metadata(self) -> None:
        """Prim metadata stays selectable while attribute-only metadata stays local."""
        self._make_asset()
        base = Sdf.Layer.FindOrOpen(str(self.root / "base.usda"))
        base.GetPrimAtPath("/Robot").customData = {"nested": {"keep": "existing"}}
        base.GetPrimAtPath("/Robot").SetInfo("assetInfo", {"nested": {"keep": "asset"}})
        base.Save()
        baseline = AuthoringBaseline.capture(self.stage)
        robot = self.stage.GetPrimAtPath("/Robot")
        robot.SetCustomDataByKey("nested", {"review": "approved"})
        robot.SetAssetInfoByKey("nested", {"review": "asset approved"})
        robot.GetAttribute("physics:mass").SetDocumentation("measured mass")
        deltas = collect_authored_deltas(self.stage, baseline)
        selected = [delta for delta in deltas if delta.field in {"customData", "assetInfo"}]
        self.assertEqual(len(selected), 2)
        self.assertFalse(any(delta.spec_path == "/Robot.physics:mass" for delta in deltas))
        self.assertTrue(all(delta.status == "candidate" for delta in selected))
        plans = plan_targeted_save(self.stage, baseline, deltas, self.profile)
        chosen = [plan for plan in plans if plan.delta.id in {delta.id for delta in selected}]
        self.assertEqual(len(chosen), 2)
        self.assertTrue(all(plan.status == "ready" for plan in chosen))
        self.assertEqual(
            {plan.delta.field: plan.route.status for plan in chosen},
            {"customData": "base", "assetInfo": "base"},
        )
        previews = {
            plan.delta.field: preview_targeted_save_plan(self.stage, baseline, plan).destination_proposed_text
            for plan in chosen
        }
        reviewed = validate_targeted_save(self.stage, baseline, plans, [delta.id for delta in selected])
        self.assertEqual(commit_targeted_save(self.stage, reviewed).failed, ())
        base_disk = Sdf.Layer.OpenAsAnonymous(str(self.root / "base.usda"))
        self.assertEqual(
            dict(base_disk.GetPrimAtPath("/Robot").customData), {"nested": {"keep": "existing", "review": "approved"}}
        )
        self.assertEqual(
            base_disk.GetPrimAtPath("/Robot").GetInfo("assetInfo"),
            {"nested": {"keep": "asset", "review": "asset approved"}},
        )
        self.assertEqual(previews["customData"], repr(base_disk.GetPrimAtPath("/Robot").GetInfo("customData")))
        self.assertEqual(previews["assetInfo"], repr(base_disk.GetPrimAtPath("/Robot").GetInfo("assetInfo")))
        shared_disk = Sdf.Layer.OpenAsAnonymous(str(self.destination_path))
        self.assertFalse(shared_disk.GetAttributeAtPath("/Robot.physics:mass").HasInfo("documentation"))
        source_disk = Sdf.Layer.OpenAsAnonymous(str(self.source_path))
        self.assertFalse(source_disk.GetPrimAtPath("/Robot").HasInfo("customData"))
        self.assertFalse(source_disk.GetPrimAtPath("/Robot").HasInfo("assetInfo"))
        self.assertFalse(source_disk.GetAttributeAtPath("/Robot.physics:mass").HasInfo("documentation"))
        self.assertEqual(
            self.stage.GetRootLayer().GetAttributeAtPath("/Robot.physics:mass").GetInfo("documentation"),
            "measured mass",
        )

    def test_nested_dictionary_key_removal_remains_explicitly_unavailable(self) -> None:
        """A merged field cannot silently retain a key deleted from the source."""
        self._make_asset()
        source_prim = self.stage.GetRootLayer().GetPrimAtPath("/Robot")
        source_prim.SetInfo("customData", {"nested": {"keep": "yes", "remove": "old"}})
        self.stage.GetRootLayer().Save()
        baseline = AuthoringBaseline.capture(self.stage)
        source_prim.SetInfo("customData", {"nested": {"keep": "yes"}})
        metadata = next(delta for delta in collect_authored_deltas(self.stage, baseline) if delta.field == "customData")
        self.assertEqual(metadata.status, "unsupported")
        self.assertIn("Dictionary key deletion", metadata.reason)

    def test_schema_attribute_declaration_replaces_generator_custom_flag(self) -> None:
        """A MassAPI source declaration updates a compatible generator attribute."""
        self._make_asset()
        destination_attribute = self.shared.GetAttributeAtPath("/Robot.physics:mass")
        destination_attribute.SetInfo("variability", Sdf.VariabilityUniform)
        self.shared.Save()
        base = Usd.Stage.Open(str(self.root / "base.usda"))
        UsdPhysics.MassAPI.Apply(base.GetPrimAtPath("/Robot"))
        base.GetRootLayer().Save()
        source_layer = self.stage.GetRootLayer()
        del source_layer.GetPrimAtPath("/Robot").properties["physics:mass"]
        source_layer.Save()
        baseline = AuthoringBaseline.capture(self.stage)
        mass = self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass")
        mass.Set(4.0)
        mass.SetDisplayName("Friendly mass")
        authored = source_layer.GetAttributeAtPath("/Robot.physics:mass")
        self.assertFalse(authored.custom)
        self.assertEqual(authored.variability, Sdf.VariabilityVarying)
        deltas = collect_authored_deltas(self.stage, baseline)
        plan = next(
            plan
            for plan in plan_targeted_save(self.stage, baseline, deltas, self.profile)
            if plan.delta.field == "attributeSpec"
        )
        self.assertEqual(plan.status, "ready", plan.reason)
        preview = preview_targeted_save_plan(self.stage, baseline, plan)
        self.assertIn("('custom', 'False')", preview.destination_proposed_text)
        self.assertIn("('variability', 'Sdf.VariabilityVarying')", preview.destination_proposed_text)
        reviewed = validate_targeted_save(self.stage, baseline, [plan], [plan.delta.id])
        self.assertEqual(commit_targeted_save(self.stage, reviewed).failed, ())
        destination = Sdf.Layer.OpenAsAnonymous(str(self.destination_path))
        saved = destination.GetAttributeAtPath("/Robot.physics:mass")
        self.assertEqual(
            (saved.default, saved.displayName, saved.custom, saved.variability),
            (4.0, "Friendly mass", False, Sdf.VariabilityVarying),
        )
        self.assertEqual(preview.destination_proposed_text, _attribute_spec_text(destination, "/Robot.physics:mass"))

    def test_metadata_only_attribute_edit_is_absent_from_review(self) -> None:
        """Display metadata alone remains local and cannot alter a destination."""
        self._make_asset()
        source = self.stage.GetRootLayer().GetAttributeAtPath("/Robot.physics:mass")
        source.ClearInfo("default")
        self.stage.GetRootLayer().Save()
        baseline = AuthoringBaseline.capture(self.stage)
        self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").SetDisplayName("Measured mass")
        deltas = collect_authored_deltas(self.stage, baseline)
        self.assertFalse(any(delta.spec_path == "/Robot.physics:mass" for delta in deltas))
        self.assertFalse(
            any(
                plan.delta.spec_path == "/Robot.physics:mass"
                for plan in plan_targeted_save(self.stage, baseline, deltas, self.profile)
            )
        )
        destination = Sdf.Layer.OpenAsAnonymous(str(self.destination_path))
        authored = destination.GetAttributeAtPath("/Robot.physics:mass")
        self.assertEqual((authored.default, authored.displayName), (0.5, ""))
        self.assertEqual(source.displayName, "Measured mass")

    def test_value_sample_and_metadata_move_as_one_attribute_unit(self) -> None:
        """Default, samples, and display metadata share one destination decision."""
        self._make_asset()
        baseline = AuthoringBaseline.capture(self.stage)
        mass = self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass")
        mass.Set(2.0)
        mass.Set(3.0, Usd.TimeCode(1.0))
        mass.SetDisplayName("Mass")
        deltas = collect_authored_deltas(self.stage, baseline)
        unit = [delta for delta in deltas if delta.spec_path == "/Robot.physics:mass"]
        self.assertEqual([(delta.field, delta.status) for delta in unit], [("attributeSpec", "candidate")])
        plan = next(
            plan
            for plan in plan_targeted_save(self.stage, baseline, deltas, self.profile)
            if plan.delta.id == unit[0].id
        )
        self.assertEqual(plan.status, "ready", plan.reason)
        preview = preview_targeted_save_plan(self.stage, baseline, plan)
        self.assertEqual(
            (preview.destination_primary_current_text, preview.destination_primary_proposed_text), ("0.5", "2.0")
        )
        self.assertTrue(preview.destination_primary_default_changed)
        reviewed = validate_targeted_save(self.stage, baseline, [plan], [unit[0].id])
        self.assertEqual(commit_targeted_save(self.stage, reviewed).failed, ())
        destination = Sdf.Layer.OpenAsAnonymous(str(self.destination_path))
        authored = destination.GetAttributeAtPath("/Robot.physics:mass")
        self.assertEqual(
            (authored.default, authored.GetInfo("timeSamples"), authored.displayName), (2.0, {1.0: 3.0}, "Mass")
        )
        self.assertEqual(preview.destination_proposed_text, _attribute_spec_text(destination, "/Robot.physics:mass"))

    def test_registered_path_free_attribute_metadata_moves_together(self) -> None:
        """Allowed tokens and color space are kept in one safe authored spec."""
        self._make_asset()
        baseline = AuthoringBaseline.capture(self.stage)
        self.stage.GetPrimAtPath("/Robot").CreateAttribute("custom:mode", Sdf.ValueTypeNames.Token, custom=True)
        authored = self.stage.GetRootLayer().GetAttributeAtPath("/Robot.custom:mode")
        authored.default = "walk"
        authored.SetInfo("allowedTokens", ["walk", "stop"])
        authored.SetInfo("colorSpace", "lin_rec709")
        deltas = collect_authored_deltas(self.stage, baseline)
        unit = [delta for delta in deltas if delta.spec_path == "/Robot.custom:mode"]
        self.assertEqual([(delta.field, delta.status) for delta in unit], [("attributeSpec", "candidate")])
        plan = next(
            plan
            for plan in plan_targeted_save(self.stage, baseline, deltas, self.profile)
            if plan.delta.id == unit[0].id
        )
        self.assertEqual((plan.status, plan.route.status), ("ready", "base"), plan.reason)
        reviewed = validate_targeted_save(self.stage, baseline, [plan], [unit[0].id])
        self.assertEqual(commit_targeted_save(self.stage, reviewed).failed, ())
        disk_base = Sdf.Layer.OpenAsAnonymous(str(self.root / "base.usda"))
        saved = disk_base.GetAttributeAtPath("/Robot.custom:mode")
        self.assertEqual(tuple(saved.GetInfo("allowedTokens")), ("walk", "stop"))
        self.assertEqual(saved.GetInfo("colorSpace"), "lin_rec709")
        self.assertEqual(saved.default, "walk")

    def test_attribute_metadata_change_after_review_rejects_stale_save(self) -> None:
        """A late display-name edit cannot enter a previously reviewed image."""
        self._make_asset()
        baseline = AuthoringBaseline.capture(self.stage)
        mass = self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass")
        mass.Set(2.0)
        mass.SetDisplayName("First")
        deltas = collect_authored_deltas(self.stage, baseline)
        plan = next(
            plan
            for plan in plan_targeted_save(self.stage, baseline, deltas, self.profile)
            if plan.delta.field == "attributeSpec"
        )
        reviewed = validate_targeted_save(self.stage, baseline, [plan], [plan.delta.id])
        mass.SetDisplayName("Second")
        with self.assertRaises(SaveConflictError):
            commit_targeted_save(self.stage, reviewed)
        self.assertNotIn("Second", self.destination_path.read_text())

    def test_connected_attribute_unit_is_unavailable(self) -> None:
        """Connection targets cannot be silently dropped from a whole attribute."""
        self._make_asset()
        baseline = AuthoringBaseline.capture(self.stage)
        mass = self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass")
        mass.AddConnection("/Robot.physics:mass")
        mass.SetDisplayName("Connected mass")
        delta = next(
            delta for delta in collect_authored_deltas(self.stage, baseline) if delta.spec_path == "/Robot.physics:mass"
        )
        self.assertEqual((delta.field, delta.status), ("attributeSpec", "unsupported"))
        self.assertIn("connectionPaths", delta.reason)

    def test_deferred_time_samples_and_value_block_route_to_base(self) -> None:
        """Sample map and value block are independently selectable base opinions."""
        for mode in ("samples", "block"):
            with self.subTest(mode=mode):
                folder = tempfile.TemporaryDirectory()
                self.addCleanup(folder.cleanup)
                self.root = Path(folder.name)
                self._make_asset()
                if mode == "samples":
                    self.stage.GetRootLayer().GetAttributeAtPath("/Robot.physics:mass").ClearInfo("default")
                    self.stage.GetRootLayer().Save()
                baseline = AuthoringBaseline.capture(self.stage)
                mass = self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass")
                if mode == "samples":
                    mass.Set(3.0, Usd.TimeCode(1.0))
                    field = "attributeSpec"
                else:
                    mass.Block()
                    field = "attributeSpec"
                deltas = collect_authored_deltas(self.stage, baseline)
                candidate = next(
                    delta for delta in deltas if delta.field == field and delta.spec_path == "/Robot.physics:mass"
                )
                self.assertEqual(candidate.status, "candidate", candidate.reason)
                plan = next(
                    plan
                    for plan in plan_targeted_save(self.stage, baseline, deltas, self.profile)
                    if plan.delta.id == candidate.id
                )
                self.assertEqual((plan.status, plan.route.status), ("ready", "routed"), plan.reason)
                reviewed = validate_targeted_save(self.stage, baseline, [plan], [candidate.id])
                self.assertEqual(commit_targeted_save(self.stage, reviewed).failed, ())
                destination_disk = Sdf.Layer.OpenAsAnonymous(str(self.destination_path))
                authored = destination_disk.GetAttributeAtPath("/Robot.physics:mass")
                if mode == "samples":
                    self.assertEqual(authored.GetInfo("timeSamples"), {1.0: 3.0})
                else:
                    self.assertIsInstance(authored.default, Sdf.ValueBlock)

    def test_direct_base_edit_can_move_to_interface(self) -> None:
        """An existing base-layer field can be explicitly moved to the asset root."""
        self._make_asset()
        base = Sdf.Layer.FindOrOpen(str(self.root / "base.usda"))
        prim = Sdf.CreatePrimInLayer(base, "/Robot")
        attribute = Sdf.AttributeSpec(prim, "custom:tag", Sdf.ValueTypeNames.String, Sdf.VariabilityVarying, True)
        attribute.default = "before"
        base.Save()
        baseline = AuthoringBaseline.capture(self.stage)
        attribute.default = "after"
        deltas = collect_authored_deltas(self.stage, baseline)
        plans = plan_targeted_save(self.stage, baseline, deltas, self.profile)
        candidate = next(
            plan for plan in plans if plan.delta.field == "attributeSpec" and plan.property_name == "custom:tag"
        )
        self.assertEqual((candidate.status, candidate.route.status), ("ready", "direct"), candidate.reason)
        reviewed = validate_targeted_save(
            self.stage,
            baseline,
            plans,
            [candidate.delta.id],
            overrides={candidate.delta.id: str(self.source_path)},
        )
        self.assertEqual(commit_targeted_save(self.stage, reviewed).failed, ())
        source_disk = Sdf.Layer.OpenAsAnonymous(str(self.source_path))
        base_disk = Sdf.Layer.OpenAsAnonymous(str(self.root / "base.usda"))
        self.assertEqual(source_disk.GetAttributeAtPath("/Robot.custom:tag").default, "after")
        self.assertIsNone(base_disk.GetAttributeAtPath("/Robot.custom:tag"))

    def test_unmatched_property_defaults_to_base_layer(self) -> None:
        """A new attribute with no matching rule proposes and persists in base.usda."""
        self._make_asset()
        robot = self.stage.GetPrimAtPath("/Robot")
        baseline = AuthoringBaseline.capture(self.stage)
        robot.CreateAttribute("custom:note", Sdf.ValueTypeNames.String, custom=True).Set("after")
        deltas = collect_authored_deltas(self.stage, baseline)
        plans = plan_targeted_save(self.stage, baseline, deltas, self.profile)
        candidate = next(
            plan for plan in plans if plan.property_name == "custom:note" and plan.delta.field == "attributeSpec"
        )
        self.assertEqual((candidate.status, candidate.route.status), ("ready", "base"), candidate.reason)
        self.assertEqual(candidate.target_layer_identifier, (self.root / "base.usda").as_posix())
        reviewed = validate_targeted_save(self.stage, baseline, plans, [candidate.delta.id])
        self.assertEqual(commit_targeted_save(self.stage, reviewed).failed, ())
        base_disk = Sdf.Layer.OpenAsAnonymous(str(self.root / "base.usda"))
        self.assertEqual(base_disk.GetAttributeAtPath("/Robot.custom:note").default, "after")
        source_disk = Sdf.Layer.OpenAsAnonymous(str(self.source_path))
        self.assertIsNone(source_disk.GetAttributeAtPath("/Robot.custom:note"))

    def test_binary_source_and_destination_round_trip(self) -> None:
        """Persist selected edits into crate files and reopen both without USDA corruption."""
        self._make_asset(".usdc", ".usdc")
        baseline = AuthoringBaseline.capture(self.stage)
        reviewed = self._review(baseline)
        result = commit_targeted_save(self.stage, reviewed)
        self.assertEqual(result.failed, ())
        self.assertTrue(self.source_path.read_bytes().startswith(b"PXR-USDC"))
        self.assertTrue(self.destination_path.read_bytes().startswith(b"PXR-USDC"))
        reopened = Usd.Stage.Open(str(self.source_path))
        self.assertEqual(reopened.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Get(), 2.0)
        self.assertIsNone(reopened.GetRootLayer().GetAttributeAtPath("/Robot.physics:mass"))

    def test_deferred_destination_edit_stays_live_and_out_of_disk_image(self) -> None:
        """Saving one routed value must not serialize a second dirty field in that destination."""
        self._make_asset()
        baseline = AuthoringBaseline.capture(self.stage)
        self.shared.GetPrimAtPath("/Robot").customData["pending"] = "later"
        reviewed = self._review(baseline)
        result = commit_targeted_save(self.stage, reviewed)
        self.assertEqual(result.failed, ())
        self.assertEqual(self.shared.GetPrimAtPath("/Robot").customData["pending"], "later")
        self.assertNotIn("pending", self.destination_path.read_text())
        self.assertTrue(
            any(delta.field == "customData" for delta in collect_authored_deltas(self.stage, result.checkpoint))
        )

    def test_commit_and_retry_recheck_host_permissions(self) -> None:
        """A denied destination pauses save; granting permission allows a safe retry."""
        self._make_asset()
        baseline = AuthoringBaseline.capture(self.stage)
        allowed = {self.source_path.name: True, self.destination_path.name: True}
        reviewed = self._review(baseline)
        reviewed = validate_targeted_save(
            self.stage,
            baseline,
            plan_targeted_save(
                self.stage,
                baseline,
                collect_authored_deltas(self.stage, baseline),
                self.profile,
            ),
            [reviewed.selected[0].delta.id],
            can_save=lambda layer: allowed[Path(layer.realPath).name],
        )
        original_destination = self.destination_path.read_bytes()
        allowed[self.destination_path.name] = False
        partial = commit_targeted_save(self.stage, reviewed)
        self.assertIn(self.destination_path.as_posix(), partial.failed)
        self.assertEqual(self.destination_path.read_bytes(), original_destination)
        allowed[self.destination_path.name] = True
        finished = retry_targeted_save(partial.recovery)
        self.assertEqual(finished.failed, ())
        self.assertIsNotNone(finished.checkpoint)

    def test_retry_rechecks_cleanup_permission_after_destination_saved(self) -> None:
        """A cleanup lock retains source opinion until a later authorized retry."""
        self._make_asset()
        baseline = AuthoringBaseline.capture(self.stage)
        allowed = {self.source_path.name: True, self.destination_path.name: True}
        reviewed = self._review(baseline)
        reviewed = validate_targeted_save(
            self.stage,
            baseline,
            plan_targeted_save(
                self.stage,
                baseline,
                collect_authored_deltas(self.stage, baseline),
                self.profile,
            ),
            [reviewed.selected[0].delta.id],
            can_save=lambda layer: allowed[Path(layer.realPath).name],
        )
        calls = 0

        def lock_after_destination(path: Path, payload: bytes) -> None:
            nonlocal calls
            calls += 1
            path.write_bytes(payload)
            if calls == 1:
                allowed[self.source_path.name] = False

        partial = commit_targeted_save(self.stage, reviewed, write_file=lock_after_destination)
        self.assertEqual(partial.persisted, (self.shared.identifier,))
        self.assertIn(self.stage.GetRootLayer().identifier, partial.failed)
        self.assertIsNotNone(self.stage.GetRootLayer().GetAttributeAtPath("/Robot.physics:mass").default)
        still_locked = retry_targeted_save(partial.recovery)
        self.assertIn(self.stage.GetRootLayer().identifier, still_locked.failed)
        allowed[self.source_path.name] = True
        finished = retry_targeted_save(still_locked.recovery)
        self.assertEqual(finished.failed, ())

    def test_shared_source_occurrences_remain_unresolved(self) -> None:
        """One source seen through two references cannot be routed to one site silently."""
        self._make_asset()
        scene = Usd.Stage.CreateInMemory("shared-occurrences.usda")
        for name in ("A", "B"):
            scene.DefinePrim(f"/World/{name}", "Xform").GetReferences().AddReference(str(self.source_path))
        baseline = AuthoringBaseline.capture(scene)
        self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(2.0)
        deltas = collect_authored_deltas(scene, baseline)
        plans = plan_targeted_save(scene, baseline, deltas, self.profile)
        mass = next(plan for plan in plans if plan.delta.spec_path == "/Robot.physics:mass")
        self.assertEqual(mass.status, "unresolved")
        with self.assertRaises(SaveConflictError):
            validate_targeted_save(scene, baseline, plans, [mass.delta.id])

    def test_override_to_interface_or_base_persists_exact_selected_opinion(self) -> None:
        """A reviewed source default may stay in the interface or move into base."""
        for target_name in ("asset.usda", "base.usda"):
            with self.subTest(target=target_name):
                folder = tempfile.TemporaryDirectory()
                self.addCleanup(folder.cleanup)
                self.root = Path(folder.name)
                self._make_asset()
                baseline = AuthoringBaseline.capture(self.stage)
                reviewed = self._review(baseline)
                plans = plan_targeted_save(
                    self.stage, baseline, collect_authored_deltas(self.stage, baseline), self.profile
                )
                target = str(self.root / target_name)
                selected = reviewed.selected[0].delta.id
                override = validate_targeted_save(self.stage, baseline, plans, [selected], overrides={selected: target})
                self.assertEqual(override.selected[0].target_layer_identifier, Sdf.Layer.Find(target).identifier)
                self.assertEqual(commit_targeted_save(self.stage, override).failed, ())
                reopened = Usd.Stage.Open(str(self.source_path))
                self.assertEqual(reopened.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Get(), 2.0)
                source_disk = Sdf.Layer.OpenAsAnonymous(str(self.source_path))
                source = source_disk.GetAttributeAtPath("/Robot.physics:mass")
                if target_name == "asset.usda":
                    self.assertEqual(source.default, 2.0)
                else:
                    self.assertIsNone(source)

    def test_root_variant_layer_remains_exact_source_override(self) -> None:
        """A selected variant in the interface does not hide its root authored site."""
        self._make_asset()
        robot = self.stage.GetPrimAtPath("/Robot")
        variants = robot.GetVariantSets().AddVariantSet("Appearance")
        variants.AddVariant("Painted")
        variants.SetVariantSelection("Painted")
        with variants.GetVariantEditContext():
            self.stage.DefinePrim("/Robot/PaintedPart", "Xform")
        self.stage.GetRootLayer().Save()
        baseline = AuthoringBaseline.capture(self.stage)
        robot.GetAttribute("physics:mass").Set(2.0)
        deltas = collect_authored_deltas(self.stage, baseline)
        plans = plan_targeted_save(self.stage, baseline, deltas, self.profile)
        mass = next(plan for plan in plans if plan.delta.spec_path == "/Robot.physics:mass")
        self.assertEqual(mass.status, "ready", mass.reason)
        reviewed = validate_targeted_save(
            self.stage, baseline, plans, [mass.delta.id], overrides={mass.delta.id: str(self.source_path)}
        )
        self.assertEqual(reviewed.selected[0].target_spec_path, "/Robot.physics:mass")
        self.assertEqual(commit_targeted_save(self.stage, reviewed).failed, ())

    def test_multiple_selected_fields_on_one_property_have_distinct_previews(self) -> None:
        """Default and documentation can be reviewed together at one exact site."""
        self._make_asset()
        baseline = AuthoringBaseline.capture(self.stage)
        mass = self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass")
        mass.Set(2.0)
        mass.SetDocumentation("reviewed")
        deltas = collect_authored_deltas(self.stage, baseline)
        plans = plan_targeted_save(self.stage, baseline, deltas, self.profile)
        chosen = tuple(
            plan for plan in plans if plan.delta.spec_path == "/Robot.physics:mass" and plan.status == "ready"
        )
        self.assertEqual({plan.delta.field for plan in chosen}, {"attributeSpec"})
        overrides = {plan.delta.id: str(self.source_path) for plan in chosen}
        for plan in chosen:
            preview = preview_targeted_save_plan(self.stage, baseline, plan, selected_plans=chosen, overrides=overrides)
            self.assertEqual(preview.status, "ready", preview.reason)
            self.assertNotIn("Multiple selected fields", preview.reason)
        reviewed = validate_targeted_save(self.stage, baseline, plans, list(overrides), overrides=overrides)
        self.assertEqual(commit_targeted_save(self.stage, reviewed).failed, ())
        source_layer = Sdf.Layer.OpenAsAnonymous(str(self.source_path))
        source = source_layer.GetAttributeAtPath("/Robot.physics:mass")
        self.assertEqual((source.default, source.GetInfo("documentation")), (2.0, "reviewed"))

    def test_existing_file_mode_deny_is_respected_at_commit(self) -> None:
        """Do not replace a protected file merely because its directory is writable."""
        self._make_asset()
        baseline = AuthoringBaseline.capture(self.stage)
        reviewed = self._review(baseline)
        destination_before = self.destination_path.read_bytes()
        self.destination_path.chmod(0o444)
        self.addCleanup(lambda: (self.destination_path.chmod(0o644) if self.destination_path.exists() else None))
        result = commit_targeted_save(self.stage, reviewed)
        self.assertIn(self.shared.identifier, result.failed)
        self.assertEqual(self.destination_path.read_bytes(), destination_before)

    def test_existing_api_listops_survive_required_schema_dependency(self) -> None:
        """Adding MassAPI must retain unrelated positive, delete and order entries."""
        self._make_asset()
        prim = self.shared.GetPrimAtPath("/Robot")
        existing = Sdf.TokenListOp.Create(
            prependedItems=["PhysicsCollisionAPI"],
            appendedItems=["PhysicsRigidBodyAPI"],
            deletedItems=["PhysicsMaterialAPI"],
        )
        existing.orderedItems = ["PhysicsCollisionAPI", "PhysicsRigidBodyAPI"]
        prim.SetInfo("apiSchemas", existing)
        self.shared.Save()
        robot = self.stage.GetPrimAtPath("/Robot")
        UsdPhysics.MassAPI.Apply(robot)
        self.stage.GetRootLayer().Save()
        self.profile.rules[0].type = "test.SchemaRoutingRule"
        self.profile.rules[0].params = {"stage_name": self.destination_path.name, "schemas": ["PhysicsMassAPI"]}
        baseline = AuthoringBaseline.capture(self.stage)
        robot.GetAttribute("physics:mass").Set(2.0)
        reviewed = self._review(baseline)
        result = commit_targeted_save(self.stage, reviewed)
        self.assertEqual(result.failed, ())
        disk = Sdf.Layer.OpenAsAnonymous(str(self.destination_path))
        schemas = disk.GetPrimAtPath("/Robot").GetInfo("apiSchemas")
        self.assertIn("PhysicsMassAPI", schemas.prependedItems)
        self.assertIn("PhysicsCollisionAPI", schemas.prependedItems)
        self.assertIn("PhysicsRigidBodyAPI", schemas.appendedItems)
        self.assertIn("PhysicsMaterialAPI", schemas.deletedItems)
        self.assertEqual(tuple(schemas.orderedItems), ("PhysicsCollisionAPI", "PhysicsRigidBodyAPI"))

    def test_relationship_prepend_keeps_existing_destination_targets(self) -> None:
        """Moving one source prepend must retain an unrelated destination prepend."""
        self._make_asset()
        self.profile.rules[0].params = {"stage_name": self.destination_path.name, "properties": ["links"]}
        destination = Sdf.RelationshipSpec(self.shared.GetPrimAtPath("/Robot"), "links")
        destination.targetPathList.prependedItems = [Sdf.Path("/Robot/A")]
        self.shared.Save()
        baseline = AuthoringBaseline.capture(self.stage)
        source = self.stage.GetPrimAtPath("/Robot").CreateRelationship("links")
        source_spec = self.stage.GetRootLayer().GetRelationshipAtPath("/Robot.links")
        source_spec.targetPathList.prependedItems = [Sdf.Path("/Robot/B")]
        deltas = collect_authored_deltas(self.stage, baseline)
        plans = plan_targeted_save(self.stage, baseline, deltas, self.profile)
        candidate = next(plan for plan in plans if plan.property_name == "links" and plan.delta.field == "targetPaths")
        self.assertEqual(candidate.status, "ready", candidate.reason)
        reviewed = validate_targeted_save(self.stage, baseline, plans, [candidate.delta.id])
        result = commit_targeted_save(self.stage, reviewed)
        self.assertEqual(result.failed, ())
        disk = Sdf.Layer.OpenAsAnonymous(str(self.destination_path))
        targets = disk.GetRelationshipAtPath("/Robot.links").targetPathList.prependedItems
        self.assertEqual(tuple(map(str, targets)), ("/Robot/B", "/Robot/A"))
        source_disk = Sdf.Layer.OpenAsAnonymous(str(self.source_path))
        cleaned = source_disk.GetRelationshipAtPath("/Robot.links")
        self.assertTrue(cleaned is None or not cleaned.HasInfo("targetPaths"))
        self.assertEqual(tuple(map(str, source.GetTargets())), ("/Robot/B", "/Robot/A"))

    def test_relationship_delete_and_order_preserve_composed_targets(self) -> None:
        """Selected source delete/order edits retain destination list semantics."""
        self._make_asset()
        self.profile.rules[0].params = {"stage_name": self.destination_path.name, "properties": ["links"]}
        destination = Sdf.RelationshipSpec(self.shared.GetPrimAtPath("/Robot"), "links")
        destination.targetPathList.prependedItems = [Sdf.Path("/Robot/A"), Sdf.Path("/Robot/B")]
        self.shared.Save()
        baseline = AuthoringBaseline.capture(self.stage)
        self.stage.GetPrimAtPath("/Robot").CreateRelationship("links")
        source = self.stage.GetRootLayer().GetRelationshipAtPath("/Robot.links")
        source.targetPathList.deletedItems = [Sdf.Path("/Robot/A")]
        source.targetPathList.orderedItems = [Sdf.Path("/Robot/B")]
        before = tuple(map(str, self.stage.GetPrimAtPath("/Robot").GetRelationship("links").GetTargets()))
        self.assertEqual(before, ("/Robot/B",))
        deltas = collect_authored_deltas(self.stage, baseline)
        plans = plan_targeted_save(self.stage, baseline, deltas, self.profile)
        candidate = next(plan for plan in plans if plan.property_name == "links" and plan.delta.field == "targetPaths")
        reviewed = validate_targeted_save(self.stage, baseline, plans, [candidate.delta.id])
        self.assertEqual(commit_targeted_save(self.stage, reviewed).failed, ())
        reopened = Usd.Stage.Open(str(self.source_path))
        self.assertEqual(
            tuple(map(str, reopened.GetPrimAtPath("/Robot").GetRelationship("links").GetTargets())), before
        )

    def test_relationship_targets_map_from_scene_occurrence_to_asset(self) -> None:
        """Map scene /World/Arm targets into the referenced /Robot asset namespace."""
        self._make_asset()
        self.profile.rules[0].params = {"stage_name": self.destination_path.name, "properties": ["links"]}
        base = Sdf.Layer.FindOrOpen(str(self.root / "base.usda"))
        Sdf.CreatePrimInLayer(base, "/Robot/Body")
        base.Save()
        scene_path = self.root / "scene.usda"
        scene = Usd.Stage.CreateNew(str(scene_path))
        arm = scene.DefinePrim("/World/Arm", "Xform")
        arm.GetReferences().AddReference(str(self.source_path))
        scene.GetRootLayer().Save()
        baseline = AuthoringBaseline.capture(scene)
        arm.CreateRelationship("links").SetTargets(["/World/Arm/Body"])
        deltas = collect_authored_deltas(scene, baseline)
        plans = plan_targeted_save(scene, baseline, deltas, self.profile)
        candidate = next(plan for plan in plans if plan.property_name == "links" and plan.delta.field == "targetPaths")
        self.assertEqual(candidate.status, "ready", candidate.reason)
        reviewed = validate_targeted_save(scene, baseline, plans, [candidate.delta.id])
        self.assertEqual(commit_targeted_save(scene, reviewed).failed, ())
        disk = Sdf.Layer.OpenAsAnonymous(str(self.destination_path))
        target = disk.GetRelationshipAtPath("/Robot.links")
        self.assertEqual(tuple(map(str, target.targetPathList.explicitItems)), ("/Robot/Body",))
        cleaned = Sdf.Layer.OpenAsAnonymous(str(scene_path)).GetRelationshipAtPath("/World/Arm.links")
        self.assertTrue(cleaned is None or not cleaned.HasInfo("targetPaths"))

    def test_relative_relationship_target_is_preserved_or_rejected(self) -> None:
        """A relative source target cannot silently change meaning in the destination."""
        self._make_asset()
        self.profile.rules[0].params = {"stage_name": self.destination_path.name, "properties": ["links"]}
        baseline = AuthoringBaseline.capture(self.stage)
        self.stage.GetPrimAtPath("/Robot").CreateRelationship("links")
        relation = self.stage.GetRootLayer().GetRelationshipAtPath("/Robot.links")
        relation.targetPathList.explicitItems = [Sdf.Path("Body")]
        deltas = collect_authored_deltas(self.stage, baseline)
        plans = plan_targeted_save(self.stage, baseline, deltas, self.profile)
        candidate = next(plan for plan in plans if plan.property_name == "links" and plan.delta.field == "targetPaths")
        before_source = self.source_path.read_bytes()
        before_destination = self.destination_path.read_bytes()
        try:
            reviewed = validate_targeted_save(self.stage, baseline, plans, [candidate.delta.id])
        except SaveConflictError:
            self.assertEqual(self.source_path.read_bytes(), before_source)
            self.assertEqual(self.destination_path.read_bytes(), before_destination)
            return
        result = commit_targeted_save(self.stage, reviewed)
        self.assertEqual(result.failed, ())
        disk = Sdf.Layer.OpenAsAnonymous(str(self.destination_path))
        target = disk.GetRelationshipAtPath("/Robot.links")
        self.assertEqual(tuple(map(str, target.targetPathList.explicitItems)), ("/Robot/Body",))

    def test_profile_route_can_be_explicitly_overridden_to_shared_layer(self) -> None:
        """An explicit mapped destination may supersede a profile's engine choice."""
        self._make_asset()
        robot = self.stage.GetPrimAtPath("/Robot")
        robot.CreateAttribute("physxRigidBody:solverPositionIterationCount", Sdf.ValueTypeNames.Int, custom=True).Set(8)
        self.stage.GetRootLayer().Save()
        self.profile.rules[0].params = {"stage_name": "physx.usda", "properties": ["physx.*"]}
        baseline = AuthoringBaseline.capture(self.stage)
        robot.GetAttribute("physxRigidBody:solverPositionIterationCount").Set(9)
        deltas = collect_authored_deltas(self.stage, baseline)
        plans = plan_targeted_save(self.stage, baseline, deltas, self.profile)
        candidate = next(plan for plan in plans if plan.property_name == "physxRigidBody:solverPositionIterationCount")
        self.assertEqual(candidate.status, "ready", candidate.reason)
        reviewed = validate_targeted_save(
            self.stage,
            baseline,
            plans,
            [candidate.delta.id],
            overrides={candidate.delta.id: str(self.destination_path)},
        )
        self.assertEqual(reviewed.selected[0].target_layer_identifier, self.shared.identifier)
        self.assertEqual(commit_targeted_save(self.stage, reviewed).failed, ())
        disk = Sdf.Layer.OpenAsAnonymous(str(self.destination_path))
        self.assertEqual(disk.GetAttributeAtPath("/Robot.physxRigidBody:solverPositionIterationCount").default, 9)

    def test_non_oserror_after_durable_write_retains_recovery(self) -> None:
        """A callback RuntimeError after replacement still yields a retry token."""
        self._make_asset()
        reviewed = self._review(AuthoringBaseline.capture(self.stage))
        calls = 0

        def write_then_runtime_error(path: Path, payload: bytes) -> None:
            nonlocal calls
            calls += 1
            path.write_bytes(payload)
            if calls == 1:
                raise RuntimeError("backend reported failure after writing")

        partial = commit_targeted_save(self.stage, reviewed, write_file=write_then_runtime_error)
        self.assertIsNotNone(partial.recovery)
        self.assertEqual(retry_targeted_save(partial.recovery).failed, ())

    def test_runtime_error_after_durable_write_tracks_persisted_layer(self) -> None:
        """A runtime error after replacement still tracks the persisted layer."""
        self._make_asset()
        reviewed = self._review(AuthoringBaseline.capture(self.stage))
        calls = 0

        def write_then_runtime_error(path: Path, payload: bytes) -> None:
            nonlocal calls
            calls += 1
            path.write_bytes(payload)
            if calls == 1:
                raise RuntimeError("backend could not verify durable output")

        partial = commit_targeted_save(self.stage, reviewed, write_file=write_then_runtime_error)
        self.assertEqual(partial.persisted, (self.shared.identifier,))
        self.assertIsNotNone(partial.recovery)
        self.assertEqual(retry_targeted_save(partial.recovery).failed, ())

    def test_runtime_error_on_later_write_retains_prior_recovery(self) -> None:
        """A runtime error on a later layer preserves earlier durable output."""
        self._make_asset()
        reviewed = self._review(AuthoringBaseline.capture(self.stage))
        calls = 0

        def fail_second_write(path: Path, payload: bytes) -> None:
            nonlocal calls
            calls += 1
            if calls == 2:
                raise RuntimeError("backend failed before cleanup write")
            path.write_bytes(payload)

        partial = commit_targeted_save(self.stage, reviewed, write_file=fail_second_write)
        self.assertEqual(partial.persisted, (self.shared.identifier,))
        self.assertEqual(partial.failed, (self.stage.GetRootLayer().identifier,))
        self.assertIsNotNone(partial.recovery)
        self.assertEqual(retry_targeted_save(partial.recovery).failed, ())

    def test_runtime_error_during_live_update_retains_persisted_recovery(self) -> None:
        """A live-update runtime error preserves already persisted layer revisions."""
        self._make_asset()
        reviewed = self._review(AuthoringBaseline.capture(self.stage))

        with patch(
            "isaacsim.asset.transformer.authoring.targeted_save._copy_selected_field",
            side_effect=RuntimeError("live update could not be verified"),
        ):
            partial = commit_targeted_save(self.stage, reviewed)

        self.assertEqual(len(partial.persisted), 2)
        self.assertEqual(partial.failed, ("live-layer-update",))
        self.assertIsNotNone(partial.recovery)
        self.assertEqual(retry_targeted_save(partial.recovery).failed, ())

    def test_missing_cleanup_file_after_destination_retains_recovery(self) -> None:
        """An externally removed cleanup file must not discard persisted output state."""
        self._make_asset()
        reviewed = self._review(AuthoringBaseline.capture(self.stage))
        calls = 0

        def remove_cleanup_after_destination(path: Path, payload: bytes) -> None:
            nonlocal calls
            calls += 1
            path.write_bytes(payload)
            if calls == 1:
                self.source_path.unlink()

        partial = commit_targeted_save(self.stage, reviewed, write_file=remove_cleanup_after_destination)
        self.assertEqual(partial.persisted, (self.shared.identifier,))
        self.assertIn(self.stage.GetRootLayer().identifier, partial.failed)
        self.assertIsNotNone(partial.recovery)
        self.assertFalse(self.source_path.exists())

    def test_write_then_error_has_recoverable_destination(self) -> None:
        """A durable destination write followed by an error must remain retryable."""
        self._make_asset()
        baseline = AuthoringBaseline.capture(self.stage)
        reviewed = self._review(baseline)
        calls = 0

        def write_then_error(path: Path, payload: bytes) -> None:
            nonlocal calls
            calls += 1
            path.write_bytes(payload)
            if calls == 1:
                raise OSError("writer failed after durable replacement")

        partial = commit_targeted_save(self.stage, reviewed, write_file=write_then_error)
        self.assertIsNotNone(partial.recovery)
        finished = retry_targeted_save(partial.recovery)
        self.assertEqual(finished.failed, ())
        self.assertIsNotNone(finished.checkpoint)


if __name__ == "__main__":
    unittest.main()
