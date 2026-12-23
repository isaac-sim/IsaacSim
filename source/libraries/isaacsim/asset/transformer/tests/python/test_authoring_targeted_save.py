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

"""Exact-field selective save and failure recovery tests (F15–F19)."""

import hashlib
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from isaacsim.asset.transformer.authoring.targeted_save import (
    AuthoringBaseline,
    LocalPersistenceBackend,
    SaveConflictError,
    collect_authored_deltas,
    commit_targeted_save,
    persist_live_layer_if_revision,
    plan_targeted_save,
    retry_targeted_save,
    validate_targeted_save,
)
from isaacsim.asset.transformer.models import RuleProfile, RuleSpec
from isaacsim.common.exceptions import IsaacSimException
from pxr import Sdf, Usd, UsdPhysics


class TestTargetedSave(unittest.TestCase):
    """Use an eligible on-disk asset and its real composed physics layer."""

    def setUp(self) -> None:
        """Create an interface, base reference, and engine/shared hierarchy."""
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        # Release the composed crate layers before deleting the fixture on Windows.
        self.addCleanup(setattr, self, "stage", None)
        self.root = Path(self.temp.name)
        physics = self.root / "payloads" / "Physics"
        physics.mkdir(parents=True)
        base = Usd.Stage.CreateNew(str(self.root / "base.usda"))
        base.SetDefaultPrim(base.DefinePrim("/Robot", "Xform"))
        base.GetRootLayer().Save()
        shared = Usd.Stage.CreateNew(str(physics / "physics.usda"))
        shared.SetDefaultPrim(shared.DefinePrim("/Robot", "Xform"))
        shared.GetPrimAtPath("/Robot").CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).Set(0.5)
        shared.GetRootLayer().Save()
        engine = Usd.Stage.CreateNew(str(physics / "physx.usda"))
        engine.SetDefaultPrim(engine.DefinePrim("/Robot", "Xform"))
        engine.GetRootLayer().subLayerPaths.append("physics.usda")
        engine.GetRootLayer().Save()
        self.stage = Usd.Stage.CreateNew(str(self.root / "asset.usda"))
        robot = self.stage.DefinePrim("/Robot", "Xform")
        self.stage.SetDefaultPrim(robot)
        robot.GetReferences().AddReference("base.usda")
        robot.GetReferences().AddReference("payloads/Physics/physx.usda")
        robot.CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).Set(1.0)
        self.stage.GetRootLayer().Save()

        self.profile = RuleProfile(
            "Test",
            rules=[
                RuleSpec(
                    "Physics",
                    "test.PropertyRoutingRule",
                    "payloads/Physics",
                    {"stage_name": "physics.usda", "properties": ["physics:mass"]},
                )
            ],
        )

    def test_attention_layer_rejects_external_revision_and_cleans_after_save(self) -> None:
        """An unresolved layer never overwrites a file changed since review."""
        layer = self.stage.GetRootLayer()
        path = self.root / "asset.usda"
        original = path.read_bytes()
        revision = hashlib.sha256(original).hexdigest()
        layer.GetPrimAtPath("/Robot").SetInfo("documentation", "pending edit")
        path.write_bytes(original + b"\n# external edit\n")
        with self.assertRaisesRegex(IsaacSimException, "changed on storage since review") as error:
            persist_live_layer_if_revision(layer, revision)
        self.assertIsInstance(error.exception, SaveConflictError)
        self.assertIsInstance(error.exception, RuntimeError)
        self.assertIn(b"# external edit", path.read_bytes())
        self.assertTrue(layer.dirty)

        path.write_bytes(original)
        persist_live_layer_if_revision(layer, revision)
        self.assertFalse(layer.dirty)
        self.assertEqual(layer.GetPrimAtPath("/Robot").GetInfo("documentation"), "pending edit")
        self.assertIn(b"pending edit", path.read_bytes())

    def test_removed_applied_schema_is_a_reviewed_delete(self) -> None:
        """Removing one API token yields one independently selectable Delete."""
        robot = self.stage.GetPrimAtPath("/Robot")
        UsdPhysics.ArticulationRootAPI.Apply(robot)
        self.stage.GetRootLayer().Save()
        baseline = AuthoringBaseline.capture(self.stage)
        spec = self.stage.GetRootLayer().GetPrimAtPath("/Robot")
        spec.ClearInfo("apiSchemas")
        deleted = [
            delta
            for delta in collect_authored_deltas(self.stage, baseline)
            if delta.operation == "delete:PhysicsArticulationRootAPI"
        ]
        self.assertEqual(len(deleted), 1)
        self.assertEqual(deleted[0].status, "candidate")
        plans = plan_targeted_save(self.stage, baseline, deleted, self.profile)
        self.assertEqual(len(plans), 1)
        self.assertEqual(plans[0].status, "ready", plans[0].reason)
        validated = validate_targeted_save(self.stage, baseline, plans, [deleted[0].id])
        result = commit_targeted_save(self.stage, validated)
        self.assertFalse(result.failed)
        self.assertNotIn("PhysicsArticulationRootAPI", robot.GetAppliedSchemas())

    def test_replaced_applied_schema_reports_and_routes_delete_and_apply(self) -> None:
        """Route both sides of an API replacement as independently selectable changes."""
        source = self.stage.GetRootLayer().GetPrimAtPath("/Robot")
        source.SetInfo(
            "apiSchemas",
            Sdf.TokenListOp.Create(prependedItems=["PhysicsArticulationRootAPI"]),
        )
        self.stage.GetRootLayer().Save()
        baseline = AuthoringBaseline.capture(self.stage)
        source.SetInfo("apiSchemas", Sdf.TokenListOp.Create(prependedItems=["PhysicsMassAPI"]))
        profile = RuleProfile(
            "Schema",
            rules=[
                RuleSpec(
                    "Physics APIs",
                    "test.SchemaRoutingRule",
                    "payloads/Physics",
                    {"stage_name": "physics.usda", "schemas": ["Physics.*"]},
                )
            ],
        )

        api_deltas = [delta for delta in collect_authored_deltas(self.stage, baseline) if delta.field == "apiSchemas"]
        self.assertEqual(
            {delta.operation for delta in api_deltas},
            {"delete:PhysicsArticulationRootAPI", "apply:PhysicsMassAPI"},
        )
        plans = plan_targeted_save(self.stage, baseline, api_deltas, profile)
        self.assertEqual(len(plans), 2)
        self.assertTrue(all(plan.status == "ready" for plan in plans), plans)

        reviewed = validate_targeted_save(self.stage, baseline, plans, [delta.id for delta in api_deltas])
        result = commit_targeted_save(self.stage, reviewed)
        self.assertEqual(result.failed, ())
        destination = Sdf.Layer.FindOrOpen(str(self.root / "payloads" / "Physics" / "physics.usda"))
        schemas = destination.GetPrimAtPath("/Robot").GetInfo("apiSchemas")
        self.assertIn("PhysicsMassAPI", schemas.GetAddedOrExplicitItems())
        self.assertIn("PhysicsArticulationRootAPI", schemas.deletedItems)

    def test_authored_api_delete_list_op_routes_to_original_schema_layer(self) -> None:
        """A root delete list-op moves to the layer owning the applied API."""
        shared = Sdf.Layer.FindOrOpen(str(self.root / "payloads" / "Physics" / "physics.usda"))
        shared.GetPrimAtPath("/Robot").SetInfo("apiSchemas", Sdf.TokenListOp.Create(prependedItems=["PhysicsMassAPI"]))
        shared.Save()
        source = self.stage.GetRootLayer().GetPrimAtPath("/Robot")
        source.SetInfo("apiSchemas", Sdf.TokenListOp.Create(deletedItems=["PhysicsMassAPI"]))
        baseline = AuthoringBaseline.capture_live(self.stage)
        profile = RuleProfile(
            "Schema",
            rules=[
                RuleSpec(
                    "Mass API",
                    "test.SchemaRoutingRule",
                    "payloads/Physics",
                    {"stage_name": "physics.usda", "schemas": ["PhysicsMassAPI"]},
                )
            ],
        )
        deleted = next(
            delta
            for delta in collect_authored_deltas(self.stage, baseline)
            if delta.operation == "delete:PhysicsMassAPI"
        )
        plan = plan_targeted_save(self.stage, baseline, [deleted], profile)[0]
        self.assertEqual(plan.status, "ready", plan.reason)
        self.assertEqual(plan.target_layer_identifier, shared.identifier)
        validated = validate_targeted_save(self.stage, baseline, [plan], [deleted.id])
        result = commit_targeted_save(self.stage, validated)
        self.assertFalse(result.failed)
        self.assertNotIn("PhysicsMassAPI", shared.GetPrimAtPath("/Robot").GetInfo("apiSchemas").prependedItems)

    def test_live_review_skips_unchanged_clean_layers_but_detects_later_edits(self) -> None:
        """Clean revision tokens avoid large diffs without hiding later changes."""
        baseline = AuthoringBaseline.capture_live(self.stage)
        base = Sdf.Layer.FindOrOpen(str(self.root / "base.usda"))
        self.assertIn(base.identifier, dict(baseline.verified_clean_tokens))
        self.assertFalse(
            any(delta.layer_identifier == base.identifier for delta in collect_authored_deltas(self.stage, baseline))
        )
        prim = base.GetPrimAtPath("/Robot")
        Sdf.AttributeSpec(prim, "newDensity", Sdf.ValueTypeNames.Float).default = 3.0
        self.assertTrue(
            any(delta.layer_identifier == base.identifier for delta in collect_authored_deltas(self.stage, baseline))
        )

    def test_live_review_tracks_schema_deleted_after_attachment(self) -> None:
        """A dirty edit layer still reports an API removed after review began."""
        robot = self.stage.GetPrimAtPath("/Robot")
        UsdPhysics.ArticulationRootAPI.Apply(robot)
        baseline = AuthoringBaseline.capture_live(self.stage)
        self.stage.GetRootLayer().GetPrimAtPath("/Robot").ClearInfo("apiSchemas")
        deleted = [
            delta
            for delta in collect_authored_deltas(self.stage, baseline)
            if delta.operation == "delete:PhysicsArticulationRootAPI"
        ]
        self.assertEqual(len(deleted), 1)
        self.assertEqual(deleted[0].status, "candidate")

    def test_removed_schema_routes_as_delete_to_profile_layer(self) -> None:
        """A Delete moved to another layer authors a token deletion there."""
        robot = self.stage.GetPrimAtPath("/Robot")
        UsdPhysics.ArticulationRootAPI.Apply(robot)
        self.stage.GetRootLayer().Save()
        baseline = AuthoringBaseline.capture(self.stage)
        self.stage.GetRootLayer().GetPrimAtPath("/Robot").ClearInfo("apiSchemas")
        profile = RuleProfile(
            "Schema",
            rules=[
                RuleSpec(
                    "Physics API",
                    "test.SchemaRoutingRule",
                    "payloads/Physics",
                    {"stage_name": "physics.usda", "schemas": ["PhysicsArticulationRootAPI"]},
                )
            ],
        )
        deleted = next(
            delta
            for delta in collect_authored_deltas(self.stage, baseline)
            if delta.operation == "delete:PhysicsArticulationRootAPI"
        )
        plans = plan_targeted_save(self.stage, baseline, [deleted], profile)
        self.assertEqual(plans[0].status, "ready", plans[0].reason)
        self.assertIn("physics.usda", plans[0].target_layer_identifier)
        validated = validate_targeted_save(self.stage, baseline, plans, [deleted.id])
        result = commit_targeted_save(self.stage, validated)
        self.assertFalse(result.failed)
        destination = Sdf.Layer.Find(plans[0].target_layer_identifier).GetPrimAtPath("/Robot")
        self.assertIn("PhysicsArticulationRootAPI", destination.GetInfo("apiSchemas").deletedItems)
        self.assertNotIn("PhysicsArticulationRootAPI", robot.GetAppliedSchemas())

    def test_live_review_does_not_read_storage_and_keeps_pending_edits(self) -> None:
        """Already-authored edits remain reviewable while storage is offline."""
        from unittest.mock import Mock

        self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(2.0)
        before = self.stage.GetRootLayer().ExportToString()
        backend = Mock()
        backend.read_bytes.side_effect = RuntimeError("offline")
        baseline = AuthoringBaseline.capture_live(self.stage, storage=backend)
        _, plans = self._plan(baseline)
        mass = next(item for item in plans if item.property_name == "physics:mass")
        self.assertEqual(mass.status, "ready")
        backend.read_bytes.assert_not_called()
        self.assertEqual(before, self.stage.GetRootLayer().ExportToString())

    def test_live_review_commits_selected_edit_and_preserves_other_storage_content(self) -> None:
        """Commit obtains real file images only after the user selects edits."""
        robot = self.stage.GetPrimAtPath("/Robot")
        robot.GetAttribute("physics:mass").Set(2.0)
        robot.CreateAttribute("pending", Sdf.ValueTypeNames.Float).Set(7.0)
        baseline = AuthoringBaseline.capture_live(self.stage)
        _, plans = self._plan(baseline)
        mass = next(item for item in plans if item.property_name == "physics:mass")
        validated = validate_targeted_save(self.stage, baseline, plans, [mass.delta.id])
        result = commit_targeted_save(self.stage, validated)
        self.assertFalse(result.failed)
        self.assertEqual(robot.GetAttribute("physics:mass").Get(), 2.0)
        self.assertEqual(robot.GetAttribute("pending").Get(), 7.0)
        stored = Sdf.Layer.CreateAnonymous("stored.usda")
        stored.ImportFromString((self.root / "asset.usda").read_text())
        self.assertIsNone(stored.GetAttributeAtPath("/Robot.pending"))
        self.assertTrue(result.checkpoint.review_layer_text)
        for identifier in result.persisted:
            self.assertEqual(
                dict(result.checkpoint.disk_digests)[identifier],
                hashlib.sha256(Path(identifier).read_bytes()).hexdigest(),
            )

    def test_live_review_includes_joint_definition_and_applied_apis(self) -> None:
        """Full prim and API rows survive attachment after edits were authored."""
        joint = UsdPhysics.FixedJoint.Define(self.stage, "/Robot/Joint").GetPrim()
        UsdPhysics.ArticulationRootAPI.Apply(joint)
        UsdPhysics.FilteredPairsAPI.Apply(joint)
        baseline = AuthoringBaseline.capture_live(self.stage)
        deltas = collect_authored_deltas(self.stage, baseline)
        joint_deltas = [item for item in deltas if item.spec_path == "/Robot/Joint"]
        self.assertEqual(sum(item.field == "primDefinition" for item in joint_deltas), 1)
        self.assertEqual(
            {item.operation for item in joint_deltas if item.field == "apiSchemas"},
            {"apply:PhysicsArticulationRootAPI", "apply:PhysicsFilteredPairsAPI"},
        )

    def test_live_review_rejects_destination_changed_on_storage(self) -> None:
        """An external write cannot be overwritten using the loaded review."""
        self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(2.0)
        baseline = AuthoringBaseline.capture_live(self.stage)
        _, plans = self._plan(baseline)
        mass = next(item for item in plans if item.property_name == "physics:mass")
        target = self.root / "payloads" / "Physics" / "physics.usda"
        self.assertEqual(Path(mass.target_layer_identifier), target)
        external = Sdf.Layer.OpenAsAnonymous(str(target))
        external.GetAttributeAtPath("/Robot.physics:mass").default = 9.5
        self.assertTrue(external.Export(str(target)))
        with self.assertRaisesRegex(SaveConflictError, "Destination differs"):
            validate_targeted_save(self.stage, baseline, plans, [mass.delta.id])

    def test_live_review_accepts_equivalent_float_spelling_but_rejects_changed_value(self) -> None:
        """USD serialization precision must not prevent a second reviewed save."""
        from dataclasses import replace

        self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(2.0)
        baseline = AuthoringBaseline.capture_live(self.stage)
        _, plans = self._plan(baseline)
        mass = next(item for item in plans if item.property_name == "physics:mass")
        reviewed = dict(baseline.review_layer_text)
        destination = mass.target_layer_identifier
        original = reviewed[destination]
        reviewed[destination] = original.replace("float physics:mass = 0.5", "float physics:mass = 0.50000000000000000")
        self.assertNotEqual(reviewed[destination], original)
        equivalent = replace(baseline, review_layer_text=tuple(reviewed.items()))
        validated = validate_targeted_save(self.stage, equivalent, plans, [mass.delta.id])
        self.assertTrue(validated.selected)

        reviewed[destination] = original.replace("float physics:mass = 0.5", "float physics:mass = 0.50000006")
        changed = replace(baseline, review_layer_text=tuple(reviewed.items()))
        with self.assertRaisesRegex(SaveConflictError, "Destination changed after review"):
            validate_targeted_save(self.stage, changed, plans, [mass.delta.id])

        result = commit_targeted_save(self.stage, validated)
        self.assertFalse(result.failed)
        self.assertEqual(self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Get(), 2.0)

    def test_mixed_in_place_schema_and_routed_edit_persist_destination_before_source(self) -> None:
        """A failed destination write must leave the source file and live edits intact."""
        self.profile.rules.append(
            RuleSpec(
                "Articulation API",
                "test.SchemaRoutingRule",
                "payloads/Physics",
                {"stage_name": "physics.usda", "schemas": ["PhysicsArticulationRootAPI"]},
            )
        )
        robot = self.stage.GetPrimAtPath("/Robot")
        UsdPhysics.ArticulationRootAPI.Apply(robot)
        robot.GetAttribute("physics:mass").Set(2.0)
        baseline = AuthoringBaseline.capture_live(self.stage)
        _, plans = self._plan(baseline)
        selected = [plan for plan in plans if plan.status == "ready"]
        self.assertTrue(any(plan.delta.field == "apiSchemas" for plan in selected))
        root = self.stage.GetRootLayer()
        reviewed = validate_targeted_save(
            self.stage,
            baseline,
            plans,
            [plan.delta.id for plan in selected],
            overrides={plan.delta.id: root.identifier for plan in selected if plan.delta.field == "apiSchemas"},
        )
        self.assertEqual(reviewed.output_text[-1][0], root.identifier)
        self.assertEqual(reviewed.cleanup_text, ())
        before = (self.root / "asset.usda").read_bytes()

        def fail_destination(path: Path, contents: bytes) -> None:
            raise OSError("injected destination failure")

        partial = commit_targeted_save(self.stage, reviewed, write_file=fail_destination)
        self.assertTrue(partial.failed)
        self.assertEqual((self.root / "asset.usda").read_bytes(), before)
        self.assertEqual(robot.GetAttribute("physics:mass").Get(), 2.0)
        finished = retry_targeted_save(partial.recovery)
        self.assertFalse(finished.failed)
        self.assertIn("PhysicsArticulationRootAPI", robot.GetAppliedSchemas())
        self.assertFalse(root.GetAttributeAtPath("/Robot.physics:mass"))
        self.assertEqual(robot.GetAttribute("physics:mass").Get(), 2.0)

    def test_local_storage_adapter_clears_dirty_saved_layers(self) -> None:
        """Host adapters wrapping filesystem storage also reload verified saved images."""
        local = LocalPersistenceBackend()
        adapter = SimpleNamespace(
            read_bytes=local.read_bytes, can_write=local.can_write, replace_if_revision=local.replace_if_revision
        )
        baseline = AuthoringBaseline.capture(self.stage, storage=adapter)
        self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(2.0)
        _, plans = self._plan(baseline)
        mass = next(plan for plan in plans if plan.property_name == "physics:mass")
        validated = validate_targeted_save(self.stage, baseline, plans, [mass.delta.id], storage=adapter)
        result = commit_targeted_save(self.stage, validated, storage=adapter)
        self.assertFalse(result.failed)
        self.assertTrue(all(not Sdf.Layer.Find(identifier).dirty for identifier in result.persisted))

    def _plan(self, baseline: AuthoringBaseline) -> tuple:
        """Route the current mass edit from its exact source field.

        Args:
            baseline: Persisted before-image.

        Returns:
            Authored deltas and reviewed route candidates.
        """
        deltas = collect_authored_deltas(self.stage, baseline)
        plans = plan_targeted_save(self.stage, baseline, deltas, self.profile)
        return deltas, plans

    def _make_inactive_destination(self) -> Usd.Prim:
        """Keep physics declared only inside an unselected variant.

        Returns:
            Composed robot with the physics variant disabled.
        """
        robot = self.stage.GetPrimAtPath("/Robot")
        robot.GetReferences().ClearReferences()
        robot.GetReferences().AddReference("base.usda")
        variants = robot.GetVariantSets().AddVariantSet("Dynamics")
        variants.AddVariant("On")
        variants.SetVariantSelection("On")
        with variants.GetVariantEditContext():
            robot.GetPayloads().AddPayload("payloads/Physics/physx.usda")
        variants.AddVariant("Off")
        variants.SetVariantSelection("Off")
        self.stage.GetRootLayer().Save()
        return robot

    def test_unchanged_destination_data_omits_review_without_cleanup(self) -> None:
        """A source edit matching the destination is not a Save operation."""
        baseline = AuthoringBaseline.capture(self.stage)
        mass = self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass")
        mass.Set(0.5)
        mass.SetDisplayName("Edited metadata")
        deltas = collect_authored_deltas(self.stage, baseline)
        omitted = []
        plans = plan_targeted_save(
            self.stage,
            baseline,
            deltas,
            self.profile,
            on_omitted=lambda delta, reason: omitted.append((delta.id, reason)),
        )
        self.assertEqual([delta.field for delta in deltas], ["attributeSpec"])
        self.assertEqual(plans, ())
        self.assertEqual(omitted, [(deltas[0].id, "destination_data_unchanged")])
        self.assertEqual(self.stage.GetRootLayer().GetAttributeAtPath("/Robot.physics:mass").default, 0.5)
        self.assertTrue(self.stage.GetRootLayer().dirty)
        self.assertIn("physics:mass = 1", (self.root / "asset.usda").read_text())

    def test_empty_edit_layer_keeps_changed_values_and_filters_only_identical_outputs(self) -> None:
        """Reproduce a robot interface with mass/density edits and copied USD defaults."""
        robot = self.stage.GetPrimAtPath("/Robot")
        source = self.stage.GetRootLayer()
        del source.GetPrimAtPath("/Robot").properties["physics:mass"]
        source.Save()
        destination = Sdf.Layer.Find(str(self.root / "payloads/Physics/physics.usda"))
        destination.GetAttributeAtPath("/Robot.physics:mass").default = 180.0
        Sdf.AttributeSpec(
            destination.GetPrimAtPath("/Robot"), "physics:unchanged", Sdf.ValueTypeNames.Float
        ).default = 4.0
        destination.Save()
        self.profile.rules[0].params["properties"] = ["physics:.*"]
        baseline = AuthoringBaseline.capture(self.stage)
        robot.GetAttribute("physics:mass").Set(181.0)
        robot.CreateAttribute("physics:density", Sdf.ValueTypeNames.Float).Set(1.0)
        robot.GetAttribute("physics:unchanged").Set(4.0)
        _, plans = self._plan(baseline)
        self.assertEqual({plan.property_name for plan in plans}, {"physics:mass", "physics:density"})
        self.assertTrue(all(plan.status == "ready" for plan in plans), plans)
        self.assertEqual(source.GetAttributeAtPath("/Robot.physics:unchanged").default, 4.0)

    def test_matching_destination_is_omitted_even_when_another_layer_masks_it(self) -> None:
        """No destination write is needed even if the matching value is masked."""
        base = Sdf.Layer.Find(str(self.root / "base.usda"))
        Sdf.AttributeSpec(base.GetPrimAtPath("/Robot"), "physics:mass", Sdf.ValueTypeNames.Float).default = 0.7
        base.Save()
        baseline = AuthoringBaseline.capture(self.stage)
        self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(0.5)
        _, plans = self._plan(baseline)
        self.assertEqual(plans, ())

    def test_inactive_recommended_destination_can_preview_and_commit(self) -> None:
        """A declared inactive engine remains a valid profile destination."""
        from isaacsim.asset.transformer.authoring.save_preview import preview_targeted_save_plan

        robot = self._make_inactive_destination()
        baseline = AuthoringBaseline.capture(self.stage)
        robot.GetAttribute("physics:mass").Set(2.0)
        _, plans = self._plan(baseline)
        self.assertEqual(len(plans), 1)
        self.assertEqual(plans[0].status, "ready", plans[0].reason)
        preview = preview_targeted_save_plan(self.stage, baseline, plans[0])
        self.assertEqual(preview.status, "ready", preview.reason)
        self.assertNotEqual(preview.destination_current_text, "(no local opinion)")
        validated = validate_targeted_save(self.stage, baseline, plans, [plans[0].delta.id])
        result = commit_targeted_save(self.stage, validated)
        self.assertIsNone(result.recovery)
        destination = Sdf.Layer.FindOrOpen(str(self.root / "payloads/Physics/physics.usda"))
        self.assertEqual(destination.GetAttributeAtPath("/Robot.physics:mass").default, 2.0)
        self.assertEqual(robot.GetVariantSet("Dynamics").GetVariantSelection(), "Off")

    def test_inactive_destination_rechecks_external_revision(self) -> None:
        """An inactive layer receives the same disk-revision protection as an active one."""
        robot = self._make_inactive_destination()
        baseline = AuthoringBaseline.capture(self.stage)
        robot.GetAttribute("physics:mass").Set(4.0)
        _, plans = self._plan(baseline)
        self.assertEqual(plans[0].status, "ready", plans[0].reason)
        path = self.root / "payloads/Physics/physics.usda"
        path.write_text(path.read_text() + "\n# external edit\n")
        with self.assertRaisesRegex(SaveConflictError, "On-disk layer changed"):
            validate_targeted_save(self.stage, baseline, plans, [plans[0].delta.id])
        self.assertEqual(robot.GetAttribute("physics:mass").Get(), 4.0)

    def test_inactive_destination_remaps_scene_occurrence(self) -> None:
        """A scene edit routes into the asset namespace even with physics disabled."""
        self._make_inactive_destination()
        asset_stage = self.stage
        self.stage = Usd.Stage.CreateNew(str(self.root / "scene.usda"))
        robot = self.stage.DefinePrim("/World/Left")
        robot.GetReferences().AddReference(asset_stage.GetRootLayer().identifier)
        self.stage.GetRootLayer().Save()
        baseline = AuthoringBaseline.capture(self.stage)
        robot.GetAttribute("physics:mass").Set(7.0)
        _, plans = self._plan(baseline)
        self.assertEqual(plans[0].status, "ready", plans[0].reason)
        self.assertEqual(plans[0].target_spec_path, "/Robot.physics:mass")
        result = commit_targeted_save(
            self.stage, validate_targeted_save(self.stage, baseline, plans, [plans[0].delta.id])
        )
        self.assertFalse(result.failed)
        destination = Sdf.Layer.FindOrOpen(str(self.root / "payloads/Physics/physics.usda"))
        self.assertEqual(destination.GetAttributeAtPath("/Robot.physics:mass").default, 7.0)

    def test_inactive_destination_filters_identical_values(self) -> None:
        """The persisted inactive destination participates in no-op filtering."""
        robot = self._make_inactive_destination()
        baseline = AuthoringBaseline.capture(self.stage)
        robot.GetAttribute("physics:mass").Set(0.5)
        _, plans = self._plan(baseline)
        self.assertEqual(plans, ())
        self.assertTrue(self.stage.GetRootLayer().dirty)

    def test_inactive_ambiguous_mapping_stays_unresolved(self) -> None:
        """Two declared mappings to the same layer cannot choose a path silently."""
        robot = self._make_inactive_destination()
        engine = Sdf.Layer.FindOrOpen(str(self.root / "payloads/Physics/physx.usda"))
        Sdf.CreatePrimInLayer(engine, "/Other")
        engine.Save()
        variants = robot.GetVariantSet("Dynamics")
        variants.AddVariant("Other")
        variants.SetVariantSelection("Other")
        with variants.GetVariantEditContext():
            robot.GetPayloads().AddPayload(engine.identifier, "/Other")
        variants.SetVariantSelection("Off")
        self.stage.GetRootLayer().Save()
        baseline = AuthoringBaseline.capture(self.stage)
        robot.GetAttribute("physics:mass").Set(4.0)
        _, plans = self._plan(baseline)
        self.assertEqual(plans[0].status, "unresolved")
        self.assertIn("unique declared mapping", plans[0].reason)

    def test_inactive_animation_rejects_different_time_offsets(self) -> None:
        """Inactive routes retain the time-offset guard used by active destinations."""
        robot = self._make_inactive_destination()
        variants = robot.GetVariantSet("Dynamics")
        variants.SetVariantSelection("On")
        with variants.GetVariantEditContext():
            robot.GetPayloads().ClearPayloads()
            robot.GetPayloads().AddPayload("payloads/Physics/physx.usda", layerOffset=Sdf.LayerOffset(2.0, 1.0))
        variants.SetVariantSelection("Off")
        self.stage.GetRootLayer().Save()
        baseline = AuthoringBaseline.capture(self.stage)
        robot.GetAttribute("physics:mass").Set(4.0, Usd.TimeCode(1.0))
        _, plans = self._plan(baseline)
        self.assertEqual(plans[0].status, "unresolved")
        self.assertIn("time offsets", plans[0].reason)

    def test_multiple_api_applications_preserve_unselected_tokens(self) -> None:
        """Independent API rows merge and clean up only their selected tokens."""
        from isaacsim.asset.transformer.authoring.save_preview import preview_targeted_save_plan

        self.profile.rules[0].type = "test.SchemaRoutingRule"
        self.profile.rules[0].params = {"stage_name": "physics.usda", "schemas": ["Physics.*"]}
        baseline = AuthoringBaseline.capture(self.stage)
        robot = self.stage.GetPrimAtPath("/Robot")
        UsdPhysics.MassAPI.Apply(robot)
        UsdPhysics.RigidBodyAPI.Apply(robot)
        UsdPhysics.CollisionAPI.Apply(robot)
        _, plans = self._plan(baseline)
        selected = [plan for plan in plans if plan.route.schema_token != "PhysicsCollisionAPI"]
        self.assertEqual(len(selected), 2)
        preview = preview_targeted_save_plan(self.stage, baseline, selected[0])
        self.assertIn("PhysicsCollisionAPI", preview.source_proposed_text)
        result = commit_targeted_save(
            self.stage, validate_targeted_save(self.stage, baseline, plans, [plan.delta.id for plan in selected])
        )
        self.assertFalse(result.failed)
        self.assertEqual(
            self.stage.GetRootLayer().GetPrimAtPath("/Robot").GetInfo("apiSchemas").GetAppliedItems(),
            ["PhysicsCollisionAPI"],
        )
        destination = Sdf.Layer.FindOrOpen(str(self.root / "payloads/Physics/physics.usda"))
        self.assertEqual(
            set(destination.GetPrimAtPath("/Robot").GetInfo("apiSchemas").GetAppliedItems()),
            {"PhysicsMassAPI", "PhysicsRigidBodyAPI"},
        )

    def test_new_whole_prim_definition_and_descendants_save_to_owner(self) -> None:
        """New typed prims and their subtree are reviewable under a whole-prim rule."""
        self.profile.rules[0].type = "test.PrimRoutingRule"
        self.profile.rules[0].params = {"stage_name": "physics.usda", "prim_types": ["Physics.*"]}
        baseline = AuthoringBaseline.capture(self.stage)
        joint = self.stage.DefinePrim("/Robot/Joint", "PhysicsFixedJoint")
        joint.CreateAttribute("custom:label", Sdf.ValueTypeNames.String).Set("joint")
        child = self.stage.DefinePrim("/Robot/Joint/Frame", "Xform")
        child.CreateAttribute("custom:weight", Sdf.ValueTypeNames.Float).Set(3.0)
        _, plans = self._plan(baseline)
        self.assertEqual(len(plans), 4)
        self.assertTrue(all(plan.status == "ready" for plan in plans), plans)
        self.assertEqual(sum(plan.delta.field == "primDefinition" for plan in plans), 2)
        result = commit_targeted_save(
            self.stage, validate_targeted_save(self.stage, baseline, plans, [plan.delta.id for plan in plans])
        )
        self.assertFalse(result.failed)
        destination = Sdf.Layer.FindOrOpen(str(self.root / "payloads/Physics/physics.usda"))
        self.assertEqual(destination.GetPrimAtPath("/Robot/Joint").typeName, "PhysicsFixedJoint")
        self.assertEqual(destination.GetPrimAtPath("/Robot/Joint/Frame").specifier, Sdf.SpecifierDef)
        self.assertEqual(destination.GetAttributeAtPath("/Robot/Joint/Frame.custom:weight").default, 3.0)
        self.assertEqual(self.stage.GetRootLayer().GetPrimAtPath("/Robot/Joint").specifier, Sdf.SpecifierOver)

    def test_new_api_application_and_its_attributes_save_together(self) -> None:
        """New API applications are reviewed even without an authored value."""
        self.profile.rules[0].type = "test.SchemaRoutingRule"
        self.profile.rules[0].params = {"stage_name": "physics.usda", "schemas": ["PhysicsMassAPI"]}
        baseline = AuthoringBaseline.capture(self.stage)
        robot = self.stage.GetPrimAtPath("/Robot")
        UsdPhysics.MassAPI.Apply(robot)
        robot.GetAttribute("physics:mass").Set(3.0)
        _, plans = self._plan(baseline)
        self.assertEqual({plan.delta.field for plan in plans}, {"apiSchemas", "attributeSpec"})
        self.assertTrue(all(plan.status == "ready" for plan in plans), plans)
        result = commit_targeted_save(
            self.stage, validate_targeted_save(self.stage, baseline, plans, [plan.delta.id for plan in plans])
        )
        self.assertIsNone(result.recovery)
        destination = Sdf.Layer.FindOrOpen(str(self.root / "payloads/Physics/physics.usda"))
        self.assertIn("PhysicsMassAPI", destination.GetPrimAtPath("/Robot").GetInfo("apiSchemas").GetAppliedItems())
        self.assertEqual(destination.GetAttributeAtPath("/Robot.physics:mass").default, 3.0)

    def test_new_typed_prim_uses_base_while_schema_uses_physics(self) -> None:
        """A generic definition falls back to base without absorbing API opinions."""
        self.profile.rules[0].type = "test.SchemaRoutingRule"
        self.profile.rules[0].params = {"stage_name": "physics.usda", "schemas": ["PhysicsMassAPI"]}
        baseline = AuthoringBaseline.capture(self.stage)
        cube = self.stage.DefinePrim("/Robot/Cube", "Cube")
        cube.CreateAttribute("size", Sdf.ValueTypeNames.Double).Set(0.06)
        UsdPhysics.MassAPI.Apply(cube).CreateMassAttr(0.1)
        _, plans = self._plan(baseline)
        self.assertEqual(len(plans), 4)
        self.assertTrue(all(plan.status == "ready" for plan in plans), plans)
        result = commit_targeted_save(
            self.stage, validate_targeted_save(self.stage, baseline, plans, [plan.delta.id for plan in plans])
        )
        self.assertFalse(result.failed)
        base = Sdf.Layer.FindOrOpen(str(self.root / "base.usda"))
        physics = Sdf.Layer.FindOrOpen(str(self.root / "payloads/Physics/physics.usda"))
        self.assertEqual(base.GetPrimAtPath("/Robot/Cube").typeName, "Cube")
        self.assertEqual(base.GetAttributeAtPath("/Robot/Cube.size").default, 0.06)
        self.assertFalse(base.GetPrimAtPath("/Robot/Cube").HasInfo("apiSchemas"))
        self.assertIn("PhysicsMassAPI", physics.GetPrimAtPath("/Robot/Cube").GetInfo("apiSchemas").GetAppliedItems())
        self.assertAlmostEqual(physics.GetAttributeAtPath("/Robot/Cube.physics:mass").default, 0.1)
        self.assertIsNone(self.stage.GetRootLayer().GetAttributeAtPath("/Robot/Cube.size"))
        self.stage.Reload()
        reopened = self.stage.GetPrimAtPath("/Robot/Cube")
        self.assertEqual(reopened.GetTypeName(), "Cube")
        self.assertTrue(reopened.HasAPI(UsdPhysics.MassAPI))
        self.assertAlmostEqual(reopened.GetAttribute("physics:mass").Get(), 0.1)

    def test_unsaved_chassis_mass_destination_cannot_hide_source_edit(self) -> None:
        """A live matching chassis mass is not a no-op when disk still differs."""
        base = Sdf.Layer.Find(str(self.root / "base.usda"))
        Sdf.CreatePrimInLayer(base, "/Robot/chassis_link")
        base.Save()
        shared = Sdf.Layer.Find(str(self.root / "payloads" / "Physics" / "physics.usda"))
        child = Sdf.CreatePrimInLayer(shared, "/Robot/chassis_link")
        Sdf.AttributeSpec(child, "physics:mass", Sdf.ValueTypeNames.Float).default = 0.5
        shared.Save()
        self.stage.Reload()
        baseline = AuthoringBaseline.capture(self.stage)
        shared.GetAttributeAtPath("/Robot/chassis_link.physics:mass").default = 2.0
        self.stage.GetPrimAtPath("/Robot/chassis_link").CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).Set(
            2.0
        )
        deltas = collect_authored_deltas(self.stage, baseline)
        plans = plan_targeted_save(self.stage, baseline, deltas, self.profile)
        source = next(
            plan
            for plan in plans
            if plan.delta.layer_identifier == self.stage.GetRootLayer().identifier
            and plan.delta.spec_path == "/Robot/chassis_link.physics:mass"
        )
        self.assertEqual(source.status, "ready", source.reason)
        self.assertEqual(shared.GetAttributeAtPath("/Robot/chassis_link.physics:mass").default, 2.0)
        self.assertIn("physics:mass = 0.5", (self.root / "payloads" / "Physics" / "physics.usda").read_text())

    def test_matching_default_with_changed_samples_remains_reviewable(self) -> None:
        """Full destination data, including samples, decides whether to omit."""
        baseline = AuthoringBaseline.capture(self.stage)
        mass = self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass")
        mass.Set(0.5)
        mass.Set(9.0, Usd.TimeCode(1.0))
        _, plans = self._plan(baseline)
        self.assertEqual(len(plans), 1)
        self.assertEqual(plans[0].status, "ready", plans[0].reason)

    def test_matching_default_and_samples_omit_review(self) -> None:
        """An exact existing animation map plus default needs no destination write."""
        shared = Sdf.Layer.Find(str(self.root / "payloads" / "Physics" / "physics.usda"))
        shared.SetTimeSample(Sdf.Path("/Robot.physics:mass"), 1.0, 9.0)
        shared.Save()
        self.stage.Reload()
        baseline = AuthoringBaseline.capture(self.stage)
        mass = self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass")
        mass.Set(0.5)
        mass.Set(9.0, Usd.TimeCode(1.0))
        deltas, plans = self._plan(baseline)
        self.assertEqual(len(deltas), 1)
        self.assertEqual(plans, ())

    def test_type_mismatch_is_not_hidden_by_equal_numeric_default(self) -> None:
        """Equal Python scalars do not hide incompatible USD declarations."""
        shared = Sdf.Layer.Find(str(self.root / "payloads" / "Physics" / "physics.usda"))
        shared_prim = shared.GetPrimAtPath("/Robot")
        shared_prim.RemoveProperty(shared_prim.GetAttributeAtPath("/Robot.physics:mass"))
        Sdf.AttributeSpec(shared_prim, "physics:mass", Sdf.ValueTypeNames.Double).default = 0.5
        shared.Save()
        self.stage.Reload()
        baseline = AuthoringBaseline.capture(self.stage)
        self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(0.5)
        _, plans = self._plan(baseline)
        self.assertEqual(len(plans), 1)

    def test_matching_value_block_omits_but_changed_block_remains(self) -> None:
        """Value blocks use typed authored-data equality, not display text."""
        baseline = AuthoringBaseline.capture(self.stage)
        mass = self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass")
        mass.Block()
        _, plans = self._plan(baseline)
        self.assertEqual(len(plans), 1)
        shared = Sdf.Layer.Find(str(self.root / "payloads" / "Physics" / "physics.usda"))
        shared.GetAttributeAtPath("/Robot.physics:mass").default = Sdf.ValueBlock()
        shared.Save()
        self.stage.Reload()
        baseline = AuthoringBaseline.capture(self.stage)
        mass = self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass")
        mass.Block()
        _, plans = self._plan(baseline)
        self.assertEqual(plans, ())

    def test_preexisting_override_moves_to_child_without_masking(self) -> None:
        """Remove the old source value only after the child value persists."""
        baseline = AuthoringBaseline.capture(self.stage)
        self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(2.0)
        deltas, plans = self._plan(baseline)
        self.assertEqual(len(deltas), 1)
        self.assertEqual(plans[0].status, "ready", plans[0].reason)
        reviewed = validate_targeted_save(self.stage, baseline, plans, [deltas[0].id])
        result = commit_targeted_save(self.stage, reviewed)
        self.assertEqual(result.failed, ())
        self.assertEqual(len(result.persisted), 2)
        self.assertEqual(self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Get(), 2.0)
        reopened = Usd.Stage.Open(str(self.root / "asset.usda"))
        self.assertEqual(reopened.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Get(), 2.0)
        self.assertEqual(collect_authored_deltas(self.stage, result.checkpoint), ())
        self.assertFalse(self.stage.GetRootLayer().dirty)
        self.assertFalse(Sdf.Layer.Find(str(self.root / "payloads" / "Physics" / "physics.usda")).dirty)

    def test_relationship_list_op_routes_with_selected_field(self) -> None:
        """Preserve authored target list mode while moving its exact field."""
        base = Sdf.Layer.Find(str(self.root / "base.usda"))
        Sdf.CreatePrimInLayer(base, "/Robot/Body")
        base.Save()
        robot = self.stage.GetPrimAtPath("/Robot")
        relation = robot.CreateRelationship("robot:links")
        relation.SetTargets(["/Robot/Body"])
        self.stage.GetRootLayer().Save()
        self.profile.rules[0].params = {"stage_name": "physics.usda", "properties": ["robot:links"]}
        baseline = AuthoringBaseline.capture(self.stage)
        source = self.stage.GetRootLayer().GetRelationshipAtPath("/Robot.robot:links")
        source.targetPathList.prependedItems = [Sdf.Path("/Robot/Body")]
        source.targetPathList.explicitItems = []
        deltas, plans = self._plan(baseline)
        candidate = next(plan for plan in plans if plan.delta.field == "targetPaths")
        self.assertEqual(candidate.status, "ready")
        reviewed = validate_targeted_save(self.stage, baseline, plans, [candidate.delta.id])
        result = commit_targeted_save(self.stage, reviewed)
        self.assertEqual(result.failed, ())
        shared = Sdf.Layer.OpenAsAnonymous(str(self.root / "payloads" / "Physics" / "physics.usda"))
        saved = shared.GetRelationshipAtPath("/Robot.robot:links")
        self.assertEqual(list(saved.targetPathList.prependedItems), [Sdf.Path("/Robot/Body")])
        self.assertEqual(list(saved.targetPathList.explicitItems), [])
        self.assertFalse(self.stage.GetRootLayer().GetRelationshipAtPath("/Robot.robot:links").HasInfo("targetPaths"))

    def test_referenced_relationship_targets_remap_to_asset_namespace(self) -> None:
        """Map a scene-authored target into the referenced physics child layer."""
        base = Sdf.Layer.Find(str(self.root / "base.usda"))
        Sdf.CreatePrimInLayer(base, "/Robot/Body")
        base.Save()
        scene = Usd.Stage.CreateNew(str(self.root / "scene.usda"))
        selected = scene.DefinePrim("/World/Left", "Xform")
        selected.GetReferences().AddReference("asset.usda")
        scene.GetRootLayer().Save()
        baseline = AuthoringBaseline.capture(scene)
        selected.CreateRelationship("robot:links").SetTargets(["/World/Left/Body"])
        profile = RuleProfile(
            "Relationships",
            rules=[
                RuleSpec(
                    "Links",
                    "test.PropertyRoutingRule",
                    "payloads/Physics",
                    {"stage_name": "physics.usda", "properties": ["robot:links"]},
                )
            ],
        )
        deltas = collect_authored_deltas(scene, baseline)
        plans = plan_targeted_save(scene, baseline, deltas, profile)
        candidate = next(plan for plan in plans if plan.delta.field == "targetPaths")
        self.assertEqual(candidate.status, "ready")
        reviewed = validate_targeted_save(scene, baseline, plans, [candidate.delta.id])
        result = commit_targeted_save(scene, reviewed)
        self.assertEqual(result.failed, ())
        shared = Sdf.Layer.OpenAsAnonymous(str(self.root / "payloads" / "Physics" / "physics.usda"))
        saved = shared.GetRelationshipAtPath("/Robot.robot:links")
        self.assertEqual(list(saved.targetPathList.explicitItems), [Sdf.Path("/Robot/Body")])
        reopened = Usd.Stage.Open(str(self.root / "scene.usda"))
        targets = reopened.GetPrimAtPath("/World/Left").GetRelationship("robot:links").GetTargets()
        self.assertEqual(targets, [Sdf.Path("/World/Left/Body")])

    def test_schema_routed_field_carries_required_api_token(self) -> None:
        """Persist a mass API dependency in the same selected destination image."""
        robot = self.stage.GetPrimAtPath("/Robot")
        UsdPhysics.MassAPI.Apply(robot)
        self.stage.GetRootLayer().Save()
        self.profile.rules[0].type = "test.SchemaRoutingRule"
        self.profile.rules[0].params = {"stage_name": "physics.usda", "schemas": ["PhysicsMassAPI"]}
        baseline = AuthoringBaseline.capture(self.stage)
        robot.GetAttribute("physics:mass").Set(2.0)
        deltas, plans = self._plan(baseline)
        candidate = next(plan for plan in plans if plan.delta.field == "attributeSpec")
        self.assertEqual(candidate.route.schema_token, "PhysicsMassAPI")
        self.assertTrue(any("apiSchemas" in field for field in candidate.dependent_fields))
        reviewed = validate_targeted_save(self.stage, baseline, plans, [candidate.delta.id])
        result = commit_targeted_save(self.stage, reviewed)
        self.assertEqual(result.failed, ())
        shared = Sdf.Layer.OpenAsAnonymous(str(self.root / "payloads" / "Physics" / "physics.usda"))
        schemas = shared.GetPrimAtPath("/Robot").GetInfo("apiSchemas")
        self.assertIn("PhysicsMassAPI", schemas.prependedItems)
        self.assertEqual(shared.GetAttributeAtPath("/Robot.physics:mass").default, 2.0)

    def test_missing_child_destination_uses_active_ancestor_mapping(self) -> None:
        """A composed child can save into a physics layer with no child prim spec."""
        base = Sdf.Layer.Find(str(self.root / "base.usda"))
        Sdf.CreatePrimInLayer(base, "/Robot/Body")
        base.Save()
        body = self.stage.DefinePrim("/Robot/Body", "Xform")
        body.CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).Set(1.0)
        self.stage.GetRootLayer().Save()
        baseline = AuthoringBaseline.capture(self.stage)
        body.GetAttribute("physics:mass").Set(8.0)
        deltas, plans = self._plan(baseline)
        candidate = next(plan for plan in plans if plan.delta.spec_path == "/Robot/Body.physics:mass")
        self.assertEqual(candidate.status, "ready")
        self.assertEqual(candidate.target_spec_path, "/Robot/Body.physics:mass")
        reviewed = validate_targeted_save(self.stage, baseline, plans, [candidate.delta.id])
        result = commit_targeted_save(self.stage, reviewed)
        self.assertEqual(result.failed, ())
        shared = Sdf.Layer.OpenAsAnonymous(str(self.root / "payloads" / "Physics" / "physics.usda"))
        self.assertEqual(shared.GetAttributeAtPath("/Robot/Body.physics:mass").default, 8.0)
        self.assertEqual(body.GetAttribute("physics:mass").Get(), 8.0)

    def test_switched_profile_keeps_existing_physics_opinions_on_source_layer(self) -> None:
        """Unmatched physics-layer edits remain direct even with an unavailable profile base."""
        shared = Sdf.Layer.Find(str(self.root / "payloads" / "Physics" / "physics.usda"))
        shared_prim = shared.GetPrimAtPath("/Robot")
        Sdf.AttributeSpec(shared_prim, "physics:density", Sdf.ValueTypeNames.Float).default = 100.0
        shared.Save()
        self.stage.Reload()
        baseline = AuthoringBaseline.capture(self.stage)
        shared.GetAttributeAtPath("/Robot.physics:mass").default = 2.0
        shared.GetAttributeAtPath("/Robot.physics:density").default = 200.0
        switched = RuleProfile(
            "Switched",
            rules=[
                RuleSpec(
                    "Unavailable base",
                    "test.InterfaceConnectionRule",
                    "payloads",
                    {"base_layer": "missing.usda"},
                )
            ],
        )
        deltas = collect_authored_deltas(self.stage, baseline)
        plans = plan_targeted_save(self.stage, baseline, deltas, switched)
        selected = [plan for plan in plans if plan.property_name in {"physics:mass", "physics:density"}]
        self.assertEqual(len(selected), 2)
        self.assertTrue(all(plan.status == "ready" and plan.route.status == "direct" for plan in selected))
        self.assertTrue(all(plan.target_layer_identifier == shared.identifier for plan in selected))
        reviewed = validate_targeted_save(self.stage, baseline, plans, [plan.delta.id for plan in selected])
        self.assertEqual(commit_targeted_save(self.stage, reviewed).failed, ())
        persisted = Sdf.Layer.OpenAsAnonymous(shared.identifier)
        self.assertEqual(persisted.GetAttributeAtPath("/Robot.physics:mass").default, 2.0)
        self.assertEqual(persisted.GetAttributeAtPath("/Robot.physics:density").default, 200.0)

    def test_switched_profile_uses_existing_supplier_for_new_interface_overrides(self) -> None:
        """Unmatched new interface opinions return to their unique original layer."""
        interface = self.stage.GetRootLayer()
        interface_prim = interface.GetPrimAtPath("/Robot")
        interface_prim.RemoveProperty(interface_prim.GetAttributeAtPath("/Robot.physics:mass"))
        interface.Save()
        shared = Sdf.Layer.Find(str(self.root / "payloads" / "Physics" / "physics.usda"))
        Sdf.AttributeSpec(shared.GetPrimAtPath("/Robot"), "physics:density", Sdf.ValueTypeNames.Float).default = 100.0
        shared.Save()
        self.stage.Reload()
        baseline = AuthoringBaseline.capture(self.stage)
        robot = self.stage.GetPrimAtPath("/Robot")
        robot.GetAttribute("physics:mass").Set(2.0)
        robot.GetAttribute("physics:density").Set(200.0)
        switched = RuleProfile(
            "Switched",
            rules=[
                RuleSpec(
                    "Unavailable base",
                    "test.InterfaceConnectionRule",
                    "payloads",
                    {"base_layer": "missing.usda"},
                )
            ],
        )
        deltas = collect_authored_deltas(self.stage, baseline)
        plans = plan_targeted_save(self.stage, baseline, deltas, switched)
        selected = [plan for plan in plans if plan.property_name in {"physics:mass", "physics:density"}]
        self.assertEqual(len(selected), 2)
        self.assertTrue(all(plan.status == "ready" and plan.route.status == "origin" for plan in selected))
        self.assertTrue(all(plan.target_layer_identifier == shared.identifier for plan in selected))
        matched = plan_targeted_save(self.stage, baseline, deltas, self.profile)
        matched_mass = next(plan for plan in matched if plan.property_name == "physics:mass")
        self.assertEqual(matched_mass.route.status, "routed")
        engine_id = (self.root / "payloads" / "Physics" / "physx.usda").as_posix()
        mass_id = next(plan.delta.id for plan in selected if plan.property_name == "physics:mass")
        overridden = validate_targeted_save(self.stage, baseline, plans, [mass_id], overrides={mass_id: engine_id})
        self.assertEqual(overridden.selected[0].target_layer_identifier, engine_id)
        reviewed = validate_targeted_save(self.stage, baseline, plans, [plan.delta.id for plan in selected])
        self.assertEqual(commit_targeted_save(self.stage, reviewed).failed, ())
        persisted = Sdf.Layer.OpenAsAnonymous(shared.identifier)
        self.assertEqual(persisted.GetAttributeAtPath("/Robot.physics:mass").default, 2.0)
        self.assertEqual(persisted.GetAttributeAtPath("/Robot.physics:density").default, 200.0)
        self.assertIsNone(self.stage.GetRootLayer().GetAttributeAtPath("/Robot.physics:mass"))

    def test_direct_physics_layer_edit_saves_only_its_field(self) -> None:
        """Persist a child-layer default even when the interface currently masks it."""
        baseline = AuthoringBaseline.capture(self.stage)
        shared_id = (self.root / "payloads" / "Physics" / "physics.usda").as_posix()
        shared = Sdf.Layer.Find(shared_id)
        shared.GetAttributeAtPath("/Robot.physics:mass").default = 9.0
        shared.GetPrimAtPath("/Robot").SetInfo("customData", {"deferred": "later"})
        deltas, plans = self._plan(baseline)
        candidate = next(
            plan for plan in plans if plan.delta.layer_identifier == shared_id and plan.delta.field == "attributeSpec"
        )
        self.assertEqual(candidate.status, "ready")
        self.assertEqual(candidate.route.status, "direct")
        reviewed = validate_targeted_save(self.stage, baseline, plans, [candidate.delta.id])
        result = commit_targeted_save(self.stage, reviewed)
        self.assertEqual(result.persisted, (shared_id,))
        disk_shared = Sdf.Layer.OpenAsAnonymous(shared_id)
        self.assertEqual(disk_shared.GetAttributeAtPath("/Robot.physics:mass").default, 9.0)
        self.assertNotIn("deferred", Path(shared_id).read_text())
        self.assertTrue(shared.dirty)
        self.assertTrue(
            any(delta.field == "customData" for delta in collect_authored_deltas(self.stage, result.checkpoint))
        )

    def test_new_override_does_not_need_source_file_cleanup(self) -> None:
        """A source field absent on disk must not trigger a cleanup write."""
        layer = self.stage.GetRootLayer()
        del layer.GetPrimAtPath("/Robot").properties["physics:mass"]
        layer.Save()
        baseline = AuthoringBaseline.capture(self.stage)
        self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(3.0)
        deltas, plans = self._plan(baseline)
        reviewed = validate_targeted_save(self.stage, baseline, plans, [deltas[0].id])
        result = commit_targeted_save(self.stage, reviewed)
        self.assertEqual(len(result.persisted), 1)
        self.assertEqual(result.persisted[0], (self.root / "payloads" / "Physics" / "physics.usda").as_posix())
        self.assertEqual(self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Get(), 3.0)
        self.assertEqual(collect_authored_deltas(self.stage, result.checkpoint), ())

    def test_deferred_dirty_field_never_enters_saved_images(self) -> None:
        """Keep unrelated authored metadata dirty and absent from disk."""
        baseline = AuthoringBaseline.capture(self.stage)
        robot = self.stage.GetPrimAtPath("/Robot")
        robot.GetAttribute("physics:mass").Set(2.0)
        robot.SetCustomDataByKey("pending", "later")
        deltas, plans = self._plan(baseline)
        selected = [delta.id for delta in deltas if delta.field == "attributeSpec"]
        reviewed = validate_targeted_save(self.stage, baseline, plans, selected)
        result = commit_targeted_save(self.stage, reviewed)
        self.assertEqual(result.failed, ())
        self.assertEqual(robot.GetCustomDataByKey("pending"), "later")
        self.assertNotIn("pending", (self.root / "asset.usda").read_text())
        self.assertTrue(
            any(delta.field == "customData" for delta in collect_authored_deltas(self.stage, result.checkpoint))
        )

    def test_block_and_time_samples_become_selectable(self) -> None:
        """Value blocks and time-sampled attributes remain independent candidates."""
        baseline = AuthoringBaseline.capture(self.stage)
        mass = self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass")
        mass.Block()
        blocked = collect_authored_deltas(self.stage, baseline)
        self.assertTrue(any(delta.field == "attributeSpec" and delta.status == "candidate" for delta in blocked))
        self.stage.GetRootLayer().ImportFromString(dict(baseline.layer_text)[self.stage.GetRootLayer().identifier])
        mass = self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass")
        mass.Set(3.0, Usd.TimeCode(1.0))
        mass.Set(4.0)
        sampled = collect_authored_deltas(self.stage, baseline)
        self.assertEqual(
            [(delta.field, delta.status) for delta in sampled if delta.spec_path == "/Robot.physics:mass"],
            [("attributeSpec", "candidate")],
        )

    def test_preexisting_dirty_attach_remains_pending(self) -> None:
        """Capture reads committed disk images, not dirty live layer text."""
        self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(6.0)
        baseline = AuthoringBaseline.capture(self.stage)
        deltas = collect_authored_deltas(self.stage, baseline)
        self.assertTrue(any(delta.field == "attributeSpec" and delta.primary_after_text == "6.0" for delta in deltas))
        self.assertEqual(dict(baseline.layer_text)[self.stage.GetRootLayer().identifier].count("physics:mass = 1"), 1)

    def test_external_revision_and_context_changes_abort(self) -> None:
        """Detect disk and stage changes without writing any selected field."""
        baseline = AuthoringBaseline.capture(self.stage)
        self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(2.0)
        deltas, plans = self._plan(baseline)
        reviewed = validate_targeted_save(self.stage, baseline, plans, [deltas[0].id])
        with (self.root / "payloads" / "Physics" / "physics.usda").open("a") as file:
            file.write("\n# external revision\n")
        with self.assertRaises(SaveConflictError):
            commit_targeted_save(self.stage, reviewed)
        self.stage.GetRootLayer().customLayerData = {"changed": True}
        with self.assertRaises(SaveConflictError):
            commit_targeted_save(self.stage, reviewed)

    def test_destination_failure_preserves_dirty_source_and_retry(self) -> None:
        """Resume after destination persistence only when its bytes remain intact."""
        baseline = AuthoringBaseline.capture(self.stage)
        self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(2.0)
        deltas, plans = self._plan(baseline)
        reviewed = validate_targeted_save(self.stage, baseline, plans, [deltas[0].id])
        calls = 0

        def fail_cleanup(path: Path, contents: bytes) -> None:
            """Inject one failure after successful destination persistence.

            Args:
                path: File being written.
                contents: Proposed file bytes.
            """
            nonlocal calls
            calls += 1
            if calls == 2:
                raise OSError("injected cleanup failure")
            path.write_bytes(contents)

        partial = commit_targeted_save(self.stage, reviewed, write_file=fail_cleanup)
        self.assertEqual(len(partial.persisted), 1)
        self.assertEqual(self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Get(), 2.0)
        self.assertIn("physics:mass = 1", (self.root / "asset.usda").read_text())
        finished = retry_targeted_save(partial.recovery)
        self.assertEqual(finished.failed, ())
        self.assertIsNotNone(finished.checkpoint)

    def test_usdc_destination_remains_valid_crate(self) -> None:
        """Write binary USD with its native encoder, never USDA bytes."""
        physics = self.root / "payloads" / "Physics"
        shared = Sdf.Layer.FindOrOpen(str(physics / "physics.usda"))
        self.assertTrue(shared.Export(str(physics / "physics.usdc")))
        engine = Sdf.Layer.FindOrOpen(str(physics / "physx.usda"))
        engine.subLayerPaths = ["physics.usdc"]
        engine.Save()
        self.stage.Reload()
        self.profile.rules[0].params["stage_name"] = "physics.usdc"
        baseline = AuthoringBaseline.capture(self.stage)
        self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(4.0)
        deltas, plans = self._plan(baseline)
        reviewed = validate_targeted_save(self.stage, baseline, plans, [deltas[0].id])
        result = commit_targeted_save(self.stage, reviewed)
        self.assertEqual(result.failed, ())
        contents = (physics / "physics.usdc").read_bytes()
        self.assertTrue(contents.startswith(b"PXR-USDC"))
        reopened = Usd.Stage.Open(str(self.root / "asset.usda"))
        self.assertEqual(reopened.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Get(), 4.0)

    def test_referenced_scene_occurrence_routes_in_asset_namespace(self) -> None:
        """A scene-root edit maps to its asset child when no stronger asset mask remains."""
        source = self.stage.GetRootLayer()
        source.GetAttributeAtPath("/Robot.physics:mass").ClearInfo("default")
        source.Save()
        scene = Usd.Stage.CreateNew(str(self.root / "scene.usda"))
        selected = scene.DefinePrim("/World/Left", "Xform")
        selected.GetReferences().AddReference("asset.usda")
        scene.GetRootLayer().Save()
        baseline = AuthoringBaseline.capture(scene)
        selected.GetAttribute("physics:mass").Set(5.0)
        deltas = collect_authored_deltas(scene, baseline)
        plans = plan_targeted_save(scene, baseline, deltas, self.profile)
        candidate = next(plan for plan in plans if plan.delta.field == "attributeSpec")
        self.assertEqual(candidate.status, "ready")
        self.assertEqual(candidate.target_spec_path, "/Robot.physics:mass")
        reviewed = validate_targeted_save(scene, baseline, plans, [candidate.delta.id])
        result = commit_targeted_save(scene, reviewed)
        self.assertEqual(result.failed, ())
        self.assertEqual(selected.GetAttribute("physics:mass").Get(), 5.0)
        reopened = Usd.Stage.Open(str(self.root / "scene.usda"))
        self.assertEqual(reopened.GetPrimAtPath("/World/Left").GetAttribute("physics:mass").Get(), 5.0)

    def test_referenced_scene_edit_detects_masking_asset_default(self) -> None:
        """Do not save a child value hidden by a preexisting asset interface default."""
        scene = Usd.Stage.CreateNew(str(self.root / "scene.usda"))
        selected = scene.DefinePrim("/World/Left", "Xform")
        selected.GetReferences().AddReference("asset.usda")
        scene.GetRootLayer().Save()
        baseline = AuthoringBaseline.capture(scene)
        selected.GetAttribute("physics:mass").Set(5.0)
        deltas = collect_authored_deltas(scene, baseline)
        plans = plan_targeted_save(scene, baseline, deltas, self.profile)
        candidate = next(plan for plan in plans if plan.delta.field == "attributeSpec")
        self.assertEqual(candidate.status, "unresolved")
        self.assertIn("mask", candidate.reason)

    def test_override_may_select_any_active_mapped_asset_layer(self) -> None:
        """Explicit choices may use engine or base while preserving exact mapping."""
        baseline = AuthoringBaseline.capture(self.stage)
        self.stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(2.0)
        deltas, plans = self._plan(baseline)
        selected = [deltas[0].id]
        for target in (
            str(self.root / "payloads" / "Physics" / "physx.usda"),
            str(self.root / "base.usda"),
        ):
            with self.subTest(target=target):
                reviewed = validate_targeted_save(
                    self.stage, baseline, plans, selected, overrides={selected[0]: target}
                )
                self.assertEqual(reviewed.selected[0].target_layer_identifier, Sdf.Layer.Find(target).identifier)


if __name__ == "__main__":
    unittest.main()
