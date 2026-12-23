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

"""Save delta collection skips only verified clean images and remains revision-safe."""

import dataclasses
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from isaacsim.asset.transformer.authoring.targeted_save import (
    AuthoringBaseline,
    collect_authored_deltas,
    collect_authored_deltas_iter,
)
from pxr import Sdf, Usd


class TestDeltaCollectionCache(unittest.TestCase):
    """Exercise field comparison with plain USD layers and exact before-images."""

    def setUp(self) -> None:
        """Build a persisted root and an unrelated heavy sublayer."""
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.directory = Path(temporary.name)
        geometry = Usd.Stage.CreateNew(str(self.directory / "geometry.usda"))
        mesh = geometry.DefinePrim("/Robot/Mesh", "Mesh")
        mesh.CreateAttribute("points", Sdf.ValueTypeNames.Float3Array).Set([(float(i), 1.0, 2.0) for i in range(2000)])
        geometry.GetRootLayer().Save()
        self.stage = Usd.Stage.CreateNew(str(self.directory / "asset.usda"))
        self.stage.DefinePrim("/Robot", "Xform")
        self.stage.GetRootLayer().subLayerPaths.append("geometry.usda")
        self.stage.GetRootLayer().Save()
        self.geometry = Sdf.Layer.FindOrOpen(str(self.directory / "geometry.usda"))

    def test_live_capture_handles_properties_in_inactive_variants(self) -> None:
        """Variant-owned attributes and relationships do not break live checkpoints."""
        prim = self.stage.GetPrimAtPath("/Robot")
        variants = prim.GetVariantSets().AddVariantSet("Physics")
        for variant in ("physx", "mujoco"):
            variants.AddVariant(variant)
            variants.SetVariantSelection(variant)
            with variants.GetVariantEditContext():
                prim.CreateAttribute("test:value", Sdf.ValueTypeNames.Float).Set(2.5)
                prim.CreateRelationship("test:target").SetTargets(["/Robot/Mesh"])
        layer = self.stage.GetRootLayer()
        before = layer.ExportToString()
        baseline = AuthoringBaseline.capture_live(self.stage)
        self.assertEqual(layer.ExportToString(), before)
        self.assertEqual(dict(baseline.review_layer_text)[layer.identifier], before)
        comparison = Sdf.Layer.CreateAnonymous("comparison.usda")
        comparison.ImportFromString(dict(baseline.layer_text)[layer.identifier])
        for variant in ("physx", "mujoco"):
            for property_name in ("test:value", "test:target"):
                self.assertIsNone(comparison.GetPropertyAtPath(f"/Robot{{Physics={variant}}}.{property_name}"))

    def test_verified_clean_layer_skips_clone_and_traversal(self) -> None:
        """A persisted image equal to live USD requires no repeated geometry scan."""
        baseline = AuthoringBaseline.capture(self.stage)
        subset = dataclasses.replace(
            baseline, layer_text=((self.geometry.identifier, dict(baseline.layer_text)[self.geometry.identifier]),)
        )
        self.assertIn(self.geometry.identifier, dict(subset.verified_clean_tokens))
        with mock.patch(
            "isaacsim.asset.transformer.authoring.targeted_save._clone", side_effect=AssertionError("cloned")
        ):
            self.assertEqual(collect_authored_deltas(self.stage, subset), ())

    def test_direct_sdf_edit_invalidates_clean_token(self) -> None:
        """A live layer change must enter exact diff even without an ObjectsChanged notice."""
        baseline = AuthoringBaseline.capture(self.stage)
        spec = self.geometry.GetPrimAtPath("/Robot/Mesh")
        spec.SetInfo("documentation", "changed directly")
        deltas = collect_authored_deltas(self.stage, baseline)
        self.assertTrue(any(delta.field == "documentation" for delta in deltas))

    def test_external_revision_before_capture_does_not_verify_clean(self) -> None:
        """An external stored change cannot seed a false clean-image fast path."""
        external = Sdf.Layer.OpenAsAnonymous(str(self.directory / "geometry.usda"))
        external.GetPrimAtPath("/Robot/Mesh").SetInfo("documentation", "external revision")
        self.assertTrue(external.Export(str(self.directory / "geometry.usda")))
        baseline = AuthoringBaseline.capture(self.stage)
        self.assertNotIn(self.geometry.identifier, dict(baseline.verified_clean_tokens))
        self.assertTrue(any(delta.field == "documentation" for delta in collect_authored_deltas(self.stage, baseline)))

    def test_reload_invalidates_verified_token(self) -> None:
        """A layer reload after an external replacement cannot reuse the clean image."""
        baseline = AuthoringBaseline.capture(self.stage)
        external = Sdf.Layer.OpenAsAnonymous(str(self.directory / "geometry.usda"))
        external.GetPrimAtPath("/Robot/Mesh").SetInfo("documentation", "replaced on disk")
        self.assertTrue(external.Export(str(self.directory / "geometry.usda")))
        self.assertTrue(self.geometry.Reload(force=True))
        self.assertTrue(any(delta.field == "documentation" for delta in collect_authored_deltas(self.stage, baseline)))

    def test_intentional_new_prim_metadata_remains_visible(self) -> None:
        """A new prim's authored documentation remains an independent change."""
        baseline = AuthoringBaseline.capture(self.stage)
        new_prim = Sdf.CreatePrimInLayer(self.stage.GetRootLayer(), "/Robot/NewBody")
        new_prim.specifier = Sdf.SpecifierOver
        new_prim.SetInfo("documentation", "intentional author note")
        new_attribute = Sdf.AttributeSpec(new_prim, "physics:mass", Sdf.ValueTypeNames.Float)
        new_attribute.default = 50.0
        fields = {delta.field: delta.status for delta in collect_authored_deltas(self.stage, baseline)}
        self.assertEqual(fields["documentation"], "candidate")
        self.assertEqual(fields["attributeSpec"], "candidate")

    def test_joint_inspector_declarations_do_not_expose_parent_overs(self) -> None:
        """Selection-generated declarations stay hidden while real edits remain visible."""
        baseline = AuthoringBaseline.capture(self.stage)
        joint = self.stage.OverridePrim("/Robot/Link/Joint")
        for name, value_type in (
            ("isaac:actuator", Sdf.ValueTypeNames.BoolArray),
            ("isaac:NameOverride", Sdf.ValueTypeNames.String),
            ("isaac:physics:DofOffsetOpOrder", Sdf.ValueTypeNames.TokenArray),
        ):
            joint.CreateAttribute(name, value_type).SetDisplayName(name)
        self.assertEqual(collect_authored_deltas(self.stage, baseline), ())

        joint.GetAttribute("isaac:NameOverride").Set("elbow")
        joint.SetDocumentation("User-authored joint notes")
        fields = {(delta.spec_path, delta.field) for delta in collect_authored_deltas(self.stage, baseline)}
        self.assertEqual(
            fields,
            {
                ("/Robot/Link/Joint.isaac:NameOverride", "attributeSpec"),
                ("/Robot/Link/Joint", "documentation"),
                ("/Robot/Link/Joint", "specifier"),
            },
        )

    def test_dirty_layer_iterator_yields_bounded_batches(self) -> None:
        """A large edited layer yields between groups of spec paths."""
        baseline = AuthoringBaseline.capture(self.stage)
        root = self.stage.GetRootLayer()
        for index in range(135):
            Sdf.CreatePrimInLayer(root, f"/Robot/Extra{index}")
        batches = list(collect_authored_deltas_iter(self.stage, baseline))
        self.assertGreaterEqual(len(batches), 3)
        self.assertEqual(
            tuple(delta for batch in batches for delta in batch), collect_authored_deltas(self.stage, baseline)
        )
        self.assertTrue(any(batch for batch in batches))

    def test_new_mass_attribute_reports_one_actionable_value(self) -> None:
        """Required type/custom/variability fields travel with the new value."""
        baseline = AuthoringBaseline.capture(self.stage)
        self.stage.GetPrimAtPath("/Robot").CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).Set(50.0)
        deltas = collect_authored_deltas(self.stage, baseline)
        root_deltas = [delta for delta in deltas if delta.layer_identifier == self.stage.GetRootLayer().identifier]
        self.assertEqual([(delta.field, delta.status) for delta in root_deltas], [("attributeSpec", "candidate")])

    def test_inherited_child_mass_reports_only_value_not_generated_over(self) -> None:
        """Writing an inherited child value does not present its empty over as an edit."""
        base = Usd.Stage.CreateNew(str(self.directory / "base.usda"))
        root = base.DefinePrim("/BaseRobot", "Xform")
        base.SetDefaultPrim(root)
        base.DefinePrim("/BaseRobot/Body", "Xform").CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).Set(1.0)
        base.GetRootLayer().Save()
        self.stage.GetPrimAtPath("/Robot").GetReferences().AddReference("base.usda")
        self.stage.GetRootLayer().Save()
        baseline = AuthoringBaseline.capture(self.stage)
        self.stage.GetPrimAtPath("/Robot/Body").GetAttribute("physics:mass").Set(50.0)
        root_deltas = [
            delta
            for delta in collect_authored_deltas(self.stage, baseline)
            if delta.layer_identifier == self.stage.GetRootLayer().identifier
        ]
        self.assertEqual([(delta.field, delta.status) for delta in root_deltas], [("attributeSpec", "candidate")])

    def test_existing_attribute_metadata_joins_value_unit(self) -> None:
        """A deliberate metadata edit is reviewed with its attribute value."""
        attribute = self.stage.GetPrimAtPath("/Robot").CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float)
        attribute.Set(1.0)
        self.stage.GetRootLayer().Save()
        baseline = AuthoringBaseline.capture(self.stage)
        attribute.Set(2.0)
        attribute.SetDocumentation("artist note")
        fields = {delta.field: delta.status for delta in collect_authored_deltas(self.stage, baseline)}
        self.assertEqual(fields["attributeSpec"], "candidate")
        self.assertNotIn("documentation", fields)

    def test_attribute_metadata_alone_is_not_reviewable_data(self) -> None:
        """Only a changed default makes a full-spec row with accompanying metadata."""
        attribute = self.stage.GetPrimAtPath("/Robot").CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float)
        attribute.Set(1.0)
        self.stage.GetRootLayer().Save()
        baseline = AuthoringBaseline.capture(self.stage)
        attribute.SetDisplayName("Measured mass")
        attribute.SetDocumentation("artist note")
        self.assertFalse(
            any(delta.spec_path == "/Robot.physics:mass" for delta in collect_authored_deltas(self.stage, baseline))
        )
        attribute.Set(1.0)
        self.assertFalse(
            any(delta.spec_path == "/Robot.physics:mass" for delta in collect_authored_deltas(self.stage, baseline))
        )
        attribute.Set(2.0)
        units = [
            delta for delta in collect_authored_deltas(self.stage, baseline) if delta.spec_path == "/Robot.physics:mass"
        ]
        self.assertEqual([(unit.field, unit.status) for unit in units], [("attributeSpec", "candidate")])
        self.assertIn("Measured mass", units[0].after_text)
        self.assertIn("artist note", units[0].after_text)

    def test_new_attribute_without_data_is_absent_from_review(self) -> None:
        """Authored declarations and metadata without a value create no row."""
        baseline = AuthoringBaseline.capture(self.stage)
        attribute = self.stage.GetPrimAtPath("/Robot").CreateAttribute("custom:label", Sdf.ValueTypeNames.String)
        attribute.SetDisplayName("Label only")
        self.assertFalse(
            any(delta.spec_path == "/Robot.custom:label" for delta in collect_authored_deltas(self.stage, baseline))
        )

    def test_attribute_data_removal_block_and_connection_remain_visible(self) -> None:
        """Data deletion stays explicit while value blocks and connections remain reviews."""
        attribute = self.stage.GetPrimAtPath("/Robot").CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float)
        attribute.Set(1.0)
        self.stage.GetRootLayer().Save()
        baseline = AuthoringBaseline.capture(self.stage)
        spec = self.stage.GetRootLayer().GetAttributeAtPath("/Robot.physics:mass")
        spec.ClearInfo("default")
        removed = next(
            delta for delta in collect_authored_deltas(self.stage, baseline) if delta.spec_path == "/Robot.physics:mass"
        )
        self.assertEqual((removed.field, removed.status), ("attributeSpec", "unsupported"))
        self.assertIn("Removing authored attribute default", removed.reason)
        attribute.Block()
        blocked = next(
            delta for delta in collect_authored_deltas(self.stage, baseline) if delta.spec_path == "/Robot.physics:mass"
        )
        self.assertEqual((blocked.field, blocked.status), ("attributeSpec", "candidate"))
        attribute.AddConnection("/Robot.physics:mass")
        connected = next(
            delta for delta in collect_authored_deltas(self.stage, baseline) if delta.spec_path == "/Robot.physics:mass"
        )
        self.assertEqual((connected.field, connected.status), ("attributeSpec", "unsupported"))
        self.assertIn("connectionPaths", connected.reason)

    def test_sample_removal_and_data_spec_deletion_remain_visible(self) -> None:
        """Removing authored animation or its whole spec needs explicit review."""
        attribute = self.stage.GetPrimAtPath("/Robot").CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float)
        attribute.Set(3.0, Usd.TimeCode(1.0))
        self.stage.GetRootLayer().Save()
        baseline = AuthoringBaseline.capture(self.stage)
        source = self.stage.GetRootLayer().GetAttributeAtPath("/Robot.physics:mass")
        source.ClearInfo("timeSamples")
        removed = next(
            delta for delta in collect_authored_deltas(self.stage, baseline) if delta.spec_path == "/Robot.physics:mass"
        )
        self.assertEqual((removed.field, removed.status), ("attributeSpec", "unsupported"))
        self.assertIn("timeSamples", removed.reason)
        del self.stage.GetRootLayer().GetPrimAtPath("/Robot").properties["physics:mass"]
        deleted = next(
            delta for delta in collect_authored_deltas(self.stage, baseline) if delta.spec_path == "/Robot.physics:mass"
        )
        self.assertEqual((deleted.field, deleted.status), ("attributeSpec", "unsupported"))
        self.assertIn("Deleting an attribute spec", deleted.reason)

    def test_reference_and_payload_listops_are_stable_without_fast_path(self) -> None:
        """Fresh snapshot wrappers do not create phantom composition deltas."""
        root = self.stage.GetRootLayer()
        robot = root.GetPrimAtPath("/Robot")
        robot.referenceList.prependedItems = [Sdf.Reference("other.usda", "/Other")]
        robot.payloadList.prependedItems = [Sdf.Payload("payload.usda", "/Payload")]
        root.Save()
        baseline = dataclasses.replace(AuthoringBaseline.capture(self.stage), verified_clean_tokens=())
        self.assertEqual(collect_authored_deltas(self.stage, baseline), ())
        robot.referenceList.prependedItems = [Sdf.Reference("different.usda", "/Other")]
        self.assertTrue(any(delta.field == "composition" for delta in collect_authored_deltas(self.stage, baseline)))
