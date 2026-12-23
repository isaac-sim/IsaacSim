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

"""Plain USD regression coverage for transfer, variant and feature operations."""

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from isaacsim.asset.transformer.authoring.edit_transaction import EditConflictError
from isaacsim.asset.transformer.authoring.feature_layer import (
    commit_feature_layer,
    plan_feature_layer,
)
from isaacsim.asset.transformer.authoring.opinion_transfer import (
    commit_opinion_transfer,
    plan_opinion_transfer,
)
from isaacsim.asset.transformer.authoring.variant_preview import (
    VariantPreview,
    persist_variant_selection,
)
from pxr import Sdf, Usd


class TestOpinionTransfer(unittest.TestCase):
    """Move exact source specs through renamed, repeated references."""

    def setUp(self) -> None:
        """Make two occurrences of a source with metadata and relationship list ops."""
        self.source = Usd.Stage.CreateInMemory("transfer-source.usda")
        robot = self.source.DefinePrim("/Robot", "Xform")
        self.source.SetDefaultPrim(robot)
        self.source.DefinePrim("/Robot/Body", "Xform")
        attr = robot.CreateAttribute("mass", Sdf.ValueTypeNames.Float)
        attr.Set(1.0)
        attr.SetMetadata("documentation", "keep exact metadata")
        rel = robot.CreateRelationship("body")
        rel.SetTargets([Sdf.Path("/Robot/Body")])
        self.scene = Usd.Stage.CreateInMemory("transfer-scene.usda")
        for name in ("Left", "Right"):
            self.scene.DefinePrim(f"/World/{name}", "Xform").GetReferences().AddReference(
                self.source.GetRootLayer().identifier
            )
        self.source_layer = self.source.GetRootLayer()
        self.destination = self.scene.GetRootLayer()

    def test_move_maps_path_and_preserves_metadata_with_undo(self) -> None:
        """Move into one occurrence and restore both layers on one undo."""
        source_before = self.source_layer.ExportToString()
        destination_before = self.destination.ExportToString()
        plan = plan_opinion_transfer(
            self.scene,
            "/World/Left",
            "mass",
            self.source_layer.identifier,
            self.destination.identifier,
        )
        self.assertEqual(
            (plan.source_spec_path, plan.destination_spec_path),
            ("/Robot.mass", "/World/Left.mass"),
        )
        undo = commit_opinion_transfer(self.scene, plan)
        self.assertIsNone(self.source_layer.GetAttributeAtPath("/Robot.mass"))
        self.assertEqual(
            self.destination.GetAttributeAtPath("/World/Left.mass").GetInfo("documentation"),
            "keep exact metadata",
        )
        self.assertEqual(self.scene.GetPrimAtPath("/World/Left").GetAttribute("mass").Get(), 1.0)
        undo.undo()
        self.assertEqual(self.source_layer.ExportToString(), source_before)
        self.assertEqual(self.destination.ExportToString(), destination_before)
        undo.redo()
        self.assertIsNone(self.source_layer.GetAttributeAtPath("/Robot.mass"))

    def test_transfer_commit_checks_whole_stage_once_and_revalidates_site(self) -> None:
        """Commit reuses snapshots but still checks full context and exact mapping."""
        plan = plan_opinion_transfer(
            self.scene,
            "/World/Left",
            "mass",
            self.source_layer.identifier,
            self.destination.identifier,
            mode="copy",
        )
        from isaacsim.asset.transformer.authoring import opinion_transfer

        digest = opinion_transfer._context_digest
        with patch.object(opinion_transfer, "_context_digest", wraps=digest) as checked:
            commit_opinion_transfer(self.scene, plan)
        self.assertEqual(checked.call_count, 1)
        self.assertEqual(self.destination.GetAttributeAtPath("/World/Left.mass").default, 1.0)

    def test_copy_remaps_relationship_list_and_keeps_source(self) -> None:
        """Copy a relationship target into the local scene namespace."""
        plan = plan_opinion_transfer(
            self.scene,
            "/World/Left",
            "body",
            self.source_layer.identifier,
            self.destination.identifier,
            mode="copy",
        )
        self.assertEqual(plan.mapped_path_lists[0][2], ("/World/Left/Body",))
        commit_opinion_transfer(self.scene, plan)
        copied = self.destination.GetRelationshipAtPath("/World/Left.body")
        self.assertEqual(tuple(map(str, copied.targetPathList.explicitItems)), ("/World/Left/Body",))
        self.assertIsNotNone(self.source_layer.GetRelationshipAtPath("/Robot.body"))

    def test_conflict_stale_permissions_and_ambiguous_sites(self) -> None:
        """Reject a preexisting opinion, stale plan and denied host policy."""
        self.scene.GetPrimAtPath("/World/Left").CreateAttribute("mass", Sdf.ValueTypeNames.Float).Set(5)
        conflict = plan_opinion_transfer(
            self.scene,
            "/World/Left",
            "mass",
            self.source_layer.identifier,
            self.destination.identifier,
        )
        self.assertTrue(conflict.destination_conflict)
        with self.assertRaisesRegex(EditConflictError, "already exists"):
            commit_opinion_transfer(self.scene, conflict)
        self.destination.GetPrimAtPath("/World/Left").RemoveProperty(
            self.destination.GetAttributeAtPath("/World/Left.mass")
        )
        plan = plan_opinion_transfer(
            self.scene,
            "/World/Left",
            "mass",
            self.source_layer.identifier,
            self.destination.identifier,
        )
        self.scene.DefinePrim("/World/New", "Xform")
        with self.assertRaisesRegex(EditConflictError, "changed since preview"):
            commit_opinion_transfer(self.scene, plan)
        with self.assertRaisesRegex(EditConflictError, "not editable"):
            plan_opinion_transfer(
                self.scene,
                "/World/Left",
                "mass",
                self.source_layer.identifier,
                self.destination.identifier,
                can_edit=lambda _: False,
            )

    def test_explicit_override_replaces_only_destination_property_and_undoes(self) -> None:
        """Override replaces one existing spec and preserves its exact undo image."""
        local = self.scene.GetPrimAtPath("/World/Left")
        local.CreateAttribute("mass", Sdf.ValueTypeNames.Float).Set(5.0)
        local.CreateAttribute("unrelated", Sdf.ValueTypeNames.Float).Set(99.0)
        self.destination.GetAttributeAtPath("/World/Left.mass").documentation = "old metadata"
        before_source = self.source_layer.ExportToString()
        before_destination = self.destination.ExportToString()
        ordinary = plan_opinion_transfer(
            self.scene,
            "/World/Left",
            "mass",
            self.source_layer.identifier,
            self.destination.identifier,
            mode="copy",
        )
        self.assertTrue(ordinary.destination_conflict)
        self.assertFalse(ordinary.overwrite_existing)
        with self.assertRaisesRegex(EditConflictError, "already exists"):
            commit_opinion_transfer(self.scene, ordinary)
        plan = plan_opinion_transfer(
            self.scene,
            "/World/Left",
            "mass",
            self.source_layer.identifier,
            self.destination.identifier,
            mode="copy",
            overwrite_existing=True,
        )
        self.assertTrue(plan.destination_conflict)
        self.assertTrue(plan.overwrite_existing)
        undo = commit_opinion_transfer(self.scene, plan)
        copied = self.destination.GetAttributeAtPath("/World/Left.mass")
        self.assertEqual(copied.default, 1.0)
        self.assertEqual(copied.documentation, "keep exact metadata")
        self.assertEqual(self.destination.GetAttributeAtPath("/World/Left.unrelated").default, 99.0)
        self.assertEqual(self.source_layer.ExportToString(), before_source)
        undo.undo()
        self.assertEqual(self.source_layer.ExportToString(), before_source)
        self.assertEqual(self.destination.ExportToString(), before_destination)
        undo.redo()
        self.assertEqual(self.destination.GetAttributeAtPath("/World/Left.mass").default, 1.0)

    def test_override_move_failure_restores_existing_destination_and_source(self) -> None:
        """Failure after destination removal restores both exact layer images."""
        self.scene.GetPrimAtPath("/World/Left").CreateAttribute("mass", Sdf.ValueTypeNames.Float).Set(5.0)
        before_source = self.source_layer.ExportToString()
        before_destination = self.destination.ExportToString()
        plan = plan_opinion_transfer(
            self.scene,
            "/World/Left",
            "mass",
            self.source_layer.identifier,
            self.destination.identifier,
            mode="move",
            overwrite_existing=True,
        )
        with patch(
            "isaacsim.asset.transformer.authoring.opinion_transfer.Sdf.CopySpec",
            side_effect=RuntimeError("injected override copy failure"),
        ):
            with self.assertRaisesRegex(RuntimeError, "injected override copy failure"):
                commit_opinion_transfer(self.scene, plan)
        self.assertEqual(self.source_layer.ExportToString(), before_source)
        self.assertEqual(self.destination.ExportToString(), before_destination)
        with self.assertRaisesRegex(EditConflictError, "not editable"):
            commit_opinion_transfer(self.scene, plan, can_edit=lambda _: False)
        self.destination.GetAttributeAtPath("/World/Left.mass").default = 7.0
        with self.assertRaisesRegex(EditConflictError, "changed since preview"):
            commit_opinion_transfer(self.scene, plan)

    def test_copy_failure_restores_created_ancestors(self) -> None:
        """A write failure after ancestor creation leaves both layers byte-identical."""
        before_destination = self.destination.ExportToString()
        self.source.GetPrimAtPath("/Robot/Body").CreateAttribute("visibility", Sdf.ValueTypeNames.Token).Set(
            "invisible"
        )
        plan = plan_opinion_transfer(
            self.scene,
            "/World/Left/Body",
            "visibility",
            self.source_layer.identifier,
            self.destination.identifier,
        )
        before_source = self.source_layer.ExportToString()
        with patch(
            "isaacsim.asset.transformer.authoring.opinion_transfer.Sdf.CopySpec",
            side_effect=RuntimeError("fault"),
        ):
            with self.assertRaisesRegex(RuntimeError, "fault"):
                commit_opinion_transfer(self.scene, plan)
        self.assertEqual(self.source_layer.ExportToString(), before_source)
        self.assertEqual(self.destination.ExportToString(), before_destination)
        self.assertIsNone(self.destination.GetPrimAtPath("/World/Left/Body"))

    def test_relative_relationship_target_is_canonicalized_and_mapped(self) -> None:
        """USD canonicalizes a relative target before transfer and it maps safely."""
        spec = self.source_layer.GetRelationshipAtPath("/Robot.body")
        spec.targetPathList.explicitItems = [Sdf.Path("Body")]
        plan = plan_opinion_transfer(
            self.scene,
            "/World/Left",
            "body",
            self.source_layer.identifier,
            self.destination.identifier,
        )
        self.assertEqual(plan.mapped_path_lists[0][2], ("/World/Left/Body",))

    def test_relative_asset_paths_reject_cross_directory(self) -> None:
        """Copying an asset-valued opinion across anchors fails before mutation."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "a").mkdir()
            (root / "b").mkdir()
            source = Usd.Stage.CreateNew(str(root / "a" / "asset.usda"))
            prim = source.DefinePrim("/Robot", "Xform")
            source.SetDefaultPrim(prim)
            prim.CreateAttribute("texture", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath("texture.png"))
            prim.CreateAttribute("textures", Sdf.ValueTypeNames.AssetArray).Set(
                Sdf.AssetPathArray([Sdf.AssetPath("texture.png")])
            )
            source.GetRootLayer().Save()
            scene = Usd.Stage.CreateNew(str(root / "b" / "scene.usda"))
            scene.DefinePrim("/World/Robot", "Xform").GetReferences().AddReference(source.GetRootLayer().identifier)
            scene.GetRootLayer().Save()
            with self.assertRaisesRegex(EditConflictError, "Relative asset path"):
                plan_opinion_transfer(
                    scene,
                    "/World/Robot",
                    "texture",
                    source.GetRootLayer().identifier,
                    scene.GetRootLayer().identifier,
                )
            with self.assertRaisesRegex(EditConflictError, "Relative asset path"):
                plan_opinion_transfer(
                    scene,
                    "/World/Robot",
                    "textures",
                    source.GetRootLayer().identifier,
                    scene.GetRootLayer().identifier,
                )


class TestVariantAndFeature(unittest.TestCase):
    """Check session-only previews and file-backed optional feature creation."""

    def _make_feature_package(self, root: Path) -> Usd.Stage:
        """Create a structurally eligible, file-backed physics asset package.

        Args:
            root: Directory in which the asset package is built.

        Returns:
            Open stage for the created package.
        """
        base = Usd.Stage.CreateNew(str(root / "base.usda"))
        base.SetDefaultPrim(base.DefinePrim("/Robot", "Xform"))
        base.GetRootLayer().Save()
        shared = Sdf.Layer.CreateNew(str(root / "physics.usda"))
        Sdf.AttributeSpec(
            Sdf.CreatePrimInLayer(shared, "/Robot"),
            "physics:mass",
            Sdf.ValueTypeNames.Float,
        )
        shared.Save()
        engine = Usd.Stage.CreateNew(str(root / "physx.usda"))
        engine.SetDefaultPrim(engine.DefinePrim("/Robot", "Xform"))
        engine.GetRootLayer().subLayerPaths.append("physics.usda")
        engine.GetRootLayer().Save()
        package = Usd.Stage.CreateNew(str(root / "robot.usda"))
        robot = package.DefinePrim("/Robot", "Xform")
        package.SetDefaultPrim(robot)
        robot.GetReferences().AddReference("base.usda")
        variants = robot.GetVariantSets().AddVariantSet("Physics")
        variants.AddVariant("None")
        variants.AddVariant("PhysX")
        variants.SetVariantSelection("PhysX")
        with variants.GetVariantEditContext():
            robot.GetPayloads().AddPayload("physx.usda")
        variants.ClearVariantSelection()
        package.GetRootLayer().Save()
        return package

    def test_preview_restores_prior_session_and_persist_is_separate(self) -> None:
        """Preview changes composed selection only for the context lifetime."""
        stage = Usd.Stage.CreateInMemory()
        prim = stage.DefinePrim("/Robot", "Xform")
        variants = prim.GetVariantSets().AddVariantSet("Physics")
        for name in ("None", "PhysX"):
            variants.AddVariant(name)
        session_before = stage.GetSessionLayer().ExportToString()
        with VariantPreview(stage, "/Robot") as preview:
            self.assertEqual(preview.names, ("None", "PhysX"))
            preview.preview("PhysX")
            self.assertEqual(variants.GetVariantSelection(), "PhysX")
        self.assertEqual(stage.GetSessionLayer().ExportToString(), session_before)
        self.assertEqual(variants.GetVariantSelection(), "")
        undo = persist_variant_selection(stage, "/Robot", "Physics", "None", stage.GetRootLayer().identifier)
        self.assertEqual(variants.GetVariantSelection(), "None")
        undo.undo(stage.GetRootLayer())
        self.assertEqual(variants.GetVariantSelection(), "")

    def test_feature_creates_switchable_payload_without_support_arcs(self) -> None:
        """Saved package and feature reopen with the optional variant payload."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            stage = self._make_feature_package(root)
            feature_path = root / "gripper.usda"
            plan = plan_feature_layer(
                stage,
                "/Robot",
                stage.GetRootLayer().identifier,
                str(feature_path),
                "gripper",
                temporary_support_layers=(str(root / "temporary.usda"),),
            )
            self.assertFalse(feature_path.exists())
            commit_feature_layer(stage, plan)
            self.assertTrue(feature_path.exists())
            reopened = Usd.Stage.Open(str(root / "robot.usda"))
            self.assertIn("Features", reopened.GetPrimAtPath("/Robot").GetVariantSets().GetNames())
            assert reopened.GetPrimAtPath("/Robot").GetVariantSet("Features").SetVariantSelection("gripper")
            self.assertTrue(reopened.GetPrimAtPath("/Robot").IsLoaded())
            self.assertNotIn("temporary.usda", reopened.GetRootLayer().ExportToString())
            self.assertEqual(Sdf.Layer.FindOrOpen(str(feature_path)).defaultPrim, "Feature")

    def test_feature_rejects_dirty_package_and_existing_output(self) -> None:
        """Do not serialize unrelated pending package edits or replace an output file."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            stage = self._make_feature_package(root)
            output = root / "feature.usda"
            output.touch()
            with self.assertRaises(EditConflictError):
                plan_feature_layer(
                    stage,
                    "/Robot",
                    stage.GetRootLayer().identifier,
                    str(output),
                    "feature",
                )
            output.unlink()
            stage.DefinePrim("/Robot/Pending", "Xform")
            with self.assertRaisesRegex(EditConflictError, "clean"):
                plan_feature_layer(
                    stage,
                    "/Robot",
                    stage.GetRootLayer().identifier,
                    str(output),
                    "feature",
                )

    def test_preview_preserves_other_session_edits_and_prior_opinion(self) -> None:
        """Restoring a preview touches only its variant field."""
        stage = Usd.Stage.CreateInMemory()
        prim = stage.DefinePrim("/Robot", "Xform")
        variants = prim.GetVariantSets().AddVariantSet("Physics")
        variants.AddVariant("None")
        variants.AddVariant("PhysX")
        session_spec = Sdf.CreatePrimInLayer(stage.GetSessionLayer(), "/Robot")
        session_spec.variantSelections["Physics"] = "None"
        with VariantPreview(stage, "/Robot") as preview:
            preview.preview("PhysX")
            stage.GetSessionLayer().comment = "unrelated session edit"
        self.assertEqual(session_spec.variantSelections["Physics"], "None")
        self.assertEqual(stage.GetSessionLayer().comment, "unrelated session edit")

    def test_feature_rejects_external_revision_and_save_policy(self) -> None:
        """A changed package file or denied save cannot be overwritten."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            stage = self._make_feature_package(root)
            output = root / "feature.usda"
            package_path = root / "robot.usda"
            package_path.chmod(0o444)
            with self.assertRaisesRegex(EditConflictError, "save permission"):
                plan_feature_layer(
                    stage,
                    "/Robot",
                    stage.GetRootLayer().identifier,
                    str(output),
                    "feature",
                )
            package_path.chmod(0o644)
            with self.assertRaisesRegex(EditConflictError, "save permission"):
                plan_feature_layer(
                    stage,
                    "/Robot",
                    stage.GetRootLayer().identifier,
                    str(output),
                    "feature",
                    can_save=lambda _: False,
                )
            plan = plan_feature_layer(stage, "/Robot", stage.GetRootLayer().identifier, str(output), "feature")
            changed = package_path.read_bytes() + b"\n# external revision\n"
            package_path.write_bytes(changed)
            with self.assertRaisesRegex(EditConflictError, "changed since preview"):
                commit_feature_layer(stage, plan)
            self.assertEqual(package_path.read_bytes(), changed)
            self.assertFalse(output.exists())

    def test_feature_rejects_noneligible_packages(self) -> None:
        """Feature wiring requires a recognized source asset package."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            legacy = Usd.Stage.CreateNew(str(root / "legacy.usda"))
            legacy.SetDefaultPrim(legacy.DefinePrim("/Robot", "Xform"))
            legacy.GetRootLayer().Save()
            with self.assertRaisesRegex(EditConflictError, "eligible"):
                plan_feature_layer(
                    legacy,
                    "/Robot",
                    legacy.GetRootLayer().identifier,
                    str(root / "feature.usda"),
                    "feature",
                )

    def test_feature_preserves_package_format_and_creates_crate_output(self) -> None:
        """USDC and both USD encodings remain valid after feature connection."""
        for package_suffix, package_format in ((".usdc", "usdc"), (".usd", "usda"), (".usd", "usdc")):
            with self.subTest(package_suffix=package_suffix, package_format=package_format):
                with tempfile.TemporaryDirectory() as directory:
                    source = package = reopened = None
                    try:
                        root = Path(directory)
                        source = self._make_feature_package(root)
                        package_path = root / f"package{package_suffix}"
                        self.assertTrue(
                            source.GetRootLayer().Export(str(package_path), args={"format": package_format})
                        )
                        package = Usd.Stage.Open(str(package_path))
                        output = root / "gripper.usdc"
                        mode_before = package_path.stat().st_mode & 0o777
                        plan = plan_feature_layer(
                            package, "/Robot", package.GetRootLayer().identifier, str(output), "gripper"
                        )
                        commit_feature_layer(package, plan)
                        self.assertEqual(package_path.stat().st_mode & 0o777, mode_before)
                        self.assertEqual(package_path.read_bytes().startswith(b"PXR-USDC"), package_format == "usdc")
                        self.assertTrue(output.read_bytes().startswith(b"PXR-USDC"))
                        reopened = Usd.Stage.Open(str(package_path))
                        variant = reopened.GetPrimAtPath("/Robot").GetVariantSet("Features")
                        self.assertTrue(variant.SetVariantSelection("gripper"))
                        self.assertTrue(reopened.GetPrimAtPath("/Robot").IsLoaded())
                        self.assertEqual(Sdf.Layer.FindOrOpen(str(output)).defaultPrim, "Feature")
                        self.assertNotIn("temporary", reopened.GetRootLayer().ExportToString())
                    finally:
                        # Composed stages keep crate files mapped until released.
                        source = package = reopened = None

    def test_crate_feature_recovery_retains_referenced_output(self) -> None:
        """A post-replace crate fault keeps the referenced new crate for recovery."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = self._make_feature_package(root)
            package_path = root / "package.usdc"
            self.assertTrue(source.GetRootLayer().Export(str(package_path), args={"format": "usdc"}))
            package = Usd.Stage.Open(str(package_path))
            output = root / "feature.usdc"
            plan = plan_feature_layer(package, "/Robot", package.GetRootLayer().identifier, str(output), "feature")
            from isaacsim.asset.transformer.authoring import feature_layer

            replace = feature_layer._replace_package

            def replace_then_fail(path: Path, expected: str, content: bytes) -> None:
                replace(path, expected, content)
                raise RuntimeError("fault after crate replacement")

            with patch.object(feature_layer, "_replace_package", side_effect=replace_then_fail):
                with self.assertRaisesRegex(EditConflictError, "retain feature for recovery"):
                    commit_feature_layer(package, plan)
            self.assertTrue(package_path.read_bytes().startswith(b"PXR-USDC"))
            self.assertTrue(output.read_bytes().startswith(b"PXR-USDC"))
            self.assertIn("feature.usdc", Sdf.Layer.FindOrOpen(str(package_path)).ExportToString())
            self.assertEqual(Sdf.Layer.FindOrOpen(str(output)).defaultPrim, "Feature")

    def test_feature_uncertain_package_write_keeps_feature_for_recovery(self) -> None:
        """A post-replace fault keeps a referenced feature and reports recovery."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            stage = self._make_feature_package(root)
            output = root / "feature.usda"
            plan = plan_feature_layer(stage, "/Robot", stage.GetRootLayer().identifier, str(output), "feature")
            from isaacsim.asset.transformer.authoring import feature_layer

            replace = feature_layer._replace_package

            def replace_then_fail(path: Path, expected: str, content: bytes) -> None:
                replace(path, expected, content)
                raise RuntimeError("fault after package replacement")

            with patch.object(feature_layer, "_replace_package", side_effect=replace_then_fail):
                with self.assertRaisesRegex(EditConflictError, "retain feature for recovery"):
                    commit_feature_layer(stage, plan)
            self.assertTrue(output.exists())
            self.assertIn("feature.usda", (root / "robot.usda").read_text())

    def test_feature_failed_package_write_removes_only_owned_feature(self) -> None:
        """A failed package write leaves the original package and no orphan output."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            stage = self._make_feature_package(root)
            output = root / "feature.usda"
            plan = plan_feature_layer(stage, "/Robot", stage.GetRootLayer().identifier, str(output), "feature")
            package_before = (root / "robot.usda").read_bytes()
            with patch(
                "isaacsim.asset.transformer.authoring.feature_layer._replace_package",
                side_effect=RuntimeError("injected package failure"),
            ):
                with self.assertRaisesRegex(RuntimeError, "injected package failure"):
                    commit_feature_layer(stage, plan)
            self.assertEqual((root / "robot.usda").read_bytes(), package_before)
            self.assertFalse(output.exists())


if __name__ == "__main__":
    unittest.main()
