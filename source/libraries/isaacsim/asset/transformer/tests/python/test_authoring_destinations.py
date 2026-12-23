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

"""Destination inventory without composition mutation (F02)."""

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from isaacsim.asset.transformer.authoring.destination_discovery import (
    discover_destination_sites,
)
from pxr import Sdf, Usd


class TestDestinationDiscovery(unittest.TestCase):
    """Show inactive and empty sites without claiming a writable mapping."""

    def setUp(self) -> None:
        """Build a direct and variant physics package in anonymous layers."""
        self.base = Usd.Stage.CreateInMemory("destination-base.usda")
        self.base.SetDefaultPrim(self.base.DefinePrim("/Robot", "Xform"))
        self.shared = Sdf.Layer.CreateAnonymous("destination-shared.usda")
        Sdf.AttributeSpec(
            Sdf.CreatePrimInLayer(self.shared, "/Robot"),
            "physics:mass",
            Sdf.ValueTypeNames.Float,
        )
        self.physx = Usd.Stage.CreateInMemory("destination-physx.usda")
        self.physx.SetDefaultPrim(self.physx.DefinePrim("/Robot", "Xform"))
        self.physx.GetRootLayer().subLayerPaths.append(self.shared.identifier)
        self.mujoco = Usd.Stage.CreateInMemory("destination-mujoco.usda")
        self.mujoco.SetDefaultPrim(self.mujoco.DefinePrim("/Robot", "Xform"))
        self.mujoco.GetRootLayer().subLayerPaths.append(self.shared.identifier)
        self.stage = Usd.Stage.CreateInMemory("destination-interface.usda")
        robot = self.stage.DefinePrim("/Robot", "Xform")
        self.stage.SetDefaultPrim(robot)
        robot.GetReferences().AddReference(self.base.GetRootLayer().identifier)
        variants = robot.GetVariantSets().AddVariantSet("Dynamics")
        for name, engine in (
            ("Off", None),
            ("PhysX", self.physx),
            ("MuJoCo", self.mujoco),
        ):
            variants.AddVariant(name)
            variants.SetVariantSelection(name)
            if engine is not None:
                with variants.GetVariantEditContext():
                    robot.GetPayloads().AddPayload(engine.GetRootLayer().identifier)
        variants.ClearVariantSelection()

    def test_impact_scan_can_be_skipped_without_changing_destination_rows(self) -> None:
        """Fast inventory retains site readiness while omitting expensive impacts."""
        full = discover_destination_sites(self.stage, "/Robot", "physics:mass")
        with patch(
            "isaacsim.asset.transformer.authoring.destination_discovery._impact_paths",
            side_effect=AssertionError("whole-stage impact scan must be skipped"),
        ):
            fast = discover_destination_sites(self.stage, "/Robot", "physics:mass", include_impact_paths=False)
        self.assertTrue(any(row.impact_paths for row in full))
        self.assertTrue(all(not row.impact_paths for row in fast))
        self.assertEqual(
            tuple((row.layer_identifier, row.spec_prim_path, row.state, row.editable) for row in full),
            tuple((row.layer_identifier, row.spec_prim_path, row.state, row.editable) for row in fast),
        )

    def test_inactive_and_selected_sites(self) -> None:
        """Inactive paths remain unmapped; selected package sites are explicit."""
        before = self.stage.GetRootLayer().ExportToString()
        rows = discover_destination_sites(self.stage, "/Robot")
        engines = [row for row in rows if row.role == "engine"]
        self.assertEqual(len(engines), 2)
        self.assertTrue(all(row.state == "inactive" and not row.editable and not row.spec_prim_path for row in engines))
        self.stage.GetPrimAtPath("/Robot").GetVariantSet("Dynamics").SetVariantSelection("PhysX")
        rows = discover_destination_sites(self.stage, "/Robot")
        selected = [row for row in rows if row.layer_identifier == self.physx.GetRootLayer().identifier]
        self.assertEqual(len(selected), 1)
        self.assertEqual(selected[0].state, "active")
        self.assertEqual(selected[0].spec_prim_path, "/Robot")
        self.assertEqual(
            [row.state for row in rows if row.layer_identifier == self.mujoco.GetRootLayer().identifier],
            ["inactive"],
        )
        self.assertNotEqual(self.stage.GetRootLayer().ExportToString(), before)

    def test_recursive_layers_deduplicate_and_follow_nondefault_arc_target(self) -> None:
        """Nested sublayers and inactive variants appear once by full identifier."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "payloads" / "geometry").mkdir(parents=True)
            leaf = Usd.Stage.CreateNew(str(root / "payloads" / "geometry" / "leaf.usda"))
            leaf.SetDefaultPrim(leaf.DefinePrim("/Robot", "Xform"))
            leaf.GetRootLayer().Save()
            geometry = Usd.Stage.CreateNew(str(root / "payloads" / "geometry" / "base.usda"))
            geometry.DefinePrim("/Robot", "Xform").GetReferences().AddReference("leaf.usda")
            geometry.GetRootLayer().Save()
            base = Usd.Stage.CreateNew(str(root / "payloads" / "base.usda"))
            base.SetDefaultPrim(base.DefinePrim("/Other", "Xform"))
            base.DefinePrim("/Robot", "Xform")
            base.GetRootLayer().subLayerPaths.append("geometry/base.usda")
            base.GetRootLayer().Save()
            first = Usd.Stage.CreateNew(str(root / "physx.usda"))
            first.SetDefaultPrim(first.DefinePrim("/Robot", "Xform"))
            first.GetRootLayer().Save()
            second = Usd.Stage.CreateNew((root / "none.usda").as_posix())
            second.SetDefaultPrim(second.DefinePrim("/Robot", "Xform"))
            second.GetRootLayer().Save()
            asset = Usd.Stage.CreateNew(str(root / "robot.usda"))
            robot = asset.DefinePrim("/Robot", "Xform")
            asset.SetDefaultPrim(robot)
            robot.GetReferences().AddReference("payloads/base.usda", "/Robot")
            variants = robot.GetVariantSets().AddVariantSet("Dynamics")
            for name, path in (("PhysX", "physx.usda"), ("None", "none.usda")):
                variants.AddVariant(name)
                variants.SetVariantSelection(name)
                with variants.GetVariantEditContext():
                    robot.GetReferences().AddReference(path)
            variants.SetVariantSelection("PhysX")
            before = asset.GetRootLayer().ExportToString()
            rows = discover_destination_sites(asset, "/Robot", include_impact_paths=False)
            by_id = {row.layer_identifier: row for row in rows}
            self.assertEqual(len(rows), len(by_id))
            for name in (
                "robot.usda",
                "payloads/base.usda",
                "payloads/geometry/base.usda",
                "payloads/geometry/leaf.usda",
                "physx.usda",
                "none.usda",
            ):
                self.assertIn((root / name).as_posix(), by_id)
            self.assertEqual(by_id[(root / "none.usda").as_posix()].state, "inactive")
            self.assertFalse(by_id[(root / "none.usda").as_posix()].editable)
            self.assertTrue(by_id[(root / "payloads/base.usda").as_posix()].editable)
            self.assertEqual(asset.GetRootLayer().ExportToString(), before)

    def test_unloaded_site_and_policy(self) -> None:
        """Unloaded engine sites cannot be edited; host policy can protect active sites."""
        self.stage.GetPrimAtPath("/Robot").GetVariantSet("Dynamics").SetVariantSelection("PhysX")
        rows = discover_destination_sites(self.stage, "/Robot", can_edit=lambda layer: False)
        self.assertTrue(all(not row.editable for row in rows))
        self.stage.Unload("/Robot")
        rows = discover_destination_sites(self.stage, "/Robot")
        engine = next(row for row in rows if row.layer_identifier == self.physx.GetRootLayer().identifier)
        self.assertEqual(engine.state, "unloaded")
        self.assertEqual(engine.spec_prim_path, "")

    def test_active_missing_specs_and_shared_impact_are_mapped(self) -> None:
        """Expose writable slots in a shared layer before any prim or property spec exists."""
        self.base.DefinePrim("/Robot/Body", "Xform")
        self.stage.GetPrimAtPath("/Robot").GetVariantSet("Dynamics").SetVariantSelection("PhysX")
        scene = Usd.Stage.CreateInMemory("destination-occurrences.usda")
        for name in ("A", "B"):
            scene.DefinePrim(f"/World/{name}", "Xform").GetReferences().AddReference(
                self.stage.GetRootLayer().identifier
            )
        before = (
            self.stage.GetRootLayer().ExportToString(),
            scene.GetRootLayer().ExportToString(),
            tuple(scene.GetLoadSet()),
        )
        rows = discover_destination_sites(scene, "/World/A/Body", "visibility")
        shared = next(row for row in rows if row.layer_identifier == self.shared.identifier)
        self.assertEqual((shared.role, shared.state), ("shared", "empty"))
        self.assertEqual(
            (shared.spec_prim_path, shared.spec_property_path),
            ("/Robot/Body", "/Robot/Body.visibility"),
        )
        self.assertFalse(shared.has_prim_spec)
        self.assertFalse(shared.has_property_spec)
        self.assertTrue(shared.editable)
        self.assertEqual(shared.impact_paths, ("/World/A/Body", "/World/B/Body"))
        self.assertEqual(
            before,
            (
                self.stage.GetRootLayer().ExportToString(),
                scene.GetRootLayer().ExportToString(),
                tuple(scene.GetLoadSet()),
            ),
        )

    def test_missing_declarations_survive_indeterminate_structure(self) -> None:
        """Show missing variant payload and shared sublayer without inventing mappings."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory).resolve()
            base = Usd.Stage.CreateNew(str(root / "base.usda"))
            base.SetDefaultPrim(base.DefinePrim("/Robot", "Xform"))
            base.GetRootLayer().Save()
            engine = Usd.Stage.CreateNew(str(root / "engine.usda"))
            engine.SetDefaultPrim(engine.DefinePrim("/Robot", "Xform"))
            engine.GetRootLayer().subLayerPaths.append("missing-shared.usda")
            engine.GetRootLayer().Save()
            stage = Usd.Stage.CreateNew(str(root / "package.usda"))
            robot = stage.DefinePrim("/Robot", "Xform")
            stage.SetDefaultPrim(robot)
            robot.GetReferences().AddReference("base.usda")
            robot.GetReferences().AddReference("unknown.usda")
            variants = robot.GetVariantSets().AddVariantSet("Dynamics")
            variants.AddVariant("Off")
            variants.AddVariant("Engine")
            variants.SetVariantSelection("Engine")
            with variants.GetVariantEditContext():
                robot.GetPayloads().AddPayload("engine.usda")
            variants.AddVariant("Broken")
            variants.SetVariantSelection("Broken")
            with variants.GetVariantEditContext():
                robot.GetPayloads().AddPayload("missing-engine.usda")
            variants.ClearVariantSelection()
            stage.GetRootLayer().Save()
            before = stage.GetRootLayer().ExportToString()
            rows = discover_destination_sites(stage, "/Robot", "physics:mass")
            missing = {row.layer_identifier: row for row in rows if row.state == "missing"}
            self.assertIn(str(root / "missing-engine.usda"), missing)
            self.assertIn(str(root / "missing-shared.usda"), missing)
            self.assertEqual(missing[str(root / "missing-engine.usda")].variant_name, "Broken")
            self.assertEqual(missing[str(root / "missing-shared.usda")].role, "shared")
            self.assertEqual(missing[str(root / "unknown.usda")].role, "unknown")
            self.assertTrue(all(not row.editable and not row.spec_prim_path for row in missing.values()))
            self.assertEqual(stage.GetRootLayer().ExportToString(), before)

    def test_root_and_variant_sites_choose_exact_nonvariant_root(self) -> None:
        """A layer with root and selected variant specs stays one writable root choice."""
        self.stage.GetPrimAtPath("/Robot").GetVariantSet("Dynamics").SetVariantSelection("PhysX")
        rows = discover_destination_sites(self.stage, "/Robot", "physics:mass", include_impact_paths=False)
        source = [row for row in rows if row.layer_identifier == self.stage.GetRootLayer().identifier]
        self.assertEqual(len(source), 1)
        self.assertEqual((source[0].state, source[0].spec_prim_path, source[0].editable), ("active", "/Robot", True))

    def test_muted_and_repeated_site_ambiguity(self) -> None:
        """Muting and two paths into one layer never advertise a guessed writable site."""
        self.stage.GetPrimAtPath("/Robot").GetVariantSet("Dynamics").SetVariantSelection("PhysX")
        self.stage.MuteLayer(self.physx.GetRootLayer().identifier)
        rows = discover_destination_sites(self.stage, "/Robot")
        muted = next(row for row in rows if row.layer_identifier == self.physx.GetRootLayer().identifier)
        self.assertEqual((muted.state, muted.spec_prim_path, muted.editable), ("muted", "", False))
        self.stage.UnmuteLayer(self.physx.GetRootLayer().identifier)
        self.stage.GetPrimAtPath("/Robot").GetReferences().AddReference(self.physx.GetRootLayer().identifier)
        rows = discover_destination_sites(self.stage, "/Robot")
        repeated = next(row for row in rows if row.layer_identifier == self.physx.GetRootLayer().identifier)
        self.assertEqual(
            (repeated.state, repeated.spec_prim_path, repeated.editable),
            ("ambiguous", "", False),
        )

    def test_unloaded_selected_variant_keeps_declaration_without_load(self) -> None:
        """An unloaded selected payload stays listed with variant context and no spec path."""
        self.stage.GetPrimAtPath("/Robot").GetVariantSet("Dynamics").SetVariantSelection("MuJoCo")
        self.stage.Unload("/Robot")
        before = (
            tuple(self.stage.GetLoadSet()),
            self.stage.GetRootLayer().ExportToString(),
        )
        rows = discover_destination_sites(self.stage, "/Robot", "physics:mass")
        engine = next(row for row in rows if row.layer_identifier == self.mujoco.GetRootLayer().identifier)
        self.assertEqual(
            (engine.state, engine.variant_set, engine.variant_name),
            ("unloaded", "Dynamics", "MuJoCo"),
        )
        self.assertFalse(engine.editable)
        self.assertEqual(engine.spec_property_path, "")
        self.assertEqual(
            before,
            (
                tuple(self.stage.GetLoadSet()),
                self.stage.GetRootLayer().ExportToString(),
            ),
        )


if __name__ == "__main__":
    unittest.main()
