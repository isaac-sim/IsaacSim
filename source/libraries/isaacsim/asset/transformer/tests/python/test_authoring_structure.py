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

"""Source default-prim Save eligibility tests (F20, UC12, A04)."""

import unittest
from types import SimpleNamespace
from unittest.mock import patch

from isaacsim.asset.transformer.authoring.structure import AssetStructureDetector, Eligibility
from pxr import Sdf, Usd


class TestAssetStructureDetector(unittest.TestCase):
    """Recognize authored package wiring without changing stage state."""

    def setUp(self) -> None:
        """Build an interface, base, two engine layers, and a shared sublayer."""
        self.base = Usd.Stage.CreateInMemory("detector-base.usda")
        self.base.SetDefaultPrim(self.base.DefinePrim("/Robot", "Xform"))
        self.shared = Sdf.Layer.CreateAnonymous("detector-shared.usda")
        Sdf.AttributeSpec(Sdf.CreatePrimInLayer(self.shared, "/Robot"), "physics:mass", Sdf.ValueTypeNames.Float)
        self.physx = Usd.Stage.CreateInMemory("detector-physx.usda")
        self.mujoco = Usd.Stage.CreateInMemory("detector-mujoco.usda")
        for engine in (self.physx, self.mujoco):
            engine.SetDefaultPrim(engine.DefinePrim("/Robot", "Xform"))
            engine.GetRootLayer().subLayerPaths.append(self.shared.identifier)
        self.interface = Usd.Stage.CreateInMemory("detector-interface.usda")
        robot = self.interface.DefinePrim("/Robot", "Xform")
        self.interface.SetDefaultPrim(robot)
        robot.GetReferences().AddReference(self.base.GetRootLayer().identifier)
        variants = robot.GetVariantSets().AddVariantSet("Physics")
        for name, engine in (("None", None), ("PhysX", self.physx), ("MuJoCo", self.mujoco)):
            variants.AddVariant(name)
            variants.SetVariantSelection(name)
            if engine is not None:
                with variants.GetVariantEditContext():
                    robot.GetPayloads().AddPayload(engine.GetRootLayer().identifier)
        variants.ClearVariantSelection()

    def test_direct_and_referenced_unselected_asset(self) -> None:
        """Identify source default prim and keep an unset Physics selection unset."""
        detector = AssetStructureDetector()
        before = self.interface.GetRootLayer().ExportToString()
        direct = detector.inspect(self.interface, "/Robot")
        self.assertEqual(direct.status, Eligibility.ELIGIBLE)
        self.assertEqual(direct.physics_selection, None)
        self.assertEqual(direct.base_layer_identifier, self.base.GetRootLayer().identifier)
        self.assertEqual(direct.shared_layer_identifiers, (self.shared.identifier,))
        scene = Usd.Stage.CreateInMemory("detector-scene.usda")
        scene.DefinePrim("/World/A", "Xform").GetReferences().AddReference(self.interface.GetRootLayer().identifier)
        scene.DefinePrim("/World/B", "Xform").GetReferences().AddReference(self.interface.GetRootLayer().identifier)
        for path in ("/World/A", "/World/B"):
            occurrence = detector.inspect(scene, path)
            self.assertEqual(occurrence.status, Eligibility.ELIGIBLE)
            self.assertEqual(occurrence.composed_root_path, path)
            self.assertEqual(occurrence.source_default_prim_path, "/Robot")
        self.assertEqual(self.interface.GetRootLayer().ExportToString(), before)
        self.assertEqual(self.interface.GetPrimAtPath("/Robot").GetVariantSet("Physics").GetVariantSelection(), "")

    def test_remote_resolution_reuses_cached_layer_before_network_lookup(self) -> None:
        """A temporarily disconnected server does not erase loaded destination evidence."""
        from isaacsim.asset.transformer.authoring.structure import _resolve

        source = SimpleNamespace(identifier="omniverse://server/robots/robot.usda")
        with (
            patch("isaacsim.asset.transformer.authoring.structure.Sdf.Layer.Find", return_value=self.shared) as find,
            patch("isaacsim.asset.transformer.authoring.structure.Sdf.Layer.FindOrOpenRelativeToLayer") as open_layer,
        ):
            self.assertIs(_resolve(source, "./payloads/physics.usda"), self.shared)
            find.assert_called_once_with("omniverse://server/robots/payloads/physics.usda")
            open_layer.assert_not_called()

    def test_missing_unselected_option_does_not_hide_valid_asset_edits(self) -> None:
        """A broken inactive off option does not invalidate the selected engine."""
        robot = self.interface.GetPrimAtPath("/Robot")
        variants = robot.GetVariantSet("Physics")
        variants.SetVariantSelection("None")
        with variants.GetVariantEditContext():
            robot.GetPayloads().AddPayload("missing-none.usda")
        variants.SetVariantSelection("PhysX")
        result = AssetStructureDetector().inspect(self.interface, "/Robot")
        self.assertEqual(result.status, Eligibility.ELIGIBLE, result.reason)
        self.assertEqual(result.shared_layer_identifiers, (self.shared.identifier,))
        variants.SetVariantSelection("None")
        result = AssetStructureDetector().inspect(self.interface, "/Robot")
        self.assertEqual(result.status, Eligibility.INDETERMINATE)

    def test_explicit_none_and_unloaded_remain_eligible(self) -> None:
        """Authored structure survives None selection and unloaded payloads."""
        robot = self.interface.GetPrimAtPath("/Robot")
        robot.GetVariantSet("Physics").SetVariantSelection("None")
        self.assertEqual(AssetStructureDetector().inspect(self.interface, "/Robot").physics_selection, "None")
        robot.GetVariantSet("Physics").SetVariantSelection("PhysX")
        self.interface.Unload("/Robot")
        result = AssetStructureDetector().inspect(self.interface, "/Robot")
        self.assertEqual(result.status, Eligibility.ELIGIBLE)
        self.assertFalse(result.payload_loaded)
        self.assertFalse(robot.IsLoaded())

    def test_direct_physics_reference_and_renamed_variant_set(self) -> None:
        """Recognize structural engine links without relying on fixed variant names."""
        direct = Usd.Stage.CreateInMemory("detector-direct.usda")
        robot = direct.DefinePrim("/Robot", "Xform")
        direct.SetDefaultPrim(robot)
        robot.GetReferences().AddReference(self.base.GetRootLayer().identifier)
        robot.GetReferences().AddReference(self.physx.GetRootLayer().identifier)
        result = AssetStructureDetector().inspect(direct, "/Robot")
        self.assertEqual(result.status, Eligibility.ELIGIBLE)
        self.assertEqual(result.physics_variant_set, "")
        self.assertEqual(result.base_layer_identifier, self.base.GetRootLayer().identifier)
        renamed = Usd.Stage.CreateInMemory("detector-renamed.usda")
        root = renamed.DefinePrim("/Robot", "Xform")
        renamed.SetDefaultPrim(root)
        root.GetReferences().AddReference(self.base.GetRootLayer().identifier)
        variants = root.GetVariantSets().AddVariantSet("Dynamics")
        for name, engine in (("Off", None), ("Fast", self.physx), ("Accurate", self.mujoco)):
            variants.AddVariant(name)
            variants.SetVariantSelection(name)
            if engine is not None:
                with variants.GetVariantEditContext():
                    root.GetPayloads().AddPayload(engine.GetRootLayer().identifier)
        variants.ClearVariantSelection()
        result = AssetStructureDetector().inspect(renamed, "/Robot")
        self.assertEqual(result.status, Eligibility.ELIGIBLE)
        self.assertEqual(result.physics_variant_set, "Dynamics")
        self.assertEqual(result.physics_options, ("Accurate", "Fast", "Off"))

    def test_generic_lod_variants_do_not_qualify_as_physics(self) -> None:
        """Two payloads sharing a geometry layer do not trigger targeted Save."""
        geometry = Sdf.Layer.CreateAnonymous("generic-geometry.usda")
        near = Usd.Stage.CreateInMemory("generic-near.usda")
        far = Usd.Stage.CreateInMemory("generic-far.usda")
        for child in (near, far):
            child.SetDefaultPrim(child.DefinePrim("/Model", "Xform"))
            child.GetRootLayer().subLayerPaths.append(geometry.identifier)
        interface = Usd.Stage.CreateInMemory("generic-lod.usda")
        model = interface.DefinePrim("/Model", "Xform")
        interface.SetDefaultPrim(model)
        model.GetReferences().AddReference(self.base.GetRootLayer().identifier)
        variants = model.GetVariantSets().AddVariantSet("LOD")
        for name, child in (("Near", near), ("Far", far)):
            variants.AddVariant(name)
            variants.SetVariantSelection(name)
            with variants.GetVariantEditContext():
                model.GetPayloads().AddPayload(child.GetRootLayer().identifier)
        variants.ClearVariantSelection()
        self.assertEqual(AssetStructureDetector().inspect(interface, "/Model").status, Eligibility.LEGACY)

    def test_configuration_variants_do_not_mask_physics_structure(self) -> None:
        """More configuration layers, including a broken one, are not engines."""
        robot = self.interface.GetPrimAtPath("/Robot")
        configs = []
        variants = robot.GetVariantSets().AddVariantSet("Configuration")
        for index in range(3):
            config = Usd.Stage.CreateInMemory(f"configuration-{index}.usda")
            config.SetDefaultPrim(config.DefinePrim("/Robot", "Xform"))
            config.GetRootLayer().subLayerPaths.append("missing-configuration.usda")
            configs.append(config)
            variants.AddVariant(str(index))
            variants.SetVariantSelection(str(index))
            with variants.GetVariantEditContext():
                robot.GetPayloads().AddPayload(config.GetRootLayer().identifier)
        variants.ClearVariantSelection()
        result = AssetStructureDetector().inspect(self.interface, "/Robot")
        self.assertEqual(result.status, Eligibility.ELIGIBLE)
        self.assertEqual(result.physics_variant_set, "Physics")
        self.assertEqual(
            set(result.engine_layer_identifiers),
            {self.physx.GetRootLayer().identifier, self.mujoco.GetRootLayer().identifier},
        )

    def test_variant_reference_can_supply_engine_structure(self) -> None:
        """An authored variant reference is also a valid physics connection."""
        interface = Usd.Stage.CreateInMemory("variant-references.usda")
        robot = interface.DefinePrim("/Robot", "Xform")
        interface.SetDefaultPrim(robot)
        robot.GetReferences().AddReference(self.base.GetRootLayer().identifier)
        variants = robot.GetVariantSets().AddVariantSet("Dynamics")
        for name, engine in (("PhysX", self.physx), ("MuJoCo", self.mujoco)):
            variants.AddVariant(name)
            variants.SetVariantSelection(name)
            with variants.GetVariantEditContext():
                robot.GetReferences().AddReference(engine.GetRootLayer().identifier)
        variants.ClearVariantSelection()
        self.assertEqual(AssetStructureDetector().inspect(interface, "/Robot").status, Eligibility.ELIGIBLE)

    def test_bad_reference_target_and_ambiguous_base_are_unrouted(self) -> None:
        """Resolving a layer is insufficient when the referenced prim does not exist."""
        broken = Usd.Stage.CreateInMemory("detector-broken.usda")
        root = broken.DefinePrim("/Robot", "Xform")
        broken.SetDefaultPrim(root)
        root.GetReferences().AddReference(self.base.GetRootLayer().identifier, Sdf.Path("/Missing"))
        self.assertEqual(AssetStructureDetector().inspect(broken, "/Robot").status, Eligibility.INDETERMINATE)
        other = Usd.Stage.CreateInMemory("detector-other-base.usda")
        other.SetDefaultPrim(other.DefinePrim("/Robot", "Xform"))
        self.interface.GetPrimAtPath("/Robot").GetReferences().AddReference(other.GetRootLayer().identifier)
        result = AssetStructureDetector().inspect(self.interface, "/Robot")
        self.assertEqual(result.status, Eligibility.INDETERMINATE)
        self.assertIn("ambiguous", result.reason)

    def test_generic_and_unresolved_assets_do_not_route(self) -> None:
        """A base reference alone is legacy; a missing selected physics payload is unresolved."""
        generic = Usd.Stage.CreateInMemory("generic.usda")
        prim = generic.DefinePrim("/Generic", "Xform")
        generic.SetDefaultPrim(prim)
        prim.GetReferences().AddReference(self.base.GetRootLayer().identifier)
        self.assertEqual(AssetStructureDetector().inspect(generic, "/Generic").status, Eligibility.LEGACY)
        layer = self.interface.GetRootLayer()
        variant = layer.GetPrimAtPath("/Robot").variantSets["Physics"].variants["PhysX"]
        variant.primSpec.payloadList.ClearEditsAndMakeExplicit()
        variant.primSpec.payloadList.explicitItems = [Sdf.Payload("missing-physics.usda")]
        self.interface.GetPrimAtPath("/Robot").GetVariantSet("Physics").SetVariantSelection("PhysX")
        result = AssetStructureDetector().inspect(self.interface, "/Robot")
        self.assertEqual(result.status, Eligibility.INDETERMINATE)
        self.assertIn("cannot be resolved", result.reason)


if __name__ == "__main__":
    unittest.main()
