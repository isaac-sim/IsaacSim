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

"""Portable schema-coalescing regressions for the release rule adapters."""

import os
import tempfile

import omni.kit.test
from isaacsim.asset.transformer import AssetTransformerManager, RuleRegistry
from isaacsim.asset.transformer.models import RuleProfile, RuleSpec
from isaacsim.asset.transformer.rule_interface import RuleInterface
from isaacsim.asset.transformer.rules import utils
from isaacsim.asset.transformer.rules.core.prims import PrimRoutingRule
from isaacsim.asset.transformer.rules.core.schemas import SchemaRoutingRule
from pxr import Sdf, Usd, UsdGeom, UsdPhysics


class TestSchemaCopyCoalescing(omni.kit.test.AsyncTestCase):
    """Whole-prim copying uses the shared schema edit semantics."""

    async def test_reapplication_clears_destination_delete(self) -> None:
        """An applied source token replaces its conflicting destination removal."""
        stage = Usd.Stage.CreateInMemory()
        prim = stage.DefinePrim("/Robot", "Xform")
        prim.SetMetadata("apiSchemas", Sdf.TokenListOp.Create(prependedItems=["PhysicsMassAPI"]))
        destination = Sdf.Layer.CreateAnonymous()
        spec = Sdf.CreatePrimInLayer(destination, "/Robot")
        spec.SetInfo("apiSchemas", Sdf.TokenListOp.Create(deletedItems=["PhysicsMassAPI", "PhysicsRigidBodyAPI"]))
        self.assertTrue(utils.copy_composed_prim_to_layer(prim, destination, Sdf.Path("/Robot")))
        result = spec.GetInfo("apiSchemas")
        self.assertIn("PhysicsMassAPI", result.GetAddedOrExplicitItems())
        self.assertEqual(list(result.deletedItems), ["PhysicsRigidBodyAPI"])

    async def test_removal_clears_destination_application(self) -> None:
        """A delete-only source clears the destination application, preserving other APIs."""
        stage = Usd.Stage.CreateInMemory()
        prim = stage.DefinePrim("/Robot", "Xform")
        prim.SetMetadata("apiSchemas", Sdf.TokenListOp.Create(deletedItems=["PhysicsMassAPI"]))
        destination = Sdf.Layer.CreateAnonymous()
        spec = Sdf.CreatePrimInLayer(destination, "/Robot")
        spec.SetInfo("apiSchemas", Sdf.TokenListOp.Create(prependedItems=["PhysicsMassAPI", "PhysicsCollisionAPI"]))
        self.assertTrue(utils.copy_composed_prim_to_layer(prim, destination, Sdf.Path("/Robot")))
        result = spec.GetInfo("apiSchemas")
        self.assertEqual(list(result.GetAddedOrExplicitItems()), ["PhysicsCollisionAPI"])
        self.assertEqual(list(result.deletedItems), [])

    async def test_explicit_empty_source_remains_explicit(self) -> None:
        """An explicit empty list must not resurrect destination applications."""
        stage = Usd.Stage.CreateInMemory()
        prim = stage.DefinePrim("/Robot", "Xform")
        prim.SetMetadata("apiSchemas", Sdf.TokenListOp.CreateExplicit([]))
        destination = Sdf.Layer.CreateAnonymous()
        spec = Sdf.CreatePrimInLayer(destination, "/Robot")
        spec.SetInfo("apiSchemas", Sdf.TokenListOp.Create(prependedItems=["PhysicsMassAPI"]))
        self.assertTrue(utils.copy_composed_prim_to_layer(prim, destination, Sdf.Path("/Robot")))
        result = spec.GetInfo("apiSchemas")
        self.assertTrue(result.isExplicit)
        self.assertEqual(list(result.explicitItems), [])

    async def test_stronger_reapplication_wins_over_weaker_delete(self) -> None:
        """Composed applications win over masked deletes; unregistered tokens survive."""
        weak = Sdf.Layer.CreateAnonymous()
        weak_spec = Sdf.CreatePrimInLayer(weak, "/Robot")
        weak_spec.SetInfo("apiSchemas", Sdf.TokenListOp.Create(deletedItems=["PhysicsMassAPI"]))
        stage = Usd.Stage.CreateInMemory()
        stage.GetRootLayer().subLayerPaths.append(weak.identifier)
        prim = stage.DefinePrim("/Robot", "Xform")
        prim.SetMetadata(
            "apiSchemas", Sdf.TokenListOp.Create(prependedItems=["PhysicsMassAPI", "CustomUnregisteredAPI"])
        )
        destination = Sdf.Layer.CreateAnonymous()
        spec = Sdf.CreatePrimInLayer(destination, "/Robot")
        spec.SetInfo("apiSchemas", Sdf.TokenListOp.Create(deletedItems=["PhysicsMassAPI"]))
        self.assertTrue(utils.copy_composed_prim_to_layer(prim, destination, Sdf.Path("/Robot")))
        operation = spec.GetInfo("apiSchemas")
        self.assertEqual(list(operation.GetAddedOrExplicitItems()), ["PhysicsMassAPI", "CustomUnregisteredAPI"])
        self.assertEqual(list(operation.deletedItems), [])

    async def test_nonempty_explicit_source_preserves_destination_schema_edits(self) -> None:
        """Merge source applications with destination APIs, removals and ordering."""
        operations = (
            Sdf.TokenListOp.Create(
                prependedItems=["PhysicsCollisionAPI"],
                appendedItems=["PhysicsFilteredPairsAPI"],
                deletedItems=["PhysicsArticulationRootAPI", "PhysicsMassAPI"],
            ),
            Sdf.TokenListOp.CreateExplicit(["PhysicsCollisionAPI", "PhysicsFilteredPairsAPI"]),
            Sdf.TokenListOp.CreateExplicit([]),
        )
        operations[0].orderedItems = ["PhysicsFilteredPairsAPI", "PhysicsCollisionAPI"]
        for operation in operations:
            with self.subTest(destination=str(operation)):
                source = Usd.Stage.CreateInMemory()
                prim = source.DefinePrim("/Robot", "Xform")
                prim.SetMetadata("apiSchemas", Sdf.TokenListOp.CreateExplicit(["PhysicsMassAPI"]))
                before = source.GetRootLayer().ExportToString()
                weak = Sdf.Layer.CreateAnonymous()
                weak_spec = Sdf.CreatePrimInLayer(weak, "/Robot")
                weak_spec.SetInfo(
                    "apiSchemas",
                    Sdf.TokenListOp.Create(prependedItems=["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]),
                )
                destination = Sdf.Layer.CreateAnonymous()
                destination.subLayerPaths.append(weak.identifier)
                spec = Sdf.CreatePrimInLayer(destination, "/Robot")
                spec.SetInfo("apiSchemas", operation)
                self.assertTrue(utils.copy_composed_prim_to_layer(prim, destination, prim.GetPath()))
                result = spec.GetInfo("apiSchemas")
                self.assertEqual(result.isExplicit, operation.isExplicit)
                if operation.isExplicit:
                    self.assertEqual(list(result.explicitItems), ["PhysicsMassAPI", *operation.explicitItems])
                else:
                    self.assertEqual(list(result.prependedItems), ["PhysicsMassAPI", "PhysicsCollisionAPI"])
                    self.assertEqual(list(result.appendedItems), list(operation.appendedItems))
                    self.assertEqual(list(result.orderedItems), list(operation.orderedItems))
                    self.assertEqual(list(result.deletedItems), ["PhysicsArticulationRootAPI"])
                composed = Usd.Stage.Open(destination)
                copied = composed.GetPrimAtPath("/Robot")
                self.assertTrue(copied.HasAPI(UsdPhysics.MassAPI))
                self.assertEqual(copied.HasAPI(UsdPhysics.RigidBodyAPI), not operation.isExplicit)
                self.assertFalse(copied.HasAPI(UsdPhysics.ArticulationRootAPI))
                self.assertEqual(copied.HasAPI(UsdPhysics.CollisionAPI), bool(operation.GetAddedOrExplicitItems()))
                self.assertEqual(source.GetRootLayer().ExportToString(), before)

    async def test_explicit_source_keeps_barrier_when_destination_is_not_merged(self) -> None:
        """Replacement and copies without destination schema opinions keep explicit lists."""
        for merge_existing in (False, True):
            with self.subTest(merge_existing=merge_existing):
                source = Usd.Stage.CreateInMemory()
                prim = source.DefinePrim("/Robot", "Xform")
                prim.SetMetadata("apiSchemas", Sdf.TokenListOp.CreateExplicit(["PhysicsMassAPI"]))
                weak = Sdf.Layer.CreateAnonymous()
                weak_spec = Sdf.CreatePrimInLayer(weak, "/Robot")
                weak_spec.SetInfo("apiSchemas", Sdf.TokenListOp.Create(prependedItems=["PhysicsRigidBodyAPI"]))
                destination = Sdf.Layer.CreateAnonymous()
                destination.subLayerPaths.append(weak.identifier)
                spec = Sdf.CreatePrimInLayer(destination, "/Robot")
                if not merge_existing:
                    spec.SetInfo("apiSchemas", Sdf.TokenListOp.Create(prependedItems=["PhysicsCollisionAPI"]))
                self.assertTrue(utils.copy_composed_prim_to_layer(prim, destination, prim.GetPath(), merge_existing))
                result = spec.GetInfo("apiSchemas")
                self.assertTrue(result.isExplicit)
                self.assertEqual(list(result.explicitItems), ["PhysicsMassAPI"])
                composed = Usd.Stage.Open(destination)
                copied = composed.GetPrimAtPath("/Robot")
                self.assertTrue(copied.HasAPI(UsdPhysics.MassAPI))
                self.assertFalse(copied.HasAPI(UsdPhysics.CollisionAPI))
                self.assertFalse(copied.HasAPI(UsdPhysics.RigidBodyAPI))

    async def test_explicit_source_merge_honors_stronger_removals(self) -> None:
        """Stronger authored source deletes still remove destination applications."""
        weak = Sdf.Layer.CreateAnonymous()
        weak_spec = Sdf.CreatePrimInLayer(weak, "/Robot")
        weak_spec.SetInfo("apiSchemas", Sdf.TokenListOp.CreateExplicit(["PhysicsMassAPI"]))
        source = Usd.Stage.CreateInMemory()
        source.GetRootLayer().subLayerPaths.append(weak.identifier)
        prim = source.DefinePrim("/Robot", "Xform")
        prim.SetMetadata("apiSchemas", Sdf.TokenListOp.Create(deletedItems=["PhysicsRigidBodyAPI"]))
        for operation in (
            Sdf.TokenListOp.Create(prependedItems=["PhysicsCollisionAPI", "PhysicsRigidBodyAPI"]),
            Sdf.TokenListOp.CreateExplicit(["PhysicsCollisionAPI", "PhysicsRigidBodyAPI"]),
        ):
            with self.subTest(destination=str(operation)):
                destination = Sdf.Layer.CreateAnonymous()
                spec = Sdf.CreatePrimInLayer(destination, "/Robot")
                spec.SetInfo("apiSchemas", operation)
                self.assertTrue(utils.copy_composed_prim_to_layer(prim, destination, prim.GetPath()))
                composed = Usd.Stage.Open(destination)
                copied = composed.GetPrimAtPath("/Robot")
                self.assertTrue(copied.HasAPI(UsdPhysics.MassAPI))
                self.assertTrue(copied.HasAPI(UsdPhysics.CollisionAPI))
                self.assertFalse(copied.HasAPI(UsdPhysics.RigidBodyAPI))


class _RemoveRoutedMassRule(RuleInterface):
    """Author a removal after the preceding rule has routed the applications."""

    def get_configuration_parameters(self) -> list:
        """Return the empty test-rule configuration.

        Returns:
            Empty parameter list.
        """
        return []

    def process_rule(self) -> None:
        """Compose the routed layer and remove its mass API from the working root."""
        layer = self.source_stage.GetRootLayer()
        layer.subLayerPaths.append(os.path.join(self.package_root, "payloads", "physics.usda"))
        prim = self.source_stage.GetDefaultPrim()
        if not prim.HasAPI(UsdPhysics.MassAPI):
            raise RuntimeError("First routing pass did not provide MassAPI")
        prim.RemoveAPI(UsdPhysics.MassAPI)


class TestRoutingCoalescing(omni.kit.test.AsyncTestCase):
    """Exercise repeated schema and prim routing through real output layers."""

    async def setUp(self) -> None:
        """Allocate an independent output directory for each route sequence."""
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self._tmpdir = temporary.name

    async def test_manager_coalesces_routed_schema_removal(self) -> None:
        """A later manager rule clears an earlier destination application, not a new mask."""
        stage = Usd.Stage.CreateInMemory()
        prim = UsdGeom.Xform.Define(stage, "/Robot").GetPrim()
        stage.SetDefaultPrim(prim)
        UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(2.0)
        UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr(True)
        registry = RuleRegistry()
        registry.register(SchemaRoutingRule)
        registry.register(_RemoveRoutedMassRule)
        schema_type = f"{SchemaRoutingRule.__module__}.{SchemaRoutingRule.__qualname__}"
        removal_type = f"{_RemoveRoutedMassRule.__module__}.{_RemoveRoutedMassRule.__qualname__}"
        profile = RuleProfile(
            profile_name="coalescing",
            base_name="base.usda",
            rules=[
                RuleSpec(
                    name="route",
                    type=schema_type,
                    destination="payloads",
                    params={"schemas": ["Physics.*"], "stage_name": "physics.usda"},
                ),
                RuleSpec(name="remove", type=removal_type),
                RuleSpec(
                    name="route removal",
                    type=schema_type,
                    destination="payloads",
                    params={"schemas": ["Physics.*"], "stage_name": "physics.usda"},
                ),
            ],
        )
        report = AssetTransformerManager(registry).run(stage, profile, self._tmpdir)
        self.assertTrue(report.output_stage_path, str(report))
        self.assertTrue(all(result.success for result in report.results), str(report))
        output = Usd.Stage.Open(report.output_stage_path)
        robot = output.GetDefaultPrim()
        self.assertFalse(robot.HasAPI(UsdPhysics.MassAPI))
        self.assertTrue(robot.HasAPI(UsdPhysics.CollisionAPI))
        destination = Sdf.Layer.FindOrOpen(os.path.join(self._tmpdir, "payloads", "physics.usda"))
        operation = destination.GetPrimAtPath("/Robot").GetInfo("apiSchemas")
        self.assertEqual(list(operation.GetAddedOrExplicitItems()), ["PhysicsCollisionAPI"])
        self.assertEqual(list(operation.deletedItems), [])
        self.assertFalse(output.GetRootLayer().GetPrimAtPath("/Robot").HasInfo("apiSchemas"))
        self.assertTrue(prim.HasAPI(UsdPhysics.MassAPI), "Manager must not mutate its input")
        self._success = True

    async def test_delete_only_schema_routes_to_unowned_destination(self) -> None:
        """A removal without a local destination application retains its mask."""
        stage = Usd.Stage.CreateInMemory()
        prim = UsdGeom.Xform.Define(stage, "/Robot").GetPrim()
        stage.SetDefaultPrim(prim)
        prim.RemoveAPI(UsdPhysics.MassAPI)
        prim.RemoveAPI(UsdPhysics.CollisionAPI)
        rule = SchemaRoutingRule(
            source_stage=stage,
            package_root=self._tmpdir,
            destination_path="payloads",
            args={
                "params": {
                    "schemas": ["Physics.*"],
                    "ignore_schemas": ["PhysicsCollisionAPI"],
                    "stage_name": "physics.usda",
                }
            },
        )
        rule.process_rule()
        destination = Sdf.Layer.FindOrOpen(os.path.join(self._tmpdir, "payloads", "physics.usda"))
        self.assertIsNotNone(destination)
        operation = destination.GetPrimAtPath("/Robot").GetInfo("apiSchemas")
        self.assertEqual(list(operation.deletedItems), ["PhysicsMassAPI"])
        source = stage.GetRootLayer().GetPrimAtPath("/Robot").GetInfo("apiSchemas")
        self.assertEqual(list(source.deletedItems), ["PhysicsCollisionAPI"])
        self._success = True

    async def test_successive_routes_preserve_and_override_physics_schemas(self) -> None:
        """Later mass routes retain earlier collision behavior and update authored mass."""
        output_path = os.path.join(self._tmpdir, "payloads", "physics.usda")
        schemas = (
            ["PhysicsCollisionAPI"],
            ["PhysicsMassAPI"],
            ["PhysicsMassAPI"],
            [],
        )
        for index, tokens in enumerate(schemas):
            stage = Usd.Stage.CreateNew(os.path.join(self._tmpdir, f"source_{index}.usda"))
            stage.SetDefaultPrim(stage.DefinePrim("/Robot", "Xform"))
            body = stage.DefinePrim("/Robot/body", "Cube")
            body.SetMetadata("apiSchemas", Sdf.TokenListOp.CreateExplicit(tokens))
            if index == 0:
                UsdPhysics.CollisionAPI(body).CreateCollisionEnabledAttr(False)
            elif tokens:
                UsdPhysics.MassAPI(body).CreateMassAttr(float(index + 1))
            stage.GetRootLayer().Save()
            PrimRoutingRule(
                stage, self._tmpdir, "payloads", {"params": {"prim_types": ["Cube"], "stage_name": "physics.usda"}}
            ).process_rule()
            output = Usd.Stage.Open(output_path)
            routed = output.GetPrimAtPath("/Robot/body")
            if index < 3:
                self.assertTrue(routed.HasAPI(UsdPhysics.CollisionAPI))
                self.assertFalse(UsdPhysics.CollisionAPI(routed).GetCollisionEnabledAttr().Get())
                if index:
                    self.assertTrue(routed.HasAPI(UsdPhysics.MassAPI))
                    self.assertEqual(UsdPhysics.MassAPI(routed).GetMassAttr().Get(), float(index + 1))
            else:
                self.assertFalse(routed.HasAPI(UsdPhysics.CollisionAPI))
                self.assertFalse(routed.HasAPI(UsdPhysics.MassAPI))
                self.assertTrue(output.GetRootLayer().GetPrimAtPath("/Robot/body").GetInfo("apiSchemas").isExplicit)
            output = None
        self._success = True
