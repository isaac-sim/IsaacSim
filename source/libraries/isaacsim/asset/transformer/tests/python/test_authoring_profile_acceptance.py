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

"""Acceptance checks against the shipped Isaac Sim structure profile and topology."""

import tempfile
import unittest
from pathlib import Path

import usd.schema.isaac  # noqa: F401 - registers the plain USD Isaac Robot API plugin
from isaacsim.asset.transformer.authoring.destination_discovery import discover_destination_sites
from isaacsim.asset.transformer.authoring.routing import route_property
from isaacsim.asset.transformer.authoring.structure import AssetStructureDetector, Eligibility
from isaacsim.asset.transformer.authoring.targeted_save import (
    AuthoringBaseline,
    SaveConflictError,
    collect_authored_deltas,
    commit_targeted_save,
    plan_targeted_save,
    validate_targeted_save,
)
from isaacsim.asset.transformer.models import RuleProfile, RuleSpec
from isaacsim.asset.transformer.rules import DEFAULT_PROFILE_PATH
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics


class TestReleaseProfileAcceptance(unittest.TestCase):
    """Exercise real rule order and the generated base/robot/physics package shape."""

    @classmethod
    def setUpClass(cls) -> None:
        """Load the actual bundled rule profile once."""
        cls.profile = RuleProfile.from_json(Path(DEFAULT_PROFILE_PATH).read_text(encoding="utf-8"))

    def setUp(self) -> None:
        """Create a schema-bearing prim for field-level route assertions."""
        self.stage = Usd.Stage.CreateInMemory()
        self.prim = self.stage.DefinePrim("/Robot/Body", "Xform")
        UsdPhysics.MassAPI.Apply(self.prim)
        UsdPhysics.CollisionAPI.Apply(self.prim)
        self.prim.ApplyAPI(UsdPhysics.DriveAPI, "angular")
        self.prim.CreateAttribute("newton:mimicJoint", Sdf.ValueTypeNames.Bool, custom=True).Set(True)
        self.prim.CreateAttribute(
            "physxRigidBody:solverPositionIterationCount", Sdf.ValueTypeNames.Int, custom=True
        ).Set(8)
        self.prim.CreateAttribute("drive:angular:physics:stiffness", Sdf.ValueTypeNames.Float).Set(10.0)
        self.prim.ApplyAPI("IsaacRobotAPI")
        self.prim.CreateAttribute("isaac:description", Sdf.ValueTypeNames.String).Set("Robot")
        self.prim.CreateRelationship("isaac:physics:robotLinks").SetTargets(["/Robot/Body"])

    def test_isaac_joint_metadata_only_edits_are_not_data_edits(self) -> None:
        """Real IsaacJointAPI display metadata alone creates no Review Save rows."""
        stage = Usd.Stage.CreateInMemory("isaac-joint-metadata.usda")
        joint = stage.DefinePrim("/Robot/Joint", "PhysicsRevoluteJoint")
        joint.ApplyAPI("IsaacJointAPI")
        baseline = AuthoringBaseline.capture(stage)
        names = (
            ("isaac:NameOverride", "Joint Name Override"),
            ("isaac:actuator", "Actuator"),
            ("isaac:physics:DofOffsetOpOrder", "Dof Offset Op Order"),
        )
        for name, label in names:
            joint.GetAttribute(name).SetDisplayName(label)
        self.assertFalse(any(delta.field == "attributeSpec" for delta in collect_authored_deltas(stage, baseline)))
        joint.GetAttribute("isaac:NameOverride").Set("joint_1")
        changed = [delta for delta in collect_authored_deltas(stage, baseline) if delta.field == "attributeSpec"]
        self.assertEqual(len(changed), 1)
        self.assertEqual(changed[0].spec_path, "/Robot/Joint.isaac:NameOverride")
        self.assertIn("Joint Name Override", changed[0].after_text)

    def test_same_value_fallback_default_is_semantic_noop(self) -> None:
        """Copied schema fallback adds no effective data change."""
        stage = Usd.Stage.CreateInMemory("isaac-joint-explicit-default.usda")
        joint = stage.DefinePrim("/Robot/Joint", "PhysicsRevoluteJoint")
        joint.ApplyAPI("IsaacJointAPI")
        baseline = AuthoringBaseline.capture(stage)
        actuator = joint.GetAttribute("isaac:actuator")
        actuator.Set(actuator.Get())
        changed = [delta for delta in collect_authored_deltas(stage, baseline) if delta.field == "attributeSpec"]
        self.assertEqual(changed, [])
        actuator.Set([True])
        changed = [delta for delta in collect_authored_deltas(stage, baseline) if delta.field == "attributeSpec"]
        self.assertEqual(len(changed), 1)
        self.assertEqual(changed[0].spec_path, "/Robot/Joint.isaac:actuator")

    def test_real_profile_property_routes_and_collision_exclusion(self) -> None:
        """Preserve Newton, PhysX, Mass, Drive and ignored Collision predicates."""
        expected = {
            "newton:mimicJoint": ("payloads/Physics/physics.usda", "Route Newton Mimic Properties"),
            "physxRigidBody:solverPositionIterationCount": ("payloads/Physics/physx.usda", "Route PhysX Properties"),
            "physics:mass": ("payloads/Physics/physics.usda", "Route Physics Schemas"),
            "drive:angular:physics:stiffness": ("payloads/Physics/physics.usda", "Route Physics Schemas"),
        }
        for name, destination_and_rule in expected.items():
            with self.subTest(property=name):
                decision = route_property(self.profile, self.prim, name)
                self.assertEqual(
                    (decision.status, decision.destination, decision.rule_name), ("routed", *destination_and_rule)
                )
        # The profile excludes PhysicsCollisionAPI, even when another Physics API is applied.
        self.assertEqual(route_property(self.profile, self.prim, "physics:collisionEnabled").status, "unmatched")

    def test_nova_chassis_same_scale_omitted_but_changed_mass_ready(self) -> None:
        """A synthetic Nova chassis omits copied scale but retains a real mass edit."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            physics_dir = root / "payloads" / "Physics"
            physics_dir.mkdir(parents=True)
            base = Usd.Stage.CreateNew(str(root / "payloads" / "base.usda"))
            base.SetDefaultPrim(base.DefinePrim("/nova_carter", "Xform"))
            chassis = UsdGeom.Xform.Define(base, "/nova_carter/chassis_link")
            chassis.AddScaleOp().Set(Gf.Vec3f(1, 1, 1))
            base.GetRootLayer().Save()
            shared = Usd.Stage.CreateNew(str(physics_dir / "physics.usda"))
            shared.SetDefaultPrim(shared.DefinePrim("/nova_carter", "Xform"))
            shared_chassis = shared.DefinePrim("/nova_carter/chassis_link", "Xform")
            UsdPhysics.MassAPI.Apply(shared_chassis)
            shared_chassis.GetAttribute("physics:mass").Set(41.68)
            shared.GetRootLayer().Save()
            engine = Usd.Stage.CreateNew(str(physics_dir / "physx.usda"))
            engine.SetDefaultPrim(engine.DefinePrim("/nova_carter", "Xform"))
            engine.GetRootLayer().subLayerPaths.append("physics.usda")
            engine.GetRootLayer().Save()
            interface = Usd.Stage.CreateNew(str(root / "nova_carter.usda"))
            top = interface.DefinePrim("/nova_carter", "Xform")
            interface.SetDefaultPrim(top)
            top.GetReferences().AddReference("payloads/base.usda")
            variants = top.GetVariantSets().AddVariantSet("Physics")
            variants.AddVariant("PhysX")
            variants.SetVariantSelection("PhysX")
            with variants.GetVariantEditContext():
                top.GetPayloads().AddPayload("payloads/Physics/physx.usda")
            interface.GetRootLayer().Save()
            baseline = AuthoringBaseline.capture(interface)
            composed_chassis = interface.GetPrimAtPath("/nova_carter/chassis_link")
            composed_chassis.GetAttribute("xformOp:scale").Set(Gf.Vec3f(1, 1, 1))
            composed_chassis.GetAttribute("physics:mass").Set(50.0)
            deltas = collect_authored_deltas(interface, baseline)
            self.assertFalse(any(delta.spec_path == "/nova_carter/chassis_link.xformOp:scale" for delta in deltas))
            mass = [delta for delta in deltas if delta.spec_path == "/nova_carter/chassis_link.physics:mass"]
            self.assertEqual(len(mass), 1)
            self.assertEqual(mass[0].field, "attributeSpec")
            plans = plan_targeted_save(interface, baseline, deltas, self.profile)
            self.assertFalse(any(plan.property_name == "xformOp:scale" for plan in plans))
            mass_plan = next(plan for plan in plans if plan.property_name == "physics:mass")
            self.assertEqual(mass_plan.status, "ready", mass_plan.reason)
            self.assertEqual(mass_plan.target_layer_identifier, shared.GetRootLayer().identifier)

    def test_real_profile_filters_disabled_rules_and_source_namespace(self) -> None:
        """A disabled or excluded route must not be revived by a broader rule."""
        profile = RuleProfile.from_json(self.profile.to_json())
        physx = next(rule for rule in profile.rules if rule.name == "Route PhysX Properties")
        field = "physxRigidBody:solverPositionIterationCount"
        physx.enabled = False
        self.assertEqual(route_property(profile, self.prim, field).status, "unmatched")
        physx.enabled = True
        physx.params["ignore_properties"] = ["physx.*"]
        self.assertEqual(route_property(profile, self.prim, field).status, "unmatched")
        physx.params.pop("ignore_properties")
        physx.params["scope"] = "/Robot"
        physx.params["ignore_prim_names"] = ["Body"]
        self.assertEqual(route_property(profile, self.prim, field, source_prim_path="/Robot/Body").status, "unmatched")
        physx.params.pop("ignore_prim_names")
        self.assertEqual(
            route_property(profile, self.prim, field, source_prim_path="/Scene/Copy/Body").status, "unmatched"
        )
        self.assertEqual(route_property(profile, self.prim, field, source_prim_path="/Robot/Body").status, "routed")

    def test_registered_robot_api_routes_attribute_and_relationship(self) -> None:
        """The real registered API routes both robot field kinds to robot.usda."""
        for name in ("isaac:description", "isaac:physics:robotLinks"):
            with self.subTest(property=name):
                decision = route_property(self.profile, self.prim, name)
                self.assertEqual(
                    (decision.status, decision.destination, decision.schema_token),
                    ("routed", "payloads/robot.usda", "IsaacRobotAPI"),
                )
        # The adjacent PropertyRoutingRule has no `properties` predicates; the
        # positive result comes from the SchemaRoutingRule and registered API.
        rule = next(rule for rule in self.profile.rules if rule.name == "Route Isaac Robot Properties")
        self.assertNotIn("properties", rule.params)

    def test_whole_prim_field_uses_rule_destination_without_masking_bad_property_rule(self) -> None:
        """A PhysicsJoint field follows its whole-prim owner under the release profile."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            physics_dir = root / "payloads" / "Physics"
            physics_dir.mkdir(parents=True)
            base = Usd.Stage.CreateNew(str(root / "payloads" / "base.usda"))
            base.SetDefaultPrim(base.DefinePrim("/Robot", "Xform"))
            base.DefinePrim("/Robot/Joint", "PhysicsRevoluteJoint")
            base.GetRootLayer().Save()
            shared = Usd.Stage.CreateNew(str(physics_dir / "physics.usda"))
            shared.SetDefaultPrim(shared.DefinePrim("/Robot", "Xform"))
            shared.GetPrimAtPath("/Robot").CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).Set(1.0)
            shared.GetRootLayer().Save()
            engines = []
            for name in ("physx", "mujoco"):
                engine = Usd.Stage.CreateNew(str(physics_dir / f"{name}.usda"))
                engine.SetDefaultPrim(engine.DefinePrim("/Robot", "Xform"))
                engine.GetRootLayer().subLayerPaths.append("physics.usda")
                engine.GetRootLayer().Save()
                engines.append(engine)
            interface = Usd.Stage.CreateNew(str(root / "asset.usda"))
            top = interface.DefinePrim("/Robot", "Xform")
            interface.SetDefaultPrim(top)
            top.GetReferences().AddReference("payloads/base.usda")
            variants = top.GetVariantSets().AddVariantSet("Physics")
            for name, engine in zip(("PhysX", "MuJoCo"), engines, strict=True):
                variants.AddVariant(name)
                variants.SetVariantSelection(name)
                with variants.GetVariantEditContext():
                    top.GetPayloads().AddPayload(engine.GetRootLayer().identifier)
            variants.SetVariantSelection("PhysX")
            interface.GetRootLayer().Save()
            baseline = AuthoringBaseline.capture(interface)
            joint = interface.GetPrimAtPath("/Robot/Joint")
            self.assertEqual(joint.GetTypeName(), "PhysicsRevoluteJoint")
            joint.CreateAttribute("custom:review", Sdf.ValueTypeNames.String, custom=True).Set("approved")
            self.assertEqual(route_property(self.profile, joint, "custom:review").status, "routed")
            deltas = collect_authored_deltas(interface, baseline)
            plans = plan_targeted_save(interface, baseline, deltas, self.profile)
            field = next(plan for plan in plans if plan.property_name == "custom:review")
            self.assertEqual((field.status, field.route.status), ("ready", "routed"), field.reason)
            self.assertEqual(field.target_layer_identifier, shared.GetRootLayer().identifier)
            malformed = RuleProfile.from_json(self.profile.to_json())
            malformed.rules.insert(
                0,
                RuleSpec(
                    "Broken field destination",
                    "test.PropertyRoutingRule",
                    "payloads",
                    {"properties": ["custom:review"], "stage_name": "../unsafe.usda"},
                ),
            )
            blocked = next(
                plan
                for plan in plan_targeted_save(interface, baseline, deltas, malformed)
                if plan.property_name == "custom:review"
            )
            self.assertEqual((blocked.status, blocked.route.status), ("unresolved", "unsupported"))
            self.assertIn("no safe destination", blocked.reason)
            reviewed = validate_targeted_save(interface, baseline, plans, [field.delta.id])
            self.assertEqual(commit_targeted_save(interface, reviewed).failed, ())
            disk_physics = Sdf.Layer.OpenAsAnonymous(shared.GetRootLayer().identifier)
            self.assertEqual(disk_physics.GetAttributeAtPath("/Robot/Joint.custom:review").default, "approved")

    def test_generated_nested_robot_package_is_discovered(self) -> None:
        """Find robot and physics sites through base→robot→physics sublayers."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            payloads = root / "payloads"
            physics = payloads / "Physics"
            physics.mkdir(parents=True)
            shared = Usd.Stage.CreateNew(str(physics / "physics.usda"))
            shared.SetDefaultPrim(shared.DefinePrim("/Robot", "Xform"))
            shared.GetPrimAtPath("/Robot").CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).Set(1.0)
            shared.GetRootLayer().Save()
            engines = {}
            for name in ("physx", "mujoco"):
                engine = Usd.Stage.CreateNew(str(physics / f"{name}.usda"))
                engine.SetDefaultPrim(engine.DefinePrim("/Robot", "Xform"))
                engine.GetRootLayer().subLayerPaths.append("physics.usda")
                if name == "physx":
                    engine.GetPrimAtPath("/Robot").CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).Set(2.0)
                engine.GetRootLayer().Save()
                engines[name] = engine
            robot = Usd.Stage.CreateNew(str(payloads / "robot.usda"))
            robot.SetDefaultPrim(robot.DefinePrim("/Robot", "Xform"))
            robot.GetRootLayer().subLayerPaths.append("Physics/physics.usda")
            robot.GetPrimAtPath("/Robot").ApplyAPI("IsaacRobotAPI")
            robot.GetPrimAtPath("/Robot").CreateRelationship("isaac:physics:robotLinks").SetTargets(["/Robot/Body"])
            robot.GetRootLayer().Save()
            base = Usd.Stage.CreateNew(str(payloads / "base.usda"))
            base.SetDefaultPrim(base.DefinePrim("/Robot", "Xform"))
            base.DefinePrim("/Robot/Body", "Xform")
            base.GetRootLayer().subLayerPaths.append("robot.usda")
            base.GetRootLayer().Save()
            interface = Usd.Stage.CreateNew(str(root / "asset.usda"))
            top = interface.DefinePrim("/Robot", "Xform")
            interface.SetDefaultPrim(top)
            top.GetReferences().AddReference("payloads/base.usda")
            variants = top.GetVariantSets().AddVariantSet("Physics")
            for name, engine in (("None", None), ("PhysX", engines["physx"]), ("MuJoCo", engines["mujoco"])):
                variants.AddVariant(name)
                variants.SetVariantSelection(name)
                if engine is not None:
                    with variants.GetVariantEditContext():
                        top.GetPayloads().AddPayload(engine.GetRootLayer().identifier)
            variants.ClearVariantSelection()
            # Some generated assets retain a second Robot variant; it must not
            # obscure the two-engine Physics set when no Robot option is selected.
            robot_variants = top.GetVariantSets().AddVariantSet("Robot")
            robot_variants.AddVariant("None")
            robot_variants.AddVariant("Robot")
            robot_variants.SetVariantSelection("Robot")
            with robot_variants.GetVariantEditContext():
                top.GetPayloads().AddPayload(robot.GetRootLayer().identifier)
            robot_variants.ClearVariantSelection()
            interface.GetRootLayer().Save()
            structure = AssetStructureDetector().inspect(interface, "/Robot/Body")
            self.assertEqual(structure.status, Eligibility.ELIGIBLE, structure.reason)
            self.assertEqual(structure.base_layer_identifier, base.GetRootLayer().identifier)
            self.assertIn(shared.GetRootLayer().identifier, structure.shared_layer_identifiers)
            rows = discover_destination_sites(interface, "/Robot/Body", "physics:mass")
            by_layer = {row.layer_identifier: row for row in rows}
            self.assertIn(robot.GetRootLayer().identifier, by_layer)
            self.assertEqual(by_layer[robot.GetRootLayer().identifier].role, "robot")
            self.assertIn(shared.GetRootLayer().identifier, by_layer)
            self.assertEqual(variants.GetVariantSelection(), "")
            baseline = AuthoringBaseline.capture(interface)
            top.CreateAttribute("isaac:description", Sdf.ValueTypeNames.String).Set("reviewed robot")
            top.CreateRelationship("isaac:physics:robotLinks").SetTargets(["/Robot/Body"])
            deltas = collect_authored_deltas(interface, baseline)
            plans = plan_targeted_save(interface, baseline, deltas, self.profile)
            selected = []
            for name, field in (("isaac:description", "attributeSpec"), ("isaac:physics:robotLinks", "targetPaths")):
                candidate = next(plan for plan in plans if plan.property_name == name and plan.delta.field == field)
                self.assertEqual(candidate.status, "ready", candidate.reason)
                self.assertEqual(candidate.target_layer_identifier, robot.GetRootLayer().identifier)
                selected.append(candidate.delta.id)
            description_plan = next(
                plan
                for plan in plans
                if plan.property_name == "isaac:description" and plan.delta.field == "attributeSpec"
            )
            with self.assertRaises(SaveConflictError):
                validate_targeted_save(
                    interface,
                    baseline,
                    plans,
                    [description_plan.delta.id],
                    overrides={description_plan.delta.id: engines["physx"].GetRootLayer().identifier},
                )
            reviewed = validate_targeted_save(interface, baseline, plans, selected)
            result = commit_targeted_save(interface, reviewed)
            self.assertEqual(result.failed, ())
            disk_robot = Sdf.Layer.OpenAsAnonymous(str(payloads / "robot.usda"))
            self.assertEqual(disk_robot.GetAttributeAtPath("/Robot.isaac:description").default, "reviewed robot")
            self.assertEqual(
                tuple(
                    str(path)
                    for path in disk_robot.GetRelationshipAtPath(
                        "/Robot.isaac:physics:robotLinks"
                    ).targetPathList.explicitItems
                ),
                ("/Robot/Body",),
            )
            direct_baseline = AuthoringBaseline.capture(interface)
            robot_layer = robot.GetRootLayer()
            robot_layer.GetAttributeAtPath("/Robot.isaac:description").default = "direct robot edit"
            direct_deltas = collect_authored_deltas(interface, direct_baseline)
            direct_plans = plan_targeted_save(interface, direct_baseline, direct_deltas, self.profile)
            direct = next(
                plan
                for plan in direct_plans
                if plan.delta.layer_identifier == robot_layer.identifier and plan.property_name == "isaac:description"
            )
            self.assertEqual((direct.status, direct.route.status), ("ready", "direct"))
            direct_reviewed = validate_targeted_save(interface, direct_baseline, direct_plans, [direct.delta.id])
            self.assertEqual(commit_targeted_save(interface, direct_reviewed).failed, ())
            self.assertIn('isaac:description = "direct robot edit"', (payloads / "robot.usda").read_text())
            # A deliberate PhysX mass override stays in the engine layer,
            # while the shared mass remains the fallback for other variants.
            interface.SetEditTarget(interface.GetSessionLayer())
            variants.SetVariantSelection("PhysX")
            self.assertEqual(interface.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Get(), 2.0)
            engine_baseline = AuthoringBaseline.capture(interface)
            physx_layer = engines["physx"].GetRootLayer()
            physx_layer.GetAttributeAtPath("/Robot.physics:mass").default = 3.0
            engine_deltas = collect_authored_deltas(interface, engine_baseline)
            engine_plans = plan_targeted_save(interface, engine_baseline, engine_deltas, self.profile)
            override = next(
                plan
                for plan in engine_plans
                if plan.delta.layer_identifier == physx_layer.identifier and plan.property_name == "physics:mass"
            )
            self.assertEqual((override.status, override.route.status), ("ready", "direct"))
            engine_reviewed = validate_targeted_save(interface, engine_baseline, engine_plans, [override.delta.id])
            self.assertEqual(commit_targeted_save(interface, engine_reviewed).failed, ())
            self.assertIn("physics:mass = 3", Path(physx_layer.identifier).read_text())
            self.assertIn("physics:mass = 1", Path(shared.GetRootLayer().identifier).read_text())


if __name__ == "__main__":
    unittest.main()
