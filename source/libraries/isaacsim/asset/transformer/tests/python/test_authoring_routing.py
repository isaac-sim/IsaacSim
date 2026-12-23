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

"""Ordered profile routing tests (F13, F16, A03)."""

import unittest

from isaacsim.asset.transformer.authoring.routing import route_property
from isaacsim.asset.transformer.models import RuleProfile, RuleSpec
from pxr import Sdf, Usd, UsdPhysics


class TestAuthoringRouting(unittest.TestCase):
    """Share batch rule predicates without importing the Kit-dependent rules package."""

    def setUp(self) -> None:
        """Create a small profile with the release profile's relevant rule order."""
        self.profile = RuleProfile(
            profile_name="Structure",
            rules=[
                RuleSpec(
                    name="Newton first",
                    type="pkg.PropertyRoutingRule",
                    destination="payloads/Physics",
                    params={"stage_name": "physics.usda", "properties": ["^newton:mimicJoint$"]},
                ),
                RuleSpec(
                    name="PhysX",
                    type="pkg.PropertyRoutingRule",
                    destination="payloads/Physics",
                    params={"stage_name": "physx.usda", "properties": ["physx.*"]},
                ),
                RuleSpec(
                    name="Shared API",
                    type="pkg.SchemaRoutingRule",
                    destination="payloads/Physics",
                    params={
                        "stage_name": "physics.usda",
                        "schemas": ["Physics.*"],
                        "ignore_schemas": ["PhysicsCollisionAPI"],
                    },
                ),
                RuleSpec(
                    name="Other physics",
                    type="pkg.PrimRoutingRule",
                    destination="payloads/Physics",
                    params={"stage_name": "physics.usda", "prim_types": ["Physics.*"]},
                ),
            ],
        )
        self.stage = Usd.Stage.CreateInMemory()
        self.prim = self.stage.DefinePrim("/Robot/Body", "Xform")
        UsdPhysics.MassAPI.Apply(self.prim)
        self.prim.CreateAttribute("newton:mimicJoint", Sdf.ValueTypeNames.Bool, custom=True).Set(True)
        self.prim.CreateAttribute(
            "physxRigidBody:solverPositionIterationCount", Sdf.ValueTypeNames.Int, custom=True
        ).Set(8)
        self.prim.CreateAttribute("custom:unknown", Sdf.ValueTypeNames.Float, custom=True).Set(2.0)

    def test_schema_property_and_ordered_property_matches(self) -> None:
        """Route mass by schema and Newton mimic by the first property rule."""
        mass = route_property(self.profile, self.prim, "physics:mass")
        self.assertEqual(
            (mass.status, mass.destination, mass.schema_token),
            ("routed", "payloads/Physics/physics.usda", "PhysicsMassAPI"),
        )
        mimic = route_property(self.profile, self.prim, "newton:mimicJoint")
        self.assertEqual((mimic.status, mimic.rule_name), ("routed", "Newton first"))
        physx = route_property(self.profile, self.prim, "physxRigidBody:solverPositionIterationCount")
        self.assertEqual((physx.status, physx.destination), ("routed", "payloads/Physics/physx.usda"))
        self.assertEqual(route_property(self.profile, self.prim, "custom:unknown").status, "unmatched")

    def test_multi_apply_schema_and_source_namespace_scope(self) -> None:
        """Match drive instance properties and source paths under scene renaming."""
        self.prim.ApplyAPI(UsdPhysics.DriveAPI, "angular")
        self.prim.CreateAttribute("drive:angular:physics:stiffness", Sdf.ValueTypeNames.Float).Set(1.0)
        profile = RuleProfile(
            "drive",
            rules=[
                RuleSpec(
                    "Drive",
                    "test.SchemaRoutingRule",
                    "payloads/Physics",
                    {"schemas": ["PhysicsDriveAPI:.*"], "scope": "/Robot", "prim_names": ["Body"]},
                )
            ],
        )
        decision = route_property(profile, self.prim, "drive:angular:physics:stiffness", source_prim_path="/Robot/Body")
        self.assertEqual(decision.status, "routed")
        self.assertEqual(decision.destination, "payloads/Physics/schemas.usda")
        self.assertEqual(decision.schema_token, "PhysicsDriveAPI:angular")
        self.assertEqual(
            route_property(
                profile, self.prim, "drive:angular:physics:stiffness", source_prim_path="/Scene/Left"
            ).status,
            "unmatched",
        )

    def test_whole_prim_rule_owns_descendants_and_honors_exclusions(self) -> None:
        """A whole-prim copy owns child properties, with the same batch filters."""
        self.stage.DefinePrim("/Robot/Joint", "PhysicsRevoluteJoint")
        child = self.stage.DefinePrim("/Robot/Joint/Frame", "Xform")
        child.CreateAttribute("custom:frame", Sdf.ValueTypeNames.Float).Set(1.0)
        decision = route_property(self.profile, child, "custom:frame")
        self.assertEqual((decision.status, decision.rule_name), ("routed", "Other physics"))
        self.profile.rules[-1].params["ignore_prim_types"] = ["PhysicsRevoluteJoint"]
        self.assertEqual(route_property(self.profile, child, "custom:frame").status, "unmatched")

    def test_multi_apply_schema_uses_registered_class_properties(self) -> None:
        """An instance owns its schema properties without taking unrelated names."""
        self.prim.ApplyAPI(UsdPhysics.DriveAPI, "angular")
        self.prim.CreateAttribute("drive:angular:custom", Sdf.ValueTypeNames.Float).Set(1.0)
        profile = RuleProfile(
            "drive", rules=[RuleSpec("Drive", "test.SchemaRoutingRule", "", {"schemas": ["PhysicsDriveAPI:.*"]})]
        )
        self.assertEqual(route_property(profile, self.prim, "drive:angular:physics:damping").status, "routed")
        self.assertEqual(route_property(profile, self.prim, "drive:angular:custom").status, "unmatched")

    def test_disabled_exclusion_and_invalid_destinations(self) -> None:
        """Preserve filters and require an explicit safe route."""
        self.profile.rules[1].enabled = False
        self.assertEqual(
            route_property(self.profile, self.prim, "physxRigidBody:solverPositionIterationCount").status, "unmatched"
        )
        self.profile.rules[1].enabled = True
        self.profile.rules[1].params["ignore_properties"] = ["physx.*"]
        self.assertEqual(
            route_property(self.profile, self.prim, "physxRigidBody:solverPositionIterationCount").status, "unmatched"
        )
        self.profile.rules[1].params["ignore_properties"] = []
        self.profile.rules[1].params["stage_name"] = "../outside.usda"
        self.assertEqual(
            route_property(self.profile, self.prim, "physxRigidBody:solverPositionIterationCount").status, "unsupported"
        )


if __name__ == "__main__":
    unittest.main()
