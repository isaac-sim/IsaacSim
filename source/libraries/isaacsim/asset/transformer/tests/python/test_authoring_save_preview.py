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

"""Exact read-only Save preview for source and existing destination opinions."""

import ast
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from isaacsim.asset.transformer.authoring.save_preview import SavePreviewContext, preview_targeted_save_plan
from isaacsim.asset.transformer.authoring.targeted_save import (
    AuthoringBaseline,
    collect_authored_deltas,
    plan_targeted_save,
)
from isaacsim.asset.transformer.models import RuleProfile, RuleSpec
from pxr import Sdf, Usd


class TestSavePreview(unittest.TestCase):
    """Review a new interface mass over an existing shared physics mass."""

    def test_source_absence_existing_destination_and_override(self) -> None:
        """Distinguish absent baseline, authored source, and proposed target."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            physics = root / "payloads" / "Physics"
            physics.mkdir(parents=True)
            base = Usd.Stage.CreateNew(str(root / "base.usda"))
            base.SetDefaultPrim(base.DefinePrim("/Robot", "Xform"))
            base.GetRootLayer().Save()
            shared = Usd.Stage.CreateNew(str(physics / "physics.usda"))
            shared_prim = shared.DefinePrim("/Robot", "Xform")
            shared.SetDefaultPrim(shared_prim)
            shared_prim.CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).Set(0.5)
            shared.GetRootLayer().Save()
            engine = Usd.Stage.CreateNew(str(physics / "physx.usda"))
            engine.SetDefaultPrim(engine.DefinePrim("/Robot", "Xform"))
            engine.GetRootLayer().subLayerPaths.append("physics.usda")
            engine.GetRootLayer().Save()
            stage = Usd.Stage.CreateNew(str(root / "asset.usda"))
            robot = stage.DefinePrim("/Robot", "Xform")
            stage.SetDefaultPrim(robot)
            robot.GetReferences().AddReference("base.usda")
            robot.GetReferences().AddReference("payloads/Physics/physx.usda")
            stage.GetRootLayer().Save()
            baseline = AuthoringBaseline.capture(stage)
            attribute = robot.CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float)
            attribute.Set(50.0)
            attribute.SetDisplayName("Mass for review")
            profile = RuleProfile(
                "Mass",
                rules=[
                    RuleSpec(
                        "Shared mass",
                        "test.PropertyRoutingRule",
                        "payloads/Physics",
                        {"stage_name": "physics.usda", "properties": ["physics:mass"]},
                    )
                ],
            )
            deltas = collect_authored_deltas(stage, baseline)
            plans = plan_targeted_save(stage, baseline, deltas, profile)
            self.assertEqual(len(plans), 1, (deltas, plans))
            self.assertEqual(plans[0].delta.field, "attributeSpec")
            self.assertEqual(plans[0].status, "ready", plans)
            plan = next(plan for plan in plans if plan.status == "ready")
            images = {layer.identifier: (layer.ExportToString(), layer.dirty) for layer in stage.GetUsedLayers()}
            with mock.patch(
                "isaacsim.asset.transformer.authoring.targeted_save.LocalPersistenceBackend.read_bytes",
                side_effect=AssertionError("preview read storage"),
            ):
                preview = preview_targeted_save_plan(stage, baseline, plan)
            self.assertEqual(preview.status, "ready")
            self.assertEqual(preview.source_baseline_text, "(no local opinion)")
            source_fields = dict(ast.literal_eval(preview.source_current_text))
            self.assertEqual(source_fields["default"], "50.0")
            self.assertEqual(source_fields["displayName"], repr("Mass for review"))
            self.assertEqual(preview.source_proposed_text, "(no local opinion)")
            self.assertEqual(dict(ast.literal_eval(preview.destination_baseline_text))["default"], "0.5")
            self.assertEqual(dict(ast.literal_eval(preview.destination_current_text))["default"], "0.5")
            proposed_fields = dict(ast.literal_eval(preview.destination_proposed_text))
            self.assertEqual(proposed_fields["default"], "50.0")
            self.assertEqual(proposed_fields["displayName"], repr("Mass for review"))
            self.assertEqual(preview.destination_primary_current_text, "0.5")
            self.assertEqual(preview.destination_primary_proposed_text, "50.0")
            self.assertTrue(preview.destination_primary_default_changed)
            self.assertIs(preview.destination_data_changed, True)
            self.assertEqual(preview.destination_layer_identifier, shared.GetRootLayer().identifier)
            override = preview_targeted_save_plan(
                stage, baseline, plan, overrides={plan.delta.id: engine.GetRootLayer().identifier}
            )
            self.assertEqual(override.status, "ready")
            self.assertEqual(override.destination_layer_identifier, engine.GetRootLayer().identifier)
            self.assertEqual(override.destination_baseline_text, "(no local opinion)")
            self.assertEqual(override.destination_current_text, "(no local opinion)")
            override_fields = dict(ast.literal_eval(override.destination_proposed_text))
            self.assertEqual(override_fields["default"], "50.0")
            self.assertEqual(override_fields["displayName"], repr("Mass for review"))
            self.assertEqual(override.destination_primary_current_text, "(no local opinion)")
            self.assertEqual(override.destination_primary_proposed_text, "50.0")
            self.assertEqual(override.source_proposed_text, "(no local opinion)")
            base_override = preview_targeted_save_plan(
                stage, baseline, plan, overrides={plan.delta.id: base.GetRootLayer().identifier}
            )
            self.assertEqual(base_override.status, "ready")
            self.assertEqual(base_override.source_proposed_text, "(no local opinion)")
            interface_override = preview_targeted_save_plan(
                stage, baseline, plan, overrides={plan.delta.id: stage.GetRootLayer().identifier}
            )
            self.assertEqual(interface_override.status, "ready")
            self.assertEqual(interface_override.source_proposed_text, preview.source_current_text)
            self.assertFalse(interface_override.destination_primary_default_changed)
            self.assertIsNone(interface_override.destination_data_changed)
            engine_profile = RuleProfile(
                "Engine mass",
                rules=[
                    RuleSpec(
                        "Engine",
                        "test.PropertyRoutingRule",
                        "payloads/Physics",
                        {"stage_name": "physx.usda", "properties": ["physics:mass"]},
                    )
                ],
            )
            engine_plan = next(
                item for item in plan_targeted_save(stage, baseline, deltas, engine_profile) if item.status == "ready"
            )
            shared_override = preview_targeted_save_plan(
                stage, baseline, engine_plan, overrides={engine_plan.delta.id: shared.GetRootLayer().identifier}
            )
            self.assertEqual(shared_override.status, "ready")
            self.assertEqual(
                {layer.identifier: (layer.ExportToString(), layer.dirty) for layer in stage.GetUsedLayers()}, images
            )
            engine.GetPrimAtPath("/Robot").CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).Set(50.0)
            changed_destination = preview_targeted_save_plan(
                stage, baseline, plan, overrides={plan.delta.id: engine.GetRootLayer().identifier}
            )
            self.assertIsNone(changed_destination.destination_data_changed)
            engine.GetRootLayer().Save()
            settled_baseline = AuthoringBaseline.capture(stage)
            matching_override = preview_targeted_save_plan(
                stage, settled_baseline, plan, overrides={plan.delta.id: engine.GetRootLayer().identifier}
            )
            self.assertEqual(matching_override.status, "ready")
            self.assertIs(matching_override.destination_data_changed, False)

    def test_bulk_context_reuses_baseline_and_destination_discovery(self) -> None:
        """Many selected attributes parse each destination once and retain parity."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            physics = root / "payloads" / "Physics"
            physics.mkdir(parents=True)
            base = Usd.Stage.CreateNew(str(root / "base.usda"))
            base.SetDefaultPrim(base.DefinePrim("/Robot", "Xform"))
            base.GetRootLayer().Save()
            shared = Usd.Stage.CreateNew(str(physics / "physics.usda"))
            shared_prim = shared.DefinePrim("/Robot", "Xform")
            shared.SetDefaultPrim(shared_prim)
            shared_prim.CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).Set(0.5)
            shared.GetRootLayer().Save()
            engine = Usd.Stage.CreateNew(str(physics / "physx.usda"))
            engine.SetDefaultPrim(engine.DefinePrim("/Robot", "Xform"))
            engine.GetRootLayer().subLayerPaths.append("physics.usda")
            engine.GetRootLayer().Save()
            stage = Usd.Stage.CreateNew(str(root / "asset.usda"))
            robot = stage.DefinePrim("/Robot", "Xform")
            stage.SetDefaultPrim(robot)
            robot.GetReferences().AddReference("base.usda")
            robot.GetReferences().AddReference("payloads/Physics/physx.usda")
            stage.GetRootLayer().Save()
            baseline = AuthoringBaseline.capture(stage)
            for index in range(120):
                robot.CreateAttribute(f"custom:value{index}", Sdf.ValueTypeNames.Float).Set(float(index))
            deltas = collect_authored_deltas(stage, baseline)
            all_plans = plan_targeted_save(stage, baseline, deltas, RuleProfile("Base", rules=[]))
            plans = tuple(plan for plan in all_plans if plan.status == "ready")
            self.assertEqual(len(plans), 120, (deltas[:2], all_plans[:2]))
            overrides = {plan.delta.id: shared.GetRootLayer().identifier for plan in plans}
            first_single = preview_targeted_save_plan(
                stage, baseline, plans[0], selected_plans=plans, overrides=overrides
            )
            one_shot = [
                preview_targeted_save_plan(stage, baseline, plan, selected_plans=plans, overrides=overrides)
                for plan in plans[:3]
            ]
            from isaacsim.asset.transformer.authoring import save_preview

            with (
                mock.patch.object(save_preview, "_clone", wraps=save_preview._clone) as clone,
                mock.patch.object(
                    save_preview, "discover_destination_sites", wraps=save_preview.discover_destination_sites
                ) as discover,
                mock.patch.object(
                    save_preview.AssetStructureDetector,
                    "inspect",
                    autospec=True,
                    wraps=save_preview.AssetStructureDetector.inspect,
                ) as inspect,
            ):
                context = SavePreviewContext(stage, baseline)
                previews = [context.preview(plan, selected_plans=plans, overrides=overrides) for plan in plans]
            self.assertEqual(previews[:3], one_shot)
            self.assertEqual(previews[0], first_single)
            self.assertTrue(all(preview.status == "ready" for preview in previews))
            self.assertEqual(clone.call_count, 1)
            self.assertEqual(discover.call_count, 1)
            self.assertLessEqual(inspect.call_count, 2)
            final_overrides = dict(overrides)
            final_overrides.pop(plans[0].delta.id)
            self.assertEqual(
                context.preview(plans[1], selected_plans=plans, overrides=final_overrides),
                preview_targeted_save_plan(stage, baseline, plans[1], selected_plans=plans, overrides=final_overrides),
            )


if __name__ == "__main__":
    unittest.main()
