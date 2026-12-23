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

"""Pass-scoped occurrence index behavior for selective Save planning."""

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from isaacsim.asset.transformer.authoring import targeted_save as save
from isaacsim.asset.transformer.models import RuleProfile
from pxr import Sdf, Usd


class TestSavePlanOccurrenceIndex(unittest.TestCase):
    """Exercise remapping and one-pass filtering with real USD composition."""

    def test_referenced_source_twice_remains_ambiguous(self) -> None:
        """One authored site visible at two scene prims has no unique route."""
        with tempfile.TemporaryDirectory() as directory:
            source = Usd.Stage.CreateNew(str(Path(directory) / "robot.usda"))
            robot = source.DefinePrim("/Robot", "Xform")
            source.SetDefaultPrim(robot)
            robot.CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).Set(1.0)
            source.GetRootLayer().Save()
            scene = Usd.Stage.CreateNew(str(Path(directory) / "scene.usda"))
            for name in ("Left", "Right"):
                scene.DefinePrim(f"/World/{name}", "Xform").GetReferences().AddReference("robot.usda")
            scene.GetRootLayer().Save()
            delta = save.AuthoredDelta(
                "mass", source.GetRootLayer().identifier, "/Robot.physics:mass", "default", "1", "2", "candidate", ""
            )
            baseline = save.AuthoringBaseline.capture(scene)
            with patch.object(save, "_occurrence_index", wraps=save._occurrence_index) as index:
                plans = tuple(save.iter_targeted_save_plans(scene, baseline, (delta, delta), RuleProfile("None", [])))
            self.assertEqual(index.call_count, 1)
            self.assertEqual(len(plans), 2)
            self.assertTrue(all(plan.status == "unresolved" for plan in plans))
            self.assertTrue(all(plan.reason == "Source has no unique occurrence" for plan in plans))
            self.assertEqual(
                save._occurrence_index(scene, (delta,))[(delta.layer_identifier, delta.spec_path)],
                (("/World/Left", "physics:mass"), ("/World/Right", "physics:mass")),
            )

    def test_unrelated_property_stacks_are_not_queried(self) -> None:
        """Only names requested by candidate deltas incur property stack reads."""
        stage = Usd.Stage.CreateInMemory("many-props.usda")
        robot = stage.DefinePrim("/Robot", "Xform")
        robot.CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).Set(1.0)
        for index in range(50):
            robot.CreateAttribute(f"geometry:unrelated{index}", Sdf.ValueTypeNames.Float).Set(float(index))
        layer = stage.GetRootLayer()
        delta = save.AuthoredDelta(
            "mass", layer.identifier, "/Robot.physics:mass", "default", "1", "2", "candidate", ""
        )
        baseline = save.AuthoringBaseline.capture(stage)
        original = Usd.Property.GetPropertyStack

        def guarded_stack(property_: Usd.Property) -> list[Sdf.PropertySpec]:
            """Reject a stack query for unrelated geometry.

            Args:
                property_: Property whose authored specs would be queried.

            Returns:
                Authored property specs for the requested mass field.
            """
            if property_.GetName() != "physics:mass":
                raise AssertionError("Unrelated property stack was scanned")
            return original(property_)

        with patch.object(Usd.Property, "GetPropertyStack", guarded_stack):
            plans = save.plan_targeted_save(stage, baseline, (delta,), RuleProfile("None", []))
        self.assertEqual(len(plans), 1)
        self.assertEqual(plans[0].composed_prim_path, "/Robot")
        self.assertEqual(plans[0].property_name, "physics:mass")


if __name__ == "__main__":
    unittest.main()
