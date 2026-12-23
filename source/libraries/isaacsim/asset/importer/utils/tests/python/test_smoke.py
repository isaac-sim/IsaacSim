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

"""Verify standalone importability and the public importer-utils API.

The tests cover operation without Omni modules, PhysX helper reexports, submodule access, schema value formatting,
mimic attribute naming, and authoring helper attributes on a USD stage.
"""

from __future__ import annotations

import sys
import unittest


class TestSmoke(unittest.TestCase):
    """Import and namespace validation."""

    def test_import_physx_types(self) -> None:
        """Verify physx_types enums are importable."""
        from isaacsim.asset.importer.utils.impl.physx_types import (
            PhysxAttr,
            PhysxMimicAttr,
            PhysxMimicRel,
            PhysxSchema,
        )

        self.assertTrue(len(PhysxAttr) > 0)
        self.assertTrue(len(PhysxSchema) > 0)
        self.assertTrue(len(PhysxMimicAttr) > 0)
        self.assertTrue(len(PhysxMimicRel) > 0)

    def test_no_omni_modules(self) -> None:
        """No omni.* modules should be loaded after import."""
        from isaacsim.asset.importer.utils.impl.physx_types import PhysxAttr  # noqa: F401

        omni_mods = [m for m in sys.modules if m.startswith("omni.")]
        self.assertEqual(omni_mods, [], f"Unexpected omni modules: {omni_mods}")

    def test_top_level_function_reexports(self) -> None:
        """Public helpers documented in ``python_api.md`` must be importable from the package root."""
        # If the package's ``__init__.py`` forgets to re-export these names, this import block raises ``ImportError``.
        from isaacsim.asset.importer.utils import (  # noqa: F401
            MESH_APPROXIMATION_MAP,
            PHYSICS_AXIS_MAP,
            ROBOT_TYPE_TOKENS,
            USD_GEOMETRY_TYPES,
            PhysxAttr,
            PhysxMimicAttr,
            PhysxMimicRel,
            PhysxSchema,
            add_joint_schemas,
            add_rigid_body_schemas,
            apply_fix_base,
            apply_joint_drives,
            apply_link_density,
            apply_mjc_actuator_gains,
            clean_mesh_operation,
            collision_from_visuals,
            create_robot_schema,
            decimate_meshes_operation,
            decimate_visual_meshes_operation,
            delete_scope,
            enable_self_collision,
            fix_articulation_root_for_fixed_base,
            generate_mesh_uv_normals_operation,
            get_stage_id,
            get_stage_time_code,
            merge_mesh,
            merge_meshes_operation,
            open_stage,
            parse_robot_name,
            remove_custom_scopes,
            resolve_unique_path,
            run_asset_transformer_profile,
            save_stage,
            set_stage_time_code,
            validate_mesh_decimation_max_mean_error_mm,
        )

    def test_usd_optimize_core_importable(self) -> None:
        """Verify the supported Scene Optimizer core API is importable."""
        from usd_optimize.core import ExecutionContext, UsdOptimizeCore

        self.assertTrue(ExecutionContext is not None)
        self.assertTrue(UsdOptimizeCore is not None)

    def test_submodules_still_accessible(self) -> None:
        """Importing the submodules through the package root must still work."""
        from isaacsim.asset.importer.utils import (  # noqa: F401
            asset_utils,
            importer_utils,
            merge_mesh_utils,
            physx_types,
            stage_utils,
        )

        # Spot-check that the submodule actually re-exports a real attribute.
        self.assertTrue(callable(importer_utils.collision_from_visuals))


class TestFunctional(unittest.TestCase):
    """Schema compatibility and importer utility behavior tests."""

    def test_physx_attr_names(self) -> None:
        """Verify PhysxAttr enum values have correct attribute name format."""
        from isaacsim.asset.importer.utils.impl.physx_types import PhysxAttr

        for attr in PhysxAttr:
            self.assertIn(":", attr.name, f"{attr} missing colon in name")
            self.assertIsNotNone(attr.type, f"{attr} has None type")

    def test_schema_identifiers_used_by_importer_utils(self) -> None:
        """Verify schema identifiers used by importer utility operations."""
        from isaacsim.asset.importer.utils.impl.physx_types import PhysxSchema

        self.assertEqual(PhysxSchema.JOINT_AXIS_API.value, "PhysxJointAxisAPI")
        self.assertEqual(PhysxSchema.ARTICULATION_API.value, "PhysxArticulationAPI")
        self.assertEqual(PhysxSchema.MIMIC_JOINT_API.value, "PhysxMimicJointAPI")
        self.assertEqual(PhysxSchema.JOINT_STATE_API.value, "PhysicsJointStateAPI")

    def test_physx_joint_axis_schema_available_for_d6(self) -> None:
        """Verify the per-axis PhysX schema can be applied to a D6 joint."""
        from isaacsim.asset.importer.utils.impl.physx_types import PhysxSchema
        from pxr import Usd, UsdPhysics

        stage = Usd.Stage.CreateInMemory()
        joint = UsdPhysics.Joint.Define(stage, "/D6").GetPrim()

        self.assertTrue(joint.ApplyAPI(PhysxSchema.JOINT_AXIS_API, "rotX"))
        self.assertTrue(joint.HasAPI(PhysxSchema.JOINT_AXIS_API, "rotX"))

    def test_physx_joint_axis_schema_fallback_matches_runtime_contract(self) -> None:
        """Keep the codeless fallback aligned with the pinned per-axis PhysX schema."""
        import json
        from pathlib import Path

        from isaacsim.asset.importer.utils.impl import physx_types

        schemas_dir = Path(physx_types.__file__).parent / "schemas"
        plugin_info = json.loads((schemas_dir / "plugInfo.json").read_text())
        schema_type = plugin_info["Plugins"][0]["Info"]["Types"]["PhysxSchemaPhysxJointAxisAPI"]
        self.assertEqual(schema_type["schemaIdentifier"], "PhysxJointAxisAPI")
        self.assertEqual(schema_type["schemaKind"], "multipleApplyAPI")

        generated_schema = (schemas_dir / "generatedSchema.usda").read_text()
        self.assertIn('class "PhysxJointAxisAPI"', generated_schema)
        for attribute in (
            "armature",
            "dynamicFrictionEffort",
            "maxJointVelocity",
            "staticFrictionEffort",
            "viscousFrictionCoefficient",
        ):
            self.assertIn(f"physxJointAxis:__INSTANCE_NAME__:{attribute}", generated_schema)

    def test_add_joint_schemas_applies_drive_and_state_apis(self) -> None:
        """Apply drive and joint-state APIs to single-axis joints."""
        from isaacsim.asset.importer.utils import add_joint_schemas
        from isaacsim.asset.importer.utils.impl.physx_types import PhysxSchema
        from pxr import Usd, UsdGeom, UsdPhysics

        stage = Usd.Stage.CreateInMemory()
        UsdGeom.Xform.Define(stage, "/World")
        revolute = UsdPhysics.RevoluteJoint.Define(stage, "/World/Revolute").GetPrim()
        prismatic = UsdPhysics.PrismaticJoint.Define(stage, "/World/Prismatic").GetPrim()

        add_joint_schemas(stage)

        self.assertTrue(revolute.HasAPI(UsdPhysics.DriveAPI, "angular"))
        self.assertTrue(revolute.HasAPI(PhysxSchema.JOINT_STATE_API, "angular"))
        self.assertTrue(prismatic.HasAPI(UsdPhysics.DriveAPI, "linear"))
        self.assertTrue(prismatic.HasAPI(PhysxSchema.JOINT_STATE_API, "linear"))

    def test_physx_mimic_format(self) -> None:
        """Verify mimic attr/rel format methods produce correct strings."""
        from isaacsim.asset.importer.utils.impl.physx_types import PhysxMimicAttr, PhysxMimicRel

        self.assertEqual(PhysxMimicAttr.GEARING.format("rotZ"), "physxMimicJoint:rotZ:gearing")
        self.assertEqual(PhysxMimicAttr.OFFSET.format("rotX"), "physxMimicJoint:rotX:offset")
        self.assertEqual(PhysxMimicRel.REFERENCE_JOINT.format("rotZ"), "physxMimicJoint:rotZ:referenceJoint")

    def test_physx_attr_descriptors_author_values(self) -> None:
        """Author USD attributes through PhysxAttr descriptors."""
        from isaacsim.asset.importer.utils.impl.physx_types import PhysxAttr
        from pxr import Usd, UsdGeom, UsdPhysics

        stage = Usd.Stage.CreateInMemory()
        UsdGeom.Xform.Define(stage, "/World")
        joint = UsdPhysics.RevoluteJoint.Define(stage, "/World/joint")
        prim = joint.GetPrim()

        prim.CreateAttribute(PhysxAttr.JOINT_ARMATURE.name, PhysxAttr.JOINT_ARMATURE.type).Set(0.1)
        prim.CreateAttribute(PhysxAttr.JOINT_FRICTION.name, PhysxAttr.JOINT_FRICTION.type).Set(0.5)
        prim.CreateAttribute(PhysxAttr.JOINT_MAX_VELOCITY.name, PhysxAttr.JOINT_MAX_VELOCITY.type).Set(180.0)

        self.assertAlmostEqual(prim.GetAttribute(PhysxAttr.JOINT_ARMATURE.name).Get(), 0.1)
        self.assertAlmostEqual(prim.GetAttribute(PhysxAttr.JOINT_FRICTION.name).Get(), 0.5)
        self.assertAlmostEqual(prim.GetAttribute(PhysxAttr.JOINT_MAX_VELOCITY.name).Get(), 180.0)

    def test_stage_time_code_helpers(self) -> None:
        """Verify stage time-code helpers query and author a standalone USD stage."""
        from isaacsim.asset.importer.utils import get_stage_time_code, set_stage_time_code
        from pxr import Usd

        stage = Usd.Stage.CreateInMemory()
        set_stage_time_code(stage, start_time_code=1.0, end_time_code=100.0, time_codes_per_second=30.0)

        self.assertEqual(get_stage_time_code(stage), (1.0, 100.0, 30.0))

    def test_authored_physx_joint_metadata_migrates_to_newton(self) -> None:
        """Migrate authored PhysX joint tuning through raw schema metadata."""
        from isaacsim.asset.importer.utils.impl.physx_types import PhysxAttr
        from isaacsim.asset.importer.utils.impl.urdf_to_mjc_physx_conversion_utils import convert_physx_to_mjc
        from pxr import Usd, UsdPhysics

        stage = Usd.Stage.CreateInMemory()
        joint = UsdPhysics.RevoluteJoint.Define(stage, "/joint").GetPrim()
        joint.AddAppliedSchema("PhysxJointAPI")
        joint.CreateAttribute(PhysxAttr.JOINT_ARMATURE.name, PhysxAttr.JOINT_ARMATURE.type).Set(0.1)
        joint.CreateAttribute(PhysxAttr.JOINT_FRICTION.name, PhysxAttr.JOINT_FRICTION.type).Set(0.2)
        joint.CreateAttribute(PhysxAttr.JOINT_MAX_VELOCITY.name, PhysxAttr.JOINT_MAX_VELOCITY.type).Set(30.0)

        self.assertIn("PhysxJointAPI", joint.GetMetadata("apiSchemas").GetAppliedItems())

        convert_physx_to_mjc(joint, author_reference=False)

        self.assertTrue(joint.HasAPI("NewtonJointAPI"))
        self.assertAlmostEqual(joint.GetAttribute("newton:armature").Get(), 0.1)
        self.assertAlmostEqual(joint.GetAttribute("newton:friction").Get(), 0.2)
        self.assertAlmostEqual(joint.GetAttribute("newton:velocityLimit").Get(), 30.0)
        api_schemas = joint.GetMetadata("apiSchemas")
        self.assertTrue(api_schemas is None or "PhysxJointAPI" not in api_schemas.GetAppliedItems())

    def test_convert_joints_attributes_registers_mjc_and_newton_schemas(self) -> None:
        """Verify standalone URDF conversion registers MuJoCo and Newton schemas before applying them."""
        from isaacsim.asset.importer.utils.impl.urdf_to_mjc_physx_conversion_utils import (
            convert_joints_attributes,
        )
        from pxr import Usd, UsdGeom, UsdPhysics

        stage = Usd.Stage.CreateInMemory()
        stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/robot").GetPrim())
        joint = UsdPhysics.RevoluteJoint.Define(stage, "/robot/joint").GetPrim()

        convert_joints_attributes(stage)

        self.assertTrue(joint.HasAPI("MjcJointAPI"))
        self.assertIsNotNone(Usd.SchemaRegistry().FindAppliedAPIPrimDefinition("NewtonMaterialAPI"))


if __name__ == "__main__":
    unittest.main()
