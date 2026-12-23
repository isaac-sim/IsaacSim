# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Validate physics API schemas and the removal of deprecated sensor types."""

import subprocess
import sys
import unittest

import isaacsim.sensors.physics.schema  # noqa: F401
from pxr import Tf, Usd, UsdGeom


class TestPhysicsSensorSchemas(unittest.TestCase):
    """Verify standalone registration, composition, and compatibility metadata."""

    def test_standalone_registration_in_fresh_process(self) -> None:
        """Register physics and upstream sensor plugins without simulator imports."""
        script = """
import isaacsim.sensors.physics.schema
from pxr import Usd, UsdGeom
import sys
stage = Usd.Stage.CreateInMemory()
prim = stage.DefinePrim('/Sensor', 'IsaacContactSensor')
assert prim.ApplyAPI('IsaacContactSensorAPI')
assert prim.IsA(UsdGeom.Xformable)
assert 'OmniSensorAPI' in prim.GetAppliedSchemas()
assert not prim.GetAttribute('sensorPeriod')
assert prim.GetAttribute('omni:sensor:frameRate').Get() == (0, 1)
assert not any(n.startswith(('isaacsim.client', 'isaacsim.context', 'ovstage', 'ovrtx')) for n in sys.modules)
"""
        result = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True, check=False, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_reject_incompatible_registered_plugin(self) -> None:
        """Reject legacy or unsupported plugin metadata before schemas are queried."""
        script = """
import json
import sys
import tempfile
from pathlib import Path
from pxr import Plug
with tempfile.TemporaryDirectory() as directory:
    manifest = {"Plugins": [{"Name": "isaacSensorSchema", "Type": "resource",
                             "Root": ".", "ResourcePath": ".", "Info": json.loads(sys.argv[1])}]}
    Path(directory, "plugInfo.json").write_text(json.dumps(manifest))
    Plug.Registry().RegisterPlugins(directory)
    try:
        import isaacsim.sensors.physics.schema
    except RuntimeError as error:
        assert "Incompatible isaacSensorSchema" in str(error), error
    else:
        raise AssertionError("An incompatible plugin was accepted")
"""
        for metadata in ("{}", '{"IsaacPhysicsSensorSchemaVersion": 2}'):
            with self.subTest(metadata=metadata):
                result = subprocess.run(
                    [sys.executable, "-c", script, metadata], capture_output=True, text=True, check=False, timeout=30
                )
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_physics_models_compose_common_api(self) -> None:
        """Compose common fields, without the removed enabled and sensorPeriod attributes."""
        stage = Usd.Stage.CreateInMemory()
        for name in ("Contact", "Imu", "JointState", "Raycast"):
            with self.subTest(name=name):
                prim = stage.DefinePrim("/" + name, "Isaac" + name + "Sensor")
                schema = "Isaac" + name + "SensorAPI"
                self.assertTrue(prim.ApplyAPI(Tf.Type.FindByName("IsaacSensor" + schema)))
                self.assertIn("IsaacPhysicsSensorAPI", prim.GetAppliedSchemas())
                self.assertEqual(
                    prim.GetAttribute("omni:sensor:modelName").Get(),
                    "Isaac" + name + "Sensor",
                )
                self.assertEqual(prim.GetAttribute("omni:sensor:frameRate").Get(), (0, 1))
                self.assertTrue(prim.HasAPI("IsaacPhysicsSensorAPI"))
                # No schema defines the removed attributes.
                self.assertFalse(prim.GetAttribute("enabled"))
                self.assertFalse(prim.GetAttribute("sensorPeriod"))
                definition = Usd.SchemaRegistry().FindAppliedAPIPrimDefinition(schema)
                self.assertNotIn("enabled", definition.GetPropertyNames())
                self.assertNotIn("sensorPeriod", definition.GetPropertyNames())

    def test_api_applicability_matches_sensor_types(self) -> None:
        """Allow each model API only on its corresponding concrete sensor type."""
        stage = Usd.Stage.CreateInMemory()
        models = ("IsaacContactSensor", "IsaacImuSensor", "IsaacJointStateSensor", "IsaacRaycastSensor")
        for type_name in (*models, "OmniSensor", "Camera", "Xform"):
            prim = stage.DefinePrim("/" + type_name, type_name)
            with self.subTest(type_name=type_name):
                self.assertEqual(bool(prim.CanApplyAPI("IsaacPhysicsSensorAPI")), type_name in models)
                for model in models:
                    self.assertEqual(bool(prim.CanApplyAPI(model + "API")), type_name == model)

    def test_contact_and_imu_defaults(self) -> None:
        """Check measurement defaults retained from the physics schemas."""
        stage = Usd.Stage.CreateInMemory()
        contact = stage.DefinePrim("/Contact", "IsaacContactSensor")
        contact.AddAppliedSchema("IsaacContactSensorAPI")
        self.assertAlmostEqual(contact.GetAttribute("threshold").Get()[0], 0.01)
        self.assertEqual(contact.GetAttribute("radius").Get(), -1)
        imu = stage.DefinePrim("/Imu", "IsaacImuSensor")
        imu.AddAppliedSchema("IsaacImuSensorAPI")
        for name in (
            "linearAccelerationFilterWidth",
            "angularVelocityFilterWidth",
            "orientationFilterWidth",
        ):
            self.assertEqual(imu.GetAttribute(name).Get(), 1)

    def test_joint_state_sensor_has_only_common_fields(self) -> None:
        """Keep the joint state API free of sensor-specific properties, because the articulation defines its output."""
        stage = Usd.Stage.CreateInMemory()
        sensor = stage.DefinePrim("/Robot/JointState", "IsaacJointStateSensor")
        sensor.AddAppliedSchema("IsaacJointStateSensorAPI")
        self.assertEqual(sensor.GetAttribute("omni:sensor:modelName").Get(), "IsaacJointStateSensor")
        self.assertFalse(sensor.GetAttribute("sensorPeriod"))

    def test_raycast_defaults_form_a_valid_ray(self) -> None:
        """Require consistent ray counts and local vectors in the default pattern."""
        stage = Usd.Stage.CreateInMemory()
        prim = stage.DefinePrim("/Raycast", "IsaacRaycastSensor")
        prim.AddAppliedSchema("IsaacRaycastSensorAPI")
        self.assertEqual(prim.GetAttribute("numRays").Get(), 1)
        self.assertEqual(list(prim.GetAttribute("rayOrigins").Get()[0]), [0, 0, 0])
        self.assertEqual(list(prim.GetAttribute("rayDirections").Get()[0]), [1, 0, 0])
        self.assertEqual(len(prim.GetAttribute("rayTimeOffsets").Get()), 0)
        self.assertEqual(prim.GetAttribute("outputFrameOfReference").Get(), "SENSOR")

    def test_existing_typed_assets_resolve_inheritance_and_defaults(self) -> None:
        """Recognize retained type names without authoring any API memberships."""
        stage = Usd.Stage.CreateInMemory()
        stage.GetRootLayer().ImportFromString("""#usda 1.0
        def IsaacContactSensor "Contact" {
            float radius = 0.25
            float sensorPeriod = 999
            bool enabled = false
        }
        def IsaacImuSensor "Imu" {}
        def IsaacRaycastSensor "Raycast" {}
        """)
        before = stage.GetRootLayer().ExportToString()
        omni_sensor = Usd.SchemaRegistry.GetTypeFromSchemaTypeName("OmniSensor")
        for model in ("Contact", "Imu", "Raycast"):
            with self.subTest(model=model):
                name = f"Isaac{model}Sensor"
                prim = stage.GetPrimAtPath("/" + model)
                self.assertEqual(prim.GetTypeName(), name)
                self.assertFalse(Usd.SchemaRegistry.GetTypeFromSchemaTypeName(name).isUnknown)
                self.assertTrue(prim.IsA(omni_sensor))
                self.assertTrue(prim.IsA(UsdGeom.Xformable))
                self.assertIn(name + "API", prim.GetAppliedSchemas())
                self.assertIn("IsaacPhysicsSensorAPI", prim.GetAppliedSchemas())
                self.assertIn("OmniSensorAPI", prim.GetAppliedSchemas())
                # The removed attributes keep their authored values and have no fallback.
                if model == "Contact":
                    self.assertFalse(prim.GetAttribute("enabled").Get())
                else:
                    self.assertFalse(prim.GetAttribute("enabled"))
                self.assertEqual(prim.GetAttribute("omni:sensor:frameRate").Get(), (0, 1))
                self.assertEqual(prim.GetAttribute("omni:sensor:modelName").Get(), name)
                self.assertEqual(prim.GetAttribute("visibility").Get(), "inherited")
                self.assertTrue(prim.CanApplyAPI(name + "API"))
        contact = stage.GetPrimAtPath("/Contact")
        self.assertEqual(contact.GetAttribute("radius").Get(), 0.25)
        self.assertEqual(contact.GetAttribute("sensorPeriod").Get(), 999)
        self.assertAlmostEqual(contact.GetAttribute("threshold").Get()[0], 0.01)
        self.assertEqual(stage.GetPrimAtPath("/Imu").GetAttribute("orientationFilterWidth").Get(), 1)
        self.assertEqual(stage.GetPrimAtPath("/Raycast").GetAttribute("numRays").Get(), 1)
        self.assertEqual(stage.GetRootLayer().ExportToString(), before)

    def test_obsolete_schemas_are_not_registered(self) -> None:
        """Keep removed legacy and local RTX marker schemas out of the registry."""
        for name in (
            "IsaacBaseSensor",
            "IsaacLightBeamSensor",
            "IsaacRtxLidarSensorAPI",
            "IsaacRtxRadarSensorAPI",
            "Lidar",
            "Generic",
            "RangeSensor",
        ):
            with self.subTest(name=name):
                self.assertTrue(Usd.SchemaRegistry.GetTypeFromSchemaTypeName(name).isUnknown)
