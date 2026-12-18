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

"""Smoke tests for extension-owned robot schemas."""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

import omni.kit.test
from pxr import Plug, Usd


class TestSmoke(omni.kit.test.AsyncTestCase):
    """Import and namespace validation."""

    async def test_import_robot_schema(self) -> None:
        """Verify robot_schema is importable under usd.schema.isaac namespace."""
        import usd.schema.isaac.robot_schema as rs

        self.assertTrue(hasattr(rs, "__file__"))

    async def test_no_omni_modules(self) -> None:
        """Modern imports should not eagerly load legacy omni.* modules."""
        before = {m for m in sys.modules if m.startswith("omni.")}
        import usd.schema.isaac.robot_schema  # noqa: F401

        after = {m for m in sys.modules if m.startswith("omni.")}
        self.assertEqual(after, before, f"Unexpected omni modules: {sorted(after - before)}")

    async def test_legacy_sensor_schema_imports(self) -> None:
        """Legacy schema imports register resources and author typed prims."""
        from omni.isaac import IsaacSensorSchema, RangeSensorSchema

        self.assertTrue(hasattr(IsaacSensorSchema, "IsaacBaseSensor"))
        self.assertTrue(hasattr(IsaacSensorSchema, "IsaacContactSensor"))
        self.assertTrue(hasattr(RangeSensorSchema, "RangeSensor"))
        self.assertTrue(hasattr(RangeSensorSchema, "Lidar"))
        self.assertTrue(Plug.Registry().GetPluginWithName("isaacSensorSchema"))
        self.assertTrue(Plug.Registry().GetPluginWithName("rangeSensorSchema"))

        stage = Usd.Stage.CreateInMemory()
        contact = IsaacSensorSchema.IsaacContactSensor.Define(stage, "/Contact")
        lidar = RangeSensorSchema.Lidar.Define(stage, "/Lidar")
        self.assertEqual(contact.GetPrim().GetTypeName(), "IsaacContactSensor")
        self.assertEqual(lidar.GetPrim().GetTypeName(), "Lidar")
        self.assertTrue(contact.GetEnabledAttr().Get())
        self.assertEqual(lidar.GetHorizontalFovAttr().Get(), 360.0)

    async def test_legacy_sensor_schema_imports_in_fresh_process(self) -> None:
        """Legacy imports must register schema resources without a prior modern import."""
        from omni.isaac import IsaacSensorSchema

        script = """
import os
import sys

sys.path[:0] = sys.argv[2:]

if os.name == "nt":
    dll_directory = os.add_dll_directory(sys.argv[1])

from omni.isaac import IsaacSensorSchema, RangeSensorSchema
from pxr import Plug, Usd

assert Plug.Registry().GetPluginWithName("isaacSensorSchema")
assert Plug.Registry().GetPluginWithName("rangeSensorSchema")
stage = Usd.Stage.CreateInMemory()
contact = IsaacSensorSchema.IsaacContactSensor.Define(stage, "/Contact")
lidar = RangeSensorSchema.Lidar.Define(stage, "/Lidar")
assert contact.GetEnabledAttr().Get() is True
assert lidar.GetHorizontalFovAttr().Get() == 360.0
"""
        # Kit's coverage executable can report the system Python as sys.executable.
        python_prefix = Path(sys.base_prefix)
        python = python_prefix / ("python.exe" if os.name == "nt" else "bin/python3")
        usd_package_path = Path(Plug.__file__).resolve().parents[2]
        usd_library_path = usd_package_path / "bin"
        schema_package_path = Path(IsaacSensorSchema.__file__).resolve().parents[3]
        environment = os.environ.copy()
        if os.name != "nt":
            environment["LD_LIBRARY_PATH"] = os.pathsep.join(
                path
                for path in (
                    str(usd_library_path),
                    str(python_prefix / "lib"),
                    environment.get("LD_LIBRARY_PATH", ""),
                )
                if path
            )
        result = subprocess.run(
            [str(python), "-I", "-c", script, str(usd_library_path), str(schema_package_path), str(usd_package_path)],
            check=False,
            capture_output=True,
            text=True,
            env=environment,
            timeout=30,
        )
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


class TestFunctional(omni.kit.test.AsyncTestCase):
    """Schema utility tests."""

    async def test_utils_importable(self) -> None:
        """Verify utils module is importable and has UsdPhysics available."""
        from usd.schema.isaac.robot_schema import utils

        self.assertTrue(hasattr(utils, "UsdPhysics"))
