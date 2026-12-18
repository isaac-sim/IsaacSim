# SPDX-FileCopyrightText: Copyright (c) 2021-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""ROS YAML loading and placement regression tests."""

from __future__ import annotations

import math
import tempfile
from pathlib import Path
from unittest.mock import MagicMock, patch

import omni.kit.test
import yaml
from isaacsim.asset.importer.heightmap.importer import HeightmapImporter, instances_path
from PIL import Image
from pxr import Gf, Usd, UsdGeom


class TestHeightmapYaml(omni.kit.test.AsyncTestCase):
    """Validate ROS metadata, placement, and UI input transitions."""

    def setUp(self) -> None:
        """Create an asymmetric local map fixture."""
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        (self.root / "images").mkdir()
        image = Image.new("L", (2, 3), 255)
        image.putpixel((0, 0), 0)
        image.putpixel((1, 2), 0)
        image.save(self.root / "images/map.pgm")
        self.metadata = {
            "image": "images/map.pgm",
            "resolution": 0.5,
            "origin": [10.0, 20.0, math.pi / 2],
            "negate": 0,
            "occupied_thresh": 0.65,
            "free_thresh": 0.196,
        }
        self.path = self.root / "map.yaml"

    def write_map(self) -> str:
        """Write the current metadata and return its path."""
        self.path.write_text(yaml.safe_dump(self.metadata), encoding="utf-8")
        return str(self.path)

    def test_relative_image_and_metadata(self) -> None:
        """Relative image and metadata."""
        image, resolution, origin = HeightmapImporter.load_yaml(self.write_map())
        self.assertEqual(image.size, (2, 3))
        self.assertEqual(resolution, 0.5)
        self.assertEqual(origin, (10.0, 20.0, math.pi / 2))
        self.assertEqual(image.convert("L").getpixel((0, 0)), 0)
        self.assertEqual(image.convert("L").getpixel((1, 0)), 255)

    def test_invalid_fields_leave_stage_untouched(self) -> None:
        """Invalid fields leave stage untouched."""
        for field, value in [
            ("resolution", 0),
            ("resolution", float("nan")),
            ("resolution", True),
            ("resolution", 10**400),
            ("origin", [0, 0]),
            ("origin", [0, float("inf"), 0]),
            ("negate", 2),
            ("occupied_thresh", 2),
            ("free_thresh", 0.8),
            ("mode", "raw"),
            ("image", ""),
        ]:
            with self.subTest(field=field, value=value):
                original = self.metadata.copy()
                self.metadata[field] = value
                stage = MagicMock()
                with self.assertRaisesRegex(ValueError, field):
                    HeightmapImporter(stage).create_heightmap_from_yaml(self.write_map())
                self.assertEqual(stage.mock_calls, [])
                self.metadata = original

    def test_malformed_and_missing_inputs(self) -> None:
        """Malformed and missing inputs."""
        for text in ["[", "[]", "", "image: images/map.pgm"]:
            self.path.write_text(text)
            with self.assertRaises(ValueError):
                HeightmapImporter.load_yaml(str(self.path))
        self.metadata["image"] = "missing.png"
        with self.assertRaisesRegex(ValueError, "missing.png"):
            HeightmapImporter.load_yaml(self.write_map())
        with self.assertRaisesRegex(ValueError, "absent.yaml"):
            HeightmapImporter.load_yaml(str(self.root / "absent.yaml"))

    def test_thresholds_negate_and_transparency(self) -> None:
        """Thresholds negate and transparency."""
        image = Image.new("RGBA", (4, 1))
        image.putdata([(0, 0, 0, 255), (255, 255, 255, 255), (128, 128, 128, 255), (0, 0, 0, 0)])
        image.save(self.root / "map.png")
        self.metadata["image"] = "map.png"
        for negate, expected in [(0, [0, 255, 255, 255]), (1, [255, 0, 255, 255])]:
            self.metadata["negate"] = negate
            loaded, _, _ = HeightmapImporter.load_yaml(self.write_map())
            self.assertEqual(list(loaded.convert("L").getdata()), expected)

    def test_origin_yaw_resolution_and_stage_units(self) -> None:
        """Origin yaw resolution and stage units."""
        for units in [1.0, 0.01]:
            with self.subTest(meters_per_unit=units):
                stage = Usd.Stage.CreateInMemory()
                UsdGeom.SetStageMetersPerUnit(stage, units)
                importer = HeightmapImporter(stage)
                count = importer.create_heightmap_from_yaml(
                    self.write_map(),
                    create_ground_plane=False,
                    create_lighting=False,
                    configure_stage_metadata=False,
                    overwrite_existing=False,
                )
                self.assertEqual(count, 2)
                instancer = UsdGeom.PointInstancer.Get(stage, instances_path(importer.terrain_path))
                matrix = UsdGeom.XformCache().GetLocalToWorldTransform(instancer.GetPrim())
                positions = instancer.GetPositionsAttr().Get()
                for position, expected in zip(positions, [(8.75, 20.25), (9.75, 20.75)]):
                    world = matrix.Transform(Gf.Vec3d(*position))
                    self.assertAlmostEqual(world[0] * units, expected[0], places=5)
                    self.assertAlmostEqual(world[1] * units, expected[1], places=5)
                direction = matrix.TransformDir(Gf.Vec3d(1, 0, 0))
                self.assertAlmostEqual(direction[0], 0, places=5)
                self.assertAlmostEqual(direction[1], 1, places=5)
                self.assertEqual(UsdGeom.GetStageMetersPerUnit(stage), units)

    def test_absolute_image_and_threshold_equality(self) -> None:
        """Absolute image and threshold equality."""
        self.metadata["image"] = str(self.root / "images/map.pgm")
        self.metadata["occupied_thresh"] = 1.0
        image, _, _ = HeightmapImporter.load_yaml(self.write_map())
        self.assertEqual(set(image.convert("L").getdata()), {255})

    def test_ui_switch_and_failed_load_clear_metadata(self) -> None:
        """Ui switch and failed load clear metadata."""
        from isaacsim.asset.importer.heightmap.extension import Extension

        extension = Extension()
        extension.on_startup("isaacsim.asset.importer.heightmap.tests")
        self.addCleanup(extension.on_shutdown)
        extension._filepicker = MagicMock()
        self.write_map()
        extension._load_image(self.path.name, str(self.root))
        self.assertTrue(extension._generate_button.enabled)
        self.assertEqual(extension._cell_size.get_value_as_float(), 0.5)
        self.assertEqual(extension._yaml_origin, (10.0, 20.0, math.pi / 2))
        Image.new("RGB", (2, 2), "black").save(self.root / "plain.png")
        pending = MagicMock()
        pending.done.return_value = False
        extension._generation_task = pending
        loaded_image = extension._image
        extension._load_image("plain.png", str(self.root))
        self.assertIs(extension._image, loaded_image)
        self.assertIsNotNone(extension._yaml_origin)
        extension._generation_task = None
        extension._load_image("plain.png", str(self.root))
        self.assertIsNone(extension._yaml_origin)
        self.assertIsNone(extension._yaml_resolution)
        extension._load_image(self.path.name, str(self.root))
        with patch("isaacsim.asset.importer.heightmap.extension.carb.log_error") as log_error:
            extension._load_image("missing.yaml", str(self.root))
        log_error.assert_called_once()
        self.assertIsNone(extension._image)
        self.assertIsNone(extension._yaml_origin)
        self.assertFalse(extension._generate_button.enabled)

    async def test_ui_generation_uses_yaml_resolution(self) -> None:
        """YAML resolution overrides the UI cell size on a metric stage."""
        import omni.usd
        from isaacsim.asset.importer.heightmap.extension import Extension

        await omni.usd.get_context().new_stage_async()
        # World-coordinate assertions below are in meters, independent of app defaults.
        UsdGeom.SetStageMetersPerUnit(omni.usd.get_context().get_stage(), 1.0)
        extension = Extension()
        extension.on_startup("isaacsim.asset.importer.heightmap.tests")
        self.addCleanup(extension.on_shutdown)
        extension._filepicker = MagicMock()
        self.write_map()
        extension._load_image(self.path.name, str(self.root))
        extension._cell_size.set_value(99.0)
        extension._create_ground_plane.set_value(False)
        extension._create_lighting.set_value(False)
        extension._generate()
        await extension._generation_task
        stage = omni.usd.get_context().get_stage()
        instancer = UsdGeom.PointInstancer.Get(stage, instances_path(extension._importer.terrain_path))
        world = (
            UsdGeom.XformCache()
            .GetLocalToWorldTransform(instancer.GetPrim())
            .Transform(Gf.Vec3d(*instancer.GetPositionsAttr().Get()[0]))
        )
        self.assertAlmostEqual(world[0], 8.75, places=5)
        self.assertAlmostEqual(world[1], 20.25, places=5)

    async def test_ground_plane_covers_translated_rotated_terrain(self) -> None:
        """Ground plane covers translated rotated terrain."""
        import omni.usd
        from isaacsim.asset.importer.heightmap.importer import GROUND_PLANE_PATH

        self.metadata["origin"] = [100.0, 50.0, math.pi / 4]
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        importer = HeightmapImporter(stage)
        importer.create_heightmap_from_yaml(self.write_map(), create_lighting=False, configure_stage_metadata=False)
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render", "proxy", "guide"])
        terrain = cache.ComputeWorldBound(stage.GetPrimAtPath(importer.terrain_path)).ComputeAlignedRange()
        floor = cache.ComputeWorldBound(stage.GetPrimAtPath(GROUND_PLANE_PATH)).ComputeAlignedRange()
        for axis in (0, 1):
            self.assertLess(floor.GetMin()[axis], terrain.GetMin()[axis])
            self.assertGreater(floor.GetMax()[axis], terrain.GetMax()[axis])
