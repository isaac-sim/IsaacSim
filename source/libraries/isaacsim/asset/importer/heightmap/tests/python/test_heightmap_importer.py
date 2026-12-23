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

"""Unit tests for HeightmapImporter class."""

from __future__ import annotations

import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

import numpy as np
from isaacsim.asset.importer.heightmap import (
    HeightmapImporter,
    cube_prototype_path,
    instances_path,
    is_importer_generated,
)
from isaacsim.asset.importer.heightmap.impl.importer import (
    GENERATED_MARKER_ATTR,
    GROUND_PLANE_MARGIN,
    GROUND_PLANE_PATH,
    LIGHT_PATH,
    OCCUPANCY_MAP_PATH,
    OCCUPIED_PIXEL_THRESHOLD,
    WORLD_PATH,
)
from PIL import Image
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, Vt

PRESERVED_PRIM_PATH = "/World/PreservedCube"
COLLIDING_PRIM_PATH = f"{OCCUPANCY_MAP_PATH}/UserAuthoredCube"
# The path a run steps aside to when something else holds the base one. Spelled out rather
# than built from the importer's own suffix logic, so a change to that logic is caught here
# instead of being mirrored into the expectation.
SUFFIXED_TERRAIN_PATH = "/World/occupancyMap_01"


def world_bound(stage: Usd.Stage, path: str) -> Gf.Range3d:
    """Return the world-space range of the prim at ``path``.

    Include visible geometry and guide-purpose collision geometry in the measured bounds.

    Args:
        stage: Stage to measure on.
        path: Prim path to measure.

    Returns:
        World-space range of the prim, empty if it has no extent.
    """
    bbox_cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        includedPurposes=[
            UsdGeom.Tokens.default_,
            UsdGeom.Tokens.proxy,
            UsdGeom.Tokens.guide,
            UsdGeom.Tokens.render,
        ],
    )
    return bbox_cache.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedRange()


def world_child_names(stage: Usd.Stage) -> set[str]:
    """Return the names of the prims directly under ``/World``.

    Everything the importer generates is a direct child of ``/World``, so comparing this
    set is how a test says no extra prim appeared anywhere a duplicate could have landed.

    Args:
        stage: Stage to inspect.

    Returns:
        Names of the direct children of ``/World``.
    """
    return {child.GetName() for child in stage.GetPrimAtPath(WORLD_PATH).GetChildren()}


class TestHeightmapImporter(unittest.TestCase):
    """Test suite for HeightmapImporter class."""

    def setUp(self) -> None:
        """Set up test fixtures."""
        self.mock_stage = MagicMock()
        self.importer = HeightmapImporter(self.mock_stage)

    def test_initialization_with_stage(self) -> None:
        """Test initialization with a provided stage."""
        importer = HeightmapImporter(self.mock_stage)
        self.assertEqual(importer._stage, self.mock_stage)

    def test_initialization_without_stage(self) -> None:
        """The standalone API requires a caller-owned stage instead of resolving Kit's stage."""
        with self.assertRaises(TypeError):
            HeightmapImporter()

    def test_create_heightmap_no_stage_available(self) -> None:
        """Reject an unavailable stage at construction, before any generation can run."""
        with self.assertRaisesRegex(ValueError, "explicit USD stage"):
            HeightmapImporter(None)

    def _check_ground_plane_bounds(
        self, minimum: tuple[float, float, float], maximum: tuple[float, float, float]
    ) -> None:
        """Check floor placement against real USD terrain bounds.

        Args:
            minimum: Lower bound of the terrain in world space.
            maximum: Upper bound of the terrain in world space.
        """
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        terrain = UsdGeom.Cube.Define(stage, OCCUPANCY_MAP_PATH)
        low, high = Gf.Vec3d(*minimum), Gf.Vec3d(*maximum)
        terrain.CreateSizeAttr(1.0)
        terrain.AddTranslateOp().Set((low + high) / 2.0)
        terrain.AddScaleOp().Set(high - low)
        self.assertTrue(HeightmapImporter(stage)._create_ground_plane(OCCUPANCY_MAP_PATH))
        bounds = world_bound(stage, GROUND_PLANE_PATH)
        size = max(high[0] - low[0], high[1] - low[1]) + 2 * GROUND_PLANE_MARGIN
        self.assertTrue(Gf.IsClose(bounds.GetSize(), Gf.Vec3d(size, size, 0), 1e-5))
        self.assertTrue(
            Gf.IsClose(bounds.GetMidpoint(), Gf.Vec3d((low[0] + high[0]) / 2, (low[1] + high[1]) / 2, 0), 1e-5)
        )

    def test_create_ground_plane_sizes_to_square_bounds(self) -> None:
        """Square terrain gets a centered square floor with the configured margin."""
        self._check_ground_plane_bounds((0, -10, 0), (10, 0, 1))

    def test_create_ground_plane_uses_max_dim_for_wide_bounds(self) -> None:
        """The longer X dimension determines the square floor size."""
        self._check_ground_plane_bounds((0, -5, 0), (20, 0, 1))

    def test_create_ground_plane_uses_max_dim_for_tall_bounds(self) -> None:
        """The longer Y dimension determines the square floor size."""
        self._check_ground_plane_bounds((0, -30, 0), (4, 0, 1))

    def test_create_ground_plane_handles_off_origin_bounds(self) -> None:
        """Floor placement follows terrain offset in both horizontal axes."""
        self._check_ground_plane_bounds((10, 5, 0), (20, 15, 1))

    def test_create_ground_plane_skips_creation_for_empty_bounds(self) -> None:
        """Empty USD terrain creates no floor and emits the diagnostic."""
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.Xform.Define(stage, OCCUPANCY_MAP_PATH)
        with patch("isaacsim.asset.importer.heightmap.impl.importer.get_logger") as logger:
            self.assertFalse(HeightmapImporter(stage)._create_ground_plane(OCCUPANCY_MAP_PATH))
        self.assertFalse(stage.GetPrimAtPath(GROUND_PLANE_PATH))
        logger.return_value.warning.assert_called_once()

    def test_create_heightmap_with_none_image(self) -> None:
        """Test that create_heightmap raises ValueError when image is None."""
        with self.assertRaises(ValueError) as context:
            self.importer.create_heightmap(None, 0.05)
        self.assertIn("Image cannot be None", str(context.exception))

    def test_create_heightmap_with_invalid_cell_scale(self) -> None:
        """Test that create_heightmap raises ValueError with invalid cell scale."""
        # Create a simple test image
        test_image = Image.new("RGBA", (10, 10), color=(255, 255, 255, 255))

        with self.assertRaises(ValueError) as context:
            self.importer.create_heightmap(test_image, 0.0)
        self.assertIn("Cell scale must be positive and finite", str(context.exception))

        with self.assertRaises(ValueError) as context:
            self.importer.create_heightmap(test_image, -0.5)
        self.assertIn("Cell scale must be positive and finite", str(context.exception))

    def test_create_heightmap_rejects_non_pil_images_before_stage_writes(self) -> None:
        """Test invalid image objects raise ValueError without modifying the stage."""

        class FakeImage:
            size = (64, 64)

        invalid_images = ["/tmp/heightmap.png", 42, b"\x89PNG", FakeImage()]

        for invalid_image in invalid_images:
            with self.subTest(invalid_image=invalid_image):
                stage = MagicMock()
                importer = HeightmapImporter(stage)

                with self.assertRaises(ValueError) as context:
                    importer.create_heightmap(invalid_image, 0.05)

                self.assertIn("PIL Image", str(context.exception))
                stage.GetPrimAtPath.assert_not_called()
                stage.DefinePrim.assert_not_called()
                stage.RemovePrim.assert_not_called()

    def test_generate_occupied_positions_with_simple_image(self) -> None:
        """Test position generation with a simple test image."""
        # Create a 3x3 image with specific pattern
        test_image = Image.new("RGBA", (3, 3), color=(255, 255, 255, 255))
        pixels = test_image.load()
        # Make corners black (below threshold)
        pixels[0, 0] = (0, 0, 0, 255)  # Top-left
        pixels[2, 0] = (0, 0, 0, 255)  # Top-right
        pixels[0, 2] = (0, 0, 0, 255)  # Bottom-left
        pixels[2, 2] = (0, 0, 0, 255)  # Bottom-right

        cell_scale = 1.0
        cell_offset = 0.5
        positions = self.importer._generate_occupied_positions(test_image, cell_scale, cell_offset)

        # Should have 4 positions
        self.assertEqual(len(positions), 4)
        self.assertIsInstance(positions, Vt.Vec3fArray)
        numpy_positions = np.asarray(positions)
        self.assertEqual(numpy_positions.shape, (4, 3))
        self.assertEqual(numpy_positions.dtype, np.dtype(np.float32))

        # Verify positions are Gf.Vec3f
        for pos in positions:
            self.assertIsInstance(pos, Gf.Vec3f)

        # Verify positions are calculated correctly
        # Expected positions for the four corners:
        # (0, 0) -> x=0.5, y=-0.5
        # (2, 0) -> x=2.5, y=-0.5
        # (0, 2) -> x=0.5, y=-2.5
        # (2, 2) -> x=2.5, y=-2.5
        expected_positions = {
            (0.5, -0.5),
            (2.5, -0.5),
            (0.5, -2.5),
            (2.5, -2.5),
        }

        actual_positions = {(float(pos[0]), float(pos[1])) for pos in positions}

        # Compare sets (order doesn't matter)
        for exp_pos in expected_positions:
            # Find matching position within tolerance
            found = any(
                abs(exp_pos[0] - act_pos[0]) < 1e-5 and abs(exp_pos[1] - act_pos[1]) < 1e-5
                for act_pos in actual_positions
            )
            self.assertTrue(found, f"Expected position {exp_pos} not found in actual positions")

    def test_generate_occupied_positions_with_threshold(self) -> None:
        """Test that only pixels below threshold are converted to positions."""
        # Create a 2x2 image
        test_image = Image.new("RGBA", (2, 2), color=(255, 255, 255, 255))
        pixels = test_image.load()
        # Below threshold
        pixels[0, 0] = (OCCUPIED_PIXEL_THRESHOLD - 1, 0, 0, 255)
        # At threshold (should not be included)
        pixels[1, 0] = (OCCUPIED_PIXEL_THRESHOLD, 0, 0, 255)
        # Above threshold (should not be included)
        pixels[0, 1] = (OCCUPIED_PIXEL_THRESHOLD + 1, 0, 0, 255)
        # Well below threshold
        pixels[1, 1] = (0, 0, 0, 255)

        positions = self.importer._generate_occupied_positions(test_image, 1.0, 0.5)

        # Only 2 positions should be created (below threshold)
        self.assertEqual(len(positions), 2)

    def test_generate_occupied_positions_with_all_white_image(self) -> None:
        """Test that an all-white image produces no positions."""
        test_image = Image.new("RGBA", (5, 5), color=(255, 255, 255, 255))
        positions = self.importer._generate_occupied_positions(test_image, 1.0, 0.5)
        self.assertEqual(len(positions), 0)

    def test_generate_occupied_positions_with_all_black_image(self) -> None:
        """Test that an all-black image produces positions for all pixels."""
        test_image = Image.new("RGBA", (5, 5), color=(0, 0, 0, 255))
        positions = self.importer._generate_occupied_positions(test_image, 1.0, 0.5)
        # Should create 25 positions (5x5)
        self.assertEqual(len(positions), 25)

    def test_generate_occupied_positions_with_different_scales(self) -> None:
        """Test position generation with different cell scales."""
        test_image = Image.new("RGBA", (2, 2), color=(0, 0, 0, 255))

        # Test with small scale
        positions_small = self.importer._generate_occupied_positions(test_image, 0.1, 0.05)
        self.assertEqual(len(positions_small), 4)
        self.assertAlmostEqual(positions_small[0][0], 0.05, places=5)

        # Test with large scale
        positions_large = self.importer._generate_occupied_positions(test_image, 10.0, 5.0)
        self.assertEqual(len(positions_large), 4)
        self.assertAlmostEqual(positions_large[0][0], 5.0, places=5)

    def test_generate_occupied_positions_z_coordinate(self) -> None:
        """Test that all positions have z-coordinate of 0.0."""
        test_image = Image.new("RGBA", (3, 3), color=(0, 0, 0, 255))
        positions = self.importer._generate_occupied_positions(test_image, 1.0, 0.5)

        for pos in positions:
            self.assertEqual(pos[2], 0.0)

    def test_generate_occupied_positions_with_grayscale_image(self) -> None:
        """A single-channel image is valid input and every dark pixel still counts."""
        test_image = Image.new("L", (5, 5), color=0)

        positions = self.importer._generate_occupied_positions(test_image, 1.0, 0.5)

        # All pixels are 0 (below threshold 127), so all 25 cells are occupied
        self.assertEqual(len(positions), 25)

    def test_generate_occupied_positions_raises_for_invalid_image_shape(self) -> None:
        """Test invalid image data is reported to callers instead of becoming an empty heightmap."""

        class InvalidImage:
            pass

        with self.assertRaises(ValueError) as context:
            self.importer._generate_occupied_positions(InvalidImage(), 1.0, 0.5)

        self.assertIn("invalid shape", str(context.exception))

    @patch("isaacsim.asset.importer.heightmap.impl.importer.np.array")
    def test_generate_occupied_positions_propagates_image_processing_errors(self, mock_np_array: object) -> None:
        """Test unexpected image processing failures are propagated to the caller.

        Args:
            mock_np_array: Mock for np.array.
        """
        mock_np_array.side_effect = RuntimeError("boom")
        test_image = Image.new("RGBA", (2, 2), color=(255, 255, 255, 255))

        with self.assertRaises(ValueError) as context:
            self.importer._generate_occupied_positions(test_image, 1.0, 0.5)

        self.assertIn("Failed to generate occupied positions", str(context.exception))


class TestHeightmapImporterEndToEnd(unittest.TestCase):
    """Run the whole of ``create_heightmap`` against a real stage.

    Deliberately unmocked. Patching out ``Usd`` to drive this method hides every decision
    that reads the stage back, so the assertions stop depending on the behavior they name
    and start depending on how the mocks were wired that day.
    """

    def setUp(self) -> None:
        """Open a fresh stage."""
        self.stage = Usd.Stage.CreateInMemory()

    def tearDown(self) -> None:
        """Leave a clean stage behind."""
        self.stage = Usd.Stage.CreateInMemory()

    def test_a_full_run_builds_terrain_furniture_and_stage_metadata(self) -> None:
        """One cube per dark pixel, both pieces of furniture, and a metric Z-up stage."""
        image = Image.new("RGBA", (5, 5), color=(255, 255, 255, 255))
        pixels = image.load()
        for xy in ((0, 0), (1, 1), (2, 2)):
            pixels[xy] = (0, 0, 0, 255)
        stage = self.stage
        importer = HeightmapImporter(stage)

        num_cells = importer.create_heightmap(image, cell_scale=0.05, create_ground_plane=True, create_lighting=True)

        self.assertEqual(num_cells, 3)
        self.assertEqual(importer.terrain_path, OCCUPANCY_MAP_PATH)
        self.assertEqual(world_child_names(stage), {"occupancyMap", "groundPlane", "defaultLight"})
        instancer = UsdGeom.PointInstancer(stage.GetPrimAtPath(instances_path(OCCUPANCY_MAP_PATH)))
        positions = instancer.GetPositionsAttr().Get()
        prototype_indices = instancer.GetProtoIndicesAttr().Get()
        self.assertIsInstance(positions, Vt.Vec3fArray)
        self.assertIsInstance(prototype_indices, Vt.IntArray)
        self.assertEqual(len(positions), 3)
        self.assertEqual(np.asarray(positions).dtype, np.dtype(np.float32))
        self.assertEqual(np.asarray(prototype_indices).dtype, np.dtype(np.int32))
        np.testing.assert_array_equal(np.asarray(prototype_indices), np.zeros(3, dtype=np.int32))
        self.assertTrue(
            stage.GetPrimAtPath(cube_prototype_path(OCCUPANCY_MAP_PATH)).HasAPI(UsdPhysics.CollisionAPI),
            "the cells have no collision, so nothing can stand on the terrain",
        )
        self.assertEqual(UsdGeom.GetStageMetersPerUnit(stage), 1.0)
        self.assertEqual(UsdGeom.GetStageUpAxis(stage), UsdGeom.Tokens.z)

    def test_declining_the_furniture_leaves_the_terrain_on_its_own(self) -> None:
        """Nothing but terrain, and no ground plane sized against it either."""
        image = Image.new("RGBA", (3, 3), color=(0, 0, 0, 255))
        stage = self.stage

        HeightmapImporter(stage).create_heightmap(
            image, cell_scale=1.0, create_ground_plane=False, create_lighting=False
        )

        self.assertEqual(world_child_names(stage), {"occupancyMap"})


class TestHeightmapImporterOverwriteApi(unittest.TestCase):
    """Test the ``overwrite_existing`` argument on the importer API itself."""

    def setUp(self) -> None:
        """Open a fresh stage and a 2x2 fully occupied image."""
        self.stage = Usd.Stage.CreateInMemory()
        self.image = Image.new("RGBA", (2, 2), color=(0, 0, 0, 255))

    def tearDown(self) -> None:
        """Leave a clean stage behind."""
        self.stage = Usd.Stage.CreateInMemory()

    def _generate(self, stage: Usd.Stage, **kwargs: bool) -> HeightmapImporter:
        """Generate terrain into ``stage``, leaving its metadata alone.

        Args:
            stage: Stage to author into.
            **kwargs: Generation options.

        Returns:
            The importer, so the caller can read where it put the terrain.
        """
        importer = HeightmapImporter(stage)
        importer.create_heightmap(self.image, cell_scale=1.0, configure_stage_metadata=False, **kwargs)
        return importer

    def _payload_layer_defining_the_terrain_path(self) -> Sdf.Layer:
        """Build a layer whose default prim holds user content at the terrain path.

        Payloaded onto ``/World``, this puts a prim of the user's at exactly the path the
        importer wants, reachable only once the payload is loaded.

        Returns:
            An anonymous layer suitable for payloading onto ``/World``.
        """
        layer = Sdf.Layer.CreateAnonymous(".usda")
        stage = Usd.Stage.Open(layer)
        UsdGeom.Xform.Define(stage, "/Env")
        theirs = UsdGeom.Cube.Define(stage, "/Env/occupancyMap").GetPrim()
        theirs.CreateAttribute("user:keepMe", Sdf.ValueTypeNames.String, custom=True).Set("keep-me")
        stage.SetDefaultPrim(stage.GetPrimAtPath("/Env"))
        return layer

    def test_content_behind_an_unloaded_payload_on_world_is_not_written_over(self) -> None:
        """An unloaded payload makes the path look empty, and it is anything but.

        Writing a local spec there does not delete their prim, but it stacks this
        importer's terrain on top of it: loading the payload afterwards composes their
        content and ours into one prim. Nothing visible on the stage says which paths the
        payload claims, so the only safe answer is to stop and say so.
        """
        stage = self.stage
        payload = self._payload_layer_defining_the_terrain_path()
        world = UsdGeom.Xform.Define(stage, WORLD_PATH).GetPrim()
        world.GetPayloads().AddPayload(payload.identifier)
        stage.Unload(WORLD_PATH)
        # The path the importer would otherwise consider free, and why it looks that way.
        self.assertFalse(stage.GetPrimAtPath(OCCUPANCY_MAP_PATH).IsValid(), "setup failed to hide the path")

        with self.assertRaises(RuntimeError):
            self._generate(stage, overwrite_existing=False)

        self.assertFalse(
            stage.GetRootLayer().GetPrimAtPath(OCCUPANCY_MAP_PATH),
            "a local spec was authored over the prim the payload defines",
        )

    def test_content_in_an_unselected_variant_on_world_is_not_written_over(self) -> None:
        """The variant is one selection away from colliding with whatever we wrote."""
        stage = self.stage
        world = UsdGeom.Xform.Define(stage, WORLD_PATH).GetPrim()
        variants = world.GetVariantSets().AddVariantSet("layout")
        variants.AddVariant("withTheirTerrain")
        variants.AddVariant("empty")
        variants.SetVariantSelection("withTheirTerrain")
        with variants.GetVariantEditContext():
            UsdGeom.Cube.Define(stage, OCCUPANCY_MAP_PATH)
        variants.SetVariantSelection("empty")
        self.assertFalse(stage.GetPrimAtPath(OCCUPANCY_MAP_PATH).IsValid(), "setup failed to hide the path")

        with self.assertRaises(RuntimeError):
            self._generate(stage, overwrite_existing=False)

        variants.SetVariantSelection("withTheirTerrain")
        self.assertEqual(
            stage.GetPrimAtPath(OCCUPANCY_MAP_PATH).GetTypeName(),
            "Cube",
            "their cube came back as something else, so the variant was written into",
        )

    def test_content_an_unselected_variant_references_is_not_written_over(self) -> None:
        """A variant need not author the path itself to end up owning it.

        Nothing in this stage's layers mentions the terrain path: the variant carries a
        reference, and the path only appears once that reference is composed, which happens
        only when the variant is selected. Reading specs alone finds nothing to object to,
        so an arc on a variant above a generated path has to be taken at its word.
        """
        # Held for the length of the test, because an anonymous layer lives only as long as
        # something refers to it and the reference would otherwise dangle.
        their_asset = Sdf.Layer.CreateAnonymous("their_layout.usda")
        asset_stage = Usd.Stage.Open(their_asset)
        UsdGeom.Cube.Define(asset_stage, OCCUPANCY_MAP_PATH)
        asset_stage.SetDefaultPrim(asset_stage.GetPrimAtPath(WORLD_PATH))

        stage = self.stage
        world = UsdGeom.Xform.Define(stage, WORLD_PATH).GetPrim()
        variants = world.GetVariantSets().AddVariantSet("layout")
        variants.AddVariant("theirs")
        variants.AddVariant("empty")
        variants.SetVariantSelection("theirs")
        with variants.GetVariantEditContext():
            world.GetReferences().AddReference(their_asset.identifier, Sdf.Path(WORLD_PATH))
        variants.SetVariantSelection("empty")
        self.assertFalse(stage.GetPrimAtPath(OCCUPANCY_MAP_PATH).IsValid(), "setup failed to hide the path")

        with self.assertRaisesRegex(RuntimeError, "hides everything beneath it"):
            self._generate(stage, overwrite_existing=False)

        variants.SetVariantSelection("theirs")
        self.assertEqual(
            stage.GetPrimAtPath(OCCUPANCY_MAP_PATH).GetTypeName(),
            "Cube",
            "their cube came back as something else, so the variant was written into",
        )

    def test_a_deactivated_world_is_refused_whether_or_not_overwriting_is_allowed(self) -> None:
        """Overwriting sees through concealment no better than stepping aside does.

        Permission to replace content is not permission to replace content sight unseen,
        so a run that was told it may overwrite has to stop here too.
        """
        for overwrite_existing in (False, True):
            with self.subTest(overwrite_existing=overwrite_existing):
                self.stage = Usd.Stage.CreateInMemory()
                stage = self.stage
                UsdGeom.Xform.Define(stage, WORLD_PATH).GetPrim().SetActive(False)

                # Matched on the message, because USD raises a RuntimeError of its own
                # when written to through a deactivated prim. Asserting the type alone
                # would pass whether the run was refused or merely crashed.
                with self.assertRaisesRegex(RuntimeError, "hides everything beneath it"):
                    self._generate(stage, overwrite_existing=overwrite_existing)

    def test_a_marker_inherited_from_a_class_does_not_make_a_prim_ours(self) -> None:
        """Only a marker this importer wrote on the prim itself counts as ownership.

        A composed value is not evidence of authorship: the user can inherit one from a
        class, and reading the attribute alone cannot tell that apart from a prim this
        importer stamped.
        """
        stage = self.stage
        self._generate(stage)

        marked_class = stage.CreateClassPrim("/MarkedClass")
        marked_class.CreateAttribute(GENERATED_MARKER_ATTR, Sdf.ValueTypeNames.Bool, custom=True).Set(True)
        theirs = UsdGeom.Cube.Define(stage, f"{OCCUPANCY_MAP_PATH}/TheirCube").GetPrim()
        theirs.GetInherits().AddInherit("/MarkedClass")
        self.assertTrue(theirs.GetAttribute(GENERATED_MARKER_ATTR).Get(), "setup failed to inherit the marker")

        self.assertFalse(is_importer_generated(stage, OCCUPANCY_MAP_PATH))

    def test_configuring_metadata_rewrites_a_stage_that_is_neither_metric_nor_z_up(self) -> None:
        """A new stage is already metric and Z-up, so only a hostile one proves the rewrite.

        Kit pins ``app.stage.upAxis`` to Z, which means a test that replaces the stage
        cannot tell the flag being honored from the default it would have got anyway.
        """
        stage = self.stage
        UsdGeom.SetStageMetersPerUnit(stage, 0.01)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)

        HeightmapImporter(stage).create_heightmap(self.image, cell_scale=1.0, configure_stage_metadata=True)

        self.assertEqual(UsdGeom.GetStageMetersPerUnit(stage), 1.0)
        self.assertEqual(UsdGeom.GetStageUpAxis(stage), UsdGeom.Tokens.z)
        self.assertEqual(stage.GetDefaultPrim().GetPath().pathString, WORLD_PATH)

    def test_leaving_metadata_alone_keeps_a_stage_that_is_neither_metric_nor_z_up(self) -> None:
        """The other half of the same stage: opting out must change none of the three."""
        stage = self.stage
        UsdGeom.SetStageMetersPerUnit(stage, 0.01)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
        original_default = stage.GetDefaultPrim()

        HeightmapImporter(stage).create_heightmap(self.image, cell_scale=1.0, configure_stage_metadata=False)

        self.assertEqual(UsdGeom.GetStageMetersPerUnit(stage), 0.01)
        self.assertEqual(UsdGeom.GetStageUpAxis(stage), UsdGeom.Tokens.y)
        self.assertEqual(stage.GetDefaultPrim(), original_default)

    def test_output_from_a_run_that_failed_partway_is_still_marked_as_ours(self) -> None:
        """Debris a failed run leaves behind must not be mistaken for the user's content.

        The light is written before the terrain, so a failure building the terrain leaves
        it standing. Marking only after every step succeeded would leave it unmarked and
        indistinguishable from a light of the user's, for good: later runs would refuse to
        build over it and would warn about replacing it.
        """
        stage = self.stage
        importer = HeightmapImporter(stage)

        with patch.object(importer, "_create_heightmap_instances", side_effect=RuntimeError("boom")):
            with self.assertRaises(RuntimeError):
                importer.create_heightmap(self.image, cell_scale=1.0, configure_stage_metadata=False)

        self.assertTrue(stage.GetPrimAtPath(LIGHT_PATH).IsValid(), "the light should have been written")
        self.assertTrue(is_importer_generated(stage, LIGHT_PATH))

    def test_a_run_that_failed_reports_no_terrain_path_of_its_own(self) -> None:
        """A path that was never built is not somewhere the caller can go looking."""
        stage = self.stage
        UsdGeom.Cube.Define(stage, OCCUPANCY_MAP_PATH)
        importer = HeightmapImporter(stage)

        with patch.object(importer, "_create_heightmap_instances", side_effect=RuntimeError("boom")):
            with self.assertRaises(RuntimeError):
                importer.create_heightmap(
                    self.image, cell_scale=1.0, configure_stage_metadata=False, overwrite_existing=False
                )

        # Had the resolved path been published before the terrain existed, this would be
        # occupancyMap_01: a path the caller would find empty.
        self.assertIsNone(importer.terrain_path)

    def test_a_run_whose_ground_plane_failed_is_not_reported_as_successful(self) -> None:
        """The terrain standing is not the whole run, so it is not yet worth reporting."""
        stage = self.stage
        importer = HeightmapImporter(stage)

        with patch.object(importer, "_create_ground_plane", side_effect=RuntimeError("boom")):
            with self.assertRaises(RuntimeError):
                importer.create_heightmap(self.image, cell_scale=1.0, configure_stage_metadata=False)

        self.assertIsNone(importer.terrain_path)

    def test_a_bad_image_leaves_no_half_built_terrain_behind(self) -> None:
        """Debris from a failed read would be claimed by nobody and cleared by nothing.

        The image is the only fallible part of building terrain, so reading it before any
        prim is authored is what keeps a failure from leaving a rootless instancer that
        later runs have to treat as the user's.
        """
        stage = self.stage
        importer = HeightmapImporter(stage)

        with patch.object(importer, "_generate_occupied_positions", side_effect=ValueError("bad image")):
            with self.assertRaises(ValueError):
                importer.create_heightmap(self.image, cell_scale=1.0, configure_stage_metadata=False)

        self.assertFalse(stage.GetPrimAtPath(OCCUPANCY_MAP_PATH).IsValid())
        self.assertFalse(stage.GetPrimAtPath(instances_path(OCCUPANCY_MAP_PATH)).IsValid())

    def test_a_bad_image_does_not_cost_the_terrain_that_was_already_there(self) -> None:
        """Clearing the path before reading the image would spend it on a read that fails.

        Overwriting removes the previous terrain to make room for the new one. Do that
        first and a bad image leaves the user with neither: cleaning up after the failure
        cannot bring back what was cleared to make room.
        """
        stage = self.stage
        self._generate(stage, create_ground_plane=False, create_lighting=False)
        original = stage.GetPrimAtPath(instances_path(OCCUPANCY_MAP_PATH)).GetPath()

        importer = HeightmapImporter(stage)
        with patch.object(importer, "_generate_occupied_positions", side_effect=ValueError("bad image")):
            with self.assertRaises(ValueError):
                importer.create_heightmap(
                    self.image,
                    cell_scale=1.0,
                    configure_stage_metadata=False,
                    overwrite_existing=True,
                    create_ground_plane=False,
                    create_lighting=False,
                )

        self.assertTrue(stage.GetPrimAtPath(original).IsValid(), "the terrain they already had is gone")

    def test_authoring_that_fails_partway_leaves_no_unmarked_terrain_behind(self) -> None:
        """Reading the image first is not enough, because authoring can fail too.

        The marker goes on once the whole subtree exists, so prims written before a failure
        carry none and later runs read them as the user's: building alongside them rather
        than over them, and warning before replacing them.
        """
        stage = self.stage
        importer = HeightmapImporter(stage)

        with patch.object(importer, "_configure_point_instancer", side_effect=RuntimeError("usd refused")):
            with self.assertRaisesRegex(RuntimeError, "usd refused"):
                importer.create_heightmap(self.image, cell_scale=1.0, configure_stage_metadata=False)

        self.assertFalse(stage.GetPrimAtPath(OCCUPANCY_MAP_PATH).IsValid())

        # The real proof: the next run gets the path it wanted, rather than stepping around
        # debris it would have had to treat as content of the user's.
        self.assertEqual(self._generate(stage, overwrite_existing=False).terrain_path, OCCUPANCY_MAP_PATH)

    def test_the_api_replaces_existing_content_by_default(self) -> None:
        """The documented behavior of these fixed paths is that they are written to."""
        stage = self.stage
        UsdGeom.Cube.Define(stage, OCCUPANCY_MAP_PATH)

        importer = self._generate(stage)

        self.assertNotEqual(stage.GetPrimAtPath(OCCUPANCY_MAP_PATH).GetTypeName(), "Cube")
        self.assertEqual(importer.terrain_path, OCCUPANCY_MAP_PATH)

    def test_the_api_can_be_asked_to_step_aside_instead(self) -> None:
        """A script generating into a scene it did not author needs the safe option too."""
        stage = self.stage
        UsdGeom.Cube.Define(stage, OCCUPANCY_MAP_PATH)

        importer = self._generate(stage, overwrite_existing=False)

        self.assertEqual(stage.GetPrimAtPath(OCCUPANCY_MAP_PATH).GetTypeName(), "Cube")
        self.assertEqual(importer.terrain_path, SUFFIXED_TERRAIN_PATH)
        self.assertTrue(is_importer_generated(stage, SUFFIXED_TERRAIN_PATH))

    def test_a_second_call_reports_the_new_path_not_the_old_one(self) -> None:
        """``terrain_path`` is how a script finds what it just built, so it has to move."""
        stage = self.stage

        first = self._generate(stage, overwrite_existing=False)
        second = self._generate(stage, overwrite_existing=False)

        self.assertEqual(first.terrain_path, OCCUPANCY_MAP_PATH)
        self.assertEqual(second.terrain_path, SUFFIXED_TERRAIN_PATH)

    def test_an_unclearable_path_is_stepped_around_rather_than_refused(self) -> None:
        """A suffixed path has no spec in any layer, so the conflict simply does not apply."""
        stage = self.stage
        sublayer = Sdf.Layer.CreateAnonymous()
        stage.GetRootLayer().subLayerPaths.append(sublayer.identifier)
        with Usd.EditContext(stage, sublayer):
            UsdGeom.Xform.Define(stage, OCCUPANCY_MAP_PATH)

        importer = self._generate(stage, overwrite_existing=False)

        self.assertEqual(importer.terrain_path, SUFFIXED_TERRAIN_PATH)
        self.assertTrue(is_importer_generated(stage, SUFFIXED_TERRAIN_PATH))

    def test_a_muted_layer_spec_is_stepped_around_too(self) -> None:
        """The prim does not resolve while muted, but unmuting would stack it underneath."""
        stage = self.stage
        sublayer = Sdf.Layer.CreateAnonymous()
        stage.GetRootLayer().subLayerPaths.append(sublayer.identifier)
        with Usd.EditContext(stage, sublayer):
            UsdGeom.Xform.Define(stage, OCCUPANCY_MAP_PATH)
        stage.MuteLayer(sublayer.identifier)
        self.assertFalse(stage.GetPrimAtPath(OCCUPANCY_MAP_PATH).IsValid())

        importer = self._generate(stage, overwrite_existing=False)

        self.assertEqual(importer.terrain_path, SUFFIXED_TERRAIN_PATH)

    def test_a_muted_layer_hiding_the_spec_indirectly_is_stepped_around_too(self) -> None:
        """Muting the layer that *holds* the spec is the one shape a direct lookup catches.

        Mute something that sublayers it in, or that references it, or that only defines it
        inside a variant, and reading the muted layer's own specs finds nothing. The spec
        is still there, and unmuting brings it back under whatever was written on top.
        """

        def layer_defining_the_terrain_path() -> Sdf.Layer:
            layer = Sdf.Layer.CreateAnonymous(".usda")
            inner = Usd.Stage.Open(layer)
            UsdGeom.Cube.Define(inner, OCCUPANCY_MAP_PATH)
            return layer

        def nested_sublayer() -> Sdf.Layer:
            child = layer_defining_the_terrain_path()
            parent = Sdf.Layer.CreateAnonymous(".usda")
            parent.subLayerPaths.append(child.identifier)
            kept_alive.append(child)
            return parent

        def behind_a_reference() -> Sdf.Layer:
            asset = Sdf.Layer.CreateAnonymous(".usda")
            inner = Usd.Stage.Open(asset)
            UsdGeom.Xform.Define(inner, "/Env")
            UsdGeom.Cube.Define(inner, "/Env/occupancyMap")
            inner.SetDefaultPrim(inner.GetPrimAtPath("/Env"))
            holder = Sdf.Layer.CreateAnonymous(".usda")
            holder_stage = Usd.Stage.Open(holder)
            UsdGeom.Xform.Define(holder_stage, WORLD_PATH).GetPrim().GetReferences().AddReference(asset.identifier)
            kept_alive.append(asset)
            return holder

        def inside_a_variant() -> Sdf.Layer:
            layer = Sdf.Layer.CreateAnonymous(".usda")
            inner = Usd.Stage.Open(layer)
            world = UsdGeom.Xform.Define(inner, WORLD_PATH).GetPrim()
            variants = world.GetVariantSets().AddVariantSet("layout")
            variants.AddVariant("withMap")
            variants.SetVariantSelection("withMap")
            with variants.GetVariantEditContext():
                UsdGeom.Cube.Define(inner, OCCUPANCY_MAP_PATH)
            variants.SetVariantSelection("")
            return layer

        # Anonymous layers survive only while something references them.
        kept_alive: list[Sdf.Layer] = []

        def variant_inside_a_nested_sublayer() -> Sdf.Layer:
            # The one shape neither composition nor the root layer's specs can reach:
            # composing the muted layer picks the selected variant, and the spec that
            # matters is in a layer further down the stack.
            child = inside_a_variant()
            parent = Sdf.Layer.CreateAnonymous(".usda")
            parent.subLayerPaths.append(child.identifier)
            kept_alive.append(child)
            return parent

        shapes = {
            "nested sublayer": nested_sublayer,
            "behind a reference": behind_a_reference,
            "inside a variant": inside_a_variant,
            "variant inside a nested sublayer": variant_inside_a_nested_sublayer,
        }
        for label, build in shapes.items():
            with self.subTest(shape=label):
                # A new stage per shape, so one iteration cannot carry state into the next.
                self.stage = Usd.Stage.CreateInMemory()
                stage = self.stage
                hidden = build()
                stage.GetRootLayer().subLayerPaths.append(hidden.identifier)
                stage.MuteLayer(hidden.identifier)
                self.assertFalse(stage.GetPrimAtPath(OCCUPANCY_MAP_PATH).IsValid())

                importer = self._generate(stage, overwrite_existing=False)

                self.assertEqual(importer.terrain_path, SUFFIXED_TERRAIN_PATH)
                self.assertFalse(
                    stage.GetRootLayer().GetPrimAtPath(OCCUPANCY_MAP_PATH),
                    "a spec was authored where unmuting would stack the hidden one beneath it",
                )

    def test_running_out_of_candidate_paths_raises_rather_than_overwriting(self) -> None:
        """Failing closed matters most in the case nobody designed for."""
        stage = self.stage
        with patch("isaacsim.asset.importer.heightmap.impl.importer.MAX_TERRAIN_PATH_CANDIDATES", 2):
            UsdGeom.Cube.Define(stage, OCCUPANCY_MAP_PATH)
            UsdGeom.Cube.Define(stage, SUFFIXED_TERRAIN_PATH)

            with self.assertRaises(RuntimeError):
                self._generate(stage, overwrite_existing=False)

        self.assertEqual(stage.GetPrimAtPath(OCCUPANCY_MAP_PATH).GetTypeName(), "Cube")
        self.assertEqual(stage.GetPrimAtPath(SUFFIXED_TERRAIN_PATH).GetTypeName(), "Cube")
        self.assertFalse(stage.GetPrimAtPath(LIGHT_PATH).IsValid())


class TestHeightmapImporterStageUnits(unittest.TestCase):
    """Test that a cell size in meters produces terrain of that physical size.

    ``cell_scale`` is documented in meters, so on a stage authored in other units it has
    to be converted or the terrain comes out the wrong size by the unit ratio.
    """

    def setUp(self) -> None:
        """Open a fresh stage and a 2x2 fully occupied image."""
        self.stage = Usd.Stage.CreateInMemory()
        self.image = Image.new("RGBA", (2, 2), color=(0, 0, 0, 255))

    def tearDown(self) -> None:
        """Leave a clean stage behind."""
        self.stage = Usd.Stage.CreateInMemory()

    def _terrain_width_in_units(self, stage: Usd.Stage) -> float:
        """Return the generated terrain's X extent in stage units.

        Args:
            stage: Stage containing the terrain.

        Returns:
            Width in stage units.
        """
        bbox_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), includedPurposes=[UsdGeom.Tokens.default_])
        bounds = bbox_cache.ComputeWorldBound(stage.GetPrimAtPath(OCCUPANCY_MAP_PATH)).ComputeAlignedRange()
        return bounds.GetMax()[0] - bounds.GetMin()[0]

    def _terrain_width_in_meters(self, stage: Usd.Stage) -> float:
        """Return the generated terrain's X extent converted back into meters.

        Args:
            stage: Stage containing the terrain.

        Returns:
            Width in meters.
        """
        return self._terrain_width_in_units(stage) * UsdGeom.GetStageMetersPerUnit(stage)

    def test_cell_size_is_in_meters_on_a_metric_stage(self) -> None:
        """Baseline: two 1-meter cells span 2 meters on a metric stage."""
        stage = self.stage
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)

        HeightmapImporter(stage).create_heightmap(
            self.image, cell_scale=1.0, create_ground_plane=False, create_lighting=False
        )

        self.assertAlmostEqual(self._terrain_width_in_meters(stage), 2.0, places=4)

    def test_cell_size_is_still_in_meters_on_a_centimeter_stage(self) -> None:
        """The same request must produce the same physical size on a centimeter stage."""
        stage = self.stage
        UsdGeom.SetStageMetersPerUnit(stage, 0.01)

        HeightmapImporter(stage).create_heightmap(
            self.image,
            cell_scale=1.0,
            create_ground_plane=False,
            create_lighting=False,
            configure_stage_metadata=False,
        )

        self.assertAlmostEqual(self._terrain_width_in_meters(stage), 2.0, places=4)

    def test_ground_plane_margin_is_in_meters_on_a_centimeter_stage(self) -> None:
        """The margin is a meter constant, so it has to be converted like the cell size."""
        stage = self.stage
        UsdGeom.SetStageMetersPerUnit(stage, 0.01)

        HeightmapImporter(stage).create_heightmap(
            self.image,
            cell_scale=1.0,
            create_ground_plane=True,
            create_lighting=False,
            configure_stage_metadata=False,
        )

        # Include visible geometry and guide-purpose collision geometry.
        bbox_cache = UsdGeom.BBoxCache(
            Usd.TimeCode.Default(),
            includedPurposes=[
                UsdGeom.Tokens.default_,
                UsdGeom.Tokens.proxy,
                UsdGeom.Tokens.guide,
                UsdGeom.Tokens.render,
            ],
        )
        plane = bbox_cache.ComputeWorldBound(stage.GetPrimAtPath(GROUND_PLANE_PATH)).ComputeAlignedRange()
        terrain = bbox_cache.ComputeWorldBound(stage.GetPrimAtPath(OCCUPANCY_MAP_PATH)).ComputeAlignedRange()

        # GROUND_PLANE_MARGIN is 1 meter, so the plane should overhang the terrain by 1 meter.
        overhang_in_meters = (plane.GetMax()[0] - terrain.GetMax()[0]) * 0.01
        self.assertAlmostEqual(overhang_in_meters, GROUND_PLANE_MARGIN, places=3)

    def _assert_falls_back_to_metric(self, meters_per_unit: float) -> None:
        """Assert terrain is authored at its metric size despite unusable stage units.

        Args:
            meters_per_unit: Invalid stage-unit value to exercise.
        """
        stage = self.stage
        UsdGeom.SetStageMetersPerUnit(stage, meters_per_unit)

        num_cells = HeightmapImporter(stage).create_heightmap(
            self.image,
            cell_scale=1.0,
            create_ground_plane=False,
            create_lighting=False,
            configure_stage_metadata=False,
        )

        self.assertEqual(num_cells, 4)
        # Falling back to metric means a factor of 1.0, so two 1.0 cells span 2.0 units.
        self.assertAlmostEqual(self._terrain_width_in_units(stage), 2.0, places=4)

    def test_zero_stage_units_fall_back_to_metric(self) -> None:
        """A stage claiming zero meters per unit must not divide by zero."""
        self._assert_falls_back_to_metric(0.0)

    def test_nan_stage_units_fall_back_to_metric(self) -> None:
        """NaN fails every comparison, so a naive guard would author NaN geometry."""
        self._assert_falls_back_to_metric(float("nan"))


class TestHeightmapImporterLayerHandling(unittest.TestCase):
    """Test generation onto a stage whose terrain paths are defined in another layer.

    ``RemovePrim`` only clears specs in the layer being edited, so a prim defined in a
    sublayer survives it. Generating anyway would stack a second set of transform ops onto
    the surviving prim, which raises deep inside USD after the stage has already been
    written to.

    These runs all insist on the fixed paths, which is what makes a refusal the only way
    out. A run allowed to pick its own path steps around the conflict instead, covered in
    :py:class:`TestHeightmapImporterOverwriteApi`.
    """

    def setUp(self) -> None:
        """Open a fresh stage and a 2x2 fully occupied image."""
        self.stage = Usd.Stage.CreateInMemory()
        self.image = Image.new("RGBA", (2, 2), color=(0, 0, 0, 255))

    def tearDown(self) -> None:
        """Leave a clean stage behind."""
        self.stage = Usd.Stage.CreateInMemory()

    def test_a_generated_path_defined_in_another_layer_is_refused(self) -> None:
        """Refusing up front is the only outcome that leaves the stage untouched."""
        stage = self.stage
        sublayer = Sdf.Layer.CreateAnonymous()
        stage.GetRootLayer().subLayerPaths.append(sublayer.identifier)
        with Usd.EditContext(stage, sublayer):
            UsdGeom.Xform.Define(stage, OCCUPANCY_MAP_PATH)

        with self.assertRaises(RuntimeError):
            HeightmapImporter(stage).create_heightmap(
                self.image,
                cell_scale=1.0,
                create_ground_plane=True,
                create_lighting=True,
                configure_stage_metadata=False,
            )

        # Bailing out mid-generation would leave the light and ground plane behind with no undo.
        self.assertFalse(stage.GetPrimAtPath(LIGHT_PATH).IsValid())
        self.assertFalse(stage.GetPrimAtPath(GROUND_PLANE_PATH).IsValid())

    def test_a_generated_path_authored_in_a_variant_is_refused(self) -> None:
        """A variant spec shares the edit layer but is still beyond RemovePrim's reach."""
        stage = self.stage
        world = UsdGeom.Xform.Define(stage, "/World").GetPrim()
        variant_set = world.GetVariantSets().AddVariantSet("terrain")
        variant_set.AddVariant("A")
        variant_set.SetVariantSelection("A")
        with variant_set.GetVariantEditContext():
            UsdGeom.Xform.Define(stage, OCCUPANCY_MAP_PATH)
        self.assertTrue(stage.GetPrimAtPath(OCCUPANCY_MAP_PATH).IsValid())

        # Matched on the message: the visibility guard refuses with a RuntimeError too, and
        # this test is about the unremovable spec rather than about anything being hidden.
        with self.assertRaisesRegex(RuntimeError, "which the layer being edited cannot remove"):
            HeightmapImporter(stage).create_heightmap(
                self.image,
                cell_scale=1.0,
                create_ground_plane=True,
                create_lighting=True,
                configure_stage_metadata=False,
            )

        # The light is created before the occupancy map, so a late refusal would destroy it.
        self.assertFalse(stage.GetPrimAtPath(LIGHT_PATH).IsValid())

    def test_a_marker_arriving_through_a_reference_on_world_does_not_make_a_prim_ours(self) -> None:
        """The arc is on `/World`, which the ownership walk never looks at.

        Treating any arc on a prim as grounds for disowning it does not help here: the
        reference sits above the generated subtree, so every prim the walk visits looks
        clean while the marker it reads was authored in somebody else's layer.
        """
        referenced = Sdf.Layer.CreateAnonymous(".usda")
        inner = Usd.Stage.Open(referenced)
        UsdGeom.Xform.Define(inner, "/Env")
        theirs = UsdGeom.Cube.Define(inner, "/Env/occupancyMap").GetPrim()
        theirs.CreateAttribute(GENERATED_MARKER_ATTR, Sdf.ValueTypeNames.Bool, custom=True).Set(True)
        inner.SetDefaultPrim(inner.GetPrimAtPath("/Env"))

        stage = self.stage
        world = UsdGeom.Xform.Define(stage, WORLD_PATH).GetPrim()
        world.GetReferences().AddReference(referenced.identifier)
        # The state that makes this dangerous: their prim reads as marked, and carries no
        # arc of its own for the walk to notice.
        occupancy_map = stage.GetPrimAtPath(OCCUPANCY_MAP_PATH)
        self.assertTrue(occupancy_map.GetAttribute(GENERATED_MARKER_ATTR).Get())
        self.assertFalse(occupancy_map.HasAuthoredReferences())

        self.assertFalse(is_importer_generated(stage, OCCUPANCY_MAP_PATH))

    def test_an_instanceable_world_is_refused_rather_than_failing_in_usd(self) -> None:
        """Authoring under an instance proxy is an error USD reports in its own words.

        Left to USD the user gets a composition stack trace; refused here they get the
        path of the prim to fix.
        """
        referenced = Sdf.Layer.CreateAnonymous(".usda")
        inner = Usd.Stage.Open(referenced)
        UsdGeom.Xform.Define(inner, "/Env")
        inner.SetDefaultPrim(inner.GetPrimAtPath("/Env"))

        stage = self.stage
        world = UsdGeom.Xform.Define(stage, WORLD_PATH).GetPrim()
        world.GetReferences().AddReference(referenced.identifier)
        world.SetInstanceable(True)
        self.assertTrue(world.IsInstance(), "setup failed to make /World an instance")

        with self.assertRaisesRegex(RuntimeError, "hides everything beneath it"):
            HeightmapImporter(stage).create_heightmap(self.image, cell_scale=1.0, configure_stage_metadata=False)

    def test_a_loaded_payload_on_world_does_not_block_generation(self) -> None:
        """Refusing every payloaded environment would rule out most real stages.

        A payload that resolved and loaded has its content composed into the namespace, so
        the generated paths can be inspected like any other. Only an unloaded one hides
        them, and the two must not be treated alike.
        """
        payload_layer = Sdf.Layer.CreateAnonymous(".usda")
        payload_stage = Usd.Stage.Open(payload_layer)
        UsdGeom.Xform.Define(payload_stage, "/Env")
        UsdGeom.Cube.Define(payload_stage, "/Env/occupancyMap")
        payload_stage.SetDefaultPrim(payload_stage.GetPrimAtPath("/Env"))

        stage = self.stage
        world = UsdGeom.Xform.Define(stage, WORLD_PATH).GetPrim()
        world.GetPayloads().AddPayload(payload_layer.identifier)
        self.assertTrue(world.IsLoaded(), "setup failed to load the payload")
        # Their prim is visible, so the run can see it and step aside rather than refuse.
        self.assertTrue(stage.GetPrimAtPath(OCCUPANCY_MAP_PATH).IsValid())

        importer = HeightmapImporter(stage)
        importer.create_heightmap(self.image, cell_scale=1.0, configure_stage_metadata=False, overwrite_existing=False)

        self.assertEqual(importer.terrain_path, f"{OCCUPANCY_MAP_PATH}_01")
        self.assertEqual(stage.GetPrimAtPath(OCCUPANCY_MAP_PATH).GetTypeName(), "Cube")

    def test_a_variant_set_that_leaves_the_generated_paths_alone_does_not_block_generation(self) -> None:
        """A lookdev set on `/World` hides nothing this run is about to write.

        Refusing on the mere presence of an unselected variant would rule out exactly the
        authored stages this option exists to generate into, for no gain: whatever those
        variants define, it is not at the paths the importer wants.
        """
        stage = self.stage
        world = UsdGeom.Xform.Define(stage, WORLD_PATH).GetPrim()
        variants = world.GetVariantSets().AddVariantSet("timeOfDay")
        for name in ("day", "night"):
            variants.AddVariant(name)
            variants.SetVariantSelection(name)
            with variants.GetVariantEditContext():
                UsdGeom.Xform.Define(stage, f"{WORLD_PATH}/Sky")
        variants.SetVariantSelection("day")

        importer = HeightmapImporter(stage)
        importer.create_heightmap(self.image, cell_scale=1.0, configure_stage_metadata=False)

        self.assertEqual(importer.terrain_path, OCCUPANCY_MAP_PATH)

    def test_a_variant_set_whose_only_variant_is_selected_hides_nothing(self) -> None:
        """Refusing every stage that merely has variants would rule out most authored ones.

        The selected variant's content is composed and visible, so there is nothing a run
        could write over unseen. Only the variants left unselected are unreachable.
        """
        stage = self.stage
        world = UsdGeom.Xform.Define(stage, WORLD_PATH).GetPrim()
        variant_set = world.GetVariantSets().AddVariantSet("terrain")
        variant_set.AddVariant("A")
        variant_set.SetVariantSelection("A")

        importer = HeightmapImporter(stage)
        importer.create_heightmap(self.image, cell_scale=1.0, configure_stage_metadata=False)

        self.assertEqual(importer.terrain_path, OCCUPANCY_MAP_PATH)

    def test_a_generated_path_defined_in_a_muted_layer_is_refused(self) -> None:
        """Muting hides the spec from the stage, but unmuting stacks it under new terrain."""
        stage = self.stage
        sublayer = Sdf.Layer.CreateAnonymous()
        stage.GetRootLayer().subLayerPaths.append(sublayer.identifier)
        with Usd.EditContext(stage, sublayer):
            UsdGeom.Xform.Define(stage, OCCUPANCY_MAP_PATH)
        stage.MuteLayer(sublayer.identifier)
        # Muted, so the prim does not resolve at all and a stage-level check sees nothing.
        self.assertFalse(stage.GetPrimAtPath(OCCUPANCY_MAP_PATH).IsValid())

        with self.assertRaises(RuntimeError):
            HeightmapImporter(stage).create_heightmap(
                self.image,
                cell_scale=1.0,
                create_ground_plane=True,
                create_lighting=True,
                configure_stage_metadata=False,
            )

        self.assertFalse(stage.GetPrimAtPath(LIGHT_PATH).IsValid())


class TestHeightmapImporterIntegration(unittest.TestCase):
    """Integration tests for HeightmapImporter with realistic scenarios."""

    def setUp(self) -> None:
        """Set up test fixtures."""
        self.mock_stage = MagicMock()
        self.importer = HeightmapImporter(self.mock_stage)

    def test_checkerboard_pattern(self) -> None:
        """Test position generation with a checkerboard pattern."""
        # Create 4x4 checkerboard
        test_image = Image.new("RGBA", (4, 4), color=(255, 255, 255, 255))
        pixels = test_image.load()
        for y in range(4):
            for x in range(4):
                if (x + y) % 2 == 0:
                    pixels[x, y] = (0, 0, 0, 255)

        positions = self.importer._generate_occupied_positions(test_image, 1.0, 0.5)

        # Checkerboard should have 8 black squares
        self.assertEqual(len(positions), 8)

    def test_stripe_pattern(self) -> None:
        """Test position generation with vertical stripes."""
        # Create 6x4 image with vertical stripes
        test_image = Image.new("RGBA", (6, 4), color=(255, 255, 255, 255))
        pixels = test_image.load()
        for y in range(4):
            for x in range(0, 6, 2):  # Every other column
                pixels[x, y] = (0, 0, 0, 255)

        positions = self.importer._generate_occupied_positions(test_image, 1.0, 0.5)

        # Should have 12 positions (3 columns × 4 rows)
        self.assertEqual(len(positions), 12)

    def test_large_image_performance(self) -> None:
        """Test that large images can be processed without errors."""
        # Create a 100x100 image
        test_image = Image.new("RGBA", (100, 100), color=(255, 255, 255, 255))
        pixels = test_image.load()
        # Make diagonal black
        for i in range(100):
            pixels[i, i] = (0, 0, 0, 255)

        positions = self.importer._generate_occupied_positions(test_image, 0.05, 0.025)

        # Should have 100 positions (diagonal)
        self.assertEqual(len(positions), 100)

        # Verify that positions increase along diagonal
        sorted_positions = sorted(positions, key=lambda p: (p[0], -p[1]))
        for i in range(len(sorted_positions) - 1):
            # X should increase
            self.assertLess(sorted_positions[i][0], sorted_positions[i + 1][0])


def test_explicit_stage_is_required() -> None:
    """The library never resolves an application-owned stage."""
    import pytest

    with pytest.raises(TypeError):
        HeightmapImporter()
    with pytest.raises(ValueError, match="explicit USD stage"):
        HeightmapImporter(None)


def test_nonfinite_cell_scales_leave_stage_unchanged() -> None:
    """Invalid physical dimensions must not author invalid USD transforms."""
    import pytest

    stage = Usd.Stage.CreateInMemory()
    before = stage.GetRootLayer().ExportToString()
    for scale in (float("nan"), float("inf"), -float("inf"), 0.0, -1.0):
        with pytest.raises(ValueError, match="positive and finite"):
            HeightmapImporter(stage).create_heightmap(Image.new("L", (2, 2)), scale)
        assert stage.GetRootLayer().ExportToString() == before


def test_ground_plane_geometry_and_roundtrip(tmp_path: Path) -> None:
    """Both the visible floor and physics plane survive a standalone USD save/load.

    Args:
        tmp_path: Temporary directory for the exported stage.
    """
    stage = Usd.Stage.CreateInMemory()
    importer = HeightmapImporter(stage)
    assert importer.create_heightmap(Image.new("L", (4, 2)), 1.0) == 8
    plane = UsdGeom.Plane(stage.GetPrimAtPath(f"{GROUND_PLANE_PATH}/CollisionPlane"))
    assert plane.GetPrim().HasAPI(UsdPhysics.CollisionAPI)
    assert plane.GetAxisAttr().Get() == UsdGeom.Tokens.z
    floor = world_bound(stage, GROUND_PLANE_PATH)
    assert Gf.IsClose(floor.GetSize(), Gf.Vec3d(6, 6, 0), 1e-5)
    assert Gf.IsClose(floor.GetMidpoint(), Gf.Vec3d(2, -1, 0), 1e-5)
    path = tmp_path / "terrain.usda"
    stage.GetRootLayer().Export(str(path))
    reopened = Usd.Stage.Open(str(path))
    assert is_importer_generated(reopened, importer.terrain_path)
    assert (
        len(
            UsdGeom.PointInstancer(reopened.GetPrimAtPath(instances_path(importer.terrain_path)))
            .GetPositionsAttr()
            .Get()
        )
        == 8
    )


def test_explicit_stages_do_not_share_generated_content() -> None:
    """Two importers operate independently, including floor, light and metadata."""
    first, second = Usd.Stage.CreateInMemory(), Usd.Stage.CreateInMemory()
    untouched = second.GetRootLayer().ExportToString()
    HeightmapImporter(first).create_heightmap(Image.new("L", (2, 2)), 1.0)
    assert second.GetRootLayer().ExportToString() == untouched
    HeightmapImporter(second).create_heightmap(Image.new("L", (3, 3)), 0.5)
    assert (
        len(UsdGeom.PointInstancer(first.GetPrimAtPath(instances_path(OCCUPANCY_MAP_PATH))).GetPositionsAttr().Get())
        == 4
    )
    assert (
        len(UsdGeom.PointInstancer(second.GetPrimAtPath(instances_path(OCCUPANCY_MAP_PATH))).GetPositionsAttr().Get())
        == 9
    )


def test_public_api_runs_without_kit_imports() -> None:
    """Exercise the installed API in a fresh interpreter that rejects Kit imports."""
    import subprocess
    import sys

    script = """
import importlib.abc
import sys

class RejectKitImports(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname.split(".")[0] in {"omni", "carb", "usdrt"}:
            raise RuntimeError(f"Unexpected host dependency: {fullname}")

sys.meta_path.insert(0, RejectKitImports())
from PIL import Image
from pxr import Usd
from isaacsim.asset.importer.heightmap import HeightmapImporter

stage = Usd.Stage.CreateInMemory()
assert HeightmapImporter(stage).create_heightmap(Image.new("L", (2, 2)), 0.5) == 4
"""
    subprocess.run([sys.executable, "-s", "-c", script], check=True, capture_output=True, text=True)


def test_ground_plane_uses_world_bounds_under_transformed_parent() -> None:
    """The floor must cover the terrain when its parent has a transform."""
    stage = Usd.Stage.CreateInMemory()
    world = UsdGeom.Xform.Define(stage, WORLD_PATH)
    world.AddTranslateOp().Set(Gf.Vec3d(10, 20, 0))
    world.AddScaleOp().Set(Gf.Vec3f(2))
    HeightmapImporter(stage).create_heightmap(Image.new("L", (2, 4)), 1.0)
    floor = world_bound(stage, GROUND_PLANE_PATH)
    terrain = world_bound(stage, OCCUPANCY_MAP_PATH)
    assert Gf.IsClose(floor.GetSize(), Gf.Vec3d(10, 10, 0), 1e-5)
    assert Gf.IsClose(floor.GetMidpoint(), Gf.Vec3d(12, 16, 0), 1e-5)
    for axis in (0, 1):
        assert floor.GetMin()[axis] < terrain.GetMin()[axis]
        assert floor.GetMax()[axis] > terrain.GetMax()[axis]


def test_empty_terrain_does_not_create_a_floor() -> None:
    """An image with no occupied cells needs no floor."""
    stage = Usd.Stage.CreateInMemory()
    assert HeightmapImporter(stage).create_heightmap(Image.new("L", (2, 2), color=255), 1.0) == 0
    assert not stage.GetPrimAtPath(GROUND_PLANE_PATH)
