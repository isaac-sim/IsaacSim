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

"""Test suite for CumotionWorldInterface functionality including obstacle management and robot base transforms."""

import unittest
from typing import Any
from unittest.mock import call, create_autospec

import cumotion
import isaacsim.robot_motion.cumotion as cu_mg
import isaacsim.robot_motion.motion_generation as mg
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims.physics import ColliderBody
from isaacsim.client.prims.shapes import Cube
from isaacsim.context.usd import Backend, make_usd_context


def _collision_batch(kind: str, count: int) -> dict[str, Any]:
    """Build a small collision batch for the public obstacle registration methods.

    Args:
        kind: Collision geometry method suffix.
        count: Number of obstacles in the batch.

    Returns:
        Arguments with CPU arrays and initially disabled collision geometry.
    """
    args: dict[str, Any] = {
        "prim_paths": [f"/World/Obstacle{i}" for i in range(count)],
        "scales": wp.array(np.ones((count, 3)), dtype=wp.float32, device="cpu"),
        "safety_tolerances": wp.array(np.full((count, 1), 0.01), dtype=wp.float32, device="cpu"),
        "poses": (
            wp.zeros((count, 3), dtype=wp.float32, device="cpu"),
            wp.array(np.tile([0, 0, 0, 1], (count, 1)), dtype=wp.float32, device="cpu"),
        ),
        "enabled_array": wp.zeros(count, dtype=wp.bool, device="cpu"),
    }
    if kind in ("spheres", "capsules"):
        args["radii"] = wp.array(np.full((count, 1), 0.1), dtype=wp.float32, device="cpu")
    if kind == "cubes":
        args["sizes"] = wp.array(np.ones((count, 1)), dtype=wp.float32, device="cpu")
    if kind in ("capsules", "planes"):
        args["axes"] = ["X", "Y", "Z"][:count]
        args["lengths"] = wp.array(np.ones((count, 1)), dtype=wp.float32, device="cpu")
    if kind == "planes":
        args["widths"] = wp.array(np.ones((count, 1)), dtype=wp.float32, device="cpu")
    if kind == "oriented_bounding_boxes":
        args["centers"] = wp.zeros((count, 3), dtype=wp.float32, device="cpu")
        args["rotations"] = args["poses"][1]
        args["half_side_lengths"] = wp.array(np.ones((count, 3)), dtype=wp.float32, device="cpu")
    if kind == "triangulated_meshes":
        args["points"] = [
            wp.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], dtype=wp.float32, device="cpu") for _ in range(count)
        ]
        args["face_vertex_indices"] = [
            wp.array([[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]], dtype=wp.int32, device="cpu") for _ in range(count)
        ]
    return args


_COLLISION_KINDS = ("spheres", "cubes", "capsules", "planes", "oriented_bounding_boxes", "triangulated_meshes")


@pytest.mark.parametrize(
    ("kind", "field", "value", "message"),
    [
        ("cubes", "sizes", -0.1, "Size values must be non-negative"),
        ("cubes", "scales", 0.0, "Scale values for cube must be positive"),
        ("capsules", "radii", 0.0, "Radius values must be positive"),
        ("spheres", "radii", -0.1, "Radius values must be positive"),
        ("capsules", "lengths", -0.3, "Length values must be positive"),
        ("oriented_bounding_boxes", "half_side_lengths", -0.5, "Half side length values must be positive"),
        ("spheres", "scales", [1.0, 2.0, 1.0], "Scale on sphere objects must be uniform and positive"),
        ("capsules", "scales", [1.0, 1.5, 1.0], "Scale on capsule objects must be uniform and positive"),
        (
            "oriented_bounding_boxes",
            "scales",
            [1.0, 2.0, 1.0],
            "Scale on oriented bounding boxes must be uniform and positive",
        ),
    ],
)
def test_collision_registration_rejects_invalid_dimensions(
    kind: str, field: str, value: float | list[float], message: str
) -> None:
    """Reject invalid geometry dimensions before adding obstacles to the native world."""
    world = cu_mg.CumotionWorldInterface(device="cpu")
    args = _collision_batch(kind, 1)
    args[field] = wp.array(np.broadcast_to(value, args[field].shape).copy(), dtype=wp.float32, device="cpu")
    with pytest.raises(ValueError, match=message):
        getattr(world, f"add_{kind}")(**args)
    assert not world._prim_path_to_collision_data


@pytest.mark.parametrize(
    ("positions", "quaternions", "message"),
    [
        ([[0.0, 0.0, 0.0]] * 2, [[0.0, 0.0, 0.0, 1.0]] * 2, "single robot"),
        ([[1.0, 0.0]], [[0.0, 0.0, 0.0, 1.0]], "Positions must have 3 elements"),
        ([[1.0, 0.0, 0.0]], [[1.0, 0.0, 0.0]], "Quaternions must have 4 elements"),
    ],
    ids=["multiple-robots", "invalid-position", "invalid-quaternion"],
)
def test_collision_world_rejects_invalid_base_update(
    positions: list[list[float]], quaternions: list[list[float]], message: str
) -> None:
    """Reject invalid base poses without replacing the current robot transform."""
    world = cu_mg.CumotionWorldInterface(device="cpu")
    before = [array.numpy().copy() for array in world.get_world_to_robot_base_transform()]
    with pytest.raises(ValueError, match=message):
        world.update_world_to_robot_root_transforms(
            (wp.array(positions, dtype=wp.float32, device="cpu"), wp.array(quaternions, dtype=wp.float32, device="cpu"))
        )
    for actual, expected in zip(world.get_world_to_robot_base_transform(), before, strict=True):
        np.testing.assert_array_equal(actual.numpy(), expected)


@pytest.mark.parametrize("kind", _COLLISION_KINDS)
@pytest.mark.parametrize("with_visualizer", [False, True], ids=["no-visualizer", "visualizer"])
def test_collision_geometry_visualization_and_enable_lifecycle(kind: str, with_visualizer: bool) -> None:
    """Keep disabled geometry, world poses, and repeated enable updates consistent."""
    visualizer = create_autospec(cu_mg.CumotionDebugVisualizer, instance=True, spec_set=True)
    for method in (visualizer.create_sphere, visualizer.create_cube, visualizer.create_capsule):
        method.side_effect = lambda **kwargs: f"/Debug{kwargs['source_prim_path']}/{kwargs['geometry_index']}"
    world = cu_mg.CumotionWorldInterface(debug_visualizer=visualizer if with_visualizer else None, device="cpu")
    args = _collision_batch(kind, 3)
    getattr(world, f"add_{kind}")(**args)
    inspector = cumotion.create_world_inspector(world.world_view)
    world.world_view.update()
    assert world._all_obstacle_handles
    assert all(not inspector.is_enabled(handle) for handle in world._all_obstacle_handles)
    if with_visualizer:
        created = [
            *visualizer.create_sphere.call_args_list,
            *visualizer.create_cube.call_args_list,
            *visualizer.create_capsule.call_args_list,
        ]
        assert created
        assert all(not invocation.kwargs["enabled"] for invocation in created)
        initial_poses = visualizer.update_poses.call_args.kwargs["positions"].copy()
        debug_paths = visualizer.update_poses.call_args.kwargs["paths"]
        assert len(debug_paths) == len(created)

    previously_enabled = False
    for enabled in (False, True, True, False):
        visualizer.set_enabled.reset_mock()
        world.update_obstacle_enables(args["prim_paths"], wp.array([enabled] * 3, dtype=wp.bool, device="cpu"))
        world.world_view.update()
        assert all(inspector.is_enabled(handle) == enabled for handle in world._all_obstacle_handles)
        if with_visualizer:
            expected = [call(path, enabled) for path in debug_paths] if enabled != previously_enabled else []
            assert visualizer.set_enabled.call_args_list == expected
        previously_enabled = enabled

    offset = np.array([1.0, 2.0, 3.0])
    world.update_obstacle_transforms(
        args["prim_paths"],
        (wp.array(np.tile(offset, (3, 1)), dtype=wp.float32, device="cpu"), args["poses"][1]),
    )
    if with_visualizer:
        np.testing.assert_allclose(
            visualizer.update_poses.call_args.kwargs["positions"], initial_poses + offset, atol=1e-5
        )


@pytest.mark.parametrize("kind", _COLLISION_KINDS)
@pytest.mark.parametrize(
    ("invalid_batch", "message"),
    [
        ("empty", "No prim paths provided"),
        ("duplicate", "Attempted to add duplicate prim paths"),
        ("mismatched", "All input arrays must have the same length"),
        ("registered", "prim path that already exists"),
    ],
)
def test_collision_registration_rejects_invalid_batches(kind: str, invalid_batch: str, message: str) -> None:
    """Reject invalid batch structure before registering any collision geometry."""
    world = cu_mg.CumotionWorldInterface(device="cpu")
    args = _collision_batch(kind, 0 if invalid_batch == "empty" else 2)
    if invalid_batch == "duplicate":
        args["prim_paths"] = ["/World/Duplicate"] * 2
    elif invalid_batch == "mismatched":
        args["enabled_array"] = wp.zeros(1, dtype=wp.bool, device="cpu")
    elif invalid_batch == "registered":
        getattr(world, f"add_{kind}")(**args)
    original_paths = set(world._prim_path_to_collision_data)
    with pytest.raises(ValueError, match=message):
        getattr(world, f"add_{kind}")(**args)
    assert set(world._prim_path_to_collision_data) == original_paths


@pytest.mark.parametrize("operation", ["transforms", "enables"])
@pytest.mark.parametrize(
    ("invalid_update", "error_type", "message"),
    [
        ("unknown", RuntimeError, "Not all prims being updated are currently tracked"),
        ("empty", ValueError, "No prim paths provided"),
        ("mismatched", ValueError, "All input arrays must have the same length"),
    ],
)
def test_collision_updates_reject_invalid_selection(
    operation: str, invalid_update: str, error_type: type[Exception], message: str
) -> None:
    """Reject invalid updates without changing the obstacle pose or enabled state."""
    world = cu_mg.CumotionWorldInterface(device="cpu")
    args = _collision_batch("spheres", 1)
    world.add_spheres(**args)
    inspector = cumotion.create_world_inspector(world.world_view)
    handle = world._all_obstacle_handles[0]
    world.world_view.update()
    original_enabled = inspector.is_enabled(handle)
    original = world._position_world_to_objects.copy()
    paths = (
        args["prim_paths"]
        if invalid_update == "mismatched"
        else ([] if invalid_update == "empty" else [*args["prim_paths"], "/Unknown"])
    )
    count = 0 if invalid_update == "empty" else 2
    payload = (
        (
            wp.ones((count, 3), dtype=wp.float32, device="cpu"),
            wp.array(np.tile([0, 0, 0, 1], (count, 1)), dtype=wp.float32, device="cpu"),
        )
        if operation == "transforms"
        else wp.array([True] * count, dtype=wp.bool, device="cpu")
    )
    with pytest.raises(error_type, match=message):
        getattr(world, f"update_obstacle_{operation}")(paths, payload)
    np.testing.assert_array_equal(world._position_world_to_objects, original)
    world.world_view.update()
    assert inspector.is_enabled(handle) == original_enabled


class TestCumotionWorldInterface(unittest.TestCase):
    """Test suite for CumotionWorldInterface."""

    def test_world_binding_preserves_rotated_obstacle_poses(self) -> None:
        """Real bindings deliver scalar-last poses to cuMotion at initialization and updates."""
        devices = ["cpu", "cuda:0"] if wp.is_cuda_available() else ["cpu"]
        for device in devices:
            for representation in (mg.ObstacleRepresentation.CUBE, mg.ObstacleRepresentation.OBB):
                with self.subTest(device=device, representation=representation):
                    context = make_usd_context(Backend.OPENUSD)
                    context.create()
                    try:
                        cube = Cube.define(context, "/World/Obstacle", sizes=0.2)
                        ColliderBody.apply(context, "/World/Obstacle")
                        world = cu_mg.CumotionWorldInterface(device=device)
                        strategy = mg.ObstacleStrategy(context)
                        strategy.set_configuration_overrides(
                            {"/World/Obstacle": mg.ObstacleConfiguration(representation, 0.0)}
                        )
                        binding = mg.WorldBinding(
                            context,
                            world_interface=world,
                            obstacle_strategy=strategy,
                            tracked_prims=["/World/Obstacle"],
                            tracked_collision_api=mg.TrackableApi.PHYSICS_COLLISION,
                        )
                        inspector = cumotion.create_world_inspector(world.world_view)
                        for step, angle in enumerate((np.pi / 3, 2 * np.pi / 3)):
                            cube.set_world_poses(
                                positions=[0.1, 0.2, 0.3],
                                orientations=[0.0, 0.0, np.sin(angle / 2), np.cos(angle / 2)],
                            )
                            if step == 0:
                                binding.initialize()
                            else:
                                binding.synchronize_transforms()
                            world.world_view.update()
                            pose = inspector.pose(world._all_obstacle_handles[0]).matrix()
                            np.testing.assert_allclose(pose[:3, 0], [np.cos(angle), np.sin(angle), 0.0], atol=1e-6)
                            np.testing.assert_allclose(pose[:3, 3], [0.1, 0.2, 0.3], atol=1e-6)
                    finally:
                        context.close()

    def tearDown(self) -> None:
        """Finish test-owned device work; native worlds are local to each test.

        Native bindings own their resources through reference counting.
        """
        wp.synchronize()

    def test_world_interface_initialization(self) -> None:
        """Test basic initialization of CumotionWorldInterface."""
        world_interface = cu_mg.CumotionWorldInterface()

        self.assertIsNotNone(world_interface)
        self.assertIsNotNone(world_interface.world_view)
        self.assertEqual(len(world_interface._prim_path_to_collision_data), 0)
        self.assertIsNone(world_interface._debug_visualizer)

    def test_world_interface_with_robot_base_transform(self) -> None:
        """Test initialization with robot base transform."""
        robot_base_pose = (
            wp.array([1.0, 0.0, 0.0], dtype=wp.float32),
            wp.array([0.0, 0.0, 0.0, 1.0], dtype=wp.float32),
        )

        world_interface = cu_mg.CumotionWorldInterface(world_to_robot_base=robot_base_pose)

        self.assertIsNotNone(world_interface)

    def test_add_sphere_obstacle(self) -> None:
        """Test adding sphere obstacles directly."""
        world_interface = cu_mg.CumotionWorldInterface()

        # Create sphere data
        prim_paths = ["/World/Sphere"]
        radii = wp.array([[0.1]], dtype=wp.float32)
        scales = wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32)
        safety_tolerances = wp.array([[0.0]], dtype=wp.float32)
        positions = wp.array([[0.5, 0.0, 0.5]], dtype=wp.float32)
        quaternions = wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32)  # x, y, z, w
        enabled = wp.array([True], dtype=bool)

        # Add sphere
        world_interface.add_spheres(
            prim_paths=prim_paths,
            radii=radii,
            scales=scales,
            safety_tolerances=safety_tolerances,
            poses=(positions, quaternions),
            enabled_array=enabled,
        )

        # Verify sphere was added
        self.assertIn("/World/Sphere", world_interface._prim_path_to_collision_data)
        collision_data = world_interface._prim_path_to_collision_data["/World/Sphere"]
        self.assertEqual(collision_data.n_colliders, 1)

    def test_add_cube_obstacle(self) -> None:
        """Test adding cube obstacles directly."""
        world_interface = cu_mg.CumotionWorldInterface()

        # Create cube data
        prim_paths = ["/World/Cube"]
        sizes = wp.array([[1.0]], dtype=wp.float32)
        scales = wp.array([[0.2, 0.2, 0.2]], dtype=wp.float32)
        safety_tolerances = wp.array([[0.0]], dtype=wp.float32)
        positions = wp.array([[0.3, 0.0, 0.3]], dtype=wp.float32)
        quaternions = wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32)
        enabled = wp.array([True], dtype=bool)

        # Add cube
        world_interface.add_cubes(
            prim_paths=prim_paths,
            sizes=sizes,
            scales=scales,
            safety_tolerances=safety_tolerances,
            poses=(positions, quaternions),
            enabled_array=enabled,
        )

        # Verify cube was added
        self.assertIn("/World/Cube", world_interface._prim_path_to_collision_data)
        collision_data = world_interface._prim_path_to_collision_data["/World/Cube"]
        self.assertEqual(collision_data.n_colliders, 1)

    def test_add_capsule_obstacle(self) -> None:
        """Test adding capsule obstacles directly."""
        world_interface = cu_mg.CumotionWorldInterface()

        # Create capsule data
        prim_paths = ["/World/Capsule"]
        axes = ["Z"]
        radii = wp.array([[0.05]], dtype=wp.float32)
        lengths = wp.array([[0.3]], dtype=wp.float32)
        scales = wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32)
        safety_tolerances = wp.array([[0.0]], dtype=wp.float32)
        positions = wp.array([[0.4, 0.2, 0.5]], dtype=wp.float32)
        quaternions = wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32)
        enabled = wp.array([True], dtype=bool)

        # Add capsule
        world_interface.add_capsules(
            prim_paths=prim_paths,
            axes=axes,
            radii=radii,
            lengths=lengths,
            scales=scales,
            safety_tolerances=safety_tolerances,
            poses=(positions, quaternions),
            enabled_array=enabled,
        )

        # Verify capsule was added
        self.assertIn("/World/Capsule", world_interface._prim_path_to_collision_data)
        collision_data = world_interface._prim_path_to_collision_data["/World/Capsule"]
        self.assertEqual(collision_data.n_colliders, 1)

    def test_add_oriented_bounding_box_obstacle(self) -> None:
        """Test adding oriented bounding box obstacles directly."""
        world_interface = cu_mg.CumotionWorldInterface()

        # Create OBB data
        prim_paths = ["/World/OBB"]
        centers = wp.array([[0.0, 0.0, 0.0]], dtype=wp.float32)
        rotations = wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32)  # Identity quaternion (x, y, z, w)
        half_side_lengths = wp.array([[0.5, 0.5, 0.5]], dtype=wp.float32)
        scales = wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32)
        safety_tolerances = wp.array([[0.0]], dtype=wp.float32)
        positions = wp.array([[0.5, 0.0, 0.5]], dtype=wp.float32)
        quaternions = wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32)
        enabled = wp.array([True], dtype=bool)

        # Add OBB
        world_interface.add_oriented_bounding_boxes(
            prim_paths=prim_paths,
            centers=centers,
            rotations=rotations,
            half_side_lengths=half_side_lengths,
            scales=scales,
            safety_tolerances=safety_tolerances,
            poses=(positions, quaternions),
            enabled_array=enabled,
        )

        # Verify OBB was added
        self.assertIn("/World/OBB", world_interface._prim_path_to_collision_data)
        collision_data = world_interface._prim_path_to_collision_data["/World/OBB"]
        self.assertEqual(collision_data.n_colliders, 1)

    def test_update_obstacle_transform(self) -> None:
        """Test updating obstacle transforms."""
        world_interface = cu_mg.CumotionWorldInterface()

        # Add a sphere first
        prim_paths = ["/World/Sphere"]
        radii = wp.array([[0.1]], dtype=wp.float32)
        scales = wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32)
        safety_tolerances = wp.array([[0.0]], dtype=wp.float32)
        positions = wp.array([[0.5, 0.0, 0.5]], dtype=wp.float32)
        quaternions = wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32)
        enabled = wp.array([True], dtype=bool)

        world_interface.add_spheres(
            prim_paths=prim_paths,
            radii=radii,
            scales=scales,
            safety_tolerances=safety_tolerances,
            poses=(positions, quaternions),
            enabled_array=enabled,
        )

        # Update the position
        new_positions = wp.array([[1.0, 0.5, 0.3]], dtype=wp.float32)
        new_quaternions = wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32)

        world_interface.update_obstacle_transforms(prim_paths=prim_paths, poses=(new_positions, new_quaternions))

        # Verify update completed:
        sphere_position_index = world_interface._prim_path_to_collision_data[
            "/World/Sphere"
        ].transform_world_to_object_index
        sphere_position = world_interface._position_world_to_objects[sphere_position_index, :]
        sphere_quaternion = world_interface._quaternion_world_to_objects[sphere_position_index, :]
        self.assertTrue(np.isclose(sphere_position, [1.0, 0.5, 0.3]).all())
        self.assertTrue(np.isclose(sphere_quaternion, [0.0, 0.0, 0.0, 1.0]).all())

    def test_multiple_obstacles(self) -> None:
        """Test adding multiple obstacles of different types."""
        world_interface = cu_mg.CumotionWorldInterface()

        # Add a sphere
        world_interface.add_spheres(
            prim_paths=["/World/Sphere"],
            radii=wp.array([[0.1]], dtype=wp.float32),
            scales=wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32),
            safety_tolerances=wp.array([[0.0]], dtype=wp.float32),
            poses=(wp.array([[0.5, 0.0, 0.5]], dtype=wp.float32), wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32)),
            enabled_array=wp.array([True], dtype=bool),
        )

        # Add a cube
        world_interface.add_cubes(
            prim_paths=["/World/Cube"],
            sizes=wp.array([[1.0]], dtype=wp.float32),
            scales=wp.array([[0.2, 0.2, 0.2]], dtype=wp.float32),
            safety_tolerances=wp.array([[0.0]], dtype=wp.float32),
            poses=(wp.array([[0.3, 0.0, 0.3]], dtype=wp.float32), wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32)),
            enabled_array=wp.array([True], dtype=bool),
        )

        # Add a capsule
        world_interface.add_capsules(
            prim_paths=["/World/Capsule"],
            axes=["Z"],
            radii=wp.array([[0.05]], dtype=wp.float32),
            lengths=wp.array([[0.3]], dtype=wp.float32),
            scales=wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32),
            safety_tolerances=wp.array([[0.0]], dtype=wp.float32),
            poses=(wp.array([[0.4, 0.2, 0.5]], dtype=wp.float32), wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32)),
            enabled_array=wp.array([True], dtype=bool),
        )

        # Verify all obstacles are registered
        self.assertIn("/World/Sphere", world_interface._prim_path_to_collision_data)
        self.assertIn("/World/Cube", world_interface._prim_path_to_collision_data)
        self.assertIn("/World/Capsule", world_interface._prim_path_to_collision_data)

    def test_world_view_update(self) -> None:
        """Test that world view updates properly."""
        world_interface = cu_mg.CumotionWorldInterface()

        # Update should not raise errors
        world_interface.world_view.update()

        self.assertIsNotNone(world_interface.world_view)

    def test_robot_base_transform_update(self) -> None:
        """Test updating robot base transform."""
        world_interface = cu_mg.CumotionWorldInterface()

        # Add a sphere first to have something to transform
        world_interface.add_spheres(
            prim_paths=["/World/Sphere"],
            radii=wp.array([[0.1]], dtype=wp.float32),
            scales=wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32),
            safety_tolerances=wp.array([[0.0]], dtype=wp.float32),
            poses=(wp.array([[0.5, 0.0, 0.5]], dtype=wp.float32), wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32)),
            enabled_array=wp.array([True], dtype=bool),
        )

        # Create positions and orientations for robot base
        positions = wp.array([[1.0, 2.0, 0.0]], dtype=wp.float32)
        quaternions = wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32)  # x, y, z, w

        # Update robot base transform
        world_interface.update_world_to_robot_root_transforms((positions, quaternions))

        # Should complete without errors
        self.assertIsNotNone(world_interface)

    def test_add_plane_obstacle(self) -> None:
        """Test adding plane obstacles directly."""
        world_interface = cu_mg.CumotionWorldInterface()

        # Create plane data
        prim_paths = ["/World/Plane"]
        axes = ["Z"]
        lengths = wp.array([[10.0]], dtype=wp.float32)
        widths = wp.array([[10.0]], dtype=wp.float32)
        scales = wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32)
        safety_tolerances = wp.array([[0.0]], dtype=wp.float32)
        positions = wp.array([[0.0, 0.0, 0.0]], dtype=wp.float32)
        quaternions = wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32)
        enabled = wp.array([True], dtype=bool)

        # Add plane
        world_interface.add_planes(
            prim_paths=prim_paths,
            axes=axes,
            lengths=lengths,
            widths=widths,
            scales=scales,
            safety_tolerances=safety_tolerances,
            poses=(positions, quaternions),
            enabled_array=enabled,
        )

        # Verify plane was added
        self.assertIn("/World/Plane", world_interface._prim_path_to_collision_data)

    def test_add_triangulated_mesh(self) -> None:
        """Test adding triangulated mesh obstacles directly."""
        world_interface = cu_mg.CumotionWorldInterface()

        # Create a simple tetrahedron mesh (4 vertices, 4 triangular faces with volume)
        points = [
            wp.array(
                [
                    [0.0, 0.0, 0.0],  # vertex 0
                    [1.0, 0.0, 0.0],  # vertex 1
                    [0.5, 1.0, 0.0],  # vertex 2
                    [0.5, 0.5, 0.8],  # vertex 3 (apex, gives volume)
                ],
                dtype=wp.float32,
            )
        ]
        face_vertex_indices = [
            wp.array(
                [
                    [0, 1, 2],  # base triangle
                    [0, 1, 3],  # side face 1
                    [1, 2, 3],  # side face 2
                    [2, 0, 3],  # side face 3
                ],
                dtype=wp.int32,
            )
        ]

        prim_paths = ["/World/Mesh"]
        scales = wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32)
        safety_tolerances = wp.array([[0.01]], dtype=wp.float32)
        positions = wp.array([[0.0, 0.0, 0.5]], dtype=wp.float32)
        quaternions = wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32)
        enabled = wp.array([True], dtype=bool)

        # Add mesh
        world_interface.add_triangulated_meshes(
            prim_paths=prim_paths,
            points=points,
            face_vertex_indices=face_vertex_indices,
            scales=scales,
            safety_tolerances=safety_tolerances,
            poses=(positions, quaternions),
            enabled_array=enabled,
        )

        # Verify mesh was added (will be represented as collision spheres)
        self.assertIn("/World/Mesh", world_interface._prim_path_to_collision_data)

    def test_capsule_different_axes(self) -> None:
        """Test adding capsules with different axis orientations."""
        world_interface = cu_mg.CumotionWorldInterface()

        # Test X-axis capsule
        world_interface.add_capsules(
            prim_paths=["/World/CapsuleX"],
            axes=["X"],
            radii=wp.array([[0.05]], dtype=wp.float32),
            lengths=wp.array([[0.3]], dtype=wp.float32),
            scales=wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32),
            safety_tolerances=wp.array([[0.0]], dtype=wp.float32),
            poses=(wp.array([[0.0, 0.0, 0.0]], dtype=wp.float32), wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32)),
            enabled_array=wp.array([True], dtype=bool),
        )

        # Test Y-axis capsule
        world_interface.add_capsules(
            prim_paths=["/World/CapsuleY"],
            axes=["Y"],
            radii=wp.array([[0.05]], dtype=wp.float32),
            lengths=wp.array([[0.3]], dtype=wp.float32),
            scales=wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32),
            safety_tolerances=wp.array([[0.0]], dtype=wp.float32),
            poses=(wp.array([[0.5, 0.0, 0.0]], dtype=wp.float32), wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32)),
            enabled_array=wp.array([True], dtype=bool),
        )

        # Test Z-axis capsule
        world_interface.add_capsules(
            prim_paths=["/World/CapsuleZ"],
            axes=["Z"],
            radii=wp.array([[0.05]], dtype=wp.float32),
            lengths=wp.array([[0.3]], dtype=wp.float32),
            scales=wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32),
            safety_tolerances=wp.array([[0.0]], dtype=wp.float32),
            poses=(wp.array([[1.0, 0.0, 0.0]], dtype=wp.float32), wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32)),
            enabled_array=wp.array([True], dtype=bool),
        )

        # Verify all capsules were added
        self.assertIn("/World/CapsuleX", world_interface._prim_path_to_collision_data)
        self.assertIn("/World/CapsuleY", world_interface._prim_path_to_collision_data)
        self.assertIn("/World/CapsuleZ", world_interface._prim_path_to_collision_data)

    def test_invalid_capsule_axis(self) -> None:
        """Test that invalid axis for capsule raises an error."""
        world_interface = cu_mg.CumotionWorldInterface()

        # Test with invalid axis string
        with self.assertRaises(ValueError):
            world_interface.add_capsules(
                prim_paths=["/World/Capsule"],
                axes=["W"],  # Invalid axis
                radii=wp.array([[0.05]], dtype=wp.float32),
                lengths=wp.array([[0.3]], dtype=wp.float32),
                scales=wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32),
                safety_tolerances=wp.array([[0.0]], dtype=wp.float32),
                poses=(
                    wp.array([[0.0, 0.0, 0.0]], dtype=wp.float32),
                    wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32),
                ),
                enabled_array=wp.array([True], dtype=bool),
            )

    def test_invalid_plane_axis(self) -> None:
        """Test that invalid axis for plane raises an error."""
        world_interface = cu_mg.CumotionWorldInterface()

        # Test with lowercase axis (should be uppercase)
        with self.assertRaises(ValueError):
            world_interface.add_planes(
                prim_paths=["/World/Plane"],
                axes=["invalid"],  # Invalid axis
                lengths=wp.array([[10.0]], dtype=wp.float32),
                widths=wp.array([[10.0]], dtype=wp.float32),
                scales=wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32),
                safety_tolerances=wp.array([[0.0]], dtype=wp.float32),
                poses=(
                    wp.array([[0.0, 0.0, 0.0]], dtype=wp.float32),
                    wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32),
                ),
                enabled_array=wp.array([True], dtype=bool),
            )

    def test_mesh_with_invalid_face_indices(self) -> None:
        """Test that mesh with out-of-bounds face indices raises an error."""
        world_interface = cu_mg.CumotionWorldInterface()

        # Only 3 vertices, but face references vertex 5
        points = [wp.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.5, 1.0, 0.0]], dtype=wp.float32)]
        face_vertex_indices = [wp.array([[0, 1, 5]], dtype=wp.int32)]  # Index 5 is out of bounds

        with self.assertRaises((ValueError, RuntimeError, IndexError)):
            world_interface.add_triangulated_meshes(
                prim_paths=["/World/Mesh"],
                points=points,
                face_vertex_indices=face_vertex_indices,
                scales=wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32),
                safety_tolerances=wp.array([[0.01]], dtype=wp.float32),
                poses=(
                    wp.array([[0.0, 0.0, 0.5]], dtype=wp.float32),
                    wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32),
                ),
                enabled_array=wp.array([True], dtype=bool),
            )

    def test_mesh_with_negative_face_indices(self) -> None:
        """Test that mesh with negative face indices raises an error."""
        world_interface = cu_mg.CumotionWorldInterface()

        # Negative face index
        points = [wp.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.5, 1.0, 0.0]], dtype=wp.float32)]
        face_vertex_indices = [wp.array([[-1, 1, 2]], dtype=wp.int32)]  # Negative index

        with self.assertRaises((ValueError, RuntimeError, IndexError)):
            world_interface.add_triangulated_meshes(
                prim_paths=["/World/Mesh"],
                points=points,
                face_vertex_indices=face_vertex_indices,
                scales=wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32),
                safety_tolerances=wp.array([[0.01]], dtype=wp.float32),
                poses=(
                    wp.array([[0.0, 0.0, 0.5]], dtype=wp.float32),
                    wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32),
                ),
                enabled_array=wp.array([True], dtype=bool),
            )

    def test_mesh_with_non_triangular_faces(self) -> None:
        """Test that mesh with non-triangular faces (quads) raises an error."""
        world_interface = cu_mg.CumotionWorldInterface()

        # 4 vertices per face (quad) instead of 3 (triangle)
        points = [wp.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]], dtype=wp.float32)]
        face_vertex_indices = [wp.array([[0, 1, 2, 3]], dtype=wp.int32)]  # 4 indices (quad)

        with self.assertRaises((ValueError, RuntimeError)):
            world_interface.add_triangulated_meshes(
                prim_paths=["/World/Mesh"],
                points=points,
                face_vertex_indices=face_vertex_indices,
                scales=wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32),
                safety_tolerances=wp.array([[0.01]], dtype=wp.float32),
                poses=(
                    wp.array([[0.0, 0.0, 0.5]], dtype=wp.float32),
                    wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32),
                ),
                enabled_array=wp.array([True], dtype=bool),
            )

    def test_mesh_with_empty_points(self) -> None:
        """Test that mesh with no points raises an error."""
        world_interface = cu_mg.CumotionWorldInterface()

        # Empty points array
        points = [wp.array([], dtype=wp.float32)]
        face_vertex_indices = [wp.array([[0, 1, 2]], dtype=wp.int32)]

        with self.assertRaises((ValueError, RuntimeError, IndexError)):
            world_interface.add_triangulated_meshes(
                prim_paths=["/World/Mesh"],
                points=points,
                face_vertex_indices=face_vertex_indices,
                scales=wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32),
                safety_tolerances=wp.array([[0.01]], dtype=wp.float32),
                poses=(
                    wp.array([[0.0, 0.0, 0.5]], dtype=wp.float32),
                    wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32),
                ),
                enabled_array=wp.array([True], dtype=bool),
            )

    def test_invalid_quaternion_dimensions(self) -> None:
        """Test that quaternions with wrong number of elements raise an error."""
        world_interface = cu_mg.CumotionWorldInterface()

        # Test with 3-element quaternion instead of 4
        with self.assertRaises((ValueError, RuntimeError)):
            world_interface.add_spheres(
                prim_paths=["/World/Sphere"],
                radii=wp.array([[0.1]], dtype=wp.float32),
                scales=wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32),
                safety_tolerances=wp.array([[0.0]], dtype=wp.float32),
                poses=(
                    wp.array([[0.5, 0.0, 0.5]], dtype=wp.float32),
                    wp.array([[1.0, 0.0, 0.0]], dtype=wp.float32),
                ),  # Only 3 elements
                enabled_array=wp.array([True], dtype=bool),
            )

    def test_invalid_position_dimensions(self) -> None:
        """Test that positions with wrong number of elements raise an error."""
        world_interface = cu_mg.CumotionWorldInterface()

        # Test with 2D position instead of 3D
        with self.assertRaises((ValueError, RuntimeError)):
            world_interface.add_spheres(
                prim_paths=["/World/Sphere"],
                radii=wp.array([[0.1]], dtype=wp.float32),
                scales=wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32),
                safety_tolerances=wp.array([[0.0]], dtype=wp.float32),
                poses=(
                    wp.array([[0.5, 0.5]], dtype=wp.float32),  # Only 2 elements
                    wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32),
                ),
                enabled_array=wp.array([True], dtype=bool),
            )

    def test_duplicate_prim_path_different_types(self) -> None:
        """Test that adding the same prim path with different geometry types raises an error."""
        world_interface = cu_mg.CumotionWorldInterface()

        # Add a sphere
        world_interface.add_spheres(
            prim_paths=["/World/Object"],
            radii=wp.array([[0.1]], dtype=wp.float32),
            scales=wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32),
            safety_tolerances=wp.array([[0.0]], dtype=wp.float32),
            poses=(wp.array([[0.5, 0.0, 0.5]], dtype=wp.float32), wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32)),
            enabled_array=wp.array([True], dtype=bool),
        )

        # Try to add a cube with the same prim path - should raise an error
        with self.assertRaises(ValueError):
            world_interface.add_cubes(
                prim_paths=["/World/Object"],
                sizes=wp.array([[1.0]], dtype=wp.float32),
                scales=wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32),
                safety_tolerances=wp.array([[0.0]], dtype=wp.float32),
                poses=(
                    wp.array([[0.3, 0.0, 0.3]], dtype=wp.float32),
                    wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32),
                ),
                enabled_array=wp.array([True], dtype=bool),
            )

    def test_invalid_robot_base_position_dimensions(self) -> None:
        """Test that invalid robot base position dimensions raise an error."""
        # Invalid position (2D instead of 3D)
        with self.assertRaises((ValueError, RuntimeError)):
            cu_mg.CumotionWorldInterface(
                world_to_robot_base=(
                    wp.array([[1.0, 0.0]], dtype=wp.float32),  # Only 2 elements
                    wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32),
                )
            )

    def test_invalid_robot_base_quaternion_dimensions(self) -> None:
        """Test that invalid robot base quaternion dimensions raise an error."""
        # Invalid quaternion (3 elements instead of 4)
        with self.assertRaises((ValueError, RuntimeError)):
            cu_mg.CumotionWorldInterface(
                world_to_robot_base=(
                    wp.array([[1.0, 0.0, 0.0]], dtype=wp.float32),
                    wp.array([[1.0, 0.0, 0.0]], dtype=wp.float32),  # Only 3 elements
                )
            )

    def test_mesh_points_with_wrong_dimensions(self) -> None:
        """Test that mesh points with wrong number of coordinates raise an error."""
        world_interface = cu_mg.CumotionWorldInterface()

        # Points with only 2 coordinates instead of 3
        points = [wp.array([[0.0, 0.0], [1.0, 0.0], [0.5, 1.0]], dtype=wp.float32)]
        face_vertex_indices = [wp.array([[0, 1, 2]], dtype=wp.int32)]

        with self.assertRaises(ValueError):
            world_interface.add_triangulated_meshes(
                prim_paths=["/World/Mesh"],
                points=points,
                face_vertex_indices=face_vertex_indices,
                scales=wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32),
                safety_tolerances=wp.array([[0.01]], dtype=wp.float32),
                poses=(
                    wp.array([[0.0, 0.0, 0.5]], dtype=wp.float32),
                    wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32),
                ),
                enabled_array=wp.array([True], dtype=bool),
            )

    # ============================================================================
    # device dispatch
    # ============================================================================

    def _add_three_spheres(self, world_interface: "cu_mg.CumotionWorldInterface") -> list[str]:
        """Register three spheres on ``world_interface`` and return their prim paths.

        Args:
            world_interface: cuMotion world interface to register obstacles on.

        Returns:
            Prim paths for the registered spheres.
        """
        prim_paths = ["/World/Sphere0", "/World/Sphere1", "/World/Sphere2"]
        positions = wp.array([[0.5, 0.0, 0.5], [0.0, 0.5, 0.6], [-0.3, 0.2, 0.4]], dtype=wp.float32)
        quaternions = wp.array(
            [
                [0.0, 0.0, 0.0, 1.0],
                [0.0, 0.0, np.sin(np.pi / 6), np.cos(np.pi / 6)],
                [0.0, np.sin(np.pi / 4), 0.0, np.cos(np.pi / 4)],
            ],
            dtype=wp.float32,
        )
        world_interface.add_spheres(
            prim_paths=prim_paths,
            radii=wp.array([[0.1], [0.05], [0.08]], dtype=wp.float32),
            scales=wp.array([[1.0, 1.0, 1.0]] * 3, dtype=wp.float32),
            safety_tolerances=wp.array([[0.0]] * 3, dtype=wp.float32),
            poses=(positions, quaternions),
            enabled_array=wp.array([True, True, True], dtype=bool),
        )
        return prim_paths

    def test_device_explicit_cpu_runs_through_update(self) -> None:
        """``device='cpu'`` exercises the NumPy path end-to-end without raising."""
        world_interface = cu_mg.CumotionWorldInterface(device="cpu")
        prim_paths = self._add_three_spheres(world_interface)

        # Drive the full hot path so the CPU dispatch branch runs.
        world_interface.update_obstacle_transforms(
            prim_paths=prim_paths,
            poses=(
                wp.array([[0.6, 0.0, 0.5], [0.1, 0.5, 0.6], [-0.2, 0.2, 0.4]], dtype=wp.float32),
                wp.array([[0.0, 0.0, 0.0, 1.0]] * 3, dtype=wp.float32),
            ),
        )

        # State arrays should reflect the new world-to-object positions.
        for prim_path, expected in zip(prim_paths, [[0.6, 0.0, 0.5], [0.1, 0.5, 0.6], [-0.2, 0.2, 0.4]], strict=True):
            idx = world_interface._prim_path_to_collision_data[prim_path].transform_world_to_object_index
            self.assertTrue(np.allclose(world_interface._position_world_to_objects[idx, :], expected, atol=1e-5))

    def test_device_explicit_cuda_runs_through_update(self) -> None:
        """``device='cuda'`` exercises the Warp kernel path end-to-end."""
        if not wp.is_cuda_available():
            self.skipTest("CUDA device not available")

        world_interface = cu_mg.CumotionWorldInterface(device="cuda")
        prim_paths = self._add_three_spheres(world_interface)

        world_interface.update_obstacle_transforms(
            prim_paths=prim_paths,
            poses=(
                wp.array([[0.6, 0.0, 0.5], [0.1, 0.5, 0.6], [-0.2, 0.2, 0.4]], dtype=wp.float32),
                wp.array([[0.0, 0.0, 0.0, 1.0]] * 3, dtype=wp.float32),
            ),
        )

        for prim_path, expected in zip(prim_paths, [[0.6, 0.0, 0.5], [0.1, 0.5, 0.6], [-0.2, 0.2, 0.4]], strict=True):
            idx = world_interface._prim_path_to_collision_data[prim_path].transform_world_to_object_index
            self.assertTrue(np.allclose(world_interface._position_world_to_objects[idx, :], expected, atol=1e-5))

    def _check_debug_visualization(self, device: str) -> None:
        """Verify visualizer callbacks for geometry, world poses, and enabled state.

        Args:
            device: Device used to compute collider transforms.
        """
        visualizer = create_autospec(cu_mg.CumotionDebugVisualizer, instance=True, spec_set=True)
        debug_paths = [f"/Debug/Sphere{i}" for i in range(3)]
        visualizer.create_sphere.side_effect = debug_paths
        world_interface = cu_mg.CumotionWorldInterface(
            device=device,
            debug_visualizer=visualizer,
            world_to_robot_base=(
                wp.array([1.0, 2.0, 3.0], dtype=wp.float32, device=device),
                wp.array([0.0, 0.0, np.sqrt(0.5), np.sqrt(0.5)], dtype=wp.float32, device=device),
            ),
        )
        prim_paths = self._add_three_spheres(world_interface)
        self.assertEqual(visualizer.create_sphere.call_count, 3)
        for invocation, prim_path, radius in zip(
            visualizer.create_sphere.call_args_list, prim_paths, [0.1, 0.05, 0.08], strict=True
        ):
            self.assertEqual(invocation.kwargs["source_prim_path"], prim_path)
            self.assertEqual(invocation.kwargs["geometry_index"], 0)
            self.assertAlmostEqual(invocation.kwargs["radius"], radius)
            self.assertTrue(invocation.kwargs["enabled"])

        # Reorder a subset so callbacks must preserve both selection and ordering.
        selected_prims = [prim_paths[2], prim_paths[0]]
        selected_debug_paths = [debug_paths[2], debug_paths[0]]
        positions = np.array([[-0.2, 0.2, 0.4], [0.6, 0.0, 0.5]], dtype=np.float32)
        orientations = np.array([[0.0, 0.0, 0.0, 1.0], [np.sqrt(0.5), 0.0, 0.0, np.sqrt(0.5)]], dtype=np.float32)
        visualizer.update_poses.reset_mock()
        world_interface.update_obstacle_transforms(
            prim_paths=selected_prims,
            poses=(wp.array(positions, device=device), wp.array(orientations, device=device)),
        )
        visualizer.update_poses.assert_called_once()
        pose_update = visualizer.update_poses.call_args.kwargs
        self.assertEqual(pose_update["paths"], selected_debug_paths)
        np.testing.assert_allclose(pose_update["positions"], positions, atol=1e-5)
        np.testing.assert_allclose(pose_update["orientations"], orientations, atol=1e-5)

        for enabled in (False, True):
            visualizer.set_enabled.reset_mock()
            world_interface.update_obstacle_enables(
                prim_paths=selected_prims,
                enabled_array=wp.array([enabled, enabled], dtype=bool, device=device),
            )
            self.assertEqual(
                visualizer.set_enabled.call_args_list, [call(path, enabled) for path in selected_debug_paths]
            )

    def test_device_cpu_with_debug_visualization(self) -> None:
        """The CPU backend forwards collision geometry and world poses to the visualizer."""
        self._check_debug_visualization("cpu")

    def test_device_cuda_with_debug_visualization(self) -> None:
        """The CUDA backend forwards collision geometry and world poses to the visualizer."""
        if not wp.is_cuda_available():
            self.skipTest("CUDA device not available")
        self._check_debug_visualization("cuda")

    def test_device_none_resolves_to_warp_default(self) -> None:
        """``device=None`` (the default) resolves to ``wp.get_device()``."""
        world_interface = cu_mg.CumotionWorldInterface()
        self.assertEqual(world_interface._device, wp.get_device())

    def test_device_invalid_value_raises(self) -> None:
        """Strings that warp can't resolve to a Device are rejected at construction."""
        for bad in ("auto", "gpu", "", "CPU"):
            with self.assertRaises(ValueError):
                cu_mg.CumotionWorldInterface(device=bad)  # type: ignore[arg-type]

    def test_cpu_and_cuda_produce_same_obstacle_pose_state(self) -> None:
        """Both backends must agree on the per-obstacle world-frame state they store."""
        if not wp.is_cuda_available():
            self.skipTest("CUDA device not available")

        new_positions = wp.array([[0.6, 0.0, 0.5], [0.1, 0.5, 0.6], [-0.2, 0.2, 0.4]], dtype=wp.float32)
        new_quaternions = wp.array(
            [
                [0.0, 0.0, 0.0, 1.0],
                [0.0, np.sin(np.pi / 8), 0.0, np.cos(np.pi / 8)],
                [np.sin(np.pi / 5), 0.0, 0.0, np.cos(np.pi / 5)],
            ],
            dtype=wp.float32,
        )

        cpu_iface = cu_mg.CumotionWorldInterface(device="cpu")
        gpu_iface = cu_mg.CumotionWorldInterface(device="cuda")
        cpu_paths = self._add_three_spheres(cpu_iface)
        gpu_paths = self._add_three_spheres(gpu_iface)

        cpu_iface.update_obstacle_transforms(prim_paths=cpu_paths, poses=(new_positions, new_quaternions))
        gpu_iface.update_obstacle_transforms(prim_paths=gpu_paths, poses=(new_positions, new_quaternions))

        self.assertTrue(
            np.allclose(cpu_iface._position_world_to_objects, gpu_iface._position_world_to_objects, atol=1e-5)
        )
        self.assertTrue(
            np.allclose(
                cpu_iface._quaternion_world_to_objects,
                gpu_iface._quaternion_world_to_objects,
                atol=1e-5,
            )
        )

    # ============================================================================
    # get_world_to_robot_base_transform: documented caching contract
    # ============================================================================

    def test_world_to_robot_base_transform_caches_until_invalidated(self) -> None:
        """``get_world_to_robot_base_transform`` returns the same wp.array tuple until the base moves."""
        world_interface = cu_mg.CumotionWorldInterface()
        first_pos, first_quat = world_interface.get_world_to_robot_base_transform()
        second_pos, second_quat = world_interface.get_world_to_robot_base_transform()
        self.assertIs(first_pos, second_pos)
        self.assertIs(first_quat, second_quat)

        # Updating the base pose must invalidate the cache.
        world_interface.update_world_to_robot_root_transforms(
            poses=(
                wp.array([[1.0, 0.0, 0.0]], dtype=wp.float32),
                wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32),
            )
        )
        third_pos, third_quat = world_interface.get_world_to_robot_base_transform()
        self.assertIsNot(third_pos, first_pos)
        self.assertIsNot(third_quat, first_quat)

    # ============================================================================
    # update_world_to_robot_root_transforms: CPU/CUDA smoke coverage
    # ============================================================================

    def test_root_transform_update_cpu_smoke(self) -> None:
        """The CPU branch of ``_update_world_to_robot_root_transforms`` runs end-to-end."""
        world_interface = cu_mg.CumotionWorldInterface(device="cpu")
        self._add_three_spheres(world_interface)

        # Identity, translated, rotated, and combined base poses should all succeed.
        sqrt2_2 = float(np.sqrt(2.0) / 2.0)
        for pos, quat in (
            ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]),
            ([1.0, 2.0, 0.0], [0.0, 0.0, 0.0, 1.0]),
            ([0.0, 0.0, 0.0], [0.0, 0.0, sqrt2_2, sqrt2_2]),
            ([0.5, -0.5, 0.25], [sqrt2_2, 0.0, 0.0, sqrt2_2]),
        ):
            world_interface.update_world_to_robot_root_transforms(
                poses=(
                    wp.array([pos], dtype=wp.float32),
                    wp.array([quat], dtype=wp.float32),
                )
            )

    def test_root_transform_update_cuda_smoke(self) -> None:
        """The CUDA branch of ``update_world_to_robot_root_transforms`` runs end-to-end."""
        if not wp.is_cuda_available():
            self.skipTest("CUDA device not available")

        world_interface = cu_mg.CumotionWorldInterface(device="cuda")
        self._add_three_spheres(world_interface)

        sqrt2_2 = float(np.sqrt(2.0) / 2.0)
        for pos, quat in (
            ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]),
            ([1.0, 2.0, 0.0], [0.0, 0.0, 0.0, 1.0]),
            ([0.0, 0.0, 0.0], [0.0, 0.0, sqrt2_2, sqrt2_2]),
            ([0.5, -0.5, 0.25], [sqrt2_2, 0.0, 0.0, sqrt2_2]),
        ):
            world_interface.update_world_to_robot_root_transforms(
                poses=(
                    wp.array([pos], dtype=wp.float32),
                    wp.array([quat], dtype=wp.float32),
                )
            )
