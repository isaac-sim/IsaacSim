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

"""Verify scene queries used to discover motion-generation obstacles.

The tests cover box and plane intersection checks, rotated plane bounds,
physics rigid-body versus collision API filtering, motion-generation collision
API filtering, prototype filtering, include/exclude path filters, and invalid
AABB input handling.
"""

# Import extension python module we are testing with absolute import path, as if we are an external user (i.e. a different extension)
import numpy as np
import warp as wp
from isaacsim.client.prims.physics import ColliderBody
from isaacsim.client.prims.shapes import Cube, Plane, Sphere
from isaacsim.robot_motion.motion_generation import SceneQuery, TrackableApi
from pxr import Usd, UsdGeom, UsdPhysics

from .stage_fixture import StandaloneStageTestCase


class TestSceneQuery(StandaloneStageTestCase):
    """Test scene query operations for detecting prims in the USD stage."""

    def _add_robot_references(self, robot_paths: list[str]) -> None:
        self._robot_asset = Usd.Stage.CreateInMemory()
        robot_prim = UsdGeom.Xform.Define(self._robot_asset, "/Robot").GetPrim()
        robot_prim.AddAppliedSchema("IsaacRobotAPI")
        collider_prim = UsdGeom.Cube.Define(self._robot_asset, "/Robot/Collider").GetPrim()
        UsdPhysics.CollisionAPI.Apply(collider_prim)
        self._robot_asset.SetDefaultPrim(robot_prim)

        for robot_path in robot_paths:
            robot_prim = self.stage.DefinePrim(robot_path, "Xform")
            robot_prim.GetReferences().AddReference(self._robot_asset.GetRootLayer().identifier)

    def test_scene_query_with_box_prim(self) -> None:
        """Test scene query detection of a box prim with collision API."""
        # Add a Cube to the scene:
        cube_path = "/World/Cube"
        cube = self.define_shape(
            Cube,
            paths=cube_path,
            sizes=1.0,
            positions=[0.0, 0.0, 0.0],
        )

        # define a collision API for this prim:
        ColliderBody.apply(self._local_context, paths=cube_path)
        scene_query = SceneQuery(self._local_context)

        # the cube should show up in a large box:
        prim_list = scene_query.get_prims_in_aabb(
            search_box_origin=[0.0, 0.0, 0.0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[1.0, 1.0, 1.0],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )
        self.assertTrue(cube_path in prim_list)

        # The cube should not show up if the search box is far away:
        prim_list = scene_query.get_prims_in_aabb(
            search_box_origin=[3.0, 0.0, 0.0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[1.0, 1.0, 1.0],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )
        self.assertTrue(cube_path not in prim_list)

        # if the the cube is far away then it does not show up:
        cube.set_world_poses(rotation_format="wxyz", positions=[2.1, 0.0, 0.0])

        prim_list = scene_query.get_prims_in_aabb(
            search_box_origin=[0.0, 0.0, 0.0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[1.0, 1.0, 1.0],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )
        self.assertTrue(cube_path not in prim_list)

        # if the the cube is far away then it does not show up:
        cube.set_world_poses(rotation_format="wxyz", positions=[0.0, 2.1, 0.0])

        prim_list = scene_query.get_prims_in_aabb(
            search_box_origin=[0.0, 0.0, 0.0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[1.0, 1.0, 1.0],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )
        self.assertTrue(cube_path not in prim_list)

        # if the the cube is far away then it does not show up:
        cube.set_world_poses(rotation_format="wxyz", positions=[0.0, 0.0, -2.1])

        prim_list = scene_query.get_prims_in_aabb(
            search_box_origin=[0.0, 0.0, 0.0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[1.0, 1.0, 1.0],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )
        self.assertTrue(cube_path not in prim_list)

        # a very very small box should be included:
        cube.set_world_poses(rotation_format="wxyz", positions=[0.0, 0.0, 0.0])
        cube.set_sizes(0.0001)

        prim_list = scene_query.get_prims_in_aabb(
            search_box_origin=[0.0, 0.0, 0.0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[1.0, 1.0, 1.0],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )
        self.assertTrue(cube_path in prim_list)

        # a very very large box should be included:
        cube.set_world_poses(rotation_format="wxyz", positions=[0.0, 0.0, 0.0])
        cube.set_sizes(10000.0)

        prim_list = scene_query.get_prims_in_aabb(
            search_box_origin=[0.0, 0.0, 0.0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[1.0, 1.0, 1.0],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )
        self.assertTrue(cube_path in prim_list)

    def test_scene_query_filters_prototype_prims(self) -> None:
        """Test scene query filtering of collision prims in USD prototypes."""
        source_path = "/World/PrototypeSource"
        source_cube_path = f"{source_path}/Cube"
        instance_path = "/World/Instance"
        instance_cube_path = f"{instance_path}/Cube"

        # Add a cube with the collision API to use as the instance source:
        stage = self.stage
        stage.DefinePrim(source_path, "Xform")
        self.define_shape(Cube, paths=source_cube_path, sizes=1.0)
        ColliderBody.apply(self._local_context, paths=source_cube_path)

        # Add an instanceable internal reference so USD generates a prototype:
        instance_prim = stage.DefinePrim(instance_path, "Xform")
        instance_prim.GetReferences().AddInternalReference(source_path)
        instance_prim.SetInstanceable(True)

        # Confirm that the generated prototype contains the collision prim:
        prototypes = stage.GetPrototypes()
        self.assertGreater(len(prototypes), 0)
        self.assertTrue(
            any(
                prim.IsInPrototype() and str(TrackableApi.PHYSICS_COLLISION) in prim.GetAppliedSchemas()
                for prototype in prototypes
                for prim in prototype.GetAllChildren()
            )
        )

        # Search for collision prims in a box containing the source and instance:
        collision_prims = SceneQuery(self._local_context).get_prims_in_aabb(
            search_box_origin=[0.0, 0.0, 0.0],
            search_box_minimum=[-1.0, -1.0, -1.0],
            search_box_maximum=[1.0, 1.0, 1.0],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )

        # The visible instance should be returned, but internal prototype paths should not:
        self.assertIn(instance_cube_path, collision_prims)
        self.assertFalse(any(path.startswith("/__Prototype") for path in collision_prims))

    def test_scene_query_with_unrotated_plane_prim(self) -> None:
        """Test scene query detection of an unrotated plane prim."""
        # Add a Plane to the scene:
        plane_path = "/World/Plane"
        plane = self.define_shape(Plane, paths=plane_path, axes="Z")

        # define a collision API for this prim:
        ColliderBody.apply(self._local_context, paths=plane_path)
        scene_query = SceneQuery(self._local_context)

        # the plane should be in a search box which goes into the negative-z:
        prim_list = scene_query.get_prims_in_aabb(
            search_box_origin=[0.0, 0.0, 0.0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[1.0, 1.0, 1.0],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )
        self.assertTrue(plane_path in prim_list)

        # the plane should not be in a search box which is entirely positive:
        prim_list = scene_query.get_prims_in_aabb(
            search_box_origin=[0.0, 0.0, 0.0],
            search_box_minimum=[0.5, 0.5, 0.5],
            search_box_maximum=[1.0, 1.0, 1.0],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )
        self.assertTrue(plane_path not in prim_list)

        # the plane should intersect if I raise it in z, until it goes above the box:
        plane.set_world_poses(rotation_format="wxyz", positions=[0.0, 0.0, 0.5])
        prim_list = scene_query.get_prims_in_aabb(
            search_box_origin=[0.0, 0.0, 0.0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[1.0, 1.0, 1.0],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )
        self.assertTrue(plane_path in prim_list)

        plane.set_world_poses(rotation_format="wxyz", positions=[0.0, 0.0, 1.0001])
        prim_list = scene_query.get_prims_in_aabb(
            search_box_origin=[0.0, 0.0, 0.0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[1.0, 1.0, 1.0],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )
        self.assertTrue(plane_path not in prim_list)

        # Now, set the axis to "X".
        plane.set_axes("X")
        # No matter how high in Z, we still intersect the box:
        plane.set_world_poses(rotation_format="wxyz", positions=[0.0, 0.0, 10000.0])
        prim_list = scene_query.get_prims_in_aabb(
            search_box_origin=[0.0, 0.0, 0.0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[1.0, 1.0, 1.0],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )
        self.assertTrue(plane_path in prim_list)

        # Moving the plane in X, we do not intersect:
        plane.set_world_poses(rotation_format="wxyz", positions=[-1.0001, 0.0, 0.0])
        prim_list = scene_query.get_prims_in_aabb(
            search_box_origin=[0.0, 0.0, 0.0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[1.0, 1.0, 1.0],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )
        self.assertTrue(plane_path not in prim_list)

        # Moving the search box over, we do intersect again:
        plane.set_world_poses(rotation_format="wxyz", positions=[-1.0001, 0.0, 0.0])
        prim_list = scene_query.get_prims_in_aabb(
            search_box_origin=[-0.5, 0.0, 0.0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[1.0, 1.0, 1.0],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )
        self.assertTrue(plane_path in prim_list)

        # Now, set the axis to "Y".
        plane.set_axes("Y")
        # No matter how high in Z, we still intersect the box:
        plane.set_world_poses(rotation_format="wxyz", positions=[0.0, 0.0, 10000.0])
        prim_list = scene_query.get_prims_in_aabb(
            search_box_origin=[0.0, 0.0, 0.0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[1.0, 1.0, 1.0],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )
        self.assertTrue(plane_path in prim_list)

        # Moving the plane in Y, we do not intersect:
        plane.set_world_poses(rotation_format="wxyz", positions=[0, -1.0001, 0.0])
        prim_list = scene_query.get_prims_in_aabb(
            search_box_origin=[0.0, 0.0, 0.0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[1.0, 1.0, 1.0],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )
        self.assertTrue(plane_path not in prim_list)

        # Moving the search box over, we do intersect again:
        plane.set_world_poses(rotation_format="wxyz", positions=[-1.0001, 0.0, 0.0])
        prim_list = scene_query.get_prims_in_aabb(
            search_box_origin=[0.0, -0.5, 0.0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[1.0, 1.0, 1.0],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )
        self.assertTrue(plane_path in prim_list)

    def test_scene_query_with_rotated_plane_prim(self) -> None:
        """Test scene query detection of a rotated plane prim."""
        # Add a Plane to the scene:
        plane_path = "/World/Plane"
        plane = self.define_shape(Plane, paths=plane_path, axes="Z")

        # define a collision API for this prim:
        ColliderBody.apply(self._local_context, paths=plane_path)
        scene_query = SceneQuery(self._local_context)

        # rotate the plane by -45 degrees about the X-axis. This is a position
        # where we should NOT hit the search box.
        angle = -np.pi / 4
        w = np.cos(angle / 2)
        xyz = np.array([1.0, 0.0, 0.0]) * np.sin(angle / 2)

        plane.set_world_poses(rotation_format="wxyz", positions=[0.0, -1.01, -1.01], orientations=[w, *xyz])

        # we should not hit the search box in this case:
        prim_list = scene_query.get_prims_in_aabb(
            search_box_origin=[0.0, 0.0, 0.0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[1.0, 1.0, 1.0],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )
        self.assertTrue(plane_path not in prim_list)

        # if we set the rotation to 45 degrees, we should intersect the search box:
        angle = np.pi / 4
        w = np.cos(angle / 2)
        xyz = np.array([1.0, 0.0, 0.0]) * np.sin(angle / 2)

        plane.set_world_poses(rotation_format="wxyz", positions=[0.0, -1.01, -1.01], orientations=[w, *xyz])

        # we should not hit the search box in this case:
        prim_list = scene_query.get_prims_in_aabb(
            search_box_origin=[0.0, 0.0, 0.0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[1.0, 1.0, 1.0],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )
        self.assertTrue(plane_path in prim_list)

        # If we set the axis to "Y" and then rotate -45, we SHOULD intersect the search box.
        angle = -np.pi / 4
        w = np.cos(angle / 2)
        xyz = np.array([1.0, 0.0, 0.0]) * np.sin(angle / 2)

        plane.set_world_poses(rotation_format="wxyz", positions=[0.0, -1.01, -1.01], orientations=[w, *xyz])
        plane.set_axes("Y")

        # we should not hit the search box in this case:
        prim_list = scene_query.get_prims_in_aabb(
            search_box_origin=[0.0, 0.0, 0.0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[1.0, 1.0, 1.0],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )
        self.assertTrue(plane_path in prim_list)

    def test_different_searchable_apis(self) -> None:
        """Test scene query with different searchable API types."""
        # Add a dynamic cube, and a collision cube:
        dynamic_cube_path = "/World/DynamicCube"
        collision_cube_path = "/World/CollisionCube"
        self.define_shape(
            Cube,
            paths=dynamic_cube_path,
            sizes=2.0,
        )

        self.define_shape(
            Cube,
            paths=collision_cube_path,
            sizes=1.0,
        )

        ColliderBody.apply(self._local_context, paths=collision_cube_path)
        UsdPhysics.RigidBodyAPI.Apply(self.stage.GetPrimAtPath(dynamic_cube_path))

        scene_query = SceneQuery(self._local_context)
        dynamic_prims = scene_query.get_prims_in_aabb(
            search_box_origin=[0, 0, 0],
            search_box_minimum=[-1] * 3,
            search_box_maximum=[1] * 3,
            tracked_api=TrackableApi.PHYSICS_RIGID_BODY,
        )

        collision_prims = scene_query.get_prims_in_aabb(
            search_box_origin=[0, 0, 0],
            search_box_minimum=[-1] * 3,
            search_box_maximum=[1] * 3,
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )

        self.assertTrue(dynamic_cube_path in dynamic_prims)
        self.assertTrue(dynamic_cube_path not in collision_prims)
        self.assertTrue(collision_cube_path not in dynamic_prims)
        self.assertTrue(collision_cube_path in collision_prims)

        # Test that invalid API will raise an error
        from enum import Enum

        class MyForcedApi(Enum):
            MOTION_PLANNING_COLLISION = "not_real"

        self.assertRaises(
            ValueError,
            scene_query.get_prims_in_aabb,
            search_box_origin=[0, 0, 0],
            search_box_minimum=[-1] * 3,
            search_box_maximum=[1] * 3,
            tracked_api=MyForcedApi.MOTION_PLANNING_COLLISION,
        )

    def test_motion_generation_collision_api(self) -> None:
        """Test scene query with the motion generation collision API."""
        # Test the new motion generation collision API
        motion_planning_cube_path = "/World/MotionPlanningCube"
        self.define_shape(
            Cube,
            paths=motion_planning_cube_path,
            sizes=1.0,
        )

        # Apply the motion planning API to the cube
        from isaacsim.robot_motion.schema import apply_motion_planning_api

        prim = self.stage.GetPrimAtPath(motion_planning_cube_path)
        apply_motion_planning_api(prim, enabled=True)

        scene_query = SceneQuery(self._local_context)
        motion_planning_prims = scene_query.get_prims_in_aabb(
            search_box_origin=[0, 0, 0],
            search_box_minimum=[-1] * 3,
            search_box_maximum=[1] * 3,
            tracked_api=TrackableApi.MOTION_GENERATION_COLLISION,
        )

        self.assertTrue(motion_planning_cube_path in motion_planning_prims)

        # Test that physics collision prims are not found with motion generation API
        physics_cube_path = "/World/PhysicsCube"
        self.define_shape(
            Cube,
            paths=physics_cube_path,
            sizes=1.0,
        )
        ColliderBody.apply(self._local_context, paths=physics_cube_path)

        motion_planning_prims = scene_query.get_prims_in_aabb(
            search_box_origin=[0, 0, 0],
            search_box_minimum=[-1] * 3,
            search_box_maximum=[1] * 3,
            tracked_api=TrackableApi.MOTION_GENERATION_COLLISION,
        )

        self.assertTrue(motion_planning_cube_path in motion_planning_prims)
        self.assertTrue(physics_cube_path not in motion_planning_prims)

        # Test that motion planning prims are not found with physics collision API
        physics_prims = scene_query.get_prims_in_aabb(
            search_box_origin=[0, 0, 0],
            search_box_minimum=[-1] * 3,
            search_box_maximum=[1] * 3,
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )

        self.assertTrue(physics_cube_path in physics_prims)
        self.assertTrue(motion_planning_cube_path not in physics_prims)

    def test_search_bounds(self) -> None:
        """Test scene query with various search box bounds and positions."""
        scene_query = SceneQuery(self._local_context)

        # box is not well formed:
        self.assertRaises(
            ValueError,
            scene_query.get_prims_in_aabb,
            search_box_origin=[0, 0, 0],
            search_box_minimum=[1] * 3,
            search_box_maximum=[1] * 3,
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )

        # box is not well formed:
        self.assertRaises(
            ValueError,
            scene_query.get_prims_in_aabb,
            search_box_origin=[0, 0, 0],
            search_box_minimum=[1] * 3,
            search_box_maximum=[-1] * 3,
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )

        # box is not well formed:
        self.assertRaises(
            ValueError,
            scene_query.get_prims_in_aabb,
            search_box_origin=[0, 0, 0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[1, 1, -1],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )

        # box is not well formed:
        self.assertRaises(
            ValueError,
            scene_query.get_prims_in_aabb,
            search_box_origin=[0, 0, 0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[1, -1, 1],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )

        # box is not well formed:
        self.assertRaises(
            ValueError,
            scene_query.get_prims_in_aabb,
            search_box_origin=[0, 0, 0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[-1, 1, 1],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )

        # box is not well formed:
        self.assertRaises(
            ValueError,
            scene_query.get_prims_in_aabb,
            search_box_origin=[0, 0, 0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[[1, 1, 1], [1, 1, 1]],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )

        # box is not well formed:
        self.assertRaises(
            ValueError,
            scene_query.get_prims_in_aabb,
            search_box_origin=[0, 0, 0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[1, 1, 1, 1],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )

        # box is not well formed:
        self.assertRaises(
            ValueError,
            scene_query.get_prims_in_aabb,
            search_box_origin=[0, 0, 0, 0],
            search_box_minimum=[-1, -1, -1],
            search_box_maximum=[1, 1, 1, 1],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )

        # box is not well formed:
        self.assertRaises(
            ValueError,
            scene_query.get_prims_in_aabb,
            search_box_origin=[0, 0],
            search_box_minimum=[-1, -1],
            search_box_maximum=[1, 1],
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )

        # we can search with Numpy arrays:
        cube_path = "/Cube"
        self.define_shape(Cube, paths=cube_path)
        ColliderBody.apply(self._local_context, paths=cube_path)
        prim_list = scene_query.get_prims_in_aabb(
            search_box_origin=np.array([0, 0, 0]),
            search_box_minimum=np.array([-1, -1, -1]),
            search_box_maximum=np.array([1, 1, 1]),
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )
        self.assertTrue(cube_path in prim_list)

        # we can search with warp arrays:
        prim_list = scene_query.get_prims_in_aabb(
            search_box_origin=wp.array([0, 0, 0], dtype=wp.float32),
            search_box_minimum=wp.array([-1, -1, -1], dtype=wp.float32),
            search_box_maximum=wp.array([1, 1, 1], dtype=wp.float32),
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )
        self.assertTrue(cube_path in prim_list)

        # we cannot search will ill-formed numpy arrays:
        self.assertRaises(
            ValueError,
            scene_query.get_prims_in_aabb,
            search_box_origin=np.array([0, 0, 0, 0]),
            search_box_minimum=np.array([-1, -1, -1]),
            search_box_maximum=np.array([1, 1, 1, 1]),
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )

        # we cannot search with ill-formed warp arrays:
        self.assertRaises(
            ValueError,
            scene_query.get_prims_in_aabb,
            search_box_origin=wp.array([0, 0], dtype=wp.float32),
            search_box_minimum=wp.array([-1, -1], dtype=wp.float32),
            search_box_maximum=wp.array([1, 1], dtype=wp.float32),
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )

    def test_robot_search(self) -> None:
        """Test scene query for finding robots in the stage."""
        expected_robot_paths = [f"/World/Robot{i}" for i in range(10)]
        self._add_robot_references(expected_robot_paths)

        robot_paths = SceneQuery(self._local_context).get_robots_in_stage()

        self.assertCountEqual(robot_paths, expected_robot_paths)

    def test_robot_prim_tracking(self) -> None:
        """Test scene query with robot prim exclusion for collision detection."""
        controlled_robot_path = "/World/ControlledRobot"
        other_robot_path = "/World/OtherRobot"
        self._add_robot_references([controlled_robot_path, other_robot_path])

        collision_prims = SceneQuery(self._local_context).get_prims_in_aabb(
            search_box_origin=[0] * 3,
            search_box_minimum=[-100] * 3,
            search_box_maximum=[100] * 3,
            tracked_api=TrackableApi.PHYSICS_COLLISION,
            exclude_prim_paths=[controlled_robot_path],
        )

        self.assertEqual(collision_prims, [f"{other_robot_path}/Collider"])

    def test_include_exclude_paths(self) -> None:
        """Test scene query include and exclude path filtering."""
        cube_paths = ["/World/Group1/Cube", "/World/Group2/Cube", "/World/Group3/Cube"]
        sphere_paths = ["/World/Group1/Sphere", "/World/Group2/Sphere", "/World/Group3/Sphere"]

        self.define_shape(Cube, paths=cube_paths, sizes=5.0)
        ColliderBody.apply(self._local_context, paths=cube_paths)

        self.define_shape(Sphere, paths=sphere_paths, radii=5.0)
        ColliderBody.apply(self._local_context, paths=sphere_paths)

        scene_query = SceneQuery(self._local_context)

        # If there are no inclusions/exclusions, then everything is there:
        collision_prims = scene_query.get_prims_in_aabb(
            search_box_origin=[0] * 3,
            search_box_minimum=[-100] * 3,
            search_box_maximum=[100] * 3,
            tracked_api=TrackableApi.PHYSICS_COLLISION,
        )
        self.assertTrue({*cube_paths, *sphere_paths} == set(collision_prims))

        # If I exlclude a group, it is not there:
        collision_prims = scene_query.get_prims_in_aabb(
            search_box_origin=[0] * 3,
            search_box_minimum=[-100] * 3,
            search_box_maximum=[100] * 3,
            tracked_api=TrackableApi.PHYSICS_COLLISION,
            exclude_prim_paths=["/World/Group1"],
        )
        self.assertTrue(
            {"/World/Group2/Cube", "/World/Group2/Sphere", "/World/Group3/Cube", "/World/Group3/Sphere"}
            == set(collision_prims)
        )

        # If I exlclude a single group, it is not there:
        collision_prims = scene_query.get_prims_in_aabb(
            search_box_origin=[0] * 3,
            search_box_minimum=[-100] * 3,
            search_box_maximum=[100] * 3,
            tracked_api=TrackableApi.PHYSICS_COLLISION,
            exclude_prim_paths="/World/Group1",
        )
        self.assertTrue(
            {"/World/Group2/Cube", "/World/Group2/Sphere", "/World/Group3/Cube", "/World/Group3/Sphere"}
            == set(collision_prims)
        )

        # If I exlclude a group, it is not there:
        collision_prims = scene_query.get_prims_in_aabb(
            search_box_origin=[0] * 3,
            search_box_minimum=[-100] * 3,
            search_box_maximum=[100] * 3,
            tracked_api=TrackableApi.PHYSICS_COLLISION,
            exclude_prim_paths=["/World/Group2"],
        )
        self.assertTrue(
            {"/World/Group1/Cube", "/World/Group1/Sphere", "/World/Group3/Cube", "/World/Group3/Sphere"}
            == set(collision_prims)
        )

        # If I include and then exclude the same group, the result is empty:
        collision_prims = scene_query.get_prims_in_aabb(
            search_box_origin=[0] * 3,
            search_box_minimum=[-100] * 3,
            search_box_maximum=[100] * 3,
            tracked_api=TrackableApi.PHYSICS_COLLISION,
            exclude_prim_paths=["/World/Group2"],
            include_prim_paths=["/World/Group2"],
        )
        self.assertTrue(len(collision_prims) == 0)

        # When I include a specific group, it is the only one there:
        collision_prims = scene_query.get_prims_in_aabb(
            search_box_origin=[0] * 3,
            search_box_minimum=[-100] * 3,
            search_box_maximum=[100] * 3,
            tracked_api=TrackableApi.PHYSICS_COLLISION,
            include_prim_paths=["/World/Group2"],
        )
        self.assertTrue(
            {
                "/World/Group2/Cube",
                "/World/Group2/Sphere",
            }
            == set(collision_prims)
        )

        # When I include a single group, it is the only one there:
        collision_prims = scene_query.get_prims_in_aabb(
            search_box_origin=[0] * 3,
            search_box_minimum=[-100] * 3,
            search_box_maximum=[100] * 3,
            tracked_api=TrackableApi.PHYSICS_COLLISION,
            include_prim_paths="/World/Group2",
        )
        self.assertTrue(
            {
                "/World/Group2/Cube",
                "/World/Group2/Sphere",
            }
            == set(collision_prims)
        )

    def test_include_exclude_invalid_paths(self) -> None:
        """Test scene query behavior with invalid include and exclude paths."""
        cube_paths = ["/World/Group1/Cube", "/World/Group2/Cube"]
        self.define_shape(Cube, paths=cube_paths, sizes=5.0)
        ColliderBody.apply(self._local_context, paths=cube_paths)

        scene_query = SceneQuery(self._local_context)

        # Including a missing prim path should return no results.
        collision_prims = scene_query.get_prims_in_aabb(
            search_box_origin=[0] * 3,
            search_box_minimum=[-100] * 3,
            search_box_maximum=[100] * 3,
            tracked_api=TrackableApi.PHYSICS_COLLISION,
            include_prim_paths=["/World/DoesNotExist"],
        )
        self.assertTrue(len(collision_prims) == 0)

        # Excluding a missing prim path should not filter anything.
        collision_prims = scene_query.get_prims_in_aabb(
            search_box_origin=[0] * 3,
            search_box_minimum=[-100] * 3,
            search_box_maximum=[100] * 3,
            tracked_api=TrackableApi.PHYSICS_COLLISION,
            exclude_prim_paths=["/World/DoesNotExist"],
        )
        self.assertTrue(set(cube_paths) == set(collision_prims))
