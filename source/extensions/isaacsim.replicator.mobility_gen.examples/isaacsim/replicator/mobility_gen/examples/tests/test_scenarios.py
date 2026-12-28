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

"""Tests for the collision occupancy map of the autonomous MobilityGen scenarios.

The robot's ``occupancy_map_collision_radius`` is a distance in meters, so a robot whose center is closer
to an obstacle than that radius must count as colliding, whatever the cell size of the map.
"""

from types import SimpleNamespace

import numpy as np
import omni.kit.test
from isaacsim.replicator.experimental.mobility_gen import OccupancyMap, Point2d
from isaacsim.replicator.mobility_gen.examples.scenarios import RandomAccelerationScenario, RandomPathFollowingScenario

RESOLUTION = 0.05  # meters per cell
SIZE = 81  # cells per side: a 4.05 m x 4.05 m map
OBSTACLE_CENTER = 2.025  # world x and y of the center of the single occupied cell
COLLISION_RADIUS = 0.5  # meters


def _make_map() -> OccupancyMap:
    """Build a free map with a single occupied cell in the middle."""
    occupied = np.zeros((SIZE, SIZE), dtype=bool)
    occupied[SIZE // 2, SIZE // 2] = True
    return OccupancyMap.from_masks(
        freespace_mask=~occupied, occupied_mask=occupied, resolution=RESOLUTION, origin=(0.0, 0.0, 0.0)
    )


def _make_robot() -> SimpleNamespace:
    """Build a stand-in robot exposing the fields the scenario constructors read."""
    return SimpleNamespace(
        occupancy_map_radius=0.6,
        occupancy_map_collision_radius=COLLISION_RADIUS,
        random_action_grid_pose_sampler_grid_size=1.0,
    )


class TestScenarioCollisionOccupancyMap(omni.kit.test.AsyncTestCase):
    """Test the collision occupancy map built by the autonomous scenarios."""

    async def test_collision_radius_is_applied_in_meters(self) -> None:
        """Verify points inside the collision radius collide and points well outside it do not."""
        for scenario_type in (RandomAccelerationScenario, RandomPathFollowingScenario):
            scenario = scenario_type(_make_robot(), _make_map())
            collision_map = scenario.collision_occupancy_map
            for dx, dy in ((1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)):
                with self.subTest(scenario_type=scenario_type.__name__, direction=(dx, dy)):
                    # 0.3 m from the obstacle: closer than the 0.5 m collision radius.
                    near = Point2d(OBSTACLE_CENTER + 0.3 * dx, OBSTACLE_CENTER + 0.3 * dy)
                    self.assertFalse(collision_map.check_world_point_in_freespace(near))
                    # 1.0 m from the obstacle: clear of the collision radius.
                    far = Point2d(OBSTACLE_CENTER + 1.0 * dx, OBSTACLE_CENTER + 1.0 * dy)
                    self.assertTrue(collision_map.check_world_point_in_freespace(far))
