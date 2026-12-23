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

"""Mark scene prims for motion-planning collision checks."""

# [start-apply]
# Import the schema package first: importing it registers the schema with OpenUSD. A stage created or opened, or a
# Usd.SchemaRegistry queried, before the import does not know the schema, and HasAPI stays False on it.
from isaacsim.robot_motion.schema import (
    MOTION_PLANNING_API_NAME,
    MOTION_PLANNING_ENABLED_ATTR,
    apply_motion_planning_api,
)
from pxr import Usd

stage = Usd.Stage.CreateInMemory()
table = stage.DefinePrim("/World/Table", "Cube")
target = stage.DefinePrim("/World/Target", "Sphere")

# Motion planning checks collisions with the table, but not with the target the robot must reach.
apply_motion_planning_api(table)
apply_motion_planning_api(target, enabled=False)
# [end-apply]

assert table.HasAPI(MOTION_PLANNING_API_NAME)
assert table.GetAttribute(MOTION_PLANNING_ENABLED_ATTR).Get() is True
assert target.GetAttribute(MOTION_PLANNING_ENABLED_ATTR).Get() is False
