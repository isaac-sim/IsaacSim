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

"""Apply joint targets returned by a motion-generation controller."""


def apply_desired_joint_state(robot, desired):
    """Apply every joint target supplied by a controller result."""
    if desired is None or desired.joints is None:
        return
    joints = desired.joints
    if joints.positions is not None:
        robot.set_dof_position_targets(joints.positions, dof_indices=joints.position_indices)
    if joints.velocities is not None:
        robot.set_dof_velocity_targets(joints.velocities, dof_indices=joints.velocity_indices)
    if joints.efforts is not None:
        robot.set_dof_efforts(joints.efforts, dof_indices=joints.effort_indices)
