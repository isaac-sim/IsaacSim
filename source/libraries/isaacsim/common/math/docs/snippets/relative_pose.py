# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Express a tool pose relative to its robot."""

from __future__ import annotations

# [start-relative-pose]
from isaacsim.common.math import relative_pose

robot_position = [2.0, 0.0, 0.0]
tool_position = [2.5, 0.0, 0.0]
identity_xyzw = [0.0, 0.0, 0.0, 1.0]
tool_in_robot, tool_orientation = relative_pose(robot_position, identity_xyzw, tool_position, identity_xyzw)
print(tool_in_robot.numpy().tolist())  # [0.5, 0.0, 0.0]
# [end-relative-pose]

assert tool_in_robot.numpy().tolist() == [0.5, 0.0, 0.0]
assert tool_orientation.numpy().tolist() == identity_xyzw
