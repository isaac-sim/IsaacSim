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

# The pinned Pinocchio wheels used by Pink support Linux x86_64.
set(pink_modules)
if(LINUX AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64)$")
    list(APPEND pink_modules isaacsim.robot_motion.pink)
endif()

isaacsim_add_group(
    NAME isaacsim_robot_motion
    MODULES
        isaacsim.robot_motion.motion_generation
        isaacsim.robot_motion.policy
        isaacsim.robot_motion.controllers
        isaacsim.robot_motion.cumotion
        ${pink_modules}
)

isaacsim_add_group_dependency(
    GROUP isaacsim_robot_motion
    DEPENDS_ON isaacsim_common
)

isaacsim_add_group_dependency(
    GROUP isaacsim_robot_motion
    DEPENDS_ON isaacsim_client
)

isaacsim_add_group_dependency(
    GROUP isaacsim_robot_motion
    DEPENDS_ON isaacsim_usd
)

isaacsim_add_group_dependency(
    GROUP isaacsim_robot_motion
    DEPENDS_ON isaacsim_context
)

isaacsim_add_group_dependency(
    GROUP isaacsim_robot_motion
    DEPENDS_ON isaacsim_robot_motion_schema
)

add_subdirectory(motion_generation)
add_subdirectory(controllers)
add_subdirectory(cumotion)

add_subdirectory(policy)
if(pink_modules)
    add_subdirectory(pink)
endif()
