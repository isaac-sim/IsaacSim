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

isaacsim_add_group(
    NAME isaacsim_physics
    MODULES
        isaacsim.physics.registration
        isaacsim.physics.manager
)

foreach(dependency IN ITEMS common usd)
    isaacsim_add_group_dependency(GROUP isaacsim_physics DEPENDS_ON isaacsim_${dependency})
endforeach()

add_subdirectory(registration)
add_subdirectory(manager)
