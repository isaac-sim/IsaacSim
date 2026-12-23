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
    NAME isaacsim_common
    MODULES
        isaacsim.common.array
        isaacsim.common.cuda
        isaacsim.common.exceptions
        isaacsim.common.frames
        isaacsim.common.interfaces
        isaacsim.common.logging
        isaacsim.common.math
        isaacsim.common.ovstage
        isaacsim.common.profiling
        isaacsim.common.string
        isaacsim.common.system
)

add_subdirectory(system)
add_subdirectory(profiling)
add_subdirectory(exceptions)
add_subdirectory(cuda)
add_subdirectory(array)
add_subdirectory(interfaces)
add_subdirectory(frames)
add_subdirectory(logging)
add_subdirectory(math)
add_subdirectory(ovstage)
add_subdirectory(string)
