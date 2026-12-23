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

# Replaces DESTINATION with a copy of SOURCE without transient Python cache files. With
# -DEXCLUDE_GENERATED_SCHEMAS=ON the copy also leaves out generatedSchema.usda, which schema
# packages regenerate.

cmake_minimum_required(VERSION 3.26...4.3)

include("${CMAKE_CURRENT_LIST_DIR}/IsaacSimPackagingFilters.cmake")

if(NOT DEFINED SOURCE OR NOT IS_DIRECTORY "${SOURCE}")
    message(FATAL_ERROR "CopyRuntimeDirectory requires an existing SOURCE directory: ${SOURCE}")
endif()
if(NOT DEFINED DESTINATION OR DESTINATION STREQUAL "")
    message(FATAL_ERROR "CopyRuntimeDirectory requires DESTINATION")
endif()

set(exclude_arguments ${ISAACSIM_PACKAGING_EXCLUDE_ARGS})
if(EXCLUDE_GENERATED_SCHEMAS)
    list(APPEND exclude_arguments PATTERN "generatedSchema.usda" EXCLUDE)
endif()

file(REMOVE_RECURSE "${DESTINATION}")
file(MAKE_DIRECTORY "${DESTINATION}")
file(COPY "${SOURCE}/"
    DESTINATION "${DESTINATION}"
    ${exclude_arguments}
)
