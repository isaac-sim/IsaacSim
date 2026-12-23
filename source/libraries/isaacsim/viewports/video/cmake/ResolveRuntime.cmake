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

# The 4.3 policy range enables CMP0207, which normalizes resolved paths before the
# Windows system DLL filter below matches them.
cmake_minimum_required(VERSION 3.26...4.3)

# Inspect only the CPU codec and native WebRTC transport binaries selected by the caller. DIRECTORY is the pinned
# prefix's runtime library directory; only dependencies resolved under PREFIX are packaged.
file(GET_RUNTIME_DEPENDENCIES
    LIBRARIES ${BINARIES}
    DIRECTORIES "${DIRECTORY}"
    RESOLVED_DEPENDENCIES_VAR resolved
    UNRESOLVED_DEPENDENCIES_VAR unresolved
    PRE_EXCLUDE_REGEXES "^api-ms-" "^ext-ms-"
    POST_EXCLUDE_REGEXES "^[A-Za-z]:/([Ww][Ii][Nn][Dd][Oo][Ww][Ss])/"
)
if(unresolved)
    message(FATAL_ERROR "Native video has unresolved runtime dependencies: ${unresolved}")
endif()
set(payloads)
foreach(path IN LISTS resolved)
    cmake_path(IS_PREFIX PREFIX "${path}" NORMALIZE pinned)
    if(pinned)
        cmake_path(NORMAL_PATH path)
        list(APPEND payloads "${path}")
    endif()
endforeach()
file(WRITE "${OUTPUT}" "${payloads}")
