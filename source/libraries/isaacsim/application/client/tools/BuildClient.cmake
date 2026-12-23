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

cmake_minimum_required(VERSION 3.26...4.3)

include("${CMAKE_CURRENT_LIST_DIR}/ApplicationNpm.cmake")
if(NOT CLIENT_REPO_ROOT)
    message(FATAL_ERROR "CLIENT_REPO_ROOT is required")
endif()
file(SHA256 "${CLIENT_REPO_ROOT}/package.json" package_hash)
file(SHA256 "${CLIENT_REPO_ROOT}/package-lock.json" lock_hash)
set(dependency_hash "${package_hash}:${lock_hash}")
set(dependency_stamp "${CLIENT_REPO_ROOT}/node_modules/.isaacsim-client-dependencies.stamp")
set(installed_hash "")
if(EXISTS "${dependency_stamp}")
    file(READ "${dependency_stamp}" installed_hash)
endif()
if(NOT installed_hash STREQUAL dependency_hash
    OR NOT EXISTS "${CLIENT_REPO_ROOT}/node_modules/typescript/package.json")
    # electron@44 supplies declarations without an install-time binary download.
    # Launchers use the separate Pixi runtime; do not invoke npm's electron launcher.
    execute_process(COMMAND "${application_npm}" ci --include=dev
        WORKING_DIRECTORY "${CLIENT_REPO_ROOT}"
        COMMAND_ERROR_IS_FATAL ANY)
    file(WRITE "${dependency_stamp}" "${dependency_hash}")
endif()
execute_process(COMMAND "${application_npm}" run build --workspace @isaacsim/application
    WORKING_DIRECTORY "${CLIENT_REPO_ROOT}"
    COMMAND_ERROR_IS_FATAL ANY)
