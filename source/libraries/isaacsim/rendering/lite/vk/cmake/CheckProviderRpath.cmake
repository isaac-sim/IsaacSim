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

# Installs a component into an empty prefix and checks the RPATH of the lite.vk provider there. Run with
# -DBUILD_DIR=<library build>, -DCOMPONENT=<python component>, -DCONFIG=<configuration>, -DPREFIX=<scratch prefix>,
# -DPROVIDER=<provider path relative to PREFIX> and -DEXPECTED=<expected RPATH>.
foreach(argument IN ITEMS BUILD_DIR COMPONENT CONFIG PREFIX PROVIDER EXPECTED)
    if(NOT DEFINED ${argument})
        message(FATAL_ERROR "CheckProviderRpath.cmake requires -D${argument}")
    endif()
endforeach()
file(REMOVE_RECURSE "${PREFIX}")
execute_process(
    COMMAND "${CMAKE_COMMAND}" --install "${BUILD_DIR}" --component "${COMPONENT}" --config "${CONFIG}"
        --prefix "${PREFIX}"
    RESULT_VARIABLE result
    OUTPUT_QUIET
)
if(NOT result EQUAL 0)
    message(FATAL_ERROR "Installing ${COMPONENT} failed")
endif()
file(READ_ELF "${PREFIX}/${PROVIDER}" RPATH rpath RUNPATH runpath)
file(REMOVE_RECURSE "${PREFIX}")
# READ_ELF returns the entries as a CMake list.
string(REPLACE ";" ":" rpath "${rpath}")
string(REPLACE ";" ":" runpath "${runpath}")
if(NOT "${rpath}${runpath}" STREQUAL EXPECTED)
    message(FATAL_ERROR "The installed provider's RPATH is '${rpath}' and RUNPATH '${runpath}', not '${EXPECTED}'")
endif()
