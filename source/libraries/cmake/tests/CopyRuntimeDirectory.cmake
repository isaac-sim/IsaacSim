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

include("${CMAKE_CURRENT_LIST_DIR}/TestUtilities.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/../IsaacSimPackagingFilters.cmake")

set(runtime_files
    "/source/runtime.txt"
    "/source/__pycache__/runtime.pyc"
    "/source/.pytest_cache/state"
    "/source/.mypy_cache/state"
    "/source/.ruff_cache/state"
    "/source/runtime.pyo"
)
list(FILTER runtime_files EXCLUDE REGEX "${ISAACSIM_PACKAGING_EXCLUDE_REGEX}")
if(NOT runtime_files STREQUAL "/source/runtime.txt")
    message(FATAL_ERROR "Packaging dependency filter retained transient paths: ${runtime_files}")
endif()

set(test_root "${CMAKE_CURRENT_BINARY_DIR}/copy-runtime-directory-test")
set(source_dir "${test_root}/source")
set(destination_dir "${test_root}/destination")
file(REMOVE_RECURSE "${test_root}")
file(MAKE_DIRECTORY
    "${source_dir}/nested"
    "${source_dir}/nested/__pycache__"
    "${source_dir}/.pytest_cache"
    "${source_dir}/.mypy_cache"
    "${source_dir}/.ruff_cache"
)
file(WRITE "${source_dir}/nested/runtime.txt" "runtime\n")
file(WRITE "${source_dir}/nested/generatedSchema.usda" "#usda 1.0\n")
file(WRITE "${source_dir}/nested/__pycache__/runtime.cpython-312.pyc" "cache\n")
file(WRITE "${source_dir}/nested/runtime.pyc" "cache\n")
file(WRITE "${source_dir}/nested/runtime.pyo" "cache\n")
file(WRITE "${source_dir}/.pytest_cache/state" "cache\n")
file(WRITE "${source_dir}/.mypy_cache/state" "cache\n")
file(WRITE "${source_dir}/.ruff_cache/state" "cache\n")

execute_process(
    COMMAND "${CMAKE_COMMAND}"
        "-DSOURCE=${source_dir}"
        "-DDESTINATION=${destination_dir}"
        -P "${CMAKE_CURRENT_LIST_DIR}/../CopyRuntimeDirectory.cmake"
    COMMAND_ERROR_IS_FATAL ANY
)

foreach(required_file nested/runtime.txt nested/generatedSchema.usda)
    if(NOT EXISTS "${destination_dir}/${required_file}")
        message(FATAL_ERROR "CopyRuntimeDirectory omitted required file: ${required_file}")
    endif()
endforeach()
foreach(prohibited_path
    nested/__pycache__
    nested/runtime.pyc
    nested/runtime.pyo
    .pytest_cache
    .mypy_cache
    .ruff_cache
)
    if(EXISTS "${destination_dir}/${prohibited_path}")
        message(FATAL_ERROR "CopyRuntimeDirectory retained cache path: ${prohibited_path}")
    endif()
endforeach()

# Schema packages regenerate generatedSchema.usda, so their copy leaves it out.
set(schema_destination_dir "${test_root}/schema-destination")
execute_process(
    COMMAND "${CMAKE_COMMAND}"
        "-DSOURCE=${source_dir}"
        "-DDESTINATION=${schema_destination_dir}"
        -DEXCLUDE_GENERATED_SCHEMAS=ON
        -P "${CMAKE_CURRENT_LIST_DIR}/../CopyRuntimeDirectory.cmake"
    COMMAND_ERROR_IS_FATAL ANY
)
if(NOT EXISTS "${schema_destination_dir}/nested/runtime.txt"
   OR EXISTS "${schema_destination_dir}/nested/generatedSchema.usda"
   OR EXISTS "${schema_destination_dir}/nested/__pycache__")
    message(FATAL_ERROR "Schema package copy kept generated or cache files, or omitted runtime files")
endif()

# A consumer may restore the same dependency link from a different Packman cache.
# The install script must resolve that link when installing, not when configuring.
set(link_dir "${test_root}/dependency")
isaacsim_test_link_directory("${link_dir}" "${source_dir}")
set(project_dir "${test_root}/project")
file(MAKE_DIRECTORY "${project_dir}")
file(WRITE "${project_dir}/CMakeLists.txt" [=[
cmake_minimum_required(VERSION 3.26...4.3)
project(RuntimeDirectoryInstall NONE)
include("${HELPER_DIR}/IsaacSimModuleCore.cmake")
set(_ISAACSIM_CMAKE_HELPER_DIR "${HELPER_DIR}")
set(ISAACSIM_MODULE_OUTPUT_ROOT "${CMAKE_BINARY_DIR}/modules")
set(CMAKE_INSTALL_LIBDIR lib)
add_library(isaacsim-test-runtime INTERFACE)
set_property(TARGET isaacsim-test-runtime PROPERTY ISAACSIM_GROUP_NAME test)
isaacsim_add_runtime_directory(MODULE isaacsim.test.runtime
    SOURCE "${RUNTIME_SOURCE}" DESTINATION payload NATIVE_ONLY)
]=])
execute_process(COMMAND "${CMAKE_COMMAND}" -S "${project_dir}" -B "${test_root}/build"
    "-DHELPER_DIR=${CMAKE_CURRENT_LIST_DIR}/.." "-DRUNTIME_SOURCE=${link_dir}"
    COMMAND_ERROR_IS_FATAL ANY OUTPUT_QUIET)
file(REMOVE_RECURSE "${link_dir}")
file(RENAME "${source_dir}" "${test_root}/consumer-cache")
isaacsim_test_link_directory("${link_dir}" "${test_root}/consumer-cache")
execute_process(COMMAND "${CMAKE_COMMAND}" --install "${test_root}/build"
    --prefix "${test_root}/install" --component test-runtime
    COMMAND_ERROR_IS_FATAL ANY OUTPUT_QUIET)
if(NOT EXISTS "${test_root}/install/lib/payload/nested/runtime.txt"
   OR IS_SYMLINK "${test_root}/install/lib/payload")
    message(FATAL_ERROR "Relocated dependency contents were not installed")
endif()
foreach(prohibited_path nested/__pycache__ nested/runtime.pyc nested/runtime.pyo .pytest_cache .mypy_cache .ruff_cache)
    if(EXISTS "${test_root}/install/lib/payload/${prohibited_path}")
        message(FATAL_ERROR "Runtime install retained cache path: ${prohibited_path}")
    endif()
endforeach()

file(REMOVE_RECURSE "${test_root}")
