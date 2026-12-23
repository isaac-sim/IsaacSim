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

# A consumer installs a build artifact through dependency links into its own
# Packman cache. The OpenUSD install rules must therefore record the link path,
# not the producer's cache path, while still installing payload files.
set(test_root "${CMAKE_CURRENT_BINARY_DIR}/openusd-relocation-test")
set(producer_cache "${test_root}/producer-cache")
set(deps_dir "${test_root}/deps")
file(REMOVE_RECURSE "${test_root}")

# The pinned packages ship OpenUSD as regular files, while MaterialX and oneTBB
# name their Linux payloads through one- and two-step linker-name symlinks.
foreach(package openusd materialx onetbb)
    file(MAKE_DIRECTORY "${producer_cache}/${package}/include")
endforeach()
if(WIN32)
    file(WRITE "${producer_cache}/openusd/lib/usd_ar.dll" "usd_ar\n")
    file(WRITE "${producer_cache}/openusd/lib/usd_ar.lib" "usd_ar\n")
    file(WRITE "${producer_cache}/materialx/bin/MaterialXCore-1.39.5.dll" "MaterialXCore\n")
    file(WRITE "${producer_cache}/materialx/lib/MaterialXCore.lib" "MaterialXCore\n")
    file(WRITE "${producer_cache}/onetbb/bin/tbb12.dll" "tbb\n")
    file(WRITE "${producer_cache}/onetbb/lib/tbb12.lib" "tbb\n")
    set(installed_files bin/usd_ar.dll bin/MaterialXCore-1.39.5.dll bin/tbb12.dll)
else()
    file(WRITE "${producer_cache}/openusd/lib/libusd_ar.so" "usd_ar\n")
    file(WRITE "${producer_cache}/materialx/lib/libMaterialXCore.so.1.39.5" "MaterialXCore\n")
    file(CREATE_LINK "libMaterialXCore.so.1.39.5" "${producer_cache}/materialx/lib/libMaterialXCore.so" SYMBOLIC)
    file(WRITE "${producer_cache}/onetbb/lib/libtbb.so.12.13" "tbb\n")
    file(CREATE_LINK "libtbb.so.12.13" "${producer_cache}/onetbb/lib/libtbb.so.12" SYMBOLIC)
    file(CREATE_LINK "libtbb.so.12" "${producer_cache}/onetbb/lib/libtbb.so" SYMBOLIC)
    set(installed_files
        lib/libusd_ar.so
        lib/libMaterialXCore.so.1.39.5
        lib/libtbb.so.12.13
        lib/libtbb.so.12
    )
endif()

function(unlink_dependency_cache)
    foreach(package openusd materialx onetbb)
        file(REMOVE_RECURSE "${deps_dir}/${package}")
    endforeach()
endfunction()
function(link_dependency_cache cache)
    file(MAKE_DIRECTORY "${deps_dir}")
    foreach(package openusd materialx onetbb)
        isaacsim_test_link_directory("${deps_dir}/${package}" "${cache}/${package}")
    endforeach()
endfunction()
link_dependency_cache("${producer_cache}")

set(project_dir "${test_root}/project")
file(MAKE_DIRECTORY "${project_dir}")
file(WRITE "${project_dir}/CMakeLists.txt" [=[
cmake_minimum_required(VERSION 3.26...4.3)
project(OpenUsdRelocation NONE)
include("${HELPER_DIR}/IsaacSimModuleCore.cmake")
include("${HELPER_DIR}/IsaacSimOpenUsd.cmake")
set(_ISAACSIM_CMAKE_HELPER_DIR "${HELPER_DIR}")
set(ISAACSIM_MODULE_OUTPUT_ROOT "${CMAKE_BINARY_DIR}/modules")
set(CMAKE_INSTALL_BINDIR bin)
set(CMAKE_INSTALL_LIBDIR lib)
add_library(isaacsim-test-runtime INTERFACE)
set_property(TARGET isaacsim-test-runtime PROPERTY ISAACSIM_GROUP_NAME test)
if(WIN32)
    set(tbb_basename tbb12)
else()
    set(tbb_basename tbb)
endif()
_isaacsim_import_usd_library(TBB::tbb "${DEPS_DIR}/onetbb" "${tbb_basename}")
_isaacsim_import_usd_library(MaterialXCore "${DEPS_DIR}/materialx" MaterialXCore)
_isaacsim_import_usd_library(ar "${DEPS_DIR}/openusd" usd_ar)
foreach(target TBB::tbb MaterialXCore ar)
    get_target_property(location ${target} IMPORTED_LOCATION)
    cmake_path(IS_PREFIX DEPS_DIR "${location}" NORMALIZE relocatable)
    if(NOT relocatable)
        message(FATAL_ERROR "${target} imported location left the dependency links: ${location}")
    endif()
endforeach()
isaacsim_install_runtime_dependencies(MODULE isaacsim.test.runtime TARGETS TBB::tbb MaterialXCore ar)
]=])
execute_process(COMMAND "${CMAKE_COMMAND}" -S "${project_dir}" -B "${test_root}/build"
    "-DHELPER_DIR=${CMAKE_CURRENT_LIST_DIR}/.." "-DDEPS_DIR=${deps_dir}"
    COMMAND_ERROR_IS_FATAL ANY OUTPUT_QUIET)

# Move the build to a consumer whose cache has a different absolute path.
unlink_dependency_cache()
file(RENAME "${producer_cache}" "${test_root}/consumer-cache")
link_dependency_cache("${test_root}/consumer-cache")
execute_process(COMMAND "${CMAKE_COMMAND}" --install "${test_root}/build"
    --prefix "${test_root}/install" --component test-runtime
    COMMAND_ERROR_IS_FATAL ANY OUTPUT_QUIET)
foreach(installed_file IN LISTS installed_files)
    if(NOT EXISTS "${test_root}/install/${installed_file}" OR IS_SYMLINK "${test_root}/install/${installed_file}")
        message(FATAL_ERROR "Relocated OpenUSD dependency was not installed as a file: ${installed_file}")
    endif()
endforeach()

if(NOT WIN32)
    # A library link that leaves its dependency root must fail configuration
    # instead of recording a machine-local cache path in the install rules.
    file(WRITE "${test_root}/outside/libtbb.so.12" "tbb\n")
    file(MAKE_DIRECTORY "${test_root}/escape/lib" "${test_root}/escape/include")
    file(CREATE_LINK "${test_root}/outside/libtbb.so.12" "${test_root}/escape/lib/libtbb.so" SYMBOLIC)
    file(WRITE "${test_root}/escape-project/CMakeLists.txt" [=[
cmake_minimum_required(VERSION 3.26...4.3)
project(OpenUsdRelocationEscape NONE)
include("${HELPER_DIR}/IsaacSimOpenUsd.cmake")
_isaacsim_import_usd_library(TBB::tbb "${ESCAPE_ROOT}" tbb)
]=])
    isaacsim_test_expect_failure("OpenUSD dependency link outside its root" "must resolve within"
        COMMAND "${CMAKE_COMMAND}" -S "${test_root}/escape-project" -B "${test_root}/escape-build"
            "-DHELPER_DIR=${CMAKE_CURRENT_LIST_DIR}/.." "-DESCAPE_ROOT=${test_root}/escape")
endif()

# An imported OpenUSD dependency takes its SONAME from the library itself where the toolchain has readelf, even when
# its linker-name symlink points past the SONAME at the fully versioned file.
if(CMAKE_HOST_LINUX)
    set(soname_root "${test_root}/soname")
    file(WRITE "${soname_root}/library/demo.c" "int demo(void) { return 0; }\n")
    file(WRITE "${soname_root}/library/CMakeLists.txt" "
cmake_minimum_required(VERSION 3.26...4.3)
project(soname_library C)
add_library(demo SHARED demo.c)
set_target_properties(demo PROPERTIES NO_SONAME ON SUFFIX .so.7.1 LIBRARY_OUTPUT_DIRECTORY \"${soname_root}/deps/lib\")
target_link_options(demo PRIVATE \"LINKER:-soname,libdemo.so.7\")
")
    execute_process(COMMAND "${CMAKE_COMMAND}" -S "${soname_root}/library" -B "${soname_root}/library-build"
        COMMAND_ERROR_IS_FATAL ANY OUTPUT_QUIET)
    execute_process(COMMAND "${CMAKE_COMMAND}" --build "${soname_root}/library-build"
        COMMAND_ERROR_IS_FATAL ANY OUTPUT_QUIET)
    file(CREATE_LINK "libdemo.so.7.1" "${soname_root}/deps/lib/libdemo.so" SYMBOLIC)
    file(WRITE "${soname_root}/consumer/CMakeLists.txt" "
cmake_minimum_required(VERSION 3.26...4.3)
project(soname_consumer C)
include(\"${CMAKE_CURRENT_LIST_DIR}/../IsaacSimOpenUsd.cmake\")
_isaacsim_import_usd_library(demo \"${soname_root}/deps\" demo)
get_target_property(soname demo IMPORTED_SONAME)
if(NOT soname STREQUAL \"libdemo.so.7\")
    message(FATAL_ERROR \"Unexpected imported SONAME: \${soname}\")
endif()
")
    execute_process(COMMAND "${CMAKE_COMMAND}" -S "${soname_root}/consumer" -B "${soname_root}/consumer-build"
        COMMAND_ERROR_IS_FATAL ANY OUTPUT_QUIET)
endif()
file(REMOVE_RECURSE "${test_root}")
