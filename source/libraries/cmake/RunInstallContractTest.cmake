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

include("${CMAKE_CURRENT_LIST_DIR}/tests/TestUtilities.cmake")

if(NOT LIBRARY_BUILD_DIR OR NOT CONSUMER_SOURCE_DIR OR NOT TEST_ROOT OR NOT PACKAGE_GROUP OR NOT PACKAGE_GROUPS)
    message(FATAL_ERROR "Installed consumer test paths were not provided")
endif()

if(NOT CONFIG)
    set(CONFIG Release)
endif()

include("${CMAKE_CURRENT_LIST_DIR}/InstallContractAudit.cmake")

if(NOT TEST_GENERATOR)
    message(FATAL_ERROR "Installed consumer test generator was not provided")
endif()

set(consumer_generator_arguments -G "${TEST_GENERATOR}")
if(TEST_GENERATOR_PLATFORM)
    list(APPEND consumer_generator_arguments -A "${TEST_GENERATOR_PLATFORM}")
endif()
if(TEST_GENERATOR_TOOLSET)
    list(APPEND consumer_generator_arguments -T "${TEST_GENERATOR_TOOLSET}")
endif()
if(TEST_MAKE_PROGRAM)
    list(APPEND consumer_generator_arguments "-DCMAKE_MAKE_PROGRAM=${TEST_MAKE_PROGRAM}")
endif()

# External SDK packages remain externally owned when testing a relocated library installation.
# Use the platform environment separator so run_checked's argument list cannot split these paths.
if(WIN32)
    set(external_prefix_separator ";")
else()
    set(external_prefix_separator ":")
endif()
string(JOIN "${external_prefix_separator}" external_prefix_path
    "${NATIVE_RUNTIME_DEPS_DIR}" "${PYTHON_RUNTIME_DEPS_DIR}" "$ENV{CMAKE_PREFIX_PATH}")
set(ENV{CMAKE_PREFIX_PATH} "${external_prefix_path}")

set(cpp_prefix "${TEST_ROOT}/cpp")
set(python_prefix "${TEST_ROOT}/python-package")
# Keep nested compiler probes below MSVC's path limit in CI checkouts.
set(consumer_build_dir "${TEST_ROOT}/build")
file(REMOVE_RECURSE "${TEST_ROOT}")
if(BINDINGS_ENABLED)
    set(load_installed_libraries OFF)
else()
    set(load_installed_libraries ON)
endif()

function(run_checked description)
    execute_process(
        COMMAND ${ARGN}
        RESULT_VARIABLE result
        OUTPUT_VARIABLE output
        ERROR_VARIABLE error
    )
    if(NOT result EQUAL 0)
        message(FATAL_ERROR "${description} failed (${result})\n${output}\n${error}")
    endif()
endfunction()

if(EXACT_VERSION_DEPENDENCY AND HAS_CMAKE_PACKAGE)
    set(wrong_version_root "${TEST_ROOT}/wrong-version")
    set(wrong_version_package_prefix "${wrong_version_root}/package")
    set(wrong_version_dependency_prefix "${wrong_version_root}/dependency")
    set(wrong_version_consumer_build_dir "${wrong_version_root}/consumer-build")
    run_checked("${PACKAGE_GROUP} isolated runtime installation"
        "${CMAKE_COMMAND}" --install "${LIBRARY_BUILD_DIR}"
        --prefix "${wrong_version_package_prefix}" --component "${PACKAGE_GROUP}-runtime" --config "${CONFIG}"
    )
    run_checked("${PACKAGE_GROUP} isolated development installation"
        "${CMAKE_COMMAND}" --install "${LIBRARY_BUILD_DIR}"
        --prefix "${wrong_version_package_prefix}" --component "${PACKAGE_GROUP}-development" --config "${CONFIG}"
    )
    set(dependency_name "${EXACT_VERSION_DEPENDENCY}")
    file(MAKE_DIRECTORY "${wrong_version_dependency_prefix}")
    file(WRITE "${wrong_version_dependency_prefix}/${dependency_name}Config.cmake"
        "set(${dependency_name}_VERSION \"0.0.0\")\n"
    )
    set(wrong_version_prefix_path "${wrong_version_dependency_prefix};${wrong_version_package_prefix}")
    # The stub config reports version 0.0.0, which the generated package config must reject.
    isaacsim_test_expect_failure("${PACKAGE_GROUP} exact dependency validation"
        "${PACKAGE_GROUP} requires ${dependency_name} exactly"
        COMMAND "${CMAKE_COMMAND}" -S "${CONSUMER_SOURCE_DIR}" -B "${wrong_version_consumer_build_dir}"
        ${consumer_generator_arguments}
        "-DCMAKE_PREFIX_PATH=${wrong_version_prefix_path}" "-DCMAKE_BUILD_TYPE=${CONFIG}"
    )
endif()

foreach(package_group IN LISTS PACKAGE_GROUPS)
    run_checked("${package_group} runtime installation"
        "${CMAKE_COMMAND}" --install "${LIBRARY_BUILD_DIR}"
        --prefix "${cpp_prefix}" --component "${package_group}-runtime" --config "${CONFIG}"
    )
    run_checked("${package_group} development installation"
        "${CMAKE_COMMAND}" --install "${LIBRARY_BUILD_DIR}"
        --prefix "${cpp_prefix}" --component "${package_group}-development" --config "${CONFIG}"
    )
    run_checked("${package_group} documentation installation"
        "${CMAKE_COMMAND}" --install "${LIBRARY_BUILD_DIR}"
        --prefix "${cpp_prefix}" --component "${package_group}-documentation" --config "${CONFIG}"
    )
    set(license_relative_path
        "share/licenses/${package_group}/isaacsim-libraries-PIP-LICENSES.txt"
    )
    set(expected_license
        "${LIBRARY_BUILD_DIR}/PACKAGE-LICENSES/isaacsim-libraries-PIP-LICENSES.txt"
    )
    if(NOT EXISTS "${expected_license}")
        message(FATAL_ERROR "Build-owned dependency license snapshot is missing: ${expected_license}")
    endif()
    file(SHA256 "${expected_license}" expected_license_digest)
    set(license_prefixes "${cpp_prefix}")
    if(PYTHON_ENABLED)
        run_checked("${package_group} Python installation"
            "${CMAKE_COMMAND}" --install "${LIBRARY_BUILD_DIR}"
            --prefix "${python_prefix}" --component "${package_group}-python" --config "${CONFIG}"
        )
        list(APPEND license_prefixes "${python_prefix}")
    endif()
    # Every declared third-party notice reaches the packages that redistribute the noticed code.
    set(notice_specs "${NOTICE_SPECS}")
    while(notice_specs)
        list(POP_FRONT notice_specs notice_group notice_package notice_name)
        if(NOT notice_group STREQUAL package_group)
            continue()
        endif()
        if(notice_package STREQUAL "PYTHON")
            if(NOT PYTHON_ENABLED)
                continue()
            endif()
            set(notice_prefix "${python_prefix}")
        else()
            set(notice_prefix "${cpp_prefix}")
        endif()
        set(installed_notice "${notice_prefix}/share/licenses/${package_group}/${notice_name}")
        if(NOT EXISTS "${installed_notice}")
            message(FATAL_ERROR "${package_group} third-party notice was not installed: ${installed_notice}")
        endif()
        file(SIZE "${installed_notice}" installed_notice_size)
        if(installed_notice_size EQUAL 0)
            message(FATAL_ERROR "${package_group} third-party notice is empty: ${installed_notice}")
        endif()
    endwhile()
    foreach(prefix IN LISTS license_prefixes)
        set(installed_license "${prefix}/${license_relative_path}")
        if(NOT EXISTS "${installed_license}")
            message(FATAL_ERROR
                "${package_group} dependency license aggregate was not installed: ${installed_license}"
            )
        endif()
        file(SIZE "${installed_license}" installed_license_size)
        if(installed_license_size EQUAL 0)
            message(FATAL_ERROR
                "${package_group} dependency license aggregate is empty: ${installed_license}"
            )
        endif()
        file(SHA256 "${installed_license}" installed_license_digest)
        if(NOT installed_license_digest STREQUAL expected_license_digest)
            message(FATAL_ERROR
                "${package_group} dependency license aggregate does not match its build-owned snapshot: "
                "${installed_license}"
            )
        endif()
    endforeach()
endforeach()

# One distribution ships the C++ runtime that every distribution with locally built native code relies on through its
# dependency on it. Install this group's own components alone, as the shared prefixes above also hold its
# dependencies' files.
if(CXX_RUNTIME_OWNER)
    set(owned_prefix "${TEST_ROOT}/owned")
    set(owned_components runtime)
    # Only the bindings copy external runtimes into the Python package.
    if(BINDINGS_ENABLED)
        list(APPEND owned_components python)
    endif()
    foreach(component IN LISTS owned_components)
        run_checked("${PACKAGE_GROUP} ${component} installation alone"
            "${CMAKE_COMMAND}" --install "${LIBRARY_BUILD_DIR}"
            --prefix "${owned_prefix}/${component}" --component "${PACKAGE_GROUP}-${component}" --config "${CONFIG}"
        )
        foreach(soname IN LISTS CXX_RUNTIME_SONAMES)
            # The versioned file name of a runtime starts with its SONAME.
            file(GLOB_RECURSE owned_runtime "${owned_prefix}/${component}/${soname}*")
            if(PACKAGE_GROUP STREQUAL CXX_RUNTIME_OWNER AND NOT owned_runtime)
                message(FATAL_ERROR "${PACKAGE_GROUP} ${component} installation omits ${soname}")
            elseif(NOT PACKAGE_GROUP STREQUAL CXX_RUNTIME_OWNER AND owned_runtime)
                message(FATAL_ERROR
                    "${PACKAGE_GROUP} ${component} installation duplicates ${CXX_RUNTIME_OWNER}'s ${soname}: "
                    "${owned_runtime}"
                )
            endif()
        endforeach()
    endforeach()
    file(REMOVE_RECURSE "${owned_prefix}")
endif()

if(CMAKE_HOST_SYSTEM_NAME STREQUAL "Linux")
    find_program(READELF_EXECUTABLE readelf REQUIRED)
    # The Pixi toolchain builds the local binaries against the C++ runtime that CXX_RUNTIME_OWNER ships. A group that
    # does not depend on that group would load whichever runtime the process finds first, so none of its binaries may
    # need it.
    set(cxx_runtime_needed_pattern "")
    if(CXX_RUNTIME_OWNER AND NOT CXX_RUNTIME_OWNER IN_LIST PACKAGE_GROUPS)
        list(TRANSFORM CXX_RUNTIME_SONAMES REPLACE "([.+])" "\\\\\\1" OUTPUT_VARIABLE cxx_runtime_patterns)
        list(JOIN cxx_runtime_patterns "|" cxx_runtime_needed_pattern)
        set(cxx_runtime_needed_pattern "\\(NEEDED\\)[^\n]*\\[(${cxx_runtime_needed_pattern})\\]")
    endif()
    file(GLOB_RECURSE installed_libraries "${cpp_prefix}/*.so*" "${python_prefix}/*.so*")
    set(audited_libraries)
    foreach(installed_library IN LISTS installed_libraries)
        get_filename_component(library_name "${installed_library}" NAME)
        # Audit the binaries that the library build links, named by LOCAL_LIBRARY_FILE_NAMES; imported SDKs retain
        # upstream RPATH settings and runtime dependencies.
        if(library_name IN_LIST LOCAL_LIBRARY_FILE_NAMES)
            list(APPEND audited_libraries "${installed_library}")
            execute_process(
                COMMAND "${READELF_EXECUTABLE}" -d "${installed_library}"
                OUTPUT_VARIABLE dynamic_section
                COMMAND_ERROR_IS_FATAL ANY
            )
            string(REGEX MATCH "\\((RPATH|RUNPATH)\\)[^\n]*\\[([^]]*)\\]" unused "${dynamic_section}")
            if(CMAKE_MATCH_2 MATCHES "(^|:)/")
                message(FATAL_ERROR "Installed library retains an absolute RPATH: ${installed_library}")
            endif()
            if(cxx_runtime_needed_pattern AND dynamic_section MATCHES "${cxx_runtime_needed_pattern}")
                message(FATAL_ERROR
                    "${installed_library} needs ${CMAKE_MATCH_1}, which ${CXX_RUNTIME_OWNER} ships, but "
                    "${PACKAGE_GROUP} does not depend on ${CXX_RUNTIME_OWNER}. Add ${CXX_RUNTIME_OWNER} to the "
                    "group's dependencies."
                )
            endif()
        endif()
    endforeach()
    # An audit that misses one of the group's own binaries, such as when LOCAL_LIBRARY_FILE_NAMES omits it, would
    # pass without checking it.
    set(python_audit_arguments)
    if(PYTHON_ENABLED)
        set(python_audit_arguments PYTHON_PREFIX "${python_prefix}" PYTHON_BINARIES ${GROUP_PYTHON_BINARIES})
    endif()
    _isaacsim_check_install_audit_coverage(
        PACKAGE_GROUP "${PACKAGE_GROUP}"
        CPP_PREFIX "${cpp_prefix}"
        CPP_BINARIES ${GROUP_CPP_BINARIES}
        ${python_audit_arguments}
        AUDITED ${audited_libraries}
    )
endif()

set(package_manifest "${cpp_prefix}/share/isaacsim/packages/${PACKAGE_GROUP}/package.json")
if(NOT EXISTS "${package_manifest}")
    message(FATAL_ERROR "${PACKAGE_GROUP} package manifest was not installed: ${package_manifest}")
endif()
file(READ "${package_manifest}" package_manifest_json)
string(JSON installed_package_name GET "${package_manifest_json}" name)
string(JSON installed_package_version GET "${package_manifest_json}" version)
if(NOT installed_package_name STREQUAL PACKAGE_GROUP OR NOT installed_package_version STREQUAL PACKAGE_VERSION)
    message(FATAL_ERROR
        "Installed package identity mismatch: ${installed_package_name} ${installed_package_version}"
    )
endif()
get_filename_component(package_metadata_dir "${package_manifest}" DIRECTORY)
set(installed_version_file "${package_metadata_dir}/VERSION")
if(NOT EXISTS "${installed_version_file}")
    message(FATAL_ERROR "${PACKAGE_GROUP} shared VERSION was not installed")
endif()
file(READ "${installed_version_file}" installed_version)
string(STRIP "${installed_version}" installed_version)
if(NOT installed_version STREQUAL PACKAGE_VERSION)
    message(FATAL_ERROR "${PACKAGE_GROUP} installed VERSION mismatch: ${installed_version}")
endif()
string(JSON installed_module_count LENGTH "${package_manifest_json}" modules)
if(installed_module_count GREATER 0)
    math(EXPR last_module_index "${installed_module_count} - 1")
    foreach(index RANGE 0 ${last_module_index})
        string(JSON installed_module GET "${package_manifest_json}" modules ${index})
        set(installed_changelog "${package_metadata_dir}/modules/${installed_module}/CHANGELOG.md")
        if(NOT EXISTS "${installed_changelog}")
            message(FATAL_ERROR "${installed_module} changelog was not installed: ${installed_changelog}")
        endif()
    endforeach()
endif()
string(JSON installed_dependency_count LENGTH "${package_manifest_json}" dependencies)
list(LENGTH DEPENDENCY_SPECS expected_dependency_count)
math(EXPR expected_dependency_count "${expected_dependency_count} / 2")
if(NOT installed_dependency_count EQUAL expected_dependency_count)
    message(FATAL_ERROR
        "Installed dependency count mismatch: ${installed_dependency_count}, expected ${expected_dependency_count}"
    )
endif()
set(dependency_specs "${DEPENDENCY_SPECS}")
while(dependency_specs)
    list(POP_FRONT dependency_specs dependency_name expected_dependency_specifier)
    string(JSON installed_dependency_specifier GET "${package_manifest_json}" dependencies "${dependency_name}")
    if(NOT "${installed_dependency_specifier}" STREQUAL "${expected_dependency_specifier}")
        message(FATAL_ERROR
            "Installed exact dependency mismatch for ${dependency_name}: ${installed_dependency_specifier}, "
            "expected ${expected_dependency_specifier}"
        )
    endif()
endwhile()
run_checked("Installed consumer configuration"
    "${CMAKE_COMMAND}" -S "${CONSUMER_SOURCE_DIR}" -B "${consumer_build_dir}"
    ${consumer_generator_arguments}
    "-DCMAKE_PREFIX_PATH=${cpp_prefix}" "-DCMAKE_BUILD_TYPE=${CONFIG}"
    "-DISAACSIM_INSTALL_CONTRACT_LOAD_LIBRARIES=${load_installed_libraries}"
)
run_checked("Installed consumer build"
    "${CMAKE_COMMAND}" --build "${consumer_build_dir}" --config "${CONFIG}"
)

if(WIN32)
    file(GLOB consumer_executables LIST_DIRECTORIES FALSE "${consumer_build_dir}/bin/isaacsim-consumer-*.exe")
    set(installed_runtime_paths "${cpp_prefix}/bin;$ENV{PATH}")
    if(RUNTIME_DIRECTORIES)
        set(installed_runtime_paths "${RUNTIME_DIRECTORIES};${installed_runtime_paths}")
    endif()
    cmake_path(CONVERT "${installed_runtime_paths}" TO_NATIVE_PATH_LIST installed_runtime_path)
    string(REPLACE ";" "\\;" installed_runtime_path "${installed_runtime_path}")
else()
    file(GLOB consumer_executables LIST_DIRECTORIES FALSE "${consumer_build_dir}/bin/isaacsim-consumer-*")
endif()
foreach(consumer_executable IN LISTS consumer_executables)
    if(WIN32)
        run_checked("Installed API consumer ${consumer_executable}"
            "${CMAKE_COMMAND}" -E env "PATH=${installed_runtime_path}" "${consumer_executable}"
        )
    elseif(RUNTIME_DIRECTORIES)
        # Libraries outside the install prefix, such as an external package's runtime, are found through the loader
        # path.
        string(REPLACE ";" ":" consumer_library_path "${RUNTIME_DIRECTORIES}")
        run_checked("Installed API consumer ${consumer_executable}"
            "${CMAKE_COMMAND}" -E env "LD_LIBRARY_PATH=${consumer_library_path}:$ENV{LD_LIBRARY_PATH}"
            "${consumer_executable}"
        )
    else()
        run_checked("Installed API consumer ${consumer_executable}" "${consumer_executable}")
    endif()
endforeach()

if(PYTHON_ENABLED AND PYTHON_EXECUTABLE AND PYTHON_TEST_SCRIPT)
    set(installed_python_paths
        "${python_prefix}/${PYTHON_INSTALL_DIR};${NATIVE_RUNTIME_DEPS_DIR};${PYTHON_RUNTIME_DEPS_DIR}"
    )
    cmake_path(CONVERT "${installed_python_paths}" TO_NATIVE_PATH_LIST installed_python_path)
    string(REPLACE ";" "\\;" installed_python_path "${installed_python_path}")
    run_checked("Installed Python API consumer"
        "${CMAKE_COMMAND}" -E env
        "PYTHONDONTWRITEBYTECODE=1"
        "PYTHONPATH=${installed_python_path}"
        "${PYTHON_EXECUTABLE}" "${PYTHON_TEST_SCRIPT}"
    )
endif()

# Preserve the complete test installation on failure for diagnostics, but do not retain several gigabytes of duplicate
# runtime libraries after a successful contract check.
file(REMOVE_RECURSE "${TEST_ROOT}")
