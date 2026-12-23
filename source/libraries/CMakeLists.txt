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

include(cmake/IsaacSimSystemRequirements.cmake)
set(ISAACSIM_SYSTEM_REQUIREMENTS_FILE "${CMAKE_CURRENT_SOURCE_DIR}/system_requirements.toml")
isaacsim_load_system_requirements("${ISAACSIM_SYSTEM_REQUIREMENTS_FILE}")
if(NOT ISAACSIM_CMAKE_MINIMUM_VERSION STREQUAL "3.26"
   OR NOT ISAACSIM_CMAKE_POLICY_MAXIMUM_VERSION STREQUAL "4.3"
)
    message(FATAL_ERROR
        "The bootstrap cmake_minimum_required declaration must match "
        "${ISAACSIM_SYSTEM_REQUIREMENTS_FILE}"
    )
endif()

set(ISAACSIM_LIBRARIES_VERSION_FILE "${CMAKE_CURRENT_SOURCE_DIR}/VERSION")
file(STRINGS "${ISAACSIM_LIBRARIES_VERSION_FILE}" library_version_lines)
list(LENGTH library_version_lines library_version_line_count)
if(NOT library_version_line_count EQUAL 1)
    message(FATAL_ERROR "source/libraries/VERSION must contain exactly one version")
endif()
list(GET library_version_lines 0 ISAACSIM_LIBRARIES_VERSION)
set(pep440_integer "(0|[1-9][0-9]*)")
set(pep440_local_identifier "([0-9]*[a-z][a-z0-9]*|${pep440_integer})")
string(CONCAT pep440_pattern
    "^${pep440_integer}\\.${pep440_integer}\\.${pep440_integer}"
    "((a|b|rc)${pep440_integer})?(\\.post${pep440_integer})?(\\.dev${pep440_integer})?"
    "(\\+${pep440_local_identifier}(\\.${pep440_local_identifier})*)?$"
)
if(NOT ISAACSIM_LIBRARIES_VERSION MATCHES "${pep440_pattern}")
    message(FATAL_ERROR "Invalid canonical PEP 440 library version: ${ISAACSIM_LIBRARIES_VERSION}")
endif()
string(REGEX MATCH "^[0-9]+\\.[0-9]+\\.[0-9]+" ISAACSIM_LIBRARIES_RELEASE_VERSION "${ISAACSIM_LIBRARIES_VERSION}")

project(IsaacSim VERSION ${ISAACSIM_LIBRARIES_RELEASE_VERSION} LANGUAGES C CXX)

if(MSVC)
    # OpenUSD and TBB ship release-CRT binaries only. Use the same CRT and STL
    # layout in every module, binding, and test that exchanges C++ values with
    # them; mixing /MD and /MDd corrupts those values across DLL boundaries.
    # Debug still retains its symbols, runtime checks, and optimization flags.
    set(CMAKE_MSVC_RUNTIME_LIBRARY MultiThreadedDLL)
endif()

set(CMAKE_C_STANDARD "${ISAACSIM_C_STANDARD}")
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD "${ISAACSIM_CXX_STANDARD}")
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(CTest)
include(GNUInstallDirs)

cmake_path(ABSOLUTE_PATH CMAKE_CURRENT_SOURCE_DIR NORMALIZE OUTPUT_VARIABLE ISAACSIM_LIBRARIES_DIR)
cmake_path(GET ISAACSIM_LIBRARIES_DIR PARENT_PATH ISAACSIM_SOURCE_DIR)
cmake_path(GET ISAACSIM_SOURCE_DIR PARENT_PATH ISAACSIM_REPO_ROOT)

set(
    ISAACSIM_TARGET_DEPS_DIR "${ISAACSIM_REPO_ROOT}/_build/isaacsim-libraries-target-deps"
    CACHE PATH "Library dependency root"
)
set(ISAACSIM_PUBLIC_DEPS_ROOT "" CACHE PATH "Pixi prefix containing pinned public build dependencies")
# Conda packages install native files under Library on Windows and at the prefix root elsewhere.
if(WIN32)
    set(ISAACSIM_PUBLIC_DEPS_NATIVE_ROOT "${ISAACSIM_PUBLIC_DEPS_ROOT}/Library")
else()
    set(ISAACSIM_PUBLIC_DEPS_NATIVE_ROOT "${ISAACSIM_PUBLIC_DEPS_ROOT}")
endif()
set(ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR "${ISAACSIM_PUBLIC_DEPS_NATIVE_ROOT}/include")
set(ISAACSIM_NATIVE_RUNTIME_DEPS_DIR "" CACHE PATH "Pixi native-support Python dependency root")
set(ISAACSIM_PYTHON_TEST_DEPS_DIR "" CACHE PATH "Pixi Python test dependency root")
set(ISAACSIM_PYTHON_RUNTIME_DEPS_DIR "" CACHE PATH "Pixi Python runtime dependency root")
set(ISAACSIM_PYTHON_SCHEMA_BUILD_DEPS_DIR
    ""
    CACHE PATH "Pixi USD schema generator Python dependency root"
)
set(ISAACSIM_MODULE_OUTPUT_ROOT "${CMAKE_BINARY_DIR}/modules")
set(ISAACSIM_PYTHON_INSTALL_DIR "python" CACHE STRING "Python component install root")
set(ISAACSIM_PYTHON_STAGE_DIR "${CMAKE_BINARY_DIR}/python")
set(
    ISAACSIM_DOCUMENTATION_CATALOG
    "${CMAKE_BINARY_DIR}/documentation/library_catalog.json"
    CACHE FILEPATH
    "Build-only catalog consumed by the standalone Isaac Sim documentation"
)
option(ISAACSIM_ENABLE_PYTHON "Stage, install, and test Python modules" ON)
option(ISAACSIM_ENABLE_PYTHON_BINDINGS "Build Python bindings" ON)
option(ISAACSIM_WARNINGS_AS_ERRORS "Treat module compiler warnings as errors" OFF)
option(ISAACSIM_ENFORCE_COMPLETE_PACKAGES "Fail when any distribution group is incomplete" OFF)
option(ISAACSIM_ENABLE_COVERAGE "Instrument native module targets for coverage" OFF)
# build.py stages the developer environment only for the standard profile with locked dependencies.
option(ISAACSIM_DEVELOPER_ENVIRONMENT "Register tests that consume the staged developer environment" OFF)
set(ISAACSIM_PYTHON_COVERAGE_DIR "" CACHE PATH
    "CI coverage.py tools and startup configuration; empty disables collection")
set(ISAACSIM_PACKAGE_GROUP "" CACHE STRING "Distribution group to validate for independent packaging")
set(ISAACSIM_COLLECTED_PYTHON_LICENSE_FILE "" CACHE FILEPATH
    "Locked Python dependency license aggregate selected by the Pixi launcher"
)
set(ISAACSIM_PYTHON_LICENSE_FILE
    "${CMAKE_BINARY_DIR}/PACKAGE-LICENSES/isaacsim-libraries-PIP-LICENSES.txt"
)

if(ISAACSIM_ENABLE_PYTHON_BINDINGS AND NOT ISAACSIM_ENABLE_PYTHON)
    message(FATAL_ERROR "ISAACSIM_ENABLE_PYTHON_BINDINGS requires ISAACSIM_ENABLE_PYTHON")
endif()
if(NOT EXISTS "${ISAACSIM_COLLECTED_PYTHON_LICENSE_FILE}")
    message(FATAL_ERROR
        "The locked Python dependency license aggregate is missing: ${ISAACSIM_COLLECTED_PYTHON_LICENSE_FILE}. "
        "Run the library build through ./build.sh libraries."
    )
endif()
file(SIZE "${ISAACSIM_COLLECTED_PYTHON_LICENSE_FILE}" isaacsim_python_license_size)
if(isaacsim_python_license_size EQUAL 0)
    message(FATAL_ERROR
        "The locked Python dependency license aggregate is empty: ${ISAACSIM_COLLECTED_PYTHON_LICENSE_FILE}"
    )
endif()
get_filename_component(isaacsim_python_license_directory "${ISAACSIM_PYTHON_LICENSE_FILE}" DIRECTORY)
file(MAKE_DIRECTORY "${isaacsim_python_license_directory}")
configure_file("${ISAACSIM_COLLECTED_PYTHON_LICENSE_FILE}" "${ISAACSIM_PYTHON_LICENSE_FILE}" COPYONLY)
unset(isaacsim_python_license_directory)
unset(isaacsim_python_license_size)
if(ISAACSIM_ENABLE_COVERAGE)
    if(NOT CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        message(FATAL_ERROR "ISAACSIM_ENABLE_COVERAGE requires GCC or Clang")
    endif()
    # Test threads share compiler-generated counters, even when their library objects are independent.
    add_compile_options(--coverage -fprofile-update=atomic -O0 -g)
    # gcov needs NVCC's generated host stubs when reading CUDA translation units.
    add_compile_options("$<$<COMPILE_LANGUAGE:CUDA>:--keep>")
    add_link_options(--coverage)
    if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND LINUX)
        # Share gcov's runtime registry between test executables and dlopen-loaded libraries.
        add_link_options(-Wl,--dynamic-list-data)
    endif()
endif()

if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
    # Carbonite asserts a 64-byte destructive interference size. GCC 12+ defaults to 256 on aarch64.
    add_compile_options("$<$<COMPILE_LANGUAGE:CXX>:--param=destructive-interference-size=64>")
endif()

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(IsaacSimModule)
include(IsaacSimInstrumentation)

# Use the Pixi-locked CUDA toolkit, never a system installation.
set(CUDAToolkit_ROOT "${ISAACSIM_PUBLIC_DEPS_NATIVE_ROOT}")
if(NOT EXISTS "${CUDAToolkit_ROOT}/include/cuda_runtime.h")
    # conda-forge's split CUDA packages install headers only under targets/<arch>-linux/include
    # (x86_64-linux, sbsa-linux, ...) and rely on a compiler-activation step, omitted with the
    # cuda-nvcc-impl package, to expose them. FindCUDAToolkit only looks in <root>/include for a
    # non-cross build, so point it at the target include directory directly.
    file(GLOB isaacsim_cuda_target_includes "${CUDAToolkit_ROOT}/targets/*-linux/include")
    foreach(isaacsim_cuda_target_include IN LISTS isaacsim_cuda_target_includes)
        if(EXISTS "${isaacsim_cuda_target_include}/cuda_runtime.h")
            set(CUDAToolkit_INCLUDE_DIRECTORIES "${isaacsim_cuda_target_include}")
            break()
        endif()
    endforeach()
    unset(isaacsim_cuda_target_includes)
    unset(isaacsim_cuda_target_include)
endif()
find_package(CUDAToolkit 12.8 EXACT REQUIRED)
find_package(Threads REQUIRED)
cmake_path(IS_PREFIX CUDAToolkit_ROOT "${CUDAToolkit_NVCC_EXECUTABLE}" NORMALIZE isaacsim_cuda_is_pinned)
if(NOT isaacsim_cuda_is_pinned)
    message(FATAL_ERROR
        "Found nvcc at ${CUDAToolkit_NVCC_EXECUTABLE}, not in the Pixi prefix ${CUDAToolkit_ROOT}. "
        "Run the library build without --no-pull."
    )
endif()
unset(isaacsim_cuda_is_pinned)

if(BUILD_TESTING)
    if(NOT EXISTS "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}/doctest/doctest.h")
        message(FATAL_ERROR
            "Pinned doctest headers are missing from '${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}'. "
            "Run the library build without --no-pull."
        )
    endif()

    add_library(doctest::doctest INTERFACE IMPORTED GLOBAL)
    set_target_properties(doctest::doctest PROPERTIES
        INTERFACE_COMPILE_FEATURES cxx_std_11
        INTERFACE_INCLUDE_DIRECTORIES "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}"
    )
endif()

# Build steps run Python generators even in C++-only builds; use the build launcher's pinned interpreter for all of
# them.
set(
    Python_ROOT_DIR
    "${ISAACSIM_PUBLIC_DEPS_ROOT}"
    CACHE PATH
    "Root of the Python installation selected by the build launcher"
)
set(python_components Interpreter)
if(ISAACSIM_ENABLE_PYTHON_BINDINGS)
    # Native OpenUSD consumers link Python::Python as well as the binding modules.
    list(APPEND python_components Development.Module Development.SABIModule Development.Embed)
endif()
find_package(Python "${ISAACSIM_PYTHON_VERSION}" EXACT REQUIRED COMPONENTS ${python_components})

if(ISAACSIM_ENABLE_PYTHON_BINDINGS)
    if(NOT TARGET tsl::robin_map)
        if(NOT EXISTS "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}/tsl/robin_map.h")
            message(FATAL_ERROR
                "Pinned tsl-robin-map headers are missing from '${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}'. "
                "Run the library build without --no-pull."
            )
        endif()
        add_library(tsl::robin_map INTERFACE IMPORTED)
        set_target_properties(tsl::robin_map PROPERTIES
            INTERFACE_INCLUDE_DIRECTORIES "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}"
        )
    endif()
    execute_process(
        COMMAND "${Python_EXECUTABLE}" -I -m nanobind --cmake_dir
        RESULT_VARIABLE nanobind_cmake_result
        OUTPUT_VARIABLE nanobind_cmake_dir
        ERROR_VARIABLE nanobind_cmake_error
        OUTPUT_STRIP_TRAILING_WHITESPACE
    )
    if(NOT nanobind_cmake_result EQUAL 0)
        message(FATAL_ERROR
            "Could not query the pinned nanobind CMake package: ${nanobind_cmake_error}"
        )
    endif()
    if(NOT EXISTS "${nanobind_cmake_dir}/nanobind-config.cmake")
        message(FATAL_ERROR
            "Pinned nanobind CMake package is missing from '${nanobind_cmake_dir}'. "
            "Run the library build without --no-pull."
        )
    endif()
    find_package(nanobind CONFIG REQUIRED
        PATHS "${nanobind_cmake_dir}"
        NO_DEFAULT_PATH
    )
    # Every binding compiles in nanobind and robin_map. Their notices are vendored per pinned release, so a version
    # bump fails here until the matching notice is added.
    set(tsl_robin_map_version_file
        "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}/../share/cmake/tsl-robin-map/tsl-robin-mapConfigVersion.cmake"
    )
    file(STRINGS "${tsl_robin_map_version_file}" tsl_robin_map_version
        REGEX "^set\\(PACKAGE_VERSION \"[0-9.]+\"\\)$"
    )
    string(REGEX REPLACE "^set\\(PACKAGE_VERSION \"([0-9.]+)\"\\)$" "\\1"
        tsl_robin_map_version "${tsl_robin_map_version}"
    )
    set(ISAACSIM_BINDING_NOTICES
        "${CMAKE_CURRENT_SOURCE_DIR}/licenses/nanobind-${nanobind_VERSION}-LICENSE.txt"
        "${CMAKE_CURRENT_SOURCE_DIR}/licenses/tsl-robin-map-${tsl_robin_map_version}-LICENSE.txt"
    )
    foreach(binding_notice IN LISTS ISAACSIM_BINDING_NOTICES)
        if(NOT nanobind_VERSION OR NOT tsl_robin_map_version OR NOT EXISTS "${binding_notice}")
            message(FATAL_ERROR "Python bindings need the notice ${binding_notice} for the pinned release")
        endif()
    endforeach()
    unset(tsl_robin_map_version_file)
    unset(tsl_robin_map_version)
    unset(nanobind_cmake_error)
    unset(nanobind_cmake_result)
    unset(nanobind_cmake_dir)
endif()

# OpenUSD links the Pixi oneTBB, and the OpenGL wheel bundles it. Its vendored notice adds the third-party programs
# that the packaged notice omits, so a version bump fails here until it is added.
file(STRINGS "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}/oneapi/tbb/version.h" onetbb_version_lines
    REGEX "^#define TBB_VERSION_(MAJOR|MINOR|PATCH) [0-9]+$"
)
string(REGEX REPLACE "#define TBB_VERSION_[A-Z]+ " "" onetbb_version "${onetbb_version_lines}")
string(REPLACE ";" "." onetbb_version "${onetbb_version}")
set(ISAACSIM_ONETBB_NOTICE "${CMAKE_CURRENT_SOURCE_DIR}/licenses/onetbb-${onetbb_version}-LICENSE.txt")
if(NOT onetbb_version MATCHES "^[0-9]+\\.[0-9]+\\.[0-9]+$" OR NOT EXISTS "${ISAACSIM_ONETBB_NOTICE}")
    message(FATAL_ERROR "The packaged oneTBB '${onetbb_version}' needs the notice ${ISAACSIM_ONETBB_NOTICE}")
endif()
unset(onetbb_version_lines)
unset(onetbb_version)

# Retain schema resources with the build artifact so SDK and Python installs do
# not depend on the producer's extracted archive in target-deps.
set(ISAACSIM_OVRTX_SCHEMA_DIR "${CMAKE_CURRENT_BINARY_DIR}/schemas/ovrtx_schemas")
# Copy the supplier notices too: a test-only run installs from the build artifact without staging the archive into
# target-deps. Keep them outside the schema directory, which installs as a whole.
file(GLOB ovrtx_schema_notices CONFIGURE_DEPENDS LIST_DIRECTORIES FALSE
    "${ISAACSIM_TARGET_DEPS_DIR}/ovrtx_schemas/ovrtx-schemas-*-LICENSE.txt"
)
set(ISAACSIM_OVRTX_SCHEMA_NOTICES "")
foreach(notice IN LISTS ovrtx_schema_notices)
    cmake_path(GET notice FILENAME notice_name)
    set(notice_copy "${CMAKE_CURRENT_BINARY_DIR}/schemas/notices/${notice_name}")
    configure_file("${notice}" "${notice_copy}" COPYONLY)
    list(APPEND ISAACSIM_OVRTX_SCHEMA_NOTICES "${notice_copy}")
endforeach()
unset(ovrtx_schema_notices)
unset(notice_name)
unset(notice_copy)
# Host OpenUSD already defines ParticleField; OVStage's internal USD needs the
# archive's plugin. Keep it outside the host's recursive registration directory.
set(ISAACSIM_OVSTAGE_SCHEMA_DIR "${CMAKE_CURRENT_BINARY_DIR}/schemas/ovstage-schemas")
file(GLOB_RECURSE ovrtx_schema_resources CONFIGURE_DEPENDS
    RELATIVE "${ISAACSIM_TARGET_DEPS_DIR}/ovrtx_schemas"
    "${ISAACSIM_TARGET_DEPS_DIR}/ovrtx_schemas/plugInfo.json"
    "${ISAACSIM_TARGET_DEPS_DIR}/ovrtx_schemas/*/plugInfo.json"
    "${ISAACSIM_TARGET_DEPS_DIR}/ovrtx_schemas/*/generatedSchema.usda"
)
foreach(resource IN LISTS ovrtx_schema_resources)
    if(resource MATCHES "^usd_particle_field/")
        set(schema_destination "${ISAACSIM_OVSTAGE_SCHEMA_DIR}/ovrtx_schemas")
    else()
        set(schema_destination "${ISAACSIM_OVRTX_SCHEMA_DIR}")
    endif()
    configure_file(
        "${ISAACSIM_TARGET_DEPS_DIR}/ovrtx_schemas/${resource}"
        "${schema_destination}/${resource}"
        COPYONLY
    )
endforeach()

add_subdirectory(isaacsim/common)
add_subdirectory(isaacsim/storage)
add_subdirectory(isaacsim_usd_schemas/robot)
add_subdirectory(isaacsim_usd_schemas/physics_sensors)
add_subdirectory(isaacsim_usd_schemas/sensors)
add_subdirectory(isaacsim/asset)
add_subdirectory(isaacsim/usd)
add_subdirectory(isaacsim/simulation)
add_subdirectory(isaacsim/protocol/ovsim)
add_subdirectory(isaacsim/transport/grpc)
add_subdirectory(isaacsim/server/simulation)
add_subdirectory(isaacsim/physics)
add_subdirectory(isaacsim/context)
add_subdirectory(isaacsim/client)
add_subdirectory(isaacsim/physics_engines)
add_subdirectory(isaacsim/sensors/interfaces)
add_subdirectory(isaacsim/sensors/models)
add_subdirectory(isaacsim/sensors/outputs)
add_subdirectory(isaacsim/sensors/physics)
add_subdirectory(isaacsim/sensors/participant)
add_subdirectory(isaacsim/sensors/integration)
add_subdirectory(isaacsim_usd_schemas/robot_motion)
add_subdirectory(isaacsim/rendering)
# After rendering, which imports the OVRTX SDK that the rendered provider's headers need.
add_subdirectory(isaacsim/sensors/rendered)
add_subdirectory(isaacsim/viewports)
# Respect an explicit distribution path, then use the required Pixi runtime.
set(electron_dist_default "$ENV{ISAACSIM_ELECTRON_DIST}")
if(NOT DEFINED ENV{ISAACSIM_ELECTRON_DIST} AND DEFINED ENV{ISAACSIM_PIXI_BUILD_PREFIX})
    set(electron_dist_default "$ENV{ISAACSIM_PIXI_BUILD_PREFIX}/electron")
endif()
set(ISAACSIM_ELECTRON_DIST "${electron_dist_default}" CACHE PATH "Electron distribution to package")
unset(electron_dist_default)
add_subdirectory(isaacsim/application_runtime)
add_subdirectory(isaacsim/application)
add_subdirectory(isaacsim/viewer)
add_subdirectory(isaacsim_usd_schemas/virtual_gantry)
add_subdirectory(isaacsim/robot_motion)
add_subdirectory(isaacsim_deprecated)
add_subdirectory(isaacsim/performance)
isaacsim_finalize_modules()
_isaacsim_add_context_contract_test(
    isaacsim.client.prims
    isaacsim.context.local
    isaacsim.context.remote
    isaacsim.server.simulation
    isaacsim.transport.grpc
)

if(BUILD_TESTING)
    if(ISAACSIM_ENABLE_PYTHON)
        add_test(NAME tests-library-packaging
            COMMAND ${Python_EXECUTABLE} -m unittest discover
                -s "${CMAKE_CURRENT_SOURCE_DIR}/packaging/tests"
                -v
        )
        cmake_path(CONVERT "${ISAACSIM_PYTHON_TEST_DEPS_DIR}" TO_NATIVE_PATH_LIST library_test_python_path)
        set_tests_properties(tests-library-packaging PROPERTIES
            ENVIRONMENT "PYTHONDONTWRITEBYTECODE=1;PYTHONPATH=${library_test_python_path}"
            LABELS "unit;python;packaging"
        )
        add_test(NAME tests-application-runtime-packaging
            COMMAND ${Python_EXECUTABLE} -m pytest -q
                "${CMAKE_CURRENT_SOURCE_DIR}/packaging/tests/test_application_runtime.py"
        )
        set_tests_properties(tests-application-runtime-packaging PROPERTIES
            ENVIRONMENT "PYTHONDONTWRITEBYTECODE=1;PYTHONPATH=${library_test_python_path}"
            LABELS "unit;python;packaging"
        )
        add_test(NAME tests-library-build-tool
            COMMAND ${Python_EXECUTABLE} -m unittest discover
                -s "${CMAKE_CURRENT_SOURCE_DIR}/tools/tests"
                -v
        )
        set(library_build_tool_environment
            PYTHONDONTWRITEBYTECODE=1
            "PYTHONPATH=${library_test_python_path}"
            "ISAACSIM_DOCUMENTATION_CATALOG=${ISAACSIM_DOCUMENTATION_CATALOG}"
        )
        set_tests_properties(tests-library-build-tool PROPERTIES
            ENVIRONMENT "${library_build_tool_environment}"
            LABELS "unit;python;build"
        )
        # Compile and link each documentation page's inline C and C++ examples against the developer environment.
        set(doc_examples_script "${ISAACSIM_REPO_ROOT}/tools/isaacsim_libraries/docs/cpp_doc_examples.py")
        if(ISAACSIM_DEVELOPER_ENVIRONMENT AND EXISTS "${doc_examples_script}")
            # The examples project uses this build's toolchain and pinned CUDA toolkit, not the caller's shell.
            set(doc_examples_defines
                "--define=CMAKE_C_COMPILER=${CMAKE_C_COMPILER}"
                "--define=CMAKE_CXX_COMPILER=${CMAKE_CXX_COMPILER}"
                "--define=CMAKE_C_FLAGS=${CMAKE_C_FLAGS}"
                "--define=CMAKE_CXX_FLAGS=${CMAKE_CXX_FLAGS}"
                "--define=CMAKE_EXE_LINKER_FLAGS=${CMAKE_EXE_LINKER_FLAGS}"
                "--define=CUDAToolkit_ROOT=${CUDAToolkit_ROOT}"
            )
            if(CMAKE_SYSROOT)
                list(APPEND doc_examples_defines "--define=CMAKE_SYSROOT=${CMAKE_SYSROOT}")
            endif()
            foreach(doc_examples_cuda_include IN LISTS CUDAToolkit_INCLUDE_DIRS)
                if(EXISTS "${doc_examples_cuda_include}/cuda_runtime.h")
                    list(APPEND doc_examples_defines
                        "--define=CUDAToolkit_INCLUDE_DIRECTORIES=${doc_examples_cuda_include}"
                    )
                    break()
                endif()
            endforeach()
            add_test(NAME tests-docs-cpp
                COMMAND ${Python_EXECUTABLE} "${doc_examples_script}" compile
                    "--developer-environment=${CMAKE_BINARY_DIR}/developer-environment"
                    "--prefix-path=${ISAACSIM_NATIVE_RUNTIME_DEPS_DIR}"
                    "--prefix-path=${ISAACSIM_PYTHON_RUNTIME_DEPS_DIR}"
                    "--build-root=${CMAKE_BINARY_DIR}/docs-cpp-test"
                    "--cmake=${CMAKE_COMMAND}"
                    "--generator=${CMAKE_GENERATOR}"
                    "--generator-platform=${CMAKE_GENERATOR_PLATFORM}"
                    "--generator-toolset=${CMAKE_GENERATOR_TOOLSET}"
                    "--make-program=${CMAKE_MAKE_PROGRAM}"
                    "--config=$<CONFIG>"
                    ${doc_examples_defines}
            )
            set_tests_properties(tests-docs-cpp PROPERTIES
                ENVIRONMENT "PYTHONDONTWRITEBYTECODE=1"
                LABELS "docs;consumer;cpp"
            )
        endif()
        # Run the checker's own compile tests with this build's toolchain; the docs pytest job may lack one. They
        # assert GNU-style diagnostics, so they are not registered for MSVC.
        set(doc_examples_tests "${ISAACSIM_REPO_ROOT}/tools/isaacsim_libraries/docs/tests/test_cpp_doc_examples.py")
        if(NOT MSVC AND EXISTS "${doc_examples_tests}")
            cmake_path(GET CMAKE_COMMAND PARENT_PATH doc_examples_cmake_dir)
            cmake_path(GET CMAKE_MAKE_PROGRAM PARENT_PATH doc_examples_make_dir)
            add_test(NAME tests-docs-cpp-tool
                COMMAND ${Python_EXECUTABLE} -m pytest -q -p no:cacheprovider "${doc_examples_tests}"
                WORKING_DIRECTORY "${ISAACSIM_REPO_ROOT}"
            )
            set_tests_properties(tests-docs-cpp-tool PROPERTIES
                ENVIRONMENT "PYTHONDONTWRITEBYTECODE=1;ISAACSIM_REQUIRE_DOC_TOOLCHAIN=1;CC=${CMAKE_C_COMPILER};CXX=${CMAKE_CXX_COMPILER};PYTHONPATH=${ISAACSIM_REPO_ROOT}:${library_test_python_path}"
                ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${doc_examples_make_dir};PATH=path_list_prepend:${doc_examples_cmake_dir}"
                LABELS "docs;unit;cpp"
            )
        endif()
        unset(doc_examples_tests)
        unset(doc_examples_cmake_dir)
        unset(doc_examples_make_dir)
        unset(doc_examples_script)
        unset(doc_examples_defines)
        unset(doc_examples_cuda_include)
    endif()

    # Each script-mode test exercises one CMake helper script under cmake/tests.
    function(_isaacsim_add_cmake_helper_test name script)
        # Keep transient fixtures out of the shared build root, which pytest scans during collection.
        set(test_working_directory "${CMAKE_CURRENT_BINARY_DIR}/.cmake-test-work/${name}")
        file(MAKE_DIRECTORY "${test_working_directory}")
        add_test(NAME ${name}
            COMMAND ${CMAKE_COMMAND} -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/tests/${script}.cmake"
        )
        set_tests_properties(${name} PROPERTIES
            LABELS "unit;cmake;${ARGN}"
            WORKING_DIRECTORY "${test_working_directory}"
        )
    endfunction()
    _isaacsim_add_cmake_helper_test(tests-package-dependencies PackageDependencies packaging)
    _isaacsim_add_cmake_helper_test(tests-python-import-registration PythonImports python packaging)
    _isaacsim_add_cmake_helper_test(tests-nanobind-stub-preloads Nanobind python bindings)
    _isaacsim_add_cmake_helper_test(tests-native-testing-helpers Testing testing)
    _isaacsim_add_cmake_helper_test(tests-module-helpers ModuleHelpers testing packaging)
    _isaacsim_add_cmake_helper_test(tests-copy-runtime-directory CopyRuntimeDirectory packaging)
    _isaacsim_add_cmake_helper_test(tests-native-runtime-ownership NativeRuntimeOwnership packaging)
    _isaacsim_add_cmake_helper_test(tests-link-closure LinkClosure packaging)
    _isaacsim_add_cmake_helper_test(tests-install-contract-audit InstallContractAudit packaging)
    _isaacsim_add_cmake_helper_test(tests-third-party-notices Notices packaging)
    _isaacsim_add_cmake_helper_test(tests-openusd-relocation OpenUsdRelocation packaging)
    _isaacsim_add_cmake_helper_test(tests-application-client-packaging ApplicationClient packaging)

    get_property(complete_package_groups GLOBAL PROPERTY ISAACSIM_COMPLETE_GROUP_NAMES)
    if(ISAACSIM_ENABLE_PYTHON_BINDINGS AND complete_package_groups)
        set(example_package_group_arguments)
        foreach(package_group IN LISTS complete_package_groups)
            list(APPEND example_package_group_arguments "--package-group=${package_group}")
        endforeach()
        add_test(NAME tests-examples
            COMMAND ${Python_EXECUTABLE} -u
                "${CMAKE_CURRENT_SOURCE_DIR}/testing/examples/run_examples_test.py"
                "--cmake=${CMAKE_COMMAND}"
                "--library-build-dir=${CMAKE_BINARY_DIR}"
                "--examples-dir=${ISAACSIM_SOURCE_DIR}/examples"
                "--system-requirements-file=${ISAACSIM_SYSTEM_REQUIREMENTS_FILE}"
                "--test-root=${CMAKE_BINARY_DIR}/examples-test"
                "--metrics-output=${CMAKE_BINARY_DIR}/source-examples-build-metrics.json"
                "--junit-output=${CMAKE_BINARY_DIR}/source-libraries-examples-phases.xml"
                "--python=${Python_EXECUTABLE}"
                "--python-install-dir=${ISAACSIM_PYTHON_INSTALL_DIR}"
                "--python-runtime-deps-dir=${ISAACSIM_PYTHON_RUNTIME_DEPS_DIR}"
                "--target-deps-dir=${ISAACSIM_TARGET_DEPS_DIR}"
                "--readelf=${CMAKE_READELF}"
                "--generator=${CMAKE_GENERATOR}"
                "--generator-platform=${CMAKE_GENERATOR_PLATFORM}"
                "--generator-toolset=${CMAKE_GENERATOR_TOOLSET}"
                "--make-program=${CMAKE_MAKE_PROGRAM}"
                "--config=$<CONFIG>"
                ${example_package_group_arguments}
        )
        set_tests_properties(tests-examples PROPERTIES
            LABELS "install;consumer;examples"
            RUN_SERIAL TRUE
        )
        unset(example_package_group_arguments)
    endif()

    if(WIN32 AND ISAACSIM_ENABLE_PYTHON_BINDINGS AND complete_package_groups)
        set(public_entry_point_build_root "${CMAKE_BINARY_DIR}/examples-public-entry-point-test")
        add_test(NAME tests-examples-public-entry-point-clean
            COMMAND ${CMAKE_COMMAND} -E rm -rf "${public_entry_point_build_root}"
        )
        set_tests_properties(tests-examples-public-entry-point-clean PROPERTIES
            FIXTURES_SETUP examples-public-entry-point
            LABELS "consumer;examples;entry-point;setup"
        )
        add_test(NAME tests-examples-public-entry-point
            COMMAND "${ISAACSIM_REPO_ROOT}/isaacsim-cli.bat"
                build
                "--build-root=${public_entry_point_build_root}"
                "--config=$<CONFIG>"
                hello_world.cpp
        )
        set_tests_properties(tests-examples-public-entry-point PROPERTIES
            FIXTURES_REQUIRED examples-public-entry-point
            LABELS "install;consumer;examples;entry-point"
        )
        unset(public_entry_point_build_root)
    endif()

    get_property(cxx_runtime_owner GLOBAL PROPERTY ISAACSIM_CXX_RUNTIME_OWNER)
    get_property(cxx_runtime_sonames GLOBAL PROPERTY ISAACSIM_CXX_RUNTIME_SONAMES)
    # The install contract audits the binaries that this build links, by the file names they install under.
    get_property(installed_local_targets GLOBAL PROPERTY ISAACSIM_INSTALLED_LOCAL_TARGETS)
    list(REMOVE_DUPLICATES installed_local_targets)
    list(TRANSFORM installed_local_targets PREPEND "$<TARGET_FILE_NAME:" OUTPUT_VARIABLE local_library_file_names)
    list(TRANSFORM local_library_file_names APPEND ">")
    foreach(package_group IN LISTS complete_package_groups)
        _isaacsim_get_group_dependency_closure("${package_group}" package_group_closure)
        get_property(package_version GLOBAL PROPERTY "ISAACSIM_GROUP_${package_group}_VERSION")
        get_property(package_dependencies GLOBAL PROPERTY "ISAACSIM_GROUP_${package_group}_DEPENDENCIES")
        # Name and specifier pairs; the first dependency with a CMake package is the one whose exact version the
        # package configuration checks.
        set(dependency_specs)
        set(exact_version_dependency)
        foreach(dependency IN LISTS package_dependencies)
            get_property(dependency_specifier GLOBAL PROPERTY
                "ISAACSIM_GROUP_${package_group}_DEPENDENCY_${dependency}_SPECIFIER"
            )
            list(APPEND dependency_specs "${dependency}" "${dependency_specifier}")
            get_property(dependency_targets GLOBAL PROPERTY "ISAACSIM_GROUP_${dependency}_TARGETS")
            if(dependency_targets AND NOT exact_version_dependency)
                set(exact_version_dependency "${dependency}")
            endif()
        endforeach()
        # Distribution, package, and notice name triples.
        set(notice_specs)
        foreach(notice_group IN LISTS package_group_closure)
            foreach(notice_package IN ITEMS RUNTIME DEVELOPMENT PYTHON)
                get_property(notice_names GLOBAL PROPERTY
                    "ISAACSIM_GROUP_${notice_group}_${notice_package}_NOTICE_NAMES"
                )
                foreach(notice_name IN LISTS notice_names)
                    list(APPEND notice_specs "${notice_group}" "${notice_package}" "${notice_name}")
                endforeach()
            endforeach()
        endforeach()
        get_property(package_targets GLOBAL PROPERTY "ISAACSIM_GROUP_${package_group}_TARGETS")
        if(package_targets)
            set(has_cmake_package ON)
        else()
            set(has_cmake_package OFF)
        endif()
        # Directories of libraries that the group's modules need at run time and that live outside the install prefix.
        set(install_contract_runtime_directories)
        # The audit of the installed binaries must reach the group's own binaries. These lists name, at the paths
        # they install to, the group's module libraries and the locally built runtime libraries it installs under
        # the C++ prefix, and its bindings and the locally built runtime libraries they install under the Python
        # prefix. They do not name the copies of module libraries that the Python package carries in isaacsim/lib.
        # These are Linux paths; the audit runs only there.
        get_property(group_cpp_binaries GLOBAL PROPERTY "ISAACSIM_GROUP_${package_group}_INSTALLED_CPP_BINARIES")
        get_property(group_python_binaries GLOBAL PROPERTY
            "ISAACSIM_GROUP_${package_group}_INSTALLED_PYTHON_BINARIES"
        )
        foreach(package_target IN LISTS package_targets)
            if(NOT TARGET ${package_target})
                continue()
            endif()
            get_target_property(target_runtime_directories ${package_target}
                ISAACSIM_INSTALL_CONTRACT_RUNTIME_DIRECTORIES
            )
            if(target_runtime_directories)
                list(APPEND install_contract_runtime_directories ${target_runtime_directories})
            endif()
            get_target_property(package_target_type ${package_target} TYPE)
            if(package_target_type STREQUAL "SHARED_LIBRARY")
                list(APPEND group_cpp_binaries "${CMAKE_INSTALL_LIBDIR}/$<TARGET_FILE_NAME:${package_target}>")
            endif()
            get_target_property(binding_target ${package_target} ISAACSIM_BINDING_TARGET)
            if(binding_target)
                get_target_property(binding_install_dir ${binding_target} ISAACSIM_INSTALL_DIRECTORY)
                list(APPEND group_python_binaries "${binding_install_dir}/$<TARGET_FILE_NAME:${binding_target}>")
            endif()
        endforeach()
        # Several modules or bindings that load one runtime library each install it, so they can name the same path.
        list(REMOVE_DUPLICATES group_cpp_binaries)
        list(REMOVE_DUPLICATES group_python_binaries)
        set(install_contract_source_dir "${CMAKE_CURRENT_BINARY_DIR}/install-contract-consumer/${package_group}")
        _isaacsim_generate_install_contract("${install_contract_source_dir}" "${package_group}")
        set(test_name "tests-install-contract-${package_group}")
        add_test(NAME "${test_name}"
            COMMAND ${CMAKE_COMMAND}
                "-DLIBRARY_BUILD_DIR=${CMAKE_BINARY_DIR}"
                "-DCONSUMER_SOURCE_DIR=${install_contract_source_dir}"
                "-DTEST_ROOT=${CMAKE_BINARY_DIR}/install-test/${package_group}"
                "-DPYTHON_EXECUTABLE=${Python_EXECUTABLE}"
                "-DPYTHON_ENABLED=${ISAACSIM_ENABLE_PYTHON}"
                "-DPYTHON_INSTALL_DIR=${ISAACSIM_PYTHON_INSTALL_DIR}"
                "-DPYTHON_TEST_SCRIPT=${install_contract_source_dir}/test_python.py"
                "-DPYTHON_RUNTIME_DEPS_DIR=${ISAACSIM_PYTHON_RUNTIME_DEPS_DIR}"
                "-DNATIVE_RUNTIME_DEPS_DIR=${ISAACSIM_NATIVE_RUNTIME_DEPS_DIR}"
                "-DRUNTIME_DIRECTORIES=${install_contract_runtime_directories}"
                "-DPACKAGE_GROUP=${package_group}"
                "-DPACKAGE_VERSION=${package_version}"
                "-DPACKAGE_GROUPS=${package_group_closure}"
                "-DDEPENDENCY_SPECS=${dependency_specs}"
                "-DEXACT_VERSION_DEPENDENCY=${exact_version_dependency}"
                "-DNOTICE_SPECS=${notice_specs}"
                "-DCXX_RUNTIME_OWNER=${cxx_runtime_owner}"
                "-DCXX_RUNTIME_SONAMES=${cxx_runtime_sonames}"
                "-DLOCAL_LIBRARY_FILE_NAMES=${local_library_file_names}"
                "-DGROUP_CPP_BINARIES=${group_cpp_binaries}"
                "-DGROUP_PYTHON_BINARIES=${group_python_binaries}"
                "-DHAS_CMAKE_PACKAGE=${has_cmake_package}"
                "-DBINDINGS_ENABLED=${ISAACSIM_ENABLE_PYTHON_BINDINGS}"
                "-DTEST_GENERATOR=${CMAKE_GENERATOR}"
                "-DTEST_GENERATOR_PLATFORM=${CMAKE_GENERATOR_PLATFORM}"
                "-DTEST_GENERATOR_TOOLSET=${CMAKE_GENERATOR_TOOLSET}"
                "-DTEST_MAKE_PROGRAM=${CMAKE_MAKE_PROGRAM}"
                "-DCONFIG=$<CONFIG>"
                -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/RunInstallContractTest.cmake"
        )
        # Component installs update manifests in the shared library build tree.
        # Keep those installs exclusive while allowing unrelated library tests to run.
        set_tests_properties("${test_name}" PROPERTIES
            LABELS "install;consumer;${package_group}"
            RESOURCE_LOCK library_install
        )
    endforeach()
endif()

# Capture target metadata after all directories and deferred target setup have completed.
include(cmake/IsaacSimMaintenance.cmake)
cmake_language(DEFER CALL isaacsim_generate_maintenance_manifest)
