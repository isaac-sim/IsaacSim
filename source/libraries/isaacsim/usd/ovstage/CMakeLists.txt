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

if(NOT TARGET ovstage::ovstage)
    set(ovstage_DIR
        "${ISAACSIM_NATIVE_RUNTIME_DEPS_DIR}/ovstage/lib/cmake/ovstage"
        CACHE PATH
        "Directory containing the selected ovstage package configuration"
        FORCE
    )
    find_package(ovstage REQUIRED
        PATHS "${ovstage_DIR}"
        NO_DEFAULT_PATH
    )
    set_property(TARGET ovstage::ovstage PROPERTY IMPORTED_GLOBAL TRUE)
endif()

# Generate names used by population selectors from every packaged OVRTX manifest.
file(GLOB ovrtx_schema_manifests CONFIGURE_DEPENDS
    "${ISAACSIM_OVRTX_SCHEMA_DIR}/*/plugInfo.json"
    "${ISAACSIM_OVSTAGE_SCHEMA_DIR}/ovrtx_schemas/*/plugInfo.json"
)
list(APPEND ovrtx_schema_manifests
    "${ISAACSIM_PHYSICS_SENSOR_SCHEMA_MANIFEST}"
    "${ISAACSIM_SENSOR_PUBLICATION_SCHEMA_MANIFEST}"
)
set(ovrtx_schema_names_header "${CMAKE_CURRENT_BINARY_DIR}/generated/OvrtxSchemaNames.hpp")
add_custom_command(
    OUTPUT "${ovrtx_schema_names_header}"
    COMMAND "${Python_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/generate_ovrtx_schema_names.py"
        --output "${ovrtx_schema_names_header}" --manifests ${ovrtx_schema_manifests}
    DEPENDS tools/generate_ovrtx_schema_names.py ${ovrtx_schema_manifests}
        ${ISAACSIM_PHYSICS_SENSOR_SCHEMA_TARGET}
    VERBATIM
)

# Embed the string names Isaac's schemas declare, one `name rank` per line, as sorted table entries. A change to the
# list reruns the configure step, which rewrites the entries.
set(declared_strings_list "${CMAKE_CURRENT_SOURCE_DIR}/data/declared_strings.txt")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${declared_strings_list}")
file(STRINGS "${declared_strings_list}" declared_strings)
list(SORT declared_strings)
set(declared_strings_entries "")
set(declared_string_names "")
foreach(line IN LISTS declared_strings)
    if(NOT line MATCHES "^([^ ]+) (scalar|array)$")
        message(FATAL_ERROR "Bad line in ${declared_strings_list}: '${line}'")
    endif()
    if(CMAKE_MATCH_1 IN_LIST declared_string_names)
        message(FATAL_ERROR "Name listed twice in ${declared_strings_list}: '${CMAKE_MATCH_1}'")
    endif()
    list(APPEND declared_string_names "${CMAKE_MATCH_1}")
    set(declared_string_array false)
    if(CMAKE_MATCH_2 STREQUAL "array")
        set(declared_string_array true)
    endif()
    string(APPEND declared_strings_entries "{ \"${CMAKE_MATCH_1}\", ${declared_string_array} },\n")
endforeach()
set(declared_strings_table "${CMAKE_CURRENT_BINARY_DIR}/generated/DeclaredStrings.inc")
file(CONFIGURE OUTPUT "${declared_strings_table}" CONTENT "@declared_strings_entries@" @ONLY)

isaacsim_add_module(
    NAME isaacsim.usd.ovstage
    EXPORT_HEADER isaacsim/usd/ovstage/Export.h
    EXPORT_MACRO ISAACSIM_USD_OVSTAGE_API
    PUBLIC_DEPENDENCIES
        isaacsim::common-array
        isaacsim::common-exceptions
        isaacsim::common-interfaces
        isaacsim::common-ovstage
    PRIVATE_DEPENDENCIES
        isaacsim::common-cuda
        isaacsim::common-logging
        isaacsim::common-system
        ovstage::ovstage
    PUBLIC_CPP_HEADERS
        isaacsim/usd/ovstage/ActivationScope.hpp
        isaacsim/usd/ovstage/BlockingWait.hpp
        isaacsim/usd/ovstage/MergedWrites.hpp
        isaacsim/usd/ovstage/RunAccess.hpp
        isaacsim/usd/ovstage/RunCommands.hpp
        isaacsim/usd/ovstage/nanobind/BlockingWaitHook.hpp
        isaacsim/usd/ovstage/Usd.hpp
        isaacsim/usd/ovstage/Schemas.hpp
        isaacsim/usd/ovstage/StageConvention.hpp
        isaacsim/usd/ovstage/StageLayout.hpp
        isaacsim/usd/ovstage/UsdAnimation.hpp
        isaacsim/usd/ovstage/WorldState.hpp
    SOURCES
        src/MergedWrites.cpp
        src/RunAccess.cpp
        src/RunCommands.cpp
        src/Schemas.cpp
        src/StageConvention.cpp
        src/StageLayout.cpp
        "${ovrtx_schema_names_header}"
        "${declared_strings_table}"
        src/details/ChangeSpans.hpp
        src/details/DerivedColumns.hpp
        src/details/Population.cpp
        src/details/Population.hpp
        src/details/PopulationStatus.hpp
        src/details/SchemaHierarchy.cpp
        src/details/SchemaHierarchy.hpp
        src/details/StageConventionWrite.hpp
        src/details/StageInputSeal.hpp
        src/details/CudaReadiness.hpp
        src/details/CudaReadiness.cpp
        src/details/NameTable.hpp
        src/details/NameTable.cpp
        src/details/UsdHelpers.hpp
        src/details/UsdHelpers.cpp
        src/details/ValueTypes.hpp
        src/details/ValueTypes.cpp
        src/details/WorldStateNative.hpp
        src/details/WorldStateRows.hpp
        src/details/WorldStateRows.cpp
        src/details/WriteLedger.hpp
        src/details/WriteLedger.cpp
        src/Usd.cpp
        src/UsdAnimation.cpp
        src/WorldState.cpp
)

isaacsim_add_instrumentation(MODULE isaacsim.usd.ovstage RUNTIME_OWNER isaacsim_common)

get_target_property(isaacsim_ovstage_runtime ovstage::ovstage IMPORTED_LOCATION)
if(NOT isaacsim_ovstage_runtime)
    message(FATAL_ERROR "ovstage::ovstage does not declare its runtime library location")
endif()
get_filename_component(isaacsim_ovstage_runtime_dir "${isaacsim_ovstage_runtime}" DIRECTORY)
if(WIN32)
    set(isaacsim_ovstage_implementation "${isaacsim_ovstage_runtime_dir}/ovstage.dll")
else()
    set(isaacsim_ovstage_implementation "${isaacsim_ovstage_runtime_dir}/libovstage.so")
endif()
if(NOT EXISTS "${isaacsim_ovstage_implementation}")
    message(FATAL_ERROR
        "The selected ovstage package is missing its implementation library: "
        "${isaacsim_ovstage_implementation}"
    )
endif()
if(NOT TARGET isaacsim-ovstage-implementation)
    add_library(isaacsim-ovstage-implementation SHARED IMPORTED GLOBAL)
    set_target_properties(isaacsim-ovstage-implementation PROPERTIES
        IMPORTED_LOCATION "${isaacsim_ovstage_implementation}"
    )
endif()
isaacsim_install_runtime_dependencies(
    MODULE isaacsim.usd.ovstage
    TARGETS ovstage::ovstage isaacsim-ovstage-implementation
    NATIVE_ONLY
)
isaacsim_add_runtime_directory(
    MODULE isaacsim.usd.ovstage
    SOURCE "${isaacsim_ovstage_runtime_dir}/plugins"
    DESTINATION plugins
    WINDOWS_BESIDE_MODULE
    NATIVE_ONLY
)
if(EXISTS "${isaacsim_ovstage_runtime_dir}/ovstage_usd_schemas")
    isaacsim_add_runtime_directory(
        MODULE isaacsim.usd.ovstage
        SOURCE "${isaacsim_ovstage_runtime_dir}/ovstage_usd_schemas"
        DESTINATION ovstage_usd_schemas
        WINDOWS_BESIDE_MODULE
        NATIVE_ONLY
    )
endif()

# Native installs carry the OVStage runtime and its plugins; Python packages depend on the ovstage distribution, which
# carries these notices itself. The ovstage license is already in the dependency license aggregate.
get_filename_component(isaacsim_ovstage_package_dir "${isaacsim_ovstage_runtime_dir}" DIRECTORY)
isaacsim_add_notice(GROUP isaacsim_usd RUNTIME
    FILE "${isaacsim_ovstage_package_dir}/THIRD-PARTY-NOTICES.txt" NAME ovstage-THIRD-PARTY-NOTICES.txt)
isaacsim_add_bundled_omniclient_notices(GROUP isaacsim_usd PLUGINS "${isaacsim_ovstage_runtime_dir}/plugins")

# OVStage population registers resources with its own USD runtime before first use.
isaacsim_add_bundled_schema_directories(isaacsim.usd.ovstage OVSTAGE_SCHEMAS)

# Stage queries find IsaacRobotAPI on prims that physics population reads only when OVStage has the robot schema.
isaacsim_add_runtime_directory(
    MODULE isaacsim.usd.ovstage
    SOURCE "${ISAACSIM_ROBOT_SCHEMA_DIR}"
    DESTINATION third-party-schemas/robot_schema
    WINDOWS_BESIDE_MODULE
    DEPENDS
        ${ISAACSIM_ROBOT_SCHEMA_TARGET}
        "${ISAACSIM_ROBOT_SCHEMA_DIR}/generatedSchema.usda"
        "${ISAACSIM_ROBOT_SCHEMA_DIR}/plugInfo.json"
)

# The host and the drift test read the same list of declared string names as the library.
isaacsim_add_runtime_directory(
    MODULE isaacsim.usd.ovstage
    SOURCE data
    DESTINATION declared-strings
)

isaacsim_add_cpp_tests(
    MODULE isaacsim.usd.ovstage
    REQUIRES_NO_BINDINGS
    DEPENDENCIES
        isaacsim::common-ovstage
        isaacsim::common-cuda
        isaacsim::common-system
        ovstage::ovstage
    RESOURCE_DIR resources/tests/isaacsim.usd.ovstage
    SOURCES
        tests/cpp/Attribute.cpp
        tests/cpp/CudaReadiness.cpp
        tests/cpp/CurrentColumns.cpp
        tests/cpp/DeclaredStrings.cpp
        tests/cpp/NameTable.cpp
        tests/cpp/PinnedExtent.cpp
        tests/cpp/Population.cpp
        tests/cpp/Prim.cpp
        tests/cpp/PrimsPresent.cpp
        tests/cpp/RunAccess.cpp
        tests/cpp/RunCommands.cpp
        tests/cpp/StageInputRecord.cpp
        tests/cpp/StageLayout.cpp
        tests/cpp/Schemas.cpp
        tests/cpp/SdfPath.cpp
        tests/cpp/SelectionCache.cpp
        tests/cpp/Stage.cpp
        tests/cpp/UsdAnimation.cpp
        tests/cpp/WorldState.cpp
        tests/cpp/WorldStateRows.cpp
        tests/cpp/WriteLedger.cpp
        tests/cpp/Xform.cpp
)
if(TARGET tests-isaacsim-usd-ovstage)
    # The population tests check how registrations' derived columns are combined, a header-only detail.
    target_include_directories(tests-isaacsim-usd-ovstage PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
endif()

if(BUILD_TESTING)
    # Every native read site chooses whether reads present declared strings as text.
    add_test(NAME tests-isaacsim-usd-ovstage-read-sites
        COMMAND "${Python_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/check_read_sites.py"
            "${CMAKE_CURRENT_SOURCE_DIR}/src"
    )
    set_tests_properties(tests-isaacsim-usd-ovstage-read-sites PROPERTIES LABELS "unit;isaacsim.usd.ovstage")
endif()

# The package loads the OVStage runtime without bindings too; only the population registry needs them.
if(ISAACSIM_ENABLE_PYTHON_BINDINGS)
    isaacsim_add_nanobind(
        MODULE isaacsim.usd.ovstage
        SOURCES bindings/python/Bindings.cpp
    )
else()
    isaacsim_add_python_module(
        NAME isaacsim.usd.ovstage
    )
endif()

isaacsim_add_python_tests(
    MODULE isaacsim.usd.ovstage
)
