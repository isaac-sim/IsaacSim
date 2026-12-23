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

# OpenUSD 26.08 packages contain headers and binaries without pxrConfig.cmake.
# Import their runtime targets explicitly, including the separate oneTBB and MaterialX packages.
include("${ISAACSIM_LIBRARIES_DIR}/cmake/IsaacSimOpenUsd.cmake")
isaacsim_import_openusd()

isaacsim_add_module(
    NAME isaacsim.usd.openusd
    EXPORT_HEADER isaacsim/usd/openusd/Export.h
    EXPORT_MACRO ISAACSIM_USD_OPENUSD_API
    PUBLIC_DEPENDENCIES
        isaacsim::common-array
        isaacsim::common-exceptions
        isaacsim::common-interfaces
    PRIVATE_DEPENDENCIES
        isaacsim::common-logging
        isaacsim::common-system
    PUBLIC_CPP_HEADERS
        isaacsim/usd/openusd/Usd.hpp
        isaacsim/usd/openusd/Schemas.hpp
    SOURCES
        src/details/SchemaRegistration.hpp
        src/SchemaAttributes.cpp
        src/details/UsdHelpers.hpp
        src/details/UsdHelpers.cpp
        src/Schemas.cpp
        src/SchemaHierarchy.cpp
        src/Usd.cpp
)

isaacsim_add_instrumentation(MODULE isaacsim.usd.openusd RUNTIME_OWNER isaacsim_common)

if(ISAACSIM_ENABLE_PYTHON_BINDINGS)
    # Ship schema Python APIs alongside the implementation that registers their plugins.
    # Ship them with the USD Python component so installed applications
    # do not depend on the build's target-dependency directory.
    isaacsim_get_group_component("isaacsim_usd" python isaacsim_usd_python_component)
    foreach(isaacsim_usd_schema_package physx_usd_schemas newton_usd_schemas)
        install(DIRECTORY "${ISAACSIM_NATIVE_RUNTIME_DEPS_DIR}/${isaacsim_usd_schema_package}"
            DESTINATION "${ISAACSIM_PYTHON_INSTALL_DIR}"
            COMPONENT "${isaacsim_usd_python_component}"
            ${ISAACSIM_PACKAGING_EXCLUDE_ARGS}
        )
    endforeach()
endif()

if(MSVC)
    # Debug builds of UsdHelpers.cpp can exceed the standard COFF section limit.
    target_compile_options(isaacsim-usd-openusd PRIVATE /bigobj)

    # The Windows OpenUSD and TBB dependencies provide release-CRT binaries
    # only. Keep Debug symbols and optimization settings while matching their
    # runtime library to avoid requesting unavailable debug import libraries.
    set_property(TARGET isaacsim-usd-openusd PROPERTY
        MSVC_RUNTIME_LIBRARY MultiThreadedDLL)
endif()

target_compile_definitions(isaacsim-usd-openusd PRIVATE TBB_SUPPRESS_DEPRECATED_MESSAGES=1)
if(LINUX)
    # OpenUSD still includes libstdc++'s legacy ext/hash_set compatibility
    # header. Keep that dependency-local diagnostic out of library builds.
    target_compile_options(isaacsim-usd-openusd PRIVATE -Wno-deprecated)
endif()

target_include_directories(isaacsim-usd-openusd SYSTEM PRIVATE
    "${PXR_INCLUDE_DIRS}"
    "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}"
    $<$<BOOL:${ISAACSIM_ENABLE_PYTHON_BINDINGS}>:${Python_INCLUDE_DIRS}>
)

if(ISAACSIM_ENABLE_PYTHON_BINDINGS)
    if(WIN32)
        # PE/COFF does not support unresolved shared-library symbols. The OpenUSD
        # package provides component import libraries. Native consumers do not
        # run through usd-exchange's Python DLL-directory initialization, so package
        # the imported shared-library closure needed by the linked components.
        target_link_libraries(isaacsim-usd-openusd PRIVATE
            ${ISAACSIM_OPENUSD_RUNTIME_TARGETS}
        )
    else()
        # USD symbols are loaded by Python usd-exchange at runtime; no direct link needed.
        target_link_options(isaacsim-usd-openusd PRIVATE
            "LINKER:--allow-shlib-undefined"
        )
    endif()

    isaacsim_collect_imported_runtime_targets(
        _isaacsim_openusd_runtime_targets
        ${ISAACSIM_OPENUSD_RUNTIME_TARGETS}
        Python::Python
    )
    isaacsim_install_runtime_dependencies(
        MODULE isaacsim.usd.openusd
        TARGETS ${_isaacsim_openusd_runtime_targets}
        NATIVE_ONLY
    )
    # Each plugInfo.json names its own library relative to the registry root, so the registry has
    # to stay beside the OpenUSD libraries. isaacsim_install_runtime_dependencies puts those in the
    # binary directory on Windows, which the registry has to follow or the recorded paths resolve
    # into the library directory, where no OpenUSD binary is installed.
    isaacsim_add_runtime_directory(
        MODULE isaacsim.usd.openusd
        SOURCE "${ISAACSIM_TARGET_DEPS_DIR}/openusd/lib/usd"
        DESTINATION usd
        WINDOWS_BESIDE_MODULE
        NATIVE_ONLY
    )

    if(LINUX)
        # Terminal executables do not have a Python process to preload
        # usd-exchange. Keep their Linux USD link closure owned by this module.
        add_library(isaacsim-usd-openusd-standalone INTERFACE)
        add_library(isaacsim::usd-openusd-standalone ALIAS isaacsim-usd-openusd-standalone)
        target_link_libraries(isaacsim-usd-openusd-standalone INTERFACE
            "-Wl,--no-as-needed"
            ${ISAACSIM_OPENUSD_RUNTIME_TARGETS}
            "-Wl,--as-needed"
        )
        target_link_options(isaacsim-usd-openusd-standalone INTERFACE
            "LINKER:-rpath-link,${ISAACSIM_TARGET_DEPS_DIR}/openusd/lib"
            "LINKER:-rpath-link,${ISAACSIM_PUBLIC_DEPS_NATIVE_ROOT}/lib"
            "LINKER:-rpath-link,${ISAACSIM_TARGET_DEPS_DIR}/materialx/lib"
        )
    endif()
else()
    target_link_directories(isaacsim-usd-openusd PRIVATE
        "$<TARGET_FILE_DIR:isaacsim-usd-openusd>"
    )
    target_link_libraries(isaacsim-usd-openusd PRIVATE
        usd_ms
    )
    if(WIN32)
        # Native executables need the monolithic OpenUSD DLL and its TBB dependency beside every
        # module or test binary that reaches this module. Publishing the imported-target closure
        # lets the shared staging helpers carry those DLLs through private module dependencies.
        isaacsim_collect_imported_runtime_targets(
            _isaacsim_openusd_runtime_targets
            usd_ms
        )
        isaacsim_install_runtime_dependencies(
            MODULE isaacsim.usd.openusd
            TARGETS ${_isaacsim_openusd_runtime_targets}
        )
        isaacsim_add_runtime_directory(
            MODULE isaacsim.usd.openusd
            SOURCE "${ISAACSIM_TARGET_DEPS_DIR}/openusd_no_python/lib/usd"
            DESTINATION usd
            WINDOWS_BESIDE_MODULE
        )
    else()
        # Copy USD shared libraries and plugin descriptors alongside the module .so.
        file(GLOB isaacsim_openusd_shared_libs
            "${ISAACSIM_TARGET_DEPS_DIR}/openusd_no_python/lib/libusd*.so*"
            "${ISAACSIM_PUBLIC_DEPS_NATIVE_ROOT}/lib/libtbb.so*"
            "${ISAACSIM_TARGET_DEPS_DIR}/materialx/lib/libMaterialXCore.so*"
            "${ISAACSIM_TARGET_DEPS_DIR}/materialx/lib/libMaterialXFormat.so*"
        )
        if(NOT isaacsim_openusd_shared_libs)
            message(FATAL_ERROR
                "isaacsim.usd.openusd: OpenUSD libraries not found in "
                "'${ISAACSIM_TARGET_DEPS_DIR}/openusd_no_python/lib/'"
            )
        endif()
        set(isaacsim_openusd_copy_commands)
        foreach(isaacsim_openusd_lib ${isaacsim_openusd_shared_libs})
            get_filename_component(isaacsim_openusd_lib_name "${isaacsim_openusd_lib}" NAME)
            list(APPEND isaacsim_openusd_copy_commands
                COMMAND ${CMAKE_COMMAND} -E copy_if_different
                    "${isaacsim_openusd_lib}"
                    "$<TARGET_FILE_DIR:isaacsim-usd-openusd>/${isaacsim_openusd_lib_name}"
            )
        endforeach()
        add_custom_command(TARGET isaacsim-usd-openusd PRE_BUILD
            ${isaacsim_openusd_copy_commands}
        )
        install(FILES ${isaacsim_openusd_shared_libs}
            DESTINATION "${CMAKE_INSTALL_LIBDIR}"
            COMPONENT "isaacsim_usd-runtime"
        )
        isaacsim_add_runtime_directory(
            MODULE isaacsim.usd.openusd
            SOURCE "${ISAACSIM_TARGET_DEPS_DIR}/openusd_no_python/lib/usd"
            DESTINATION usd
        )
    endif()
endif()

# Native installs carry OpenUSD with its oneTBB and MaterialX dependencies; Python packages load usd-exchange's copies,
# which carry their own notices. The selected OpenUSD package lists notices for that whole payload.
if(ISAACSIM_ENABLE_PYTHON_BINDINGS)
    set(isaacsim_openusd_license_dir "${ISAACSIM_TARGET_DEPS_DIR}/openusd/PACKAGE-LICENSES")
else()
    set(isaacsim_openusd_license_dir "${ISAACSIM_TARGET_DEPS_DIR}/openusd_no_python/PACKAGE-LICENSES")
endif()
foreach(isaacsim_openusd_notice IN ITEMS openusd-LICENSE.txt onetbb-LICENSE.txt materialx-LICENSE)
    if(NOT EXISTS "${isaacsim_openusd_license_dir}/${isaacsim_openusd_notice}")
        message(FATAL_ERROR
            "isaacsim.usd.openusd requires ${isaacsim_openusd_notice} in ${isaacsim_openusd_license_dir}")
    endif()
endforeach()
file(GLOB isaacsim_openusd_notices LIST_DIRECTORIES false "${isaacsim_openusd_license_dir}/*")
foreach(isaacsim_openusd_notice IN LISTS isaacsim_openusd_notices)
    isaacsim_add_notice(GROUP isaacsim_usd RUNTIME FILE "${isaacsim_openusd_notice}")
endforeach()
# The packaged oneTBB notice omits the third-party programs compiled into libtbb; this one includes them.
isaacsim_add_notice(GROUP isaacsim_usd RUNTIME FILE "${ISAACSIM_ONETBB_NOTICE}")

# The native library registers these codeless schemas from a path beside itself in both Python-enabled and native-only
# builds. The Python component additionally installs the importable schema packages used by Python applications.
isaacsim_add_bundled_schema_directories(isaacsim.usd.openusd)

isaacsim_add_cpp_tests(
    MODULE isaacsim.usd.openusd
    REQUIRES_NO_BINDINGS
    RESOURCE_DIR resources/tests/isaacsim.usd.openusd
    SOURCES
        tests/cpp/Attribute.cpp
        tests/cpp/Prim.cpp
        tests/cpp/RobotSchemaHeaders.cpp
        tests/cpp/Schemas.cpp
        tests/cpp/SdfPath.cpp
        tests/cpp/Stage.cpp
        tests/cpp/Xform.cpp
)

if(BUILD_TESTING AND NOT ISAACSIM_ENABLE_PYTHON_BINDINGS)
    target_compile_definitions(tests-isaacsim-usd-openusd PRIVATE TBB_SUPPRESS_DEPRECATED_MESSAGES=1)
    if(LINUX)
        target_compile_options(tests-isaacsim-usd-openusd PRIVATE -Wno-deprecated)
    endif()
    # Schemas.cpp queries PXR_NS::UsdSchemaRegistry directly. Repeat the private
    # USD dependency; its interface supplies TBB in the required linker order.
    target_link_directories(
        tests-isaacsim-usd-openusd
        PRIVATE "$<TARGET_FILE_DIR:isaacsim-usd-openusd>"
    )
    target_link_libraries(tests-isaacsim-usd-openusd PRIVATE usd_ms)
    # RobotSchemaHeaders.cpp checks the header-only robot schema helpers, which need only OpenUSD and have no native
    # test target of their own.
    target_include_directories(tests-isaacsim-usd-openusd PRIVATE
        "${ISAACSIM_LIBRARIES_DIR}/isaacsim_usd_schemas/robot/include"
    )
endif()

isaacsim_add_python_module(
    NAME isaacsim.usd.openusd
)
