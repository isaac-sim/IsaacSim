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

isaacsim_add_module(
    NAME isaacsim.common.exceptions
    EXPORT_HEADER isaacsim/common/exceptions/Export.h
    EXPORT_MACRO ISAACSIM_COMMON_EXCEPTIONS_API
    PUBLIC_CPP_HEADERS
        isaacsim/common/exceptions/Exceptions.hpp
        isaacsim/common/exceptions/details/CallScope.hpp
    SOURCES
        src/CallScope.cpp
        src/Exceptions.cpp
)

isaacsim_add_cpp_tests(
    MODULE isaacsim.common.exceptions
    SOURCES
        tests/cpp/CallScope.cpp
        tests/cpp/Exceptions.cpp
)

# The process uses the first GNU C++ runtime it loads, and libraries of several distributions, such as gRPC, need a
# newer one than OVStage bundles. Every distribution with locally built native code depends on isaacsim_common, which
# ships it. Register it before the bindings so the Python package carries it in isaacsim/lib.
if(LINUX)
    set(cxx_runtime_sonames libstdc++.so.6 libgcc_s.so.1)
    foreach(soname IN LISTS cxx_runtime_sonames)
        string(MAKE_C_IDENTIFIER "${soname}" identifier)
        # find_file() skips the search when a variable of this name is already set, in this or a parent scope.
        set(cxx_runtime_${identifier} "cxx_runtime_${identifier}-NOTFOUND")
        find_file(cxx_runtime_${identifier} "${soname}"
            PATHS "${ISAACSIM_PUBLIC_DEPS_NATIVE_ROOT}/lib"
            NO_CACHE NO_DEFAULT_PATH REQUIRED
        )
        # Import a copy named by the SONAME, so the installation holds one copy of the runtime, under the name that
        # dependents load, and not a second one under the fully versioned name.
        # Copy it at configure time: build steps of other directories, such as the POST_BUILD staging of test
        # runtimes, read the imported location without a dependency on any target of this directory. Pixi keeps the
        # archive modification times of the files it installs, so a replaced runtime can look older than the copy;
        # the package records below, which Pixi writes and removes at install time, reconfigure the build instead.
        set(cxx_runtime "${CMAKE_CURRENT_BINARY_DIR}/cxx-runtime/${soname}")
        file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cxx-runtime")
        file(COPY_FILE "${cxx_runtime_${identifier}}" "${cxx_runtime}" ONLY_IF_DIFFERENT)
        set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${cxx_runtime_${identifier}}")
        set(target "isaacsim-common-runtime-${identifier}")
        add_library(${target} SHARED IMPORTED)
        set_target_properties(${target} PROPERTIES IMPORTED_LOCATION "${cxx_runtime}" IMPORTED_SONAME "${soname}")
        isaacsim_install_runtime_dependencies(MODULE isaacsim.common.exceptions TARGETS ${target})
        unset(cxx_runtime_${identifier})
    endforeach()
    unset(cxx_runtime)
    unset(identifier)
    unset(target)
    # Distributions that resolve a runtime closure leave these files to isaacsim_common.
    set_property(GLOBAL PROPERTY ISAACSIM_CXX_RUNTIME_SONAMES ${cxx_runtime_sonames})
    set_property(GLOBAL PROPERTY ISAACSIM_CXX_RUNTIME_OWNER isaacsim_common)
    # The notices name the version of the conda package that supplies each runtime file. Check it against the package
    # in the Pixi environment, so an update to the runtime cannot ship under the notices of an older one.
    set(cxx_runtime_notice_version 16.2.0)
    foreach(package IN ITEMS libgcc libstdcxx)
        file(GLOB package_records "${ISAACSIM_PUBLIC_DEPS_ROOT}/conda-meta/${package}-[0-9]*.json")
        list(LENGTH package_records package_record_count)
        if(NOT package_record_count EQUAL 1)
            message(FATAL_ERROR
                "Expected one ${package} package in ${ISAACSIM_PUBLIC_DEPS_ROOT}/conda-meta, found "
                "${package_record_count}: ${package_records}"
            )
        endif()
        # Pixi writes the record of each package it installs and removes the record of each package it replaces.
        set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${package_records}")
        file(READ "${package_records}" package_record)
        string(JSON package_version GET "${package_record}" version)
        if(NOT package_version STREQUAL cxx_runtime_notice_version)
            message(FATAL_ERROR
                "isaacsim_common ships the C++ runtime from ${package} ${package_version}, but its notice is "
                "${package}-${cxx_runtime_notice_version}-LICENSE.txt. Add the ${package} ${package_version} license "
                "to source/libraries/licenses and update cxx_runtime_notice_version."
            )
        endif()
        isaacsim_add_notice(GROUP isaacsim_common RUNTIME PYTHON
            FILE "${ISAACSIM_LIBRARIES_DIR}/licenses/${package}-${cxx_runtime_notice_version}-LICENSE.txt")
    endforeach()
    unset(package_record)
    unset(package_record_count)
    unset(package_records)
    unset(package_version)
    unset(cxx_runtime_notice_version)
    unset(cxx_runtime_sonames)
endif()

isaacsim_add_nanobind(
    MODULE isaacsim.common.exceptions
    SOURCES bindings/python/Bindings.cpp
    DEPENDENCIES
        isaacsim::common-interfaces
)

isaacsim_add_python_tests(
    MODULE isaacsim.common.exceptions
    REQUIRES_BINDINGS
)
