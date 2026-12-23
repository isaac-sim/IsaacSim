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

include_guard(GLOBAL)

# The pinned OpenUSD packages ship binaries without CMake exports. Keep their
# imported targets and separately packaged runtime dependencies in one place.
function(_isaacsim_import_usd_library target root basename)
    add_library(${target} SHARED IMPORTED GLOBAL)
    if(WIN32)
        # MaterialX versions its DLL names (MaterialXCore-1.39.5.dll) but not its import libraries.
        file(GLOB library
            "${root}/bin/${basename}.dll" "${root}/bin/${basename}-*.dll"
            "${root}/lib/${basename}.dll" "${root}/lib/${basename}-*.dll"
        )
        list(LENGTH library library_count)
        if(NOT library_count EQUAL 1)
            message(FATAL_ERROR "Expected one OpenUSD dependency DLL for ${basename} in ${root}, found '${library}'")
        endif()
        set(import_library "${root}/lib/${basename}.lib")
        if(NOT EXISTS "${import_library}")
            message(FATAL_ERROR "OpenUSD dependency import library is missing: ${import_library}")
        endif()
        set_target_properties(${target} PROPERTIES IMPORTED_IMPLIB "${import_library}")
    else()
        set(library "${root}/lib/lib${basename}.so")
        # Read the SONAME from the library when the toolchain has readelf (file(READ_ELF) cannot). Otherwise follow the
        # convention that a linker-name symlink points at the SONAME (libtbb.so -> libtbb.so.12); an unversioned
        # library is its own.
        set(soname "")
        if(CMAKE_READELF AND EXISTS "${library}")
            execute_process(COMMAND "${CMAKE_READELF}" -d "${library}"
                OUTPUT_VARIABLE dynamic_section RESULT_VARIABLE readelf_result
                ERROR_VARIABLE readelf_error ERROR_STRIP_TRAILING_WHITESPACE)
            if(NOT readelf_result EQUAL 0)
                message(WARNING
                    "${CMAKE_READELF} could not read ${library}, so its SONAME comes from its file name or linker-name "
                    "symlink: ${readelf_error}")
            elseif(dynamic_section MATCHES "\\(SONAME\\)[^\n]*\\[([^]\n]+)\\]")
                set(soname "${CMAKE_MATCH_1}")
            endif()
        endif()
        if(NOT soname)
            set(soname "lib${basename}.so")
            if(IS_SYMLINK "${library}")
                file(READ_SYMLINK "${library}" soname_link)
                get_filename_component(soname "${soname_link}" NAME)
            endif()
        endif()
        set_target_properties(${target} PROPERTIES IMPORTED_SONAME "${soname}")
    endif()
    if(NOT EXISTS "${library}")
        message(FATAL_ERROR "OpenUSD dependency library is missing: ${library}")
    endif()
    # Runtime staging copies TARGET_FILE under both its filename and SONAME.
    # Use the payload rather than a linker symlink so the installed SONAME
    # cannot become a self-referencing or dangling symlink after relocation.
    # Follow only the library's own links: a Packman root is a link into a
    # machine-local cache, and install rules record this location literally.
    set(link "${library}")
    set(link_count 0)
    while(IS_SYMLINK "${library}")
        file(READ_SYMLINK "${library}" link_target)
        get_filename_component(library_directory "${library}" DIRECTORY)
        cmake_path(ABSOLUTE_PATH link_target
            BASE_DIRECTORY "${library_directory}"
            NORMALIZE
            OUTPUT_VARIABLE library
        )
        cmake_path(IS_PREFIX root "${library}" NORMALIZE library_in_root)
        math(EXPR link_count "${link_count} + 1")
        if(NOT library_in_root OR link_count GREATER 8)
            message(FATAL_ERROR
                "OpenUSD dependency library ${link} must resolve within ${root} "
                "through at most 8 links, but reached ${library}"
            )
        endif()
    endwhile()
    set_target_properties(${target} PROPERTIES
        IMPORTED_LOCATION "${library}"
        INTERFACE_INCLUDE_DIRECTORIES "${root}/include"
    )
endfunction()

function(isaacsim_import_openusd)
    if(ARGC GREATER 0)
        message(FATAL_ERROR "isaacsim_import_openusd takes no arguments: ${ARGN}")
    endif()
    if(WIN32)
        set(tbb_basename tbb12)
    else()
        set(tbb_basename tbb)
    endif()
    _isaacsim_import_usd_library(TBB::tbb "${ISAACSIM_PUBLIC_DEPS_NATIVE_ROOT}" "${tbb_basename}")
    if(WIN32)
        # The pinned dependency provides release binaries even in Debug builds.
        set_property(TARGET TBB::tbb PROPERTY INTERFACE_COMPILE_DEFINITIONS
            "TBB_USE_DEBUG=0;TBB_USE_ASSERT=0;__TBB_NO_IMPLICIT_LINKAGE=1")
    endif()
    foreach(component Core Format)
        _isaacsim_import_usd_library(MaterialX${component}
            "${ISAACSIM_TARGET_DEPS_DIR}/materialx" "MaterialX${component}")
    endforeach()
    set(dependencies TBB::tbb MaterialXCore MaterialXFormat)
    if(ISAACSIM_ENABLE_PYTHON_BINDINGS)
        set(usd_root "${ISAACSIM_TARGET_DEPS_DIR}/openusd")
        # Import every component: plugin descriptors name libraries outside the
        # core stage API, and native distributions must carry those libraries too.
        if(WIN32)
            file(GLOB libraries "${usd_root}/lib/usd_*.lib")
        else()
            file(GLOB libraries "${usd_root}/lib/libusd_*.so")
        endif()
        foreach(library IN LISTS libraries)
            get_filename_component(component "${library}" NAME_WE)
            string(REGEX REPLACE "^(lib)?usd_(.*)$" "\\2" component "${component}")
            _isaacsim_import_usd_library(${component} "${usd_root}" "usd_${component}")
            list(APPEND runtime_targets ${component})
        endforeach()
        foreach(component usd usdGeom usdPhysics usdUtils)
            if(NOT TARGET ${component})
                message(FATAL_ERROR "OpenUSD component '${component}' is missing from ${usd_root}")
            endif()
        endforeach()
        list(APPEND dependencies Python::Python)
        # The package does not export a component dependency graph. Record the
        # complete runtime inventory for native staging rather than guessing it.
        foreach(component IN LISTS runtime_targets)
            set_property(TARGET ${component} PROPERTY INTERFACE_LINK_LIBRARIES "${dependencies}")
        endforeach()
    else()
        set(usd_root "${ISAACSIM_TARGET_DEPS_DIR}/openusd_no_python")
        _isaacsim_import_usd_library(usd_ms "${usd_root}" usd_ms)
        set_property(TARGET usd_ms PROPERTY INTERFACE_LINK_LIBRARIES "${dependencies}")
        if(LINUX)
            # The prebuilt USD library has a build-machine RUNPATH. Keep its
            # separate dependencies in each consumer's direct load list so the
            # consumer's relocatable RPATH resolves them before USD is loaded.
            set_property(TARGET usd_ms PROPERTY INTERFACE_LINK_LIBRARIES
                "-Wl,--no-as-needed;${dependencies};-Wl,--as-needed")
        endif()
        set(runtime_targets usd_ms)
    endif()
    set(PXR_INCLUDE_DIRS "${usd_root}/include" PARENT_SCOPE)
    set(ISAACSIM_OPENUSD_RUNTIME_TARGETS "${runtime_targets};${dependencies}" PARENT_SCOPE)
endfunction()
