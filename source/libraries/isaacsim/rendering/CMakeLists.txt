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

isaacsim_add_group(
    NAME isaacsim_rendering
    MODULES
        isaacsim.rendering.presentation
        isaacsim.rendering.registration
        isaacsim.rendering.manager
)
# Renderer participants use the shared simulation contracts and exact timing from Common.
foreach(dependency IN ITEMS common usd)
    isaacsim_add_group_dependency(GROUP isaacsim_rendering DEPENDS_ON isaacsim_${dependency})
endforeach()

# Both source-built renderers consume the same Pixi-locked header-only libraries.
foreach(header IN ITEMS stb_image.h murmurhash3/MurmurHash3.h)
    if(NOT EXISTS "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}/${header}")
        message(FATAL_ERROR
            "Rendering requires the Pixi-locked header ${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}/${header}. "
            "Run the library build without --no-pull."
        )
    endif()
endforeach()
add_library(stb::image INTERFACE IMPORTED)
set_target_properties(stb::image PROPERTIES
    INTERFACE_INCLUDE_DIRECTORIES "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}"
)
add_library(murmurhash3::murmurhash3 INTERFACE IMPORTED)
set_target_properties(murmurhash3::murmurhash3 PROPERTIES
    INTERFACE_INCLUDE_DIRECTORIES "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}"
)

# Import a Pixi-locked shared library from the public dependency environment once, as rendering::<name>, for example
# rendering::EGL for libEGL.
function(rendering_import_public_library name)
    if(TARGET rendering::${name})
        return()
    endif()
    set(library
        "${ISAACSIM_PUBLIC_DEPS_ROOT}/lib/${CMAKE_SHARED_LIBRARY_PREFIX}${name}${CMAKE_SHARED_LIBRARY_SUFFIX}")
    if(NOT EXISTS "${library}")
        message(FATAL_ERROR
            "Rendering requires the Pixi-locked library ${library}. Run the library build without --no-pull.")
    endif()
    add_library(rendering::${name} SHARED IMPORTED GLOBAL)
    set_target_properties(rendering::${name} PROPERTIES
        IMPORTED_LOCATION "${library}"
        INTERFACE_INCLUDE_DIRECTORIES "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}"
    )
endfunction()

# Limit provider library <target> of <module> to exporting the OVRTX C ABI functions named by the remaining arguments,
# with a module definition file on Windows or a version script elsewhere. The version script also binds the provider's
# calls to its own functions, so it renders beside other OVRTX C ABI libraries in one process. With testing enabled,
# tests-abi-<target> checks that the built library exports exactly those functions.
function(rendering_limit_provider_exports target module_name)
    set(export_names ${ARGN})
    if(NOT export_names)
        message(FATAL_ERROR "rendering_limit_provider_exports for ${target} received no export names")
    endif()
    set(export_file_base "${CMAKE_CURRENT_BINARY_DIR}/${target}-exports")
    if(WIN32)
        list(JOIN export_names "\n    " export_lines)
        file(GENERATE OUTPUT "${export_file_base}.def" CONTENT "EXPORTS\n    ${export_lines}\n")
        target_sources(${target} PRIVATE "${export_file_base}.def")
    else()
        list(JOIN export_names ";\n    " export_lines)
        file(GENERATE OUTPUT "${export_file_base}.map"
            CONTENT "{\n  global:\n    ${export_lines};\n  local:\n    *;\n};\n")
        target_link_options(${target} PRIVATE
            "LINKER:--version-script=${export_file_base}.map"
            "LINKER:-Bsymbolic-functions"
            "LINKER:--no-undefined")
        set_property(TARGET ${target} APPEND PROPERTY LINK_DEPENDS "${export_file_base}.map")
    endif()
    if(BUILD_TESTING)
        list(JOIN export_names "\n" export_list)
        file(GENERATE OUTPUT "${export_file_base}.txt" CONTENT "${export_list}\n")
        isaacsim_add_exported_symbol_test(NAME tests-abi-${target}
            BINARY "$<TARGET_FILE:${target}>"
            SYMBOLS_FILE "${export_file_base}.txt"
            SYMBOL_PREFIX ovrtx_
            LABELS "${module_name}"
        )
    endif()
endfunction()

# The renderer libraries build against the OVRTX C ABI headers from the ovrtx distribution, which ships its native
# runtime and CMake package inside a wheel staged in the runtime environments, including for builds without Python.
find_package(ovrtx CONFIG REQUIRED
    PATHS
        "${ISAACSIM_NATIVE_RUNTIME_DEPS_DIR}/ovrtx/lib/cmake/ovrtx"
        "${ISAACSIM_PYTHON_RUNTIME_DEPS_DIR}/ovrtx/lib/cmake/ovrtx"
    NO_DEFAULT_PATH
)
set_property(TARGET ovrtx::ovrtx PROPERTY IMPORTED_GLOBAL TRUE)

add_subdirectory(presentation)
add_subdirectory(registration)
# The renderer source the source-built providers compile: the unmodified source in lite/vk/source, with the patches
# in lite/vk/patches applied to a copy in the build tree.
include(cmake/PatchedRendererSource.cmake)
set(rendering_renderer_source "${CMAKE_CURRENT_BINARY_DIR}/renderer-source")
rendering_patch_source("${CMAKE_CURRENT_SOURCE_DIR}/lite/vk/source" "${CMAKE_CURRENT_SOURCE_DIR}/lite/vk/patches"
    "${rendering_renderer_source}")
find_package(Threads REQUIRED)
include(cmake/ProviderCore.cmake)
# Declared here, before lite.gl, whose tests also run against the lite.vk provider when it is built.
option(ISAACSIM_BUILD_LITE_VK "Build the lite.vk Vulkan renderer" ON)
if(ISAACSIM_BUILD_LITE_VK AND ISAACSIM_ENABLE_PYTHON)
    set(rendering_build_lite_vk ON)
else()
    set(rendering_build_lite_vk OFF)
endif()
# Remove the package metadata and Python imports that an earlier configuration of this build directory left for a
# renderer this configuration does not build: its group, its module and the module's path under isaacsim/rendering.
function(rendering_remove_package_outputs group module path)
    file(GLOB stale_coverage_paths "${CMAKE_BINARY_DIR}/coverage-paths/${module}*.txt")
    file(REMOVE_RECURSE
        "${CMAKE_BINARY_DIR}/packages/${group}"
        "${ISAACSIM_MODULE_OUTPUT_ROOT}/${module}"
        ${stale_coverage_paths}
    )
    set(python_stage_dirs "${ISAACSIM_PYTHON_STAGE_DIR}")
    if(CMAKE_CONFIGURATION_TYPES)
        list(TRANSFORM CMAKE_CONFIGURATION_TYPES PREPEND "${ISAACSIM_PYTHON_STAGE_DIR}/"
            OUTPUT_VARIABLE python_stage_dirs)
    endif()
    foreach(python_stage_dir IN LISTS python_stage_dirs)
        file(REMOVE_RECURSE "${python_stage_dir}/isaacsim/rendering/${path}")
    endforeach()
endfunction()

add_subdirectory(manager)
add_subdirectory(full/rtx)
add_subdirectory(lite/gl)
add_subdirectory(lite/vk)
