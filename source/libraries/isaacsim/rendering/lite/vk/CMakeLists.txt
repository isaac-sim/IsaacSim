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

# The Vulkan raster renderer, which implements the OVRTX C ABI. The renderer participant of
# isaacsim.rendering.manager loads its provider library by path, which VkConfig names. This distribution holds
# the settings module, its bindings and the provider. The provider builds from the unmodified renderer source in
# source/, with patches/series applied in the build tree; excluded.txt lists the paths source/ leaves out.
if(NOT rendering_build_lite_vk)
    rendering_remove_package_outputs(isaacsim_rendering_lite_vk isaacsim.rendering.lite.vk lite/vk)
    return()
endif()

isaacsim_add_group(
    NAME isaacsim_rendering_lite_vk
    MODULES isaacsim.rendering.lite.vk
)
foreach(dependency IN ITEMS common usd rendering)
    isaacsim_add_group_dependency(GROUP isaacsim_rendering_lite_vk DEPENDS_ON isaacsim_${dependency})
endforeach()

# The settings module holds VkConfig, which names the provider below. It links no renderer code, so a process
# that links it cannot bind the OVRTX C ABI names of another renderer library to this one.
# The rendering group patches the renderer source once for every provider that compiles it.
set(lite_vk_source "${rendering_renderer_source}")
isaacsim_add_module(
    NAME isaacsim.rendering.lite.vk
    EXPORT_HEADER isaacsim/rendering/lite/vk/Export.h
    EXPORT_MACRO ISAACSIM_RENDERING_LITE_VK_API
    PUBLIC_CPP_HEADERS
        isaacsim/rendering/lite/vk/VkConfig.hpp
    SOURCES
        src/VkConfig.cpp
    PUBLIC_DEPENDENCIES
        isaacsim::rendering-registration
    PRIVATE_DEPENDENCIES
        isaacsim::common-interfaces
        isaacsim::common-system
)
# The settings compile against the provider's extension header, which follows the renderer source's own conventions,
# so include it as a system header, outside the repository's code checks.
set(lite_vk_ovrtx_include "${ISAACSIM_NATIVE_RUNTIME_DEPS_DIR}/ovrtx/include")
target_include_directories(isaacsim-rendering-lite-vk SYSTEM PRIVATE
    "${lite_vk_source}/include"
    "${lite_vk_ovrtx_include}"
)

# The provider builds against the OVRTX and OVStage SDKs and the OmniClient headers this build pins, which the provider
# core checks, and the Pixi packages below.
set(lite_vk_omni_client_include "${rendering_provider_omni_client_include}")
find_package(Vulkan 1.3 REQUIRED)
find_package(PNG REQUIRED)
find_package(ZLIB REQUIRED)
foreach(package IN ITEMS SPIRV-Headers SPIRV-Tools glslang meshoptimizer)
    if(NOT TARGET ${package}::${package} AND NOT ${package}_FOUND)
        find_package(${package} CONFIG REQUIRED PATHS "${ISAACSIM_PUBLIC_DEPS_NATIVE_ROOT}" NO_DEFAULT_PATH)
    endif()
endforeach()

# The MDL SDK release: its headers, and the runtime the provider loads from an mdl directory beside itself.
set(lite_vk_mdl_sdk "${ISAACSIM_PUBLIC_DEPS_ROOT}/mdl-sdk")
if(WIN32)
    set(lite_vk_mdl_sdk_runtime "${lite_vk_mdl_sdk}/bin")
else()
    set(lite_vk_mdl_sdk_runtime "${lite_vk_mdl_sdk}/lib")
endif()
add_library(lite_vk::mdl_sdk_headers INTERFACE IMPORTED)
set_target_properties(lite_vk::mdl_sdk_headers PROPERTIES
    INTERFACE_INCLUDE_DIRECTORIES "${lite_vk_mdl_sdk}/include")
set(lite_vk_mdl_runtime_targets)
foreach(library IN ITEMS libmdl_sdk mdl_distiller nv_openimageio)
    set(file_name "${library}${CMAKE_SHARED_LIBRARY_SUFFIX}")
    if(NOT EXISTS "${lite_vk_mdl_sdk_runtime}/${file_name}")
        message(FATAL_ERROR "isaacsim.rendering.lite.vk requires the Pixi MDL SDK at ${lite_vk_mdl_sdk}")
    endif()
    add_library(lite_vk::${library} SHARED IMPORTED)
    # The provider loads these by path, and their files carry no SONAME.
    set_target_properties(lite_vk::${library} PROPERTIES
        IMPORTED_LOCATION "${lite_vk_mdl_sdk_runtime}/${file_name}"
        IMPORTED_SONAME "${file_name}"
        IMPORTED_IMPLIB "${lite_vk_mdl_sdk_runtime}/${file_name}")
    list(APPEND lite_vk_mdl_runtime_targets lite_vk::${library})
endforeach()

# The provider lives in a lite_vk_provider directory beside the module, with the libraries it links and its MDL runtime,
# apart from the libraries other distributions share.
get_target_property(lite_vk_output_dir isaacsim-rendering-lite-vk LIBRARY_OUTPUT_DIRECTORY)
string(APPEND lite_vk_output_dir "/lite_vk_provider")
set(lite_vk_provider_file_name
    "${CMAKE_SHARED_LIBRARY_PREFIX}isaacsim-rendering-lite-vk-provider${CMAKE_SHARED_LIBRARY_SUFFIX}")
set(lite_vk_provider_build_path "${lite_vk_output_dir}/${lite_vk_provider_file_name}")
include(cmake/LiteVkRenderer.cmake)
# The renderer is C++20, and its internal extern "C" functions throw to C++ callers that catch, which MSVC's default
# /EHsc assumes they never do.
target_compile_features(ovr_contract INTERFACE cxx_std_20)
foreach(target IN ITEMS ovr_material_records ovr_instance_factors ovr_geometry ovr_diffuse_gi ovr_photometry ov_raster ovr_environment
        ovr_ltc_tables ovr_mdl ovr_material_shader ovr_vulkan_material_compiler ovr_incident_diffuse
        ovr_backend_vulkan ovr_provider_bridge)
    target_compile_features(${target} PRIVATE cxx_std_20)
    set_target_properties(${target} PROPERTIES POSITION_INDEPENDENT_CODE ON)
    target_compile_options(${target} PRIVATE $<$<COMPILE_LANG_AND_ID:CXX,MSVC>:/EHc->)
endforeach()

# The provider: an OVRTX C ABI library that the renderer participant loads by path, with its symbols kept local. It
# exports exactly the OVRTX C ABI functions in src/provider/exports.map, and binds its own calls
# to its own functions, so it renders beside other OVRTX C ABI libraries in one process.
set(lite_vk_exports "${lite_vk_source}/src/provider/exports.map")
file(STRINGS "${lite_vk_exports}" lite_vk_export_names REGEX "^[ ]+ovrtx_[a-z0-9_]+;")
list(TRANSFORM lite_vk_export_names REPLACE "^[ ]+(ovrtx_[a-z0-9_]+);.*$" "\\1")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${lite_vk_exports}")
# src/ProviderDefaults.cpp sets Isaac Sim's defaults of the renderer's environment settings while the provider loads.
add_library(isaacsim-rendering-lite-vk-provider SHARED
    "${lite_vk_source}/src/provider/link.cpp"
    src/ProviderDefaults.cpp
)
target_compile_features(isaacsim-rendering-lite-vk-provider PRIVATE cxx_std_20)
# Installed, it finds the libraries it links beside itself first, then those of the module's directory, such as the
# OVStage library a native install ships there.
set_target_properties(isaacsim-rendering-lite-vk-provider PROPERTIES
    POSITION_INDEPENDENT_CODE ON
    NO_SONAME ON
    LIBRARY_OUTPUT_DIRECTORY "${lite_vk_output_dir}"
    RUNTIME_OUTPUT_DIRECTORY "${lite_vk_output_dir}"
    INSTALL_RPATH "$ORIGIN;$ORIGIN/.."
    INSTALL_REMOVE_ENVIRONMENT_RPATH YES
)
rendering_limit_provider_exports(isaacsim-rendering-lite-vk-provider isaacsim.rendering.lite.vk
    ${lite_vk_export_names})
if(WIN32)
    target_link_libraries(isaacsim-rendering-lite-vk-provider PRIVATE
        isaacsim-rendering-provider-core ovr_provider_bridge ovstage::ovstage)
    target_link_options(isaacsim-rendering-lite-vk-provider PRIVATE
        "/WHOLEARCHIVE:$<TARGET_FILE:isaacsim-rendering-provider-core>"
        "/WHOLEARCHIVE:$<TARGET_FILE:ovr_provider_bridge>")
else()
    target_link_libraries(isaacsim-rendering-lite-vk-provider PRIVATE
        "$<LINK_LIBRARY:WHOLE_ARCHIVE,isaacsim-rendering-provider-core,ovr_provider_bridge>" ovstage::ovstage)
endif()
# Build the provider whenever the module builds, so VkConfig always names a library that exists.
add_dependencies(isaacsim-rendering-lite-vk isaacsim-rendering-lite-vk-provider)

# Ships in the lite_vk_provider directory beside the module, where VkConfig names it, in native installs and the wheel,
# with the libraries it links and its MDL runtime.
isaacsim_install_runtime_dependencies(
    MODULE isaacsim.rendering.lite.vk
    DESTINATION lite_vk_provider
    TARGETS isaacsim-rendering-lite-vk-provider
)
isaacsim_install_runtime_dependencies(
    MODULE isaacsim.rendering.lite.vk
    DESTINATION lite_vk_provider/mdl
    TARGETS ${lite_vk_mdl_runtime_targets}
)
# These are private copies: other distributions ship their own codecs. SPIRV-Tools and meshoptimizer have unversioned
# SONAMEs (Windows DLLs match by name), so a host that already loaded another release of either would bind the provider
# to it; neither OVRTX nor another distribution loads one today. FindPNG and FindZLIB expose UNKNOWN imported targets,
# so declare their shared runtime payloads explicitly, keeping the loader's SONAME spelling.
set(lite_vk_runtime_targets meshoptimizer::meshoptimizer SPIRV-Tools SPIRV-Tools-opt)
if(NOT WIN32)
    # Windows packages glslang as static libraries. glslang 16's SPIRV library is an empty stub the provider never
    # loads.
    list(APPEND lite_vk_runtime_targets glslang::glslang glslang::glslang-default-resource-limits)
endif()
foreach(codec IN ITEMS PNG ZLIB)
    string(TOLOWER "${codec}" codec_name)
    add_library(isaacsim-rendering-lite-vk-${codec_name}-runtime SHARED IMPORTED)
    if(WIN32)
        if(codec STREQUAL "PNG")
            set(codec_runtime_names libpng16.dll png16.dll)
        else()
            # The Windows Vulkan provider and libpng both import this exact DLL name.
            set(codec_runtime_names zlib.dll)
        endif()
        find_file(lite_vk_codec_runtime_${codec}
            NAMES ${codec_runtime_names}
            PATHS "${ISAACSIM_PUBLIC_DEPS_NATIVE_ROOT}/bin"
            NO_DEFAULT_PATH NO_CACHE REQUIRED
        )
        set_target_properties(isaacsim-rendering-lite-vk-${codec_name}-runtime PROPERTIES
            IMPORTED_LOCATION "${lite_vk_codec_runtime_${codec}}"
            IMPORTED_IMPLIB "${${codec}_LIBRARY_RELEASE}"
        )
    else()
        file(REAL_PATH "${${codec}_LIBRARY_RELEASE}" codec_runtime)
        get_filename_component(codec_soname "${codec_runtime}" NAME)
        string(REGEX REPLACE "(\\.so\\.[0-9]+).*" "\\1" codec_soname "${codec_soname}")
        set_target_properties(isaacsim-rendering-lite-vk-${codec_name}-runtime PROPERTIES
            IMPORTED_LOCATION "${codec_runtime}"
            IMPORTED_SONAME "${codec_soname}"
        )
    endif()
    list(APPEND lite_vk_runtime_targets isaacsim-rendering-lite-vk-${codec_name}-runtime)
endforeach()
isaacsim_install_runtime_dependencies(
    MODULE isaacsim.rendering.lite.vk
    DESTINATION lite_vk_provider
    TARGETS ${lite_vk_runtime_targets}
)
# Register bindings after the complete runtime payload, so the wheel and developer environment include it.
isaacsim_add_nanobind(
    MODULE isaacsim.rendering.lite.vk
    SOURCES bindings/python/Bindings.cpp
    # VkConfig derives from the registration ProviderConfig type, and the package imports the manager.
    STUB_PRELOADS
        isaacsim.rendering.registration
        isaacsim.rendering.manager
)

# Notices for the renderer and everything the provider compiles in or ships beside itself.
get_target_property(lite_vk_group isaacsim-rendering-lite-vk ISAACSIM_GROUP_NAME)
set(lite_vk_licenses "${ISAACSIM_LIBRARIES_DIR}/licenses")
set(lite_vk_notices
    "${lite_vk_source}/LICENSE|isaacsim-rendering-lite-vk-LICENSE.txt"
    "${lite_vk_source}/THIRD_PARTY_NOTICES.md|isaacsim-rendering-lite-vk-THIRD_PARTY_NOTICES.md"
    # Maps the renderer notice's references to the Pixi packages and license names this distribution ships.
    "${CMAKE_CURRENT_SOURCE_DIR}/DEPENDENCY-NOTICES.md|isaacsim-rendering-lite-vk-DEPENDENCY-NOTICES.md"
    "${lite_vk_source}/docs/licenses/MDL-derived-shaders.txt|isaacsim-rendering-lite-vk-MDL-derived-shaders.txt"
    "${ISAACSIM_PUBLIC_DEPS_ROOT}/licenses/stb/LICENSE|stb-LICENSE"
    # TinyEXR embeds OpenEXR routines under their own notices, and the LTC notice includes the paper attribution.
    "${ISAACSIM_PUBLIC_DEPS_ROOT}/licenses/tinyexr/LICENSE|tinyexr-LICENSE"
    "${ISAACSIM_PUBLIC_DEPS_ROOT}/licenses/tinyexr/OpenEXR-NOTICE|tinyexr-OpenEXR-NOTICE"
    "${ISAACSIM_PUBLIC_DEPS_ROOT}/licenses/ltc-tables/LICENSE|ltc-tables-LICENSE"
    "${lite_vk_mdl_sdk}/LICENSE.md|mdl-sdk-LICENSE.md"
    "${lite_vk_mdl_sdk}/LICENSE_IMAGES.md|mdl-sdk-LICENSE_IMAGES.md"
    "${lite_vk_mdl_sdk}/LICENSE_THIRDPARTY.md|mdl-sdk-LICENSE_THIRDPARTY.md"
    "${lite_vk_licenses}/meshoptimizer-1.3-LICENSE.txt|"
    "${lite_vk_licenses}/glslang-16.6.0-LICENSE.txt|"
    "${lite_vk_licenses}/SPIRV-Tools-2026.4-LICENSE.txt|"
    "${lite_vk_licenses}/SPIRV-Headers-1.4.363.0-LICENSE.txt|"
    "${lite_vk_licenses}/libpng-1.6.59-LICENSE.txt|"
    "${lite_vk_licenses}/libzlib-1.4-LICENSE.txt|"
)
# Every license name DEPENDENCY-NOTICES.md cites must be one this distribution ships.
set(lite_vk_notice_names)
foreach(notice IN LISTS lite_vk_notices)
    string(REPLACE "|" ";" notice "${notice}")
    list(GET notice 0 notice_file)
    list(GET notice 1 notice_name)
    if(NOT notice_name)
        get_filename_component(notice_name "${notice_file}" NAME)
    endif()
    list(APPEND lite_vk_notice_names "${notice_name}")
endforeach()
file(READ "${CMAKE_CURRENT_SOURCE_DIR}/DEPENDENCY-NOTICES.md" lite_vk_dependency_notices)
string(REGEX MATCHALL "`[A-Za-z0-9._-]+`" lite_vk_cited "${lite_vk_dependency_notices}")
foreach(cited IN LISTS lite_vk_cited)
    string(REPLACE "`" "" cited "${cited}")
    if(NOT cited MATCHES "LICENSE|NOTICE|[.]txt$")
        continue()
    endif()
    if(NOT cited IN_LIST lite_vk_notice_names)
        message(FATAL_ERROR "DEPENDENCY-NOTICES.md cites ${cited}, which the notice list does not ship")
    endif()
endforeach()
foreach(notice IN LISTS lite_vk_notices)
    string(REPLACE "|" ";" notice "${notice}")
    list(GET notice 0 notice_file)
    list(GET notice 1 notice_name)
    if(notice_name)
        isaacsim_add_notice(GROUP ${lite_vk_group} RUNTIME PYTHON FILE "${notice_file}" NAME "${notice_name}")
    else()
        isaacsim_add_notice(GROUP ${lite_vk_group} RUNTIME PYTHON FILE "${notice_file}")
    endif()
endforeach()

# Settings are applied through fake provider tables, so these tests need no GPU.
isaacsim_add_cpp_tests(
    MODULE isaacsim.rendering.lite.vk
    SOURCES
        tests/cpp/TestContentCache.cpp
        tests/cpp/TestFrameStorage.cpp
        tests/cpp/TestJournalIngestion.cpp
        tests/cpp/TestMeshAndUdim.cpp
        tests/cpp/TestMultiColumnRead.cpp
        tests/cpp/TestVkConfig.cpp
        tests/cpp/TestSceneRead.cpp
        tests/cpp/TestStageInputWatermarks.cpp
        tests/cpp/TestStageOperations.cpp
        tests/cpp/TestTransformJournal.cpp
    # Stage-operation tests intern paths in a real OVStage dictionary; on Windows this stages OVStage beside them.
    DEPENDENCIES isaacsim::common-system isaacsim::usd-ovstage
)
if(TARGET tests-isaacsim-rendering-lite-vk)
    # The provider's private headers the tests include are C++20.
    set_property(TARGET tests-isaacsim-rendering-lite-vk PROPERTY CXX_STANDARD 20)
    # Stage-operation tests drive the provider's private stage I/O through a fake OVStage data plane. The provider core
    # and its renderer side call each other, so a static link resolves them as a group.
    if(WIN32)
        target_link_libraries(tests-isaacsim-rendering-lite-vk PRIVATE
            isaacsim-rendering-provider-core ovr_provider_bridge)
    else()
        target_link_libraries(tests-isaacsim-rendering-lite-vk PRIVATE
            "$<LINK_GROUP:RESCAN,isaacsim-rendering-provider-core,ovr_provider_bridge>")
    endif()
    target_include_directories(tests-isaacsim-rendering-lite-vk SYSTEM PRIVATE
        "$<TARGET_PROPERTY:ovr_provider_bridge,INCLUDE_DIRECTORIES>")
    target_include_directories(tests-isaacsim-rendering-lite-vk SYSTEM PRIVATE
        "${lite_vk_source}/include"
        "${lite_vk_ovrtx_include}"
        "${lite_vk_source}/src"
        "$<TARGET_PROPERTY:ovstage::ovstage,INTERFACE_INCLUDE_DIRECTORIES>"
    )
    if(WIN32)
        # Windows tests load a copy of the module from their own directory, so the provider it names must be there too.
        # Its libraries stay flat in that directory, so a test that loads the provider must add them to its search.
        set(lite_vk_test_provider_dir "$<TARGET_FILE_DIR:tests-isaacsim-rendering-lite-vk>/lite_vk_provider")
        add_custom_command(TARGET tests-isaacsim-rendering-lite-vk POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E make_directory "${lite_vk_test_provider_dir}"
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "$<TARGET_FILE:isaacsim-rendering-lite-vk-provider>" "${lite_vk_test_provider_dir}"
        )
        add_dependencies(tests-isaacsim-rendering-lite-vk isaacsim-rendering-lite-vk-provider)
    endif()
endif()

if(BUILD_TESTING)
    if(LINUX)
        # The installed wheel provider finds its private libraries beside itself; the build tree's copy does not show
        # it, because its build RPATH names the Pixi environment.
        add_test(NAME tests-rpath-isaacsim-rendering-lite-vk-provider
            COMMAND ${CMAKE_COMMAND}
                "-DBUILD_DIR=${CMAKE_BINARY_DIR}"
                "-DCOMPONENT=isaacsim_rendering_lite_vk-python"
                "-DCONFIG=$<CONFIG>"
                "-DPREFIX=${CMAKE_CURRENT_BINARY_DIR}/rpath-check"
                "-DPROVIDER=${ISAACSIM_PYTHON_INSTALL_DIR}/isaacsim/lib/lite_vk_provider/${lite_vk_provider_file_name}"
                "-DEXPECTED=$ORIGIN:$ORIGIN/.."
                -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/CheckProviderRpath.cmake")
        # The install rewrites the component's manifest in the shared build tree, as install-contract tests do.
        set_tests_properties(tests-rpath-isaacsim-rendering-lite-vk-provider PROPERTIES
            LABELS "isaacsim.rendering.lite.vk"
            RESOURCE_LOCK library_install)
    endif()
endif()

# Cold provider pipelines and MDL compilation can take minutes on CI.
isaacsim_add_python_tests(
    MODULE isaacsim.rendering.lite.vk
    REQUIRES_BINDINGS
    TIMEOUT 1200
)
if(TEST tests-python-isaacsim-rendering-lite-vk)
    # The suite renders with the same GPU resources as the OVRTX suites.
    set_tests_properties(tests-python-isaacsim-rendering-lite-vk PROPERTIES RESOURCE_LOCK ovrtx_renderer)
    # A test that hangs, fixtures included, dumps every thread's stack well before the timeout. pytest writes the dump
    # past its output capture; the hung run still holds the GPU lock until the timeout ends it.
    set_property(TEST tests-python-isaacsim-rendering-lite-vk APPEND PROPERTY ENVIRONMENT_MODIFICATION
        "PYTEST_ADDOPTS=string_append: -o faulthandler_timeout=420")
endif()
