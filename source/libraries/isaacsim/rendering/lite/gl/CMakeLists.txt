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
    NAME isaacsim_rendering_lite_gl
    MODULES isaacsim.rendering.lite.gl
)
foreach(dependency IN ITEMS common usd rendering)
    isaacsim_add_group_dependency(GROUP isaacsim_rendering_lite_gl DEPENDS_ON isaacsim_${dependency})
endforeach()

# isaacsim.usd.ovstage imports OVStage and its implementation library; the plugins sit beside the latter.
get_target_property(isaacsim_rendering_lite_gl_ovstage_implementation isaacsim-ovstage-implementation IMPORTED_LOCATION)
get_filename_component(isaacsim_rendering_lite_gl_ovstage_runtime_dir
    "${isaacsim_rendering_lite_gl_ovstage_implementation}" DIRECTORY
)

set(isaacsim_rendering_lite_gl_omni_client_root "${ISAACSIM_TARGET_DEPS_DIR}/omni_client_library")
set(isaacsim_rendering_lite_gl_omni_client_header
    "${isaacsim_rendering_lite_gl_omni_client_root}/include/OmniClientVersion.h"
)
if(NOT EXISTS "${isaacsim_rendering_lite_gl_omni_client_header}")
    message(FATAL_ERROR
        "isaacsim.rendering.lite.gl requires OmniClient headers at "
        "${ISAACSIM_TARGET_DEPS_DIR}/omni_client_library. Run the library build without --no-pull."
    )
endif()
# isaacsim.usd.ovstage requires this package to be the OmniClient build OVStage bundles.

if(WIN32)
    set(isaacsim_rendering_lite_gl_omni_client_files
        debug/omniclient.dll
        debug/omniclient.lib
        release/omniclient.dll
        release/omniclient.lib
    )
elseif(LINUX)
    set(isaacsim_rendering_lite_gl_omni_client_files
        debug/libomniclient.so
        release/libomniclient.so
    )
else()
    message(FATAL_ERROR "The OmniClient dependency is not configured for ${CMAKE_SYSTEM_NAME}")
endif()
foreach(isaacsim_rendering_lite_gl_omni_client_file IN LISTS isaacsim_rendering_lite_gl_omni_client_files)
    if(NOT EXISTS "${isaacsim_rendering_lite_gl_omni_client_root}/${isaacsim_rendering_lite_gl_omni_client_file}")
        message(FATAL_ERROR
            "The pinned OmniClient package is missing ${isaacsim_rendering_lite_gl_omni_client_file}. "
            "Run the library build without --no-pull."
        )
    endif()
endforeach()

add_library(omni_client::client SHARED IMPORTED GLOBAL)
if(WIN32)
    set_target_properties(omni_client::client PROPERTIES
        IMPORTED_CONFIGURATIONS "DEBUG;RELEASE"
        IMPORTED_IMPLIB "${isaacsim_rendering_lite_gl_omni_client_root}/release/omniclient.lib"
        IMPORTED_IMPLIB_DEBUG "${isaacsim_rendering_lite_gl_omni_client_root}/debug/omniclient.lib"
        IMPORTED_IMPLIB_RELEASE "${isaacsim_rendering_lite_gl_omni_client_root}/release/omniclient.lib"
        IMPORTED_LOCATION "${isaacsim_rendering_lite_gl_omni_client_root}/release/omniclient.dll"
        IMPORTED_LOCATION_DEBUG "${isaacsim_rendering_lite_gl_omni_client_root}/debug/omniclient.dll"
        IMPORTED_LOCATION_RELEASE "${isaacsim_rendering_lite_gl_omni_client_root}/release/omniclient.dll"
        INTERFACE_INCLUDE_DIRECTORIES "${isaacsim_rendering_lite_gl_omni_client_root}/include"
        MAP_IMPORTED_CONFIG_MINSIZEREL Release
        MAP_IMPORTED_CONFIG_RELWITHDEBINFO Release
    )
else()
    set_target_properties(omni_client::client PROPERTIES
        IMPORTED_CONFIGURATIONS "DEBUG;RELEASE"
        IMPORTED_LOCATION "${isaacsim_rendering_lite_gl_omni_client_root}/release/libomniclient.so"
        IMPORTED_LOCATION_DEBUG "${isaacsim_rendering_lite_gl_omni_client_root}/debug/libomniclient.so"
        IMPORTED_LOCATION_RELEASE "${isaacsim_rendering_lite_gl_omni_client_root}/release/libomniclient.so"
        IMPORTED_SONAME libomniclient.so
        INTERFACE_INCLUDE_DIRECTORIES "${isaacsim_rendering_lite_gl_omni_client_root}/include"
        MAP_IMPORTED_CONFIG_MINSIZEREL Release
        MAP_IMPORTED_CONFIG_RELWITHDEBINFO Release
    )
endif()

if(WIN32)
    set(isaacsim_rendering_lite_gl_sdl_cmake_dir "${ISAACSIM_PUBLIC_DEPS_ROOT}/Library/cmake")
else()
    set(isaacsim_rendering_lite_gl_sdl_cmake_dir "${ISAACSIM_PUBLIC_DEPS_ROOT}/lib/cmake/SDL3")
endif()
if(NOT TARGET SDL3::SDL3-shared)
    find_package(SDL3 CONFIG REQUIRED
        PATHS "${isaacsim_rendering_lite_gl_sdl_cmake_dir}"
        NO_DEFAULT_PATH
    )
endif()

set_property(TARGET SDL3::SDL3-shared PROPERTY IMPORTED_GLOBAL TRUE)
if(NOT WIN32)
    rendering_import_public_library(EGL)
    rendering_import_public_library(GLESv2)
    if(NOT EXISTS "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}/EGL/egl.h" OR
       NOT EXISTS "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}/GLES3/gl32.h" OR
       (LINUX AND NOT EXISTS "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}/GL/glcorearb.h")
    )
        message(FATAL_ERROR
            "isaacsim.rendering.lite.gl requires the Pixi-locked EGL and GLES headers at "
            "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}. Run the library build without --no-pull."
        )
    endif()
endif()

# Per-pixel depth passes run on oneTBB. The renderer links the Pixi oneTBB that the OpenUSD runtime imports as TBB::tbb
# and installs natively, and the wheel carries the same library. OVStage and OVRTX load that release in the same
# process.

if(NOT WIN32)
    set(isaacsim_rendering_lite_gl_gl_dependencies
        rendering::EGL
        rendering::GLESv2
        ${CMAKE_DL_LIBS}
    )
endif()

set(lite_gl_source_dir "${CMAKE_CURRENT_SOURCE_DIR}/src/details")
set(lite_gl_sources
    "${lite_gl_source_dir}/AssetReader.cpp"
    "${lite_gl_source_dir}/AssetReader.hpp"
    "${lite_gl_source_dir}/BatchPaths.hpp"
    "${lite_gl_source_dir}/CullingBounds.hpp"
    "${lite_gl_source_dir}/MeshClassification.hpp"
    "${lite_gl_source_dir}/MeshSoup.cpp"
    "${lite_gl_source_dir}/MeshSoup.hpp"
    "${lite_gl_source_dir}/LiteGl.cpp"
    "${lite_gl_source_dir}/LiteGl.h"
    "${lite_gl_source_dir}/SpatialIndex.cpp"
    "${lite_gl_source_dir}/SpatialIndex.hpp"
    "${lite_gl_source_dir}/TextureExport.hpp"
    "${lite_gl_source_dir}/PointInstancer.cpp"
    "${lite_gl_source_dir}/PointInstancer.h"
    "${lite_gl_source_dir}/Scene.cpp"
    "${lite_gl_source_dir}/Scene.h"
    "${lite_gl_source_dir}/Skinning.cpp"
    "${lite_gl_source_dir}/Skinning.hpp"
    "${lite_gl_source_dir}/UsdzArchive.cpp"
    "${lite_gl_source_dir}/UsdzArchive.hpp"
    "${lite_gl_source_dir}/VertexBuffer.cpp"
    "${lite_gl_source_dir}/VertexBuffer.hpp"
    "${lite_gl_source_dir}/gl/EglHeadless.h"
    "${lite_gl_source_dir}/gl/Font8x16.h"
    "${lite_gl_source_dir}/gl/GlApi.c"
    "${lite_gl_source_dir}/gl/GlApi.h"
    "${lite_gl_source_dir}/gl/GlLog.c"
    "${lite_gl_source_dir}/gl/GlLog.h"
    "${lite_gl_source_dir}/gl/Gpu.h"
    "${lite_gl_source_dir}/gl/GpuOpenGles.c"
    "${lite_gl_source_dir}/gl/Scene.h"
    "${lite_gl_source_dir}/gl/ShadersGles.h"
    "${lite_gl_source_dir}/gl/StbImageImplementation.c"
)
if(WIN32)
    list(APPEND lite_gl_sources "${lite_gl_source_dir}/gl/SdlHeadless.c")
else()
    list(APPEND lite_gl_sources "${lite_gl_source_dir}/gl/EglHeadless.c")
endif()

# GLSL programs are intentionally embedded as single C string constants. GCC
# supports their sizes but warns against the ISO C translation-limit minimum.
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    set_source_files_properties("${lite_gl_source_dir}/gl/GpuOpenGles.c"
        PROPERTIES COMPILE_OPTIONS "-Wno-overlength-strings"
    )
endif()

# The module holds GlConfig, which names the renderer library below. It links no renderer code, so a process
# that links it cannot bind the OVRTX C ABI names of another renderer library to this one.
isaacsim_add_module(
    NAME isaacsim.rendering.lite.gl
    EXPORT_HEADER isaacsim/rendering/lite/gl/Export.h
    EXPORT_MACRO ISAACSIM_RENDERING_LITE_GL_API
    PUBLIC_CPP_HEADERS
        isaacsim/rendering/lite/gl/GlConfig.hpp
    SOURCES
        src/GlConfig.cpp
        src/GlSettings.h
    PUBLIC_DEPENDENCIES isaacsim::rendering-registration
    PRIVATE_DEPENDENCIES isaacsim::common-interfaces isaacsim::common-system
)
target_include_directories(isaacsim-rendering-lite-gl PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")

# The renderer: an OVRTX C ABI library that the renderer participant of isaacsim.rendering.manager loads by path, with
# its symbols kept local, beside the module. It exports exactly the OVRTX C ABI functions in ovrtx_exports.txt, and
# binds its own calls to its own functions, so it renders beside other OVRTX C ABI libraries in one process. The
# provider core the renderer libraries share implements that ABI and reads the stage; the adapter in src/adapter
# implements the renderer functions the core calls with the OpenGL renderer in src/details.
set(isaacsim_rendering_lite_gl_exports "${CMAKE_CURRENT_SOURCE_DIR}/src/provider/ovrtx_exports.txt")
file(STRINGS "${isaacsim_rendering_lite_gl_exports}" isaacsim_rendering_lite_gl_export_names REGEX "^ovrtx_")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${isaacsim_rendering_lite_gl_exports}")
# The renderer's code, linked whole into the provider library below and into the C++ tests, which drive the adapter
# with a real OVStage. The provider core and the adapter call each other, so a static link resolves them as a group.
add_library(isaacsim-rendering-lite-gl-renderer STATIC
    src/adapter/DirectScene.cpp
    src/adapter/DirectScene.hpp
    src/adapter/Extensions.cpp
    src/adapter/RendererAdapter.cpp
    src/adapter/SceneMirror.cpp
    src/adapter/SceneMirror.hpp
    src/adapter/Worker.hpp
    src/GlSettings.h
    ${lite_gl_sources}
)
set_target_properties(isaacsim-rendering-lite-gl-renderer PROPERTIES POSITION_INDEPENDENT_CODE ON CXX_STANDARD 20)
if(WIN32)
    target_compile_definitions(isaacsim-rendering-lite-gl-renderer PUBLIC NUSD_DESKTOP_GL=1 _USE_MATH_DEFINES)
endif()
target_include_directories(isaacsim-rendering-lite-gl-renderer PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${lite_gl_source_dir}"
    "${CMAKE_CURRENT_SOURCE_DIR}/../../.."
)
# OVRTX also bundles OVStage headers. Prefer the selected OVStage package and use the same include classification so
# compiler system-path ordering agrees. The core's headers come without its archive, which each consumer links.
target_include_directories(isaacsim-rendering-lite-gl-renderer SYSTEM BEFORE PUBLIC
    "$<TARGET_PROPERTY:ovstage::ovstage,INTERFACE_INCLUDE_DIRECTORIES>"
    "$<TARGET_PROPERTY:ovrtx::ovrtx,INTERFACE_INCLUDE_DIRECTORIES>")
target_include_directories(isaacsim-rendering-lite-gl-renderer SYSTEM PUBLIC
    "$<TARGET_PROPERTY:isaacsim-rendering-provider-core,INTERFACE_INCLUDE_DIRECTORIES>")
target_compile_options(isaacsim-rendering-lite-gl-renderer PUBLIC
    "$<TARGET_PROPERTY:isaacsim-rendering-provider-core,INTERFACE_COMPILE_OPTIONS>")
add_dependencies(isaacsim-rendering-lite-gl-renderer isaacsim-rendering-provider-core)
target_link_libraries(isaacsim-rendering-lite-gl-renderer PUBLIC
    isaacsim::rendering-registration
    isaacsim::rendering-presentation
    isaacsim::common-frames
    isaacsim::common-interfaces
    isaacsim::common-logging
    isaacsim::common-ovstage
    isaacsim::usd-ovstage
    omni_client::client
    ovstage::ovstage
    stb::image
    murmurhash3::murmurhash3
    TBB::tbb
    Threads::Threads
    ${isaacsim_rendering_lite_gl_gl_dependencies}
    ${ISAACSIM_INSTRUMENTATION_TARGET}
)
# Only Windows creates its context and loads OpenGL through SDL3. Linux uses EGL and compiles no SDL3 call, but keeps
# the headers so the Windows-only sources can be checked with this target's Linux compile command.
if(WIN32)
    target_link_libraries(isaacsim-rendering-lite-gl-renderer PUBLIC SDL3::SDL3-shared)
else()
    target_link_libraries(isaacsim-rendering-lite-gl-renderer PUBLIC SDL3::Headers)
endif()

add_library(isaacsim-rendering-lite-gl-provider SHARED src/GlSettings.h)
get_target_property(isaacsim_rendering_lite_gl_output_dir isaacsim-rendering-lite-gl LIBRARY_OUTPUT_DIRECTORY)
get_target_property(isaacsim_rendering_lite_gl_install_rpath isaacsim-rendering-lite-gl INSTALL_RPATH)
# The version script, or the module definition file on Windows, limits the exports to the OVRTX C ABI.
set_target_properties(isaacsim-rendering-lite-gl-provider PROPERTIES
    LINKER_LANGUAGE CXX
    POSITION_INDEPENDENT_CODE ON
    NO_SONAME ON
    LIBRARY_OUTPUT_DIRECTORY "${isaacsim_rendering_lite_gl_output_dir}"
    RUNTIME_OUTPUT_DIRECTORY "${isaacsim_rendering_lite_gl_output_dir}"
    INSTALL_RPATH "${isaacsim_rendering_lite_gl_install_rpath}"
    INSTALL_REMOVE_ENVIRONMENT_RPATH YES
)
rendering_limit_provider_exports(isaacsim-rendering-lite-gl-provider isaacsim.rendering.lite.gl
    ${isaacsim_rendering_lite_gl_export_names})
if(WIN32)
    target_link_libraries(isaacsim-rendering-lite-gl-provider PRIVATE
        isaacsim-rendering-provider-core isaacsim-rendering-lite-gl-renderer)
    target_link_options(isaacsim-rendering-lite-gl-provider PRIVATE
        "/WHOLEARCHIVE:$<TARGET_FILE:isaacsim-rendering-provider-core>"
        "/WHOLEARCHIVE:$<TARGET_FILE:isaacsim-rendering-lite-gl-renderer>")
else()
    target_link_libraries(isaacsim-rendering-lite-gl-provider PRIVATE
        "$<LINK_LIBRARY:WHOLE_ARCHIVE,isaacsim-rendering-provider-core,isaacsim-rendering-lite-gl-renderer>")
endif()
# Build the renderer whenever the module builds, so GlConfig always names a library that exists.
add_dependencies(isaacsim-rendering-lite-gl isaacsim-rendering-lite-gl-provider)
# Ships beside the module, where GlConfig names it, in native installs and the wheel.
isaacsim_install_runtime_dependencies(
    MODULE isaacsim.rendering.lite.gl TARGETS isaacsim-rendering-lite-gl-provider
)

get_target_property(isaacsim_rendering_lite_gl_group isaacsim-rendering-lite-gl ISAACSIM_GROUP_NAME)
set(isaacsim_rendering_lite_gl_licenses "${ISAACSIM_LIBRARIES_DIR}/licenses")
# The renderer binary compiles in stb, and the Windows native install and wheel also carry SDL3.
isaacsim_add_notice(GROUP ${isaacsim_rendering_lite_gl_group} RUNTIME PYTHON
    FILE "${ISAACSIM_PUBLIC_DEPS_ROOT}/licenses/stb/LICENSE" NAME stb-LICENSE)
foreach(notice IN ITEMS LICENSE NOTICE)
    isaacsim_add_notice(GROUP ${isaacsim_rendering_lite_gl_group} RUNTIME PYTHON
        FILE "${ISAACSIM_PUBLIC_DEPS_ROOT}/licenses/murmurhash3/${notice}" NAME "murmurhash3-${notice}")
endforeach()
if(WIN32)
    isaacsim_add_notice(GROUP ${isaacsim_rendering_lite_gl_group} RUNTIME PYTHON
        FILE "${isaacsim_rendering_lite_gl_licenses}/SDL3-LICENSE.txt")
endif()
# OmniClient is native-only: the wheel does not carry it. The text file indexes the notices the archive holds.
set(isaacsim_rendering_lite_gl_omni_client_notices
    "${ISAACSIM_TARGET_DEPS_DIR}/omni_client_library/PACKAGE-LICENSES/omniverse client library-LICENSES")
foreach(extension IN ITEMS txt zip)
    isaacsim_add_notice(GROUP ${isaacsim_rendering_lite_gl_group} RUNTIME
        FILE "${isaacsim_rendering_lite_gl_omni_client_notices}.${extension}" NAME "OmniClient-LICENSES.${extension}")
endforeach()

if(WIN32)
    isaacsim_install_runtime_dependencies(
        MODULE isaacsim.rendering.lite.gl
        TARGETS SDL3::SDL3-shared
    )
endif()
# Native installs load the same oneTBB release from the OpenUSD runtime; the wheel carries its own copy.
isaacsim_install_runtime_dependencies(
    MODULE isaacsim.rendering.lite.gl
    TARGETS TBB::tbb
    NATIVE_OWNER isaacsim_usd
)
# The OpenUSD runtime declares this notice for the native copy; the wheel carries it with its own.
isaacsim_add_notice(GROUP ${isaacsim_rendering_lite_gl_group} PYTHON FILE "${ISAACSIM_ONETBB_NOTICE}")
set(isaacsim_rendering_lite_gl_dependency_owned_runtime
    omni_client::client
)
if(WIN32)
    isaacsim_install_runtime_dependencies(
        MODULE isaacsim.rendering.lite.gl
        TARGETS ovstage::ovstage isaacsim-ovstage-implementation
        NATIVE_ONLY
        NATIVE_OWNER isaacsim_usd
    )
endif()
isaacsim_install_runtime_dependencies(
    MODULE isaacsim.rendering.lite.gl
    TARGETS ${isaacsim_rendering_lite_gl_dependency_owned_runtime}
    NATIVE_ONLY
)
if(WIN32)
    isaacsim_add_runtime_directory(
        MODULE isaacsim.rendering.lite.gl
        SOURCE "${isaacsim_rendering_lite_gl_ovstage_runtime_dir}/plugins"
        DESTINATION plugins
        WINDOWS_BESIDE_MODULE
        NATIVE_ONLY
        NATIVE_OWNER isaacsim_usd
    )
    if(EXISTS "${isaacsim_rendering_lite_gl_ovstage_runtime_dir}/ovstage_usd_schemas")
        isaacsim_add_runtime_directory(
            MODULE isaacsim.rendering.lite.gl
            SOURCE "${isaacsim_rendering_lite_gl_ovstage_runtime_dir}/ovstage_usd_schemas"
            DESTINATION ovstage_usd_schemas
            WINDOWS_BESIDE_MODULE
            NATIVE_ONLY
            NATIVE_OWNER isaacsim_usd
        )
    endif()
endif()

isaacsim_add_cpp_tests(
    MODULE isaacsim.rendering.lite.gl
    SOURCES
        tests/cpp/TestAssetReader.cpp
        tests/cpp/TestBatchPathIdentity.cpp
        tests/cpp/TestCameraFrustum.cpp
        tests/cpp/TestCullingBounds.cpp
        tests/cpp/TestSpatialIndex.cpp
        tests/cpp/TestMeshClassification.cpp
        tests/cpp/TestMeshSoup.cpp
        tests/cpp/TestMeshTransforms.cpp
        tests/cpp/TestGlConfig.cpp
        tests/cpp/TestProvider.cpp
        tests/cpp/TestSceneMirror.cpp
        tests/cpp/TestSkinning.cpp
        tests/cpp/TestTextureContentHash.cpp
        tests/cpp/TestTransformJournals.cpp
        tests/cpp/TestUsdzArchiveCache.cpp
        tests/cpp/TestVertexBuffer.cpp
    DEPENDENCIES
        murmurhash3::murmurhash3
        ovstage::ovstage
        Threads::Threads
        isaacsim::common-array
        isaacsim::common-frames
        isaacsim::common-system
        ${ISAACSIM_INSTRUMENTATION_TARGET}
        isaacsim::common-ovstage
        isaacsim::usd-ovstage
    LABELS lite.gl
)

# The provider test loads the renderer library by path, with its symbols kept local, as renderers do.
if(TARGET tests-isaacsim-rendering-lite-gl)
    # The detail tests exercise renderer internals, and the scene mirror and direct-publication tests drive the adapter
    # with a real OVStage and GL renderer, all from the renderer archive. The provider core and the adapter call each
    # other, so a static link resolves them as a group.
    set_property(TARGET tests-isaacsim-rendering-lite-gl PROPERTY CXX_STANDARD 20)
    # Under C++20, the provider test's intended calls to deprecated OVRTX entry points warn.
    if(MSVC)
        set_source_files_properties(tests/cpp/TestProvider.cpp PROPERTIES COMPILE_OPTIONS "/wd4996")
    elseif(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        set_source_files_properties(tests/cpp/TestProvider.cpp
            PROPERTIES COMPILE_OPTIONS "-Wno-deprecated-declarations")
    endif()
    if(WIN32)
        target_link_libraries(tests-isaacsim-rendering-lite-gl PRIVATE
            isaacsim-rendering-provider-core isaacsim-rendering-lite-gl-renderer)
    else()
        target_link_libraries(tests-isaacsim-rendering-lite-gl PRIVATE
            "$<LINK_GROUP:RESCAN,isaacsim-rendering-provider-core,isaacsim-rendering-lite-gl-renderer>")
    endif()
    target_include_directories(tests-isaacsim-rendering-lite-gl PRIVATE
        "${lite_gl_source_dir}"
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
    )
    target_include_directories(tests-isaacsim-rendering-lite-gl SYSTEM BEFORE PRIVATE
        "$<TARGET_PROPERTY:ovstage::ovstage,INTERFACE_INCLUDE_DIRECTORIES>"
        "$<TARGET_PROPERTY:ovrtx::ovrtx,INTERFACE_INCLUDE_DIRECTORIES>")
    add_dependencies(tests-isaacsim-rendering-lite-gl isaacsim-rendering-lite-gl-provider)
    if(WIN32)
        # The test loads the OpenGL renderer library at run time, beside the staged module, so stage the DLLs that
        # library links too; linking the module stages only the module's own.
        add_custom_command(TARGET tests-isaacsim-rendering-lite-gl POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "$<TARGET_RUNTIME_DLLS:isaacsim-rendering-lite-gl-provider>"
                "$<TARGET_FILE_DIR:tests-isaacsim-rendering-lite-gl>"
            COMMAND_EXPAND_LISTS
        )
    endif()
    if(NOT WIN32)
        target_sources(tests-isaacsim-rendering-lite-gl PRIVATE tests/cpp/TestEglHeadless.cpp)
        target_link_libraries(tests-isaacsim-rendering-lite-gl PRIVATE rendering::EGL)
    endif()
    target_link_libraries(tests-isaacsim-rendering-lite-gl PRIVATE omni_client::client ${CMAKE_DL_LIBS})
    if(WIN32)
        set_property(TEST tests-isaacsim-rendering-lite-gl APPEND PROPERTY ENVIRONMENT_MODIFICATION
            "PATH=path_list_prepend:$<TARGET_FILE_DIR:omni_client::client>"
        )
    endif()
endif()

# The renderer publishes through usd-ovstage; native test hosts need the OpenUSD runtime that bindings preload.
if(TARGET tests-isaacsim-rendering-lite-gl AND TARGET isaacsim::usd-openusd-standalone)
    target_link_libraries(tests-isaacsim-rendering-lite-gl PRIVATE isaacsim::usd-openusd-standalone)
endif()

# Transform journal checks count OpenGL's per-render profiling modes. OpenGL reads its profiling setting once per process,
# so each check runs the selected cases in a fresh process with profiling enabled.
if(TEST tests-isaacsim-rendering-lite-gl)
    get_property(opengl_test_environment TEST tests-isaacsim-rendering-lite-gl PROPERTY ENVIRONMENT_MODIFICATION)
    foreach(journal_check IN ITEMS Camera Sparse)
        string(TOLOWER "${journal_check}" journal_check_name)
        set(journal_test tests-isaacsim-rendering-lite-gl-${journal_check_name}-journal)
        add_test(NAME ${journal_test}
            COMMAND "${CMAKE_COMMAND}"
                "-DTEST_EXECUTABLE=$<TARGET_FILE:tests-isaacsim-rendering-lite-gl>"
                -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/Check${journal_check}Journal.cmake"
        )
        if(opengl_test_environment)
            set_property(TEST ${journal_test} PROPERTY ENVIRONMENT_MODIFICATION "${opengl_test_environment}")
        endif()
    endforeach()
    set_tests_properties(tests-isaacsim-rendering-lite-gl-camera-journal PROPERTIES
        LABELS "unit;cpp;isaacsim.rendering.lite.gl;lite.gl"
        TIMEOUT 90
    )
    set_tests_properties(tests-isaacsim-rendering-lite-gl-sparse-journal PROPERTIES
        LABELS "unit;cpp;isaacsim.rendering.lite.gl;lite.gl"
        # Each GPU subprocess has a 60-second deadline and takes seconds; allow several deadlines plus overhead.
        TIMEOUT 480
    )
    if(NOT WIN32)
        # The shared EGL display case also runs in a fresh process: in the full suite it reuses the Mesa display the
        # forced software case leaves shared, and here it uses the display that device selection picks, such as a GPU's.
        add_test(NAME tests-isaacsim-rendering-lite-gl-egl-display
            COMMAND $<TARGET_FILE:tests-isaacsim-rendering-lite-gl> "--test-case=*terminates the shared display*")
        set_tests_properties(tests-isaacsim-rendering-lite-gl-egl-display PROPERTIES
            LABELS "unit;cpp;isaacsim.rendering.lite.gl;lite.gl"
            # A filter that matches no case passes with "0 test cases", so require the one case to run and pass.
            PASS_REGULAR_EXPRESSION "test cases: +1 \\| +1 passed"
            TIMEOUT 60
        )
        if(opengl_test_environment)
            set_property(TEST tests-isaacsim-rendering-lite-gl-egl-display
                PROPERTY ENVIRONMENT_MODIFICATION "${opengl_test_environment}")
        endif()
    endif()

    # The native instance placement cases, run against the Vulkan provider, hold both libraries to the same
    # placement: by each instance proxy's own world, which later edits of the prototype's prims leave unchanged. The
    # provider's path is a generator expression, so the order in which opengl and vulkan are added does not matter.
    if(rendering_build_lite_vk)
        # Building OpenGL's tests builds the provider the test loads, so it never runs against a stale one.
        add_dependencies(tests-isaacsim-rendering-lite-gl isaacsim-rendering-lite-vk-provider)
        set(instance_placement_test tests-isaacsim-rendering-lite-gl-lite-vk-instance-placement)
        set(instance_placement_cases
            "Keeps a producer's instance proxy pose across a complete scene read"
            "A journal for an instance proxy row moves it on both paths"
            "A baseline instance proxy pose newer than its populated prototype local places the proxy"
            "A prototype transform change leaves its instances where their proxies' worlds place them"
            "An instance root move after a prototype transform change moves its proxies like a new renderer"
            "Certified journal windows move instance proxy bodies like a new renderer"
            "Certified journal windows move several bodies and the instances below them like a new renderer"
        )
        string(JOIN "," instance_placement_cases ${instance_placement_cases})
        add_test(NAME ${instance_placement_test}
            COMMAND $<TARGET_FILE:tests-isaacsim-rendering-lite-gl> "--test-case=${instance_placement_cases}")
        # The cases render through the Vulkan provider, not the OpenGL renderer, so they take Vulkan's renderer lock
        # instead of the Windows RUN_SERIAL that tests/TestScheduling.cmake gives OpenGL's GL entry points.
        set_tests_properties(${instance_placement_test} PROPERTIES
            LABELS "unit;cpp;isaacsim.rendering.lite.gl;lite.gl;isaacsim.rendering.lite.vk"
            ENVIRONMENT "ISAACSIM_TEST_RENDERER_LIBRARY=$<TARGET_FILE:isaacsim-rendering-lite-vk-provider>"
            RESOURCE_LOCK ovrtx_renderer
            TIMEOUT 300
        )
        if(opengl_test_environment)
            set_property(TEST ${instance_placement_test} PROPERTY ENVIRONMENT_MODIFICATION "${opengl_test_environment}")
        endif()
    endif()
endif()

if(BUILD_TESTING)
    # The provider exports exactly the functions of ovrtx_exports.txt (tests-abi-isaacsim-rendering-lite-gl-provider),
    # which are those of the pinned RTX renderer library.
    isaacsim_add_exported_symbol_test(NAME tests-abi-isaacsim-rendering-lite-gl-rtx
        BINARY "$<TARGET_FILE:ovrtx::ovrtx>"
        SYMBOLS_FILE "${isaacsim_rendering_lite_gl_exports}"
        SYMBOL_PREFIX ovrtx_
        LABELS isaacsim.rendering.lite.gl
    )
endif()

isaacsim_add_nanobind(
    MODULE isaacsim.rendering.lite.gl
    SOURCES bindings/python/Bindings.cpp
    STUB_PRELOADS
        isaacsim.rendering.registration
)
isaacsim_add_python_tests(MODULE isaacsim.rendering.lite.gl REQUIRES_BINDINGS)

include("${CMAKE_CURRENT_SOURCE_DIR}/tests/TestScheduling.cmake")
