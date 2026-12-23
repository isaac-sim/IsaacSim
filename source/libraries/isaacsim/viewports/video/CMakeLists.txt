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

find_package(LibDataChannel CONFIG REQUIRED)
find_path(isaacsim_viewports_video_vpx_include vpx/vpx_encoder.h
    PATHS "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}" NO_DEFAULT_PATH REQUIRED)
find_path(isaacsim_viewports_video_nvenc_include ffnvcodec/nvEncodeAPI.h
    PATHS "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}" NO_DEFAULT_PATH REQUIRED)
find_library(isaacsim_viewports_video_vpx NAMES vpx
    PATHS "${ISAACSIM_PUBLIC_DEPS_NATIVE_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)

# Upstream's MSVC build produces a static library; Linux uses the pinned shared package.
set(video_runtime_targets LibDataChannel::LibDataChannel)
if(WIN32)
    add_library(isaacsim-viewports-video-vpx STATIC IMPORTED)
    set_target_properties(isaacsim-viewports-video-vpx PROPERTIES IMPORTED_LOCATION "${isaacsim_viewports_video_vpx}")
else()
    isaacsim_add_shared_runtime_import(isaacsim-viewports-video-vpx LIBRARY "${isaacsim_viewports_video_vpx}")
    list(APPEND video_runtime_targets isaacsim-viewports-video-vpx)
endif()
set_target_properties(isaacsim-viewports-video-vpx PROPERTIES
    INTERFACE_INCLUDE_DIRECTORIES "${isaacsim_viewports_video_vpx_include}")
add_library(isaacsim-viewports-video-nvenc INTERFACE IMPORTED)
set_target_properties(isaacsim-viewports-video-nvenc PROPERTIES
    INTERFACE_INCLUDE_DIRECTORIES "${isaacsim_viewports_video_nvenc_include}")

isaacsim_add_module(
    NAME isaacsim.viewports.video
    EXPORT_HEADER isaacsim/viewports/video/Export.h
    EXPORT_MACRO ISAACSIM_VIEWPORTS_VIDEO_API
    PUBLIC_CPP_HEADERS isaacsim/viewports/video/VideoEncoder.hpp isaacsim/viewports/video/WebRtcSession.hpp
    SOURCES src/VideoEncoder.cpp src/WebRtcSession.cpp
    PUBLIC_DEPENDENCIES isaacsim::viewports-manager
    PRIVATE_DEPENDENCIES isaacsim::common-array isaacsim::common-cuda isaacsim::common-system isaacsim-cuda-headers
        isaacsim-viewports-video-vpx isaacsim-viewports-video-nvenc LibDataChannel::LibDataChannel Threads::Threads
)

isaacsim_add_instrumentation(MODULE isaacsim.viewports.video RUNTIME_OWNER isaacsim_common)
# The native tests drive a libdatachannel receiver against WebRtcSession and probe CUDA for NVENC input.
isaacsim_add_cpp_tests(MODULE isaacsim.viewports.video SOURCES tests/cpp/TestVideo.cpp
    DEPENDENCIES isaacsim::common-array isaacsim::common-cuda LibDataChannel::LibDataChannel)
isaacsim_install_runtime_dependencies(MODULE isaacsim.viewports.video
    TARGETS ${video_runtime_targets})

# Package only the pinned CPU codec and native WebRTC transport dependency closure.
# NVENC and CUDA driver libraries are loaded from the host NVIDIA driver at runtime.
set(video_binaries)
foreach(target IN LISTS video_runtime_targets)
    get_target_property(location ${target} IMPORTED_LOCATION)
    if(NOT location)
        get_target_property(location ${target} IMPORTED_LOCATION_RELEASE)
    endif()
    if(NOT location)
        message(FATAL_ERROR "Missing pinned video runtime for ${target}")
    endif()
    list(APPEND video_binaries "${location}")
endforeach()
if(WIN32)
    set(video_runtime_directory "${ISAACSIM_PUBLIC_DEPS_NATIVE_ROOT}/bin")
else()
    set(video_runtime_directory "${ISAACSIM_PUBLIC_DEPS_NATIVE_ROOT}/lib")
endif()
execute_process(
    COMMAND "${CMAKE_COMMAND}" "-DBINARIES=${video_binaries}" "-DDIRECTORY=${video_runtime_directory}"
        "-DPREFIX=${ISAACSIM_PUBLIC_DEPS_ROOT}" "-DOUTPUT=${CMAKE_CURRENT_BINARY_DIR}/video-runtime.txt"
        "-DCMAKE_GET_RUNTIME_DEPENDENCIES_PLATFORM=${CMAKE_GET_RUNTIME_DEPENDENCIES_PLATFORM}"
        "-DCMAKE_GET_RUNTIME_DEPENDENCIES_TOOL=${CMAKE_GET_RUNTIME_DEPENDENCIES_TOOL}"
        "-DCMAKE_GET_RUNTIME_DEPENDENCIES_COMMAND=${CMAKE_GET_RUNTIME_DEPENDENCIES_COMMAND}"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/ResolveRuntime.cmake"
    COMMAND_ERROR_IS_FATAL ANY
)
file(READ "${CMAKE_CURRENT_BINARY_DIR}/video-runtime.txt" video_payloads)
get_property(cxx_runtime_sonames GLOBAL PROPERTY ISAACSIM_CXX_RUNTIME_SONAMES)
foreach(payload IN LISTS video_payloads)
    get_filename_component(soname "${payload}" NAME)
    # isaacsim_common, a dependency of this distribution, ships the C++ runtime.
    if(soname IN_LIST cxx_runtime_sonames)
        continue()
    endif()
    # The resolved name is the one the loader requested, so it is the SONAME as is. It cannot be derived from the
    # file name as isaacsim_add_shared_runtime_import does: libsrtp2's SONAME keeps its full version.
    string(MAKE_C_IDENTIFIER "${soname}" identifier)
    set(target "isaacsim-viewports-video-runtime-${identifier}")
    add_library(${target} SHARED IMPORTED)
    file(REAL_PATH "${payload}" payload_real_path)
    set_target_properties(${target} PROPERTIES IMPORTED_LOCATION "${payload_real_path}")
    if(NOT WIN32)
        set_target_properties(${target} PROPERTIES IMPORTED_SONAME "${soname}")
    endif()
    isaacsim_install_runtime_dependencies(MODULE isaacsim.viewports.video TARGETS ${target})
endforeach()

# Register bindings after the complete runtime payload so wheels include the codecs.
isaacsim_add_nanobind(MODULE isaacsim.viewports.video SOURCES bindings/python/Bindings.cpp
    STUB_PRELOADS isaacsim.viewports.manager)
isaacsim_add_python_tests(MODULE isaacsim.viewports.video REQUIRES_BINDINGS)
