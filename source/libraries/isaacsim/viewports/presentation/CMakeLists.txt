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

find_package(PNG REQUIRED)
find_package(ZLIB REQUIRED)
find_package(libjpeg-turbo CONFIG REQUIRED)
isaacsim_add_module(
    NAME isaacsim.viewports.presentation
    EXPORT_HEADER isaacsim/viewports/presentation/Export.h
    EXPORT_MACRO ISAACSIM_VIEWPORTS_PRESENTATION_API
    PUBLIC_CPP_HEADERS
        isaacsim/viewports/presentation/FrameEncoder.hpp
        isaacsim/viewports/presentation/NvJpegEncoder.hpp
        isaacsim/viewports/presentation/Presentation.hpp
        isaacsim/viewports/presentation/LocalTextureServer.hpp
        isaacsim/viewports/presentation/SharedFrameBuffer.hpp
    SOURCES
        src/FrameEncoder.cpp
        src/NvJpegEncoder.cpp
        src/Presentation.cpp
        src/LocalTextureServer.cpp
        src/SharedFrameBuffer.cpp
    PUBLIC_DEPENDENCIES isaacsim::common-array isaacsim::viewports-manager
    PRIVATE_DEPENDENCIES
        isaacsim::common-cuda
        isaacsim::common-exceptions
        isaacsim::common-system
        PNG::PNG
        libjpeg-turbo::turbojpeg
        Threads::Threads
)

isaacsim_add_instrumentation(MODULE isaacsim.viewports.presentation RUNTIME_OWNER isaacsim_common)
isaacsim_add_cpp_tests(MODULE isaacsim.viewports.presentation SOURCES tests/cpp/TestPresentation.cpp
    DEPENDENCIES isaacsim::common-cuda isaacsim::common-system)
if(TARGET tests-isaacsim-viewports-presentation)
    # A stand-in for nvJPEG and the CUDA runtime, so the encoder's own logic is tested without either library.
    set(fake_nvjpeg tests-isaacsim-viewports-presentation-fake-nvjpeg)
    add_library(${fake_nvjpeg} SHARED tests/cpp/FakeNvJpeg.cpp)
    isaacsim_apply_build_options(${fake_nvjpeg})
    set_target_properties(${fake_nvjpeg} PROPERTIES
        LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/fake-nvjpeg"
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/fake-nvjpeg"
    )
    # The stand-in loads the CUDA driver at run time to report the current device.
    target_link_libraries(${fake_nvjpeg} PRIVATE ${CMAKE_DL_LIBS})
    add_dependencies(tests-isaacsim-viewports-presentation ${fake_nvjpeg})
    set_property(TEST tests-isaacsim-viewports-presentation APPEND PROPERTY ENVIRONMENT
        "ISAACSIM_TEST_FAKE_NVJPEG_LIBRARY=$<TARGET_FILE:${fake_nvjpeg}>")
endif()

# FindPNG and FindZLIB expose UNKNOWN imported targets. Declare their shared runtime payloads explicitly so installed
# SDKs and wheels keep the loader's SONAME spelling.
isaacsim_add_shared_runtime_import(isaacsim-viewports-png-runtime
    LIBRARY "${PNG_LIBRARY_RELEASE}" WINDOWS_NAMES libpng16.dll png16.dll)
# Select the exact DLL imported by the locked Windows libpng.
isaacsim_add_shared_runtime_import(isaacsim-viewports-zlib-runtime
    LIBRARY "${ZLIB_LIBRARY_RELEASE}" WINDOWS_NAMES zlib.dll)
isaacsim_install_runtime_dependencies(
    MODULE isaacsim.viewports.presentation
    TARGETS isaacsim-viewports-png-runtime isaacsim-viewports-zlib-runtime libjpeg-turbo::turbojpeg
)

# Register bindings after the complete runtime payload so wheels include the codecs.
isaacsim_add_nanobind(MODULE isaacsim.viewports.presentation SOURCES bindings/python/Bindings.cpp
    STUB_PRELOADS isaacsim.viewports.manager)
isaacsim_add_python_tests(MODULE isaacsim.viewports.presentation REQUIRES_BINDINGS)
if(TARGET tests-isaacsim-viewports-presentation-fake-nvjpeg AND TEST tests-python-isaacsim-viewports-presentation)
    add_dependencies(stage-isaacsim-viewports-presentation-python-tests tests-isaacsim-viewports-presentation-fake-nvjpeg)
    set_property(TEST tests-python-isaacsim-viewports-presentation APPEND PROPERTY ENVIRONMENT
        "ISAACSIM_TEST_FAKE_NVJPEG_LIBRARY=$<TARGET_FILE:tests-isaacsim-viewports-presentation-fake-nvjpeg>")
endif()
