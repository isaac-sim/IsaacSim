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

# The module compiles against the OVRTX C ABI headers (ovrtx::ovrtx, imported by the rendering group) and loads the
# renderer library that a ProviderConfig names at runtime, so it neither bundles nor links against any renderer library.
# The tests render with that runtime.

isaacsim_add_module(
    NAME isaacsim.rendering.manager
    EXPORT_HEADER isaacsim/rendering/manager/Export.h
    EXPORT_MACRO ISAACSIM_RENDERING_MANAGER_API
    PUBLIC_CPP_HEADERS
        isaacsim/rendering/manager/Frame.hpp
        isaacsim/rendering/manager/Renderer.hpp
        isaacsim/rendering/manager/StageRenderer.hpp
    SOURCES
        src/AsyncPresentation.cpp
        src/AsyncPresentation.hpp
        src/Frame.cpp
        src/FramePublication.hpp
        src/GpuPresentation.cpp
        src/GpuPresentation.hpp
        src/ImportImage.cpp
        src/InputWindow.hpp
        src/Pick.hpp
        src/ProviderBackend.cpp
        src/Renderer.cpp
        src/RendererBackend.hpp
        src/RendererInputs.hpp
        src/StageRenderer.cpp
    PUBLIC_DEPENDENCIES
        isaacsim::common-frames
        isaacsim::common-array
        isaacsim::common-interfaces
        isaacsim::common-ovstage
        isaacsim::rendering-registration
    PRIVATE_DEPENDENCIES
        isaacsim::rendering-presentation
        isaacsim::common-logging
        isaacsim::usd-ovstage
        isaacsim::common-cuda
        isaacsim::common-system
        isaacsim-cuda-headers
)

isaacsim_add_instrumentation(MODULE isaacsim.rendering.manager RUNTIME_OWNER isaacsim_common)
target_include_directories(isaacsim-rendering-manager PRIVATE
    "$<TARGET_PROPERTY:ovrtx::ovrtx,INTERFACE_INCLUDE_DIRECTORIES>"
)
# The provider core's extension tables (ovr/extensions.h of the patched renderer source), which follow the renderer
# source's own conventions, so include them as system headers, outside the repository's code checks.
target_include_directories(isaacsim-rendering-manager SYSTEM PRIVATE "${rendering_renderer_source}/include")

if(LINUX)
    # Native export resolves EGL and CUDA lazily, keeping both optional at module-load time.
    if(NOT EXISTS "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}/EGL/egl.h" OR
       NOT EXISTS "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}/EGL/eglext.h" OR
       NOT EXISTS "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}/GL/glcorearb.h"
    )
        message(FATAL_ERROR
            "isaacsim.rendering.manager requires the Pixi-locked EGL and OpenGL headers at "
            "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}. Run the library build without --no-pull."
        )
    endif()
    target_include_directories(isaacsim-rendering-manager PRIVATE "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}")
endif()

isaacsim_add_nanobind(
    MODULE isaacsim.rendering.manager
    SOURCES bindings/python/Bindings.cpp
    # Common registers IParticipant; registration owns ProviderConfig.
    STUB_PRELOADS
        isaacsim.common.exceptions
        isaacsim.common.interfaces
        isaacsim.rendering.registration
)

isaacsim_add_cpp_tests(
    MODULE isaacsim.rendering.manager
    SOURCES
        tests/cpp/TestAsyncPresentation.cpp
        tests/cpp/TestDmaBufOutput.cpp
        tests/cpp/TestFrame.cpp
        tests/cpp/TestInputWindow.cpp
        tests/cpp/TestRenderer.cpp
        tests/cpp/OtherSettings.cpp
    DEPENDENCIES
        isaacsim::common-cuda
        ${ISAACSIM_INSTRUMENTATION_TARGET}
        isaacsim::context-local
        isaacsim::simulation
        isaacsim::usd-ovstage
        isaacsim-cuda-headers
        Threads::Threads
)
if(TARGET tests-isaacsim-rendering-manager)
    # Native hosts need the OpenUSD runtime that Python bindings preload on import.
    if(TARGET isaacsim::usd-openusd-standalone)
        target_link_libraries(tests-isaacsim-rendering-manager PRIVATE isaacsim::usd-openusd-standalone)
    endif()
    target_include_directories(tests-isaacsim-rendering-manager PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
    target_include_directories(tests-isaacsim-rendering-manager SYSTEM PRIVATE "${rendering_renderer_source}/include")
    # The image import is module-private; the test compiles its own copy instead of an exported symbol.
    target_sources(tests-isaacsim-rendering-manager PRIVATE
        src/ImportImage.cpp
        src/GpuPresentation.cpp
        src/AsyncPresentation.cpp
    )
    target_link_libraries(tests-isaacsim-rendering-manager PRIVATE
        isaacsim::common-logging isaacsim::common-system isaacsim::rendering-presentation
    )
    if(LINUX)
        # Test readback uses EGL directly; the production renderer has no EGL link dependency.
        rendering_import_public_library(EGL)
        target_link_libraries(tests-isaacsim-rendering-manager PRIVATE rendering::EGL)
    endif()
    target_include_directories(tests-isaacsim-rendering-manager PRIVATE
        "$<TARGET_PROPERTY:ovrtx::ovrtx,INTERFACE_INCLUDE_DIRECTORIES>"
    )
    set_property(TEST tests-isaacsim-rendering-manager APPEND PROPERTY ENVIRONMENT
        "ISAACSIM_FULL_RTX_LIBRARY=$<TARGET_FILE:ovrtx::ovrtx>"
    )

    if(LINUX)
        # A renderer library that links the real one and counts renderers created and destroyed, so a test can tell
        # whether a closed renderer was taken over. Its other entry points resolve to the real library.
        set(renderer_counts tests-isaacsim-rendering-manager-renderer-counts)
        add_library(${renderer_counts} SHARED tests/cpp/RendererCounts.cpp)
        target_include_directories(${renderer_counts} PRIVATE
            "$<TARGET_PROPERTY:ovrtx::ovrtx,INTERFACE_INCLUDE_DIRECTORIES>"
        )
        # The library references no renderer symbol directly, so keep the dependency that resolves them.
        target_link_libraries(${renderer_counts} PRIVATE
            "-Wl,--no-as-needed"
            "$<TARGET_FILE:ovrtx::ovrtx>"
            "-Wl,--as-needed"
            ${CMAKE_DL_LIBS}
        )
        set_target_properties(${renderer_counts} PROPERTIES
            LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/renderer-counts"
            BUILD_RPATH "$<TARGET_FILE_DIR:ovrtx::ovrtx>"
        )
        add_dependencies(tests-isaacsim-rendering-manager ${renderer_counts})
        set(named_library_test tests-isaacsim-rendering-manager-named-library)
        add_test(
            NAME ${named_library_test}
            COMMAND tests-isaacsim-rendering-manager
                "--test-case=a renderer library that forwards to the RTX one keeps its own entry points"
        )
        set_tests_properties(${named_library_test} PROPERTIES
            ENVIRONMENT
                "ISAACSIM_FULL_RTX_LIBRARY=$<TARGET_FILE:ovrtx::ovrtx>;\
ISAACSIM_TEST_NAMED_RENDERER_COUNTS=$<TARGET_FILE:${renderer_counts}>"
            WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
            LABELS "unit;cpp;isaacsim.rendering.manager"
            RESOURCE_LOCK ovrtx_renderer
            FAIL_REGULAR_EXPRESSION "test cases: +0 \\|"
        )
        set(renderer_reuse_test tests-isaacsim-rendering-manager-renderer-reuse)
        add_test(
            NAME ${renderer_reuse_test}
            COMMAND tests-isaacsim-rendering-manager "--test-case=closed renderers are taken over by the next world"
        )
        set_tests_properties(${renderer_reuse_test} PROPERTIES
            ENVIRONMENT "ISAACSIM_FULL_RTX_LIBRARY=$<TARGET_FILE:${renderer_counts}>;ISAACSIM_TEST_RENDERER_COUNTS=1"
            WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
            LABELS "unit;cpp;isaacsim.rendering.manager"
            RESOURCE_LOCK ovrtx_renderer
            # A renamed case would otherwise match nothing and pass.
            FAIL_REGULAR_EXPRESSION "test cases: +0 \\|"
        )

        # A renderer library that links the real one and adds a counting ovrtx.raster.input_window.v1 table, so tests
        # can tell which input starts a renderer declares. Its other entry points resolve to the real library.
        set(input_window tests-isaacsim-rendering-manager-input-window)
        add_library(${input_window} SHARED tests/cpp/InputWindowLibrary.cpp)
        target_include_directories(${input_window} PRIVATE
            "$<TARGET_PROPERTY:ovrtx::ovrtx,INTERFACE_INCLUDE_DIRECTORIES>"
        )
        target_include_directories(${input_window} SYSTEM PRIVATE "${rendering_renderer_source}/include")
        # The library references renderer symbols that it does not replace, so keep the dependency that resolves them.
        target_link_libraries(${input_window} PRIVATE
            "-Wl,--no-as-needed"
            "$<TARGET_FILE:ovrtx::ovrtx>"
            "-Wl,--as-needed"
            ${CMAKE_DL_LIBS}
        )
        set_target_properties(${input_window} PROPERTIES
            LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/input-window"
            BUILD_RPATH "$<TARGET_FILE_DIR:ovrtx::ovrtx>"
        )
        add_dependencies(tests-isaacsim-rendering-manager ${input_window})
        set(input_window_test tests-isaacsim-rendering-manager-input-window)
        add_test(
            NAME ${input_window_test}
            COMMAND tests-isaacsim-rendering-manager "--test-suite=Renderer input-window declarations"
        )
        set_tests_properties(${input_window_test} PROPERTIES
            ENVIRONMENT
                "ISAACSIM_FULL_RTX_LIBRARY=$<TARGET_FILE:ovrtx::ovrtx>;\
ISAACSIM_TEST_INPUT_WINDOW_LIBRARY=$<TARGET_FILE:${input_window}>"
            WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
            LABELS "unit;cpp;isaacsim.rendering.manager"
            RESOURCE_LOCK ovrtx_renderer
            FAIL_REGULAR_EXPRESSION "test cases: +0 \\|"
        )

        # A renderer library that links the real one and adds the DMA-BUF output extension, exporting memfd images, so
        # tests can present natively from a library that exports its own images. Its other entry points resolve to
        # the real library.
        set(dma_buf_output tests-isaacsim-rendering-manager-dma-buf-output)
        add_library(${dma_buf_output} SHARED tests/cpp/DmaBufOutputLibrary.cpp)
        target_include_directories(${dma_buf_output} PRIVATE
            "$<TARGET_PROPERTY:ovrtx::ovrtx,INTERFACE_INCLUDE_DIRECTORIES>"
            "$<TARGET_PROPERTY:isaacsim-rendering-registration,INTERFACE_INCLUDE_DIRECTORIES>"
        )
        target_include_directories(${dma_buf_output} SYSTEM PRIVATE "${rendering_renderer_source}/include")
        # The library references renderer symbols that it does not replace, so keep the dependency that resolves them.
        target_link_libraries(${dma_buf_output} PRIVATE
            "-Wl,--no-as-needed"
            "$<TARGET_FILE:ovrtx::ovrtx>"
            "-Wl,--as-needed"
            ${CMAKE_DL_LIBS}
        )
        set_target_properties(${dma_buf_output} PROPERTIES
            LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/dma-buf-output"
            BUILD_RPATH "$<TARGET_FILE_DIR:ovrtx::ovrtx>"
        )
        add_dependencies(tests-isaacsim-rendering-manager ${dma_buf_output})
        # Each entry runs one suite in its own process, since the library reads its configuration when it loads.
        function(isaacsim_add_dma_buf_output_test name suite)
            string(JOIN ";" configuration ${ARGN})
            add_test(NAME tests-isaacsim-rendering-manager-${name} COMMAND tests-isaacsim-rendering-manager
                "--test-suite=${suite}")
            set_tests_properties(tests-isaacsim-rendering-manager-${name} PROPERTIES
                ENVIRONMENT
                    "ISAACSIM_FULL_RTX_LIBRARY=$<TARGET_FILE:ovrtx::ovrtx>;\
ISAACSIM_TEST_DMA_BUF_OUTPUT_LIBRARY=$<TARGET_FILE:${dma_buf_output}>;${configuration}"
                WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
                LABELS "unit;cpp;isaacsim.rendering.manager"
                RESOURCE_LOCK ovrtx_renderer
                FAIL_REGULAR_EXPRESSION "test cases: +0 \\|"
            )
        endfunction()
        isaacsim_add_dma_buf_output_test(dma-buf-output "Renderer DMA-BUF output extension")
        # The library offers its table only once a renderer exists.
        isaacsim_add_dma_buf_output_test(dma-buf-output-late "Renderer DMA-BUF output offered after initialization"
            ISAACSIM_TEST_DMA_BUF_OUTPUT_LATE=1)
        # The renderer's own table, which the manager presents with Isaac Sim's records.
        isaacsim_add_dma_buf_output_test(dma-buf-output-raster "Renderer DMA-BUF output extension"
            ISAACSIM_TEST_DMA_BUF_OUTPUT_TABLE=raster)
        isaacsim_add_dma_buf_output_test(dma-buf-output-raster-late
            "Renderer DMA-BUF output offered after initialization"
            ISAACSIM_TEST_DMA_BUF_OUTPUT_TABLE=raster ISAACSIM_TEST_DMA_BUF_OUTPUT_LATE=1)
        # The renderer's table, offered only once a second renderer exists.
        isaacsim_add_dma_buf_output_test(dma-buf-output-second-renderer
            "Renderer DMA-BUF output offered to a later renderer"
            ISAACSIM_TEST_DMA_BUF_OUTPUT_TABLE=raster ISAACSIM_TEST_DMA_BUF_OUTPUT_LATE=second)
        # Both tables, Isaac Sim's only once a renderer exists.
        isaacsim_add_dma_buf_output_test(dma-buf-output-preferred-late
            "Renderer preferred DMA-BUF output offered after initialization"
            ISAACSIM_TEST_DMA_BUF_OUTPUT_TABLE=both ISAACSIM_TEST_DMA_BUF_OUTPUT_LATE=isaacsim)
        # A provider built from the renderer source without a DMA-BUF table, as Vulkan and OpenGL outside Linux.
        isaacsim_add_dma_buf_output_test(raster-provider "Renderer raster provider without DMA-BUF output"
            ISAACSIM_TEST_DMA_BUF_OUTPUT_TABLE=none ISAACSIM_TEST_DMA_BUF_OUTPUT_RASTER_PROVIDER=1)
        isaacsim_add_dma_buf_output_test(raster-provider-late "Renderer raster provider with a late DMA-BUF output"
            ISAACSIM_TEST_DMA_BUF_OUTPUT_TABLE=raster ISAACSIM_TEST_DMA_BUF_OUTPUT_LATE=1
            ISAACSIM_TEST_DMA_BUF_OUTPUT_RASTER_PROVIDER=1)
        # Neither, as the RTX library.
        isaacsim_add_dma_buf_output_test(no-dma-buf-output "Renderer library without DMA-BUF output"
            ISAACSIM_TEST_DMA_BUF_OUTPUT_TABLE=none)
    endif()
endif()

isaacsim_add_python_tests(
    MODULE isaacsim.rendering.manager
    REQUIRES_BINDINGS
)

# These tests and the ovrtx module's Python tests initialize the same RTX renderer and shader cache.
# Serialize them even when CTest runs other libraries in parallel, so cold compilation does not
# contend with itself.
if(TARGET tests-isaacsim-rendering-manager)
    set_tests_properties(tests-isaacsim-rendering-manager PROPERTIES RESOURCE_LOCK ovrtx_renderer)
endif()
