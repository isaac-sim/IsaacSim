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
    NAME isaacsim.common.math
    EXPORT_HEADER isaacsim/common/math/Export.h
    EXPORT_MACRO ISAACSIM_COMMON_MATH_API
    PUBLIC_DEPENDENCIES
        isaacsim::common-array
    PRIVATE_DEPENDENCIES
        isaacsim::common-system
        isaacsim-cuda-headers
    PUBLIC_CPP_HEADERS
        isaacsim/common/math/Rotation.hpp
    SOURCES
        src/details/CudaKernel.hpp
        src/details/CudaKernel.cpp
        src/details/KernelExport.hpp
        src/Rotation.cpp
)

isaacsim_add_instrumentation(MODULE isaacsim.common.math RUNTIME_OWNER isaacsim_common)

# --- CUDA kernel library --------------------------------------------------------------------
# Requires the Pixi-locked `nvcc` that the root CMakeLists.txt finds. Compiled into a separate shared
# library, statically linked against the CUDA runtime (no libcudart.so dependency), and never linked
# into isaacsim-common-math itself. CudaKernel dlopen's it lazily on first use, mirroring the pattern
# isaacsim.common.array already uses for its own kernel library, so isaacsim-common-math keeps loading
# and running correctly at runtime on machines with no CUDA driver installed, even though building it
# requires nvcc. It builds for the architectures isaacsim.common.array selects, which enables CUDA
# first because this module depends on it.
if(NOT DEFINED CMAKE_CUDA_COMPILER)
    set(CMAKE_CUDA_COMPILER "${CUDAToolkit_NVCC_EXECUTABLE}" CACHE FILEPATH
        "Pixi-locked nvcc used to build isaacsim.common.math's CUDA kernel library"
    )
endif()
enable_language(CUDA)

add_library(isaacsim-common-math-cuda-kernels SHARED
    src/details/cuda_kernels/QuaternionAverage.cu
    src/details/cuda_kernels/QuaternionDot.cu
    src/details/cuda_kernels/QuaternionMultiply.cu
    src/details/cuda_kernels/QuaternionRotate.cu
    src/details/cuda_kernels/QuaternionUnaryOp.cu
)
get_target_property(isaacsim_math_module_output_dir isaacsim-common-math LIBRARY_OUTPUT_DIRECTORY)
set_target_properties(isaacsim-common-math-cuda-kernels PROPERTIES
    POSITION_INDEPENDENT_CODE ON
    LIBRARY_OUTPUT_DIRECTORY "${isaacsim_math_module_output_dir}"
    RUNTIME_OUTPUT_DIRECTORY "${isaacsim_math_module_output_dir}"
    INSTALL_RPATH "${ISAACSIM_LOADER_ORIGIN}"
    INSTALL_REMOVE_ENVIRONMENT_RPATH YES
)
target_include_directories(isaacsim-common-math-cuda-kernels PRIVATE
    # header-only usage: no isaacsim-common-math symbols are linked in.
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CMAKE_CURRENT_BINARY_DIR}/generated"
)
# Static CUDA runtime: the resulting library has no libcudart.so DT_NEEDED entry, so it still
# dlopen()s successfully with no CUDA runtime installed; only an actual kernel launch needs the
# NVIDIA driver, which the static runtime resolves lazily and reports.
target_link_libraries(isaacsim-common-math-cuda-kernels PRIVATE CUDA::cudart_static)
if(LINUX)
    target_link_libraries(isaacsim-common-math-cuda-kernels PRIVATE CUDA::culibos)
    # Fail the link on any unresolved symbol, since nothing would resolve it when the library is loaded.
    target_link_options(isaacsim-common-math-cuda-kernels PRIVATE "LINKER:--no-undefined")
endif()

# Not a link dependency (isaacsim-common-math never links against the kernel library) -- this
# only orders the build so the sibling .so exists in the output dir before tests dlopen it.
add_dependencies(isaacsim-common-math isaacsim-common-math-cuda-kernels)

# Ships alongside the module: CudaKernel resolves this library as a sibling of the module
# binary, so it must land in the same install directory. Not exported, since consumers load it
# through Rotation.hpp rather than linking it.
isaacsim_install_runtime_dependencies(
    MODULE isaacsim.common.math TARGETS isaacsim-common-math-cuda-kernels
)
if(NOT WIN32)
    # A wheel carries a runtime library only through a binding of the library's own group that links the module,
    # and no binding of this group links this module, so install the kernel library beside the module's own
    # library in the group's wheel. Windows copies the whole closure beside each consumer's binding instead.
    get_target_property(isaacsim_math_group isaacsim-common-math ISAACSIM_GROUP_NAME)
    isaacsim_get_group_component("${isaacsim_math_group}" python isaacsim_math_python_component)
    install(TARGETS isaacsim-common-math-cuda-kernels
        LIBRARY DESTINATION "${ISAACSIM_PYTHON_INSTALL_DIR}/isaacsim/lib"
        COMPONENT "${isaacsim_math_python_component}"
        NAMELINK_SKIP
    )
endif()

isaacsim_add_cpp_tests(
    MODULE isaacsim.common.math
    SOURCES
        tests/cpp/Rotation.cpp
)

# Rotation.cpp tests Device::Cuda() operands. Nothing here puts the vendored CUDA directory on the
# loader path: isaacsim-common-array binds the CUDA driver, which the display driver installs where
# the loader already looks, and the kernel library carries a statically linked runtime.
if(BUILD_TESTING)
    if(WIN32)
        # Windows has no RPATH, so the kernel library is copied next to the test executable, as
        # array/CMakeLists.txt does for its own kernel library. Unlike the copy of *array's* kernel
        # DLL below, isaacsim-common-math-cuda-kernels is owned by this CMakeLists.txt, so the simple
        # TARGET-style POST_BUILD form applies directly and needs no stamp-file indirection: it
        # reruns whenever the kernel library itself rebuilds, not just when the test exe relinks.
        add_custom_command(TARGET isaacsim-common-math-cuda-kernels POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E make_directory
                "$<TARGET_FILE_DIR:tests-isaacsim-common-math>"
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "$<TARGET_FILE:isaacsim-common-math-cuda-kernels>"
                "$<TARGET_FILE_DIR:tests-isaacsim-common-math>"
            VERBATIM
        )

        # Also copy array's kernel library next to the math tests: Rotation.cpp reorders wxyz/xyzw
        # via array::take(), which dlopen()s isaacsim-common-array-cuda-kernels independently.
        # OUTPUT (not TARGET) POST_BUILD: a TARGET-style command can only be attached to a target
        # created in this directory, and math does not own isaacsim-common-array-cuda-kernels. An
        # OUTPUT command's DEPENDS may name a target from another directory and still reruns
        # whenever that target rebuilds. OUTPUT is a plain stamp file rather than the copied DLL's
        # own path: CMake cannot resolve a target-file generator expression (needed for the real
        # destination) inside a custom command's OUTPUT, only inside its COMMAND arguments. This
        # copy runs before tests-isaacsim-common-math links (add_dependencies orders it first), so
        # the destination directory is created explicitly rather than assumed to already exist.
        # Each configuration copies into its own test directory, so the stamp lives in the module's per-configuration
        # output directory.
        isaacsim_get_module_names(isaacsim.common.math
            isaacsim_math_target isaacsim_math_alias isaacsim_math_path isaacsim_math_output_dir)
        set(isaacsim_math_array_kernels_stamp "${isaacsim_math_output_dir}/copy-array-cuda-kernels.stamp")
        add_custom_command(
            OUTPUT "${isaacsim_math_array_kernels_stamp}"
            COMMAND ${CMAKE_COMMAND} -E make_directory
                "$<TARGET_FILE_DIR:tests-isaacsim-common-math>"
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "$<TARGET_FILE:isaacsim-common-array-cuda-kernels>"
                "$<TARGET_FILE_DIR:tests-isaacsim-common-math>"
            COMMAND ${CMAKE_COMMAND} -E touch "${isaacsim_math_array_kernels_stamp}"
            DEPENDS isaacsim-common-array-cuda-kernels
            VERBATIM
        )
        add_custom_target(isaacsim-common-math-copy-array-cuda-kernels ALL
            DEPENDS "${isaacsim_math_array_kernels_stamp}"
        )
        add_dependencies(tests-isaacsim-common-math isaacsim-common-math-copy-array-cuda-kernels)
    endif()
endif()

isaacsim_add_python_module(NAME isaacsim.common.math)
isaacsim_add_python_tests(MODULE isaacsim.common.math)
