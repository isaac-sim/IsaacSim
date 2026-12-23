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
    NAME isaacsim.common.array
    EXPORT_HEADER isaacsim/common/array/Export.h
    EXPORT_MACRO ISAACSIM_COMMON_ARRAY_API
    PUBLIC_DEPENDENCIES
        isaacsim::common-exceptions
    PRIVATE_DEPENDENCIES
        isaacsim::common-cuda
        isaacsim::common-system
        isaacsim-cuda-headers
    PUBLIC_CPP_HEADERS
        isaacsim/common/array/details/CudaIndexedCopy.hpp
        isaacsim/common/array/nanobind/ArrayCaster.hpp
        isaacsim/common/array/nanobind/DeviceCaster.hpp
        isaacsim/common/array/nanobind/DtypeCaster.hpp
        isaacsim/common/array/Array.hpp
        isaacsim/common/array/Array.tpp
        isaacsim/common/array/ArrayLike.hpp
        isaacsim/common/array/Axes.hpp
        isaacsim/common/array/Device.hpp
        isaacsim/common/array/DLPack.hpp
        isaacsim/common/array/Dtype.hpp
        isaacsim/common/array/Functions.hpp
        isaacsim/common/array/Half.hpp
        isaacsim/common/array/Index.hpp
        isaacsim/common/array/Index.tpp
        isaacsim/common/array/ManagedAccess.hpp
        isaacsim/common/array/Shape.hpp
    SOURCES
        src/details/ArrayUtils.hpp
        src/details/CudaKernel.hpp
        src/details/CudaKernel.cpp
        src/details/IndexResolution.cpp
        src/details/IndexResolution.hpp
        src/details/KernelExport.hpp
        src/details/Storage.hpp
        src/details/Storage.cpp
        src/Array.cpp
        src/Axes.cpp
        src/Device.cpp
        src/CudaIndexedCopy.cpp
        src/DLPack.cpp
        src/Dtype.cpp
        src/Functions.cpp
        src/ManagedAccess.cpp
        src/Shape.cpp
)

isaacsim_add_instrumentation(MODULE isaacsim.common.array RUNTIME_OWNER isaacsim_common)

# Exercise STL values across the installed SDK's DLL boundary.
set_property(TARGET isaacsim-common-array PROPERTY
    ISAACSIM_INSTALL_CONTRACT_CPP_DEFINITIONS ISAACSIM_INSTALL_CONTRACT_ARRAY_VALUES
)

# Keep canonical <dlpack/dlpack.h> self-contained in the installed SDK.
isaacsim_add_bundled_headers(MODULE isaacsim.common.array
    DIRECTORY dlpack
    REQUIRED_HEADER dlpack.h
    LICENSE "${ISAACSIM_LIBRARIES_DIR}/licenses/dlpack-LICENSE.txt"
)

if(LINUX)
    target_link_options(isaacsim-common-array PRIVATE "-Wl,--exclude-libs,ALL")
endif()

# --- CUDA kernel library --------------------------------------------------------------------
# Requires the Pixi-locked `nvcc` that the root CMakeLists.txt finds. Compiled into a separate shared
# library, statically linked against the CUDA runtime (no libcudart.so dependency), and never linked
# into isaacsim-common-array itself.
# CudaKernel dlopen's it lazily on first use, mirroring how isaacsim.common.cuda binds the CUDA driver,
# so isaacsim-common-array keeps loading and running correctly at runtime on machines with no CUDA
# driver installed, even though building it requires nvcc.
if(NOT DEFINED CMAKE_CUDA_COMPILER)
    set(CMAKE_CUDA_COMPILER "${CUDAToolkit_NVCC_EXECUTABLE}" CACHE FILEPATH
        "Pixi-locked nvcc used to build isaacsim.common.array's CUDA kernel library"
    )
endif()
# Set the portable package default before CUDA compiler detection supplies its own target.
# Honor explicit CMake/toolchain and CUDAARCHS selections, including GPU-less CI builds.
if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES AND "$ENV{CUDAARCHS}" STREQUAL "")
    # Ship machine code for every Turing-and-newer target supported by pinned CUDA 12.8,
    # plus PTX for the newest target so later GPUs can JIT if needed.
    set(CMAKE_CUDA_ARCHITECTURES "75-real;80-real;86-real;87-real;89-real;90-real;100-real;101-real;120"
        CACHE STRING "CUDA architectures for the standalone array kernels"
    )
endif()
enable_language(CUDA)

add_library(isaacsim-common-array-cuda-kernels SHARED
    src/details/cuda_kernels/BinaryOp.cu
    src/details/cuda_kernels/BinaryPredicateOp.cu
    src/details/cuda_kernels/Cast.cu
    src/details/cuda_kernels/IndexedCopy.cu
    src/details/cuda_kernels/ReduceOp.cu
    src/details/cuda_kernels/ScratchBuffer.cu
    src/details/cuda_kernels/StridedCopy.cu
    src/details/cuda_kernels/Take.cu
    src/details/cuda_kernels/UnaryOp.cu
    src/details/cuda_kernels/UnaryPredicateOp.cu
)
isaacsim_apply_build_options(isaacsim-common-array-cuda-kernels)
get_target_property(isaacsim_array_module_output_dir isaacsim-common-array LIBRARY_OUTPUT_DIRECTORY)
set_target_properties(isaacsim-common-array-cuda-kernels PROPERTIES
    POSITION_INDEPENDENT_CODE ON
    LIBRARY_OUTPUT_DIRECTORY "${isaacsim_array_module_output_dir}"
    RUNTIME_OUTPUT_DIRECTORY "${isaacsim_array_module_output_dir}"
    INSTALL_RPATH "${ISAACSIM_LOADER_ORIGIN}"
    INSTALL_REMOVE_ENVIRONMENT_RPATH YES
    # Only the ISAACSIM_COMMON_ARRAY_KERNEL_EXPORT entry points are exported; shared helpers stay internal.
    CUDA_VISIBILITY_PRESET hidden
    CXX_VISIBILITY_PRESET hidden
)
target_include_directories(isaacsim-common-array-cuda-kernels PRIVATE
    # header-only usage: no isaacsim-common-array symbols are linked in.
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CMAKE_CURRENT_BINARY_DIR}/generated"
)
# The kernels use only declarations from these headers, so the exported classes there must not
# carry a DLL import interface in this library.
target_compile_definitions(isaacsim-common-array-cuda-kernels PRIVATE ISAACSIM_COMMON_ARRAY_STATIC_DEFINE)
# Static CUDA runtime: the resulting library has no libcudart.so DT_NEEDED entry, so it still
# dlopen()s successfully with no CUDA runtime installed; only an actual kernel launch needs
# the NVIDIA driver, which the static runtime resolves lazily and reports.
target_link_libraries(isaacsim-common-array-cuda-kernels PRIVATE CUDA::cudart_static)
if(LINUX)
    target_link_libraries(isaacsim-common-array-cuda-kernels PRIVATE CUDA::culibos)
    # Fail the link on any unresolved symbol, such as a kernel using isaacsim-common-array code, since
    # nothing would resolve it when the library is loaded at runtime.
    target_link_options(isaacsim-common-array-cuda-kernels PRIVATE "LINKER:--no-undefined")
endif()

# Not a link dependency (isaacsim-common-array never links against the kernel library) -- this
# only orders the build so the sibling .so exists in the output dir before tests dlopen it.
add_dependencies(isaacsim-common-array isaacsim-common-array-cuda-kernels)

# Ships alongside the module: CudaKernel resolves this library as a sibling of the module
# binary, so native and Python runtime packages both need this sibling. Not exported, since
# consumers load it through Array rather than linking it.
isaacsim_install_runtime_dependencies(
    MODULE isaacsim.common.array TARGETS isaacsim-common-array-cuda-kernels
)

isaacsim_add_cpp_tests(
    MODULE isaacsim.common.array
    SOURCES
        tests/cpp/Array.cpp
        tests/cpp/Axes.cpp
        tests/cpp/Device.cpp
        tests/cpp/DLPack.cpp
        tests/cpp/Dtype.cpp
        tests/cpp/Functions.cpp
        tests/cpp/Half.cpp
        tests/cpp/Index.cpp
        tests/cpp/ManagedAccess.cpp
        tests/cpp/Shape.cpp
    DEPENDENCIES
        isaacsim::common-cuda
        isaacsim-cuda-headers
)
if(BUILD_TESTING)
    target_include_directories(tests-isaacsim-common-array PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
endif()

# Array has a public nanobind caster but no production Python module. Build an uninstalled
# helper so Python tests can exercise that caster without adding a public testing API.
if(BUILD_TESTING AND ISAACSIM_ENABLE_PYTHON_BINDINGS)
    nanobind_add_module(tests-isaacsim-common-array-python NB_STATIC tests/bindings/ArrayCaster.cpp)
    target_link_libraries(tests-isaacsim-common-array-python PRIVATE
        isaacsim-common-array isaacsim::common-cuda isaacsim-cuda-headers
    )
    isaacsim_configure_nanobind_target(tests-isaacsim-common-array-python)
    set_target_properties(tests-isaacsim-common-array-python PROPERTIES
        OUTPUT_NAME "_array_caster_test"
        LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/python-tests"
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/python-tests"
    )
    isaacsim_stage_windows_test_runtime(tests-isaacsim-common-array-python isaacsim-common-array)
    add_test(NAME tests-python-isaacsim-common-array
        COMMAND "${Python_EXECUTABLE}" -m pytest
            "${CMAKE_CURRENT_SOURCE_DIR}/tests/python"
            "--ignore=${CMAKE_CURRENT_SOURCE_DIR}/tests/python/test_array_caster_threads.py"
            "--rootdir=${CMAKE_CURRENT_SOURCE_DIR}/tests/python"
            "--junitxml=${CMAKE_BINARY_DIR}/source-libraries-python-isaacsim-common-array.xml"
            --junit-prefix=isaacsim.common.array -p no:cacheprovider -v
    )
    # Each of these tests runs interpreters of its own, each bounded at 120 s for a slow first wp.init(); the entry's
    # timeout covers all of them.
    add_test(NAME tests-python-isaacsim-common-array-threads
        COMMAND "${Python_EXECUTABLE}" -m pytest
            "${CMAKE_CURRENT_SOURCE_DIR}/tests/python/test_array_caster_threads.py"
            "--rootdir=${CMAKE_CURRENT_SOURCE_DIR}/tests/python"
            "--junitxml=${CMAKE_BINARY_DIR}/source-libraries-python-isaacsim-common-array-threads.xml"
            --junit-prefix=isaacsim.common.array -p no:cacheprovider -v
    )
    set(array_python_paths
        "$<TARGET_FILE_DIR:tests-isaacsim-common-array-python>"
        "${ISAACSIM_NATIVE_RUNTIME_DEPS_DIR}"
        "${ISAACSIM_PYTHON_RUNTIME_DEPS_DIR}"
        "${ISAACSIM_PYTHON_TEST_DEPS_DIR}"
    )
    list(TRANSFORM array_python_paths PREPEND "PYTHONPATH=path_list_append:")
    set_tests_properties(tests-python-isaacsim-common-array PROPERTIES
        ENVIRONMENT "PYTHONDONTWRITEBYTECODE=1;PYTHONPATH="
        ENVIRONMENT_MODIFICATION "${array_python_paths}"
        LABELS "unit;python;isaacsim.common.array"
        TIMEOUT 60
    )
    set_tests_properties(tests-python-isaacsim-common-array-threads PROPERTIES
        ENVIRONMENT "PYTHONDONTWRITEBYTECODE=1;PYTHONPATH="
        ENVIRONMENT_MODIFICATION "${array_python_paths}"
        LABELS "unit;python;isaacsim.common.array"
        TIMEOUT 900
    )
endif()

if(BUILD_TESTING)
    if(WIN32)
        # Refresh the test's sibling DLL on kernel-only rebuilds too. The generic runtime copy runs
        # after linking the test, but changing kernel sources does not relink it. The output directory
        # may not exist yet, since the kernel library builds before the executable.
        add_custom_command(TARGET isaacsim-common-array-cuda-kernels POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E make_directory
                "$<TARGET_FILE_DIR:tests-isaacsim-common-array>"
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "$<TARGET_FILE:isaacsim-common-array-cuda-kernels>"
                "$<TARGET_FILE_DIR:tests-isaacsim-common-array>"
            VERBATIM
        )
    endif()
    # Nothing adds the vendored CUDA directory to the loader path: the host library binds the CUDA
    # driver, which the display driver installs where the loader already looks, and the kernel
    # library carries a statically linked runtime. Neither needs a redistributable to be findable.
endif()
