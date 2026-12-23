..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

   Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

   http://www.apache.org/licenses/LICENSE-2.0

   Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.

.. _isaacsim-common-cuda-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Include ``isaacsim/common/cuda/CudaRuntime.hpp``. Link ``isaacsim::common-cuda``.

.. _isaacsim-common-cuda-api-cpp-driver:

Using the driver
================

``CudaRuntime::getInstance()`` returns the process-wide driver. Pass ``false`` to get it even when
the driver is unavailable, and check ``isLoaded()``. Each call takes a ``throwIfInvalid`` argument:
when it is ``true``, a failure throws ``isaacsim::common::exceptions::CudaRuntimeError``; when it is
``false``, the call returns ``false``.

.. code-block:: cpp

    #include <isaacsim/common/cuda/CudaRuntime.hpp>

    using isaacsim::common::cuda::CudaRuntime;

    const auto& runtime = CudaRuntime::getInstance(/*throwIfInvalid=*/false);
    if (runtime.isLoaded() && runtime.getDeviceCount() > 0)
    {
        void* allocation = nullptr;
        runtime.allocate(&allocation, 1024);
        runtime.fill(allocation, 0, 1024);
        runtime.deallocate(allocation);
    }

A call that needs a context binds device 0's primary context when the calling thread has none, as
the CUDA runtime API does. ``setDevice()`` binds another device's primary context, and
``pushContext()`` and ``popContext()`` bind a context temporarily. Primary contexts are shared with
every component that uses the CUDA runtime API, so streams, events, and allocations interoperate.

.. _isaacsim-common-cuda-api-cpp-entry-points:

Calling other entry points
==========================

To call a driver entry point that ``CudaRuntime`` does not wrap, include ``cuda.h`` in your source
file and resolve the entry point with ``getFunction()``. Use the exported name, including any
``_v2`` suffix, and check the result with ``checkResult()``. Get the CUDA headers from the CUDA
Toolkit at build time: call ``find_package(CUDAToolkit)`` and link ``CUDA::toolkit`` privately. Never
include ``cuda.h`` from a public header.

.. code-block:: cpp

    #include <cuda.h>

    const auto allocatePitched = runtime.getFunction<decltype(&cuMemAllocPitch)>("cuMemAllocPitch_v2");
    CUdeviceptr pointer = 0;
    size_t pitch = 0;
    runtime.checkResult(allocatePitched(&pointer, &pitch, 1920 * 4, 1080, 16), "cuMemAllocPitch");

.. _isaacsim-common-cuda-api-cpp-toolkit:

Loading CUDA Toolkit libraries
==============================

The CUDA runtime and nvJPEG come from a CUDA Toolkit installation or an NVIDIA Python wheel, not from
the display driver. ``getToolkitLibraryCandidates()`` lists where to look, nearest first: the
``ISAACSIM_CUDART_LIBRARY`` or ``ISAACSIM_NVJPEG_LIBRARY`` override, any paths you pass, and then the
platform file names. Include ``isaacsim/common/cuda/ToolkitLibrary.hpp``. To open a candidate with
``SharedLibrary``, also link ``isaacsim::common-system``.

.. code-block:: cpp

    #include <isaacsim/common/cuda/ToolkitLibrary.hpp>
    #include <isaacsim/common/system/SharedLibrary.hpp>

    using namespace isaacsim::common;

    const auto nvJpeg =
        system::SharedLibrary::openFirst(cuda::getToolkitLibraryCandidates(cuda::ToolkitLibrary::eNvJpeg));
