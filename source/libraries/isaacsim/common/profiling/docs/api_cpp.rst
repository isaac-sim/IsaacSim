..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

.. _isaacsim-common-profiling-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Include ``isaacsim/common/profiling/Profiling.hpp``. Link ``isaacsim::common-profiling``. The SDK
ships the ``ovperf_collector`` C headers that this header includes; you do not link the collector.
If your include path also holds another copy of those headers, it must have the same major and
minor version, or the header fails to compile.

.. code-block:: cpp

    #include <isaacsim/common/profiling/Profiling.hpp>

    void updateBatch()
    {
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "my.library");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "Batch.update");
        // Work measured until the end of the enclosing scope.
    }

``ISAACSIM_PROFILE_CATEGORY`` declares a function-local category, registered on the first pass.
``ISAACSIM_PROFILE_REGION`` opens a region until the end of the enclosing braced scope. Its name,
after the modes, may be any ``const char*`` or ``std::string`` expression and is evaluated only when
a requested mode is enabled.

The library loads ``ovperf-collector`` at runtime on the first annotated operation. Without a
compatible collector, or when its major/minor version differs from the build, regions do nothing
and their names are not evaluated. Install the collector before the process starts, for example
with ``isaacsim-common[profiling]``. If the library cannot find the collector beside itself or in the
wheel layout, load the collector before the first annotated operation: from Python, for example with
``ovperf_collector.get_version()``, or natively by loading ``libovperf_collector.so.0`` or
``ovperf_collector.dll``. Generated Python binding initializers preload an installed collector
runtime before loading native bindings on Linux and Windows, including when the collector
and bindings use separate import roots. An absent or unloadable collector remains optional.
``isaacsim.performance.benchmarking`` also preloads before constructing a benchmark, but this
does not precede the application's module imports. Applications loading native code outside
the generated bindings must preload before any import that can execute an annotated operation.
``getProfilingApi()`` returns the resolved collector entry points; they are all null when no
compatible collector loaded.

Define ``OVPC_ENABLE_INSTRUMENTATION=0`` to compile regions out. Arguments are then not evaluated,
but a missing name, an unbraced ``if``, ``else`` or loop body, and a name or modes of the wrong type
still fail to compile.
