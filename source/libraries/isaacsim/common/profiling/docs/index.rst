..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

.. _isaacsim-common-profiling:

==========================
isaacsim.common.profiling
==========================

``isaacsim.common.profiling`` supplies optional profiling annotations for library operations.
Import ``ovpc`` from this module to use ``ovpc.profile`` with ``InstrumentationMode.NVTX``,
``InstrumentationMode.RECORD``, or their combination. Region names and categories pass to the
installed collector unchanged.

If ``ovperf-collector`` is installed, ``ovpc`` is that module. Otherwise, it supplies only the
annotation decorator and these two modes; the decorator returns the original callable. Normal
library operations therefore work without the collector.

Install ``isaacsim-common[profiling]`` to add the pinned collector. Configure it before importing
decorated workloads, and initialize it before running them. This adapter does not own collection,
metrics, or reports. Applications that require collector lifecycle APIs import ``ovperf_collector``
directly; ``isaacsim.performance.benchmarking`` requires the collector and manages benchmark runs.
See :ref:`Capture library operations <isaacsim-libraries-capture-operations>`.

Native libraries use the ``ISAACSIM_PROFILE_*`` macros from the same module; see the C++ guide.

.. toctree::
    :maxdepth: 2

    api_cpp
