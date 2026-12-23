.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-viewports-authoring-development:

Develop scene authoring
=======================

Use the controller tests to check gesture and inspection behavior. Then measure controller
overhead separately from scene propagation and rendering.

.. _isaacsim-viewports-authoring-test-and-measure:

Run controller tests
--------------------

From the repository root:

.. code-block:: bash

   ./build.sh libraries -r
   ./build.sh libraries -r --test-only --test-regex '^tests-(python-)?isaacsim-viewports-authoring$'

Measure controller overhead
---------------------------

With the built package available to your interpreter, run from the repository root:

.. code-block:: bash

   python source/libraries/isaacsim/viewports/authoring/tests/benchmarks/benchmark_core.py

The benchmark prints the median time per operation, in microseconds, for pose validation,
participant ticks with 0, 1, and 32 held objects, and an inspection request with 32 objects and 32
attributes. Its no-op pose backend isolates the controller overhead. The
``python_deepcopy_snapshot_only`` line measures only a Python ``deepcopy`` of the same snapshot,
for comparison.

To check scene propagation and interactive rendering, use the sim viewer
:ref:`browser tests <isaacsim-app-sim-viewer-development-browser-tests>`.
