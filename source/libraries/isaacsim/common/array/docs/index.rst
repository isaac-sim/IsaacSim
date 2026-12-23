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

.. _isaacsim-common-array:
.. _isaacsim-common-array-overview:

=====================
isaacsim.common.array
=====================

Use ``isaacsim.common.array`` to exchange tensor data between C++ and Python. You can create,
inspect, and slice multidimensional arrays, move them between devices, and convert their
element types. The module focuses on data exchange and does not provide general math operations.

.. _isaacsim-common-array-overview-design:

Design
------

An ``Array`` combines an element buffer with a ``Shape``, element ``strides``, a ``Dtype``, and a
``Device``. The buffer has shared ownership. When you copy an ``Array``, the copy shares the
allocation and does not duplicate it.

- To compact a strided view, use ``contiguous()``. This method examines only the layout.
- For an independent, writeable compacted copy, use ``copy()``.
- To keep the layout and offset of a slice, use ``clone()``.

The three supporting value types are:

- ``Shape`` --- an ordered sequence of signed 64-bit dimension sizes. It supports
  NumPy-style broadcasting rules and -1 dimension inference for ``reshape()``.
- ``Dtype`` --- an element type token covering ``bool``, the fixed-width integer types
  from ``<cstdint>``, ``Half`` (float16), ``float``, and ``double``.
  See :ref:`isaacsim-libraries-isaacsim-common-array-api-cpp` for float16 storage, conversion, and arithmetic limits.
- ``Device`` --- a compute target, either the CPU (ordinal -1) or a CUDA GPU
  (non-negative ordinal). ``DeviceGuard`` supplies RAII device switching.

CUDA operations load the NVIDIA CUDA driver dynamically (``libcuda.so.1`` on Linux, ``nvcuda.dll``
on Windows). The display driver installs it in a location that the loader already searches. As a
result, a CUDA toolkit or redistributable is not necessary at runtime. It is not necessary to add
anything to the library search path. On a machine with no CUDA driver, the library still loads, and
all its CPU paths stay fully usable.

.. toctree::
    :maxdepth: 2

    api_cpp
