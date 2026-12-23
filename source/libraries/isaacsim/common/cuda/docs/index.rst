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

.. _isaacsim-common-cuda:
.. _isaacsim-common-cuda-overview:

====================
isaacsim.common.cuda
====================

Use ``isaacsim.common.cuda`` to query the CUDA driver and locate CUDA Toolkit libraries at
runtime. The module loads the driver on first use without linking to it. You can load or import
the module even if the host has no NVIDIA driver. In that case, queries report that CUDA is
unavailable.

The public C++ and Python interfaces contain no CUDA types. Contexts, streams, and events are opaque
pointers, and driver result codes are plain integers.

.. toctree::
    :maxdepth: 2

    api_cpp
    api_python
