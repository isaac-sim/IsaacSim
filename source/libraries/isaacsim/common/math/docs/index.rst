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

.. _isaacsim-common-math:
.. _isaacsim-common-math-overview:

====================
isaacsim.common.math
====================

``isaacsim.common.math`` provides pose, rotation, and spatial operations for Warp
arrays in Python, and rotation operations for native ``isaacsim.common.array`` batches
in C++. Python operations accept NumPy arrays and lists as CPU inputs.

.. _isaacsim-common-math-warp-poses:

Warp pose operations
--------------------

Use ``relative_pose`` to express a world-space tool pose in a robot's local frame. Pass the
position and XYZW orientation separately. The same function accepts a batch of tool poses.

.. literalinclude:: snippets/relative_pose.py
   :language: python
   :start-after: # [start-relative-pose]
   :end-before: # [end-relative-pose]

.. toctree::
    :maxdepth: 2

    api_cpp
    api_python
