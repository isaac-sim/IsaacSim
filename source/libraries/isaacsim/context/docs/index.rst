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

.. _isaacsim-context-library:

================
isaacsim-context
================

Choose a context based on the data you need. All three contexts in ``isaacsim-context``
implement the same stage interface (``isaacsim::common::interfaces::IStage``).

* To edit or read a USD stage, use ``UsdContext`` from ``isaacsim.context.usd``.
  Choose OpenUSD or OVStage when you create the context.
* To read or write the physics manager's entity views, use ``PhysicsContext`` from
  ``isaacsim.context.physics``.
* To edit a stage in OpenUSD and then simulate it with OVStage and physics, use
  ``LocalContext`` from ``isaacsim.context.local``.

The corresponding CMake package group is named ``isaacsim_context``.
