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

.. _isaacsim-physics-library:

================
isaacsim-physics
================

Use ``isaacsim-physics`` to work with different physics engines through the same API.

* Engines use ``isaacsim.physics.registration`` to register callbacks and tensor factories.
* Applications use ``isaacsim.physics.manager`` to run simulations and create tensor views.
  To access these views through a simulation context, use ``isaacsim.context.physics``
  from the ``isaacsim-context`` distribution.

Install the engine separately. Choose ``isaacsim-physics-engines-physx`` or
``isaacsim-physics-engines-newton``.

The corresponding CMake package group is named ``isaacsim_physics``.
