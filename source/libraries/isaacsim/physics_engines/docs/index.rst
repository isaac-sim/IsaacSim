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

.. _isaacsim-physics-engines-library:

========================
isaacsim-physics-engines
========================

The ``isaacsim-physics-engines`` distribution (CMake group ``isaacsim_physics_engines``)
provides setup code that physics engines share. Its ``isaacsim.physics_engines.runtime``
module prepares the installed engine runtimes and USD schemas without modifying ``pxr``.
For general OVStage loading, use ``isaacsim.usd.ovstage``.

Each engine implements the registration and manager APIs and has its own distribution.

* ``isaacsim-physics-engines-physx`` provides ``isaacsim.physics_engines.physx``, which uses the
  OvPhysX runtime.
* ``isaacsim-physics-engines-newton`` provides ``isaacsim.physics_engines.newton``, which uses
  Newton and Warp.

Before you select an engine through ``isaacsim.physics.manager``, activate or register it.

Install the engines
-------------------

Install an engine with an extra of the base distribution or with its separate distribution:

.. code-block:: console

   pip install "isaacsim-physics-engines[physx]"
   pip install "isaacsim-physics-engines[newton]"
   pip install "isaacsim-physics-engines[physx,newton]"
   pip install isaacsim-physics-engines-physx
   pip install isaacsim-physics-engines-newton

A bare ``isaacsim-physics-engines`` installation contains neither engine. Each engine wheel
contains only its own integration code and requires only its own runtime: OvPhysX for PhysX, and
Newton, OVNewton, MuJoCo Warp, and Warp for Newton. ``isaacsim.physics_engines.runtime`` loads the
runtimes of all installed engines, regardless of which engine the application selects.
