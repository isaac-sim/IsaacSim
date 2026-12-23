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

.. _isaacsim-client-library:

===============
isaacsim-client
===============

Use ``isaacsim-client`` (CMake group ``isaacsim_client``) to create and edit scenes.
It provides typed wrappers for scene objects, physics prims, and materials, along with tools
to query prims and assign semantic labels. The wrappers use the data context interfaces
from ``isaacsim-common``.

The distribution separates the API into three modules:

* ``isaacsim.client.stage`` supplies scene-level operations on a stage: define, move, and remove
  prims, add references, read and write stage metadata, and save.
* ``isaacsim.client.prims`` wraps prims, transforms, cameras, meshes,
  shapes, lights, physics scenes, and sensor rigs through ``isaacsim.client.prims.sensors.rendered``.
  Its ``isaacsim.client.prims.physics`` sub-package wraps physics-aware prims such as rigid
  bodies, colliders, and articulations, and reads and writes their simulated state over a
  physics simulation data context. Its ``isaacsim.client.prims.materials`` sub-package wraps
  physics (rigid-body and deformable), visual (USD Preview Surface, OmniPBR and OmniGlass), and
  non-visual materials.
* ``isaacsim.client.utils`` supplies prim queries, semantic labeling, and
  context helpers.

The ``prims``, ``stage``, and ``utils`` modules operate on a simulation data
context. Every wrapper and function receives this context. The modules access it only through the
``isaacsim.common.interfaces`` types. Application code selects and constructs the implementation: a
local simulation from :ref:`isaacsim.simulation <isaacsim-simulation>`, a
``UsdContext`` from ``isaacsim-context``, or a remote implementation of the shared interfaces.
For USD sensor authoring, use an OpenUSD or OVStage context.
See :doc:`isaacsim-client-prims/sensors`.
