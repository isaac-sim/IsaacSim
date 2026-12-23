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

.. _isaacsim-physics-engines-runtime:

================================
isaacsim.physics_engines.runtime
================================

This module prepares the installed physics engine runtimes before native bindings load or
OVStage populates a scene. It ships in the base ``isaacsim-physics-engines`` distribution.

Generic OVStage library loading is handled by
:ref:`isaacsim.usd.ovstage <isaacsim-usd-ovstage>`. When Newton is installed,
:func:`isaacsim.physics_engines.runtime.setup` registers the Newton and PhysX USD schemas before
population. When PhysX is installed, it then loads the OvPhysX runtime. The PhysX engine registers
its own bundled schemas when it activates.

Setup prepares all installed engines, regardless of which engine the application selects.
Repeated calls are safe. It does not import or modify the process-wide ``pxr`` package.

The module also resolves prim paths and per-segment regular-expression patterns on an OVStage
stage for the engines.

.. toctree::
    :maxdepth: 2

    api_cpp
    api_python
