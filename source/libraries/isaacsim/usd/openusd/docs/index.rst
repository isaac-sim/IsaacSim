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

.. _isaacsim-usd-openusd:
.. _isaacsim-usd-openusd-overview:

====================
isaacsim.usd.openusd
====================

Use ``isaacsim.usd.openusd`` in C++ to open and close stages, edit prims, query schemas,
select variants, and read and write attributes. Its stable binary interface uses integer
stage handles and standard C++ types. You can call it without linking directly to OpenUSD
or passing ``UsdStageRefPtr`` or ``SdfPath`` objects across the interface.

The backend registers its bundled contact, IMU, and physics raycast schemas before
creating a stage. These APIs compose the upstream ``OmniSensorAPI`` on ``OmniSensor``
prims. Schema defaults are available without authoring values.

.. toctree::
    :maxdepth: 2

    api_cpp
