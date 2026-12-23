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

.. _isaacsim-common-library:

===============
isaacsim-common
===============

The ``isaacsim-common`` distribution (CMake group ``isaacsim_common``) provides array and
device types, array math, exceptions, logging, profiling, and string utilities. It also
loads shared libraries across platforms for native and Python code. It has no dependencies
on other Isaac Sim distributions.

Two modules define how simulation components work together.

* ``isaacsim.common.interfaces`` defines the interfaces for data access, run control, and
  participants. C++ calls report failures through ``Result`` and ``Status``.
* :ref:`isaacsim.common.ovstage <isaacsim-common-ovstage>` defines how native participants
  declare their inputs and outputs, use ordinals to order their work, and share records of
  transform changes in a transform journal.

The :ref:`isaacsim.common.profiling <isaacsim-common-profiling>` module supplies optional annotations.
The default wheel does not require ``ovperf-collector``. Install
``isaacsim-common[profiling]`` to add the pinned collector, then configure profiling before importing
instrumented Python libraries. Native instrumented operations use the collector when it is
available at their first profiled operation and run without profiling otherwise. See
:ref:`Capture library operations <isaacsim-libraries-capture-operations>`.
