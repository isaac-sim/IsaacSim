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

.. _isaacsim-sensors-physics-providers-development:

===========
Development
===========

Test the provider
=================

The provider's tests are in the target ``tests-isaacsim-sensors-physics-sensor``, with the sensors
they drive. ``TestPhysicsProvider.cpp`` drives the provider interface with a mock engine context. It
covers the IMU values against independently computed numbers, holds, step gaps, reset, failure
isolation, mapping lifetime after release, and the exception firewall. The
``tests-isaacsim-sensors-integration`` target runs a sensor participant with the provider through
the real OVSensors core, with fault injection.
The integration tests import an OVStage stage. Run both targets in the ``cpp-tests`` profile from
the repository root:

.. code-block:: bash

   ./build.sh libraries -r --profile cpp-tests --test --test-regex '^tests-isaacsim-sensors-(physics-sensor|integration)$'

For shared build and test workflows, see the
:ref:`development guide <isaacsim-libraries-development>`.
