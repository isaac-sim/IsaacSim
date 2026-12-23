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

.. _isaacsim-sensors-participant-development:

===========
Development
===========

This page describes the architecture, build, and tests of the module.

Architecture
============

The public ``SensorParticipant`` class owns the OVSensors instance, providers and sensors.
It controls stepping, failure handling and resets. It works through shared interfaces and
does not depend on a specific sensor library, provider or model.

Provider ownership and discovery
---------------------------------

The Python binding in ``bindings/python`` exposes ``make_participant``. It accepts
``SensorProvider`` handles from ``isaacsim.sensors.interfaces`` and transfers the providers to
``SensorParticipant::create`` in ``src/CreateParticipant.cpp``. The participant consumes the
providers at its first initialization.

The participant discovers RenderProducts in ``initializeNative`` and on each activation with
elapsed time and no pending step or reset. It reads the world state at the activation's input
ordinal. For each product it serves, it passes the provider selected by the product's token
in ``ovsensors_sensor_spec_t::provider``. See :ref:`isaacsim-sensors-participant-api-python`.

Output publication
------------------

The participant uses one internal ``SensorOutputPublisher`` for all sensors. It adds or removes
sensors as it discovers products. The publisher maps their outputs and prepares the writes for
one activation. ``usd::ovstage::writeMergedAttributes`` stores them in one batch.

* ``OutputVariable`` in ``src/SensorOutputPublisher.hpp`` pairs a RenderVar with its ``sourceName``.
* ``OutputStream`` in ``src/OutputStream.hpp`` tracks the frame identity, fields written so far
  and attributes left by an earlier participant for one RenderVar. It validates each frame
  and prepares writes or invalidates the frame. ``copyProviderField`` copies each mapped tensor
  or parameter.
* The publisher uses the fields that the provider delivers without a separate field table
  for each output. Both the writer and reader use ``details/OutputAttributes.hpp`` from
  ``isaacsim.sensors.outputs`` to name output attributes and encode field names.

Build and test
==============

The module builds only when a complete OVSensors package is found (``ISAACSIM_OVSENSORS_ROOT``).
From the repository root:

.. code-block:: bash

   ./build.sh libraries -r --profile cpp-tests --test --test-regex '^tests-isaacsim-sensors-(participant|integration)$'
   ./build.sh libraries -r --test --test-regex '^tests-python-isaacsim-sensors-participant$'

The ``cpp-tests`` profile builds native tests without Python bindings. The standard profile builds
the Python factory tests. The participant's native suite covers output publication and provider
ownership. The integration suite exercises routing and recovery with real physics providers and
injects timed-out fetches, failed steps, required resets and outputs that cannot be mapped or read.
For shared build and test workflows, see the
:ref:`development guide <isaacsim-libraries-development>`.
