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

.. _isaacsim-physics-registration-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Include the headers under ``isaacsim/physics/registration``. Link
``isaacsim::physics-registration``.

The free functions in ``Physics.hpp`` register, inspect, activate, and remove simulation
implementations. ``EngineExecution.hpp`` defines the execution that an engine supplies through
``SimulationBackend::executionFactory`` to run as a ``PhysicsParticipant``. It attaches to a borrowed
OVStage stage and runs one step per activation. It publishes at the ordinals that the simulation
assigns, but does not seal them. The interfaces under ``simulator`` define the callback contracts
implemented by an engine. ``TensorRegistry.hpp``, ``IEntityView.hpp`` and their companion headers
define tensor metadata and tensor factory registration.

``EngineConfig`` creates an execution from backend settings. Pass it through
``PhysicsConfig::engineConfig`` to create a participant-owned backend. The execution releases its
backend resources on ``close()``, including if initialization never ran. Without configuration,
``makePhysics()`` selects an existing registration and leaves registration ownership with its caller.

The declarations and Doxygen comments in the public headers are the authoritative C++ reference.
