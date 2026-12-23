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

.. _isaacsim-simulation-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Include ``isaacsim/simulation/Simulation.hpp``. Link ``isaacsim::simulation``. The types are in the
``isaacsim::simulation`` namespace. The owner implements
``isaacsim::common::interfaces::ISimulation``. ``Simulation.hpp`` declares the ``Simulation`` owner
over an OVStage stage, ``SimulationView``, the ``makeSimulation`` and ``makeEndpointBinder``
factories, and ``waitForPendingTeardowns``. ``SimulationView`` implements
``isaacsim::common::interfaces::IData``; ``Simulation`` has no data access.

The example that follows authors the borrowed stage through ``isaacsim.context.local``. Link that
module explicitly when you call its functions:

.. code-block:: cmake

    find_package(isaacsim_simulation CONFIG REQUIRED)
    find_package(isaacsim_context CONFIG REQUIRED)
    target_link_libraries(my_application PRIVATE
        isaacsim::simulation
        isaacsim::context-local
    )

``makeSimulation(stageId, startupTimeout, activationTimeout)`` returns
``isaacsim::common::interfaces::Result<std::shared_ptr<Simulation>>``. The timeouts default to
``g_kDefaultStartupTimeout`` (60 seconds) and ``g_kDefaultActivationTimeout`` (15 seconds). It
fails with ``eInvalidArgument`` for a nonpositive timeout or a stage that is not open. The
``Simulation`` constructors throw only ``StatusError``; prefer the factory.

For physics-only runs, pass ``false`` as the fourth argument to ``makeSimulation()`` to skip the
stage input records that renderers use for incremental updates.

Components bind a view with ``isaacsim::common::interfaces::SimulationViewContext`` and loop over
the checked result of ``view->step()``. Times are integer nanoseconds, and bounded control steps
take an ``isaacsim::common::interfaces::Duration``. The program in :ref:`Component rates and
data-dependent orchestration <isaacsim-libraries-example-simulation.multirate.cpp>` shows the whole
flow. It authors the stage, creates the owner with ``makeSimulation()``, attaches three
participants and binds a view for each one. Each worker thread loops over its view, and the
producer publishes on every activation except every fourth one. The controlling thread then calls
``simulation->step(interfaces::Duration(100'000'000))``, which runs to a bounded target and pauses,
and ``simulation->stop()``. After joining the workers, it reads the result through the local
context that authored the stage, with ``localContext.read()``, and calls ``close()``.

``wait()`` blocks until the run ends, for example when another thread or process stops it, and
returns the failure of a run that failed.

Every call that can fail returns ``isaacsim::common::interfaces::Result``. Examine each result
before you use its value. The example program calls ``getValue()``, which throws on an error. The
``Simulation`` accessors ``getState()`` and ``getCurrentTime()`` and the ``SimulationView`` accessor
``getCurrentTime()`` return the current state and simulation time.

Attach an application participant that must publish state before time zero with
``attachParticipant("setup", false, 3, {}, true)``; :ref:`Application workflow
<isaacsim-simulation-workflow>` describes its initialization activation. A component in another
process uses ``bindEndpoint(context)``, ``makeEndpointBinder(simulation, rate)`` and
``SimulationView::create(endpoint)``. See :ref:`Participants in other processes
<isaacsim-simulation-remote-participants>`. ``makeEndpointBinder`` returns
``Result<EndpointBinder>``, with ``eInvalidArgument`` for a null simulation. The C++ example is
:ref:`Multiprocess orchestration <isaacsim-libraries-example-simulation.multiprocess.cpp>`.

Host-driven engines implement ``isaacsim::common::interfaces::IViewParticipant`` (or OVStage's
``IOrdinalParticipant``) and attach with
``attachParticipant(identity, participant, position)`` with a ``std::shared_ptr``. See
:ref:`Runtime-owned participants <isaacsim-simulation-participants>` for the contracts, scheduling,
and teardown behavior. ``close()`` returns the first participant close failure.

Exact timing utilities ``Cadence`` and ``Period`` and participant contracts stay in
``isaacsim::common::interfaces``. See :ref:`Exact activation times
<isaacsim-common-interfaces-api-cpp-timing>` for their headers and independent use.

The declarations and Doxygen comments in ``Simulation.hpp`` are the authoritative C++ reference.
