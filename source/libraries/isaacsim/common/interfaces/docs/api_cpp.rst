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

.. _isaacsim-common-interfaces-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Include the headers under ``isaacsim/common/interfaces``. Link ``isaacsim::common-interfaces``. The
types are in the ``isaacsim::common::interfaces`` namespace.

.. _isaacsim-common-interfaces-api-cpp-timing:

Exact activation times
======================

``Cadence.hpp`` declares ``Cadence``, an exact rational cadence created from a
``SimulationViewContext`` or a ``RationalRate``. ``Period.hpp`` supplies immutable ``getTimeAt`` and
``getIndexAtOrAfter`` calculations from time zero. These utilities need only the header-only
``isaacsim::common-interfaces`` target. Native engines can use them without the local simulation
implementation:

.. code-block:: cpp

    #include <isaacsim/common/interfaces/Cadence.hpp>

    namespace interfaces = isaacsim::common::interfaces;

    auto cadence = interfaces::Cadence::create(interfaces::RationalRate{ 30000, 1001 });
    if (cadence.hasValue())
    {
        const auto first = cadence.getValue().getNextTime().getValue(); // 0
        cadence.getValue().accept(first).getValue();
    }

Reading the next time does not advance the cadence. Only an accepted activation advances it.
Use ``Period`` for stateless time calculations. Each operation returns a checked ``Result``.
An activation time is the exact multiple of the period rounded to the nearest nanosecond, half ties
later. ``details/AnchoredCadence.hpp`` declares ``computeAnchoredActivationTime``, which computes it
with overflow checks, and ``computeAnchoredFloor``, its floor counterpart for the inverse lookup.

.. _isaacsim-common-interfaces-api-cpp-result:

Results
=======

A function that can fail returns ``Result<T>``. On success, return a value directly. On failure,
return ``Unexpected`` with a ``Status``:

.. code-block:: cpp

    #include <isaacsim/common/interfaces/Types.hpp>

    namespace interfaces = isaacsim::common::interfaces;

    interfaces::Result<int> parsePort(int value)
    {
        if (value <= 0 || value > 65535)
        {
            return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eOutOfRange,
                                                              "Port is outside 1-65535",
                                                              { { "port", std::int64_t{ value } } } });
        }
        return value;
    }

A caller checks the result before it reads the value or the error:

.. code-block:: cpp

    const auto port = parsePort(70000);
    if (!port.hasValue())
    {
        const interfaces::Status& error = port.getError();
        // error.code == StatusCode::eOutOfRange; error.details.at("port") holds the offending value.
    }

``Status::details`` maps names to ``DetailValue``, a ``std::variant`` of ``bool``, ``std::int64_t``,
``double``, and ``std::string``. Use ``Result<void>`` for operations that return no value. Its
default constructor represents success. For non-void results, supply a value or an ``Unexpected``. A
successful ``Result<bool>`` holding ``false`` still reports ``hasValue() == true``.

Call ``getValue()`` to read a success or throw ``StatusError`` for a failure. This exception keeps
the complete ``Status`` and derives from ``isaacsim::common::exceptions::IsaacSimException``. This
check also applies to ``Result<void>::getValue()``. Access on a mutable rvalue transfers the failure
status into the exception. Successful rvalue access returns an rvalue reference so callers can
transfer move-only values.

For code that handles failures without exceptions, first examine ``hasValue()``. Call ``getError()``
only on a failed result. If you call it on a successful result, the call violates its precondition.

Results store one active value or error in shared storage. For copy and move assignment, both
payloads must support the corresponding construction and assignment operations. At least one
alternative must also have a nonthrowing move constructor. These constraints follow C++17 type
traits for the value and ``Status`` on the current toolchain. Unsupported assignments are
unavailable at compile time. A void success imposes no value-payload requirements. Payload
destructors must be nonthrowing so that the end of the previous alternative cannot interrupt
replacement. If construction of a replacement alternative throws, the previous alternative is
retained. If assignment within the same alternative throws, that alternative remains active, but
its payload may have changed.

Assignment of a value from the held error is supported only when the value has a nonthrowing move
constructor. Otherwise, first create an independent source. Non-owning values such as views and
pointers do not extend the lifetime of the data they refer to.

Renderer selection
==================

``IRendererSelection`` is an optional capability for renderer-wide selection outlines. Its default
``supportsSelectionOutline()`` returns false, and ``setSelectionOutline()`` returns
``eNotSupported``. Supporting renderers override both methods. The setter accepts absolute prim
paths, ignores duplicates, and clears selection for an empty list. It must be safe to call from any
thread and queue changes for the rendering thread without authoring scene attributes. Success
indicates a queued update. The host requests a presentation frame while paused. A replacement
renderer starts empty, so the host restores its selection.

.. _isaacsim-common-interfaces-api-cpp-participant:

Participants
============

``IParticipant`` supplies the next activation time and ``close()`` for an engine. A host runs this
engine on its own worker thread. A host drives a participant through a capability. Implement
``IViewParticipant`` to read and write simulation data through an ``ISimulationView``. On
attachment, a host rejects a participant whose capabilities it cannot drive:

.. code-block:: cpp

    #include <isaacsim/common/interfaces/IParticipant.hpp>

    namespace interfaces = isaacsim::common::interfaces;

    class Engine : public interfaces::IViewParticipant
    {
    public:
        interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> view) override
        {
            m_view = std::move(view); // Reads observe the current input; writes are this participant's output.
            return {};
        }

        interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
        {
            return m_next;
        }

        interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
        {
            m_next = activation.time + 16'666'667;
            interfaces::Values values(isaacsim::common::array::Array(std::vector<int64_t>{ activation.time }));
            auto written = m_view->write(std::string("/Engine"), "time", std::move(values));
            if (!written)
                return interfaces::Unexpected(written.getError());
            return true; // Reports that this activation wrote output; publication follows the writes.
        }

        interfaces::Result<void> close() override
        {
            return {};
        }

    private:
        std::shared_ptr<interfaces::ISimulationView> m_view;
        interfaces::Timestamp m_next = 0;
    };

``ParticipantActivation`` carries the activation ``time`` and the ``elapsed`` duration since the
participant's previous activation, which is zero for its first.

.. _isaacsim-common-interfaces-api-cpp-control:

Simulation control
==================

``ISimulation`` declares creation, continuous or bounded execution, stop, failure, cleanup, and
state/time observations; it has no data access and no base class. Data goes through contexts and
participant views. Common is the only dependency of its header and target. Local participant
configuration remains on the concrete implementation.

``ISimulationControl`` and ``IWaitHandle`` declare the contract for a simulation backend. This
contract lets a host inspect timing, step to a target time, and register asynchronous completion.
Cancelling the completion handle suppresses delivery without cancelling execution. ``runUntil()``
starts a run to a time, or moves the target of the run in progress, and ``pause()`` pauses it at
the earliest time it can stop at; neither waits. ``waitForRunChange()`` waits until the run
changes from an observation, as ``isRunChange()`` defines it: a start, pause, stop, failure, moved
target, or a paused run at another time, not the steps of a running one. A local simulation's
caller sleeps until the simulation signals the change; a joined one without participants
follows its host's change-wait reads. The local ``isaacsim::simulation::Simulation`` implements this
contract. ``IData`` declares batched attribute reads and writes at the current or an explicit
time. A path-list read of a prim that is missing or lacks the value fails with
``StatusCode::eInvalidArgument``, as a shorter result would shift its rows, and
``details/Absence.hpp`` marks that failure with ``details::makeAbsent()`` so that
``details::isAbsent()`` tells it from a malformed request. A read that refuses rows that cannot
form one array, because they differ in element type or shape, also fails with
``StatusCode::eInvalidArgument``, and ``details::isIncompatibleRows()`` tells it apart; a provider
may refuse values that differ in element type without that detail, as an OVStage stage read does. On
OVStage, a read that selects prims storing the attribute together with prims that show an unauthored
schema fallback of another type can return the fallback's bytes read as the stored type, or read
that prim as if it had no value. Read such prims separately.
``StatusCode::eNotFound`` is left to
structural operations, such as removing a prim that does not exist. Implementations may broadcast
a single value to every path, which the OV Sim reference does not: it takes one row per path. A
later release removes the broadcast together with stage-context reads naming declared types.

``IContext`` is an empty interface for the simulation objects that client APIs operate on: stage contexts and
views. ``ISimulationView`` derives from it; ``ISimulation`` does not. A context provides its capabilities by
also implementing ``IData``, ``IPrim`` or ``IStage``, and callers discover them with a dynamic cast.

The stage lifecycle differs from the OV Sim reference, which a later release aligns: the reference creates a stage
once from a source, which may be another stage, copying it in, and has no ``finalize()``, no re-creation after
``close()`` and no attaching or borrowing. ``IStage`` takes a path or serialized USD as a source and sink, and its
implementations add ``finalize()`` and, for some, a borrowing form.

``IStage`` declares only stage creation, saving, references and parameters: it does not derive from ``IData`` or
``IPrim``, so a stage implementation lists ``IContext``, ``IData``, ``IPrim`` and ``IStage``. Python binds every
context with ``IContext`` as its base, so ``IContext`` must be the first C++ base class; the binding adds the other
operations with ``bindDataOperations``, ``bindPrimOperations`` and ``bindStageOperations`` from
``nanobind/InterfaceBindings.hpp``. Bindings that accept any context and need data access use ``requireData``.
Other bindings raise ``StatusError`` for a failed ``Result`` with ``checked()`` from ``nanobind/Checked.hpp``.

The declarations and Doxygen comments in the public headers are the authoritative C++ reference.

Reusable selections
===================

Include ``isaacsim/common/interfaces/Query.hpp``. Keep a query across repeated operations:

.. code-block:: cpp

    auto selected = interfaces::PrimPaths({"/World/B", "/World/A", "/World/B"});
    auto types = data.read(selected, "usd-prim-type");
    auto parents = data.read(selected, "usd-parent");

    interfaces::Query cubes;
    cubes.prefix("usd-path", "/World/").contains("usd-prim-type", "Cube");
    auto paths = data.read(cubes, "usd-path");

``Query()`` selects all prims. ``PrimPaths({})`` selects none. Path lists preserve order and
duplicates. Query copies share their opaque implementation cache. An edit to a copy detaches its
description and cache. Each call evaluates predicate membership. See
:ref:`isaacsim-common-interfaces-api-python` for the supported predicate subset.

Implementations override the Query overload. Shared non-virtual overloads normalize ``Paths`` and
initializer lists and dispatch to that implementation. Derived classes must expose those overloads
with ``using`` declarations, for example ``using IData::read;`` and
``using IData::write;``. Explicit Query constructors keep string and path-list conversion
unambiguous. Data writes reject predicate queries with ``eNotSupported``.
