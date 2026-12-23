// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/common/interfaces/nanobind/Checked.hpp>
#include <isaacsim/common/interfaces/nanobind/InterfaceBindings.hpp>
#include <isaacsim/context/remote/RemoteContext.hpp>
#include <isaacsim/context/remote/RemoteExecutionEndpoint.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateConnection.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace nb = nanobind;
namespace interfaces = isaacsim::common::interfaces;
namespace ovsim = isaacsim::protocol::ovsim;
namespace remote = isaacsim::context::remote;

using isaacsim::common::interfaces::bindings::checked;

namespace
{

/** @brief Hand an owner to Python, which releases it without the GIL: releasing it may join native workers. */
template <class T>
std::shared_ptr<T> releasedWithoutGil(std::shared_ptr<T> owner)
{
    auto* pointer = owner.get();
    return std::shared_ptr<T>(pointer,
                              [owner = std::move(owner)](T*) mutable
                              {
                                  nb::gil_scoped_release release;
                                  owner.reset();
                              });
}

int64_t nanoseconds(std::chrono::milliseconds duration)
{
    return static_cast<int64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count());
}

/** @brief Convert nanoseconds to milliseconds, rounded up so a positive duration stays positive. */
std::chrono::milliseconds milliseconds(int64_t durationNs)
{
    return std::chrono::ceil<std::chrono::milliseconds>(std::chrono::nanoseconds(durationNs));
}

using SyncedInputs = std::vector<std::pair<std::vector<std::string>, std::string>>;

remote::RemoteContextConfig makeConfig(std::shared_ptr<ovsim::IWorldStateConnection> connection,
                                       std::string simulationId,
                                       std::string accessToken,
                                       int64_t deadlineNs,
                                       int64_t pollIntervalNs,
                                       SyncedInputs sync)
{
    remote::RemoteContextConfig config;
    config.connection = std::move(connection);
    config.simulationId = std::move(simulationId);
    config.accessToken = std::move(accessToken);
    config.deadline = milliseconds(deadlineNs);
    config.pollInterval = milliseconds(pollIntervalNs);
    for (auto& [paths, attribute] : sync)
    {
        config.syncedInputs.push_back({ std::move(paths), std::move(attribute) });
    }
    return config;
}

} // namespace

NB_MODULE(_bindings, module)
{
    module.doc() =
        "Join, from another process, a simulation that a simulation server serves: its simulation context and the "
        "execution endpoint of a participant.";
    // isaacsim.common.exceptions registers the translator that raises StatusError in Python.
    nb::module_::import_("isaacsim.common.exceptions");
    // isaacsim.common.interfaces registers the IContext and IExecutionEndpoint base classes; isaacsim.context.usd
    // the Backend enum; isaacsim.protocol.ovsim the IWorldStateConnection type; isaacsim.simulation the Simulation
    // type.
    nb::module_::import_("isaacsim.common.interfaces");
    nb::module_::import_("isaacsim.context.usd");
    nb::module_::import_("isaacsim.protocol.ovsim");
    nb::module_::import_("isaacsim.simulation");

    auto contextClass =
        nb::class_<remote::RemoteContext, interfaces::IContext>(
            module, "RemoteContext",
            R"doc(Simulation context of a process that joins a simulation another process hosts and serves.

With a local stage, the context has the two phases of a ``LocalContext``. Before ``finalize()``, operations go to
the OpenUSD stage opened in this process. ``finalize()`` loads that stage into an OVStage stage of this
process, given by ``stage_id``, which the native participants of ``simulation`` run against. Afterwards reads and writes
go to the host's simulation data: a read returns the host's latest values, or its values at a given time. An Isaac Sim
host's server answers reads from the host's context: without a time, its live values while no run is in progress, and
the published state during a run. It takes a write without a time through that context as host code's: before the
first start it authors the host's stage at once; once the run has started, engine data is a command that physics applies
before its next step, also while paused, where physics runs in the host's process. Another host writes it at its
earliest input position.
Structural queries, including untimed ``read`` calls of the structural ``usd-`` attributes such as ``usd-prim-type``,
answer from this process's stage, whose structure is the host's; structural edits raise NOT_SUPPORTED, as the host's
structure is fixed once its run starts. With ``stage_free=True``, data reads and writes go to the host and ``is_a()``
uses its prim type hierarchy query. An explicit path the host omits from World State, such as an over, raises
NOT_FOUND. A malformed path raises INVALID_ARGUMENT. Operations that require a local stage raise
NOT_SUPPORTED. Writes use the declaration shared by the host prims when their schemas are available in the client's
registry. Otherwise every write goes as given, and an Isaac Sim host's context gives computed fields, such as poses,
masses and articulation properties, the outcome it gives host code. Untyped numbers of rank three travel as the tuple
array that decodes to their shape and dtype, such as ``float2[]`` for a float32 masked edit; any other untyped value of
rank three or more raises INVALID_ARGUMENT, unless the host stores a type that keeps their shape. So ``set_dof_limits``,
``set_dof_friction_properties`` and ``set_dof_drive_model_properties`` with ``dof_indices`` or a missing component,
``set_dof_drive_types`` with ``dof_indices``, ``set_link_enabled_gravities`` with ``link_indices``, and masked setters
given int64 values raise it. Untimed
reads can use registered schema defaults for missing values. In stage-free mode, ``close()`` closes
the joined simulation. Construction does not contact the host. Failures raise ``StatusError``.

Example:

.. code-block:: python

    >>> from isaacsim.context.remote import make_remote_context
    >>> from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig
    >>>
    >>> connection = GrpcConnection.create(GrpcConnectionConfig("127.0.0.1:50051"))
    >>> context = make_remote_context(connection, "sim")
    >>> context.create()
    >>> context.define_prim("/World/Body", "Cube")
    >>> context.finalize()
    >>> simulation = context.simulation
    >>> simulation.create()
)doc")
            .def(
                "close", [](remote::RemoteContext& self) { checked(self.close()); },
                nb::call_guard<nb::gil_scoped_release>(),
                R"doc(Close the joined simulation in stage-free mode, or the local stage in the authoring phase.

In the local simulation phase, this method closes the joined simulation before closing the stage. In the authoring
phase, the joined simulation stays open. Once the joined simulation is closed, the context's reads and writes raise
PRECONDITION_FAILED with the ``run_retired`` detail before they reach the host.

Releases the GIL, as closing the simulation joins its native participants' workers.

Raises:
    StatusError: If the local stage was not created (PRECONDITION_FAILED), or closing fails.)doc")
            .def_prop_ro("is_simulating", &remote::RemoteContext::isSimulating,
                         "Whether the context is in its local simulation phase. False in stage-free mode.")
            .def_prop_ro("stage_id", &remote::RemoteContext::getStageId,
                         R"doc(Identifier of this process's stage, OpenUSD before ``finalize()`` and OVStage after, or -1.

It is valid until the next ``finalize()`` or ``close()``, or until the context is released.)doc")
            .def_prop_ro(
                "connection", [](const remote::RemoteContext& self) { return self.getConfig().connection; },
                "Connection to the host's World State service, which the context's clients share.")
            .def_prop_ro(
                "simulation_id", [](const remote::RemoteContext& self) { return self.getConfig().simulationId; },
                "Identifier of the simulation the host serves.")
            .def_prop_ro(
                "simulation", [](const remote::RemoteContext& self) { return releasedWithoutGil(self.getSimulation()); },
                R"doc(The simulation another process hosts, which the context joined as it was made.

It has the API of one in the host's process, over the host's run. Call ``create()``, then attach this process's
participants with ``attach_participant`` as the host attached them: the host decides their binding, and the arguments
given here are checked against it when a participant first takes part. Views bound with ``bind_view`` step as the
participant of that identity; a process of views only needs no stage. A native participant runs here at a fixed rate
against the context's stage, so attach it after ``finalize()``; the host attaches it with ``initialization=True``, else
it fails with INVALID_ARGUMENT, and a reactive one raises NOT_SUPPORTED. Inside each activation of the native
participant, before it runs, the inputs it declares and those in ``sync`` are read from the host at the activation's
time into that stage, one read per set of prims (the attributes over them in any order share it); prims the host lacks,
or that lack an attribute, are skipped. The attribute values it wrote are sent back with its step write. Hidden
attributes (named ``_`` or ``usd-``) and runtime multi-array values are not sent; nor are world matrices, which the host
derives from the local transforms. ``read`` and ``write`` read and write the host's data. ``wait()`` returns once this
process's participants see the host's run end. A binding that differs from the host's, and ``close()``, end this
process's part, and the host's run does not wait for it: it fails, as it does on ``stop()`` unless the host accepts
control. ``fail()`` reports the failure to the host, which fails its run. Each reaches the host once a participant has
passed its run barrier. A participant's ``close()`` cannot close its own simulation. ``play``, ``pause``, ``step``,
``step_to``, ``run_until`` and ``stop`` control the host's run when its server sets ``accept_control``, so a process
without participants can drive it, and ``state`` and ``wait()`` then follow the host's run; otherwise they raise
NOT_SUPPORTED, as suspending participants always does, and the ``state`` of a process without participants is
UNSPECIFIED, with ``current_time`` the host's. Once it is closed, its reads, writes and commands raise
PRECONDITION_FAILED with the ``run_retired`` detail, and ``current_time`` reads 0.)doc");
    interfaces::bindings::bindDataOperations(contextClass);
    interfaces::bindings::bindPrimOperations(contextClass);
    interfaces::bindings::bindStageOperations(contextClass, { "close" });

    const remote::RemoteContextConfig defaults;
    module.def(
        "make_remote_context",
        [](std::shared_ptr<ovsim::IWorldStateConnection> connection, std::string simulationId, std::string accessToken,
           int64_t deadlineNs, int64_t pollIntervalNs, SyncedInputs sync, bool stageFree)
        {
            auto config = makeConfig(std::move(connection), std::move(simulationId), std::move(accessToken), deadlineNs,
                                     pollIntervalNs, std::move(sync));
            config.stageFree = stageFree;
            return releasedWithoutGil(checked(remote::makeRemoteContext(std::move(config))));
        },
        nb::arg("connection"), nb::arg("simulation_id"), nb::kw_only(), nb::arg("access_token") = defaults.accessToken,
        nb::arg("deadline_ns") = nanoseconds(defaults.deadline),
        nb::arg("poll_interval_ns") = nanoseconds(defaults.pollInterval), nb::arg("sync") = SyncedInputs{},
        nb::arg("stage_free") = defaults.stageFree,
        R"doc(Construct a context, without a stage, that joins a simulation another process hosts.

Args:
    connection: Connection to the host's World State service, such as a ``GrpcConnection`` of
        ``isaacsim.transport.grpc``. The context's data, its simulation's control and its participants' endpoints all
        call the host over it.
    simulation_id: Identifier of the simulation the host serves.
    access_token: Token sent with every request, exactly 32 bytes, or empty to send none.
    deadline_ns: Longest each call to the host that does not wait for the run may take, in nanoseconds; rounded up to
        whole milliseconds.
    poll_interval_ns: Longest one request of ``simulation`` waits on the host for the run, in nanoseconds; rounded up to
        whole milliseconds.
    sync: Inputs this process's stage keeps in sync with the host, as ``(paths, attribute)`` pairs, beside those the
        simulation's native participant declares: inside each activation of the native participant, before it runs, the
        values at the activation's time are read from the host into this stage. Paths are absolute prim paths, at least
        one; the attribute is visible: not empty, without ``*``, and not starting with ``_`` or ``usd-``.

    stage_free: Use the host for data access and prim type checks. Incompatible with ``sync``.

Returns:
    The joined context. With ``stage_free=False``, call ``create()`` before authoring.

Raises:
    StatusError: If the settings are invalid, including a ``sync`` input (INVALID_ARGUMENT), or the connection lacks a
        capability the protocol needs (NOT_SUPPORTED).

Example:

.. code-block:: python

    >>> from isaacsim.context.remote import make_remote_context
    >>> from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig
    >>>
    >>> connection = GrpcConnection.create(GrpcConnectionConfig("127.0.0.1:50051"))
    >>> context = make_remote_context(connection, "sim")
    >>> context.is_simulating
    False
)doc");
    module.def(
        "make_remote_context",
        [](std::shared_ptr<ovsim::IWorldStateConnection> connection, std::string simulationId, int64_t stageId,
           isaacsim::context::usd::Backend backend, std::string accessToken, int64_t deadlineNs, int64_t pollIntervalNs,
           SyncedInputs sync)
        {
            return releasedWithoutGil(checked(remote::makeRemoteContext(
                makeConfig(std::move(connection), std::move(simulationId), std::move(accessToken), deadlineNs,
                           pollIntervalNs, std::move(sync)),
                stageId, backend)));
        },
        nb::arg("connection"), nb::arg("simulation_id"), nb::arg("stage_id"), nb::arg("backend"), nb::kw_only(),
        nb::arg("access_token") = defaults.accessToken, nb::arg("deadline_ns") = nanoseconds(defaults.deadline),
        nb::arg("poll_interval_ns") = nanoseconds(defaults.pollInterval), nb::arg("sync") = SyncedInputs{},
        R"doc(Construct a context over an open stage that the caller keeps owning, which joins a simulation another process
hosts.

As ``make_local_context(stage_id, backend)``: an OpenUSD stage starts the authoring phase, an OVStage stage the
simulation phase, and the context only detaches the stage. Keep it open while the context and the native participants
of its simulation use it.

Args:
    connection: Connection to the host's World State service, such as a ``GrpcConnection`` of
        ``isaacsim.transport.grpc``. The context's data, its simulation's control and its participants' endpoints all
        call the host over it.
    simulation_id: Identifier of the simulation the host serves.
    stage_id: Identifier of an open stage of ``backend``.
    backend: USD runtime that opened the stage.
    access_token: Token sent with every request, exactly 32 bytes, or empty to send none.
    deadline_ns: Longest each call to the host that does not wait for the run may take, in nanoseconds; rounded up to
        whole milliseconds.
    poll_interval_ns: Longest one request of ``simulation`` waits on the host for the run, in nanoseconds; rounded up to
        whole milliseconds.
    sync: Inputs this process's stage keeps in sync with the host, as ``(paths, attribute)`` pairs, beside those the
        simulation's native participant declares: inside each activation of the native participant, before it runs, the
        values at the activation's time are read from the host into this stage. Paths are absolute prim paths, at least
        one; the attribute is visible: not empty, without ``*``, and not starting with ``_`` or ``usd-``.

Returns:
    The context.

Raises:
    StatusError: If the settings are invalid, including a ``sync`` input, or an OVStage stage is outside the
        :ref:`simulation stage convention <isaacsim-libraries-conventions-stages>` (INVALID_ARGUMENT), the connection
        lacks a capability the protocol needs (NOT_SUPPORTED), or no open stage of ``backend`` has the identifier
        (NOT_FOUND).
)doc");

    // Defaults come from the C++ settings, so the two cannot drift.
    const remote::RemoteExecutionEndpointConfig endpointDefaults;

    nb::class_<remote::RemoteExecutionEndpointConfig>(
        module, "RemoteExecutionEndpointConfig", "Settings of a RemoteExecutionEndpoint.")
        .def(
            "__init__",
            [](remote::RemoteExecutionEndpointConfig* self, std::shared_ptr<ovsim::IWorldStateConnection> connection,
               std::string simulationId, std::string participantId, std::string accessToken, int64_t deadlineNs,
               int64_t pollIntervalNs)
            {
                new (self) remote::RemoteExecutionEndpointConfig();
                self->connection = std::move(connection);
                self->simulationId = std::move(simulationId);
                self->participantId = std::move(participantId);
                self->accessToken = std::move(accessToken);
                self->deadline = milliseconds(deadlineNs);
                self->pollInterval = milliseconds(pollIntervalNs);
            },
            nb::arg("connection"), nb::arg("simulation_id"), nb::arg("participant_id"), nb::kw_only(),
            nb::arg("access_token") = endpointDefaults.accessToken,
            nb::arg("deadline_ns") = nanoseconds(endpointDefaults.deadline),
            nb::arg("poll_interval_ns") = nanoseconds(endpointDefaults.pollInterval),
            R"doc(Create endpoint settings.

Args:
    connection: Connection to the host's simulation server, such as a ``GrpcConnection`` of
        ``isaacsim.transport.grpc``; endpoints and other clients may share one.
    simulation_id: Identifier of the simulation.
    participant_id: Identity of the participant, as the host attached it.
    access_token: Token sent with every request, exactly 32 bytes, or empty to send none.
    deadline_ns: Longest a call that does not wait for the run may take, including retries, in nanoseconds; rounded up
        to whole milliseconds.
    poll_interval_ns: Longest one request waits on the server for the run before the client asks again, in
        nanoseconds; rounded up to whole milliseconds.

Example:

.. code-block:: python

    >>> from isaacsim.context.remote import RemoteExecutionEndpointConfig
    >>> from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig

    >>> connection = GrpcConnection.create(GrpcConnectionConfig("127.0.0.1:50051"))
    >>> config = RemoteExecutionEndpointConfig(connection, "sim", "controller")
)doc")
        .def_rw("connection", &remote::RemoteExecutionEndpointConfig::connection,
                "Connection to the host's server, which other clients may share.")
        .def_rw("simulation_id", &remote::RemoteExecutionEndpointConfig::simulationId, "Identifier of the simulation.")
        .def_rw("participant_id", &remote::RemoteExecutionEndpointConfig::participantId, "Identity of the participant.")
        .def_rw("access_token", &remote::RemoteExecutionEndpointConfig::accessToken,
                "Token sent with every request, or empty to send none.")
        .def_prop_rw(
            "deadline_ns", [](const remote::RemoteExecutionEndpointConfig& self) { return nanoseconds(self.deadline); },
            [](remote::RemoteExecutionEndpointConfig& self, int64_t value) { self.deadline = milliseconds(value); },
            "Longest a call that does not wait for the run may take, in nanoseconds.")
        .def_prop_rw(
            "poll_interval_ns",
            [](const remote::RemoteExecutionEndpointConfig& self) { return nanoseconds(self.pollInterval); },
            [](remote::RemoteExecutionEndpointConfig& self, int64_t value) { self.pollInterval = milliseconds(value); },
            "Longest one request waits on the server for the run, in nanoseconds.");

    nb::class_<remote::RemoteExecutionEndpoint, interfaces::details::IExecutionEndpoint>(
        module, "RemoteExecutionEndpoint",
        R"doc(The execution endpoint of a participant whose simulation runs in another process.

The host decides the participant's binding, which the first step receives. Make a view over it with
``isaacsim.simulation.SimulationView.create()``; outputs travel with the step write that ends their
activation.)doc")
        .def_static(
            "connect",
            [](remote::RemoteExecutionEndpointConfig config)
            { return checked(remote::RemoteExecutionEndpoint::connect(std::move(config))); },
            nb::arg("config"),
            R"doc(Create the endpoint; nothing is sent before the first request.

Args:
    config: Endpoint settings.

Returns:
    The endpoint.

Raises:
    StatusError: If the settings are invalid (INVALID_ARGUMENT), or the connection lacks a capability the protocol
        needs (NOT_SUPPORTED).

Example:

.. code-block:: python

    >>> from isaacsim.context.remote import RemoteExecutionEndpoint, RemoteExecutionEndpointConfig
    >>> from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig

    >>> connection = GrpcConnection.create(GrpcConnectionConfig("127.0.0.1:50051"))
    >>> endpoint = RemoteExecutionEndpoint.connect(RemoteExecutionEndpointConfig(connection, "sim", "controller"))
)doc");
}
