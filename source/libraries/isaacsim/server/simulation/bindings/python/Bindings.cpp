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

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/ISimulation.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/common/interfaces/nanobind/Checked.hpp>
#include <isaacsim/common/interfaces/nanobind/InterfaceBindings.hpp>
#include <isaacsim/common/interfaces/nanobind/ValuesConversion.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateListener.hpp>
#include <isaacsim/server/simulation/InProcessListener.hpp>
#include <isaacsim/server/simulation/SimulationServer.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/map.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/unique_ptr.h>
#include <nanobind/stl/vector.h>

#include <chrono>
#include <cstdint>
#include <exception>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace nb = nanobind;
namespace interfaces = isaacsim::common::interfaces;
using isaacsim::common::interfaces::bindings::checked;
namespace ovsim = isaacsim::protocol::ovsim;
namespace server = isaacsim::server::simulation;

namespace
{

/** @brief isaacsim.common.exceptions.StatusError, resolved at import and retained for the interpreter lifetime. */
nb::handle g_statusError;

/** @brief Convert a Python exception, keeping a StatusError's code; call with the GIL held. */
interfaces::Status statusFromPython(const nb::python_error& error)
{
    std::string message = "the exception could not be described";
    try
    {
        message = nb::cast<std::string>(nb::str(error.value()));
    }
    catch (const std::exception&)
    {
        // An exception's __str__ may itself raise; keep a usable failure.
    }
    interfaces::StatusCode code = interfaces::StatusCode::eInternalError;
    if (g_statusError && error.matches(g_statusError) && nb::try_cast(error.value().attr("code"), code))
    {
        return interfaces::Status{ code, message, {} };
    }
    const std::string type = nb::cast<std::string>(error.type().attr("__name__"));
    return interfaces::Status{ interfaces::StatusCode::eInternalError, type + ": " + message, {} };
}

/**
 * @brief Make a binder that calls a Python callable on the server's threads.
 * @details The callable is called and released with the GIL held, wherever the server calls or drops the binder.
 */
server::ParticipantBinder pythonBinder(nb::callable callable)
{
    auto held = std::shared_ptr<nb::callable>(new nb::callable(std::move(callable)),
                                              [](nb::callable* released)
                                              {
                                                  // After the interpreter is gone, the callable is left as it is.
                                                  if (!nb::is_alive())
                                                  {
                                                      return;
                                                  }
                                                  nb::gil_scoped_acquire gil;
                                                  delete released;
                                              });
    return [held](const std::string& participantId)
               -> interfaces::Result<std::shared_ptr<interfaces::details::IExecutionEndpoint>>
    {
        nb::gil_scoped_acquire gil;
        try
        {
            nb::object endpoint = (*held)(participantId);
            if (endpoint.is_none())
            {
                return std::shared_ptr<interfaces::details::IExecutionEndpoint>();
            }
            return nb::cast<std::shared_ptr<interfaces::details::IExecutionEndpoint>>(endpoint);
        }
        catch (const nb::python_error& error)
        {
            return interfaces::Unexpected(statusFromPython(error));
        }
        catch (const nb::cast_error&)
        {
            return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                                              "bind_participant must return an IExecutionEndpoint or None",
                                                              {} });
        }
    };
}

/**
 * @brief A server owned by Python, shut down without the GIL: running requests may need it to call the binder.
 */
class PythonServer
{
public:
    explicit PythonServer(std::unique_ptr<server::SimulationServer> started) : m_server(std::move(started))
    {
    }
    PythonServer(const PythonServer&) = delete;
    PythonServer& operator=(const PythonServer&) = delete;
    // Python destroys the server while holding the GIL.
    ~PythonServer()
    {
        shutdown();
    }

    /** @brief Shut the server down; called from Python, with the GIL held, which it releases meanwhile. */
    void shutdown()
    {
        nb::gil_scoped_release release;
        m_server->shutdown();
    }

private:
    std::unique_ptr<server::SimulationServer> m_server;
};

/** @brief A system-clock time point from nanoseconds since the clock's epoch. */
std::chrono::system_clock::time_point deadlineFrom(int64_t deadlineNs)
{
    return std::chrono::system_clock::time_point(
        std::chrono::duration_cast<std::chrono::system_clock::duration>(std::chrono::nanoseconds(deadlineNs)));
}

/** @brief Convert an in-process read to Python; call with the GIL held. */
nb::tuple readToPython(const server::InProcessRead& read)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.server.simulation");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "InProcessReads.toPython");
    nb::list sets;
    for (const auto& set : read.sets)
    {
        nb::list columns;
        for (const auto& column : set.columns)
        {
            const auto* values = std::get_if<interfaces::Values>(&column.rows);
            nb::object rows = values ? interfaces::bindings::valuesToPython(*values) :
                                       nb::cast(std::get<std::vector<isaacsim::common::array::Array>>(column.rows));
            columns.append(nb::make_tuple(column.attribute, column.packedKind, column.typeName, rows));
        }
        sets.append(nb::make_tuple(set.timeNs, set.paths, columns));
    }
    return nb::make_tuple(sets, read.leftOut);
}

} // namespace

NB_MODULE(_bindings, module)
{
    module.doc() = "Serve a simulation to other processes over the World State protocol.";
    // isaacsim.common.exceptions registers the translator that raises StatusError, isaacsim.common.interfaces
    // registers the ISimulation and IExecutionEndpoint types, and isaacsim.protocol.ovsim the IWorldStateListener type.
    g_statusError = nb::object(nb::module_::import_("isaacsim.common.exceptions").attr("StatusError")).release();
    nb::module_::import_("isaacsim.common.interfaces");
    nb::module_::import_("isaacsim.protocol.ovsim");
    // Defaults come from the C++ settings, so the two cannot drift.
    const server::SimulationServerConfig serverDefaults;
    const auto nanoseconds = [](std::chrono::milliseconds duration)
    { return static_cast<int64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count()); };
    // Rounded up, so a positive duration stays positive.
    const auto milliseconds = [](int64_t duration)
    { return std::chrono::ceil<std::chrono::milliseconds>(std::chrono::nanoseconds(duration)); };

    nb::class_<server::SimulationServerConfig>(module, "SimulationServerConfig", "Settings of a SimulationServer.")
        .def(
            "__init__",
            [milliseconds](server::SimulationServerConfig* self, std::string simulationId,
                           std::vector<std::shared_ptr<ovsim::IWorldStateListener>> listeners, std::string accessToken,
                           int64_t maximumWaitNs, std::optional<nb::callable> bindParticipant, bool acceptControl)
            {
                new (self) server::SimulationServerConfig();
                self->simulationId = std::move(simulationId);
                self->listeners = std::move(listeners);
                self->accessToken = std::move(accessToken);
                self->maximumWait = milliseconds(maximumWaitNs);
                self->acceptControl = acceptControl;
                if (bindParticipant)
                {
                    self->bindParticipant = pythonBinder(std::move(*bindParticipant));
                }
            },
            nb::arg("simulation_id"), nb::arg("listeners"), nb::kw_only(),
            nb::arg("access_token") = serverDefaults.accessToken,
            nb::arg("maximum_wait_ns") = nanoseconds(serverDefaults.maximumWait),
            nb::arg("bind_participant") = nb::none(), nb::arg("accept_control") = serverDefaults.acceptControl,
            R"doc(Create server settings.

Args:
    simulation_id: Identifier clients name the simulation by.
    listeners: Accept the requests the server serves, such as ``GrpcListener`` instances of ``isaacsim.transport.grpc``,
        each of which decides its address and request limits. At least one, none listed twice. Every listener serves
        the same server, so a client may use any of them: a participant is bound once whichever listener its requests
        arrive on, and control commands from every listener are applied as one sequence. The server starts them in
        order and shuts them down; a listener serves one server once.
    access_token: Token every request must carry, exactly 32 bytes, or empty to require none.
    maximum_wait_ns: Longest a request waits for progress, in nanoseconds; rounded up to whole milliseconds.
    bind_participant: Called as ``bind_participant(participant_id)`` on a participant's first request, on a server
        thread, to bind a participant that runs in another process; returns its ``IExecutionEndpoint``, for example
        ``simulation.bind_endpoint(context)``, or None if it is not served; ``simulation.endpoint_binder(rate)`` of
        ``isaacsim.simulation`` makes one that binds each participant at one rate. A raised ``StatusError`` keeps its
        code; another exception is an internal error. Without it, requests that name a participant fail with
        UNIMPLEMENTED. The server keeps it until it shuts down, which releases it, so a binder that reaches its own
        server, such as a method of the server's owner, keeps both alive until then; it must not shut its own server
        down, which waits for the request that calls it.
    accept_control: True to accept control commands from other processes on the control participant's route, so they
        can play, pause, step and stop the run, as a joined simulation's ``play``, ``pause``, ``step``, ``step_to``,
        ``run_until`` and ``stop`` send them; the simulation must support control. Anyone who can reach the server can
        then control the run, so set an access token unless the network is trusted. Without it, control commands
        fail with UNIMPLEMENTED.

Example:

.. code-block:: python

    >>> from isaacsim.transport.grpc import GrpcListener, GrpcListenerConfig
    >>> listener = GrpcListener.create(GrpcListenerConfig())
    >>> config = SimulationServerConfig("sim", [listener], bind_participant=lambda participant_id: None))doc")
        .def_rw("simulation_id", &server::SimulationServerConfig::simulationId,
                "Identifier clients name the simulation by.")
        .def_prop_rw(
            "listeners",
            [](const server::SimulationServerConfig& self)
            {
                // A tuple, so changing the returned value in place fails instead of leaving the settings unchanged.
                return nb::tuple(nb::cast(self.listeners));
            },
            [](server::SimulationServerConfig& self, std::vector<std::shared_ptr<ovsim::IWorldStateListener>> listeners)
            { self.listeners = std::move(listeners); },
            nb::for_getter(nb::sig(
                "def listeners(self) -> tuple[isaacsim.protocol.ovsim.bindings._bindings.IWorldStateListener, ...]")),
            "Accept the requests the server serves; assign a new sequence to change them.")
        .def_rw("access_token", &server::SimulationServerConfig::accessToken,
                "Token every request must carry, or empty to require none.")
        .def_prop_rw(
            "maximum_wait_ns",
            [nanoseconds](const server::SimulationServerConfig& self) { return nanoseconds(self.maximumWait); },
            [milliseconds](server::SimulationServerConfig& self, int64_t value)
            { self.maximumWait = milliseconds(value); },
            "Longest a request waits for progress, in nanoseconds.")
        .def_rw("accept_control", &server::SimulationServerConfig::acceptControl,
                "Whether other processes can play, pause, step and stop the run.");

    nb::class_<PythonServer>(module, "SimulationServer",
                             R"doc(Serves a simulation's run through the host's context, and the participants it binds,
over the OV Sim World State protocol, through the listeners of its settings. Over an unencrypted listener, such as a
``GrpcListener``, listen on a loopback address unless the network is trusted.)doc")
        .def_static(
            "start",
            [](std::shared_ptr<interfaces::ISimulation> simulation, std::shared_ptr<interfaces::IContext> context,
               server::SimulationServerConfig config)
            {
                auto data = isaacsim::common::interfaces::bindings::requireData(context);
                auto started = [&]
                {
                    nb::gil_scoped_release release;
                    return server::SimulationServer::start(std::move(simulation), std::move(data), std::move(config));
                }();
                return std::make_unique<PythonServer>(checked(std::move(started)));
            },
            nb::arg("simulation"), nb::arg("context"), nb::arg("config"),
            R"doc(Start serving a simulation's run through the host's context.

Plain-route reads and writes, and ``ReadSimulationTime``, are served by the context: reads get live values while
nothing runs, the published state during a run, and World State at an end ordinal, leaving out engine data the context
refuses and naming why in ``isaacsim-status-details``. A write that sets a time, on the request or on any update, is
refused whole with ``INVALID_ARGUMENT`` before anything is applied: the plain route carries no participant identity. A
write is taken as the context takes host code's: before the first start a single write authors the stage at once. A
batch that the context does not take as one is refused with the context's status code, and with those of its details that the ``isaacsim-status-details`` trailer
carries, such as ``scalar_fallback``; nothing of it is written. A key that names no single prim is refused with
``INVALID_ARGUMENT``. A path list that names a ``/__sp`` prim reads one sealed state of World State, except for the
initial world, as the C++ API docs of ``SimulationServer`` describe. The participant and control routes serve the
simulation. An opted-in read of a table is one ``read_attributes`` call of the context. A plain read of prims whose rows
would mix a schema fallback with a value stored with another type answers one result set per type. Every
call through the context, including ``ReadSimulationTime``, is refused with ``run_retired`` once the simulation's
``close`` has begun or another simulation replaced it, also after earlier requests read the time. Anyone who holds the
access token can make such reads, as any other request.

Args:
    simulation: The simulation to serve, such as an ``isaacsim.simulation.Simulation``.
    context: The host's context over the simulation's stage, such as
        ``isaacsim.context.local.make_local_context(stage_id, Backend.OVSTAGE)``. The server holds it until it shuts
        down, and releases it after the simulation.
    config: Server settings.

Returns:
    The running server.

Raises:
    StatusError: If the settings are invalid (INVALID_ARGUMENT); a listener lacks a capability the protocol needs
        (NOT_SUPPORTED); the context has no data access (NOT_SUPPORTED); the context does not serve the simulation's
        run over the same stage (INVALID_ARGUMENT, before any listener starts); or a listener started before or cannot
        accept requests, as when its address cannot be bound (PRECONDITION_FAILED), the listeners started before it
        then shut down.

Example:

.. code-block:: python

    >>> listener = GrpcListener.create(GrpcListenerConfig())
    >>> server = SimulationServer.start(simulation, context, SimulationServerConfig("sim", [listener]))
    >>> address = f"127.0.0.1:{listener.port}")doc")
        .def("shutdown", &PythonServer::shutdown,
             R"doc(Stop accepting requests, close the participants it serves, shut its listeners down, wait for running
requests, and release the simulation, then the context. Collecting the server shuts it down too.)doc")
        .def(
            "__enter__", [](PythonServer& self) -> PythonServer& { return self; }, nb::rv_policy::reference,
            "Enter the context and return this server.")
        .def(
            "__exit__", [](PythonServer& self, nb::args) { self.shutdown(); }, "Shut the server down.");

    // Internal: the host application's HTTP reads, served in its own process. Every call releases the GIL while the
    // server handles it, and converts its answer to Python after the call has ended.
    nb::class_<server::InProcessListener, ovsim::IWorldStateListener>(
        module, "_InProcessReads",
        R"doc(Internal. A listener for World State reads made in the server's own process, with no network endpoint.

Its calls carry no request metadata, and are cancelled at their deadline or once the listener shuts down; a single call
cannot be cancelled otherwise. Calls carry no access token, so a server configured with one refuses them as
UNAUTHENTICATED.

A failed call raises the ``StatusError`` the server reported, with the call's code name, such as
``"FAILED_PRECONDITION"``, in its ``call_code`` detail. Before the run's first start the server refuses the ``/__sp``
read itself, with ``OUT_OF_RANGE`` and a ``call_code``. An expired deadline may be reported as ``"CANCELLED"`` rather
than ``"DEADLINE_EXCEEDED"``, as the server checks the call's cancellation first. The listener's own failures carry no
``call_code``: ``STOPPED`` while it does not serve calls, before its server starts it or once shut down;
``OUT_OF_RANGE`` when ``/__sp`` holds no mapping yet or no time step is complete; ``PRECONDITION_FAILED`` for a time
without an ordinal; ``INVALID_ARGUMENT`` for a filter the protocol cannot encode; and ``DATA_LOSS`` for an invalid
mapping or a result set without prim paths. Times convert with the run's mapping, read from ``/__sp``,
asked again while absent, and then kept. A read or an arm lookup takes the context's lease, which refuses a deadline
that has already passed even when the context is free, so such a call answers ``"CANCELLED"`` or
``"DEADLINE_EXCEEDED"``; only ``read_simulation_time`` answers past its deadline. A path that names no single prim is
left out, as a prim that does not exist.)doc")
        .def_static(
            "create", []() { return std::make_shared<server::InProcessListener>(); },
            "Create a listener, to list in a ``SimulationServerConfig``.")
        .def(
            "read",
            [](server::InProcessListener& self, std::string simulationId, std::vector<std::string> select,
               std::optional<std::vector<std::string>> paths, std::vector<std::string> has, int64_t endNs,
               std::optional<int64_t> startNs, int64_t deadlineNs)
            {
                const server::InProcessReadRequest request{
                    std::move(simulationId), std::move(select), std::move(paths), std::move(has), endNs, startNs,
                    deadlineFrom(deadlineNs)
                };
                auto read = [&]
                {
                    nb::gil_scoped_release release;
                    return self.read(request);
                }();
                return readToPython(checked(std::move(read)));
            },
            nb::arg("simulation_id"), nb::arg("select"), nb::arg("paths").none(), nb::arg("has"), nb::arg("end_ns"),
            nb::arg("start_ns").none(), nb::arg("deadline_ns"),
            R"doc(Read selected attributes at the end of a time step, with the time of each result set.

The read has history ``LATEST_TIMESTAMPED`` and no wait.

Args:
    simulation_id: The server's simulation identifier.
    select: The attributes to read; ``usd-path`` is added when absent.
    paths: The prims to read, or None for every prim. A list that names no prim answers no sets without a call.
    has: Attributes a prim must have, each one ``HAS`` predicate.
    end_ns: The end time, in nanoseconds. Callers pass a checked time.
    start_ns: The start time, in nanoseconds, or None.
    deadline_ns: When the call's waits end, in system-clock nanoseconds since the epoch, as ``time.time_ns()``.

Returns:
    ``(sets, left_out)``: each set is ``(time_ns, paths, columns)``, and each column ``(attribute, packed_kind,
    type_name, rows)``, with the wire arm, such as ``"packed_float3"``, the semantic type name or None, and the values,
    as an array, text, or a list of one array per prim when array values differ in length. ``left_out`` is the
    ``isaacsim-status-details`` trailer, or None.

Raises:
    StatusError: The failure, as the class describes.)doc")
        .def(
            "read_simulation_time",
            [](server::InProcessListener& self, const std::string& simulationId, int64_t deadlineNs)
            {
                auto time = [&]
                {
                    nb::gil_scoped_release release;
                    return self.readSimulationTime(simulationId, deadlineFrom(deadlineNs));
                }();
                return checked(std::move(time));
            },
            nb::arg("simulation_id"), nb::arg("deadline_ns"),
            R"doc(Read the latest time step the simulation completed.

Args:
    simulation_id: The server's simulation identifier.
    deadline_ns: When the call's waits end, in system-clock nanoseconds since the epoch.

Returns:
    The time in nanoseconds of the latest complete time step.

Raises:
    StatusError: ``OUT_OF_RANGE`` until time step 0 is complete, which is after the run starts, once every participant
        has sealed it; or another failure, as the class describes.)doc")
        .def(
            "arms",
            [](server::InProcessListener& self, const std::string& simulationId, const std::vector<std::string>& paths,
               const std::vector<std::string>& names, int64_t deadlineNs)
            {
                auto arms = [&]
                {
                    nb::gil_scoped_release release;
                    return self.readArms(simulationId, paths, names, deadlineFrom(deadlineNs));
                }();
                return checked(std::move(arms));
            },
            nb::arg("simulation_id"), nb::arg("paths"), nb::arg("names"), nb::arg("deadline_ns"),
            R"doc(Read the wire arm of the latest values of attributes of prims, without converting the values.

The read is untimed, with history ``LATEST`` and no wait.

Args:
    simulation_id: The server's simulation identifier.
    paths: The prims. A list that names no prim answers no arms without a call.
    names: The attributes.
    deadline_ns: When the call's waits end, in system-clock nanoseconds since the epoch.

Returns:
    The wire arm, such as ``"packed_float3"``, of each ``(path, attribute)`` the server returned a value for.
    ``usd-path`` has no arm.

Raises:
    StatusError: The failure, as the class describes.)doc");
}
