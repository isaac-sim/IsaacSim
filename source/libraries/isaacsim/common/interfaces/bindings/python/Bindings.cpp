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

#include <isaacsim/common/array/nanobind/ArrayCaster.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/Cadence.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/ISimulation.hpp>
#include <isaacsim/common/interfaces/ISimulationControl.hpp>
#include <isaacsim/common/interfaces/ISimulationView.hpp>
#include <isaacsim/common/interfaces/Period.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/common/interfaces/details/IParticipantWorker.hpp>
#include <isaacsim/common/interfaces/details/RateConversion.hpp>
#include <isaacsim/common/interfaces/nanobind/InterfaceBindings.hpp>
#include <isaacsim/common/interfaces/nanobind/ValuesConversion.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/map.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/string_view.h>
#include <nanobind/stl/unordered_map.h>
#include <nanobind/stl/variant.h>
#include <nanobind/stl/vector.h>
#include <nanobind/trampoline.h>

#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace nb = nanobind;
namespace interfaces = isaacsim::common::interfaces;

namespace
{
using interfaces::bindings::bindDataOperations;
using interfaces::bindings::bindPrimOperations;
using interfaces::bindings::checked;
using interfaces::bindings::valuesFromPython;

} // namespace

// PyParticipant uses nanobind's trampoline ticket directly so it can return Results instead
// of casting. Re-verify its GIL and error behavior before moving to another major version.
static_assert(NB_VERSION_MAJOR == 2, "PyParticipant relies on nanobind 2 trampoline internals");

namespace
{
/** @brief isaacsim.common.exceptions.StatusError, resolved at import and retained for the interpreter lifetime. */
nb::handle g_statusError;

/** @brief Convert a Python exception, keeping a StatusError category; call with the GIL held. */
interfaces::Status statusFromPython(const nb::python_error& error)
{
    nb::handle value = error.value();
    const std::string message = nb::cast<std::string>(nb::str(value));
    if (g_statusError && error.matches(g_statusError))
    {
        interfaces::StatusCode code = interfaces::StatusCode::eInternalError;
        if (!nb::try_cast(value.attr("code"), code))
        {
            return interfaces::Status{ interfaces::StatusCode::eInternalError,
                                       "StatusError has an invalid code: " + message };
        }
        // Keep diagnostics the participant attached; values outside the typed set are dropped.
        interfaces::StatusDetails details;
        nb::object attached = nb::getattr(value, "details", nb::none());
        if (nb::isinstance<nb::dict>(attached))
        {
            for (auto item : nb::borrow<nb::dict>(attached))
            {
                interfaces::DetailValue detail;
                if (nb::isinstance<nb::str>(item.first) && nb::try_cast(item.second, detail))
                {
                    details.emplace(nb::cast<std::string>(item.first), std::move(detail));
                }
            }
        }
        return interfaces::Status{ code, message, std::move(details) };
    }
    // Keep the message readable and the full traceback as a diagnostic.
    const std::string type = nb::cast<std::string>(error.type().attr("__name__"));
    return interfaces::Status{ interfaces::StatusCode::eInternalError,
                               type + ": " + message,
                               { { "traceback", std::string(error.what()) } } };
}

/**
 * @brief Keep a foreign participant worker registered with Python for its callback loop.
 * @details The registration retains Python thread-local state between callbacks without holding the GIL.
 * The host keeps its worker identity registered until this scoped state is destroyed, including Python
 * thread-local finalizers. This must finish before C++ thread-local destruction, whose ordering across DLLs
 * differs by platform.
 */
class WorkerPythonState
{
public:
    WorkerPythonState() : m_registration(PyGILState_Ensure()), m_thread(PyEval_SaveThread())
    {
    }
    ~WorkerPythonState()
    {
        PyEval_RestoreThread(m_thread);
        PyGILState_Release(m_registration);
    }
    WorkerPythonState(const WorkerPythonState&) = delete;
    WorkerPythonState& operator=(const WorkerPythonState&) = delete;

private:
    PyGILState_STATE m_registration;
    PyThreadState* m_thread;
};

/**
 * @brief Forward the scheduled participant contract to a Python subclass.
 * @details Each call takes the GIL on the host worker thread. Python exceptions and
 * wrong return types become failed Results, so the host attributes and reports them.
 */
template <class Interface, class Context>
class PyParticipant : public Interface, public interfaces::details::IParticipantWorker
{
public:
    NB_TRAMPOLINE(Interface, 6);

    void runWorker(const std::function<void()>& run) override
    {
        if (PyGILState_GetThisThreadState())
        {
            run();
            return;
        }
        WorkerPythonState state;
        run();
    }

    interfaces::Result<void> initialize(std::shared_ptr<Context> data) override
    {
        return _call<void>("initialize", [&](nb::object method) { method(data); });
    }
    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return _call<interfaces::Timestamp>(
            "get_next_activation_time", [](nb::object method) { return nb::cast<interfaces::Timestamp>(method()); });
    }
    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        return _call<bool>("execute", [&](nb::object method) { return nb::cast<bool>(method(activation)); });
    }
    interfaces::Result<void> close() override
    {
        return _call<void>("close", [](nb::object method) { method(); });
    }

protected:
    template <class Value, class Body>
    interfaces::Result<Value> _call(const char* name, Body&& body, bool required = true) const
    {
        // The ticket holds the GIL until it leaves scope, covering Python error cleanup below.
        std::optional<nb::detail::ticket> ticket;
        try
        {
            ticket.emplace(nb_trampoline, name, required);
        }
        catch (const std::exception&)
        {
            // A failed lookup can leave a Python error set on this thread with the GIL released.
            nb::gil_scoped_acquire gil;
            if (PyErr_Occurred() && !PyErr_ExceptionMatches(PyExc_AttributeError))
            {
                nb::python_error lookup;
                return interfaces::Unexpected(statusFromPython(lookup));
            }
            PyErr_Clear();
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eInternalError,
                                    std::string("Participant subclass does not define ") + name + "()" });
        }
        try
        {
            if constexpr (std::is_void_v<Value>)
            {
                if (!ticket->key)
                {
                    return {};
                }
                body(nb_trampoline.base().attr(ticket->key));
                return {};
            }
            else
            {
                return body(nb_trampoline.base().attr(ticket->key));
            }
        }
        catch (const nb::python_error& error)
        {
            return interfaces::Unexpected(statusFromPython(error));
        }
        catch (const nb::cast_error&)
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                    std::string("Participant.") + name + " returned the wrong type" });
        }
    }
};

/** @brief Forward view-specific publication and worker-exit notifications. */
class PyViewParticipant final : public PyParticipant<interfaces::IViewParticipant, interfaces::ISimulationView>
{
public:
    interfaces::Result<void> onPublished() override
    {
        return _call<void>(
            "on_published", [](nb::object method) { method(); }, false);
    }
    interfaces::Result<void> onStopped() override
    {
        return _call<void>(
            "on_stopped", [](nb::object method) { method(); }, false);
    }
};


} // namespace

NB_MODULE(_bindings, module)
{
    module.doc() = "Base types of the common simulation interfaces.";
    // isaacsim.common.exceptions registers the translator that raises StatusError in Python.
    nb::module_::import_("isaacsim.common.exceptions");

    nb::class_<interfaces::details::IExecutionEndpoint>(module, "IExecutionEndpoint",
                                                        R"doc(One participant's access to the execution that schedules it.

An opaque handle. A host binds one with ``Simulation.bind_endpoint()`` to serve the participant to another process, and
the participant's process makes a view over one with ``SimulationView.create()``, such as a
``RemoteExecutionEndpoint`` of ``isaacsim.context.remote``.)doc")
        .def(
            "participant_failed",
            [](interfaces::details::IExecutionEndpoint& self, const std::string& message)
            { checked(self.participantFailed(message)); },
            nb::arg("message"), nb::call_guard<nb::gil_scoped_release>(),
            R"doc(Report the participant's permanent failure, which fails the run.

Args:
    message: Why the participant failed.

Raises:
    StatusError: If the report cannot be delivered or the run already ended.

Example:

``endpoint`` is the endpoint of a participant in a running simulation, such as a ``RemoteExecutionEndpoint``, and the
report ends that run.

.. code-block:: python

    >>> endpoint.participant_failed("sensor disconnected")  # doctest: +SKIP
)doc")
        .def("close", &interfaces::details::IExecutionEndpoint::close, nb::call_guard<nb::gil_scoped_release>(),
             R"doc(Close the endpoint, which ends the calls waiting on it and refuses later calls.)doc");
    nb::class_<interfaces::Query>(module, "Query",
                                  R"doc(Reusable selection of prims, built from predicates that all must match.

A Query with no predicates selects all prims. A path list keeps its order and repeated paths, which define the
order of read results and the rows of writes. Builder methods modify the Query and return it, so calls can be
chained. An implementation that does not support a predicate raises StatusError (NOT_SUPPORTED) when the Query is
executed.)doc")
        .def(nb::init<>(), "Create a Query that selects all prims.")
        .def(nb::init_implicit<std::string>(), "Create a Query that selects the prim at one path.")
        .def(nb::init_implicit<std::vector<std::string>>(),
             "Create a Query that selects a list of prim paths in order, repetitions included; an empty list selects "
             "no prims.")
        .def("has", &interfaces::Query::has, nb::arg("attribute"), nb::rv_policy::reference_internal,
             R"doc(Require that the attribute is stored on the prim, whatever its value.

Args:
    attribute: Attribute name.

Returns:
    This Query.)doc")
        .def("in_", &interfaces::Query::in, nb::arg("attribute"), nb::arg("values"), nb::rv_policy::reference_internal,
             R"doc(Require that the attribute value is one of the listed values.

For ``usd-path``, the listed paths also define the order of results and rows.

Args:
    attribute: Attribute name.
    values: Accepted values.

Returns:
    This Query.)doc")
        .def("contains", &interfaces::Query::contains, nb::arg("attribute"), nb::arg("value"),
             nb::rv_policy::reference_internal, R"doc(Require that the attribute value contains a value.

Args:
    attribute: Attribute name.
    value: Contained value.

Returns:
    This Query.)doc")
        .def("prefix", &interfaces::Query::prefix, nb::arg("attribute"), nb::arg("value"),
             nb::rv_policy::reference_internal, R"doc(Require that the attribute value starts with a literal prefix.

The prefix is not interpreted as a glob or regular expression.

Args:
    attribute: Attribute name.
    value: Prefix.

Returns:
    This Query.)doc")
        .def("lt", &interfaces::Query::lt, nb::arg("attribute"), nb::arg("value"), nb::rv_policy::reference_internal,
             R"doc(Require that the numeric attribute value is less than a value.

Args:
    attribute: Attribute name.
    value: Value to compare with.

Returns:
    This Query.)doc")
        .def("le", &interfaces::Query::le, nb::arg("attribute"), nb::arg("value"), nb::rv_policy::reference_internal,
             R"doc(Require that the numeric attribute value is less than or equal to a value.

Args:
    attribute: Attribute name.
    value: Value to compare with.

Returns:
    This Query.)doc")
        .def("gt", &interfaces::Query::gt, nb::arg("attribute"), nb::arg("value"), nb::rv_policy::reference_internal,
             R"doc(Require that the numeric attribute value is greater than a value.

Args:
    attribute: Attribute name.
    value: Value to compare with.

Returns:
    This Query.)doc")
        .def("ge", &interfaces::Query::ge, nb::arg("attribute"), nb::arg("value"), nb::rv_policy::reference_internal,
             R"doc(Require that the numeric attribute value is greater than or equal to a value.

Args:
    attribute: Attribute name.
    value: Value to compare with.

Returns:
    This Query.)doc")
        .def("negate", &interfaces::Query::negate, nb::rv_policy::reference_internal,
             R"doc(Negate the preceding predicate.

Without a preceding predicate, the Query becomes invalid, and executing it raises StatusError.

Returns:
    This Query.)doc");
    module.def("PrimPaths", &interfaces::PrimPaths, nb::arg("paths"), R"doc(Select an ordered list of prim paths.

Order and repeated paths have the same meaning as in a Query built from a path list.

Args:
    paths: Prim paths, even for a single prim. An empty list selects no prims.

Returns:
    A Query that selects the paths.)doc");

    nb::enum_<interfaces::SimulationState>(module, "SimulationState", "Lifecycle state of a simulation.")
        .value("UNSPECIFIED", interfaces::SimulationState::eUnspecified, "The state has not been observed or confirmed.")
        .value("CREATED", interfaces::SimulationState::eCreated, "The simulation exists and has not started running.")
        .value("RUNNING", interfaces::SimulationState::eRunning, "The simulation is running.")
        .value("PAUSED", interfaces::SimulationState::ePaused,
               "The simulation is paused and waiting to be started or stepped.")
        .value("COMPLETED", interfaces::SimulationState::eCompleted, "The simulation finished successfully.")
        .value("FAILED", interfaces::SimulationState::eFailed, "The simulation stopped because of a failure.");

    nb::class_<interfaces::IContext>(module, "IContext",
                                     R"doc(A simulation object that client APIs operate on, such as a context or a view.

The interface declares no operations. An implementation provides its capabilities, such as data access, prim authoring
or stage operations, by also implementing ``IData``, ``IPrim`` or ``IStage``, and binds their methods. You cannot
construct the type directly.)doc");
    auto table = nb::class_<interfaces::AttributeTable>(
        module, "AttributeTable",
        R"doc(Several attributes of the same prims, read together from one consistent state by ``IData.read_attributes``.

The state is consistent unless the provider documents a table composed from live reads; its ``time`` is then a lower
bound. Each row keeps its own shape. A prim that lacks an attribute has ``None`` in that attribute's row.)doc");
    nb::class_<interfaces::AttributeColumn>(
        module, "AttributeColumn", "The rows of one attribute in an ``AttributeTable``, one per path of the table.")
        .def_ro("attribute", &interfaces::AttributeColumn::attribute, "Attribute name.")
        .def_ro("rows", &interfaces::AttributeColumn::rows,
                "One array per path of the table, in its stored type and shape, or None where the prim lacks the "
                "attribute.")
        .def_ro("type_name", &interfaces::AttributeColumn::typeName,
                "Declared type that every present row shares, or None.");
    table.def_ro("paths", &interfaces::AttributeTable::paths, "Selected prims, in query order.")
        .def_ro("columns", &interfaces::AttributeTable::columns, "One column per requested attribute, in request order.")
        .def_ro("time", &interfaces::AttributeTable::time,
                "Simulation time, in nanoseconds, of the state that the table describes; for a table that a provider "
                "composes from several live reads, a lower bound of the states they read.")
        .def(
            "column",
            [](const interfaces::AttributeTable& self,
               const std::string& attribute) -> const interfaces::AttributeColumn* { return self.find(attribute); },
            nb::arg("attribute"), nb::rv_policy::reference_internal,
            R"doc(Find the column of an attribute.

Args:
    attribute: Attribute name.

Returns:
    The column, or None if the table has no column for ``attribute``.

Example:

.. code-block:: python

    table = context.read_attributes(["/World/A", "/World/B"], ["points"])
    points = table.column("points")
    if points is not None:
        for path, row in zip(table.paths, points.rows):
            if row is not None:
                print(path, row.numpy().shape)
    assert table.column("unread") is None  # only requested attributes have columns
)doc");
    nb::class_<interfaces::bindings::TypedRead>(
        module, "TypedRead", "Values read by ``read_typed()``, with their stored type name and publication times.")
        .def_ro("values", &interfaces::bindings::TypedRead::values, "The values, as ``read()`` returns them.")
        .def_ro("type_name", &interfaces::bindings::TypedRead::typeName,
                "The stored type of the values, such as ``token`` or ``token_array``, or None if the source names none.")
        .def_ro("timestamps", &interfaces::bindings::TypedRead::timestamps,
                "Publication time in nanoseconds of each path's value, when requested, else None.");
    auto data = nb::class_<interfaces::IData>(module, "IData",
                                              R"doc(Batched access to simulation data, one value per path.

Numeric values are ``warp.array`` objects whose leading dimension indexes the paths. The implementation defines the
accepted inputs: USD attributes accept any array-like, such as a list or a NumPy array, while a context casts numbers
written to a floating-point engine tensor to its dtype. A tuple of array objects, such as
``warp.array`` or NumPy arrays, holds several buffers for multi-array attributes and reads back as
``tuple[warp.array, ...]``; a list of arrays is rows of one array. Text values read as ``list[str]`` or
``list[list[str]]``; a single ``str`` may be written as a batch of one. A list whose rows are all empty lists is
text; write empty numeric rows as an array with a dtype, such as ``numpy.zeros((2, 0))``. The attribute
``usd-children`` lists the direct child paths of each prim. Failures raise
``isaacsim.common.exceptions.StatusError``.)doc");
    bindDataOperations(data);
    nb::class_<interfaces::SimulationTiming>(
        module, "SimulationTiming", "One consistent observation of simulation state, time, target, and failure.")
        .def_ro("state", &interfaces::SimulationTiming::state, "Observed lifecycle state.")
        .def_ro("current_time", &interfaces::SimulationTiming::currentTime, "Confirmed simulation time in nanoseconds.")
        .def_ro("active_target", &interfaces::SimulationTiming::activeTarget,
                "Absolute target of the active bounded run, or None.")
        .def_ro("next_input_time", &interfaces::SimulationTiming::nextInputTime,
                "Earliest open external input time in nanoseconds, or None. This observation reserves nothing.")
        .def_prop_ro(
            "failure",
            [](const interfaces::SimulationTiming& self) -> nb::object
            {
                if (!self.failure)
                {
                    return nb::none();
                }
                const auto& failure = *self.failure;
                return nb::module_::import_("isaacsim.common.exceptions")
                    .attr("StatusError")(failure.message, nb::cast(failure.code), nb::cast(failure.details));
            },
            nb::for_getter(nb::sig("def failure(self) -> isaacsim.common.exceptions.StatusError | None")),
            "Retained StatusError after execution fails, or None.");
    nb::class_<interfaces::ISimulation>(module, "ISimulation", "Lifecycle interface of an explicitly selected simulation.")
        .def(
            "create", [](interfaces::ISimulation& self) { checked(self.create()); },
            nb::call_guard<nb::gil_scoped_release>(), R"doc(Prepare the simulation for configuration and execution.

Raises:
    StatusError: If the simulation cannot be prepared.)doc")
        .def(
            "play", [](interfaces::ISimulation& self) { checked(self.play()); },
            nb::call_guard<nb::gil_scoped_release>(), R"doc(Start continuous execution without waiting for progress.

Raises:
    StatusError: If execution cannot be started.)doc")
        .def(
            "step",
            [](interfaces::ISimulation& self, int64_t duration) { checked(self.step(interfaces::Duration(duration))); },
            nb::arg("duration"), nb::call_guard<nb::gil_scoped_release>(),
            R"doc(Run for a bounded duration, waiting for completion or a normal stop.

Args:
    duration: Positive simulation-time duration in nanoseconds.

Raises:
    StatusError: If the duration or the current state is rejected, or execution fails.)doc")
        .def("stop", &interfaces::ISimulation::stop, nb::call_guard<nb::gil_scoped_release>(),
             R"doc(Stop execution permanently and wake waiting callers, without waiting for workers to finish.)doc")
        .def(
            "fail",
            [](interfaces::ISimulation& self, const std::string& message) {
                self.fail(interfaces::Status{ interfaces::StatusCode::eInternalError, message });
            },
            nb::arg("message"), nb::call_guard<nb::gil_scoped_release>(),
            R"doc(End execution with a failure, unless it has already ended.

Args:
    message: Failure message, reported to waiting callers with the INTERNAL_ERROR code.)doc")
        .def(
            "close", [](interfaces::ISimulation& self) { checked(self.close()); },
            nb::call_guard<nb::gil_scoped_release>(), R"doc(Stop execution and release owned resources.

Raises:
    StatusError: If cleanup fails.)doc")
        .def_prop_ro("state", &interfaces::ISimulation::getState, "Current simulation lifecycle state.")
        .def_prop_ro(
            "current_time", &interfaces::ISimulation::getCurrentTime, "Confirmed simulation progress in nanoseconds.");
    // nanobind converts derived pointers to a bound base without a pointer adjustment, which is correct only because
    // IContext is the first base of every bound context and view, and ISimulation is the first base of every bound
    // simulation. Keep that base order. IData, IPrim and IStage operations are bound per class with
    // bindDataOperations, bindPrimOperations and bindStageOperations.
    auto view = nb::class_<interfaces::ISimulationView, interfaces::IContext>(
                    module, "ISimulationView",
                    R"doc(One participant's activation, data access, and supported prim edits.

Writes and edits publish when the next step completes the activation. A view given to a host-driven participant is
advanced by its host instead.

A view carries stage input and output only and serves no engine data, apart from the body fields
``rigid-body:transforms``, ``articulation:root-transforms``, ``rigid-body:masses``, ``rigid-body:inv-masses`` and
``rigid-body:densities``, which it reads from the stage and writes as edits of the stage, except
``rigid-body:inv-masses``, which is read-only and fails with ``NOT_SUPPORTED``. A write of another engine attribute,
such as ``articulation:dof-position-targets``, is stored as a stage value and not applied to the engine, and a prim
wrapper that needs engine metadata, such as ``Articulation``, fails on it. Read or command the engine through the
process's own context, such as a ``LocalContext`` or a ``RemoteContext``, or the ``isaacsim.client.prims`` classes
over it.)doc")
                    .def(
                        "step",
                        [](interfaces::ISimulationView& self, std::optional<int64_t> interval)
                        { return checked(interval ? self.step(interfaces::Duration(*interval)) : self.step()); },
                        nb::arg("interval") = nb::none(), nb::call_guard<nb::gil_scoped_release>(),
                        R"doc(Publish the previous activation's output and wait for the next activation.

Args:
    interval: Positive duration in nanoseconds. A fixed-rate view activates after it; a reactive view activates on
        its next input, or after it at the latest. Omit it to follow the configured schedule.

Returns:
    True on activation, or False after a normal stop.

Raises:
    StatusError: If the interval is not positive (INVALID_ARGUMENT), the view is advanced by its host
        (PRECONDITION_FAILED), or the simulation failed.)doc")
                    .def_prop_ro("output_time", &interfaces::ISimulationView::getOutputTime,
                                 "Scheduled output time in nanoseconds, or None when this activation has no "
                                 "output slot.")
                    .def_prop_ro("current_time", &interfaces::ISimulationView::getCurrentTime,
                                 "Current activation time on the participant's timeline, in nanoseconds.")
                    .def(
                        "write",
                        [](interfaces::ISimulationView& self, interfaces::Query paths, const std::string& attribute,
                           nb::handle values, std::optional<int64_t> time, std::optional<int64_t> addedLatency)
                        {
                            if (time && addedLatency)
                            {
                                throw nb::value_error("Specify time or added_latency, not both");
                            }
                            auto converted = valuesFromPython(values);
                            nb::gil_scoped_release release;
                            if (addedLatency)
                            {
                                checked(self.write(paths, attribute, std::move(converted),
                                                   interfaces::WriteOptions{ interfaces::Duration(*addedLatency) }));
                            }
                            else
                            {
                                checked(self.write(paths, attribute, std::move(converted), time));
                            }
                        },
                        nb::arg("paths"), nb::arg("attribute"), nb::arg("values"), nb::arg("time") = nb::none(),
                        nb::kw_only(), nb::arg("added_latency") = nb::none(),
                        R"doc(Stage attribute values for publication with this activation.

Args:
    paths: Query, prim path, or list of prim paths.
    attribute: Attribute to write.
    values: One value per selected prim.
    time: Explicit output time in nanoseconds; support depends on the backend.
    added_latency: Nonnegative additional output latency in nanoseconds, exclusive with time.
        Support for nonzero latency depends on the implementation.

Raises:
    ValueError: If both time and added_latency are specified.
    StatusError: If the write or requested latency is unsupported or invalid.)doc");
    // The view binds its own write, which also accepts an added latency.
    bindDataOperations(view, { "write" });
    bindPrimOperations(view);
    g_statusError = nb::object(nb::module_::import_("isaacsim.common.exceptions").attr("StatusError")).release();
    nb::class_<interfaces::RationalRate>(module, "RationalRate", "Immutable exact activations per second.")
        .def(nb::init<>(), "Create the default rate of 60 activations per second.")
        .def(
            "__init__",
            [](interfaces::RationalRate* self, uint64_t numerator, uint64_t denominator)
            {
                if (!numerator || !denominator)
                {
                    throw nb::value_error("Rate must be a positive rational number");
                }
                new (self) interfaces::RationalRate{ numerator, denominator };
            },
            nb::arg("numerator"), nb::arg("denominator") = 1,
            R"doc(Create a positive rational frequency of numerator / denominator activations per second.

Period and Cadence validate whether its interval can be scheduled.

Args:
    numerator: Positive frequency numerator.
    denominator: Positive frequency denominator.

Raises:
    ValueError: If numerator or denominator is zero.

Example:

.. code-block:: python

    >>> from isaacsim.common.interfaces import RationalRate

    >>> rate = RationalRate(30000, 1001)
)doc")
        .def_static(
            "from_hz",
            [](double hz)
            {
                const auto rate = interfaces::details::convertHzToRationalRate(hz);
                if (!rate)
                {
                    throw nb::value_error(
                        "Rate must be finite, positive, at most 1e9 Hz, and representable with a denominator of at most one million");
                }
                return *rate;
            },
            nb::arg("hz"), R"doc(Convert a frequency in Hz to the exact rate it represents.

Decimal rates with up to six decimal places convert exactly, for example 12.34 Hz to 617/50.

Args:
    hz: Frequency in Hz.

Returns:
    The exact rate.

Raises:
    ValueError: If hz is not finite and positive, exceeds 1e9 Hz, or equals no fraction with a denominator of
        at most one million.

Example:

.. code-block:: python

    >>> RationalRate.from_hz(12.34)
    RationalRate(617, 50)
)doc")
        .def(
            "__eq__",
            [](const interfaces::RationalRate& self, const interfaces::RationalRate& other)
            {
                const auto a = std::gcd(self.numerator, self.denominator);
                const auto b = std::gcd(other.numerator, other.denominator);
                return self.numerator / a == other.numerator / b && self.denominator / a == other.denominator / b;
            },
            nb::is_operator())
        .def("__hash__",
             [](const interfaces::RationalRate& self)
             {
                 const auto divisor = std::gcd(self.numerator, self.denominator);
                 return nb::hash(nb::make_tuple(self.numerator / divisor, self.denominator / divisor));
             })
        .def("__repr__", [](const interfaces::RationalRate& self)
             { return "RationalRate(" + std::to_string(self.numerator) + ", " + std::to_string(self.denominator) + ")"; })
        .def_ro("numerator", &interfaces::RationalRate::numerator, "Positive frequency numerator.")
        .def_ro("denominator", &interfaces::RationalRate::denominator, "Positive frequency denominator.")
        .def_prop_ro(
            "hz",
            [](const interfaces::RationalRate& rate)
            { return static_cast<double>(rate.numerator) / static_cast<double>(rate.denominator); },
            "Frequency in Hz, expressed as a floating-point value.")
        .def_prop_ro(
            "period_s",
            [](const interfaces::RationalRate& rate)
            { return static_cast<double>(rate.denominator) / static_cast<double>(rate.numerator); },
            "Nominal period in seconds, suitable for wall-clock pacing.");

    using Period = interfaces::Period;
    using Cadence = interfaces::Cadence;
    const auto checkedTiming = [](auto result)
    {
        if (!result)
        {
            if (result.getError().code == interfaces::StatusCode::eOutOfRange)
            {
                throw std::overflow_error(result.getError().message);
            }
            throw nb::value_error(result.getError().message.c_str());
        }
        return std::move(result).getValue();
    };
    nb::class_<Period>(module, "Period", "Immutable exact nanosecond period; all lookups are relative to time zero.")
        .def(
            "__init__",
            [checkedTiming](Period* self, interfaces::RationalRate rate)
            { new (self) Period(checkedTiming(Period::create(rate))); },
            nb::arg("rate"), R"doc(Create the period of an exact rate.

Args:
    rate: Activation frequency.

Raises:
    ValueError: If the interval of the rate cannot be represented or is below one nanosecond.

Example:

.. code-block:: python

    >>> from isaacsim.common.interfaces import Period, RationalRate

    >>> period = Period(RationalRate(60))
    >>> period.time_at(3)
    50000000
)doc")
        .def(
            "time_at",
            [checkedTiming](const Period& self, uint64_t index) { return checkedTiming(self.getTimeAt(index)); },
            nb::arg("index"), R"doc(Return the activation time at an index from time zero.

The exact multiple of the period is rounded to the nearest nanosecond, half ties later.

Args:
    index: Activation index; index 0 is time zero.

Returns:
    The activation time in integer nanoseconds.

Raises:
    OverflowError: If the time does not fit a signed 64-bit nanosecond timestamp.

Example:

.. code-block:: python

    >>> Period(RationalRate(60)).time_at(3)
    50000000
)doc")
        .def(
            "index_at_or_after",
            [checkedTiming](const Period& self, int64_t time) { return checkedTiming(self.getIndexAtOrAfter(time)); },
            nb::arg("time_ns"), R"doc(Return the first activation index at or after a nonnegative time, from time zero.

Args:
    time_ns: Time in integer nanoseconds.

Returns:
    The index of the first activation at or after time_ns.

Raises:
    ValueError: If time_ns is negative.
    OverflowError: If the index overflows.

Example:

.. code-block:: python

    >>> Period(RationalRate(60)).index_at_or_after(20_000_000)
    2
)doc")
        .def_prop_ro(
            "minimum_interval_ns", [](const Period& self) { return self.getMinimumInterval().count(); },
            "Shortest interval; do not accumulate this rounded value to advance time.");

    nb::class_<Cadence>(module, "Cadence", R"doc(Exact activation schedule shared with native participants.

Reading the next time does not advance the schedule; accept() records an activation. An explicit interval
reanchors subsequent activations at the accepted time.

Example:

.. code-block:: python

    >>> from isaacsim.common.interfaces import Cadence, RationalRate

    >>> cadence = Cadence(RationalRate(60))
    >>> time_ns = cadence.next_time()
    >>> time_ns
    0
    >>> cadence.accept(time_ns)
)doc")
        .def(
            "__init__",
            [checkedTiming](Cadence* self, interfaces::RationalRate rate)
            { new (self) Cadence(checkedTiming(Cadence::create(rate))); },
            nb::arg("rate"), R"doc(Create a schedule whose first activation is at time zero.

Args:
    rate: Activation frequency.

Raises:
    ValueError: If the interval of the rate cannot be represented or is below one nanosecond.
)doc")
        .def(
            "next_time",
            [checkedTiming](const Cadence& self, std::optional<int64_t> interval) {
                return checkedTiming(
                    self.getNextTime(interval ? std::optional<interfaces::Duration>(*interval) : std::nullopt));
            },
            nb::arg("interval_ns") = nb::none(),
            R"doc(Return the next activation time without advancing the schedule.

Args:
    interval_ns: Positive interval in integer nanoseconds after the previous activation, overriding the rate
        for this step. Validated, but otherwise ignored before the first activation is accepted.

Returns:
    The next activation time in integer nanoseconds.

Raises:
    ValueError: If interval_ns is not positive.
    OverflowError: If the next time does not fit a signed 64-bit nanosecond timestamp.

Example:

.. code-block:: python

    >>> time_ns = cadence.next_time()
)doc")
        .def(
            "accept",
            [checkedTiming](Cadence& self, int64_t time, bool explicitInterval)
            { checkedTiming(self.accept(time, explicitInterval)); },
            nb::arg("time_ns"), nb::arg("explicit_interval") = false,
            R"doc(Record an activation and advance the schedule.

Invalid input leaves the schedule unchanged.

Args:
    time_ns: Activation time in integer nanoseconds: zero for the first activation, then strictly increasing.
    explicit_interval: True to reanchor subsequent activations at time_ns. Has no effect on the first
        activation.

Raises:
    ValueError: If the first time is not zero or a later time does not increase.
    OverflowError: If the activation index overflows.

Example:

.. code-block:: python

    >>> cadence.accept(cadence.next_time())
)doc")
        .def_prop_ro(
            "minimum_interval_ns", [](const Cadence& self) { return self.getMinimumInterval().count(); },
            "Shortest interval in the schedule; do not accumulate this rounded value to advance time.");


    nb::class_<interfaces::SimulationViewContext>(
        module, "SimulationViewContext", "Identity, optional rate and minimum latency for an attached participant.")
        .def(
            "__init__",
            [](interfaces::SimulationViewContext* self, std::string identity,
               std::optional<interfaces::RationalRate> rate, std::optional<int64_t> latency)
            {
                new (self) interfaces::SimulationViewContext{
                    std::move(identity), rate,
                    latency ? std::optional<interfaces::Duration>(interfaces::Duration(*latency)) : std::nullopt
                };
            },
            nb::arg("identity"), nb::kw_only(), nb::arg("rate") = nb::none(), nb::arg("latency") = nb::none(),
            R"doc(Create the context used to bind a simulation view.

Omit ``rate`` for reactive activation. Use ``RationalRate.from_hz()`` to convert a decimal frequency.

Args:
    identity: Identity of an existing application-configured attachment.
    rate: Exact activation frequency as a RationalRate.
    latency: Minimum output latency in integer nanoseconds. Omission means zero.

Example:

.. code-block:: python

    >>> from isaacsim.common.interfaces import RationalRate, SimulationViewContext

    >>> context = SimulationViewContext("controller", rate=RationalRate(60))
)doc")
        .def_rw("identity", &interfaces::SimulationViewContext::identity,
                "Identity of an existing application-configured attachment.")
        .def_rw("rate", &interfaces::SimulationViewContext::rate,
                "Exact activation frequency as a RationalRate, or None for reactive activation.")
        .def_prop_rw(
            "latency",
            [](const interfaces::SimulationViewContext& self) -> std::optional<int64_t>
            { return self.latency ? std::optional<int64_t>(self.latency->count()) : std::nullopt; },
            [](interfaces::SimulationViewContext& self, std::optional<int64_t> value)
            { self.latency = value ? std::optional<interfaces::Duration>(interfaces::Duration(*value)) : std::nullopt; },
            "Minimum output latency in integer nanoseconds, or None for zero.");
    nb::class_<interfaces::ParticipantActivation>(
        module, "ParticipantActivation", "Physical time assigned to one participant activation.")
        .def(
            "__init__",
            [](interfaces::ParticipantActivation* self, int64_t time, int64_t elapsed, uint64_t epoch,
               bool publishesOutput) {
                new (self)
                    interfaces::ParticipantActivation{ time, interfaces::Duration(elapsed), epoch, publishesOutput };
            },
            nb::arg("time"), nb::arg("elapsed") = 0, nb::arg("epoch") = 0, nb::kw_only(),
            nb::arg("publishes_output") = true,
            R"doc(Create an activation, for example to call execute() directly.

Args:
    time: Activation timestamp on the participant's timeline in integer nanoseconds.
    elapsed: Nanoseconds since the participant's previous activation.
    epoch: Number of times the participant's timeline moved forward on resumption, or for a reactive participant,
        the timeline moves of the participants that trigger it, directly or through other reactive participants.
    publishes_output: False for an activation between the participant's scheduled outputs, which must not
        publish.)doc")
        .def_ro("publishes_output", &interfaces::ParticipantActivation::publishesOutput,
                "False when this activation falls between the participant's scheduled outputs, so it must not "
                "publish. Always true for a participant attached without an output rate.")
        .def_ro("time", &interfaces::ParticipantActivation::time,
                "Activation timestamp on the participant's timeline in nanoseconds. A participant added during "
                "execution starts its own time at zero; suspension and resumption can also offset its timeline.")
        .def_prop_ro(
            "elapsed", [](const interfaces::ParticipantActivation& self) { return self.elapsed.count(); },
            "Nanoseconds since this participant's previous activation; zero for its first.")
        .def_ro("epoch", &interfaces::ParticipantActivation::epoch,
                "Number of times the participant's timeline moved forward on resumption. A change means simulation "
                "time advanced while it was suspended. A reactive participant cannot be suspended; its epoch counts "
                "the timeline moves of the participants that trigger it, directly or through other reactive "
                "participants.");
    nb::class_<interfaces::IParticipant>(module, "IParticipant", R"doc(Engine scheduled by the host.

The common base of every participant ``attach_participant`` accepts. A participant also has a capability through which
the host drives it: subclass ``IViewParticipant`` for view access; native engines, such as the Physics participant,
provide a native capability instead. It is not subclassed directly.)doc")
        .def(
            "close", [](interfaces::IParticipant& self) { self.close().getValue(); },
            nb::call_guard<nb::gil_scoped_release>(),
            R"doc(Release participant resources before attachment or after its simulation closes.

Never close a participant while its simulation can still execute it.

Raises:
    StatusError: If the participant reports a close failure.
)doc");
    nb::class_<interfaces::IViewParticipant, interfaces::IParticipant, PyViewParticipant>(
        module, "IViewParticipant", R"doc(Scheduler-driven participant with activation-scoped SimulationView access.

Implement initialize(view), get_next_activation_time(), execute(activation), and close().
``get_next_activation_time()`` returns the next activation time as integer nanoseconds, and
``execute(activation)`` returns a bool reporting whether it wrote output. Raise StatusError from these
methods to report a specific StatusCode; another exception from initialize(), get_next_activation_time()
or execute() fails the run with INTERNAL_ERROR, and a wrong return type with INVALID_ARGUMENT.
Use view data and prim operations only during initialize or execute; the host advances
this view, so calling step() on it is invalid. Attach an instance to one simulation only.

Optional on_published() acknowledges sealed activation output, including empty activations,
but not initialization; in a process that joins a remote run (``RemoteContext.simulation``), it follows
the host's acceptance of the output instead, which may precede sealing. Stop or failure can interrupt
sealing and acknowledgement; on_stopped() must handle work that has not been acknowledged. It holds
neither a publication lease nor the host mutex. In the host's process it finishes before the next
activation is admitted; in a joined process, only before the participant's next execute(). It must
not access activation data.
Optional on_stopped() cancels queued requests when the worker exits, including after failures.
Both hooks and execute() must not block on external requests: close() joins the worker first.
A publication hook failure ends the simulation. on_stopped() runs only after successful initialization;
its failures are reported by Simulation.close(). Python thread-local state persists from initialize()
through on_stopped(), then is released on the worker. close() runs on the closing thread after worker exit.
Close the simulation before interpreter shutdown.)doc")
        .def(nb::init<>(), "Create the view participant base; call it from a subclass ``__init__``.")
        .def(
            "close", [](interfaces::IViewParticipant&) {},
            "No-op base cleanup for Python subclasses calling super().close().")
        .def(
            "on_published", [](interfaces::IViewParticipant&) {}, "Optional notification after activation publication.")
        .def(
            "on_stopped", [](interfaces::IViewParticipant&) {},
            "Optional notification after an initialized worker exits.");
}
