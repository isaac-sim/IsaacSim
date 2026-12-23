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

#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/ISimulation.hpp>
#include <isaacsim/common/interfaces/ISimulationView.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/common/interfaces/nanobind/Checked.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/simulation/SimulationView.hpp>
#include <isaacsim/usd/ovstage/nanobind/BlockingWaitHook.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/map.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/variant.h>
#include <nanobind/stl/vector.h>

#include <algorithm>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace nb = nanobind;
namespace runtime = isaacsim::simulation;
namespace interfaces = isaacsim::common::interfaces;

using isaacsim::common::interfaces::bindings::checked;

namespace
{

/** @brief Simulations made from Python, which isaacsim.simulation closes at interpreter exit. */
struct LiveSimulations
{
    std::mutex mutex;
    std::vector<std::weak_ptr<runtime::Simulation>> simulations;
};

LiveSimulations& liveSimulationList()
{
    static LiveSimulations s_live;
    return s_live;
}

std::shared_ptr<runtime::Simulation> makeTrackedSimulation(int64_t stageId,
                                                           int64_t startupTimeoutNs,
                                                           int64_t activationTimeoutNs,
                                                           bool recordStageInputs)
{
    // Only the Python object owns this pointer: native owners hold that object instead, so the deleter runs with the
    // GIL held. That holds while Simulation does not derive from enable_shared_from_this, which would make nanobind
    // share this control block. Python participant workers take the GIL; release it before close() joins them, or
    // garbage collection of an unclosed simulation would wait forever.
    // The constructor raises StatusError, which isaacsim.common.exceptions translates.
    auto created = std::make_unique<runtime::Simulation>(stageId, interfaces::Duration{ startupTimeoutNs },
                                                         interfaces::Duration{ activationTimeoutNs }, recordStageInputs);
    std::shared_ptr<runtime::Simulation> simulation(created.release(),
                                                    [](runtime::Simulation* released)
                                                    {
                                                        nb::gil_scoped_release release;
                                                        delete released;
                                                    });
    LiveSimulations& live = liveSimulationList();
    const std::lock_guard<std::mutex> lock(live.mutex);
    const auto expired = [](const std::weak_ptr<runtime::Simulation>& entry) { return entry.expired(); };
    live.simulations.erase(
        std::remove_if(live.simulations.begin(), live.simulations.end(), expired), live.simulations.end());
    live.simulations.push_back(simulation);
    return simulation;
}

// Runs with the GIL held, so the strong references it takes cannot be the last ones while a deleter runs.
std::vector<std::shared_ptr<runtime::Simulation>> liveSimulations()
{
    std::vector<std::shared_ptr<runtime::Simulation>> alive;
    LiveSimulations& live = liveSimulationList();
    const std::lock_guard<std::mutex> lock(live.mutex);
    for (const std::weak_ptr<runtime::Simulation>& entry : live.simulations)
    {
        if (auto simulation = entry.lock())
        {
            alive.push_back(std::move(simulation));
        }
    }
    return alive;
}

} // namespace

NB_MODULE(_bindings, module)
{
    module.doc() = "Local orchestration over an OVStage stage. Times and durations use integer nanoseconds.";
    // Owner calls wait for a publication without the GIL, so a native participant that runs Python is not blocked.
    isaacsim::usd::ovstage::bindings::installBlockingWaitHook();
    // isaacsim.common.exceptions registers the translator that raises StatusError in Python,
    // isaacsim.common.interfaces registers the context, participant, and scheduling contract types.
    nb::module_::import_("isaacsim.common.exceptions");
    nb::module_::import_("isaacsim.common.interfaces");
    nb::class_<runtime::SimulationView, interfaces::ISimulationView>(
        module, "SimulationView",
        "Local participant view. Reads observe activation input; writes and subtree edits publish on the next step.")
        .def_static(
            "create",
            [](std::shared_ptr<interfaces::details::IExecutionEndpoint> endpoint)
            { return checked(runtime::SimulationView::create(std::move(endpoint))); },
            nb::arg("endpoint").none(),
            R"doc(Make a view over the endpoint of a participant whose simulation runs in another process.

The simulation decides the participant's binding. The first ``step()`` opens the endpoint; a fixed-rate binding then
gives the view its cadence, and a reactive binding activates when its producers publish. An output the host rejects at
the step write, as a remote endpoint sends it, fails the next ``step()``, which keeps the activation open but discards
all of its outputs.

Args:
    endpoint: Endpoint of the participant, such as a ``RemoteExecutionEndpoint``.

Returns:
    The view, which steps, reads and writes as an in-process view does.

Raises:
    StatusError: If the endpoint is None (INVALID_ARGUMENT).

Example:

.. code-block:: python

    >>> from isaacsim.context.remote import RemoteExecutionEndpoint, RemoteExecutionEndpointConfig
    >>> from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig
    >>> connection = GrpcConnection.create(GrpcConnectionConfig("127.0.0.1:50051"))
    >>> endpoint = RemoteExecutionEndpoint.connect(RemoteExecutionEndpointConfig(connection, "sim", "controller"))
    >>> view = SimulationView.create(endpoint))doc")
        .def_prop_ro("epoch", &runtime::SimulationView::getEpoch,
                     R"doc(Number of times this participant's timeline moved forward on resumption, as of the current
activation. For a reactive participant, it counts the timeline moves of the participants that trigger it, directly or
through other reactive participants.

Example:

.. code-block:: python

    >>> view.epoch)doc");
    nb::class_<runtime::Simulation, interfaces::ISimulation>(
        module, "Simulation",
        "Local orchestration owner over an OVStage stage, which handles the lifecycle. Code outside the simulation "
        "reads and writes the stage's data through a context over the stage, such as a LocalContext of "
        "isaacsim.context.local, and participants through their views.",
        nb::is_weak_referenceable())
        .def(
            "create", [](runtime::Simulation& self) { checked(self.create()); },
            R"doc(Move the simulation to PAUSED so participants can be attached and views bound.

Raises:
    StatusError: If create() was already called or the simulation is terminal (PRECONDITION_FAILED).

Example:

.. code-block:: python

    >>> simulation.create())doc")
        .def(
            "remove_participant",
            [](runtime::Simulation& self, const std::string& identity) { checked(self.removeParticipant(identity)); },
            nb::arg("identity"), nb::call_guard<nb::gil_scoped_release>(),
            R"doc(Remove a fixed-rate participant while keeping the simulation open.

Waits for admitted work and its output to finish. Calls on an old view, including the view a removed host-driven
participant kept, then fail with UNAVAILABLE. Participant identities cannot be reused in the same simulation. Call
from the application thread, outside participant callbacks. Releases the GIL while waiting for the participant.
Removal does not support reactive participants, their producers, native ordinal engines, or application views
with initialization activations. Initially attached host participants must finish initialization first.

Args:
    identity: Identity of the participant to remove.

Raises:
    StatusError: If the identity is unknown (NOT_FOUND), the participant or execution does not support removal
        (NOT_SUPPORTED), the simulation has ended, the caller is a participant callback, or an initially attached
        participant has not finished initialization (PRECONDITION_FAILED), or draining or closing the participant
        fails.

Example:

.. code-block:: python

    >>> simulation.remove_participant("controller"))doc")
        .def(
            "attach_participant",
            [](runtime::Simulation& self, std::string identity, bool reactive, uint32_t position,
               std::vector<std::string> producers, bool initialization, std::optional<interfaces::RationalRate> outputRate)
            {
                checked(self.attachParticipant(
                    std::move(identity), reactive, position, std::move(producers), initialization, outputRate));
            },
            nb::arg("identity"), nb::kw_only(), nb::arg("reactive") = false, nb::arg("position"),
            nb::arg("trigger_producers") = std::vector<std::string>{}, nb::arg("initialization") = false,
            nb::arg("output_rate") = nb::none(), nb::call_guard<nb::gil_scoped_release>(),
            R"doc(Configure an application attachment's mode, pipeline position and reactive producers.

After the first run starts, only fixed-rate attachments without initialization are supported. The scheduler grows
its ordering map for new positions. The new participant's local time starts at zero, mapped after existing progress.
Initially attached participants must have completed startup.

Args:
    identity: Identity of the attachment, later used to bind its simulation view.
    reactive: Whether the participant activates on selected producers instead of a fixed cadence.
    position: Unique pipeline position from 1 through 4294967293.
    trigger_producers: Identities of producers that trigger a reactive participant. Requires
        ``reactive=True``.
    initialization: Whether the participant has an initialization activation before its first, as native
        participants have. Participants initialize in ascending position, each reading what those before it
        wrote, and their output is published before time zero. The view's first ``step()`` returns the
        initialization activation, at time -1, and its second the first ordinary one.
    output_rate: Optional exact publication frequency. The first activation at or after each point of its grid
        publishes. Omit to allow output on every activation.

Raises:
    StatusError: If called before create(), before initial startup completes, or after termination
        (PRECONDITION_FAILED), if an argument or future time cannot be scheduled or the output rate is zero, has a
        period below one nanosecond, or exceeds the signed 64-bit range (INVALID_ARGUMENT), if the identity
        was used or the position is occupied (ALREADY_EXISTS), or if a reactive or initializing participant is
        added after startup (NOT_SUPPORTED).

Example:

.. code-block:: python

    >>> simulation.attach_participant("controller", position=1)
    >>> simulation.attach_participant("spawner", position=2, initialization=True))doc")
        .def(
            "attach_participant",
            [](runtime::Simulation& self, std::string identity, std::shared_ptr<interfaces::IParticipant> participant,
               uint32_t position, bool reactive, std::vector<std::string> producers,
               std::optional<interfaces::RationalRate> outputRate)
            {
                checked(self.attachParticipant(
                    std::move(identity), std::move(participant), position, reactive, std::move(producers), outputRate));
            },
            nb::arg("identity"), nb::arg("participant"), nb::kw_only(), nb::arg("position"),
            nb::arg("reactive") = false, nb::arg("trigger_producers") = std::vector<std::string>{},
            nb::arg("output_rate") = nb::none(), nb::call_guard<nb::gil_scoped_release>(),
            R"doc(Attach a participant that the host schedules on its own worker.

Fixed-rate attachments query ``get_next_activation_time()``. Reactive attachments activate at time zero, then on
selected producers' publications, without querying that method. Reactive mode supports ``IViewParticipant``,
including ``PythonParticipant``, and native OVStage participants that explicitly support reactive
activation, such as the Renderer of isaacsim.rendering.manager. Physics retains fixed-rate scheduling.
Reactive participants cannot be suspended. A reactive participant positioned before a trigger producer activates one
nanosecond after that producer's publication, so place consumers after their producers to share the producer's time. The
host releases the participant after closing it. Binding a simulation view for this identity is rejected.

After the first run starts, fixed-rate ``IViewParticipant`` controllers can join at a new
position; the scheduler grows its ordering map automatically. They initialize after existing progress, and their local
time starts at zero. Initialization takes one nanosecond of simulation time, so the first activation is mapped to the
nanosecond after it. Dynamic attachment does not support native ordinal participants or reactive mode. Releases the GIL
during attachment.

On the simulation of a process that joins a remote run (``RemoteContext.simulation``), an ``IViewParticipant``, such as
a ``PythonParticipant``, runs on a worker of that process, with or without a stage: the simulation drives it over the
participant route as the host binds its slot, which has no initialization activation, and any number may run. Its view
reads the host's input of each activation, and what it writes goes to the host with the step write that ends the
activation, as that activation's output. As in the host's process, the view carries stage input and output only and
serves no engine data, apart from some body fields: use the process's own context for the engine. Unlike in the
host's process:

1. it reads over the network, one round trip to the host per read, which waits without the Python interpreter lock;
2. it has no timed reads, which fail with NOT_SUPPORTED;
3. it reads explicit prim paths only: a filter query fails with NOT_SUPPORTED in ``read()`` and ``read_attributes()``,
   and a prim named twice in ``read_attributes()`` fails with INVALID_ARGUMENT;
4. it cannot read ``usd-path``, clone prims, remove prims or use prim helpers that find prims through ``usd-path``,
   which fail with NOT_SUPPORTED;
5. the host checks its writes only with the step write that ends its activation, after the activation returned, so for a
   write the host refuses, the participant's part fails with the host's status and the host's run fails with the host's
   message; the view itself refuses at the call, as on the host, a repeated column, a write at another time, a write
   between output-rate points, and untyped values of rank three or more that are not tuple arrays;
6. its activations' epoch is always 0;
7. it has no data access in ``initialize()``, where reads and writes fail with PRECONDITION_FAILED;
8. ``on_published()`` follows each activation once the host accepted its output, which may precede the output's
   publication;
9. calls of the process's own context inside its activations are calls from outside the run, not activation input or
   output, and before ``finalize()`` they reach the local stage;
10. through its view it reads no renderer frame publications, which a ``RenderProductSource`` reads; a camera sensor's
    outputs, which a ``SensorOutputSource`` reads, are attributes it reads like any other;
11. once the host's run started, it takes part only in a host slot that never took part;
12. it takes part until the joined simulation closes: a stage-free context's ``close()`` closes it, while closing a
    stage-backed context before ``finalize()`` closes only its stage and leaves the simulation open;
13. the participants of one joined process initialize independently, with no order between them, so a dependency of one
    on another's initialization, as between a provider and its consumer, is not supported;
14. a callback that fails with STOPPED ends its part as the end of the run, not as its failure: it reports a failure of
    its own with another code.

Args:
    identity: Identity of the attachment.
    participant: Participant to schedule.
    position: Unique pipeline position from 1 through 4294967293.
    reactive: Activate on selected producers instead of the participant's own cadence.
    trigger_producers: Producer identities whose publications trigger this participant. Requires ``reactive=True``.
    output_rate: Optional exact publication frequency. The first activation at or after each point of its grid
        publishes. Omit to allow output on every activation.

Raises:
    StatusError: If called before create(), before initial startup completes, or after termination
        (PRECONDITION_FAILED), if an argument or the output rate is invalid (INVALID_ARGUMENT), if the
        simulation cannot drive the participant or a native participant does not support an output rate
        (NOT_SUPPORTED), or if the identity, position, or participant instance is already attached
        (ALREADY_EXISTS).

Example:

.. code-block:: python

    >>> simulation.attach_participant("counter", participant, position=2))doc")
        .def(
            "bind_endpoint",
            [](runtime::Simulation& self, const interfaces::SimulationViewContext& context)
            { return checked(self.bindEndpoint(context)); },
            nb::arg("context"),
            R"doc(Bind an attached participant whose view runs in another process, and return its endpoint to serve.

The context is the host's decision: it sets the participant's rate, checked as ``bind_view()`` checks it.

Args:
    context: Identity, rate and latency of the attached participant.

Returns:
    The participant's execution endpoint, for a server such as ``isaacsim.server.simulation.SimulationServer``.

Raises:
    StatusError: As ``bind_view()``.

Example:

.. code-block:: python

    >>> from isaacsim.simulation import RationalRate, SimulationViewContext
    >>> endpoint = simulation.bind_endpoint(SimulationViewContext("controller", rate=RationalRate(30))))doc")
        .def(
            "endpoint_binder",
            [](std::shared_ptr<runtime::Simulation> self, std::optional<interfaces::RationalRate> rate)
            {
                auto bind = checked(runtime::makeEndpointBinder(std::move(self), rate));
                return nb::cpp_function([bind = std::move(bind)](const std::string& participantId)
                                        { return checked(bind(participantId)); },
                                        nb::name("bind_participant"), nb::arg("participant_id"));
            },
            nb::arg("rate").none(),
            nb::sig(
                "def endpoint_binder(self, rate: isaacsim.common.interfaces.bindings._bindings.RationalRate | None) "
                "-> collections.abc.Callable[[str], isaacsim.common.interfaces.bindings._bindings.IExecutionEndpoint]"),
            R"doc(Return a binder that binds each participant it is asked for with ``bind_endpoint()`` at one rate.

Pass it as ``bind_participant`` of ``isaacsim.server.simulation.SimulationServerConfig``. The binder holds a
reference to the simulation. It binds any attached participant a client names, so a host that binds some participants
in its own process, or whose remote participants run at different rates, writes its own binder.

Args:
    rate: Exact rate of every participant bound, or None to bind each one as reactive.

Returns:
    A callable that takes a participant identity and returns its execution endpoint, raising ``StatusError`` as
    ``bind_endpoint()`` does, with NOT_FOUND for an identity that is not attached.

Example:

.. code-block:: python

    >>> from isaacsim.server.simulation import SimulationServerConfig
    >>> from isaacsim.simulation import RationalRate
    >>> binder = simulation.endpoint_binder(RationalRate(60))
    >>> config = SimulationServerConfig("sim", [listener], bind_participant=binder))doc")
        .def(
            "bind_view",
            [](runtime::Simulation& self, const interfaces::SimulationViewContext& context)
            { return checked(self.bindView(context)); },
            nb::arg("context"),
            R"doc(Bind the simulation view to an attached participant.

Args:
    context: Identity, rate and latency of the attached participant.

Returns:
    The view that controls the participant's activations.

Raises:
    StatusError: If called before create() or after termination (PRECONDITION_FAILED), the context or rate is invalid
        (INVALID_ARGUMENT), the latency is nonzero (NOT_SUPPORTED), no attachment matches the identity
        (NOT_FOUND), or the attachment already has a view (ALREADY_EXISTS).

Example:

.. code-block:: python

    >>> from isaacsim.simulation import RationalRate, SimulationViewContext
    >>> view = simulation.bind_view(SimulationViewContext("controller", rate=RationalRate(60))))doc")
        .def(
            "inspect_timing", [](const runtime::Simulation& self) { return checked(self.inspectTiming()); },
            nb::call_guard<nb::gil_scoped_release>(),
            R"doc(Observe state, time, target, input availability, and failure together.

Returns:
    A SimulationTiming observation. Its next_input_time does not reserve a write position.

Example:

.. code-block:: python

    >>> simulation.inspect_timing().current_time
    0)doc")
        .def(
            "step_to", [](runtime::Simulation& self, int64_t target) { checked(self.stepTo(target)); },
            nb::arg("target"), nb::call_guard<nb::gil_scoped_release>(),
            R"doc(Advance to an absolute simulation time and wait for completion.

Requires PAUSED, or a run still pausing after ``pause()``, and a target later than current_time. The target may lie
between participants' activation times. The first run initializes attached participants before executing them.
A normal stop, or a pause before the target, returns at the time actually reached. Releases the GIL while
waiting.

Args:
    target: Absolute simulation time in integer nanoseconds.

Raises:
    StatusError: If the target is not later than current_time or cannot be scheduled (INVALID_ARGUMENT), the
        simulation is neither PAUSED nor pausing (PRECONDITION_FAILED), the first start fails for a reason listed
        by play(), or the simulation fails before reaching the target.

Example:

.. code-block:: python

    >>> simulation.step_to(100_000_000)
    >>> simulation.current_time
    100000000)doc")
        .def(
            "play", [](runtime::Simulation& self) { checked(self.play()); }, nb::call_guard<nb::gil_scoped_release>(),
            R"doc(Start or resume the simulation until it is stopped or closed.

The first start initializes the native participants on their own workers and returns without waiting for
them. A participant initialization failure is reported by later calls instead. A start first waits for context
calls over the stage made while nothing runs, as every start does (``step``, ``step_to``, ``run_until``), and lets
no new one start meanwhile.

Raises:
    StatusError: If the simulation is neither PAUSED nor pausing after ``pause()``, or no participant is attached
        (PRECONDITION_FAILED), a trigger producer is unknown (NOT_FOUND), the pipeline ordering or staged input
        cannot be scheduled (INVALID_ARGUMENT), the stage rejects the first start, or the simulation already failed.

Example:

.. code-block:: python

    >>> simulation.play())doc")
        .def(
            "run_until",
            [](runtime::Simulation& self, std::optional<int64_t> target) { return checked(self.runUntil(target)); },
            nb::arg("target").none(), nb::call_guard<nb::gil_scoped_release>(),
            R"doc(Run until an absolute simulation time, or until stopped, without waiting.

While PAUSED this starts a run, as ``step_to`` or ``play`` would, but returns at once. While RUNNING it moves the
target of the run in progress: a later target extends it, ``None`` makes it run until stopped, and an earlier one
pulls it in, raised to the earliest time the run can stop at, the time step its sealed output has reached. A target
at the current time pauses as ``pause()`` does, and while the run is still pausing an earlier one changes nothing. A
``step_to`` waiting for a later target returns when the run pauses before it, at the time reached.

Args:
    target: Absolute simulation time in integer nanoseconds, or None to run until stopped.

Returns:
    The time the run stops at, or None when it runs until stopped.

Raises:
    StatusError: If the target is at or before current_time while PAUSED or cannot be scheduled
        (INVALID_ARGUMENT), the simulation is neither PAUSED nor RUNNING (PRECONDITION_FAILED), a first start
        fails for a reason listed by play(), or the simulation already failed.

Example:

.. code-block:: python

    >>> simulation.play()
    >>> stops_at = simulation.run_until(200_000_000))doc")
        .def(
            "pause", [](runtime::Simulation& self) { checked(self.pause()); }, nb::call_guard<nb::gil_scoped_release>(),
            R"doc(Pause the run in progress at the earliest time it can stop at, without waiting.

The run stops at the time step its sealed output has reached, finishing that step, or during time step zero where it
stands; ``state`` becomes PAUSED once it gets there and no activation is open, and ``play``, ``step``, ``step_to`` or
``run_until`` continue from that time. Until then ``state`` stays RUNNING, nothing more is admitted once the run has
reached that time, and a start or a later ``run_until`` target resumes the run. An activation still open, such as an
initialization, holds the pause up for at most its startup or activation timeout, after which the run fails. Pausing
while PAUSED does nothing. Use ``wait_until_paused`` to wait for the pause.

Raises:
    StatusError: If the simulation is neither PAUSED nor RUNNING (PRECONDITION_FAILED), or it already failed.

Example:

.. code-block:: python

    >>> simulation.play()
    >>> simulation.pause())doc")
        .def(
            "wait_until_paused",
            [](runtime::Simulation& self, std::optional<int64_t> timeoutNs)
            {
                const auto timeout = timeoutNs ? interfaces::Duration(*timeoutNs) : interfaces::Duration::max();
                return checked(self.waitUntilPaused(timeout));
            },
            nb::arg("timeout_ns").none() = nb::none(), nb::call_guard<nb::gil_scoped_release>(),
            R"doc(Wait until ``state`` is PAUSED, sleeping until the run changes rather than polling.

Returns at once while paused, and otherwise at the first pause it observes. Changes that another thread makes to the
run without pausing it, such as ``run_until()``, are waited through, and so is a ``play()`` from another thread that
comes before this wait observes the pause. A simulation joined to another process's run follows that run's pause only
without participants of its own, and only when the host accepts control: otherwise its ``state`` is UNSPECIFIED and the
wait lasts until its timeout. With participants, ``state`` follows its own participants. On a joined simulation, the
first observation of the run is bounded by the join deadline rather than the timeout. Releases the GIL while waiting.

Args:
    timeout_ns: Longest wait in integer nanoseconds, or None to wait without bound. A negative one ends at once.

Returns:
    True once paused; False once the timeout passed, or the simulation stopped normally or was closed first, as
    ``step_to`` returns at a normal stop.

Raises:
    StatusError: With the error that failed the simulation, or PRECONDITION_FAILED from a participant callback, from
        a participant's ``close()``, from the thread of a local application participant inside its activation, or
        from a thread inside a context call over the stage, which the pause may wait for.

Example:

.. code-block:: python

    >>> simulation.pause()
    >>> simulation.wait_until_paused(timeout_ns=10_000_000_000)
    True)doc")
        .def(
            "step",
            [](runtime::Simulation& self, int64_t duration) { checked(self.step(interfaces::Duration(duration))); },
            nb::arg("duration"), nb::call_guard<nb::gil_scoped_release>(),
            R"doc(Run the simulation for a fixed duration and wait for it to be reached.

Releases the GIL while waiting.

Args:
    duration: Simulated time to advance in integer nanoseconds.

Raises:
    StatusError: If the duration is not positive, overflows, or cannot be scheduled (INVALID_ARGUMENT), the
        simulation cannot start for a reason listed by play(), or it fails before reaching the target. A
        normal stop() or a pause() while waiting returns without raising.

Example:

.. code-block:: python

    >>> simulation.step(1_000_000_000))doc")
        .def(
            "suspend_participant",
            [](runtime::Simulation& self, const std::string& identity) { checked(self.suspendParticipant(identity)); },
            nb::arg("identity"), nb::call_guard<nb::gil_scoped_release>(),
            R"doc(Suspend a fixed-rate participant, holding its activations from the next one not yet admitted.

The other participants keep running and simulation time advances without it. A suspended application participant's
``step()`` waits until it is resumed.

Args:
    identity: Identity of an attached participant.

Raises:
    StatusError: If the identity is unknown (NOT_FOUND), the participant is reactive (NOT_SUPPORTED), or the
        simulation has ended (PRECONDITION_FAILED).

Example:

.. code-block:: python

    >>> simulation.suspend_participant("physics"))doc")
        .def(
            "resume_participant",
            [](runtime::Simulation& self, const std::string& identity) { checked(self.resumeParticipant(identity)); },
            nb::arg("identity"), nb::call_guard<nb::gil_scoped_release>(),
            R"doc(Resume a suspended participant.

If simulation time advanced past its next activation, its timeline moves forward: its times stay continuous, its
epoch increases, and its first activation after resuming reads every input published while it was suspended. The epoch
of each reactive participant that it triggers, directly or through other reactive participants, increases too.

Args:
    identity: Identity of an attached participant.

Raises:
    StatusError: If the identity is unknown (NOT_FOUND), the participant is reactive (NOT_SUPPORTED), its next
        activation cannot be scheduled (INVALID_ARGUMENT), or the simulation has ended (PRECONDITION_FAILED).

Example:

.. code-block:: python

    >>> simulation.resume_participant("physics"))doc")
        .def(
            "is_participant_suspended",
            [](const runtime::Simulation& self, const std::string& identity)
            { return checked(self.isParticipantSuspended(identity)); },
            nb::arg("identity"), nb::call_guard<nb::gil_scoped_release>(),
            R"doc(Report whether a participant is suspended.

Args:
    identity: Identity of an attached participant.

Returns:
    True if the participant is suspended.

Raises:
    StatusError: If the identity is unknown (NOT_FOUND).

Example:

.. code-block:: python

    >>> simulation.is_participant_suspended("physics"))doc")
        .def("stop", &runtime::Simulation::stop, nb::call_guard<nb::gil_scoped_release>(),
             R"doc(Stop the simulation normally and permanently, without closing it.

Wakes waiting views, whose step() then returns False. A failure that occurred earlier is kept. Safe to call from a
participant callback and repeatedly. A local simulation returns at once; a simulation joined from another process first
asks the host to stop its run, which it does if it accepts control, so it waits up to the call deadline for the host to
answer.

Example:

.. code-block:: python

    >>> simulation.stop())doc")
        .def(
            "wait", [](runtime::Simulation& self) { checked(self.wait()); }, nb::call_guard<nb::gil_scoped_release>(),
            R"doc(Wait until the run has ended, whether stopped, failed or closed.

For a simulation joined from another process, the run is the host's; it ends for this process when its participants
see it end, or, for a process without participants, when the host's run ends, which it reads over the host's control
route, or when this process leaves the run by failing, stopping or closing its simulation. Do not call it from a
participant callback.

Raises:
    StatusError: With the error that failed the simulation, or, for a joined process that left the run, its own
        failure.

Example:

.. code-block:: python

    >>> simulation.wait())doc")
        .def(
            "close", [](runtime::Simulation& self) { checked(self.close()); }, nb::call_guard<nb::gil_scoped_release>(),
            R"doc(Stop, join host workers and close native participants.

Releases the GIL while waiting. Calling it again retries a participant that failed to close.

Raises:
    StatusError: If a participant fails to close, or if called from a native participant callback
        (PRECONDITION_FAILED).

Example:

.. code-block:: python

    >>> simulation.close())doc")
        .def(
            "fail",
            [](runtime::Simulation& self, const std::string& message) {
                self.fail(interfaces::Status{ interfaces::StatusCode::eInternalError, message });
            },
            nb::arg("message"), nb::call_guard<nb::gil_scoped_release>(),
            R"doc(Fail the simulation with an INTERNAL_ERROR status.

If the simulation has already stopped or failed, it keeps the earlier outcome.

Args:
    message: Human-readable explanation of the failure.

Example:

.. code-block:: python

    >>> simulation.fail("Sensor disconnected"))doc")
        .def_prop_ro("state", &runtime::Simulation::getState, nb::call_guard<nb::gil_scoped_release>(),
                     R"doc(Current SimulationState of the simulation.

A simulation joined from another process without participants of its own reads the host's run state over its control
route, and reports UNSPECIFIED while the host cannot be read, or when it accepts no control.

Example:

.. code-block:: python

    >>> from isaacsim.common.interfaces import SimulationState
    >>> simulation.state == SimulationState.PAUSED)doc")
        // Over a simulation joined from another process this asks the host, so other threads keep running.
        .def_prop_ro("current_time", &runtime::Simulation::getCurrentTime, nb::call_guard<nb::gil_scoped_release>(),
                     R"doc(Current simulation time in integer nanoseconds.

A simulation joined from another process reads the host's time, and reads 0 when it cannot, as once the host's run
retired or this process closed the simulation.

Example:

.. code-block:: python

    >>> simulation.current_time)doc")
        .def(
            "__enter__", [](runtime::Simulation& self) -> runtime::Simulation& { return self; },
            nb::rv_policy::reference, "Enter the context and return this simulation.")
        .def(
            "__exit__",
            [](runtime::Simulation& self, nb::handle type, nb::handle, nb::handle)
            {
                auto closed = [&]
                {
                    nb::gil_scoped_release release;
                    return self.close();
                }();
                // Raise a close failure unless it would replace an exception already leaving the
                // block; then warn instead, so a participant that kept its resources is not hidden.
                if (type.is_none())
                {
                    checked(std::move(closed));
                }
                else if (!closed)
                {
                    const std::string message = "Simulation close failed: " + closed.getError().message;
                    // With warnings as errors, report it as unraisable rather than losing it.
                    if (PyErr_WarnEx(PyExc_RuntimeWarning, message.c_str(), 1) < 0)
                    {
                        PyErr_WriteUnraisable(nullptr);
                    }
                }
            },
            nb::arg("exc_type").none(), nb::arg("exc").none(), nb::arg("traceback").none(),
            R"doc(Close the simulation when leaving the context.

If the block already raised, a close failure is reported as a RuntimeWarning instead of replacing that
exception.

Args:
    exc_type: Type of the exception leaving the block, or None.
    exc: Exception leaving the block, or None.
    traceback: Traceback of the exception leaving the block, or None.

Raises:
    StatusError: If closing fails and no other exception is leaving the block.)doc");
    module.def("make_simulation", &makeTrackedSimulation, nb::arg("stage_id"), nb::kw_only(),
               nb::arg("startup_timeout_ns") = int64_t{ runtime::g_kDefaultStartupTimeout.count() },
               nb::arg("activation_timeout_ns") = int64_t{ runtime::g_kDefaultActivationTimeout.count() },
               nb::arg("record_stage_inputs") = true,
               R"doc(Create a local orchestration owner over an open OVStage stage.

The simulation borrows the stage; keep it open until the simulation is closed. Author the stage before the first
start: afterwards the simulation has exclusive use of it until it is closed. A stage has one simulation, so another
cannot be created over it until this one is closed, even before this one starts. Closing releases the stage, so
``read()`` and ``write()`` raise ``StatusError`` (PRECONDITION_FAILED) afterwards; read final results first. Use the
simulation as a context manager, or call ``close()``. A simulation released without ``close()`` is closed when the
last reference to it goes, or, if released on one of its own workers, by a background teardown, which keeps the stage
until it finishes: call ``wait_for_pending_teardowns()`` before creating another simulation over the stage then. One
released inside a context call on its stage stops its run and closes when that call returns.
Simulations still open when the interpreter exits are closed then, while participant workers can still take the GIL.

Args:
    stage_id: Identifier of an open OVStage stage, such as the ``stage_id`` of a created
        ``make_usd_context(Backend.OVSTAGE)``.
    startup_timeout_ns: Positive running wall time allowed for initialization, in nanoseconds.
    activation_timeout_ns: Positive running wall time allowed per activation, in nanoseconds.
    record_stage_inputs: Whether seals write the stage input record for incremental rendering. Set to ``False``
        only for runs with no viewport, external renderer, or rendered sensors: renderers of the stage stay
        correct without the record but may read the complete stage for each frame. The setting lasts for the
        life of this simulation.

Returns:
    A new simulation in the CREATED state.

Raises:
    StatusError: If the stage is not open, is outside the
        :ref:`simulation stage convention <isaacsim-libraries-conventions-stages>`, or either timeout is nonpositive
        (INVALID_ARGUMENT), or if another simulation over the stage has not been closed, including a joined
        participant's simulation whose run uses the stage (PRECONDITION_FAILED).
)doc");
    module.def("live_simulations", &liveSimulations,
               R"doc(List the simulations made with ``make_simulation()`` that are still alive.

``isaacsim.simulation`` closes them at interpreter exit. Not public API.

Returns:
    The simulations, in creation order, including closed ones that are still referenced.
)doc");
    module.def("wait_for_pending_teardowns", &runtime::waitForPendingTeardowns, nb::call_guard<nb::gil_scoped_release>(),
               R"doc(Wait for teardowns started when a participant released the last simulation reference.

Releases the GIL while waiting.
)doc");
}
