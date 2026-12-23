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

.. _isaacsim-simulation:
.. _isaacsim-simulation-library:
.. _isaacsim-simulation-overview:

===================
isaacsim.simulation
===================

Use ``isaacsim.simulation`` to schedule participants and advance simulation time. Your
application creates and edits an OVStage stage. A ``Simulation`` borrows that stage and
controls when each participant runs. The application chooses the physics engine.

Each participant reads inputs and writes outputs through its own ``SimulationView``.
Each time a participant runs is an activation. When the activation ends, the host publishes
its outputs on the shared stage at the activation's time and pipeline position.

You can let the host run a participant on a worker thread or use your own thread to
step its view.

The ``isaacsim-simulation`` distribution (CMake group ``isaacsim_simulation``) supplies this
module. It implements ``isaacsim.common.interfaces.ISimulation`` and the C++
``ISimulationControl`` contract. The local scheduler controls execution and publication. Shared
contracts and exact timing utilities come from :ref:`isaacsim.common.interfaces
<isaacsim-common-interfaces>`.

Python exposes the owner, views, participant base classes, ``PythonParticipant``, rates, timing
utilities, ``FrameClock`` step pacing, state, and errors through this module. Shared classes are the
same types as those in ``isaacsim.common.interfaces``. See :doc:`python` for usage and
:doc:`isaacsim-simulation/api_python` for the reference.

In a local application, create the simulation explicitly. Client wrappers use the common
data interface and can work without importing the simulation module.

To step a participant in another process, call ``SimulationView::create()`` with a remote
endpoint such as the ``RemoteExecutionEndpoint`` from ``isaacsim.context.remote``.
If you only read or write remote data, you do not need to create a view.

.. _isaacsim-simulation-workflow:

Application workflow
--------------------

1. Create an OVStage stage, for example with ``createSimulationStage()`` in C++ or
   ``make_usd_context(Backend.OVSTAGE)`` in Python. Author the stage, for example with
   ``definePrim()`` in C++. Create the owner over that stage with ``makeSimulation(stageId)``
   (Python ``make_simulation(stage_id)``). The stage must obey the
   :ref:`simulation stage convention <isaacsim-libraries-conventions-stages>`: Z-up, with
   ``metersPerUnit = 1`` and ``kilogramsPerUnit = 1``. Otherwise ``makeSimulation`` fails with
   ``INVALID_ARGUMENT``. Call ``create()`` to enter the ``PAUSED`` state. Keep
   the stage open until you destroy the owner. A stage has one simulation: until the owner is
   closed or destroyed, creating another over the stage fails with ``PRECONDITION_FAILED``, as does
   a joined participant's run over it (``isaacsim.context.remote``). An owner destroyed inside a
   context call on its stage stops its run and closes when that call returns.
2. Attach each participant with an identity, an activation mode, a unique nonzero pipeline
   position, optional reactive producers, whether it has an initialization activation, and an
   optional output rate. C++ takes
   ``(identity, reactive, position, producers, initialization, outputRate)``. Python takes keyword
   arguments.
   An identity names the participant's endpoint prim ``/__sp/<identity>``, so it is one or more
   identifiers of letters, digits and underscores, not starting with a digit, joined by ``/``, such
   as ``viewer_control`` or ``robot/arm``. ``__oip`` and ``__cp`` are reserved.
   Attachment rejects any other name.
3. Bind one ``SimulationView`` per participant with a ``SimulationViewContext``. Fixed-rate views
   specify an exact ``rate``. Reactive views omit the rate. See
   :ref:`Specifying a rate <isaacsim-simulation-rates>`.
4. Run each application worker in a ``while view.step()`` loop. The first activation is at time
   zero. Between steps, ``view.read()`` observes the activation's input and ``view.write()`` stages
   its output. Each later call completes the previous activation and publishes its writes. Then the
   call waits for the next activation. A participant attached with ``initialization=True``
   (``initialization`` set to ``true`` in C++) first gets an initialization activation at time -1.
   It initializes in ascending position with the host-owned participants described below, and its
   writes are published before time zero.
5. Advance simulation time from the controlling thread with ``simulation.step(duration_ns)`` or
   ``play()``. A bounded run pauses at its confirmed target, including between component
   timestamps.
6. Stop the application workers. Join the workers. Read results through a context over the stage,
   such as a ``LocalContext`` from ``isaacsim.context.local``, which reads a value per prim as a row:
   a number per prim reads as a column, ``(prims, 1)``. Then call ``close()``. The Python owner is a
   context manager whose exit calls ``close()``. Close a context that borrows the stage before you
   close the stage.

To publish less frequently than a participant runs, pass an optional ``output_rate`` when the
host calls ``attach_participant``. For example, a participant running at 120 Hz with
``output_rate=RationalRate(30)`` can publish at time zero and every fourth activation thereafter.
The first activation at or after each point of the output grid publishes. The grid lies on the
participant's own timeline, so after a suspension it follows the participant's time, not the
simulation's. Read ``view.output_time`` to get the timestamp for the current output. When it is
``None``, the participant can still read inputs and advance its own state, but its writes fail
with ``PRECONDITION_FAILED``. Configure this rate on the host for participants running in another
process.

Times and durations are integer nanoseconds. Two examples combine a 60 Hz producer, a reactive
controller, and a 30 Hz reporter: :ref:`Python
<isaacsim-libraries-example-simulation.multirate.python>` and :ref:`C++
<isaacsim-libraries-example-simulation.multirate.cpp>`.

.. _isaacsim-simulation-rates:

Specify a rate
--------------

For a fixed-rate component, set ``SimulationViewContext.rate`` to a ``RationalRate`` in both C++ and
Python. If you omit the rate, the component uses reactive activation. Python's
``RationalRate.from_hz(12.34)`` converts a decimal frequency to the exact fraction 617/50.
Conversion accepts denominators up to one million and rejects approximations instead of rounding
them. Specify other exact fractions with ``RationalRate(numerator, denominator)``.

Rates must be positive and their periods must be at least one nanosecond and fit the nanosecond
timeline. A fixed-rate component activates at time zero and then at each exact multiple of its
period, rounded to the nearest nanosecond with half ties going to the later one. Only the product is
rounded, never the period, so a 30000/1001 Hz cadence does not accumulate rounding error.

Control physics
---------------

A physics-only simulation uses the same owner and controls as a simulation with other participants.
Create an OVStage stage, load the physics engine, and attach the participant that
``isaacsim.physics.manager.make_physics()`` returns. The physics participant supplies its cadence;
control calls specify simulation-time targets, not a physics rate.

.. literalinclude:: snippets/physics.py
   :language: python
   :start-after: # [start-physics]
   :end-before: # [end-physics]

The first ``step()``, ``step_to()`` or ``play()`` freezes participant configuration and initializes
host-owned participants in pipeline order before executing them. Subsequent runs reuse the
initialized participants. The stage remains borrowed until ``close()`` succeeds.

``step_to(target_ns)`` advances to an absolute target and waits. The target must be later than the
current time, and the simulation must be paused, or still pausing after ``pause()``.
``step(duration_ns)`` instead accepts a positive duration; zero is rejected. Neither control changes
the participant's cadence. A target between physics steps includes the last completed physics step,
without adding a fractional physics step.

``pause()`` and ``run_until(target_ns)`` control a running simulation without waiting.
``pause()`` stops the run at the earliest time it can stop at, the time step its sealed output has
reached, finishing that step, or during time step zero where it stands; ``state`` becomes ``PAUSED``
once it gets there and no activation is
open, and pausing while paused does nothing. Until then ``state`` stays ``RUNNING``, nothing more is
admitted once the run has reached that time, and ``play()`` or a later ``run_until()`` target resumes
the run. An activation still open, such as an initialization, holds the pause up for at most its
startup or activation timeout, after which the run fails. An activation admitted but not yet begun,
such as a view's next ``step()``, does not hold the pause up: it begins once the run runs again, and
removing its participant while paused withdraws it. ``wait_until_paused(timeout_ns)`` sleeps until
the state is ``PAUSED``, through changes another thread makes to the run without pausing it, such as
``run_until()``, and returns ``False`` at its timeout, once the run has stopped normally, or once the
simulation is closed. It raises the run's failure, and ``PRECONDITION_FAILED`` from a participant
callback, from a participant's ``close()``, from a local application participant's thread inside
its own activation, or from a thread inside a context call over the stage, which the pause may
wait for. A start waits for context calls over the stage made while nothing runs (see the
``isaacsim.context.local`` guide), and ``close()`` waits for those in progress.
A simulation joined to another process's run follows that run's pause only without participants
of its own.
``run_until()`` moves the target of the run in progress: a later target extends it, ``None`` makes
it run until stopped, and an earlier one pulls it in, raised to that earliest time. While paused,
``run_until()`` starts a run, as ``step_to()`` or ``play()`` would, and a target at or before the
current time is rejected. A ``step_to()`` waiting for a later target returns when the run pauses
before it, at the time reached.

.. literalinclude:: snippets/pause.py
    :language: python
    :start-after: # [start-pause]
    :end-before: # [end-pause]
    :dedent: 8

``inspect_timing()`` returns state, confirmed simulation time, the active target, the next open
external-input time, and any retained failure in one synchronized observation. Python exposes this
as ``SimulationTiming``; ``failure`` is a ``StatusError`` or ``None``. Observing an input time does
not reserve it. A normal ``stop()`` can finish a waiting step before its target, so inspect the
confirmed time when that distinction matters. Stop is terminal; a new run needs a new owner and
physics participant.

C++ callers can wait for the run to change, as ``isRunChange()`` defines it, with
``ISimulationControl::waitForRunChange()``, which sleeps on the simulation's change signal.

C++ callers can use ``ISimulationControl::stepToAsync()`` to register completion without blocking
the caller. Keep the returned ``IWaitHandle`` until delivery. Cancelling or destroying it suppresses
the callback and waits for an executing callback to finish; it does not stop the simulation.
Destroying the simulation stops it normally, so a pending callback receives success at the time
reached. When the run already ended, the callback may run on the caller's thread before
``stepToAsync()`` returns, so it must not take a lock the caller holds.
Callbacks must be short and non-throwing. Python exposes the blocking ``step_to()`` and releases
the GIL while waiting.

These controls operate locally and have no dependency on a context, viewer, or network transport.
They can be used by a transport service that owns the local simulation.

.. _isaacsim-simulation-participants:

Runtime-owned participants
--------------------------

An engine or adapter that can operate without an application thread implements the
``IViewParticipant`` contract from :ref:`isaacsim.common.interfaces <isaacsim-common-interfaces>`,
or subclasses ``IViewParticipant`` (or uses ``PythonParticipant``) in Python. Attach it with
``attachParticipant(identity, participant, position)`` in C++ or
``attach_participant(identity, participant, position=...)`` in Python. A host-driven participant
cannot bind an application view (``bind_endpoint``). Attach a participant instance to only one
simulation. Because the simulation uses an OVStage stage, an engine can instead implement only
OVStage's ``IOrdinalParticipant``, as the Physics participant does. The host rejects a participant
with neither capability with ``eNotSupported``.

The host gives each native participant its own worker thread:

- At first start, participants initialize one at a time in ascending position order.
  ``initialize(view)`` receives the participant's view, an
  ``isaacsim.common.interfaces.ISimulationView`` to keep for later calls. The host publishes
  initialization writes before time zero. Later participants see these writes during their own
  initialization. Every participant sees these writes at time zero. No participant activates at time
  zero until all participants complete initialization.
- Fixed-rate scheduling asks the participant for its next activation time. This time is zero first
  and increases strictly after that. The host schedules the participant with the views and calls
  ``execute()``. Reads through the view observe the activation's input. The host publishes
  writes when ``execute()`` returns, then calls ``onPublished()`` (``on_published()`` in Python)
  before it admits the participant's next activation. In a process that joins a remote run,
  ``onPublished()`` follows the host's acceptance of the output, which may precede publication.
- Writes trigger the selected reactive consumers. The value that ``execute()`` returns is
  informational.
- A C++ participant that also implements ``isaacsim::common::ovstage::IOrdinalParticipant`` runs
  natively instead, for example a physics engine. The ``initializeNative()`` and ``executeNative()``
  methods receive the OVStage stage and the read and write ordinals. Each call has exclusive access
  to the stage. A ``true`` result triggers reactive consumers. After each activation that may
  publish, the participant reports what its output wrote through ``lastOutputWrites()``, whatever it
  returned. The simulation uses those reports to track changes to the stage.

A participant's view carries stage input and output only, not engine data: see
:ref:`isaacsim-simulation-view-data`.

By default, the simulation's stage records its inputs at each seal (``WorldState::recordStageInputs()``), so
renderers of the stage can tell which of their reads the run's writes may make incomplete. The record
holds only under this writer contract: during a run on an opted-in stage every stage write goes
through Isaac (WorldState, application publications, or native participants inside activations
that report their writes); raw native writes, scoped floor advances, non-default admission policies
and selective history on that stage are unsupported and may yield stale images. A renderer still
reads the complete stage for a frame whose changes reach back past the change history OVStage
retains, as :ref:`Read scene changes <isaacsim-rendering-manager-scene-changes>` describes.

For a run without a viewport, an external renderer, or rendered sensors, pass
``record_stage_inputs=False`` to ``make_simulation()`` to skip these writes. The C++ stage constructor
and ``makeSimulation()`` accept the same option as their fourth argument. Choose the setting
when creating the simulation. Participants still publish and read at their scheduled ordinals.
Renderers of a stage without the record stay correct but may read the complete stage for each frame.

View participants can also run reactively. For example, attach a Python generator that
responds to a producer's publications without an application thread:

.. literalinclude:: snippets/reactive.py
   :language: python
   :start-after: # [start-consumer]
   :end-before: # [end-consumer]

The producer must already be part of the roster when the simulation starts. After its initial
time-zero activation, the consumer runs only when a selected producer publishes. Activations without
writes do not trigger it. Multiple writes for the same activation coalesce. If the first event
occurs after time zero, start the generator with a ``yield`` before event reads. The orchestration
capture example shows this sequence.

For reactive attachments, the host does not query ``get_next_activation_time()``. As a result, the
``PythonParticipant`` rate argument does not control when the generator resumes.
``activation.elapsed`` measures the time since the previous actual activation. The host still
manages the worker, propagates errors, and closes the generator. In C++, use
``attachParticipant(identity, participant, position, true, triggerProducers)``.

Native ordinal-capable participants must opt in to reactive activation through
``supportsReactiveActivation()``. The renderer participant, whichever library it renders with, and the
ovsensors sensor participant support it.
Physics keeps fixed-rate scheduling.
The initialization of a native ordinal participant that is attached reactively receives
``reactive=True``.

Each native activation also reports whether a producer publication triggered it. As a result, a
reactive renderer can skip its bare time-zero bootstrap activation but still respond to a real
producer event at time zero.
Renderers publish completed frames or errors to trigger downstream consumers. An activation without
output does not trigger them.

You cannot suspend reactive participants. To activate at the producer's time, put a reactive
consumer after its trigger producers. Before a producer, it activates one nanosecond after the
publication.

A returned error or thrown exception fails the run, and the status details name the participant. In
Python, a raised ``StatusError`` keeps its code and any other exception becomes
``StatusCode.INTERNAL_ERROR``.

The startup timeout applies to each participant's ``initialize()`` from the start of its own turn.
The activation timeout applies to each ``execute()``. Every call must return in bounded time. A
timeout fails the run, but ``close()`` still waits for a call in progress.

.. _isaacsim-simulation-remote-participants:

Participants in other processes
-------------------------------

A component that runs in another process attaches as an application participant too. Instead of
``bindView``, the host calls ``bindEndpoint(context)`` (Python ``bind_endpoint``). The context sets
the participant's rate, and the call returns the participant's execution endpoint for a server to
serve, such as ``isaacsim.server.simulation.SimulationServer`` or the World State server's
participant route (``SimulationServerConfig::bindParticipant``). A server binds each participant on
its first request. ``makeEndpointBinder(simulation, rate)`` (Python ``endpoint_binder(rate)``)
makes a binder that binds every participant at one rate, or as reactive without one.

In the participant's process, ``SimulationView::create(endpoint)`` (Python
``SimulationView.create(endpoint)``) makes a view over the endpoint that reaches the host, such as
a ``RemoteExecutionEndpoint``. Its first ``step()`` receives the binding the host chose, and the
component's loop is the same as in the host's process. An output the host rejects at the step
write, as a remote endpoint sends it, fails the next ``step()``, which keeps the activation open and
discards all of its outputs. The multiprocess example shows both sides, in
:ref:`Python <isaacsim-libraries-example-simulation.multiprocess.python>` and :ref:`C++
<isaacsim-libraries-example-simulation.multiprocess.cpp>`.

.. _isaacsim-simulation-suspend:

Suspending participants
-----------------------

``suspendParticipant(identity)`` (Python ``suspend_participant``) holds the activations of a
fixed-rate participant, starting with the next activation that the host has not yet admitted. Other
participants continue to run, and simulation time advances. ``resumeParticipant(identity)`` (Python
``resume_participant``) lets it run again, and ``isParticipantSuspended`` (Python
``is_participant_suspended``) reports the state. Use it to pause part of a simulation, such as
physics, while rendering and user interface participants keep running. A suspended application
participant's ``step()`` waits until the participant resumes.

Simulation time advances while a nonsuspended participant activates. A bounded ``step()`` advances
simulation time to its target. A continuous run does not advance if every participant is suspended.
You cannot suspend reactive participants. A suspended producer publishes nothing, so it does not
trigger reactive participants.

.. literalinclude:: snippets/suspend.py
   :language: python
   :start-after: # [start-suspend]
   :end-before: # [end-suspend]
   :dedent: 4

Each participant reports times on its own timeline, which equals simulation time until it is first
resumed. If simulation time passed the participant's next activation during suspension, the timeline
moves forward when the participant resumes, and the activation's epoch increases. A participant that
keeps state from one activation to the next uses an epoch change to reload state that other
participants changed during suspension, such as the bodies of a physics engine, instead of assuming
continuity. Native participants see the epoch in ``ParticipantActivation.epoch`` or
``NativeActivation.epoch``, and views in ``SimulationView::getEpoch()`` (Python ``epoch``). The
first activation after resumption reads every input that producers published during suspension.

The owner's ``getCurrentTime()`` and a context's reads and writes use simulation time. View times,
view reads at an explicit time, and activation times use the participant's timeline. See
:ref:`Suspension timelines and epochs <isaacsim-simulation-epochs>` for how the timeline moves.

.. _isaacsim-simulation-close:

Closing
-------

``close()`` stops the run, joins every host worker, and then closes native participants in reverse
position order. The host closes each participant for which it tried ``initialize()``, even if
initialization failed. After each participant closes, the host releases it. If a participant's
``close()`` fails, that participant keeps its resources. The owner's ``close()`` reports the first
failure. The next explicit ``close()`` retries the failed close. Destruction tries a pending close
once and does not retry.

A call to ``close()`` from a participant callback, including the participant's own ``close()``,
returns ``StatusCode.PRECONDITION_FAILED`` (C++ ``ePreconditionFailed``). Call ``stop()`` there
instead.

If the last owner reference is released on a participant or dispatcher thread, the host stops the
run and finishes teardown on a separate thread. C++ programs call ``waitForPendingTeardowns()``
before exit. Python waits for pending teardowns at interpreter exit. If you release the owner on
a worker while views remain, the host stops the run. Participants close when you release the last
view.

.. _isaacsim-simulation-data-rules:

Data and stage rules
--------------------

A write is a publication. After a participant writes during an activation, its selected reactive
consumers activate. An activation without writes triggers no consumers. Each activation with an
output time can write each attribute of each prim once. Across activations, write times must
increase strictly. A second write fails with ``WRITE_CONFLICT``. Every reactive view has an initial
activation at time zero, and feedback across the pipeline boundary activates at the next nanosecond.

Code outside the simulation reads and writes its data through a context over the stage, such as a
``LocalContext``; :ref:`the run-state table <isaacsim-context-local-run-states>` lists what its
calls serve in each state of the run. Choose how to give the run its starting values by when they
are needed:

* Values that physics reads when it initializes, such as masses or initial poses: author them on
  the stage before the first start. A context's ``write()`` without a time does that: before the
  first start it authors the stage at once, and the run's participants initialize from it.
* Input at time zero: before the first start, write attributes the stage lacks through the
  context without a time. A single ``write()`` of such an attribute, and a ``write_batch()`` whose
  attributes none of the selected prims has, are the run's input at time zero. Set attributes the
  prims have with single writes, which author the stage.
* After a step has sealed time zero, while the run is paused: write a batch of stage attributes
  without a time through the context's ``write_batch()``. It goes to the next open input.

A context's caller has no participant identity, so it sets no simulation time: a ``write()`` or
``write_batch()`` with a time fails with ``INVALID_ARGUMENT`` before anything is applied, as
omniverse-simulation's outside-in route refuses it. The simulation takes an untimed write at its
next input. A participant writes its own output at its activation time through its view.

The simulation itself controls the run: it starts, steps, pauses and stops it.
Author the stage before the first start. After the first start, the simulation has exclusive
access to the stage until you close the simulation. Until then, stage authoring functions fail and
the stage refuses to close. Attribute values that an OVStage ``UsdContext`` over the stage writes
meanwhile become input to the run: they are readable after the next step. Its structure operations
stay refused. Closing releases the stage, so another simulation can then be created over it; a
native participant whose close fails keeps the stage until ``close()`` succeeds on a retry.

Client prim methods use their array arguments in place, and they can wait more than once in one
call, so another Python thread can change those arrays during the call. See
:ref:`isaacsim-client-prims-stage-and-prims`.

To write or read several attributes together, use a context's ``write_batch()`` and
``read_attributes()``. A batch of stage attributes is one input to the run: every column publishes
at the same simulation time. Before the first start, each column is admitted as its single write
is: a batch of attributes that none of the selected prims has, selected by path lists, is the run's
input at time zero, as below; a column that only some of them have, engine data included, fails the
batch with ``NOT_FOUND``; and a batch with a column that every selected prim has, with a predicate,
or with engine data, a world pose or a name the stage converts, fails with the scalar-fallback
detail, so write those one at a time with ``write()``,
which authors the stage. Once the run has started, including
while it is paused after a step, a batch of stage attributes is input at the run's next open
position; a batch of engine data goes to physics in every state, and a batch that mixes them fails
during a run. World poses that no engine takes are the exception: with stage attributes, they are
one input to the run.
``read_attributes()`` at a time returns one table from the state published at that time, and a
prim without an attribute has ``None`` in that row:

.. literalinclude:: snippets/batch.py
   :language: python
   :start-after: # [start-batch]
   :end-before: # [end-batch]
   :dedent: 4

An already-attached application participant can bind its view after ``play()`` or while a bounded
``step()`` waits for startup. The view supplies its cadence. Startup waits for every participant's
initial progress declaration. The default timeout is 60 seconds and identifies a missing
participant. Late binding does not permit duplicate views or binding after termination.

Startup and activation timeouts count wall-clock time in the ``RUNNING`` state. Stop is terminal,
wakes waiting views with ``False``, and preserves failures. A failure reaches control calls and
participant calls as an error. Views keep their closed execution state so failures remain
observable after the owner closes. They do not keep the ``Simulation`` owner alive. See
:doc:`development` for how activations are ordered and published.

.. _isaacsim-simulation-view-data:

What a participant's view serves
--------------------------------

A participant's view, the data context that the simulation passes to it for each activation, carries
stage input and output only. This holds for a participant in the host's process and for one in a
process that joins the run, with or without a stage, and for an application view. The view does
not serve :ref:`engine data <isaacsim-context-local-engine-data>`, with one exception, below:

* A write of an engine attribute through the view, such as ``articulation:dof-position-targets``,
  is accepted and stored as a stage value. It is not applied to the engine, so physics never sees
  it.
* Engine metadata and state are not served. ``Articulation(view, path)`` fails with a missing
  attribute, such as ``articulation:prim-paths``, which is reported as ``No value for attribute``
  in the host's process and as ``A selected prim has no attribute`` in a joined one. A read of a
  velocity returns the stage's value, not the engine's. The outputs that physics publishes, such as
  ``articulation:dof-positions``, are readable as the rows stored in the stage, but physics writes
  them only for the prims and names that a context read asked for outside a participant during a run, and it
  stops after 600 outputs without such a read; see :ref:`Physics state in the stage during a run
  <isaacsim-context-local-physics-state>`. A read through a view does not ask for them.
* The exception is five body fields: ``rigid-body:transforms``, ``articulation:root-transforms``,
  ``rigid-body:masses``, ``rigid-body:inv-masses`` and ``rigid-body:densities``. The view reads
  them from the stage and writes them as edits of the stage: a pose as a local transform, a mass or
  density as ``physics:mass`` or ``physics:density``. ``rigid-body:inv-masses`` is read-only: a
  write of it fails with ``NOT_SUPPORTED``. PhysX takes the change of a kinematic body's
  scene transform as its kinematic target; see :ref:`Kinematic scene input
  <isaacsim-physics-engines-physx-kinematic-input>`.

To read or command the engine from a participant, use the process's own context: the host's
``LocalContext``, or a ``RemoteContext`` connected to the host, or the ``isaacsim.client.prims``
classes over it, as in ``Articulation(context, path).set_dof_position_targets(...)``. Inside an
activation these are calls from outside the run, not the activation's input or output. On a host
whose physics joined from another process, the host's own context does not command the engine: a
write of engine data during a run is refused with ``PRECONDITION_FAILED``, and before the first
start or while the host pauses it is taken as stage input, which does not reach the engine; see
:ref:`isaacsim-context-remote-contexts`.

.. _isaacsim-simulation-owner-data-migration:

Moving data calls off the simulation
------------------------------------

A ``Simulation`` handles the lifecycle only. It has no ``read()``, ``read_columns()``,
``read_attributes()``, ``read_batch()``, ``read_with_timestamps()``, ``write()`` or ``write_batch()``,
and it is no context (``IContext``). Move each call as follows:

.. list-table::
   :header-rows: 1

   * - Before
     - Now
   * - ``simulation.read(paths, name)`` on the host
     - ``context.read(paths, name)`` on a context over the stage, a view's read inside its activation,
       or a World State read for the published state
   * - ``simulation.read_attributes()``, ``read_batch()`` or ``read_columns()``
     - The same call on a context or a view
   * - ``simulation.read_with_timestamps()``
     - The same call on a ``LocalContext`` over the stage, or on a ``RemoteContext`` whose host serves
       timestamps, such as a ``SimulationServer``. A view refuses it with ``NOT_SUPPORTED``
   * - ``simulation.write(..., time=0)`` to seed state
     - A write without a time, chosen by when the values are needed, as :ref:`Data and stage rules
       <isaacsim-simulation-data-rules>` describes. A context refuses a time with
       ``INVALID_ARGUMENT``
   * - ``simulation.write_batch()`` of stage attributes without a time, while paused after the first
       start
     - The same ``write_batch()`` without a time on a context, which takes it as the run's input at
       its earliest open position
   * - ``context.simulation.read()`` or ``write()`` in a joined process
     - The same call on the process's ``RemoteContext``. A companion's context reaches the host only
       after ``finalize()``; before that, its writes edit its own stage, so write through a
       stage-free ``RemoteContext`` instead, as the :ref:`remote context's phases
       <isaacsim-context-remote-contexts>` describe
   * - A simulation passed to a client API, such as ``Stage(simulation)``, the client prim classes,
       the ``isaacsim.client.utils`` functions, ``request_pick()``, ``read_pick()``,
       ``RenderProductSource`` or ``ContextOutput``
     - Pass a context. An API bound in C++ raises ``TypeError`` for a simulation; a pure-Python API
       fails with its own error, such as the ``ValueError`` of ``Viewer``
   * - Lifecycle calls, views and participants
     - Unchanged

In C++, ``ISimulation`` no longer derives from ``IData`` or ``IContext``, and the execution interface
of ``Simulation(std::shared_ptr<IExecution>)`` has no data members: native clients and custom
executions rebuild against the new headers.

Adding and removing controllers
--------------------------------

A single-process simulation can add and remove fixed-rate controllers while it is paused or
running. Attach the new controller at an unused position; the scheduler grows its ordering map
automatically. Prefer nearby unused positions, because positions share a finite ordering range with
simulation time. Use ``attach_participant()`` to add an application view, ``PythonParticipant``, or
another ``IViewParticipant``. A new participant starts its own timeline at
zero, at the first free slot after existing simulation progress, which need not fall on the
existing participants' cadence. The initially attached participants must finish startup before
another participant can join. An application registration stays pending without holding back the
simulation until its first step. :ref:`Placement of dynamically attached participants
<isaacsim-simulation-slot-placement>` gives the details.

.. literalinclude:: snippets/dynamic_participants.py
   :language: python
   :start-after: # [start-dynamic]
   :end-before: # [end-dynamic]
   :dedent: 8

``remove_participant()`` waits for admitted work and its output to finish, then releases that
participant's scheduling obligations and closes its host-owned worker. The other participants
continue. Removal leaves published scene data in place. Calls on an old application view, and on
the view that a removed host-driven participant kept, fail with ``UNAVAILABLE``. An identity
cannot be reused in the same simulation; its position can be used by a new identity after removal
completes.
After the last participant is removed, starting fails with ``PRECONDITION_FAILED`` until another is
attached.

Call removal from the application thread, outside participant callbacks. An application that
drives its own view must finish an open activation so removal can complete. The host cannot
cancel application code that blocks inside a callback.

Dynamic attachment does not support reactive participants, initialization activations on
application views, or native ``IOrdinalParticipant`` engines. Attach those before the first run.
Removal does not support reactive participants, producers referenced by reactive consumers, or
application views with initialization activations. Initially attached host participants must
finish initialization before they can be removed.
Remote executions do not support these membership operations. ``remove_participant()`` fails
with ``NOT_SUPPORTED`` on them.

Editing a running scene
-----------------------

``SimulationView`` implements ``isaacsim.common.interfaces.ISimulationView``. Use the view's
``clone_prim`` and ``remove_prim`` operations to add or retire runtime subtrees. These edits publish
with the activation's writes when ``step()`` completes it. Reads within that activation continue to
see its input.

.. literalinclude:: snippets/edit_scene.py
   :language: python
   :start-after: # [start-edit]
   :end-before: # [end-edit]
   :dedent: 4

Removal accepts a path, path list, or ``Query``. Queries select from the activation input. The view
removes overlapping subtrees once. An empty selection is a no-op. Clone destinations are explicit
paths. The clone operation rebases internal references in the source subtree. A publication failure
fails the simulation, and ``step()`` reports the failure.

The local view supports subtree cloning and removal. Other prim authoring operations return
``StatusCode.NOT_SUPPORTED``. Attribute access stays on ``IData``. For prim edits,
callers use ``ISimulationView``. A worker that calls ``step()`` drives application-managed views.

For host-managed views, attach an ``IViewParticipant`` (such as ``PythonParticipant``) and let the
host advance the view.

Do not call ``step()`` from its callbacks. Optional ``on_published()`` acknowledges each activation
after publication and before the next admission, excluding initialization; in a process that joins
a remote run, it follows the host's acceptance of the output and precedes only the participant's
next ``execute()``. ``on_stopped()`` cancels queued requests when the worker exits, even on failure.
These callbacks must not block. The owner ``close()`` joins workers before it calls participant
``close()``.

.. _isaacsim-simulation-errors:

Error handling
--------------

C++ calls return ``isaacsim::common::interfaces::Result``. Python raises
``isaacsim.common.exceptions.StatusError``, a subclass of ``IsaacSimException``. Its ``code``
attribute is the ``StatusCode``. Its ``details`` dictionary contains diagnostics such as the failed
participant. For an exception from a Python participant, the diagnostics include the original
traceback. This module re-exports ``StatusError`` and ``StatusCode`` for convenience.

.. _isaacsim-simulation-limitations:

Current limitations
-------------------

- Because the stage keeps only the latest value of each attribute, activations run in timestamp and
  position order. Independent activations do not run concurrently.
- The module supports only zero output latency. ``bindView`` (Python ``bind_view``) rejects nonzero
  latency with ``StatusCode.NOT_SUPPORTED`` (C++ ``eNotSupported``), and the host publishes writes
  at the activation's own time.
- The ``usd-children`` attribute lists direct child paths and reflects the latest stage structure,
  not its state at an earlier time.

.. _isaacsim-simulation-integration:

Integration
-----------

Adapters are responsible for stage authoring, physics, native-engine lifetime, and process or
network transport. An adapter that crosses a process or network boundary must confirm actual
publication and completion before it advances simulation time. The arrival of a remote call alone is
not completion. This module provides the local application handshake, and steps a participant over
another execution's endpoint with ``SimulationView::create()``; the transport is the endpoint's.

See :doc:`api_cpp` and :doc:`python` for language-specific usage, and :doc:`development` for the
scheduler architecture, tests, and diagnostics.

.. toctree::
    :maxdepth: 2

    python
    api_cpp
    development
    isaacsim-simulation/api_python
