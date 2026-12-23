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

.. _isaacsim-context-remote:

=======================
isaacsim-context-remote
=======================

Use ``isaacsim.context.remote`` to join a simulation that runs in another process.
The host exposes the simulation through a ``SimulationServer`` from
:ref:`isaacsim-server-simulation`.

- ``RemoteContext`` implements the stage interface (``isaacsim::common::interfaces::IStage``).
  Its ``simulation`` property gives you a :ref:`Simulation <isaacsim-simulation>` with the
  same API as the host's simulation. See
  :ref:`Local and remote consumer code <isaacsim-context-remote-local-and-remote>` for
  differences in behavior.
- ``RemoteSimulationData`` implements ``IData`` to read and write the host's data.
- ``RemoteSimulationControl`` lets you play, pause, step, and stop the host's simulation.
- ``RemoteExecutionEndpoint`` lets a participant step the simulation from another process
  through the participant route of the progression protocol.

All clients in one context share an ``IWorldStateConnection``. A transport creates this
connection, for example a ``GrpcConnection`` from :ref:`isaacsim-transport-grpc`.
The clients use ``WorldStateService`` from :ref:`isaacsim-protocol-ovsim`. Its value codec
converts between protocol columns and the attribute values in
:ref:`isaacsim.common.interfaces <isaacsim-common-interfaces>`.

Install ``isaacsim-context-remote`` (CMake group ``isaacsim_context_remote``) and a transport
only in processes that join or read a remote simulation. The distribution depends on Common,
Context, Simulation, USD, and :ref:`isaacsim-protocol-ovsim`, which includes the Protobuf
runtime libraries. It installs without the server or a transport. No other distribution
requires it.

C++ operations report failures as ``Result`` values instead of exceptions; see :doc:`api_cpp`.
Python exposes ``RemoteContext``, its factory ``make_remote_context``, ``RemoteExecutionEndpoint`` and
``RemoteExecutionEndpointConfig``, and re-exports ``StatusError`` and ``StatusCode`` of
``isaacsim.common.exceptions``: every failed operation raises ``StatusError``, whose ``code``
classifies the failure. ``RemoteContext`` derives from ``isaacsim.common.interfaces.IContext``, binds
``read()`` and ``write()``, and is registered as an ``IPrim`` and ``IStage``.

.. _isaacsim-context-remote-contexts:

Contexts
========

The host and a joining process each have one context and one simulation, and talk only over the
World State protocol:

* The host authors with a :ref:`LocalContext <isaacsim-context-local>`, runs
  ``make_simulation(context.stage_id)``, attaches every participant, including those of other
  processes, and serves the run.
* A joining process makes a ``RemoteContext`` with ``make_remote_context(connection, simulation_id)``,
  which joins the host's simulation as it is made, and uses ``context.simulation``.

The ``RemoteContext`` has the two phases of a ``LocalContext``, separated by ``finalize``:

* Authoring: every operation goes to an OpenUSD stage of this process, as in a
  ``LocalContext``. Author or open the scene the host simulates, so prim paths and initial
  values agree. As in a ``LocalContext``, ``finalize`` refuses a stage that does not obey the
  :ref:`simulation stage convention <isaacsim-libraries-conventions-stages>`, and the context stays
  in this phase.
* Simulation: ``finalize`` loads the scene into a local OVStage stage. Native participants use
  this stage, identified by ``stage_id``. Data reads and writes now go to the host. You can
  read the latest values or specify a time.

  The host's ``SimulationServer`` handles untimed writes through the host's context. Before
  the first start, these writes usually update the stage immediately. After the first start,
  physics applies engine commands before its next step, even if you send them while paused.

  The host derives OpenUSD schema defaults, poses and masses for prims outside physics,
  and articulation properties. The client returns the same values without deriving them.

  Read prims with stored values separately from prims with schema defaults of another type.
  On the plain route, the host returns one result set per type. The context rejects mixed
  types with ``INVALID_ARGUMENT``. A table read (``read_attributes``) from the published
  state can return ``INVALID_ARGUMENT`` directly. The participant route
  (``RemoteExecutionEndpoint``) skips this check and can interpret the default bytes as the
  stored type.

  Values keep the host's layout, such as ``(prims, 1)`` for a ``double``. A missing prim
  or an attribute without a fallback fails with ``INVALID_ARGUMENT`` and the absence detail.
  For a missing prim, ``read_attributes`` on a ``SimulationServer`` omits that detail.

  The host creates missing attributes from the values you write. For untyped writes, the
  client uses the declared schema type if the values fit the ``LocalContext`` rules. These
  allow text, one number per row, or multiple numbers in one row per prim if the type preserves
  the shape. Numeric conversion stays within the same family (integer or floating point).
  For example, a velocity can use ``vector3f``.

  If a different stored type causes ``INVALID_ARGUMENT``, the client retries the write or
  batch once. It uses the stored type for each affected untyped column if that type preserves
  the shape. Other columns keep their types.

  The retry never converts element types. If the supplied element type differs from the stored
  one, for example ``float64`` for a ``float`` or ``int32`` for an ``int64``, the client
  resends the original values without a type name. The host converts them before the first
  start and rejects them during a run.

  During a run, a remote write of a ``float64`` ``extent`` fails on a prim whose schema omits
  ``extent``, such as an Xform or Scope. Local host code accepts this write. If some prims
  store another type and others lack the attribute, the remote write or batch fails with
  ``INVALID_ARGUMENT`` even when the host accepts it locally. Write these groups separately.

  A companion's ``write_batch``, as a stage-free client's, goes to the host's run in one request,
  which the host takes or refuses whole as host code's batch. Before the first start, a batch with a
  column that does not hold one row per prim, other than one row the client writes to every prim, is
  refused with ``INVALID_ARGUMENT``, as the protocol cannot carry it, where host code's batch is
  refused with the scalar-fallback detail if every selected prim has the attribute, with
  ``NOT_FOUND`` if only some have it, and with ``INVALID_ARGUMENT`` too if none has it.

  A stage-free
  client also names one row of several numbers written to several prims, which the host then writes
  to each of them, where host code and a companion refuse it. It sends an untyped write of an entity-scoped engine name, in the
  ``articulation:``, ``rigid-body:``, ``surface-deformable-body:`` or ``volume-deformable-body:``
  scope, as given, without looking up a declaration, so a custom schema property under
  ``articulation:`` is written untyped.

  Structural queries, such as ``is_a``, ``has_api`` and
  untimed ``read`` calls of the structural ``usd-`` attributes such as ``usd-prim-type``, answer
  from this process's stage, whose structure is the host's. Structural edits fail with
  ``NOT_SUPPORTED``, as the host's structure is fixed once its run starts. Parameters stay this
  process's.

A companion's writes therefore go where its phase sends them: in the authoring phase they edit
this process's own stage, and the host never sees them. To write the host's data while authoring
locally, finalize first, or write through a stage-free context. A context over a borrowed OVStage
stage (``make_remote_context(connection, simulation_id, stage_id, Backend.OVSTAGE)``) starts in the
simulation phase, so its writes reach the host from the first. Writes to the host go over the
context's own connection. Once this process's own part in the run has ended, no write is sent: it
fails with the failure that ended its part, or with ``PRECONDITION_FAILED`` once the simulation
closed, the process is leaving the run, or it saw the run end. A process that has not seen the
end, such as one with no participants that only waited for it (``context.simulation.wait()``),
still sends the write, and the host refuses it. Argument checks, such as reserved names and value
types, can fail first, and a stage-free write of untyped values may still read the host's schema
types.

A process can opt into direct host access with
``make_remote_context(connection, simulation_id, stage_free=True)``. Reads and writes on this
context go to the host, and ``is_a`` queries the host's prim type hierarchy. This lets
``Cube(context, "/Cube")`` wrap an existing remote cube when the host supports hierarchy
queries. A host that does not support the query returns ``NOT_SUPPORTED``. Use
``context.simulation`` for run control and participant views, and ``context.close()`` to close the
joined simulation. Operations requiring a local stage return ``NOT_SUPPORTED``. Stage-free mode
rejects ``sync`` inputs and does not support attaching native participants.
``is_simulating`` stays false because it describes the local stage phase.

Neither kind of client supports engine reads and writes on a host that runs Newton on a CUDA
device (see :ref:`isaacsim-physics-engines-newton-participant`).

Writes without an explicit type use the declaration shared by the selected prims when their host
schema information and the declaration are available. For example, the first write to
``primvars:displayColor`` on a cube creates a color array property. For properties without a
known declaration, the input must carry enough information to infer the type, or the property
must already exist with a compatible type. A write can broadcast one scalar or tuple row to
multiple prims. Array-valued properties require a row per prim. A packed pose, like any array
value, needs a row per prim: one row is not repeated for several prims, as a host's physics
repeats it in process.

Type checks operate on the prim paths the host exposes in WorldState. An explicitly named path
that the host omits from World State, such as an over, returns ``NOT_FOUND``. A malformed path
returns ``INVALID_ARGUMENT``.
Keep the scene structure and any values used in selection predicates stable during a type check,
which uses two host reads.

Once the joined simulation is closed, by ``close()`` or ``context.simulation.close()``, the context's
reads and writes fail with ``PRECONDITION_FAILED`` and the ``run_retired`` detail before they reach
the host; a call that a concurrent close overtakes may fail part way. Queries of the local stage
alone stay local. Untimed reads get the host's schema default when the host has no value.
Historical and timestamped reads return published data. Before the host's first start, a
timestamped read without a time reads the initial world and stamps it with time zero, as host code
does; a timestamped read of ``usd-path`` is refused with ``NOT_SUPPORTED``.

The protocol drops the unit component axis that a stage keeps for a one-component type, such as
``(prims, 1)`` for a ``double`` or ``(prims, n, 1)`` for a ``float[]``. A host's
``SimulationServer`` names the type of such values on its reply to an Isaac Sim client that opted
in, and the context restores the axis, so reads, timestamped reads and tables give host code's
shape. Values that keep no such axis on the host, such as engine data and ``uint64`` values
published without a type, keep their shape. Two residuals remain, both as before: a table column
without a shared declared type, such as an untyped ``uint64[]`` column, the dictionary ids of a
``string[]`` one, or one-component rows of prims that declare different types, arrives without the
unit axis; and a ``string`` arrives as its ``uint64`` dictionary id, except the string names Isaac's
schemas declare, which arrive as text named ``string`` or ``string_array``, as on the host.

A dense read of prims that store a declared string name as text beside a number fails with
``INVALID_ARGUMENT``: the server answers each type in its own result set, and the context cannot
gather them into one column. Writes of these names take ``uint64`` ids, as on the host. A
``uint64`` that a user authors under one of these names arrives in a ``packed_string`` result set,
an Isaac Sim exception to the protocol's typing of a (prim, attribute) pair.

Untyped numbers of rank three travel as the tuple array of their element type and last extent,
such as ``float2[]`` for joint limits of shape ``(prims, dofs, 2)``: ``float``, ``int`` and
``half`` with 2 to 4 components, and ``double`` with 2 to 4, 9 or 16. So a Jacobian or mass matrix
travels for a robot of 2 to 4 DOFs and not for a larger one. Other values the protocol cannot
carry are left out, or refused with ``NOT_SUPPORTED`` when read from the running engine: several
arrays for one value, such as the raw contact data that ``RigidContact.get_raw_contact_data()``
reads, values of rank four or more, and other widths, such as width one or link transforms of
seven numbers.

A predicate or type selection lists its prims, then reads them by path, so during a run the
selection and the values may come from different states. On an Isaac Sim host: HAS and
applied-schema predicates select prims by their current membership, also at an earlier time, so such
a selection can include prims that gained the attribute or schema later and miss prims that lost it,
were removed or were retyped since. List the paths for the exact prims at that time.

The host of a ``RemoteContext`` must be an Isaac Sim ``SimulationServer`` of the same release.
Other World State services, such as the reference services of omniverse-simulation, and earlier
releases are not supported.

Use ``write_batch()`` to submit several attribute edits as one input. Each entry contains the
paths, attribute name, and values that ``write()`` accepts. Geometry setters publish
the edited value and its derived bounds or surface faces together, as described in the
:ref:`client prims geometry setters <isaacsim-client-prims-geometry-setters>`. Dependent setters
are separate batches.

A ``RemoteContext`` has no participant identity, so its writes set no simulation time: a
``write()`` or ``write_batch()`` with a time fails with ``INVALID_ARGUMENT`` before anything is
sent, and a host's server refuses a request or update that carries a time the same way, as
omniverse-simulation's outside-in route does. A participant writes its own output through its view.

The client sends every write as given: the attribute name and the values. An Isaac Sim host's context takes it as it takes the same call from host code, so computed
fields, such as packed poses (``rigid-body:transforms``, ``articulation:root-transforms``), masses
(``rigid-body:masses``, ``rigid-body:densities``) and articulation properties, whole or ``:masked``,
get the host's outcome: a position-only pose keeps the other components, a masked articulation edit
keeps the cells it does not select, and an articulation property that the stage stores is written
to its joints' and links' attributes. Two edits of the same row and field at the same input position
return ``WRITE_CONFLICT`` on the second call. Advance the host between these edits.

An Isaac Sim server applies untimed writes through the host's context. When you can read a change
depends on whether the simulation has started.

Before the first start, a write normally updates the stage immediately. The host rejects the
entire write if only some selected prims have the attribute, or if any selected prim lacks the
engine data.

If none of the prims has the attribute, a write of any value kind becomes input at time zero,
except for engine data and names the stage converts, such as mass fields. You can read this input
only after the first step. A second write before then fails with ``WRITE_CONFLICT``.

Before the first start, the host checks each batch column as a single write. A batch of attributes
that none of the selected prims has becomes input at time zero. If only some prims have a column's
attribute, the batch fails with ``NOT_FOUND``. Other batches return the scalar-fallback detail.

After the first start, the host queues stage attributes for the next step. Physics applies engine
data commands, such as a new rigid-body velocity, before its next step. This also applies while
paused. Until that step, a read returns the old value.

If physics runs in another process, the host refuses engine data and batches that mix engine data
and stage attributes with ``FAILED_PRECONDITION``. If a batch returns the scalar-fallback detail,
you can write one column at a time. Physics can apply the columns at different steps.

Advance the host between a queued edit and an engine data write. Otherwise the queued edit can
override the write at the next step. A retry repeats the entire write. An error does not tell you
whether part of the write took effect. A write can still take effect after its deadline, even
after the participant's step write.

A column travels with a type name exactly when its writer gives one. The host writes a column
without one, a scalar or a scalar array per prim or text, untyped, as host code writes it, so an
untyped row of numbers or a string takes a stored matrix, tuple, role or token, through a joined
view as through either client. A type that the caller names travels named, also a structural one
such as ``double[]`` or ``string``, so during a run the host checks it against the stored type as
it checks host code's.

The protocol carries numbers of rank two at most without a type name. Untyped numbers of rank three
that either client writes travel as the array of tuples per prim that decodes to their shape and
dtype: ``float2[]`` for float32 ``(prims, n, 2)``, such as a masked articulation edit, ``int3[]``
for int32 ``(prims, n, 3)``, or ``matrix3d[]`` for float64 ``(prims, n, 9)``. Any other untyped
value of rank three or more is refused with ``INVALID_ARGUMENT`` before any write request is sent:
a tuple of one component, an empty column, a dtype without tuple types (``uint8``, ``bool``,
``int64``, ``uint32``, ``uint64``, and the 16-bit integers), widths that no tuple or matrix holds,
and rank four.

A joined view's writes, and a participant's outputs in a joined process, name no type for untyped
values: they refuse every untyped value of rank three or more with ``INVALID_ARGUMENT`` at the
write, and the run goes on. A name could differ from the stored type, as for a quaternion, a
``matrix2d`` or a one-component array, which share their layouts with tuples, and the host would
then refuse the step write, which ends the run. Flatten each prim's values to ``(prims, n * k)``,
which the host writes as host code's, for every typed attribute, quaternions included, or write
through a ``RemoteContext``.

Either client renames a value the host or the client refused with the stored type, as follows. A
type that a stage-free client names for untyped values from the prims' declaration, and that either
client names after a refusal from the type the host stores, is named only when it keeps their
shape: an array of values per prim whose last axis holds the type's components, such as
``(prims, n, 4)`` for ``quatf[]``, or square matrices; other values of rank three or more are
refused with ``INVALID_ARGUMENT``, since a type named per prim would flatten them. A companion, as
host code, names the declared type of one number per row whatever the values' rank.

``Prim.set_attribute_values`` retries with the stored type itself, through either client, only
on text and on numbers in the stored element dtype: like the clients' own retry, it never
converts numbers to another element type.

An untyped rank-three value that travels as its array
of tuples (above) creates its attribute on the host, where host code refuses a new attribute of
rank three; while the host pauses, this includes an engine field name on a host whose engine does
not hold it.

A masked write changes only selected values. For example, calling
``Articulation.set_dof_positions(..., dof_indices=...)`` writes
``articulation:dof-positions:masked``. The host rejects a masked engine field with
``INVALID_ARGUMENT`` when it would become input to the simulation in these cases.

* Before the first start
* While paused, if physics in the host process does not apply the write
* During a run, if the host process has no registered engine

Write the whole field in these cases unless physics computes it. To set the engine state
for ``articulation:dof-positions`` or ``articulation:dof-velocities``, write without a time
while physics is attached in the host process.

If the host registers the engine but physics runs in another process, both whole and
masked engine writes fail during a run with ``PRECONDITION_FAILED`` and the
``simulation_running`` detail. Write the whole field while the host is paused.

Some masked writes require a shape or type that the protocol cannot carry. The following
calls fail through a ``RemoteContext`` even if the host could apply the write locally.

* ``set_dof_limits``, ``set_dof_friction_properties``, or ``set_dof_drive_model_properties``
  with ``dof_indices`` or a missing component
* ``set_dof_drive_types`` with ``dof_indices``
* ``set_link_enabled_gravities`` with ``link_indices`` and Boolean flags
* Any setter that sends a mask with ``int64`` values

You also cannot read or write per-link tensors remotely if the protocol cannot represent
their shape and type exactly. Examples include ``float32`` link inertias of shape
``(prims, links, 9)``, link centers of mass of shape ``(prims, links, 7)``, and indexed or
component-masked per-link and tendon values. The same limits apply to omniverse-simulation.

The host validates the batch against the current stored values and checks again at publication.
If an earlier input creates a property with an incompatible type before the batch publishes,
publication fails and the batch stays unsealed. A native failure after storage starts stops
the run and requires reloading the stage before further publication.

Isaac Sim schedules a whole batch at the earliest unsealed input position, except where a host whose
server writes through its context files engine data for physics' next step, as described above.

A process that only uses run control or participant views can use ``context.simulation`` without
opening a local stage or enabling stage-free context access.

``make_remote_context(connection, simulation_id, stage_id, backend)`` builds the context over a stage
the caller opened and keeps owning, as ``make_local_context(stage_id, backend)`` does. In the
simulation phase, ``close`` closes the simulation, then this process's stage. In the authoring phase,
``close`` closes only the stage. A process using views can close ``context.simulation`` directly.
The context joins once. Nothing is sent until a
participant takes part or data is read or written, so the host need not be serving yet.

.. _isaacsim-context-remote-joined:

The joined simulation
=====================

The host decides who takes part. The joining process attaches the participants it runs with the
same arguments as the host attached them, which are checked against the host's binding when a
participant first takes part.

- A view bound with ``bind_view()`` steps as the participant of its identity over the host's run.
- A native participant, one implementing ``isaacsim::common::ovstage::IOrdinalParticipant`` such as
  a physics engine, runs at a fixed rate on a worker of the joining process against the context's
  OVStage stage, so it is attached after ``finalize``; the stage stays open while it runs. The host
  attaches it with an initialization activation, at which it publishes its initial state from that
  stage alone.

  The inputs it declares once with ``getNativeInputs()``, and the context's ``sync``
  inputs (C++ ``RemoteContextConfig::syncedInputs``), form the sync set. It is read from the host inside
  each later activation, at the activation's time, over the participant route
  (``RemoteExecutionEndpoint::readAttributesPresent()``), and written into that stage; it is read
  only during the native participant's activations, so a context without one syncs nothing. Inputs
  of one attribute merge, and attributes over the same set of prims, in any order, share one read,
  so each activation costs one read per such group. Prims the host lacks are skipped, and an
  attribute whose prims are all absent keeps its last local value. An attribute is not written again
  while the host gives the prims and values it last wrote and nothing else has written or removed
  them in that stage since, so unchanged inputs publish no change.

  One attribute name must hold one
  type across the merged inputs, or the participant fails with ``INVALID_ARGUMENT``. Above 1024
  prims, a host that cannot list the prims that hold an attribute fails a read in which some lack
  it, and the message names the limit. Above 1024 prims the host also lists those prims from its
  latest content, so a prim that gains the attribute after the activation's time can fail the
  participant as absent while the host runs ahead. An input with an empty attribute name, a name that contains
  ``*`` or starts with ``_`` or ``usd-``, or a path that is not an absolute prim path fails the
  participant.

  After the activation, every attribute value it wrote goes to the host with its step
  write; a participant that declares its outputs with ``getNativeOutputs()`` sends only those
  attributes, which the joining process then reads alone, and a declared name that is empty,
  contains ``*``, or starts with ``_`` or ``usd-`` fails it.

  The Physics participant declares no
  inputs, so the host's writes to its bodies reach a joined physics process only when ``sync``
  names them; do not sync attributes the participant writes itself. Removing an attribute it sends
  is not supported, and with declared outputs a removal of another attribute is not seen; prims it
  creates or removes are not created or removed on the host, removing a prim it declares as an
  input fails it when the host holds a value for it, and hidden attributes and runtime multi-array
  values are not sent. Nor are world matrices (``omni:fabric:worldMatrix``), even ones the
  participant writes itself: the host derives them from the local transforms it receives.

  A joined
  simulation runs at most one native participant. Each seal of the context's stage writes the
  :ref:`stage input record <isaacsim-usd-ovstage-api-cpp-stage-input-record>` from what the
  participant reports it wrote, as in the host's process, so renderers of that stage, such as a
  rendered sensor participant's, can tell which of their reads the writes since their last read can
  make incomplete. The inputs written from the host count as scene writes of that stage.
- A view participant, one implementing ``IViewParticipant`` such as a ``PythonParticipant``, runs on
  a worker of the joining process, with or without a stage: the simulation drives it over the
  participant route as the host binds its slot, which has no initialization activation, and any
  number may run. Its view reads the host's input of each activation, and what it writes goes to the
  host with the step write that ends the activation, as that activation's output. As in the host's
  process, the view carries stage input and output only and serves no engine data, apart from some
  body fields: use the process's own context for the engine (:ref:`isaacsim-simulation-view-data`).
  Unlike in the host's process:

  1. it reads over the network, one round trip to the host per read, which waits without the Python
     interpreter lock;
  2. it has no timed reads, which fail with ``NOT_SUPPORTED``;
  3. it reads explicit prim paths only: a filter query fails with ``NOT_SUPPORTED`` in ``read()``
     and ``read_attributes()``, and a prim named twice in ``read_attributes()`` fails with
     ``INVALID_ARGUMENT``;
  4. it cannot read ``usd-path``, clone prims, remove prims or use prim helpers that find prims
     through ``usd-path``, which fail with ``NOT_SUPPORTED``;
  5. the host checks its writes only with the step write that ends its activation, after the
     activation returned, so for a write the host refuses, the participant's part fails with the
     host's status and the host's run fails with the host's message; the view itself refuses at the
     call, as on the host, a repeated column, a write at another time, a write between output-rate
     points, and untyped values of rank three or more that are not tuple arrays;
  6. its activations' epoch is always 0;
  7. it has no data access in ``initialize()``, where reads and writes fail with
     ``PRECONDITION_FAILED``;
  8. ``on_published()`` follows each activation once the host accepted its output, which may precede
     the output's publication;
  9. calls of the process's own context inside its activations are calls from outside the run, not
     activation input or output, and before ``finalize()`` they reach the local stage;
  10. through its view it reads no renderer frame publications, which a ``RenderProductSource``
      reads; a camera sensor's outputs, which a ``SensorOutputSource`` reads, are attributes it
      reads like any other;
  11. once the host's run started, it takes part only in a host slot that never took part;
  12. it takes part until the joined simulation closes: a stage-free context's ``close()`` closes
      it, while closing a stage-backed context before ``finalize()`` closes only its stage and
      leaves the simulation open;
  13. the participants of one joined process initialize independently, with no order between them,
      so a dependency of one on another's initialization, as between a provider and its consumer, is
      not supported;
  14. a callback that fails with ``STOPPED`` ends its part as the end of the run, not as its
      failure: it reports a failure of its own with another code.

- ``wait()`` returns once the joining process's participants see the host's run end. After a
  failure, participants' calls return it, as in the host's process. Closing the simulation ends
  their part in it, and the host's run does not wait for them: it fails, as it does on ``stop()``
  unless the host accepts control. ``fail()`` reports their failure to the host. Both reach the
  host once a participant has passed its run barrier. A binding that differs from the host's ends
  both the same way. A participant's ``close()`` cannot close its own simulation.

Set ``accept_control`` on the host's ``SimulationServer`` to let a joining process control the
run, even without participants or a stage. The calls ``play()``, ``pause()``, ``step()``,
``step_to()``, ``run_until()``, ``stop()``, and C++ ``stepToAsync()`` use the progression
protocol's control route.

Before ``create()``, commands fail with ``PRECONDITION_FAILED``. If the host declines control,
commands return ``NOT_SUPPORTED``. In that case, a process without participants reports
``UNSPECIFIED`` for ``state`` and the host's time for ``current_time``. Its ``wait()`` fails with
``PRECONDITION_FAILED`` and ``wait_until_paused()`` times out.

A step reads the host's state before it sends the command. Another controller can start the run
between these operations. The protocol cannot start a run only if it is paused. If the host does
not accept the step command by the join deadline, the step fails with ``TIMEOUT``.

After a pause request, the host still reports a running simulation until all open activations
finish. Until then, ``step()`` and ``step_to()`` fail with ``PRECONDITION_FAILED``. A process
without participants can call ``wait_until_paused()`` before stepping. With participants, the
process's ``state`` follows its participants instead.

A remote ``play()`` can also remove the target time from a running simulation, as in the reference
implementation. A local ``play()`` rejects this call. You cannot suspend participants.

The ``stop()`` call asks the host to stop and waits for its reply. Destroying the simulation on a
native participant's worker calls ``stop()``, so it ends a controllable host's run normally. A
failure from the host includes its message but omits its status code.

In a process without participants, ``state`` and ``wait()`` follow the host until the joining
process fails, stops, or closes its simulation. They then report the local state and outcome, as
does a pending step or wait. Further commands fail locally with that failure or
``PRECONDITION_FAILED``. After close, the error includes ``run_retired``, and ``stop()`` and
``fail()`` have no effect.

.. literalinclude:: snippets/control.py
    :language: python
    :start-after: # [start-control]
    :end-before: # [end-control]
    :dedent: 4

A joining process that runs physics, where ``address`` is the host's address, such as
``"127.0.0.1:50051"``:

.. literalinclude:: snippets/join.py
    :language: python
    :start-after: # [start-join]
    :end-before: # [end-join]
    :dedent: 4

.. _isaacsim-context-remote-python:

Join from Python
================

The host attaches a participant of another process without a callback, and serves it with a
``SimulationServer`` whose binder decides its rate:

.. literalinclude:: snippets/join.py
    :language: python
    :start-after: # [start-host]
    :end-before: # [end-host]

The server reads through the host's context. Before the first start, while paused, and after the
run ends, an untimed read returns live values. These include schema defaults and poses and masses
that the host derives. A timed read returns World State for the requested step.

During a run, an untimed read returns the published state. For engine data such as velocities, the
host reads its engine if physics runs in the host's process. Otherwise the host returns
``simulation_running``. It also returns ``simulation_running`` if physics cannot find the selected
data. The host never derives missing engine data from the stage.

Joint limits of shape (N, D, 2) travel as ``float2[]``. Engine values that the protocol cannot
carry, such as raw contact data or link transforms, fail with ``NOT_SUPPORTED``.

The ``read_attributes`` call returns the host's table in one request. Its columns keep their
declared types and the host's row layout. During a run, the table time identifies the published
state. While paused, it gives the latest completed time, a lower bound because the host reads live
values.

For ``read_batch``, supply explicit, distinct paths and attribute names as required by ``IData``.
The client checks the selection and requests the table at the batch's time.

If the host allows the scalar fallback, the caller receives that refusal and can read each
attribute separately. For other ``NOT_SUPPORTED`` errors, the client reads each column at the
batch's time. The first column error fails the batch. This can happen with text, derived poses or
masses, unpublished engine data, or values the protocol cannot carry.

If a prim or value is missing, the host returns ``INVALID_ARGUMENT`` without details. The client
then uses a column read to identify the missing value and path. As with ``read``, a missing prim
appears as a missing value. Other errors fail the batch directly.

Specify a time to read every column from the same sealed state. Without a time, a remote batch can
span multiple states, an exception to the ``IData`` contract. While paused, the host reads columns
live, so a concurrent write can affect only some columns.

When the client reads columns separately during a held activation, each read sees the same step,
but another client can write between reads. During a free run, reads can span different steps. The
protocol cannot retrieve a single step's published state together with values the host derives.

A remote batch can return the results of individual reads even when a local batch would fail.
Examples include stage attributes before the first start or while paused, when a local batch
requests the scalar fallback. During a run, a remote batch can also return unpublished engine data
such as a simulated body's masses, which a local batch rejects with ``simulation_running``.

A batch that the host's table serves packs the rows of that table as the client reads it (its
``read_attributes``), so each column has those rows' layout with a leading path axis, which can
differ from what ``read`` gives: another exception to ``IData``'s contract. Those rows hold a value
per prim as one element, so a value that ``read`` gives without a component axis gains one: an
engine value per prim, such as ``rigid-body:disable-simulations``, reads ``(prims, 1)`` where
``read`` gives ``(prims,)``, and so does a ``uint64`` value, or a USD string as its dictionary id,
during a run or at a time. They hold an untyped array without the unit axis the host's rows have:
before the first start, or while paused without a time, an untyped ``uint64[]`` column, and the
dictionary ids of a ``string[]`` one, read ``(prims, elements)`` where ``read`` gives
``(prims, elements, 1)``. Columns of a declared type, such as an authored ``double`` or
``float[]``, keep ``read``'s layout, as do batches read column by column. Read such an attribute
with ``read`` where its layout matters.

A refusal keeps the context's details, such as ``simulation_running`` and ``unpublished``. Writes
go through the host's context too. A USD string, which the host's OVStage stage stores as
dictionary ids in the layout of ``uint64`` values, arrives as those ``uint64`` numbers, except the
string names Isaac's schemas declare, which arrive as text and which a batch refuses as text.

On an Isaac Sim host, the calls of a joining process through its context or
``RemoteSimulationData`` are outside calls, even inside the activation of one of its participants,
since the host cannot tell them from another client's. During a run, the context's reads without a
time serve the state the host last published, which includes the activation's input. A read at the
activation's time fails with ``OUT_OF_RANGE`` until the activation completes.

Reads of engine data
without a time give the host engine's state where physics runs in the host's process: during the
participant's activation, physics cannot step, so they read the engine's state at the participant's
position in the step. Otherwise they are left out or refused, with ``simulation_running`` without a
time and ``unpublished`` at a time.

A stage write becomes input to the run, and a write of engine
data is a command that physics applies before its next step where physics runs in the host's
process, as for any outside call: a participant before physics in the step has it applied at that
step, and a read in the same activation gives the value from before it.

A participant reads its
activation's input, and publishes its output, through the participant route: its view over a
``RemoteExecutionEndpoint``, or a native participant's synced inputs and step write.

The joining process authors the scene the host simulates, finalizes it, and runs its participant in
the joined simulation, as above. Its ``GrpcConnection`` of :ref:`isaacsim-transport-grpc` calls the
host's address, such as ``f"127.0.0.1:{listener.port}"`` for the host's ``GrpcListener``.

To keep attributes of the host's prims in the joining process's stage beyond what its native
participant declares, pass ``sync=[(paths, attribute), ...]`` to ``make_remote_context``: ``paths``
are absolute prim paths, and inside each activation of the process's native participant, before it
runs, the values of ``attribute`` at the activation's time are read from the host into that stage.
Prims the host lacks are skipped, and an invalid input raises ``StatusError`` with
``INVALID_ARGUMENT``. The inputs are read only during the native participant's activations, and one
attribute name must hold one type across them and the participant's declared inputs.

A process of views only skips authoring: it attaches its participants on ``context.simulation`` and
steps their views. The examples are :ref:`Physics in its own process
<isaacsim-libraries-example-simulation.remote_physics.python>` and :ref:`View physics that runs
in another process <isaacsim-libraries-example-viewer.remote_physics_viewer>`.

.. _isaacsim-context-remote-local-and-remote:

Local and remote consumer code
==============================

The same consumer code can read and write data and control a run through the host's ``LocalContext``
and its simulation in the host's process, or through a stage-free ``RemoteContext`` and its
``simulation`` in another process, against a host whose ``SimulationServer`` sets
``accept_control=True``. The
:ref:`remote control example <isaacsim-libraries-example-simulation.remote_control.python>` runs one
controller both ways and compares what it reports. These differences are known. The local and
remote parity tests of ``isaacsim.context.remote`` cover data reads and writes, but not every
difference below:

- Before the run's first start, a single write without a time authors the host's stage at once
  both ways, since the server writes it through the host's context: a stage write reads back at
  once. After the first start, both queue a stage write made while paused for the next step, and
  both file an engine write as a command that physics applies before its next step, so in both a
  read in the same turn returns the value from before the write.
- Creating ``primvars:displayColor`` with ``set_display_colors`` once the run has taken over the
  stage fails with ``INVALID_ARGUMENT`` in the host's process and succeeds joined.
- A host without ``accept_control`` refuses a joined controller's commands, and so does a host
  with an access token when the controller does not send that token.
- ``play()`` on a running run clears its target when joined and is refused in the host's process,
  which also accepts ``play()`` on a run that is still pausing.
- A joined simulation with participants of its own reports their state, not the host's.
- A joined ``step()`` or ``step_to()`` reads the host's state, then sends its command, so another
  controller can start the run in between. On a run that is still pausing it fails with
  ``PRECONDITION_FAILED`` when joined and is accepted in the host's process.
- Joined calls have per-request deadlines, 10 s per call and 1 s per poll by default.
- A joined ``run_until()`` on a running or pausing run moves its target and can return a later one.
- A joined ``current_time`` reads 0 once the host's run retired or cannot be read; the host's
  process keeps the last time.
- A joined ``stop()`` records its own completion, so ``wait()`` can return while the host still
  runs, or after a host failure it did not observe.
- Suspending and resuming participants and ``is_participant_suspended`` fail with
  ``NOT_SUPPORTED`` on a joined simulation.

A stage write that a joined client makes lands on the host's stage and follows the host's rule.
PhysX takes UsdPhysics attributes from the stage only when it attaches, so a write after the first
start, for example of a drive target, waits for the next run. Write the engine attribute to act
during a run, in radians for angles (see :ref:`stage edits after attach
<isaacsim-context-usd-writes-during-a-run>`).

.. _isaacsim-context-remote-participant:

Step a remote participant
=========================

A process can also step one participant of a served simulation without joining it. The host serves
its participants with a ``SimulationServer`` of :ref:`isaacsim-server-simulation`. It attaches each
remote participant as an application participant, then starts a server whose
``SimulationServerConfig`` names the simulation and binds participants on their first request. The
binder runs on a server thread; ``simulation.endpoint_binder(rate)`` binds each participant at the
rate the host chooses:

.. literalinclude:: snippets/remote_participant.py
    :language: python
    :start-after: # [start-serve]
    :end-before: # [end-serve]

The binder returns ``None`` for a participant it does not serve, and a ``StatusError`` it raises
keeps its code. Shutting the server down, or collecting it, closes the participants it serves.

In the participant's process, ``RemoteExecutionEndpoint.connect()`` makes the participant's endpoint
over a connection to the host, and ``SimulationView.create()`` from ``isaacsim.simulation`` a view over it. The view steps, reads
its activation's input and writes its output as an in-process view does:

.. literalinclude:: snippets/remote_participant.py
    :language: python
    :start-after: # [start-participant]
    :end-before: # [end-participant]
    :dedent: 4

A column written twice in one activation fails its ``write()`` with ``WRITE_CONFLICT``, as in
process, and the activation's other outputs are kept; its ``timestamp`` detail is the participant's
time. Outputs travel with the step write that ends their activation, so an output the host rejects
at the step write fails the next ``step()``, which keeps the activation open and discards its
outputs.
``endpoint.participant_failed()`` reports the participant's permanent failure, which fails the run.
Reads at other times, reads of ``usd-path`` and prim edits are not supported. The Python example is
:ref:`Multiprocess orchestration <isaacsim-libraries-example-simulation.multiprocess.python>`.

.. toctree::
    :maxdepth: 2

    api_cpp
