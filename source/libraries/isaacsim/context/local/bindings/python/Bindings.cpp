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
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/nanobind/InterfaceBindings.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/context/local/details/PublishSet.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/usd/ovstage/RunCommands.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/map.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>

#include <cstdint>
#include <map>
#include <string>
#include <utility>

namespace nb = nanobind;
namespace interfaces = isaacsim::common::interfaces;
namespace local = isaacsim::context::local;
namespace usd = isaacsim::context::usd;

NB_MODULE(_bindings, module)
{
    module.doc() = "Local context that authors through OpenUSD and simulates through OVStage and physics.";
    // isaacsim.common.exceptions registers the translator that raises StatusError in Python.
    nb::module_::import_("isaacsim.common.exceptions");
    // isaacsim.common.interfaces registers the IContext base class.
    nb::module_::import_("isaacsim.common.interfaces");
    // isaacsim.context.usd registers the Backend enum that make_local_context accepts.
    nb::module_::import_("isaacsim.context.usd");

    auto contextClass =
        nb::class_<local::LocalContext, interfaces::IContext>(
            module, "LocalContext",
            R"doc(Local context that authors a stage through OpenUSD and then simulates it through OVStage and physics.

Before ``finalize()``, every operation goes to an OpenUSD stage. ``finalize()`` exports the layer stack of that stage,
loads it into an OVStage stage and closes the OpenUSD stage, or detaches it if borrowed; references and payloads stay
composition arcs that OVStage resolves from their files, so they may target remote assets that OpenUSD cannot open, but
not anonymous layers or layers with unsaved changes. OVStage refuses a stage outside the
:ref:`simulation stage convention <isaacsim-libraries-conventions-stages>`, so ``finalize()`` raises INVALID_ARGUMENT
for it and the context stays in the authoring phase; correct the stage and call ``finalize()`` again.
Afterwards most operations go to the physics data context first, and to the OVStage stage if physics fails. A physics
failure with the ``physics_owned`` detail, as one of an attribute that physics serves or of a call made from an engine
callback of an active physics call, is raised without falling back to the stage.
Reading ``usd-prim-type``, ``is_a()``, and the relationship-target and property-metadata operations go to the stage
only.

Grouped reads and writes (``read_attributes``, ``read_batch``, ``write_batch``) go to physics only, except where a
simulation's published state or input serves them, described below. After ``finalize()`` and without an explicit time, a
batch uses the physics views when every column selects an explicit path list and physics serves its attribute at every
listed path; a column with an empty path list is left to physics. Otherwise, a ``read_attributes`` of stage attributes
only is composed from the stage, each column as ``read`` reads it, and is not atomic: a write while it is read can show
in some columns and not in others, though a table may reflect one state for all columns; prims that store an attribute
with different types are read one at a time, so each row, and a schema fallback among them, keeps its own type; the rows
are copies on the CPU, and a ``read_attributes`` without attributes lists the selected prims from the stage too. Its
``time`` is that of the latest state the simulation published. A column names the type its prims store unless physics
serves its rows in another type, and it holds numbers only: text and tokens raise NOT_SUPPORTED, as do the string names
Isaac's schemas declare, which read as text. Other USD strings, which OVStage population stores as dictionary ids in
the layout of ``uint64`` values, read as ``uint64`` numbers without a type name, as ``read`` and a table of the
published state give them. A read of several prims that the stage serves
untimed, or that the published state serves, refuses with ``INVALID_ARGUMENT`` and the ``attribute`` and
``incompatible_rows`` details when a prim's schemas declare the attribute with a fallback of a type that its row does
not have, as that fallback beside a value stored with another type can give, or when a prim's declaration cannot be
established. A prim that stores a type other than its declared one may be refused; read such prims separately. Before
finalize, an OpenUSD read stacks rows in the first row's type; read such prims separately. Prims whose schemas do not
declare the attribute are not compared with other prims' declarations. A filtered read's prims are checked by their
values: it fails with ``FAILED_PRECONDITION`` when its prims or their values change while they are checked; a change of
prims that keeps the same values is not detected. Schema fallbacks are no longer converted to one type. A table of the
published state refuses a column in which a present row does not have its prim's declared type, or in which the fallback
of a prim without a value has a type that the column's first present row, toward which it would be converted, cannot
hold. For example, ``[/X, /D]``, where ``/X`` stores an int and ``/D`` is a light that shows its float fallback,
refuses. A table of the stage reads such a column prim by prim. ``read_columns`` with columns of articulation data and
rows that physics serves are not checked. Declared types come from the schema registry at first use, where a failure to
register the bundled schemas escapes as an exception. A write that changes a prim's type or schemas while a read checks
it may go unnoticed. A table of the published state cannot tell a scalar from an array of one element, or a tuple from
an array of equal length, in a column without a type name, or in a column named after an array type when its first
present row is a one-element array, and can pass unnamed ``float2[]`` cells beside ``float3[]`` cells. Any other batch
raises NOT_SUPPORTED before any write; read or write those attributes one at a time. A failure of physics, such as
PRECONDITION_FAILED without a single active engine, is raised as it is.

Physics data calls of every context share the process's physics engine, which takes one call at a time: a call on
another thread waits for the active one without the GIL. While physics serves the context, a call from an engine
callback of the active call, which cannot wait for it, raises ``StatusError`` with UNAVAILABLE and skips the stage
fallback, unless the engine's catalogs rule the attribute out. While the engine simulates
another stage, physics refuses the call with PRECONDITION_FAILED: a single-attribute call then uses the context's stage,
as does a ``read_attributes`` of stage attributes only, and any other batch raises PRECONDITION_FAILED.

While a simulation exists over the OVStage stage, each read and write, except ``read`` and ``read_columns`` of the
progression values (``__sp:`` names) of ``/__sp``, synchronizes with it, without the interpreter lock: a call inside one
of its activations is counted, so the simulation's ``close()`` waits for it, and any other call waits for a publication
in progress, and for one, such as a physics step, that waits for the calls already in progress unless its thread already
holds the lease in another call, holds off the start of a run while nothing runs, and waits for the simulation's
``close()`` in progress. A participant's own ``close()`` cannot use the stage through the context. During a run, and
after ``pause()`` until ``wait_until_paused()`` returns, a call outside a participant serves the state the simulation
published to World State, with rigid-body poses stored or derived from transforms; reads of engine data, such as
velocities and mass properties, without a time and of listed prims, alone or as a group of engine data only, give the
engine's state after its last step, as CPU copies (a batch's on the engine's device), where a physics participant
attached to the stage in this process simulates it, and never overlap a physics step; engine data that physics does not
find, a group it does not read as one, and every other read of engine data, raise PRECONDITION_FAILED with the
``simulation_running`` detail, except a read that no state serves in its form (text or several arrays per prim in a
table, or a write-only masked field), which raises NOT_SUPPORTED as in every state, generated ``xform:``
attributes, and ``has`` queries on them, NOT_SUPPORTED, stage writes are input to the run's next step, writes of
structure INVALID_ARGUMENT, and ``write_batch`` of stored stage attributes is one input. Writes of engine data and world
poses, alone or as a batch of them, are commands that physics applies before its next step, in filing order, where a
physics participant attached to the stage in this process bound the run's writes, whatever engine is selected; a read
in the same turn gives the value from before the write. That holds while the run is paused or held too, and writes
pending when the run ends are dropped; once it ended, writes go to the engine directly. Otherwise, as when physics
joined the simulation from another process, they raise PRECONDITION_FAILED with the
``simulation_running`` detail, as does a batch of stage attributes and engine data, which writes nothing. A world pose
that physics declines, as of a transform that is no body, alone or in a batch with stage attributes, is instead input
to the run: a whole pose at the earliest open input position, planned over the latest published state, and a position
or orientation alone at the position after the completed state, which raises OUT_OF_RANGE once sealed; a batch with one
takes that position too.
A waiting physics step goes before new calls outside a participant, so callers that read or write engine data back to
back from several threads do not hold physics off.
Reads at an explicit time (``read``,
``read_columns``, ``read_batch``, ``read_attributes``, ``read_with_timestamps``), and ``read_with_timestamps`` without
one, serve the published state in every state, in a stage read's shape, with a derived rigid-body pose stamped with the
newest publication time of the transforms it derives from; engine data has no published value there and raises
NOT_SUPPORTED, except without a time during a run, PRECONDITION_FAILED as above; a time beyond the published state,
before the first start or older than a value's latest change raises OUT_OF_RANGE. HAS and applied-schema predicates
select prims by their current membership, also at an earlier time, so such a selection can include prims that gained the
attribute or schema later and miss prims that lost it, were removed or were retyped since. List the paths for the exact
prims at that time. A ``write`` or ``write_batch`` at an explicit time raises INVALID_ARGUMENT before anything is
applied, in every state and inside an activation too: a context's caller has no participant identity, so it sets no
simulation time. Write without a time, which the run takes at its next input, or write a participant's output through
its view. A masked articulation field that is not converted, such as ``articulation:dof-positions:masked``, is
write-only and raises INVALID_ARGUMENT wherever it would become run input; a read at a time of an articulation property
is not derived from its joint and link attributes, and raises, as engine data or as absent, unless the published state
stores a column of its name. A ``write_batch`` of one write is that write. Numbers that a write or ``write_batch``
hands to the run need one row per path, or raise INVALID_ARGUMENT. A batch, a world pose and a write before the first
start copy their values before the call waits, but after the interpreter lock is released; another write may read the
caller's array after it waits, so do not change an array from another thread while a write of it is in progress.
``read`` of ``/__sp`` returns the simulation's ``__sp:timeZeroOrdinal`` and ``__sp:roleCount`` in every state.
The run-state table of the isaacsim.context.local guide details what each state serves.

The caller initializes, steps and invalidates the physics manager with the OVStage stage, given by ``stage_id`` and
``stage_pointer`` after ``finalize()``. Invalidate it before ``close()`` or before releasing the context, which
closes the stage the manager uses, unless the stage is borrowed. After ``finalize()``, ``close()`` returns the context
to authoring, and ``save()`` and ``export_to_string()`` raise NOT_SUPPORTED, since OVStage stages cannot be saved.
Failures raise ``StatusError``.

Example:

.. code-block:: python

    >>> from isaacsim.context.local import LocalContext
    >>>
    >>> local_context = LocalContext()
    >>> local_context.create()
    >>> local_context.define_prim("/World/Body", "Cube")
    >>> local_context.finalize()
    >>> local_context.is_simulating
    True
    >>> local_context.read(["/World/Body"], "usd-prim-type")
    ['Cube']
    >>> local_context.close()
)doc")
            .def(nb::init<>(), "Construct the context, without a stage; call ``create()`` before authoring.")
            .def_prop_ro("is_simulating", &local::LocalContext::isSimulating,
                         "Whether finalize() has moved the context to OVStage; false again after close().")
            .def_prop_ro("stage_id", &local::LocalContext::getStageId,
                         R"doc(Identifier of the current stage, OpenUSD before ``finalize()`` and OVStage after, or -1.

It is valid until the next ``finalize()`` or ``close()``, or until the context is released; a borrowed stage is valid
while its owner keeps it open.)doc")
            .def_prop_ro(
                "stage_pointer",
                [](const local::LocalContext& self) { return reinterpret_cast<std::uintptr_t>(self.getStagePointer()); },
                R"doc(Address of the native object of the current stage, or 0 if no stage is created.

It addresses a UsdStage before ``finalize()`` and an ovstage instance after. It is valid until the next ``finalize()``
or ``close()``, or until the context is released; a borrowed stage is valid while its owner keeps it open.)doc");
    interfaces::bindings::bindDataOperations(contextClass);
    interfaces::bindings::bindPrimOperations(contextClass);
    interfaces::bindings::bindStageOperations(contextClass);

    module.def("make_local_context", nb::overload_cast<>(&local::makeLocalContext),
               R"doc(Construct a local context, without a stage.

Returns:
    The context.

Example:

.. code-block:: python

    >>> from isaacsim.context.local import make_local_context
    >>>
    >>> context = make_local_context()
    >>> context.is_simulating
    False
)doc");
    module.def(
        "make_local_context",
        [](int64_t stageId, usd::Backend backend) { return local::makeLocalContext(stageId, backend).getValue(); },
        nb::arg("stage_id"), nb::arg("backend"),
        R"doc(Construct a local context over an open stage that the caller keeps owning.

An OpenUSD stage starts the authoring phase, and ``finalize()`` loads it into an OVStage stage that the context owns.
An OVStage stage starts the simulation phase. The context never closes the borrowed stage: ``close()`` and releasing
the context detach it, and so does ``finalize()`` for an OpenUSD stage. Keep the stage open while the context uses it,
and invalidate a physics manager that uses a borrowed OVStage stage before closing that stage.

Args:
    stage_id: Identifier of an open stage of ``backend``, such as the ``stage_id`` of a ``UsdContext``.
    backend: USD runtime that opened the stage; identifiers are only unique within one backend.

Returns:
    The context.

Raises:
    StatusError: If no open stage of ``backend`` has the identifier (NOT_FOUND), or an OVStage stage is outside the
        :ref:`simulation stage convention <isaacsim-libraries-conventions-stages>` (INVALID_ARGUMENT).

Example:

.. code-block:: python

    >>> from isaacsim.context.local import make_local_context
    >>> from isaacsim.context.usd import Backend, make_usd_context
    >>>
    >>> owner = make_usd_context(Backend.OVSTAGE)
    >>> owner.create()
    >>> context = make_local_context(owner.stage_id, Backend.OVSTAGE)
    >>> context.is_simulating
    True
    >>> context.close()
)doc");
    // For tests and the hit-rate measurement; private, not public API.
    module.def(
        "_publish_set_statistics",
        [](int64_t stageId)
        {
            const auto set = local::details::findPublishSet(stageId);
            const auto statistics = set ? set->statistics() : local::details::PublishSet::Statistics{};
            return std::pair(statistics.hits, statistics.misses);
        },
        nb::arg("stage_id"),
        "Hits and misses of the stage's publish set, or zeros outside the simulation phase; for tests and the hit-rate "
        "measurement.");
    module.def(
        "run_command_statistics",
        [](int64_t stageId)
        {
            const auto journal = isaacsim::usd::ovstage::details::findRunCommands(stageId);
            const auto statistics =
                journal ? journal->statistics() : isaacsim::usd::ovstage::details::RunCommandsStatistics{};
            return std::map<std::string, uint64_t>{
                { "pending", statistics.pending },
                { "filed", statistics.filed },
                { "coalesced", statistics.coalesced },
                { "applied", statistics.applied },
                { "failed", statistics.failed },
                { "failed_possibly_partial", statistics.failedPossiblyPartial },
                { "dropped_at_run_end", statistics.droppedAtRunEnd },
                { "dropped_at_detach", statistics.droppedAtDetach },
            };
        },
        nb::arg("stage_id"),
        R"doc(Count the engine writes filed during the run of the simulation registered for a stage.

Physics applies the filed writes before its next step. The counters belong to one run: they are zeros before its first
start and once the simulation is closed, and a later run starts again from zeros. ``applied``, ``failed``,
``dropped_at_run_end`` and ``dropped_at_detach`` change only when physics takes the pending writes, or the run ends or
physics detaches, so their sum grows once a write filed before it has been settled.

Args:
    stage_id: Stage identifier.

Returns:
    Each counter by name. ``pending`` writes wait for physics; ``filed`` writes were accepted, coalesced ones
    included; ``coalesced`` writes superseded a pending one; ``applied`` writes physics applied; ``failed`` writes
    failed when applied, of which ``failed_possibly_partial`` batches the engine may have applied in part; and
    ``dropped_at_run_end`` and ``dropped_at_detach`` writes were pending when the run ended or physics detached.

Example:

.. code-block:: python

    >>> from isaacsim.context.local import run_command_statistics
    >>> run_command_statistics(context.stage_id)["pending"]
    0
)doc");
    module.def(
        "_set_publish_hits_enabled",
        [](int64_t stageId, bool enabled)
        {
            if (const auto set = local::details::findPublishSet(stageId))
            {
                set->setHitsEnabled(enabled);
            }
        },
        nb::arg("stage_id"), nb::arg("enabled"),
        "While not enabled, every read of the stage's publish set is the engine's read; for tests and the hit-rate "
        "measurement.");
}
