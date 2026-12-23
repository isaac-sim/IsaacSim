..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

.. _isaacsim-common-ovstage-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Run a native participant
========================

Implement ``IOrdinalParticipant`` alongside ``isaacsim::common::interfaces::IParticipant``.
The host calls ``initializeNative()`` before simulation time zero and ``executeNative()`` for
subsequent activations. The borrowed ``NativeStage::stage`` pointer must remain valid for the
participant's lifetime.

During either call, the participant has exclusive stage access. Read the supplied input ordinal
and write only at the supplied output ordinal. The host seals output after the call returns;
participants must neither advance the write floor nor issue USD population or USD-time changes.
Calling the owning simulation's data access from these callbacks waits for exclusive access to
end and can deadlock.

``NativeActivation`` also supplies elapsed time, the participant timeline epoch and whether a
producer publication triggered the activation. A participant that supports producer-driven
scheduling overrides ``supportsReactiveActivation()``. Its support must remain stable for its
lifetime; a reactive participant's host does not query its cadence.

A participant that can publish less often than it activates overrides ``supportsOutputRate()``.
When it is attached with an output rate, ``NativeActivation::publishesOutput`` is false on the
activations between scheduled outputs. On those the participant must write nothing and return
false from ``executeNative()``; a host fails a participant that returns true.

A participant overrides ``lastOutputWrites()`` to report, after each output, what that output
wrote as a ``NativeOutputWrites`` value. Without an override, every output counts as
``eExistingValues``: values of attributes that its prims already held. A participant whose output
may add or remove prims, give a prim an attribute's first value, or change a prim's type, applied
schemas or parent must report ``eStructure``. Values of attributes whose names
``isNonSceneStoredName()`` recognizes, such as rendered frames and sensor outputs, never require
it. ``eNone`` reports an output that wrote nothing, and ``eWorldStateOnly`` one that wrote only
through the stage's ``WorldState``. A participant whose outputs are transform journal publications
reports ``eContinuedTransformJournal`` for an output that wrote only the journal, the transforms of
the prims it lists and the world matrices derived from them, and listed the same prims as the
output before it, which was such a publication too. The host's stage input record lets a renderer
read just those transforms when nothing changed structure since its previous read and every write
in its input window is such an output of the run's journal producer, written with range history,
that the host recorded as a continued journal. The host records it as recreated values instead
when a removal lies in the producer's presence window, described below.

The host asks for the report after each ``executeNative()`` on an activation with
``NativeActivation::publishesOutput`` that does not fail, whether it returned true or false: an
activation that returns false may still have written, and only ``eNone`` or ``eWorldStateOnly``
says it made no native write that a renderer reads. It does not ask after ``initializeNative()``,
after a failure, or for an activation that does not publish: it treats every initialization output
and every failed activation as writing structure, and an activation that does not publish as
writing nothing. A host also treats an output that reports ``eExistingValues`` or
``eContinuedTransformJournal`` as one that may create prims again, which changes structure but
removes nothing, when a write since the participant's previous output that wrote scene input may
have removed a prim, which includes the input windows of activations that published nothing or
reported ``eNone`` or ``eWorldStateOnly``. It counts a continued journal as such only for an output
for which ``executeNative()`` returned true. An output
that writes values without range history is also reported through
``lastOutputWroteWithoutRangeHistory()``, whatever ``lastOutputWrites()`` says.

A participant that writes through OVStage population updates, such as
``ovstage_population_apply_usd_time()``, overrides ``lastOutputWroteWithoutRangeHistory()`` to
report each output that made one: OVStage may keep no range history for the values they write. A
renderer reads the changes of an input window from range history only when the window holds no
such output, no native participant initialization and no write that changes structure; otherwise
its host's stage input record tells it to reread the complete stage.

A host records these reports in the stage input record at each seal
(``isaacsim::usd::ovstage::WorldState::recordStageInputs()``). Writer contract: during a run on an
opted-in stage every stage write goes through Isaac (WorldState, application publications, or
native participants inside activations that report their writes); raw native writes, scoped floor
advances, non-default admission policies and selective history on that stage are unsupported and
may yield stale images.

Declare remote inputs and outputs
=================================

``getNativeInputs()`` declares attributes read from other participants. A host on a remote stage
copy brings those inputs into the copy before execution. Each declaration lists absolute prim
paths and one attribute name. A declaration may name no prims; a concrete context input may not.
Attribute names must be nonempty, contain no ``*``, and start with neither ``_`` nor ``usd-``.
Use ``checkNativeInput()`` and ``checkNativeAttributeName()`` to check these rules. For example:

.. code-block:: cpp

   #include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>

   auto checked = isaacsim::common::ovstage::checkNativeInput(
       {{"/World/Body"}, "omni:xform"}, true);
   if (!checked)
   {
       // Report checked.getError() at the owning boundary.
   }

``getNativeOutputs()`` names every output attribute a remote host should return to the
simulation. Omitting a name from an explicit list omits that attribute from remote publication.
Without a list, the host reads every changed attribute. Hosts using the simulation's own stage
ignore input and output transfer declarations.

Read transform journals
=======================

Transform journals are optional acceleration data stored at ``g_kTransformJournalPrimPath``
under ``g_kTransformJournalAttribute``. Authoritative transforms remain in the stage.
A payload consists of ``TransformJournalHeader`` followed by ``entryCount``
``TransformJournalEntry`` records; entries contain a prim-path token and a row-major 4-by-4
world matrix.

Before using entries, validate payload length, magic, version, producer generation and ordinal
continuity. The header's ``baseOrdinal`` identifies the ordinal before the first uninterrupted
publication in the chain (``WorldState`` of ``isaacsim.usd.ovstage`` also keeps a chain's journals to
the same prims; other producers may not). Producers seal the journal at the same
ordinal as their transforms. A journal may list only some of the transforms written at its ordinal:
read the others from the stage, and never take a journal as every transform of its ordinal.
If validation fails, fall back to ordinary OVStage reads. Native SDK adapter headers are private
build support and are not part of the installed common API.

Recognize stage input names
===========================

``StageInputWatermarks.hpp`` names the prim, ``g_kStageInputWatermarksPrimPath``, and the
attribute, ``g_kStageInputWatermarksAttribute``, reserved for a stage's input watermark record.
``isNonSceneStoredName()`` recognizes stored attribute names that hold rendering, sensing and
physics outputs rather than scene input: rendered frames, sensor frames and outputs, viewport pick
requests and results, and the body velocities and articulation state that physics publishes during
a run.
