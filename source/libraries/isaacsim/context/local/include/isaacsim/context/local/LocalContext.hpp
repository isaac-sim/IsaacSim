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

#pragma once

#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/IStage.hpp>
#include <isaacsim/common/interfaces/details/IRunBoundData.hpp>
#include <isaacsim/context/local/Export.h>
#include <isaacsim/context/usd/Backend.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace local
{

namespace interfaces = isaacsim::common::interfaces;

/// @cond INTERNAL
namespace details
{
/** @brief Test seam of LocalContext's table reads, defined only by the library's tests. */
struct StageTableAccess;
/** @brief Test seam of LocalContext's memo of published structure reads, defined only by the library's tests. */
struct StructureMemoAccess;
} // namespace details
/// @endcond

/**
 * @class LocalContext
 * @brief Local context that authors a stage through OpenUSD and then simulates it through OVStage and physics.
 * @details The context has two phases, separated by finalize():
 * - Authoring: every operation goes to an OpenUSD stage, without fallback.
 * - Simulation: finalize() exports the layer stack of the OpenUSD stage, loads it into an OVStage stage and closes the
 *   OpenUSD stage, or detaches it if borrowed. References and payloads stay composition arcs that OVStage resolves, so
 *   they may target remote assets that OpenUSD cannot open. OVStage reads them from their files, so they must not
 *   target anonymous layers or layers with unsaved changes, which OVStage cannot see. OVStage refuses a stage outside
 *   the simulation stage convention (isaacsim::usd::ovstage::checkSimulationStage()), and the context then stays in
 *   the authoring phase. Afterwards most operations go to the physics data context first, and to the OVStage stage if
 *   physics fails. A physics failure that carries the `physics_owned` status detail, as one of an attribute that
 *   physics serves or of a call made from an engine callback of an active physics call, is returned without falling
 *   back to the stage. Otherwise the OVStage result is returned, unless both fail and physics failed with an error
 *   other than an absence (interfaces::details::isAbsent), StatusCode::eNotFound, StatusCode::eNotSupported or
 *   StatusCode::ePreconditionFailed, which is then returned instead. Physics fails with StatusCode::ePreconditionFailed
 *   for every attribute when no single engine is active, or while the engine is attached to another stage than the
 *   context's OVStage stage, so that failure is returned only when the OVStage stage, and the schema fallbacks of a
 *   read, report the attribute or operation as missing as well; a read that the stage reports absent stays absent, with
 *   the physics failure appended to its message and kept in its "physics_precondition" detail. Reading "usd-prim-type",
 *   isA(), and the relationship-target and property-metadata operations go to the OVStage stage only, without physics.
 *   OVStage keeps only the authored attributes of some prims, so a read without a time that finds no value of an
 *   attribute returns its schema fallback for the prims that lack it, as OpenUSD does, and so does a read of the state
 *   a simulation published, also at an explicit time and in readWithTimestamps(), which reports a fallback at time
 *   zero, as a value published before time zero is. A numeric fallback has the shape and element type of a stored value
 *   of its type in the same read or table, such as `(prims, elements, 1)` for a `float[]`, so it stacks with stored
 *   values of the same shape; a missing prim, or an attribute without a fallback, still fails as absent, with
 *   StatusCode::eInvalidArgument and the absence detail. A write of such an attribute first creates it, with its
 *   declared type, on the prims that lack it, and removes it again if the write still fails. The context's other
 *   operations on the OVStage stage wait meanwhile; another context or participant that changes the same stage
 *   meanwhile can make the removal fail, which leaves the attribute without a value. While a simulation
 *   (isaacsim::simulation::Simulation) runs over the OVStage stage, attribute writes that reach the stage are input to
 *   that run (isaacsim::usd::ovstage::IRunAccess::writeInput()), readable after its next step, and may wait for a
 *   publication in progress, as isaacsim::context::usd::UsdContext::write() describes; structure operations such as
 *   definePrim() or createPrimAttribute() fail with StatusCode::eNotSupported. The run creates an attribute it lacks
 *   from the values it is written, with no removal if a later write fails, so an untyped write, single or in a batch,
 *   names the type the prims' schemas declare when the values can hold it: text, one number per
 *   row, or several numbers per row with one row per prim, each holding one value of the type, or a whole number of
 *   them for an array type, in a shape the type keeps, such as `vector3f` for a velocity of shape (prims, 3).
 *   Floating-point numbers are converted to it; integers for a floating-point type are not named. A batch names a
 *   column of several numbers per row only where no prim stores the attribute with another type. Refused that way, as a
 *   prim stores the attribute with another type, the values are written as given, so a prim that lacks the attribute
 *   gets the type the run infers from them, such as a string for text where the schema declares a token. A batch in
 *   which a prim stores a text or one-number column's attribute with another type than its schema declares is written
 *   as given as a whole, so its columns of several numbers per row are not named either.
 *
 * While a simulation exists over the OVStage stage (isaacsim::usd::ovstage::lookupRunAccess()), each data call (read(),
 * readColumns(), readAttributes(), readBatch(), readWithTimestamps(), write(), writeBatch()) synchronizes with it
 * before it uses the engine, the stage or the published state, in every state of the run, except read() and
 * readColumns() of its progression values, described below. A call on a thread inside one of the simulation's
 * activations is counted (isaacsim::usd::ovstage::IRunAccess::enterActivation()), so the simulation's close() waits for
 * it. Any other call takes the simulation's lease (isaacsim::usd::ovstage::IRunAccess::acquire()): it waits for a
 * publication in progress, and for one, such as a physics step, that waits for the calls already in progress unless its
 * thread already holds the lease in another call, holds off the start of a run while nothing runs,
 * and waits for a close() of the simulation in progress, after which it uses the stage directly once the simulation has
 * released it, or fails with StatusCode::ePreconditionFailed if a native participant failed to close. A participant's
 * own close() cannot use the stage through the context: its calls fail with StatusCode::ePreconditionFailed. The waits
 * release a Python caller's interpreter lock. A call made inside another on the same thread reuses the outer call's
 * lease. The stage of a participant that joined a simulation hosted in another process is used as without a simulation.
 * Under a call scope of the calling thread (`isaacsim::common::exceptions::details::enterCallScope()`), such as a
 * server's call for a client, the waits for the lease end at the scope's deadline (StatusCode::eTimeout) or once its
 * caller gave up (StatusCode::eCancelled), and such a call is not routed again. A scope whose target names this context
 * (its isaacsim::common::exceptions::details::CallTarget::provider) and expects a run (servedRun()) over a stage
 * refuses the call with StatusCode::ePreconditionFailed and the `run_retired` detail
 * (interfaces::details::g_kRunRetiredDetail) before any lease once the context no longer uses that stage, as after
 * close() and another finalize(), or once that run no longer serves it; after a refused lease if the run retired
 * meanwhile; and after a granted lease, which it releases, if either happened while the lease was taken. Such a call is
 * never routed to another simulation or to a stage directly, and nothing of it was applied. A call routed under a scope
 * whose target names this context, or one without a target, is admitted
 * (`isaacsim::common::exceptions::details::admitCallScope()`), so the calls nested in it are not bounded; a scope whose
 * target names another provider keeps its budget, and its target is left to that provider.
 *
 * What a data call over a simulation's stage serves depends on the state of the run, as the run-state table of the
 * isaacsim.context.local guide (label `isaacsim-context-local-run-states`) details. Inside an activation, and outside
 * one while nothing runs (before the first start, paused, or ended until close()), a call without a time uses the
 * engine and the stage directly: rigid-body poses (`rigid-body:transforms`) come from the engine or are derived from
 * the stage's transforms, and a pose written without a time goes to the engine or the stage. Before the first start a
 * write without a time authors the stage at once, as with no simulation, except that, decided on the whole selection
 * whatever the kind or type of the values, an attribute that no selected prim declares or holds, and that is not
 * engine data, is the run's input at time zero instead of being refused or created, and one that only some of them
 * have, or engine data (physics::PhysicsContext::classifyField(), or a masked field) that not all of them have, is
 * refused whole as a missing attribute is without a simulation, so the stage never creates it. A name the stage
 * converts into the attributes it stores (usd::details::isConvertedForRun()), such as a mass field or a masked
 * articulation field, is written as without a simulation, except that where not every selected prim has it, values
 * other than numbers are refused as a missing attribute. Engine data is written without the type name its values give.
 * A server's writes take this route too. After a stop that came before any start, a write is
 * taken as after any stop. A packed pose that the published state stores, as a native publisher of poses stores one, is
 * read through the context only where the published state is served: during a run, at an explicit time, and by
 * readWithTimestamps(). It is written only as the run's input, as a world pose that no engine takes is. While a run is
 * in progress, also while it is pausing, until the pause settles (isaacsim::simulation::Simulation::waitUntilPaused()),
 * a call outside an activation serves the published state instead: the latest state the simulation published to World
 * State (isaacsim::usd::ovstage::readPublished()), which can be a step behind the live stage, in the shape a stage read
 * returns. It serves stage attributes, with the schema fallbacks of unauthored ones, structure (`usd-` attributes), and
 * rigid-body poses (`rigid-body:transforms`): a packed pose that the published state stores, otherwise derived from the
 * published transforms. A read of engine data without a time and of listed prims, alone or as a group of engine data
 * only (readBatch(), readAttributes()), gives the engine's state after its last step, with the engine writes applied
 * since, where a physics participant attached to the stage in this process simulates it
 * (isaacsim::physics::manager::details::simulatesInProcess()): the call holds the run's lease, so the read never
 * overlaps a physics step, and the values are copies on the CPU that the caller owns (a batch's on the engine's
 * device), read under one engine access per call; a table reports the engine's data time. Engine data that physics does
 * not find for the selection, and a group physics does not read as one, fail with StatusCode::ePreconditionFailed and
 * the `simulation_running` detail (interfaces::details::g_kSimulationRunningDetail); nothing is read from the stage
 * instead. A read that no state serves in its form (text or several arrays per prim in a table, or a write-only
 * masked field) fails with StatusCode::eNotSupported, as in every state. In a group, the first column refused
 * decides the refusal, and where the engine does not identify its rows by prim path, that refusal comes first.
 * Articulation topology the engine does not publish is refused as any group physics does not serve, and a single
 * read of it fails with StatusCode::eNotSupported while physics simulates the articulation. Elsewhere, and for
 * engine data at a time, with publication times, selected by a query, or in a group with stage attributes, it fails
 * as the published state refuses it: with the `simulation_running` detail during a run. Reads that split a group
 * into single reads get separate engine states. A read of physics output names
 * (common::interfaces::details::isPhysicsOutputName(): body velocities and an articulation's joint state) of
 * distinct prims takes, where physics published them and they are still the engine's state, the rows physics
 * published, which hold the same values, shape, element type and data time as the engine's read
 * (details::PublishSet); a read the engine serves adds its selection to what physics publishes after each step until
 * 600 publications pass without a read of it, or the context closes. Published body velocities are in the world
 * frame, linear in stage units per second and angular in degrees per second, as the engine's read gives them; after
 * the run a body's authored velocity holds the last such world-frame value physics wrote. Engine changes outside
 * entity views and participants' steps, such as through the engine's own API, are not tracked, and engine changes
 * are tracked per process, so a run's engine change makes every stage's rows stale. Participant and view writes of
 * an output name, and writes from before physics started, are stage values until physics' next output; they are
 * never served as engine state. A write of engine data, or of a world pose
 * (`rigid-body:transforms`, `articulation:root-transforms`), which the running engine does not take from the stage,
 * is a command that physics applies before its next step, where a physics participant attached to the stage in this
 * process bound the run's engine writes when it attached: the call checks the write and prepares it for the engine
 * that participant steps, whatever engine the process selects, and files it; physics applies the filed writes in
 * filing order before each step. This holds from the run's start to its end, also while the run is paused or held in
 * an activation and while physics is suspended, so a read in the same turn, or in the same activation, reads the
 * engine's value from before the write, and the step after it reads the written value. How pending writes combine,
 * and how a write that fails when physics applies it, or is still pending when the run ends or physics detaches, is
 * counted, is described in the isaacsim.context.local guide; once the run has ended, a write goes to the engine
 * directly. A waiting physics step goes before new calls outside a participant
 * (isaacsim::usd::ovstage::IRunAccess::acquire()), so callers that read or write engine data back to back from several
 * threads do not hold physics off. Without such a participant, as when physics joined the simulation from another
 * process, before physics attached during the first start, after physics left the run, or where physics could not bind
 * the run's writes (an engine execution that reports no simulation), the write fails with
 * StatusCode::ePreconditionFailed and the `simulation_running` detail, and so does a write of prims that physics does
 * not simulate, such as `velocities` on points, which the stage does not take during a run either; other failures of
 * physics are returned as they are. A world pose written alone that the engine would decline so, as one of a transform
 * that is no body, or with no such participant, is instead input to the run: a whole pose at the run's earliest open
 * input position, planned over the latest published state at the call, also while a step is in progress, and a position
 * or orientation alone at the position after the completed state, planned over that state as the run's input of a pose
 * is (below), which fails with StatusCode::eOutOfRange once the run sealed it. It changes the stage's transforms
 * (`omni:xform`, or the packed pose the published state stores), not the engine. Each such pose is planned over the
 * published state at the call on its own, so a child's pose written after its parent's, before the run took the
 * parent's, is placed under the parent's published transform. A stage write the run takes later can override such a
 * write. Reads of the engine's state outside a participant assume that the selected engine is the one the run
 * schedules, and one physics run per engine that reports no stage in the process; switching engines during a run is not
 * supported for reads. Engine writes are prepared and applied for the engine physics bound. Engine data is a rigid-body
 * schema field, such as `physics:velocity`, by name for every engine, also one an engine serves from the stage, such as
 * Newton's `physics:rigidBodyEnabled`, the articulation topology that engines do not publish, the entity types the
 * engines resolve (`physics-entity-types`), a scoped name that an engine's catalog lists
 * (`rigid-body:`, `articulation:`, ...), and an unscoped name that a catalog lists, such as `velocities`, on a prim
 * that is an entity whose catalog lists it, by its applied schemas and the schema rules of the same engine, an
 * articulation being its root prim, not a parent of one, or that neither declares nor holds it; on other prims, such as
 * points, the same name is a stage attribute. A name that only an engine's factory registered without a catalog may
 * expose is decided the same way: engine data on a prim that neither declares nor holds it. The catalogs and rules are
 * those of the engines whose physics participants are attached to the stage in this process, whatever engine
 * isaacsim::physics::manager::PhysicsManager::switchPhysicsEngine() selects for the process; without such a
 * participant, those of the active engine, or of every registered engine. Without any engine registered in this
 * process, as when physics joined a simulation from another process, only the names that are engine data by name are:
 * the schema fields, the topology and the entity types. The transform attributes that a USD context generates
 * (`xform:local:` and `xform:world:` names) fail with StatusCode::eNotSupported where the published state is served,
 * and so does a query with a `has` predicate that the stage resolves itself
 * (isaacsim::context::usd::details::isConvertedForRun()), such as `has("xform:local:translation")`, which selects every
 * Xformable prim; select those prims by path. Stage writes are input to the run's next step, and writes of structure
 * fail with StatusCode::eInvalidArgument. writeBatch() hands stored stage attributes to the run as one input, all or
 * none, with the types their schemas declare named as write() names them; when the run refuses those, all as given, as
 * write() retries a single column; a prim that lacks the attribute then gets the type the run infers from the values,
 * such as a string for text where the schema declares a token. Text has one entry per path, or one string for every
 * path, as in write(). A batch of engine data and poses alone, including mass properties and the articulation
 * attributes an engine's catalog lists, is filed as one command, which physics applies as one write before its next
 * step, where a physics participant here bound the run's writes, as for write(); one whose columns physics does not
 * serve at every listed path
 * is refused with the `simulation_running` detail and without the scalar-fallback detail, since its columns written one
 * at a time could be applied at different steps, and one whose setters cannot commit together fails with
 * StatusCode::eNotSupported, as while nothing runs, with nothing applied. A batch of stage attributes and engine data
 * is refused with the `simulation_running` detail, and nothing of it is applied, as the stage takes its columns as
 * input to the run and physics its engine columns as a command. Where no physics participant here simulates the stage,
 * a world pose in a batch is run input as when written alone: one input of the batch, all or none, each pose planned
 * over the published state, at the earliest open input position, or at the position after the completed state when a
 * pose holds a position or orientation alone, which fails with StatusCode::eOutOfRange once the run sealed it; a batch
 * that poses a prim while another column changes its transform or an ancestor's fails with
 * StatusCode::eInvalidArgument. A structure column refuses the batch with StatusCode::eInvalidArgument, an engine-data
 * column other than a world pose where no physics participant here simulates the stage with the `simulation_running`
 * detail, a generated transform column with StatusCode::eNotSupported, and a column that a single write converts, such
 * as an articulation attribute's shape, or arrays of different lengths, with StatusCode::eNotSupported and the
 * scalar-fallback detail, except a masked articulation field, which the run refuses with StatusCode::eInvalidArgument,
 * as its single write; an articulation property, whole or masked, that no engine's catalog lists is converted into the
 * joint and link attributes it changes, as write() converts it
 * (isaacsim::context::usd::details::convertArticulationWrite()), and a prim that is no articulation fails with
 * StatusCode::eInvalidArgument. The context checks the columns in order, so the first column it refuses decides the
 * failure; the run then checks the values of the whole batch, such as their types, as it checks a single write's.
 * Numbers handed to the run, in a batch or a world pose it takes as input, have one row per path: the run would repeat
 * a single row for every path, so another row count fails with StatusCode::eInvalidArgument, as in write().
 *
 * Over a simulation's stage, a read at an explicit time (read(), readColumns(), readBatch(), readAttributes(),
 * readWithTimestamps()) serves the published state at that time in every state, except a prim's children
 * (`usd-children`), which World State reports from its latest hierarchy, through the time mapping the simulation
 * records, under the lease or inside the activation as above. readWithTimestamps() serves the published state without a
 * time too, in every state, and returns the time each value was published. Engine data has no published value or
 * publication time, so these reads of it fail with StatusCode::eNotSupported and the `unpublished` status detail, set
 * to true, as do the generated transforms wherever the published state is served, except a read of engine data without
 * a time during a run, which fails as above. A name whose ownership depends on the selected prims, such as
 * `velocities`, is classified at the requested time, so a time the published state cannot serve fails with
 * StatusCode::eOutOfRange before ownership is decided; a name that the name alone classifies, such as
 * `physics:velocity` or a scoped catalog name, fails with StatusCode::eNotSupported at any time. HAS and applied-schema
 * predicates select prims by their current membership, also at an earlier time, so such a selection can include prims
 * that gained the attribute or schema later and miss prims that lost it, were removed or were retyped since. List the
 * paths for the exact prims at that time. A prim that matches only now is classified
 * with the selection. World State stores an empty type for a typeless prim of a stage populated from USD or defined
 * with definePrim(); an explicit read of `usd-path` or `usd-prim-type` of a prim it stores no type for fails as absent,
 * where the stage returns the path and an empty type. While a physics
 * participant attached to the stage in this process publishes no transforms
 * (isaacsim::physics::manager::PhysicsConfig::publishTransforms off), rigid-body poses are engine data too.
 * readAttributes() refuses rigid-body poses with StatusCode::eNotSupported, so they are read on their own. World State
 * keeps only the latest value of each attribute, so a time beyond the published state, before the simulation's first
 * start, or older than a value's latest change fails with StatusCode::eOutOfRange; a native participant's own call
 * fails with StatusCode::ePreconditionFailed. A write or writeBatch() at an explicit time fails with
 * StatusCode::eInvalidArgument in every state, with or without a simulation, before anything is read, waited for or
 * applied: a caller of the context has no participant identity, so it sets no simulation time, as
 * omniverse-simulation's outside-in endpoint refuses a caller's time (interfaces::details::makeTimedWriteRefusal()),
 * also inside an activation. A participant writes its own output at its activation's time through its view. The run
 * takes a name it is handed as input as given, without converting it, except an articulation property, whole or masked,
 * other than the derived `inv-masses`, which a batch converts into the joint and link attributes it changes, as a
 * single write converts it, without applying schemas, which a run's input cannot, failing with
 * StatusCode::eInvalidArgument for a prim that is no articulation, and another masked articulation field
 * (common::interfaces::details::isMaskedArticulationField()), such as `articulation:dof-positions:masked`, which is
 * write-only, so the run's input refuses it with StatusCode::eInvalidArgument wherever it would become run input. A
 * read at a time of the property is not derived from those attributes: unless the published state stores a column of
 * the property's own name, which the converted write leaves as it is, it fails as engine data where an engine's catalog
 * lists the property, and as absent otherwise. A resolved property, such as an armature or a maximum velocity, chooses
 * the attributes it rewrites from the stage's opinions when it is written, so a per-axis or legacy opinion queued
 * earlier and not yet taken is not seen, and can still override it. From the start that initializes an engine that
 * computes them, such as PhysX, in this process until that engine closes, a body velocity (`physics:velocity`,
 * `physics:angularVelocity`) or an articulation's joint state (`articulation:dof-positions`, `dof-velocities`,
 * `dof-projected-joint-forces`, `root-velocities`) that would become the run's input, as a UsdContext write's does, is
 * refused with StatusCode::ePreconditionFailed, as a batch that holds one is: physics computes them. Written through
 * this context, they set the engine's state and are taken on prims physics simulates. Writes taken before physics
 * started are kept. Other UsdContext writes edit the stage (see isaacsim::context::usd::UsdContext::write()). Joint
 * forces (`articulation:dof-actuation-forces`) are an input that physics keeps, and are taken as any other engine
 * field. A body field the run takes as input, a packed world pose
 * (`rigid-body:transforms`, `articulation:root-transforms`) or a mass field (`rigid-body:masses`,
 * `rigid-body:inv-masses`, `rigid-body:densities`), is planned over the state the simulation published at the time that
 * state completes, or its latest state while that time is zero: a field the published state stores is written to that
 * field, a partial pose merged into its stored rows, a pose the stage places becomes the local matrix `omni:xform`, and
 * a mass field the mass property it names, failing as the plan does, such as with StatusCode::eNotSupported for a
 * selection that mixes stored and placed poses or for a derived inverse mass, and with StatusCode::eOutOfRange once the
 * state of that time no longer holds a value it reads. During a run, the time that state completes can be later than
 * the simulation's confirmed time (Simulation::getCurrentTime()), which the simulation confirms only once it has
 * published that time's cycle. A batch the run takes is one input of its columns, all or none, each planned or
 * converted as its single write is, which refuses a packed pose of a prim whose transform, or an ancestor's, another
 * column changes (a pose, `omni:xform`, `omni:resetXformStack`, their stored names `omni:fabric:localMatrix` and
 * `omni:fabric:resetXformStack`, `omni:fabric:worldMatrix`, or `xformOp` attributes) with StatusCode::eInvalidArgument.
 * The run refuses structure (`usd-` attributes) with StatusCode::eInvalidArgument, and a native participant's own call
 * fails with StatusCode::ePreconditionFailed. The one check the context adds is that numbers have one row per path, as
 * above, against the layout of the column stored under the name when the write is made, also of a name that a single
 * write converts other than an articulation property, whose converted attributes are checked instead, which World State
 * applies again when it publishes the input, and for a body field, which needs one row for every path or every prim a
 * selection selects, with no row repeated; the rows are checked before the plan, so a wrong row count fails with
 * StatusCode::eInvalidArgument before the plan's own refusals, such as that of a derived inverse mass.
 * Values that may borrow the caller's buffer, such as a Python array's, are copied before the call waits for a batch, a
 * world pose and a write before the first start; another write during a run may read the caller's buffer after it
 * waits. The world matrix `omni:fabric:worldMatrix` is stored input: it does not change `omni:xform`, and
 * a later change of a local transform derives it again. The simulation's progression values
 * (`__sp:timeZeroOrdinal` and `__sp:roleCount` of `/__sp`) are read with read() from the mapping it records, in every
 * state and without its lease, failing with StatusCode::eOutOfRange before its first start; they have no columns to
 * select, and the other reads of them synchronize as above. Without a simulation, readWithTimestamps() fails with
 * StatusCode::eNotSupported, and a read at an explicit time goes to the stage, which refuses it.
 *
 * Grouped reads and writes (readAttributes(), readBatch(), writeBatch()) go to physics only, except where a call serves
 * the published state or the run's input, as above; a group of engine data only during a run goes to physics as while
 * nothing runs, where the engine simulates the stage here, as above. In the simulation phase, without an explicit time
 * and while no run is in progress outside an activation, a batch goes to the physics data context when every column
 * selects an explicit path list and physics serves its attribute at every listed path; a column with an empty path list
 * is left to physics. Otherwise, readAttributes() of stage attributes only, as the published state classifies them, is
 * composed from the stage: each column holds what read() reads, under the call's one lease or inside the activation,
 * each prim's own where the prims store the attribute with different types or a read of the column fails as absent or
 * for arrays of different lengths, so each row keeps its prim's own type and shape, then with the schema fallbacks of
 * the rows still empty, in the schema's type where the prims store different types, failing as absent for a missing
 * prim; a column names the type the prims store, as a table of the published state does, unless its rows do not hold
 * that type, as when physics serves the attribute in its own. The rows are copies on the CPU, which later engine
 * updates leave unchanged. A table without columns, with or without an engine, lists the selected prims from the stage
 * the same way. It holds numbers only, so a text or token column fails with StatusCode::eNotSupported, as a table of
 * the published state does. OVStage population stores USD `string` and `string[]` values as dictionary ids in the
 * layout of `uint64` and `uint64[]`. The string names Isaac's schemas declare read as text, so their columns fail as
 * text columns do; a table holds other strings as `uint64` numbers without a type name, as a table of the published
 * state and read() give them. A read of several prims that the stage
 * serves untimed, or that the published state serves, refuses with StatusCode::eInvalidArgument and the `attribute` and
 * `incompatible_rows` details when a prim's schemas declare the attribute with a fallback of a type that its row does
 * not have, as that fallback beside a value stored with another type can give, or when a prim's declaration cannot be
 * established. A prim that stores a type other than its declared one may be refused; read such prims separately. Before
 * finalize, an OpenUSD read stacks rows in the first row's type; read such prims separately. Prims whose schemas do not
 * declare the attribute are not compared with other prims' declarations. A filtered read's prims are checked by their
 * values: it fails with StatusCode::ePreconditionFailed when its prims or their values change while they are checked; a
 * change of prims that keeps the same values is not detected. Schema fallbacks are no longer converted to one type. A
 * table of the published state refuses a column in which a present row does not have its prim's declared type, or in
 * which the fallback of a prim without a value has a type that the column's first present row, toward which it would be
 * converted, cannot hold. For example, `[/X, /D]`, where `/X` stores an int and `/D` is a light that shows its float
 * fallback, refuses. A table of the stage reads such a column prim by prim. readColumns() with columns of articulation
 * data and rows that physics serves are not checked. Declared types come from the schema registry at first use, where a
 * failure to register the bundled schemas escapes as an exception. A write that changes a prim's type or schemas while
 * a read checks it may go unnoticed. A table of the published state cannot tell a scalar from an array of one element,
 * or a tuple from an array of equal length, in a column without a type name, or in a column named after an array type
 * when its first present row is a one-element array, and can pass unnamed `float2[]` cells beside `float3[]` cells. The
 * lease holds off the start of a run but not other writers of the stage, so such a table is not atomic: a write that
 * lands while it is read can show in some columns and not in others, though a table may reflect one state for all
 * columns. Its AttributeTable::time is the time of the latest state the simulation published, read before the columns,
 * which bounds them from below: while paused, the latest completed time; inside an activation, the activation's; zero
 * before the first start or without a simulation. Once the simulation has fixed its time mapping at its first start, a
 * writeBatch() from outside its activations while no run is in progress, of which physics serves no column, as the
 * check above shows for each column alone, is the run's input at its earliest open input position, all or none, each
 * column planned or converted as its single write is and typed as write() types it, its values copied before the call
 * waits, as a server of the plain route takes it. Before the first start, each column of such a batch is admitted as
 * its single write is: a batch that names its prims by a path list, not a predicate, and whose attributes none of
 * the selected prims declares or stores, none of them engine data (physics::PhysicsContext::classifyField()), a world
 * pose or a name the stage converts (usd::details::isConvertedForRun()), is the run's input at time zero in the same
 * way, as a single write of an attribute the stage lacks is, its values keeping the type they name, so its columns read
 * from the stage as before until the first step publishes them; a column, other than a name the stage converts, that
 * only some selected prims have, engine data included, fails the whole batch with StatusCode::eNotFound, as its single
 * write is refused, whatever physics answered; and a batch with a column that every selected prim has, or with a
 * predicate, keeps the scalar-fallback refusal, so its columns are written one by one and authored, typed and broadcast
 * as single writes; structure and the transforms the stage generates fail as their single writes do, and a column of
 * arrays of different lengths fails with StatusCode::eNotSupported and the scalar-fallback detail. Every other such
 * batch, such as one in the authoring phase, a readBatch() or writeBatch() naming a stage attribute, or a
 * readAttributes() that names stage and engine attributes together, fails with StatusCode::eNotSupported and the
 * scalar-fallback detail before any write; read or write those attributes one at a time. writeBatch() of one write is
 * that write(), in every state. A failure of physics, such as StatusCode::ePreconditionFailed without a single active
 * engine, is returned as it is, other than by that refusal before the first start. A table, and a batch that serves the
 * published state, require distinct names and, in a path list, distinct paths, and a batch that serves the run's input
 * each prim and attribute pair at most once; readBatch() and writeBatch() require a path list, while readAttributes()
 * also takes a filtered selection.
 *
 * Thread safety: in the simulation phase, every operation except create() and finalize() may be called from several
 * threads at once; those two, and every operation in the authoring phase, must not overlap any other call on the
 * context. A call that overlaps close() acts on the simulation phase or fails as it would after the close; one under a
 * scope whose target names this context that the close() overtakes after its route may fail without the `run_retired`
 * detail. Concurrent calls are safe but not atomic: a read that overlaps a change to the same prims, such as removing
 * one, may combine the stage before and after the change, and may then return a schema fallback for a prim that held a
 * value. Physics data calls of every context share the process's physics engine, which takes one call at a time: a call
 * on another thread waits for the active one without holding the Python interpreter lock, so physics' batch reads
 * (readAttributes(), readBatch()) never observe a partial write; a table composed from the stage can. A physics call
 * from an engine callback, on the thread of the call that invoked it, cannot wait for that call: while physics serves
 * the context, it fails with StatusCode::eUnavailable, carrying the `physics_owned` status detail, and is not retried
 * on the stage, unless the engine's catalogs rule the attribute out. An engine callback must not wait for a data call
 * that another thread makes, nor drive the simulation, such as by starting or stopping its run, since a waiting call
 * may hold off the simulation. While the engine simulates another stage, physics refuses the call with
 * StatusCode::ePreconditionFailed without waiting, as described above.
 *
 * getSchemaAttributes() and canApplyApiSchema() inspect the OpenUSD schema registry in both phases.
 *
 * The caller initializes, steps and invalidates the physics manager with the OVStage stage, given by getStageId() and
 * getStagePointer() after finalize(), and invalidates it before close(). In the simulation phase, close() closes the
 * OVStage stage, or detaches it if borrowed, and returns the context to the authoring phase. OVStage stages cannot be
 * saved or serialized, so save() fails with StatusCode::eNotSupported in the simulation phase.
 *
 * makeLocalContext(int64_t, usd::Backend) borrows an open stage instead: an OpenUSD stage starts the authoring
 * phase, and an OVStage stage starts the simulation phase. The context never closes a borrowed stage; close() and
 * destruction only detach it, and finalize() detaches a borrowed OpenUSD stage after loading it into an OVStage stage
 * that the context owns.
 */
class ISAACSIM_CONTEXT_LOCAL_API LocalContext final : public interfaces::IContext,
                                                      public interfaces::IData,
                                                      public interfaces::IPrim,
                                                      public interfaces::IStage,
                                                      public interfaces::details::IRunBoundData
{
public:
    using interfaces::IData::read;
    using interfaces::IData::write;
    using interfaces::IPrim::applyApi;
    using interfaces::IPrim::createPrimAttribute;
    using interfaces::IPrim::definePrim;
    using interfaces::IPrim::getPrimAttributeConnections;
    using interfaces::IPrim::getPrimPropertyMetadata;
    using interfaces::IPrim::getPrimRelationshipTargets;
    using interfaces::IPrim::getVariantSelection;
    using interfaces::IPrim::getVariantSets;
    using interfaces::IPrim::hasApi;
    using interfaces::IPrim::isA;
    using interfaces::IPrim::removeApi;
    using interfaces::IPrim::removePrim;
    using interfaces::IPrim::removePrimAttribute;
    using interfaces::IPrim::setPrimAttributeConnections;
    using interfaces::IPrim::setPrimPropertyMetadata;
    using interfaces::IPrim::setPrimRelationshipTargets;
    using interfaces::IPrim::setVariantSelection;
    using interfaces::IStage::addReferenceToStage;

    /**
     * @brief Constructs the context in the authoring phase, without a stage; call create() before authoring.
     */
    LocalContext();

    /**
     * @brief Closes the stage of the current phase, if created, or detaches it if borrowed.
     * @warning In the simulation phase, invalidate the physics manager before destroying the context: the manager
     * keeps the native OVStage stage, which is released here unless borrowed.
     */
    ~LocalContext() override;

    LocalContext(const LocalContext&) = delete;
    LocalContext& operator=(const LocalContext&) = delete;

    /**
     * @brief Exports the layer stack of the OpenUSD stage, loads it into an OVStage stage and enters the simulation
     * phase.
     * @details The OpenUSD stage is closed afterwards, or detached if borrowed. Calling it again in the simulation
     * phase has no effect.
     *
     * @return Success, or the failure to export or load the stage, such as StatusCode::ePreconditionFailed if no
     * stage was created, or StatusCode::eInvalidArgument for a stage outside the simulation stage convention, which
     * OVStage refuses (see isaacsim::context::usd::UsdContext), in which case the context stays in the authoring
     * phase. If the OpenUSD stage fails to close, that failure is
     * returned; the context stays in the authoring phase when the OVStage stage can be closed again, and otherwise
     * enters the simulation phase, so check isSimulating() after a failure.
     */
    interfaces::Result<void> finalize() override;

    /**
     * @brief Closes the stage of the current phase, or detaches it if borrowed; in the simulation phase, returns to the
     * authoring phase.
     * @warning In the simulation phase, invalidate the physics manager first: it keeps the native OVStage stage, which
     * is released here unless borrowed.
     *
     * @return Success, StatusCode::ePreconditionFailed if no stage is created, or the failure to close the stage, in
     * which case the context stays in its phase.
     */
    interfaces::Result<void> close() override;

    /**
     * @brief Gets the identifier of the stage of the current phase: OpenUSD before finalize(), OVStage after.
     *
     * @return The stage identifier, or -1 if no stage is created. It is valid until the next finalize() or close(),
     * or the destruction of the context; a borrowed stage is valid while its owner keeps it open.
     */
    int64_t getStageId() const noexcept;

    /**
     * @brief Gets the native stage object of the current phase: a UsdStage before finalize(), an OVStage instance
     * after.
     *
     * @return The native stage object, or nullptr if no stage is created. It is valid until the next finalize() or
     * close(), or the destruction of the context; a borrowed stage is valid while its owner keeps it open.
     */
    void* getStagePointer() const noexcept;

    /** @brief Reports whether finalize() has moved the context to its simulation phase. */
    bool isSimulating() const noexcept;

    /**
     * @brief Gets the run that the context's data calls are routed through: the run access of the simulation that
     * publishes into its OVStage stage (isaacsim::usd::ovstage::lookupRunAccess()).
     * @return The access, owned, at the address of its isaacsim::usd::ovstage::IRunAccess, which a local simulation's
     * isaacsim::simulation::Simulation::servedRun() also returns; null in the authoring phase, without such a
     * simulation, and once its close() has begun.
     */
    std::shared_ptr<const void> servedRun() const override;

    /**
     * @brief Gets the OVStage stage whose runs serve the context's data calls (servedRun()).
     * @return getStageId() in the simulation phase; -1 in the authoring phase.
     */
    int64_t servedStageId() const override;

    /** @copydoc interfaces::IData::read */
    interfaces::Result<interfaces::Values> read(const interfaces::Query& paths,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> time = std::nullopt) const override;

    /** @copydoc interfaces::IData::readColumns */
    interfaces::Result<interfaces::Values> readColumns(const interfaces::Query& paths,
                                                       std::string_view attribute,
                                                       const std::vector<int64_t>& columns,
                                                       std::optional<interfaces::Timestamp> time = std::nullopt) const override;

    /**
     * @copydoc interfaces::IData::readWithTimestamps
     * @note A prim without a published value of an attribute that its schemas declare with a fallback gets the
     * fallback, as read() does, reported at time zero, as a value published before time zero is: the fallback was never
     * published, and has held since before the run started.
     */
    interfaces::Result<interfaces::TimestampedValues> readWithTimestamps(
        const interfaces::Query& paths,
        std::string_view attribute,
        std::optional<interfaces::Timestamp> time = std::nullopt) const override;

    /** @copydoc interfaces::IData::readAttributes */
    interfaces::Result<interfaces::AttributeTable> readAttributes(
        const interfaces::Query& paths,
        const std::vector<std::string>& attributes,
        std::optional<interfaces::Timestamp> time = std::nullopt) const override;
    /** @copydoc interfaces::IData::readBatch */
    interfaces::Result<std::vector<interfaces::Values>> readBatch(
        const interfaces::Query& paths,
        const std::vector<std::string>& attributes,
        std::optional<interfaces::Timestamp> time = std::nullopt) const override;
    /** @copydoc interfaces::IData::write */
    interfaces::Result<void> write(const interfaces::Query& paths,
                                   std::string_view attribute,
                                   interfaces::Values values,
                                   std::optional<interfaces::Timestamp> time = std::nullopt) override;
    /** @copydoc interfaces::IData::writeBatch */
    interfaces::Result<void> writeBatch(const std::vector<interfaces::AttributeWrite>& writes,
                                        std::optional<interfaces::Timestamp> time = std::nullopt) override;

    /** @copydoc interfaces::IStage::create */
    interfaces::Result<void> create() override;
    /** @copydoc interfaces::IStage::create */
    interfaces::Result<void> create(const interfaces::StageSource& source) override;
    /** @copydoc interfaces::IStage::save */
    interfaces::Result<void> save() const override;
    /** @copydoc interfaces::IStage::save */
    interfaces::Result<void> save(const interfaces::StageSink& sink) const override;
    /** @copydoc interfaces::IStage::addReferenceToStage */
    interfaces::Result<void> addReferenceToStage(std::string_view usdPath,
                                                 const interfaces::Query& paths,
                                                 std::string_view typeName) override;
    /** @copydoc interfaces::IStage::setParameter */
    interfaces::Result<void> setParameter(std::string_view provider,
                                          std::string_view name,
                                          interfaces::Parameter value) override;
    /** @copydoc interfaces::IStage::getParameter */
    interfaces::Result<interfaces::Parameter> getParameter(std::string_view provider,
                                                           std::string_view name) const override;

    /** @copydoc interfaces::IPrim::getSchemaAttributes */
    interfaces::Result<std::vector<interfaces::SchemaAttribute>> getSchemaAttributes(
        const std::string& typeName, const std::vector<std::string>& appliedSchemas) const override;
    /** @copydoc interfaces::IPrim::canApplyApiSchema */
    interfaces::Result<bool> canApplyApiSchema(const std::string& typeName, const std::string& apiSchema) const override;
    /** @copydoc interfaces::IPrim::getVariantSets */
    interfaces::Result<std::vector<interfaces::VariantSets>> getVariantSets(const interfaces::Query& paths) const override;
    /** @copydoc interfaces::IPrim::getVariantSelection */
    interfaces::Result<std::vector<interfaces::VariantSelection>> getVariantSelection(
        const interfaces::Query& paths) const override;
    /** @copydoc interfaces::IPrim::setVariantSelection */
    interfaces::Result<void> setVariantSelection(const interfaces::Query& paths,
                                                 const interfaces::VariantSelection& variants) override;
    /** @copydoc interfaces::IPrim::applyApi */
    interfaces::Result<std::vector<bool>> applyApi(const interfaces::Query& paths,
                                                   std::string_view schemaType,
                                                   std::optional<std::string_view> instanceName = std::nullopt) override;
    /** @copydoc interfaces::IPrim::removeApi */
    interfaces::Result<std::vector<bool>> removeApi(const interfaces::Query& paths,
                                                    std::string_view schemaType,
                                                    std::optional<std::string_view> instanceName = std::nullopt) override;
    /** @copydoc interfaces::IPrim::isA */
    interfaces::Result<std::vector<bool>> isA(const interfaces::Query& paths, std::string_view schemaType) const override;
    /** @copydoc interfaces::IPrim::hasApi */
    interfaces::Result<std::vector<bool>> hasApi(const interfaces::Query& paths,
                                                 std::string_view schemaType,
                                                 std::optional<std::string_view> instanceName = std::nullopt) const override;
    /** @copydoc interfaces::IPrim::definePrim */
    interfaces::Result<void> definePrim(const interfaces::Query& paths, std::string_view typeName) override;
    /** @copydoc interfaces::IPrim::clonePrim */
    interfaces::Result<void> clonePrim(std::string_view source, const std::vector<std::string>& targets) override;

    /** @copydoc interfaces::IPrim::removePrim */
    interfaces::Result<void> removePrim(const interfaces::Query& paths) override;
    /** @copydoc interfaces::IPrim::movePrim */
    interfaces::Result<void> movePrim(std::string_view from, std::string_view to) override;
    /** @copydoc interfaces::IPrim::createPrimAttribute */
    interfaces::Result<void> createPrimAttribute(const interfaces::Query& paths,
                                                 std::string_view attribute,
                                                 std::string_view typeName) override;
    /** @copydoc interfaces::IPrim::removePrimAttribute */
    interfaces::Result<void> removePrimAttribute(const interfaces::Query& paths, std::string_view attribute) override;
    /** @copydoc interfaces::IPrim::getPrimAttributeConnections */
    interfaces::Result<std::vector<interfaces::AttributeConnections>> getPrimAttributeConnections(
        const interfaces::Query& paths, std::string_view attribute) const override;
    /** @copydoc interfaces::IPrim::setPrimAttributeConnections */
    interfaces::Result<void> setPrimAttributeConnections(const interfaces::Query& paths,
                                                         std::string_view attribute,
                                                         const std::vector<interfaces::AttributeConnections>& sources) override;

    /** @copydoc interfaces::IPrim::getPrimRelationshipTargets */
    interfaces::Result<std::vector<std::vector<std::string>>> getPrimRelationshipTargets(
        const interfaces::Query& paths, std::string_view relationship) const override;
    /** @copydoc interfaces::IPrim::setPrimRelationshipTargets */
    interfaces::Result<void> setPrimRelationshipTargets(const interfaces::Query& paths,
                                                        std::string_view relationship,
                                                        const std::vector<std::vector<std::string>>& targets) override;
    /** @copydoc interfaces::IPrim::getPrimPropertyMetadata */
    interfaces::Result<interfaces::Values> getPrimPropertyMetadata(const interfaces::Query& paths,
                                                                   std::string_view property,
                                                                   std::string_view key) const override;
    /** @copydoc interfaces::IPrim::setPrimPropertyMetadata */
    interfaces::Result<void> setPrimPropertyMetadata(const interfaces::Query& paths,
                                                     std::string_view property,
                                                     std::string_view key,
                                                     const interfaces::Values& values) override;

private:
    /**
     * @brief Read a field, optionally projecting the requested member columns in its provider: the published state
     * while a run is in progress or at a time, or the engine's state for engine data during a run where the engine
     * simulates the stage here, otherwise _readDirect().
     */
    interfaces::Result<interfaces::Values> _read(const interfaces::Query& paths,
                                                 std::string_view attribute,
                                                 std::optional<interfaces::Timestamp> time,
                                                 const std::vector<int64_t>* columns) const;
    /**
     * @brief Read a field from physics and the stage of the current phase, as _read() does without a run.
     * @param[out] stageRead If not null, set to whether the values are the OVStage stage's own read of the field, whose
     * storage no other reader shares, rather than physics', a schema fallback's or another stage's.
     */
    interfaces::Result<interfaces::Values> _readDirect(const interfaces::Query& paths,
                                                       std::string_view attribute,
                                                       std::optional<interfaces::Timestamp> time,
                                                       const std::vector<int64_t>* columns,
                                                       bool* stageRead = nullptr) const;
    /** @brief A table of stage attributes after the checks that precede its columns (_prepareStageTable()). */
    struct StageTableRequest
    {
        /** @brief The stage whose prims the table selects. */
        int64_t stageId = -1;
        /** @brief The selected prims, in order. */
        std::vector<std::string> selected;
        /** @brief The table's time, read before any column. */
        interfaces::Timestamp time = 0;
    };

    /**
     * @brief Compose a table of stage attributes from the stage while no run is in progress outside an activation:
     * after _prepareStageTable(), from _serveStoredTable() where it serves the table, otherwise from
     * _composeStageColumns().
     * @return The table, or its failure; no value when a column is not a stage attribute, which physics serves.
     */
    std::optional<interfaces::Result<interfaces::AttributeTable>> _readStageTable(
        const interfaces::Query& paths, const std::vector<std::string>& attributes) const;
    /**
     * @brief Check a table of stage attributes before its columns: classify every column, resolve and check the
     * selection, and read the table's time.
     * @return The request; its failure; no value when a column is not a stage attribute, which physics serves.
     */
    std::optional<interfaces::Result<StageTableRequest>> _prepareStageTable(
        const interfaces::Query& paths, const std::vector<std::string>& attributes) const;
    /**
     * @brief Serve a table of stored numbers in one read of the stage, where _composeStageColumns() would compose the
     * same table: every column a stored attribute that physics serves on none of the prims, every prim present, every
     * row a numeric value stored on the CPU or no value, and no row that a schema fallback could fill. The schemas of
     * prims with an empty row are those the stage's read gives with the values, for explicit prims whose applied
     * schemas physics does not serve, and otherwise those the context reads.
     * @return The table; no value to leave the request to _composeStageColumns().
     */
    std::optional<interfaces::AttributeTable> _serveStoredTable(const interfaces::Query& paths,
                                                                const std::vector<std::string>& attributes,
                                                                const StageTableRequest& request) const;
    /**
     * @brief Compose a table of stage attributes one live read per column, as read() reads it, and prim by prim where
     * the prims store different types or those reads fail as absent or as arrays of different lengths, with the schema
     * fallbacks of the rows still empty.
     * @param[out] copiedColumns If not null, counts the columns whose rows are a copy of the values read.
     * @return The table, or its failure.
     */
    interfaces::Result<interfaces::AttributeTable> _composeStageColumns(const interfaces::Query& paths,
                                                                        const std::vector<std::string>& attributes,
                                                                        StageTableRequest request,
                                                                        size_t* copiedColumns = nullptr) const;
    /**
     * @brief Write a field to the stage of the current phase, after physics declined it, or without physics during a
     * run.
     * @param[in] physicsResult The physics write's failure, which the stage's failure may be reported as, or null when
     * physics was not asked.
     */
    interfaces::Result<void> _writeStage(const interfaces::Query& paths,
                                         std::string_view attribute,
                                         interfaces::Values values,
                                         const interfaces::Result<void>* physicsResult);
    /**
     * @brief Sets whether the published reads of prim types and applied schemas skip the context's memo of them.
     * @param[in] bypass Whether to read every time, as without the memo.
     */
    void _bypassStructureMemo(bool bypass) const;
    /** @brief Counts the published structure reads that the memo answered, and the ones it read. */
    std::pair<size_t, size_t> _structureMemoCounts() const;
    // The factory is documented as a free function; Doxygen would also list it here, under a label exhale cannot link.
    /// @cond INTERNAL
    friend ISAACSIM_CONTEXT_LOCAL_API interfaces::Result<std::shared_ptr<LocalContext>> makeLocalContext(
        int64_t stageId, usd::Backend backend);
    // The library's tests compare _serveStoredTable() with _composeStageColumns() on one request.
    friend struct details::StageTableAccess;
    // The library's tests compare the memo's reads with reads that skip it, and count them.
    friend struct details::StructureMemoAccess;
    /// @endcond

    class Impl;
    std::unique_ptr<Impl> m_impl;
};

/**
 * @brief Constructs a local context in the authoring phase.
 *
 * @return The context; call create() before authoring.
 */
ISAACSIM_CONTEXT_LOCAL_API std::shared_ptr<LocalContext> makeLocalContext();

/**
 * @brief Constructs a local context over an open stage that the caller keeps owning.
 * @details An OpenUSD stage starts the authoring phase, and an OVStage stage starts the simulation phase. The caller
 * keeps the stage open while the context uses it; the context only detaches it.
 *
 * @param[in] stageId Identifier of an open stage of @p backend, such as the getStageId() of a usd::UsdContext.
 * @param[in] backend USD runtime that opened the stage; identifiers are only unique within one backend.
 * @return The context, StatusCode::eNotFound if no open stage of @p backend has the identifier, or
 * StatusCode::eInvalidArgument for an OVStage stage outside the simulation stage convention (see
 * usd::UsdContext::attach()).
 */
ISAACSIM_CONTEXT_LOCAL_API interfaces::Result<std::shared_ptr<LocalContext>> makeLocalContext(int64_t stageId,
                                                                                              usd::Backend backend);

} // namespace local
} // namespace context
} // namespace isaacsim
