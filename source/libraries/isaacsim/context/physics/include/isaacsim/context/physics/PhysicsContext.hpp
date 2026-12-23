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
#include <isaacsim/context/physics/Export.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace physics
{

namespace interfaces = isaacsim::common::interfaces;

/**
 * @brief Status detail set to true when physics owns a failure, so a caller must not retry the operation on the stage.
 * @details Set on every failure of a name that a resolved entity view serves, except a missing name or prim, and on
 * contention failures.
 */
inline constexpr std::string_view g_kPhysicsOwnedDetail = "physics_owned";

/**
 * @brief Checks whether physics owns a failure, so a caller must not retry the operation on the stage.
 * @details Like interfaces::details::isAbsent(), it checks that the detail is present: the context only ever sets it to
 * true.
 * @param[in] status Failure to check.
 * @return True if @p status carries the g_kPhysicsOwnedDetail detail.
 */
inline bool isPhysicsOwned(const interfaces::Status& status)
{
    return status.details.find(std::string(g_kPhysicsOwnedDetail)) != status.details.end();
}

/**
 * @brief Status detail set to true when physics refuses a read for the form of the read, not for the engine's data:
 * text or several arrays per prim in a table, or a write-only masked field, which no state serves, and articulation
 * topology the engine does not publish in its order, which only a read before the first start serves. Reading the
 * columns one at a time, or as the refusal says, is the way to read them.
 */
inline constexpr std::string_view g_kReadFormDetail = "read_form";

/**
 * @brief Checks whether physics refused a read for its form (g_kReadFormDetail).
 * @param[in] status Failure to check.
 * @return True if @p status carries the g_kReadFormDetail detail.
 */
inline bool refusesReadForm(const interfaces::Status& status)
{
    return status.details.find(std::string(g_kReadFormDetail)) != status.details.end();
}

/**
 * @brief Who owns an attribute's data while physics simulates it, as PhysicsContext::classifyField() tells.
 */
enum class FieldOwner
{
    /** @brief A stage attribute: no engine declares it. */
    eStage,
    /**
     * @brief Engine data: a rigid-body schema field, unpublished articulation topology, the entity types the engine
     * resolves (`physics-entity-types`), or a scoped cataloged name.
     */
    eEngine,
    /**
     * @brief An unscoped name that a catalog lists, such as `velocities`: engine data on entities whose catalog lists
     * it (PhysicsContext::catalogsListForEntities()) and on prims that neither declare nor hold it, and a stage
     * attribute on other prims that declare or hold it, such as the `velocities` of points. The caller tells them apart
     * from the selected prims' types, applied schemas and stored attributes.
     */
    eBody,
    /**
     * @brief A name that an entity factory registered without a catalog may or may not expose. As no catalog lists it,
     * the caller tells it apart as for FieldOwner::eBody from the prims that declare or hold it.
     */
    eUnknown,
};

class PhysicsContext;

namespace details
{

/**
 * @brief Checks, without reading, that a physics context's read() of each of some attributes of a selection now falls
 * back to the stage: physics serves none of them.
 * @details Follows the dispatch of PhysicsContext::read() up to, and never including, an engine getter or the creation
 * of a view. Some names are always reported as served: `usd-prim-type`, `physics-entity-types`, masked and rigid-body
 * fields, and unpublished articulation topology, which read() answers without a view or by rules of their own. For the
 * others: without an engine active on the context's stage, every name falls back. While another call holds the engine,
 * every name falls back without waiting for a context over a stage the active engine does not simulate. Otherwise a
 * call on another thread waits for the engine as read() does, and on the thread of the active call, which cannot wait,
 * only a name the active engine's catalogs rule out falls back, as read() then reports it absent instead of busy.
 * Otherwise, holding the engine as read() does, an entity-scoped name that the engine's catalogs may
 * expose is reported as served, since read() also tries it prim by prim, with each prim's own entity types; so is a
 * name of a view the context cached for the selection or for one of its prims alone, which read() keeps serving after
 * the view's factory is replaced with a catalog that omits the name; and the selection's entity types are resolved
 * through the call read() makes first, which the context caches, so that a name falls back only if no entity type's
 * catalog may expose it. A failed resolution, other than for an engine without an entity-type resolver, reports every
 * name as served, since read() would report the failure.
 *
 * @param[in] context The context.
 * @param[in] paths Explicit prim paths of the selection; an empty selection is reported as served.
 * @param[in] attributes Attribute names.
 *
 * @return True if read() of every attribute falls back to the stage; false if physics may serve one of them.
 */
ISAACSIM_CONTEXT_PHYSICS_API bool servesNoneOf(const PhysicsContext& context,
                                               const std::vector<std::string>& paths,
                                               const std::vector<std::string>& attributes);

/**
 * @brief A readBatch() of one selection that a caller repeats, such as at every physics step, with the views and rows
 * that serve it kept until the context's views are cleared.
 * @details read() returns what PhysicsContext::readBatch() returns for the same paths and attributes. The first read,
 * and the first after the context's views are cleared (at the physics manager's initialized and invalidated events),
 * goes through readBatch(), then keeps each attribute's view, operation and rows. A selection with an attribute that
 * is not one tensor of entity rows keeps no plan, and a kept plan that fails falls back to readBatch(). Not safe to
 * call from several threads at once.
 */
class ISAACSIM_CONTEXT_PHYSICS_API PreparedRead
{
public:
    /**
     * @brief Prepares nothing yet: the first read() resolves the plan.
     * @param[in] context Context to read through.
     * @param[in] paths Absolute literal prim paths, each once.
     * @param[in] attributes Attribute names, each once.
     */
    PreparedRead(std::shared_ptr<const PhysicsContext> context,
                 std::vector<std::string> paths,
                 std::vector<std::string> attributes);
    ~PreparedRead();
    PreparedRead(const PreparedRead&) = delete;
    PreparedRead& operator=(const PreparedRead&) = delete;

    /** @brief Reads the attributes, as PhysicsContext::readBatch() of the paths does. */
    interfaces::Result<std::vector<interfaces::Values>> read();

private:
    struct Plan;
    /** @brief The planned values, or nothing when the plan is missing, stale, empty, or failed. */
    std::optional<std::vector<interfaces::Values>> _readPlanned();
    void _prepare(const std::vector<interfaces::Values>& values);

    std::shared_ptr<const PhysicsContext> m_context;
    std::vector<std::string> m_paths;
    std::vector<std::string> m_attributes;
    std::unique_ptr<Plan> m_plan;
};

} // namespace details

/**
 * @brief The engine simulation that the engine writes of a run are bound to, which a write reaches whichever engine the
 * process selects meanwhile.
 */
struct EngineProvider
{
    /** @brief The simulation's registered name, which its entity factories and catalogs are registered under. */
    std::string engine;
    /** @brief The simulation's identifier (physics::registration::SimulationId::id). */
    uint64_t simulationId = 0;
};

/**
 * @class PhysicsContext
 * @brief Physics engine data behind the common simulation stage interface.
 * @details Reads and writes go to the entity views of the physics manager, which the caller initializes and steps.
 * Only data access is supported: stage, prim and parameter operations fail with StatusCode::eNotSupported, and
 * reads and writes at an explicit time fail with StatusCode::eNotSupported. finalize() has no transition and succeeds.
 * Two stage queries are answered so that prim
 * wrappers can be constructed over this context: reading "usd-prim-type" returns an empty type name for each given
 * path, which reports it as existing, and isA() reports every given path as "Xformable".
 *
 * The rigid-body fields "physics:velocity" (stage units/s) and "physics:angularVelocity" (degrees/s) share the
 * engine's packed "velocities" tensor. Batched reads fetch both together. A batch writing both fields for every body
 * uses one setter without fetching the old velocities.
 *
 * Rigid-body fields with USD schema names map to operations of the "rigid-body" view, with one row per body:
 * - "physics:velocity" and "physics:angularVelocity" to "velocities", as above;
 * - "physics:rigidBodyEnabled" (bool) to "disable-simulations", inverted;
 * - "physxRigidBody:disableGravity" (bool) to "disable-gravities";
 * - "rigid-body:masses", "rigid-body:inv-masses" and "rigid-body:densities" to "masses", "inv-masses" and
 *   "densities". Each of these fields is an (N, 1) column.
 * Only a real implementation serves these names: when the engine registers the operation without supporting it, the
 * name is not served, so reads fail as absent and writes with StatusCode::eNotFound, without the
 * g_kPhysicsOwnedDetail detail, and a caller can use the stage attribute instead.
 *
 * Engines do not publish the paths or types of an articulation's DOFs, joints and links. For an articulation that a
 * view simulates, reading "articulation:dof-paths", "articulation:dof-types", "articulation:joint-paths",
 * "articulation:joint-types" or "articulation:link-paths" fails with StatusCode::eNotSupported and the
 * g_kPhysicsOwnedDetail detail, at any time, because the stage lists them in its own order rather than the engine's
 * order of names and DOF columns. Read them before the simulation starts, and pair them by name with the engine's
 * "dof-names", "joint-names" and "link-names".
 *
 * Other attributes are named after the data of an entity view, such as "transforms" or "dof-positions". The physics
 * manager's active engine resolves the entity types, such as "articulation" or "rigid-body", whose views can wrap the
 * selection, and the first of them, in the engine's order, whose view serves the name is used. So when several types
 * serve a name, such as "masses" for an articulation root that is also a rigid body, the earlier type wins. Reading
 * "physics-entity-types" returns the resolved types, the same list for each given path, so that a caller can check
 * that a type applies. The resolved types are cached by engine and exact path list, and each view, created on first
 * use, by engine, entity type and exact path list, so later accesses with equal paths, in the same order, reuse them.
 * The cache is cleared when the physics manager is initialized or invalidated. Paths may be regular expressions,
 * expanded by the engine; their values have one row per entity of the view, in its order. For absolute literal prim
 * paths, each row belongs to the given path that is its prim or its nearest ancestor, as when an articulation is
 * selected by a prim above its root, and values have one row per given path, in their order; a path listed more than
 * once repeats the row of its first listing, and several rows for one prim fail with StatusCode::eNotSupported. A
 * literal path that owns no row fails as absent, with the g_kPhysicsOwnedDetail detail if physics serves another given
 * path. When the view's order differs from the given paths, reads reorder prim paths and single tensors whose getter
 * specification has one leading row per entity, and writes reorder values for a setter whose specification has one
 * leading row per entity and fixed other dimensions. A scoped numeric field can also use the supplied tensor's shape
 * for dynamic trailing dimensions when its rank and known extents match. Other values, such as multi-buffer
 * operations, fail with StatusCode::eNotSupported. A shape mismatch for a fixed-shape setter fails with
 * StatusCode::eInvalidArgument in either order. A view serves, in this order:
 * - "prim-paths": read-only resolved prim path of each row (string), one row like the values.
 * - "<operation>:shape": read-only shape of one entity's value of a tensor operation, without the leading entity
 *   dimension (int64, one row like the values).
 * - A tensor operation of the view, such as "transforms". Multi-buffer operations read and write multi-array values.
 * - A metadata entry of the view, such as "num-dofs" or "dof-names", read-only and repeated for each row like the
 *   values: an (N, 1) array for a scalar, an (N, K) array for an integer list, a string, or a string list.
 *
 * Accesses fail with StatusCode::ePreconditionFailed unless exactly one physics engine is active, or, for a context
 * over a stage, while the engine is attached to another stage or cannot report its stage, and with
 * StatusCode::eInvalidArgument for empty paths. Reads of names that no resolved view serves, including all names when
 * the engine has no entity-type resolver, fail as absent, with StatusCode::eInvalidArgument and the absence detail, and
 * writes of them with StatusCode::eNotFound; writes to read-only names with StatusCode::eInvalidArgument, operations
 * the engine registers without supporting them with StatusCode::eNotSupported, and engine failures with
 * StatusCode::eInternalError.
 *
 * Every context shares the process's physics engine, which takes one data call at a time, including hasAttribute(). A
 * call on another thread waits for the active one through isaacsim::usd::ovstage::runBlockingWait(), so a Python caller
 * does not hold the interpreter lock meanwhile. A call made on the thread of the active call, such as from an engine
 * callback of that call, cannot wait for it: it fails with StatusCode::eUnavailable and the g_kPhysicsOwnedDetail
 * detail. When the applicable engine catalogs omit a field, such a read() fails as absent (StatusCode::eInvalidArgument
 * with the absence detail), such a write() fails with StatusCode::eNotFound, and such a hasAttribute() returns false,
 * without the g_kPhysicsOwnedDetail detail. Scoped fields use the named entity's catalog. The unpublished articulation
 * topology fields (articulation:dof-paths, dof-types, joint-paths, joint-types and link-paths) fail with
 * StatusCode::eUnavailable although the catalogs omit them, since only the views can tell whether physics simulates the
 * prim. An engine callback must not wait for a data call that another thread makes, nor drive the simulation, such as
 * by starting or stopping its run, since a waiting call may hold off the simulation. A context over a stage that the
 * engine does not simulate fails every data call with StatusCode::ePreconditionFailed instead, without waiting for a
 * call in progress (makePhysicsContext(int64_t)).
 *
 * A view with one row per given path whose rows the engine does not identify by prim path serves the read() or
 * readBatch() of one path and the write() of one path, or of values that repeat one row for every path, in its own
 * order, since their values cannot be misplaced. Other calls, including readAttributes(), fail with
 * StatusCode::eNotSupported.
 */
class ISAACSIM_CONTEXT_PHYSICS_API PhysicsContext final : public interfaces::IContext,
                                                          public interfaces::IData,
                                                          public interfaces::IPrim,
                                                          public interfaces::IStage
{
public:
    using interfaces::IData::read;
    using interfaces::IData::write;
    using interfaces::IPrim::applyApi;
    using interfaces::IPrim::createPrimAttribute;
    using interfaces::IPrim::definePrim;
    using interfaces::IPrim::getPrimAttributeConnections;
    using interfaces::IPrim::getVariantSelection;
    using interfaces::IPrim::getVariantSets;
    using interfaces::IPrim::hasApi;
    using interfaces::IPrim::isA;
    using interfaces::IPrim::removeApi;
    using interfaces::IPrim::removePrim;
    using interfaces::IPrim::removePrimAttribute;
    using interfaces::IPrim::setPrimAttributeConnections;
    using interfaces::IPrim::setVariantSelection;
    using interfaces::IStage::addReferenceToStage;

    /**
     * @brief Constructs the physics data context and subscribes to the physics manager lifecycle events.
     */
    PhysicsContext();

    /**
     * @brief Constructs the physics data context over one stage, as makePhysicsContext(int64_t) describes.
     * @param[in] stageId Stage the context reads and writes the physics of.
     */
    explicit PhysicsContext(int64_t stageId);

    /**
     * @brief Releases the cached entity views and unsubscribes from the physics manager.
     */
    ~PhysicsContext() override;

    /**
     * @brief Checks whether a selected entity view exposes an attribute for either reading or writing.
     * @param[in] paths Explicit selection of prim paths.
     * @param[in] attribute Name to resolve.
     * @return True when physics serves every selected path, false when it serves none,
     * StatusCode::eNotSupported for a partially served selection, or the engine or selection failure.
     */
    interfaces::Result<bool> hasAttribute(const interfaces::Query& paths, std::string_view attribute) const;

    /**
     * @brief Tells who owns an attribute's data while physics simulates it, without touching a tensor view or waiting
     * for the engine.
     * @details Structural names (`usd-`) belong to the stage. The rigid-body fields with USD schema names, the
     * articulation topology that engines do not publish and the entity types they resolve (`physics-entity-types`) are
     * engine data, by name. Other names are engine data when a catalog of the engines that simulate the stage lists
     * them: those of the physics participants attached to @p stageId in this process, whatever the process-wide active
     * engine is; without one, the active engine, or without a single active engine every registered engine. Such a name
     * without an entity scope (`rigid-body:`, `articulation:`, ...) is FieldOwner::eBody, since USD schemas use some of
     * the same names. A name that only an entity factory of those engines registered without a catalog may expose is
     * FieldOwner::eUnknown. Without any engine registered in this process, such as when physics joined a simulation
     * from another process, only the names that are engine data by name are.
     * @param[in] attribute Name to classify.
     * @param[in] stageId Stage whose attached physics participants' engines classify the name, or no value to use the
     * active engine, or without one every registered engine.
     * @return The owner of the attribute's data.
     */
    static FieldOwner classifyField(std::string_view attribute, std::optional<int64_t> stageId = std::nullopt);

    /**
     * @brief Tells who owns an attribute's data as classifyField() does, but by one engine's catalogs alone, with no
     * fallback to other engines, such as the engine a run bound its engine writes to.
     * @param[in] attribute Name to classify.
     * @param[in] engine Registered name of the engine, as its catalogs are registered.
     * @return The owner of the attribute's data for that engine.
     */
    static FieldOwner classifyFieldForEngine(std::string_view attribute, const std::string& engine);

    /**
     * @brief Tells whether a name is a write-only masked articulation field, such as
     * `articulation:dof-limits:masked`, which no prim can be read for.
     * @details `articulation:masked` names the operation `masked`, not a masked field without an operation.
     * @param[in] attribute Name to check.
     * @return Whether the name has the `articulation:` scope and the `:masked` suffix around an operation.
     */
    static bool isMaskedField(std::string_view attribute);

    /**
     * @brief Tells whether an engine that classifyField() consults lists an unscoped name in the catalog of an entity
     * type that its own schema rules make a prim with one of the given sets of applied API schemas, so that a
     * FieldOwner::eBody name is engine data on that prim.
     * @details The engines register, with their entity-type resolvers, the API schemas that make a prim each entity
     * type (registration::TensorRegistry::entityTypesOfSchemas()); an articulation is only the prim with the
     * articulation root schema, not a parent of one, whose path an articulation view does not serve. Each engine's
     * rules pair only with its own catalogs, so one engine's entity type never selects another engine's catalog of the
     * same type.
     * @param[in] appliedSchemas Each prim's applied API schemas.
     * @param[in] attribute Unscoped name to look up, such as `velocities`.
     * @param[in] stageId Stage whose engines are consulted, as classifyField() selects them.
     * @return Whether such a catalog lists the name; false for a scoped name, such as `rigid-body:velocities`, and when
     * no prim is an entity.
     */
    static bool catalogsListForEntities(const std::vector<std::vector<std::string>>& appliedSchemas,
                                        std::string_view attribute,
                                        std::optional<int64_t> stageId = std::nullopt);

    /**
     * @copybrief interfaces::IData::readBatch
     * @details As interfaces::IData::readBatch() describes, from the engine's data, so the OVStage known issue
     * noted there does not apply.
     * @param[in] paths Prims to read.
     * @param[in] attributes Attribute names, each once.
     * @param[in] time Simulation time to read at, or no value to read in the current context.
     * @return The values of each attribute, or the failure.
     */
    interfaces::Result<std::vector<interfaces::Values>> readBatch(
        const interfaces::Query& paths,
        const std::vector<std::string>& attributes,
        std::optional<interfaces::Timestamp> time = std::nullopt) const override;

    /**
     * @copybrief interfaces::IData::readAttributes
     * @details As interfaces::IData::readAttributes() describes, from the engine's data, so the OVStage known issue
     * noted there does not apply.
     * @param[in] paths Prims to read.
     * @param[in] attributes Attribute names, each once.
     * @param[in] time Simulation time to read at, or no value to read in the current context.
     * @return The table, or the failure.
     */
    interfaces::Result<interfaces::AttributeTable> readAttributes(
        const interfaces::Query& paths,
        const std::vector<std::string>& attributes,
        std::optional<interfaces::Timestamp> time = std::nullopt) const override;

    /** @copydoc interfaces::IData::writeBatch */
    interfaces::Result<void> writeBatch(const std::vector<interfaces::AttributeWrite>& writes,
                                        std::optional<interfaces::Timestamp> time = std::nullopt) override;

    /**
     * @brief Checks an untimed write as write() checks it, against a bound simulation, without writing the engine.
     * @details Every check that write() makes before it calls the setter runs, with the same failures, under the
     * engine's one-call-at-a-time access: the selection, its views and their setters, the values' kind, rows, shape and
     * dtype, and a masked or partial update's shape against the getter's, without reading it (a masked update whose
     * getter has an unknown extent is merged with the engine's current values and the result discarded). The
     * engine's views, types and catalogs come from @p provider's simulation, not the selected engine, and are cached
     * apart from those of the selected engine.
     * @param[in] provider The simulation the write is bound to.
     * @param[in] paths Explicit selection of prim paths.
     * @param[in] attribute Attribute name.
     * @param[in] values Values, as write() takes them.
     * @return Success; or write()'s failure; or StatusCode::eNotSupported when the simulation is not the active one of
     * its name and its engine has no views for an inactive simulation.
     */
    interfaces::Result<void> prepareWrite(const EngineProvider& provider,
                                          const interfaces::Query& paths,
                                          std::string_view attribute,
                                          const interfaces::Values& values);

    /**
     * @brief Checks an untimed batch as writeBatch() checks it, against a bound simulation, without writing the engine.
     * @details As prepareWrite(), for every check writeBatch() makes before it calls the setter.
     * @param[in] provider The simulation the batch is bound to.
     * @param[in] writes The batch.
     * @return Success; or writeBatch()'s failure, or prepareWrite()'s.
     */
    interfaces::Result<void> prepareBatch(const EngineProvider& provider,
                                          const std::vector<interfaces::AttributeWrite>& writes);

    /**
     * @brief Writes as write() does, to a bound simulation: the checks run again, a masked or partial update merges
     * with the engine's current values, and the setter is called, all under one engine access.
     * @param[in] provider The simulation the write is bound to.
     * @param[in] paths Explicit selection of prim paths.
     * @param[in] attribute Attribute name.
     * @param[in] values Values.
     * @return Success, or the failure prepareWrite() or the setter reports.
     */
    interfaces::Result<void> commitWrite(const EngineProvider& provider,
                                         const interfaces::Query& paths,
                                         std::string_view attribute,
                                         interfaces::Values values);

    /**
     * @brief Writes a batch as writeBatch() does, to a bound simulation; see commitWrite().
     * @param[in] provider The simulation the batch is bound to.
     * @param[in] writes The batch.
     * @return Success, or the failure prepareBatch() or the setter reports.
     */
    interfaces::Result<void> commitBatch(const EngineProvider& provider,
                                         const std::vector<interfaces::AttributeWrite>& writes);

    /**
     * @brief hasAttribute() against a bound simulation, as prepareWrite() resolves it.
     * @param[in] provider The simulation.
     * @param[in] paths Explicit selection of prim paths.
     * @param[in] attribute Name to resolve.
     * @return As hasAttribute().
     */
    interfaces::Result<bool> hasAttribute(const EngineProvider& provider,
                                          const interfaces::Query& paths,
                                          std::string_view attribute) const;

    PhysicsContext(const PhysicsContext&) = delete;
    PhysicsContext& operator=(const PhysicsContext&) = delete;

    /**
     * @brief Reads one attribute of a selection, creating its entity view on first use.
     *
     * @param[in] paths Prims to read, which may include regular expressions.
     * @param[in] attribute Name of the data of an entity view, "physics-entity-types", which returns the entity types
     * able to wrap the selection for each given path, or "usd-prim-type", which returns an empty type name for each
     * given path without accessing the engine.
     * @param[in] time Must be empty; any value fails with StatusCode::eNotSupported.
     *
     * @return The values, one row per given literal path or per entity for patterns, StatusCode::ePreconditionFailed if
     * no single engine is active or it simulates another stage than the context's, StatusCode::eInvalidArgument with
     * the absence detail for a name that no resolved entity view serves, StatusCode::eInvalidArgument for empty paths,
     * a malformed query or a write-only name, StatusCode::eNotSupported if a time is given, the query is not an
     * explicit path list or the engine does not support the operation, or StatusCode::eInternalError if the engine
     * fails.
     */
    interfaces::Result<interfaces::Values> read(const interfaces::Query& paths,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> time = std::nullopt) const override;

    /**
     * @brief Writes one attribute of a selection, creating its entity view on first use.
     *
     * @param[in] paths Prims to write, each at most once, which may include regular expressions.
     * @param[in] attribute Name of the data of an entity view.
     * @param[in] values Numeric values, or multi-array values for a multi-buffer operation, one row per given literal
     * path or per entity for patterns.
     * @param[in] time Must be empty; any value fails with StatusCode::eNotSupported.
     *
     * @return Success, StatusCode::ePreconditionFailed if no single engine is active or it simulates another stage than
     * the context's, StatusCode::eNotFound for a name that no resolved entity view serves,
     * StatusCode::eInvalidArgument for empty paths, a malformed query, a read-only name, such as
     * "physics-entity-types", non-numeric values or values with the wrong number of arrays, StatusCode::eWriteConflict
     * if a path is repeated, StatusCode::eNotSupported if a time is given, the query is not an explicit path list or
     * the engine does not support the operation, or StatusCode::eInternalError if the engine fails.
     */
    interfaces::Result<void> write(const interfaces::Query& paths,
                                   std::string_view attribute,
                                   interfaces::Values values,
                                   std::optional<interfaces::Timestamp> time = std::nullopt) override;

    /**
     * @brief Not supported, since this context provides physics data access only.
     * @return StatusCode::eNotSupported.
     */
    interfaces::Result<void> create() override;
    /**
     * @brief Not supported, since this context provides physics data access only.
     * @return StatusCode::eNotSupported.
     */
    interfaces::Result<void> create(const interfaces::StageSource& source) override;
    /**
     * @brief Not supported, since this context provides physics data access only.
     * @return StatusCode::eNotSupported.
     */
    interfaces::Result<void> close() override;
    /**
     * @brief Not supported, since this context provides physics data access only.
     * @return StatusCode::eNotSupported.
     */
    interfaces::Result<void> save() const override;
    /**
     * @brief Not supported, since this context provides physics data access only.
     * @return StatusCode::eNotSupported.
     */
    interfaces::Result<void> save(const interfaces::StageSink& sink) const override;
    /**
     * @brief Not supported, since this context provides physics data access only.
     * @return StatusCode::eNotSupported.
     */
    interfaces::Result<void> addReferenceToStage(std::string_view usdPath,
                                                 const interfaces::Query& paths,
                                                 std::string_view typeName) override;
    /**
     * @brief Not supported, since this context provides physics data access only.
     * @return StatusCode::eNotSupported.
     */
    interfaces::Result<void> setParameter(std::string_view provider,
                                          std::string_view name,
                                          interfaces::Parameter value) override;
    /**
     * @brief Not supported, since this context provides physics data access only.
     * @return StatusCode::eNotSupported.
     */
    interfaces::Result<interfaces::Parameter> getParameter(std::string_view provider,
                                                           std::string_view name) const override;

    /**
     * @brief Not supported, since this context provides physics data access only.
     * @return StatusCode::eNotSupported.
     */
    interfaces::Result<std::vector<interfaces::VariantSets>> getVariantSets(const interfaces::Query& paths) const override;
    /**
     * @brief Not supported, since this context provides physics data access only.
     * @return StatusCode::eNotSupported.
     */
    interfaces::Result<std::vector<interfaces::VariantSelection>> getVariantSelection(
        const interfaces::Query& paths) const override;
    /**
     * @brief Not supported, since this context provides physics data access only.
     * @return StatusCode::eNotSupported.
     */
    interfaces::Result<void> setVariantSelection(const interfaces::Query& paths,
                                                 const interfaces::VariantSelection& variants) override;
    /**
     * @brief Not supported, since this context provides physics data access only.
     * @return StatusCode::eNotSupported.
     */
    interfaces::Result<std::vector<bool>> applyApi(const interfaces::Query& paths,
                                                   std::string_view schemaType,
                                                   std::optional<std::string_view> instanceName = std::nullopt) override;
    /**
     * @brief Not supported, since this context provides physics data access only.
     * @return StatusCode::eNotSupported.
     */
    interfaces::Result<std::vector<bool>> removeApi(const interfaces::Query& paths,
                                                    std::string_view schemaType,
                                                    std::optional<std::string_view> instanceName = std::nullopt) override;
    /**
     * @brief Reports every given path as transformable, so that transformable prim wrappers accept it.
     *
     * @param[in] paths Prims to check, one flag per given path.
     * @param[in] schemaType Schema type name; only "Xformable" is supported.
     *
     * @return True for each given path, StatusCode::eInvalidArgument for empty paths, or StatusCode::eNotSupported
     * for any other schema type.
     */
    interfaces::Result<std::vector<bool>> isA(const interfaces::Query& paths, std::string_view schemaType) const override;
    /**
     * @brief Not supported, since this context provides physics data access only.
     * @return StatusCode::eNotSupported.
     */
    interfaces::Result<std::vector<bool>> hasApi(const interfaces::Query& paths,
                                                 std::string_view schemaType,
                                                 std::optional<std::string_view> instanceName = std::nullopt) const override;
    /**
     * @brief Not supported, since this context provides physics data access only.
     * @return StatusCode::eNotSupported.
     */
    interfaces::Result<void> definePrim(const interfaces::Query& paths, std::string_view typeName) override;
    /**
     * @brief Not supported, since this context provides physics data access only.
     * @return StatusCode::eNotSupported.
     */
    interfaces::Result<void> removePrim(const interfaces::Query& paths) override;
    /**
     * @brief Not supported, since this context provides physics data access only.
     * @return StatusCode::eNotSupported.
     */
    interfaces::Result<void> movePrim(std::string_view from, std::string_view to) override;
    /**
     * @brief Not supported, since this context provides physics data access only.
     * @return StatusCode::eNotSupported.
     */
    interfaces::Result<void> createPrimAttribute(const interfaces::Query& paths,
                                                 std::string_view attribute,
                                                 std::string_view typeName) override;
    /**
     * @brief Not supported, since this context provides physics data access only.
     * @return StatusCode::eNotSupported.
     */
    interfaces::Result<void> removePrimAttribute(const interfaces::Query& paths, std::string_view attribute) override;
    /**
     * @brief Not supported, since this context provides physics data access only.
     * @return StatusCode::eNotSupported.
     */
    interfaces::Result<std::vector<interfaces::AttributeConnections>> getPrimAttributeConnections(
        const interfaces::Query& paths, std::string_view attribute) const override;
    /**
     * @brief Not supported, since this context provides physics data access only.
     * @return StatusCode::eNotSupported.
     */
    interfaces::Result<void> setPrimAttributeConnections(const interfaces::Query& paths,
                                                         std::string_view attribute,
                                                         const std::vector<interfaces::AttributeConnections>& sources) override;

private:
    friend class details::PreparedRead;
    friend bool details::servesNoneOf(const PhysicsContext& context,
                                      const std::vector<std::string>& paths,
                                      const std::vector<std::string>& attributes);

    /**
     * @brief Whether a call's rows may follow the engine's order where the view does not match them to its paths.
     */
    enum class RowOrder
    {
        eRequested, ///< Rows must follow the given paths.
        eAny, ///< One path, or values that repeat one row, cannot be misplaced, so the engine's order is fine.
    };

    /** @brief State that the reads of one readBatch() share. */
    struct BatchRead;

    /**
     * @brief Reads one attribute as read() does, once the caller holds access to the engine.
     * @details Tensors that would otherwise share the engine's buffers are copied on the engine's device, so later
     * engine updates do not change them, except for a single read whose call scope asks for a snapshot, which read()
     * copies to the CPU instead. On CUDA the device copy is enqueued while the caller holds the engine access; a C++
     * caller that keeps a CUDA result synchronizes before the engine's next step, as for readBatch().
     * @param[in] paths Prim paths in row order.
     * @param[in] attribute Attribute name.
     * @param[in,out] batch State of the batch read this read belongs to, or null for a single read.
     * @return The values, or the failure.
     */
    interfaces::Result<interfaces::Values> _read(const std::vector<std::string>& paths,
                                                 std::string_view attribute,
                                                 BatchRead* batch = nullptr) const;
    /** @brief Whether a write calls its setter, or only checks what it would write (prepareWrite()). */
    enum class WriteMode
    {
        eCommit, ///< Check, merge and call the setter.
        ePrepare, ///< Check and merge; call no setter.
    };

    interfaces::Result<void> _write(const interfaces::Query& paths,
                                    std::string_view attribute,
                                    interfaces::Values values,
                                    std::optional<interfaces::Timestamp> time,
                                    WriteMode mode = WriteMode::eCommit);
    interfaces::Result<void> _writeBatch(const std::vector<interfaces::AttributeWrite>& writes,
                                         std::optional<interfaces::Timestamp> time,
                                         RowOrder order = RowOrder::eRequested,
                                         WriteMode mode = WriteMode::eCommit);

    class Impl;
    std::unique_ptr<Impl> m_impl;
};

/**
 * @brief Constructs a physics data context that uses the active engine, whatever stage it is attached to.
 *
 * @return The context.
 */
ISAACSIM_CONTEXT_PHYSICS_API std::shared_ptr<PhysicsContext> makePhysicsContext();

/**
 * @brief Constructs a physics data context over one stage.
 * @details The context uses the active engine unless the engine reports that it is attached to another stage, or
 * cannot report its stage; then its calls fail with StatusCode::ePreconditionFailed, as without an active engine, so a
 * caller with the stage falls back to it instead of reaching another stage's bodies at the same paths. An engine that
 * reports no stage, as 0, is used, as a Newton participant does. The engine reports the stage identifier it was
 * initialized with (manager::getAttachedStage()). The refusal does not wait for a call in progress on another context;
 * a call that the engine serves waits for one in progress, as on a context over no stage.
 * @param[in] stageId Stage the context reads and writes the physics of.
 * @return The context.
 */
ISAACSIM_CONTEXT_PHYSICS_API std::shared_ptr<PhysicsContext> makePhysicsContext(int64_t stageId);

} // namespace physics
} // namespace context
} // namespace isaacsim
