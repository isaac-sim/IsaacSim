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
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/context/usd/Export.h>
#include <isaacsim/context/usd/details/StoredTable.hpp>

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
namespace usd
{

namespace interfaces = isaacsim::common::interfaces;

/**
 * @class UsdContext
 * @brief USD stage behind the common simulation stage interface.
 * @details Each object owns one stage of the selected backend, created by create(), or uses a stage given to
 * attach(). close() or destruction closes an owned stage only; after close(), a stage can be created or attached
 * again.
 * Data access has no time: reads and writes at an explicit time fail with StatusCode::eNotSupported.
 * Operations the backend does not provide fail with StatusCode::eNotSupported. Stage operations fail with
 * StatusCode::ePreconditionFailed before create() or attach(), except getSchemaAttributes() and canApplyApiSchema(),
 * which need no stage, and read() or write() at an explicit time, which check the time first and fail with
 * StatusCode::eNotSupported.
 *
 * Thread safety: close() waits for the stage access of read(), readColumns(), write(), removePrim(),
 * removePrimAttribute() and save() calls in progress on other threads, and those that start during close() fail as
 * after it. Called from within one of them while it still holds the stage, such as from a notice listener of a write,
 * close() fails with StatusCode::ePreconditionFailed instead of waiting for it; the OpenUSD writes of mass,
 * articulation and world-pose fields release the stage before authoring, so their listeners may close and reattach the
 * object. getStageId() and getStagePointer() may overlap close() and report the stage before or after it; other
 * operations, create() and attach() must not overlap close().
 *
 * Prim selections are explicit path lists, which may repeat paths, or queries with predicates. write() requires an
 * explicit path list and fails with StatusCode::eNotSupported otherwise. Unsupported or negated predicates fail with
 * StatusCode::eNotSupported, and malformed queries, such as an invalid path in a predicate, with
 * StatusCode::eInvalidArgument (see read() for malformed paths in a path list).
 *
 * On the OVStage backend, create(source) and attach() refuse a stage outside the simulation stage convention (Z-up,
 * in meters and kilograms, as isaacsim::usd::ovstage::checkSimulationStage() checks it) with
 * StatusCode::eInvalidArgument, and create() closes the stage it opened. The OpenUSD backend opens any stage. On either
 * backend, create() without a source authors the convention.
 *
 * The only parameter provider is "stage", with the parameters "meters-per-unit", "kilograms-per-unit",
 * "up-axis", "start-time-code", "end-time-code" and "time-codes-per-second". "up-axis", "meters-per-unit" and
 * "kilograms-per-unit" accept only the convention's values (isaacsim::usd::ovstage::checkStageParameter()).
 * Numeric parameters accept integer or floating-point values, are stored in single precision, and are read back as
 * doubles.
 *
 * Batches with no paths, and no values for write(), succeed without effect; an empty read returns an empty string
 * list. Removing an API schema that is not applied succeeds. OVStage checks literal API identifiers without registry
 * validation. Its isA() and typed hierarchy predicates use populated ancestry or the built-in type table. API
 * hierarchy predicates report StatusCode::eNotSupported.
 *
 * Numeric writes to a non-array scalar or vector attribute are broadcast to one row per path according to the
 * attribute's declared type: a single value is written to every path on either backend. On OVStage, a write whose
 * values name their type (Values::getTypeName()) first creates the attribute with that type on the prims that lack it.
 *
 * Generated attributes are computed from the stage rather than authored. The read-only ones are also readable on the
 * pseudo-root "/":
 * - "usd-prim-type": type name (string; empty for the pseudo-root).
 * - "usd-parent": parent path (string; empty for the pseudo-root).
 * - "usd-children": child paths (string list).
 * - "usd-schemas": applied API schemas (string list).
 *
 * The transform attributes are readable and writable on Xformable prims, with quaternions in xyzw order. Writes
 * require the canonical transform operation order [translate, orient, scale] and broadcast a single value:
 * - "xform:local:translation" (N, 3), "xform:local:orientation" (N, 4), "xform:local:scale" (N, 3).
 * - "xform:world:position" (N, 3), "xform:world:orientation" (N, 4).
 * - "xform:op-order:reset": write-only; any value resets each prim to the canonical transform operation order, as the
 *   backend's resetXformOpProperties() does. The pose is not preserved, and the OVStage backend rejects the write.
 *
 * OVStage stores transforms as attributes, which the OpenUSD backend generates from the transform ops, so a client
 * reads and writes transforms the same way on either backend. Matrices are float64 rows of 16 values, row-major in
 * USD's row-vector convention (translation in the last row):
 * - "omni:xform" (N, 16): local transform of Xformable prims. A write factors each matrix into the canonical
 *   translate, orient and scale ops, which it requires, and drops shear; a single matrix is written to every path.
 *   Either backend refuses a matrix that is not finite or not affine (last column (0, 0, 0, 1)) with
 *   StatusCode::eInvalidArgument; OpenUSD also refuses a singular one, which it cannot factor, while OVStage stores
 *   it. A write that becomes input to a running simulation is handed to that simulation without this check.
 * - "omni:fabric:worldMatrix" (N, 16): read-only local-to-world transform, honoring transform stack resets. Prims
 *   that are not Xformable, and the pseudo-root, read the world transform they pass to their children.
 * - "omni:resetXformStack" (N, 1) bool: whether a prim ignores its ancestors' transforms (false for a prim that is
 *   not Xformable). On OpenUSD a write adds or removes `!resetXformStack!` in `xformOpOrder`, and refuses to make a
 *   prim that is not Xformable reset; on OVStage it is an ordinary attribute, which a writer seals with `omni:xform`.
 */
class ISAACSIM_CONTEXT_USD_API UsdContext final : public interfaces::IContext,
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
     * @brief Constructs an uncreated stage; call create() once before accessing content.
     *
     * @param[in] backend USD runtime that stores the stage content.
     */
    explicit UsdContext(Backend backend);

    /**
     * @brief Closes the stage, if created; an attached stage is left open.
     */
    ~UsdContext() override;

    UsdContext(const UsdContext&) = delete;
    UsdContext& operator=(const UsdContext&) = delete;

    /**
     * @brief Uses an existing backend stage instead of creating one, without taking ownership.
     * @details The stage stays open when this object is destroyed or close() is called; its owner must keep it open
     * while this object is used. It fails while a stage is created or attached; after close(), a stage can be attached
     * again.
     *
     * @param[in] stageId Identifier of an open stage of this object's backend.
     *
     * @return Success, StatusCode::ePreconditionFailed if the stage was already created or attached,
     * StatusCode::eNotFound if no open stage has the identifier, or, on the OVStage backend,
     * StatusCode::eInvalidArgument if the stage does not follow the simulation stage convention (see the class
     * description), in which case the object stays without a stage.
     */
    interfaces::Result<void> attach(int64_t stageId);

    /**
     * @brief Creates an empty stage of this object's backend, which authors the simulation stage convention: Z up,
     * metersPerUnit = 1 and kilogramsPerUnit = 1.
     *
     * @return Success, StatusCode::ePreconditionFailed if the stage was already created or attached, or
     * StatusCode::eInternalError if the backend fails to create it.
     */
    interfaces::Result<void> create() override;

    /**
     * @brief Creates the stage from a file path or URL, or from serialized USD.
     *
     * @param[in] source File path or URL to open, or serialized USD to parse, without an asset base URI.
     *
     * @return Success, StatusCode::ePreconditionFailed if the stage was already created or attached,
     * StatusCode::eInvalidArgument for an empty path or serialized USD that cannot be parsed, or, on the OVStage
     * backend, for a stage that does not follow the simulation stage convention (see the class description), which is
     * then closed, StatusCode::eNotFound if the path cannot be opened, or StatusCode::eNotSupported if an asset base
     * URI is given.
     */
    interfaces::Result<void> create(const interfaces::StageSource& source) override;

    /**
     * @brief Closes the stage and releases its resources; an attached stage is only detached and left open.
     * @details Afterwards the object can be created or attached again.
     *
     * @return Success, StatusCode::ePreconditionFailed if the stage is not created or the call comes from within one
     * of this object's operations, or StatusCode::eInternalError if the backend fails to close it.
     */
    interfaces::Result<void> close() override;

    /**
     * @brief Closes the stage as close() does, and hands the multi-array values that the stage's writers retained to
     * the caller, instead of destroying them.
     * @details The caller destroys them once it holds no lock that their release may wait for, such as a lock that a
     * Python caller waits for while it holds the interpreter lock, which a value that Python owns takes on release. An
     * attached stage stays open, so only this object's own values are handed over.
     *
     * @param[in,out] released Receives the values, appended; also when the backend fails to close the stage, which then
     * stays created.
     * @return As close().
     */
    interfaces::Result<void> closeReleasingArrays(std::vector<interfaces::Values::ArrayList>& released);

    /**
     * @brief Saves the stage back to the file it was created from.
     *
     * @return Success, StatusCode::ePreconditionFailed if the stage is not created, StatusCode::eNotSupported if the
     * stage was not created from a file or on the OVStage backend, which does not save stages, or
     * StatusCode::eInternalError if the backend fails to save it.
     */
    interfaces::Result<void> save() const override;

    /**
     * @brief Saves the stage to a file, or exports it to a string.
     *
     * @param[in] sink File path to save to, or string that receives the exported stage.
     *
     * @return Success, StatusCode::ePreconditionFailed if the stage is not created, StatusCode::eInvalidArgument for
     * an empty path, StatusCode::eNotSupported on the OVStage backend, which neither saves nor exports stages, or
     * StatusCode::eInternalError if the backend fails to save or export the stage.
     */
    interfaces::Result<void> save(const interfaces::StageSink& sink) const override;

    /**
     * @brief Adds a USD reference to the selected prims, defining them if needed.
     *
     * @param[in] usdPath File path or URL of the referenced USD content.
     * @param[in] paths Prims to add the reference to.
     * @param[in] typeName Type of the prims to define.
     *
     * @return Success, StatusCode::ePreconditionFailed if the stage is not created, StatusCode::eInvalidArgument for
     * an empty usdPath or, on the OpenUSD backend, a malformed prim path, StatusCode::eInternalError on the OpenUSD
     * backend if the referenced file cannot be opened, or StatusCode::eNotSupported on the OVStage backend, which does
     * not author references.
     */
    interfaces::Result<void> addReferenceToStage(std::string_view usdPath,
                                                 const interfaces::Query& paths,
                                                 std::string_view typeName) override;

    /**
     * @brief Sets a parameter of the "stage" provider.
     *
     * @param[in] provider Provider that owns the parameter; only "stage" is supported.
     * @param[in] name Parameter name, as listed in the class description.
     * @param[in] value A string for "up-axis", and an integer or floating-point number otherwise.
     *
     * @return Success, StatusCode::ePreconditionFailed if the stage is not created,
     * StatusCode::eInvalidArgument for an unknown provider or name, a value of the wrong type, or an "up-axis",
     * "meters-per-unit" or "kilograms-per-unit" value other than the simulation stage convention's, or
     * StatusCode::eNotSupported on the OVStage backend, which does not author stage parameters.
     */
    interfaces::Result<void> setParameter(std::string_view provider,
                                          std::string_view name,
                                          interfaces::Parameter value) override;

    /**
     * @brief Gets a parameter of the "stage" provider.
     *
     * @param[in] provider Provider that owns the parameter; only "stage" is supported.
     * @param[in] name Parameter name, as listed in the class description.
     *
     * @return The parameter value, StatusCode::ePreconditionFailed if the stage is not created,
     * StatusCode::eNotFound for an unknown provider or name, or StatusCode::eNotSupported on the OVStage backend,
     * which does not provide stage parameters.
     */
    interfaces::Result<interfaces::Parameter> getParameter(std::string_view provider,
                                                           std::string_view name) const override;

    /**
     * @brief Reads the values of one attribute, one per path.
     * @details Values follow the path order, including repeated paths. Reads at an explicit time are not supported. On
     * OVStage, a read that selects prims storing the attribute together with prims that show an unauthored schema
     * fallback of another type can return the fallback's bytes read as the stored type, or read that prim as if it had
     * no value. Read such prims separately.
     *
     * @param[in] paths Prims to read, as an explicit path list or a query with predicates.
     * @param[in] attribute Attribute name.
     * @param[in] time Must be empty; any value fails with StatusCode::eNotSupported.
     *
     * @return The values, StatusCode::ePreconditionFailed if the stage is not created,
     * StatusCode::eInvalidArgument with the absence detail (interfaces::details::isAbsent) if a prim or the attribute
     * value does not exist, StatusCode::eInvalidArgument for a malformed query, or
     * StatusCode::eNotSupported if a time is given or a predicate is unsupported or negated. A malformed path in an
     * explicit path list fails with StatusCode::eInvalidArgument on OpenUSD and StatusCode::eNotFound on OVStage.
     */
    interfaces::Result<interfaces::Values> read(const interfaces::Query& paths,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> time = std::nullopt) const override;

    /** @copydoc interfaces::IData::readColumns */
    interfaces::Result<interfaces::Values> readColumns(const interfaces::Query& paths,
                                                       std::string_view attribute,
                                                       const std::vector<int64_t>& columns,
                                                       std::optional<interfaces::Timestamp> time = std::nullopt) const override;

    /**
     * @brief Writes the values of one attribute, one per path.
     * @details A single numeric value of a non-array attribute, a single string, or a one-element string list is
     * broadcast to every path.
     * Multi-array values are supported on the OVStage backend only. Writes at an explicit time are not supported.
     * While a simulation runs over an OVStage stage, the write is input to its run: it is checked and queued at the
     * earliest open input position (usd::ovstage::IRunAccess::writeInput()) and becomes readable after the run's next
     * step, and fails as the run's input does; numeric values must then hold one row per path, since they are not
     * broadcast. It edits the stage, which a running physics engine may not take (see the guide's "Writes during a
     * run"); use isaacsim::context::local::LocalContext for live physics commands. Such a write may wait for a
     * publication in progress; with the hook that the isaacsim.usd.ovstage and isaacsim.simulation Python modules
     * install, a caller that holds the Python interpreter lock waits without it, so the caller must hold no lock that a
     * thread holding the interpreter lock may wait for. Writes of the generated `xform:` attributes, which author
     * transform operations, then fail with StatusCode::eNotSupported; write `omni:xform` instead if the simulation
     * takes attribute writes.
     *
     * @param[in] paths Prims to write, as an explicit path list, each path at most once.
     * @param[in] attribute Attribute name.
     * @param[in] values Values to write, one per path.
     * @param[in] time Must be empty; any value fails with StatusCode::eNotSupported.
     *
     * @return Success, StatusCode::ePreconditionFailed if the stage is not created, StatusCode::eNotSupported if a
     * prim does not exist, since a write does not create prims, StatusCode::eInvalidArgument if a path string is
     * malformed, values are given without paths, the value count does not match,
     * the values do not fit the attribute, or, on OVStage, string-array values (lists of string lists) target an
     * undeclared attribute (declare it as token[] or asset[]), StatusCode::eWriteConflict if a path is repeated,
     * StatusCode::eNotFound if the attribute is not declared (on OVStage, string and multi-array values create it
     * instead), StatusCode::eNotSupported if a time is given, the selection is not an explicit path list or multi-array
     * values are written on the OpenUSD backend, or StatusCode::eInternalError if the backend fails to store a value.
     */
    interfaces::Result<void> write(const interfaces::Query& paths,
                                   std::string_view attribute,
                                   interfaces::Values values,
                                   std::optional<interfaces::Timestamp> time = std::nullopt) override;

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
    /**
     * @brief Defines each selected prim with the given type.
     *
     * @param[in] paths Prims to define.
     * @param[in] typeName Prim type name.
     *
     * @return Success, StatusCode::ePreconditionFailed if the stage is not created, StatusCode::eInvalidArgument for
     * a path the backend rejects or a malformed query, StatusCode::eNotSupported for an unsupported or negated
     * predicate, or StatusCode::eAlreadyExists if a prim exists with a different type.
     */
    interfaces::Result<void> definePrim(const interfaces::Query& paths, std::string_view typeName) override;
    /** @copydoc interfaces::IPrim::removePrim */
    interfaces::Result<void> removePrim(const interfaces::Query& paths) override;
    /**
     * @brief Moves one prim and its descendants to a new path.
     *
     * @param[in] from Current prim path.
     * @param[in] to New prim path, which must not exist.
     *
     * @return Success, StatusCode::ePreconditionFailed if the stage is not created, StatusCode::eInvalidArgument for
     * a malformed path, StatusCode::eNotFound if the source prim does not exist, StatusCode::eAlreadyExists if the
     * destination exists, StatusCode::eInternalError if the backend fails to move the prim, or
     * StatusCode::eNotSupported on the OVStage backend, which does not move prims.
     */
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

    /**
     * @brief Gets the USD runtime that stores the stage content.
     *
     * @return The backend.
     */
    Backend getBackend() const noexcept;

    /**
     * @brief Gets the backend stage identifier, for direct calls into isaacsim.usd.openusd or isaacsim.usd.ovstage.
     * @details The object keeps ownership: do not close the stage through the backend.
     *
     * @return The stage identifier, or -1 before creation.
     */
    int64_t getStageId() const noexcept;

    /**
     * @brief Gets the backend's native stage object, for native integrations such as renderers.
     * @details The object keeps ownership of a stage it created; the pointer is valid until close() or the
     * object's destruction. For an attached stage, it is valid while the stage's owner keeps it open. It points to
     * a UsdStage for the OpenUSD backend and to an ovstage instance for the OVStage backend.
     *
     * @return The native stage object, or nullptr before creation or after close().
     */
    void* getStagePointer() const noexcept;

private:
    friend std::optional<isaacsim::usd::ovstage::CurrentTable> details::readStoredTable(
        const UsdContext& stage,
        int64_t stageId,
        const std::vector<std::string>& paths,
        const std::vector<std::string>& attributes,
        bool structure);

    /** @brief Read a field, optionally projecting the requested member columns in its provider. */
    interfaces::Result<interfaces::Values> _read(const interfaces::Query& paths,
                                                 std::string_view attribute,
                                                 std::optional<interfaces::Timestamp> time,
                                                 const std::vector<int64_t>* columns) const;
    class Impl;
    std::unique_ptr<Impl> m_impl;
};

/**
 * @brief Constructs an uncreated USD simulation stage.
 *
 * @param[in] backend USD runtime that stores the stage content.
 *
 * @return The stage; call create() once before accessing content.
 */
ISAACSIM_CONTEXT_USD_API std::shared_ptr<UsdContext> makeUsdContext(Backend backend = Backend::eOpenUsd);

} // namespace usd
} // namespace context
} // namespace isaacsim
