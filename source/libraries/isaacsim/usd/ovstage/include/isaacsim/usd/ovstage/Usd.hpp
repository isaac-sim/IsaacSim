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

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/usd/ovstage/Export.h>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

/** @brief OVStage population description, declared by ovstage/ovstage_population_types.h. */
struct ovstage_population_desc_t;

namespace isaacsim
{
namespace usd
{
namespace ovstage
{

namespace array = isaacsim::common::array;

/**
 * @brief Holds attribute values as strings, nested string arrays, or a typed numeric array.
 */
using AttributeValues = std::variant<std::vector<std::string>, std::vector<std::vector<std::string>>, array::Array>;

// Functions below that author a stage throw std::logic_error while a WorldState has exclusive use of it; see
// WorldState::beginExclusiveUse(). A writer that should hand attribute values to the running simulation instead, as
// the OVStage UsdContext of isaacsim.context.usd does, passes them to the IRunAccess that findRunInput() returns
// (RunAccess.hpp).

// Stage

/**
 * @brief Creates a new, empty in-memory USD stage.
 * @details The stage has no USD source, so applyPopulation() does nothing on it. It holds no stage metadata, so a
 * simulation refuses it until the simulation stage convention is written on its root prim; createSimulationStage()
 * creates a stage that holds it.
 * @return Stage identifier registered in the stage cache, or -1 on failure.
 * @throws std::runtime_error if bundled schema resources cannot be located or registered.
 */
ISAACSIM_USD_OVSTAGE_API int64_t createStage();

/**
 * @brief Opens a USD stage from a URL.
 * @details Populates rendering data, the properties OVRTX schemas declare, and the descriptions of every population
 * registered with registerPopulation(), such as each loaded physics engine's, in the same pass, and records those
 * populations as applied. The stage metadata `metersPerUnit`, `kilogramsPerUnit`, `upAxis`, `startTimeCode` and
 * `timeCodesPerSecond` is held on the root prim as `usd-metadata:<field>`, with USD's fallback for a field that the
 * source does not author. A column that several registrations derive is derived by the first registered, since
 * OVStage rejects a column derived twice in one pass; a warning names the column when their rules differ. Apply a
 * population registered later with applyPopulation(). A source that defines `/_IsaacSimStageInputs`, the prim
 * reserved for the stage input record that only seals write (WorldState::recordStageInputs()), is rejected, and so is
 * one that authors an attribute whose name starts with `isaacsim:input:`, reserved for simulation input.
 * @param[in] usdPath Path of the USD file to open.
 * @return Stage identifier registered in the stage cache, or -1 on failure or if the source defines the reserved
 * prim or a reserved attribute.
 * @throws std::runtime_error if bundled schema resources cannot be located or registered.
 */
ISAACSIM_USD_OVSTAGE_API int64_t openStage(const std::string& usdPath);

/**
 * @brief Saves a stage to a USD file.
 * @param[in] stageId Stage identifier returned by createStage() or openStage().
 * @param[in] usdPath Path of the USD file to save.
 * @return Never returns.
 * @throws std::logic_error Always; OVStage does not support this operation.
 */
ISAACSIM_USD_OVSTAGE_API bool saveStage(int64_t stageId, const std::string& usdPath);

/**
 * @brief Unregisters a previously created or opened stage and releases its runtime publications.
 * @details The identifier becomes invalid immediately. Native owners obtained through retainStage() defer
 * destruction of the native instance until their final release.
 * @param[in] stageId Stage identifier returned by createStage() or openStage().
 * @return True if the stage was found and closed; false if it was not found or a WorldState has exclusive use
 * or holds it open through holdStageOpen().
 */
ISAACSIM_USD_OVSTAGE_API bool closeStage(int64_t stageId);

/**
 * @brief Closes a stage as closeStage(int64_t) does, and hands its writers' retained multi-array values to the caller.
 * @details The caller destroys them once it holds no lock that their release may wait for, such as a lock that a
 * Python caller waits for while it holds the interpreter lock, which a value that Python owns takes on release.
 * @param[in] stageId Stage identifier returned by createStage() or openStage().
 * @param[in,out] released Receives the values, appended; unchanged if the stage is not closed.
 * @return True if the stage was found and closed; false if it was not found or a WorldState has exclusive use
 * or holds it open through holdStageOpen().
 */
ISAACSIM_USD_OVSTAGE_API bool closeStageReleasingArrays(int64_t stageId,
                                                        std::vector<common::interfaces::Values::ArrayList>& released);

/**
 * @brief Serializes the stage to a USDA string.
 * @param[in] stageId Stage to serialize.
 * @param[in] layerStackOnly Whether to merge only the root layer stack into one layer, keeping references and payloads
 * as composition arcs. Otherwise the composed stage is flattened.
 * @return Never returns.
 * @throws std::logic_error Always; OVStage does not support this operation.
 */
ISAACSIM_USD_OVSTAGE_API std::string exportStageToString(int64_t stageId, bool layerStackOnly = false);

/**
 * @brief Creates a new in-memory stage populated from a USDA string.
 * @details Populates the same data as openStage(), including every registered population, and rejects a source that
 * defines `/_IsaacSimStageInputs` or authors an `isaacsim:input:` attribute as it does.
 * @param[in] usdString USDA string to import.
 * @return Stage identifier registered in the stage cache, or -1 on failure or if the source defines the reserved
 * prim or a reserved attribute.
 * @throws std::runtime_error if bundled schema resources cannot be located or registered.
 */
ISAACSIM_USD_OVSTAGE_API int64_t importStageFromString(const std::string& usdString);

/**
 * @brief Registers the USD schemas that this library bundles with OVStage, once per process.
 * @details OVStage takes USD schemas only before the first population of a process, and every stage function of this
 * library registers them before it populates. Call this before populating a native stage that this library does not
 * create, such as an `ovstage.Stage` that `ovstage.population` opens, so that the library's own stages can still use
 * the schemas afterwards. A later call does nothing.
 * @throws std::runtime_error if the bundled schema resources cannot be located or registered.
 */
ISAACSIM_USD_OVSTAGE_API void registerBundledSchemas();

/**
 * @brief Registers OVStage population descriptions under a name, such as the name of the physics engine that reads
 * the data they select.
 * @details Names match case-insensitively; registering a name again replaces its descriptions, without populating
 * stages that already hold the name again. The descriptions are validated by populating a scratch stage with them and
 * every other registration, as an import does, so descriptions OVStage rejects are refused instead of failing later
 * imports. Stages opened or imported later populate the descriptions; applyPopulation() populates them into a stage
 * imported before. The descriptions of one registration must not derive the same column twice. A replaced or removed
 * owner is released on the calling thread, once no import or population in progress uses it.
 * @param[in] name Registration name; must not be empty.
 * @param[in] descriptions Descriptions to register. The array is copied; what its entries point at is not.
 * @param[in] count Number of descriptions; must not be zero.
 * @param[in] owner Keeps what the descriptions point at alive until the registration is replaced or removed and no
 * population that uses it is in progress; null when that is static data.
 * @throws std::invalid_argument If @p name is empty, @p descriptions is null, @p count is zero, or OVStage rejects the
 * descriptions.
 */
ISAACSIM_USD_OVSTAGE_API void registerPopulation(const std::string& name,
                                                 const ovstage_population_desc_t* descriptions,
                                                 size_t count,
                                                 std::shared_ptr<const void> owner = nullptr);

/**
 * @brief Removes the descriptions registered under a name.
 * @details Stages they were applied to keep the data they populated.
 * @param[in] name Registration name, matched case-insensitively.
 * @return True if a registration was removed; false if none had the name.
 */
ISAACSIM_USD_OVSTAGE_API bool unregisterPopulation(const std::string& name);

/**
 * @brief Ensures a stage opened or imported from USD holds the descriptions registered under a name, such as the
 * physics engine a simulation is about to run on it.
 * @details Does nothing if those descriptions are already applied to the stage, as they are when they were registered
 * before the stage was opened, or the stage has no USD source, as a stage from createStage() has none; but if making
 * native edits again failed after an earlier population, this retries it, with @p allowRepopulation, at an ordinal of
 * its own and seals it.
 * Otherwise, with @p allowRepopulation, rewrites from USD every attribute the registered descriptions select, and only
 * those, at the stage's next write ordinal, and seals it. Values written directly into the stage since it was opened
 * are reset for those attributes. Edits made natively since the import that population would undo are made again at the
 * population's own ordinal before it is sealed, so no reader at a sealed ordinal sees them undone: applied schema
 * sets edited with applyApi(), removeApi(), removePrimAttribute(), createPrimAttribute(), setPrimAttributeValues() or
 * WorldState writes are restored, and prims removed with removePrim() or WorldState::removePrims(), and
 * attributes removed with removePrimAttribute(), are removed again unless written since. If the population fails,
 * this is still done, best effort, before the ordinal is sealed; applied schema sets it could not write are kept and
 * restored by the next population. The stage must not be authored natively while this runs, since edits made after
 * it reads the edited schema sets are not restored; a simulation applies it while starting, before its participants
 * run. When other populations were applied before, a warning is logged: their data remains, but columns both
 * derive now follow this population.
 * Repopulation also replaces the population scope that later OVStage USD time and change updates
 * (ovstage_population_apply_usd_time(), ovstage_population_apply_usd_changes()) use, which OVStage offers no way to
 * extend: afterwards they update only what this population's descriptions select, not rendering data.
 * @param[in] stageId Stage to populate.
 * @param[in] name Registration name, matched case-insensitively.
 * @param[in] allowRepopulation False for a caller whose readers read the stage as imported, such as an engine attached
 * directly through the physics manager; the stage must then already hold the descriptions, and the call never writes
 * to the stage.
 * @return True if the stage was populated; false if it already held the descriptions or has no USD source.
 * @throws std::invalid_argument If the stage is not open, or it has a USD source and nothing is registered under
 * @p name.
 * @throws std::logic_error If a WorldState has exclusive use of the stage.
 * @throws std::runtime_error If population fails, making native edits again fails, an applied schema set edited
 * natively, or whether its prim exists, cannot be read (then nothing is written, and a later call retries), or
 * population is needed and @p allowRepopulation is false.
 */
ISAACSIM_USD_OVSTAGE_API bool applyPopulation(int64_t stageId, const std::string& name, bool allowRepopulation = true);

/**
 * @brief Gets the registered populations applied to a stage.
 * @param[in] stageId Stage to inspect.
 * @return The registration names in lowercase, in the order they were applied; empty if none is applied or the stage
 * is not open.
 */
ISAACSIM_USD_OVSTAGE_API std::vector<std::string> getAppliedPopulations(int64_t stageId);

/**
 * @brief Checks whether a stage identifier refers to a live stage.
 * @param[in] stageId Stage identifier to validate.
 * @return True if the stage is open and valid.
 */
ISAACSIM_USD_OVSTAGE_API bool isStageValid(int64_t stageId);

/**
 * @brief Returns an opaque pointer to the underlying ovstage_instance_t struct.
 * @param[in] stageId Stage identifier to get the pointer for.
 * @return Opaque pointer to the ovstage_instance_t struct, or nullptr if the stage is not valid.
 */
ISAACSIM_USD_OVSTAGE_API void* getStagePtr(int64_t stageId);

/**
 * @brief Retains the native ovstage_instance_t independently of its public stage identifier.
 * @details The returned owner keeps native resources alive for consumers that may release them after closeStage().
 * It does not prevent public closure, retain runtime publications, or synchronize native API operations.
 * @param[in] stageId Stage identifier to retain while it is still registered.
 * @return Shared opaque native owner, or an empty pointer if the stage is not open.
 */
ISAACSIM_USD_OVSTAGE_API std::shared_ptr<void> retainStage(int64_t stageId);

/**
 * @brief Defines a prim at the given path, creating ancestor prims as needed.
 * @details Missing ancestors are created untyped. Defining an existing prim with its current type rewrites that type.
 * Does nothing if @p stageId is not an open stage.
 * @param[in] stageId Stage to operate on.
 * @param[in] path Absolute SdfPath of the prim to define.
 * @param[in] typeName USD schema type name for the new prim; empty defines an untyped prim.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid absolute prim path string.
 * @throws std::runtime_error If a prim already exists at @p path with a different type, or the native write floor
 *         cannot be read.
 * @throws std::logic_error If a WorldState has exclusive use of the stage.
 * @throws isaacsim::common::interfaces::StatusError If the type of the prim or of an ancestor cannot be read natively;
 *         nothing is written.
 * @throws std::invalid_argument If @p path is `/_IsaacSimStageInputs` or a prim under it, which is reserved for the
 *         stage input record.
 */
ISAACSIM_USD_OVSTAGE_API void definePrim(int64_t stageId, const std::string& path, const std::string& typeName = "Xform");

/**
 * @brief Moves a prim from one path to another within the same stage.
 * @param[in] stageId Stage to operate on.
 * @param[in] targetPath Absolute SdfPath of the prim to move.
 * @param[in] destinationPath Absolute SdfPath of the desired new location.
 * @return Never returns.
 * @throws std::logic_error Always; OVStage does not support this operation.
 */
ISAACSIM_USD_OVSTAGE_API std::tuple<bool, std::string> movePrim(int64_t stageId,
                                                                const std::string& targetPath,
                                                                const std::string& destinationPath);

/**
 * @brief Removes a prim, tombstoning all of its own attributes; its descendants are kept and must be removed
 * separately.
 * @param[in] stageId Stage to operate on.
 * @param[in] path Absolute SdfPath of the prim to remove.
 * @return True if the prim was removed.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 * @throws std::logic_error If a WorldState has exclusive use of the stage.
 * @throws std::runtime_error If the native write floor cannot be read.
 * @throws std::invalid_argument If @p path is `/_IsaacSimStageInputs` or a prim under it, which is reserved for the
 *         stage input record.
 */
ISAACSIM_USD_OVSTAGE_API bool removePrim(int64_t stageId, const std::string& path);

/**
 * @brief Traverses the prim subtree rooted at @p path, invoking @p callback for each prim.
 * @param[in] stageId Stage to operate on.
 * @param[in] path Absolute SdfPath of the root prim to start traversal from.
 * @param[in] callback Invoked with the SdfPath string of each visited prim, parents before children.
 *                     Return false to skip that prim's descendants; traversal continues with its siblings and the
 *                     rest of the subtree. This differs from the openusd backend, where false stops the traversal.
 */
ISAACSIM_USD_OVSTAGE_API void traversePrim(int64_t stageId,
                                           const std::string& path,
                                           std::function<bool(const std::string&)> callback);

/**
 * @brief Returns the stage's metersPerUnit and kilogramsPerUnit scale factors.
 * @param[in] stageId Stage to query.
 * @return Never returns.
 * @throws std::logic_error Always; OVStage does not support this operation.
 */
ISAACSIM_USD_OVSTAGE_API std::tuple<float, float> getStageUnits(int64_t stageId);

/**
 * @brief Sets the stage's physical unit scale factors.
 * @param[in] stageId Stage to modify.
 * @param[in] metersPerUnit Meters per scene unit. Unchanged if nullopt.
 * @param[in] kilogramsPerUnit Kilograms per mass unit. Unchanged if nullopt.
 * @throws std::logic_error Always; OVStage does not support this operation.
 */
ISAACSIM_USD_OVSTAGE_API void setStageUnits(int64_t stageId,
                                            std::optional<float> metersPerUnit = std::nullopt,
                                            std::optional<float> kilogramsPerUnit = std::nullopt);

/**
 * @brief Returns the stage's up-axis token (e.g. "Y" or "Z").
 * @param[in] stageId Stage to query.
 * @return Never returns.
 * @throws std::logic_error Always; OVStage does not support this operation.
 */
ISAACSIM_USD_OVSTAGE_API std::string getStageUpAxis(int64_t stageId);

/**
 * @brief Sets the stage's up-axis.
 * @param[in] stageId Stage to modify.
 * @param[in] upAxis Up-axis token, e.g. "Y" or "Z".
 * @throws std::logic_error Always; OVStage does not support this operation.
 */
ISAACSIM_USD_OVSTAGE_API void setStageUpAxis(int64_t stageId, const std::string& upAxis);

/**
 * @brief Returns the stage's start time code, end time code, and time codes per second.
 * @param[in] stageId Stage to query.
 * @return Never returns.
 * @throws std::logic_error Always; OVStage does not support this operation.
 */
ISAACSIM_USD_OVSTAGE_API std::tuple<float, float, float> getStageTimeCode(int64_t stageId);

/**
 * @brief Sets the stage's time code range and rate.
 * @param[in] stageId Stage to modify.
 * @param[in] startTimeCode Start of the animation range. Unchanged if nullopt.
 * @param[in] endTimeCode End of the animation range. Unchanged if nullopt.
 * @param[in] timeCodesPerSecond Playback rate in time codes per second. Unchanged if nullopt.
 * @throws std::logic_error Always; OVStage does not support this operation.
 */
ISAACSIM_USD_OVSTAGE_API void setStageTimeCode(int64_t stageId,
                                               std::optional<float> startTimeCode = std::nullopt,
                                               std::optional<float> endTimeCode = std::nullopt,
                                               std::optional<float> timeCodesPerSecond = std::nullopt);

/**
 * @brief Adds a USD reference arc to a prim, defining it first if it does not exist.
 * @param[in] stageId Stage to operate on.
 * @param[in] path Absolute SdfPath of the referencing prim.
 * @param[in] usdPath File path or asset URL of the referenced USD asset.
 * @param[in] typeName USD schema type name used when the prim is created.
 * @throws std::logic_error Always; OVStage does not support this operation.
 */
ISAACSIM_USD_OVSTAGE_API void addReferenceToStage(int64_t stageId,
                                                  const std::string& path,
                                                  const std::string& usdPath,
                                                  const std::string& typeName = "Xform");

/**
 * @brief Generates a human-readable representation of the stage hierarchy.
 * @param[in] stageId Stage to represent.
 * @param[in] mode Representation format. Supported values:
 *                 - "tree": one line per prim, starting at the pseudo-root, formatted as "name (type)" and indented
 *                   to show parent–child relationships.
 *                 - "list": one line per prim, excluding the pseudo-root, formatted as "path (type)".
 * @return String containing the stage representation; "type" is the result of getTypeName().
 * @throws std::invalid_argument If @p mode is not "tree" or "list", or @p stageId is not an open stage.
 */
ISAACSIM_USD_OVSTAGE_API std::string generateStageRepresentation(int64_t stageId, const std::string& mode = "tree");

/**
 * @brief Finds prim paths on the stage that match a path or a regular-expression pattern.
 * @details The search mode depends on @p path and @p traverse:
 * - If @p path is the absolute path of an existing prim, returns that path, or with @p traverse that prim and all of
 *   its descendants, parents before children.
 * - Otherwise, with @p traverse, @p path is an ECMAScript regular expression that must match a prefix of a full prim
 *   path; every prim of the stage, including the pseudo-root (unlike the OpenUSD backend), is tested.
 * - Otherwise, without @p traverse, leading and trailing "/" are stripped from @p path and it is split on "/". Each
 *   segment is a regular expression that must match a whole prim name at the corresponding depth below the
 *   pseudo-root.
 *
 * An invalid regular expression returns an empty list.
 * @param[in] stageId Stage to search.
 * @param[in] path Prim path or pattern string.
 * @param[in] traverse Selects the search mode described above.
 * @return List of matching absolute SdfPath strings.
 * @throws std::invalid_argument If @p stageId is not an open stage. Inputs that need no stage read, such as an empty
 *         @p path without @p traverse, return an empty list instead.
 */
ISAACSIM_USD_OVSTAGE_API std::vector<std::string> findMatchingPrimPaths(int64_t stageId,
                                                                        const std::string& path,
                                                                        bool traverse = false);

// SdfPath

/**
 * @brief Checks whether a string passes OVStage's path syntax check.
 * @details This is a character check, not a full SdfPath parse: relative paths are accepted, and so are some strings
 * SdfPath rejects, such as "/a b".
 * @param[in] path String to validate.
 * @return True if the string is non-empty, contains no characters below 0x20 or any of ?#<>"|*, contains no "//", and
 * does not end with "/" unless it is "/".
 */
ISAACSIM_USD_OVSTAGE_API bool isValidPathString(const std::string& path);

// Prim

/**
 * @brief Checks whether the prim at @p path exists and is valid on the stage.
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @return True if the prim exists and is valid; false if it does not exist or @p path is relative.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid prim path string.
 */
ISAACSIM_USD_OVSTAGE_API bool isPrimValid(int64_t stageId, const std::string& path);

/**
 * @brief Returns the name component of a prim's path.
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @return Name string (last element of the path).
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OVSTAGE_API std::string getName(int64_t stageId, const std::string& path);

/**
 * @brief Returns the schema type name of a prim (e.g. "Xform", "Mesh").
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @return Type name string, or empty if the prim has no type or its type cannot be read natively.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OVSTAGE_API std::string getTypeName(int64_t stageId, const std::string& path);

/**
 * @brief Returns the absolute path of a prim's parent.
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @return Parent path string, or empty for the pseudo-root.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OVSTAGE_API std::string getParent(int64_t stageId, const std::string& path);

/**
 * @brief Returns the absolute paths of a prim's direct children.
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @return List of child path strings.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OVSTAGE_API std::vector<std::string> getChildren(int64_t stageId, const std::string& path);

/**
 * @brief Checks whether a prim is or derives from a given schema type.
 * @details Uses usd-ancestor-types from population when present. Without that metadata, uses a
 *          built-in parent table that includes the OmniSensor types. Other unpopulated types match
 *          only themselves. Direct type writes through setPrimAttributeValues replace ancestry using that table.
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] schemaType USD schema type name to test against.
 * @return True if the prim's type is or derives from @p schemaType; false if its type cannot be read natively.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OVSTAGE_API bool isA(int64_t stageId, const std::string& path, const std::string& schemaType);

/**
 * @brief Checks whether an applied API schema is applied to a prim.
 * @details A prim's applied schemas are the registered schemas population records in `usd-schemas` together with every
 * imported name in `usd-metadata:apiSchemas`. Readers outside this library that read the native stage, such as sensor
 * providers and renderers, see only `usd-schemas`: registered schemas and names applied with applyApi(). An imported
 * unregistered name, or a name written to `usd-metadata:apiSchemas` directly, is reported here but not to them.
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] schemaType Applied API schema type name (SingleApplyAPI or MultipleApplyAPI kind).
 * @param[in] instanceName Instance name for multiple-apply schemas; @c std::nullopt for single-apply. An empty string
 *                         is used as an instance name, giving the schema id @c "<schemaType>:".
 * @return True if the schema id is in the prim's applied schemas. @p schemaType is not validated, so an unknown name
 *         returns false, as does any name when the prim's native schema columns cannot be read.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OVSTAGE_API bool hasApi(int64_t stageId,
                                     const std::string& path,
                                     const std::string& schemaType,
                                     const std::optional<std::string>& instanceName = std::nullopt);

/**
 * @brief Applies an API schema to a prim.
 * @details Writes the prim's whole applied-schema set, with @p schemaType, to both `usd-schemas` and
 * `usd-metadata:apiSchemas`. A schema that hasApi() reports only because it was imported unregistered is still written,
 * so that readers that see only `usd-schemas` see it too.
 * @param[in] stageId Stage to operate on.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] schemaType Applied API schema type name (SingleApplyAPI or MultipleApplyAPI kind).
 * @param[in] instanceName Instance name for multiple-apply schemas; @c std::nullopt for single-apply. An empty string
 *                         is used as an instance name, giving the schema id @c "<schemaType>:".
 * @return True if the schema was applied or was already applied; false if the native path dictionary or a write
 *         ordinal is unavailable, or the prim's applied schemas cannot be read, in which case nothing is written.
 *         @p schemaType is not validated, so an unknown name is written as given.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 * @throws std::logic_error If a WorldState has exclusive use of the stage.
 * @throws std::runtime_error If the native write floor cannot be read.
 * @throws isaacsim::common::interfaces::StatusError If the native schema write fails; its reserved ordinal is still
 *         sealed, and the prim may hold a partial write.
 * @throws std::invalid_argument If @p path is `/_IsaacSimStageInputs` or a prim under it, which is reserved for the
 *         stage input record.
 */
ISAACSIM_USD_OVSTAGE_API bool applyApi(int64_t stageId,
                                       const std::string& path,
                                       const std::string& schemaType,
                                       const std::optional<std::string>& instanceName = std::nullopt);

/**
 * @brief Removes an applied API schema from a prim.
 * @param[in] stageId Stage to operate on.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] schemaType Applied API schema type name (SingleApplyAPI or MultipleApplyAPI kind).
 * @param[in] instanceName Instance name for multiple-apply schemas; @c std::nullopt for single-apply. An empty string
 *                         is used as an instance name, giving the schema id @c "<schemaType>:".
 * @return True if the schema was removed; false if it was not applied, the native path dictionary or a write
 *         ordinal is unavailable, or the prim's applied schemas cannot be read, in which case nothing is written.
 *         @p schemaType is not validated.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 * @throws std::logic_error If a WorldState has exclusive use of the stage.
 * @throws std::runtime_error If the native write floor cannot be read.
 * @throws isaacsim::common::interfaces::StatusError If the native schema write fails; its reserved ordinal is still
 *         sealed, and the prim may hold a partial write.
 * @throws std::invalid_argument If @p path is `/_IsaacSimStageInputs` or a prim under it, which is reserved for the
 *         stage input record.
 */
ISAACSIM_USD_OVSTAGE_API bool removeApi(int64_t stageId,
                                        const std::string& path,
                                        const std::string& schemaType,
                                        const std::optional<std::string>& instanceName = std::nullopt);

/**
 * @brief Returns the list of API schema names applied to a prim.
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @return List of applied API schema identifier strings; empty if the prim's native schema columns cannot be read.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OVSTAGE_API std::vector<std::string> getAppliedSchemas(int64_t stageId, const std::string& path);

/**
 * @brief Returns the variant sets and their available or selected variants for a prim.
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] selection If true, returns the selected variant per set; if false, returns all available variants.
 * @return Never returns.
 * @throws std::logic_error Always; OVStage does not support this operation.
 */
ISAACSIM_USD_OVSTAGE_API std::unordered_map<std::string, std::vector<std::string>> getVariants(int64_t stageId,
                                                                                               const std::string& path,
                                                                                               bool selection = true);

/**
 * @brief Sets variant selections on a prim's variant sets.
 * @param[in] stageId Stage to operate on.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] variants Map from variant set name to the desired variant selection(s).
 * @throws std::logic_error Always; OVStage does not support this operation.
 */
ISAACSIM_USD_OVSTAGE_API void setVariants(int64_t stageId,
                                          const std::string& path,
                                          const std::unordered_map<std::string, std::vector<std::string>>& variants);

// Prim Attribute

/**
 * @brief Declares an attribute on a prim, without a value.
 * @details Stores the type, in OV Sim Data API spelling such as `double3_array`, in the token attribute
 * `<attributeName>-type`. The attribute has no value until its first write: hasPrimAttributeValue() returns false
 * and getPrimAttributeValues() returns no rows. getPrimAttributeTypeName() returns the declared type, and the first
 * write stores values of that type. An attribute whose name starts with `usd-` or contains `-` has no such record;
 * it is created with a zero value of the type instead, or an empty array.
 * @param[in] stageId Stage to operate on.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] attributeName Name of the attribute to create.
 * @param[in] typeName SdfValueTypeName string for the attribute (e.g. "float", "double3[]").
 * @return True if the attribute was declared or created, or already has a value or a declaration of the same stored
 *         type, in which case nothing is written; false if a native step of creating a zero value fails.
 * @throws std::invalid_argument If @p stageId is not an open stage, @p typeName is not a known type name, or the
 *         attribute already has a value or a declaration of a different stored type.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 * @throws std::logic_error If a WorldState has exclusive use of the stage.
 * @throws std::runtime_error If the native write floor cannot be read.
 * @throws std::invalid_argument If @p path is `/_IsaacSimStageInputs` or a prim under it, or @p attributeName is
 *         `_isaacsim:stageInputWatermarks`, which are reserved for the stage input record, or it starts
 *         with `isaacsim:input:`, which is reserved for simulation input.
 */
ISAACSIM_USD_OVSTAGE_API bool createPrimAttribute(int64_t stageId,
                                                  const std::string& path,
                                                  const std::string& attributeName,
                                                  const std::string& typeName);

/**
 * @brief Removes an attribute from a prim: its value and its declared type, as createPrimAttribute() records it.
 * @details Removing `usd-schemas` also removes the API schema names imported into `usd-metadata:apiSchemas`, so the
 * prim reports no applied schema.
 * @param[in] stageId Stage to operate on.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] attributeName Name of the attribute to remove.
 * @return True if the attribute was removed; false if no write ordinal is available or the native removal fails.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 * @throws isaacsim::common::exceptions::AttributeNameError If the prim has no attribute named @p attributeName.
 * @throws std::logic_error If a WorldState has exclusive use of the stage.
 * @throws std::runtime_error If the native write floor cannot be read.
 * @throws std::invalid_argument If @p path is `/_IsaacSimStageInputs` or a prim under it, or @p attributeName is
 *         `_isaacsim:stageInputWatermarks`, which are reserved for the stage input record, or it starts
 *         with `isaacsim:input:`, which is reserved for simulation input.
 */
ISAACSIM_USD_OVSTAGE_API bool removePrimAttribute(int64_t stageId,
                                                  const std::string& path,
                                                  const std::string& attributeName);

/**
 * @brief Returns the connection sources of an attribute.
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] attributeName Name of the attribute to inspect.
 * @return Never returns.
 * @throws std::logic_error Always; OVStage does not support this operation.
 */
ISAACSIM_USD_OVSTAGE_API std::vector<std::string> getPrimAttributeConnections(int64_t stageId,
                                                                              const std::string& path,
                                                                              const std::string& attributeName);

/**
 * @brief Replaces the connection sources of an existing attribute.
 * @param[in] stageId Stage to operate on.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] attributeName Name of the attribute to connect.
 * @param[in] sources Source attribute paths (e.g. "/World/Material/Shader.outputs:surface").
 * @return Never returns.
 * @throws std::logic_error Always; OVStage does not support this operation.
 */
ISAACSIM_USD_OVSTAGE_API bool setPrimAttributeConnections(int64_t stageId,
                                                          const std::string& path,
                                                          const std::string& attributeName,
                                                          const std::vector<std::string>& sources);

/**
 * @brief Read direct relationship targets, in authored order, without forwarding.
 * @param[in] stageId Stage to query.
 * @param[in] path Existing prim path.
 * @param[in] relationshipName Relationship name.
 * @return Absolute target paths, or an empty list if @p relationshipName is absent or names an attribute.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 * @throws isaacsim::common::interfaces::Status If the native read fails.
 */
ISAACSIM_USD_OVSTAGE_API std::vector<std::string> getPrimRelationshipTargets(int64_t stageId,
                                                                             const std::string& path,
                                                                             const std::string& relationshipName);

/**
 * @brief Replace relationship targets, creating a non-custom relationship if absent.
 * @details Name and target validation is delegated to the OVStage runtime.
 * @param[in] stageId Stage to edit.
 * @param[in] path Existing prim path.
 * @param[in] relationshipName Relationship name.
 * @param[in] targets Absolute prim paths; targets need not exist. Empty clears the targets.
 * @return Always true; failures throw.
 * @throws std::invalid_argument If @p stageId is not an open stage, or @p relationshipName names an existing
 *         attribute.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 * @throws isaacsim::common::interfaces::Status If the runtime rejects the name or a target, or a native write fails.
 * @throws std::logic_error If a WorldState has exclusive use of the stage.
 * @throws std::runtime_error If the native write floor cannot be read.
 * @throws std::invalid_argument If @p path is `/_IsaacSimStageInputs` or a prim under it, or @p relationshipName is
 *         `_isaacsim:stageInputWatermarks`, which are reserved for the stage input record, or it starts
 *         with `isaacsim:input:`, which is reserved for simulation input.
 */
ISAACSIM_USD_OVSTAGE_API bool setPrimRelationshipTargets(int64_t stageId,
                                                         const std::string& path,
                                                         const std::string& relationshipName,
                                                         const std::vector<std::string>& targets);

/**
 * @brief Read one metadata field of a property on each prim.
 * @details OVStage stores a field in the "<property>:usd-metadata:<key>" attribute, as population does for requested
 * metadata, and reads it as an attribute: text as strings, token arrays as string lists, and numeric values as arrays
 * with one row per prim. Interpolation is read first from the "<property>:interpolation" companion that the rendering
 * domain populates for primvars and renderers consume. A field that some selected prims store and others do not reads
 * as an empty list, as getPrimAttributeValues() reads an attribute that a selected prim lacks.
 * @param[in] stageId Stage to query.
 * @param[in] paths Existing prim paths.
 * @param[in] propertyName Attribute or relationship name.
 * @param[in] key Metadata field name, such as "interpolation". Keys are not validated.
 * @return The values, one per path; empty strings if no prim stores the field, or an empty
 *         @c std::vector<std::string> if only some prims store it.
 * @throws isaacsim::common::exceptions::AttributeNameError if the property does not exist.
 * @throws std::invalid_argument if the paths are empty.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 * @throws isaacsim::common::interfaces::StatusError With StatusCode::eInvalidArgument and the
 *         `interfaces::details::g_kIncompatibleRowsDetail` detail if the prims store numeric arrays of different
 *         lengths, as getPrimAttributeValues() does.
 */
ISAACSIM_USD_OVSTAGE_API AttributeValues getPrimPropertyMetadata(int64_t stageId,
                                                                 const std::vector<std::string>& paths,
                                                                 const std::string& propertyName,
                                                                 const std::string& key);

/**
 * @brief Store one metadata field of a property on each prim.
 * @details Values are stored in the "<property>:usd-metadata:<key>" attribute, converted to its stored element type and
 * layout. A new field is stored as a token for strings, a token array for string lists, and the values' scalar type
 * for numeric values, with integers stored as "int" or "uint": one scalar per prim for values of shape (prims), and one
 * array per prim, even of one element, for values of shape (prims, K) or (prims, K, 1), the shape array fields read as.
 * A field that none of the given prims stores but other prims of the stage do keeps their type, so that it never holds
 * values of different types, such as scalars and arrays, on different prims. Interpolation also updates the
 * "<property>:interpolation" companion that renderers consume, and must be a string. Every prim, property and storage
 * type is validated before any value is stored.
 * @param[in] stageId Stage to edit.
 * @param[in] paths Existing prim paths.
 * @param[in] propertyName Attribute or relationship name.
 * @param[in] key Metadata field name, such as "interpolation". Keys are not validated.
 * @param[in] values Values to store, one per path.
 * @return Whether the write succeeded.
 * @throws isaacsim::common::exceptions::AttributeNameError if the property does not exist.
 * @throws std::invalid_argument if the value count does not match the path count, or the values do not match the
 *         stored type or have no supported type.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 * @throws std::logic_error If a WorldState has exclusive use of the stage.
 * @throws std::runtime_error If the native write floor cannot be read.
 * @throws std::invalid_argument If a path is `/_IsaacSimStageInputs` or a prim under it, or @p propertyName is
 *         `_isaacsim:stageInputWatermarks`, which are reserved for the stage input record, or it starts
 *         with `isaacsim:input:`, which is reserved for simulation input.
 */
ISAACSIM_USD_OVSTAGE_API bool setPrimPropertyMetadata(int64_t stageId,
                                                      const std::vector<std::string>& paths,
                                                      const std::string& propertyName,
                                                      const std::string& key,
                                                      const AttributeValues& values);

/**
 * @brief Returns the SdfValueTypeName string of an attribute (e.g. "float", "double3[]").
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] attributeName Name of the attribute to inspect.
 * @return Type name string inferred from the stored value layout, or, for an attribute declared by
 *         createPrimAttribute() without a value, the declared type. Types that share a layout resolve to one name,
 *         and a layout without a known type name returns an empty string. A string name that Isaac's schemas
 *         declare, stored as dictionary ids, is named `string` or `string[]`; other ids are named `uint64`. An `extent`
 * that population stores as six doubles, the type the rendering domain pins it in, is named `float3[]`, as its values
 * read.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 * @throws isaacsim::common::exceptions::AttributeNameError If the attribute does not exist.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid prim path string.
 */
ISAACSIM_USD_OVSTAGE_API std::string getPrimAttributeTypeName(int64_t stageId,
                                                              const std::string& path,
                                                              const std::string& attributeName);

/**
 * @brief Returns the type name of an attribute's stored layout, as writers lay values out by it.
 * @details As getPrimAttributeTypeName(), except that a string name Isaac's schemas declare, which population stores
 * as dictionary ids, is named `uint64` or `uint64[]`, as it is stored and takes writes, not `string`.
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] attributeName Name of the attribute to inspect.
 * @return The type name, or an empty string for a layout without one.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 * @throws isaacsim::common::exceptions::AttributeNameError If the attribute does not exist.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid prim path string.
 */
ISAACSIM_USD_OVSTAGE_API std::string getStoredPrimAttributeTypeName(int64_t stageId,
                                                                    const std::string& path,
                                                                    const std::string& attributeName);

/**
 * @brief Returns the names of the values a prim holds in the native stage, without OVStage's storage of other data.
 * @details Lists authored and populated values. Left out: relationships, hidden `_` and `usd-` names, property metadata
 * (`<property>:usd-metadata:<key>` and the single-token `<property>:interpolation` companion), and the single-token
 * `<name>-type` record of a declared type. Differences from OpenUSD:
 * - Attributes without a value (unpopulated schema attributes, declared-only attributes) are not listed, and values
 *   that OVStage and the rendering domain store for their own use are, such as `omni:fabric:worldMatrix`, `omni:xform`
 *   and `omni:rtx:skip`.
 * - Names are always sorted by byte value, so `B` precedes `a`; an authored `propertyOrder` is ignored.
 * - A populated `<property>:interpolation` companion left after removePrimAttribute() removed its property is listed.
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @return The names, sorted by byte value.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If @p path is relative or no prim exists at it.
 * @throws isaacsim::common::interfaces::Status The status of a failed native lookup or read.
 */
ISAACSIM_USD_OVSTAGE_API std::vector<std::string> getPrimAttributeNames(int64_t stageId, const std::string& path);

/**
 * @brief Test whether an attribute has a value in the native stage, independent of truthiness.
 * @details Includes defaults copied during population. Does not resolve absent schema defaults for authored prims.
 * @param[in] stageId Open stage identifier.
 * @param[in] path Prim path.
 * @param[in] attributeName Attribute name.
 * @return False for a missing attribute, an attribute declared by createPrimAttribute() without a value, or a
 *         relationship; true even for zero, false, or empty attribute values.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OVSTAGE_API bool hasPrimAttributeValue(int64_t stageId,
                                                    const std::string& path,
                                                    const std::string& attributeName);

/**
 * @brief Not supported by OVStage; always throws. Use isA() to test the ancestry of a prim.
 * @param[in] typeName USD prim type name.
 * @return Never returns.
 * @throws std::logic_error Always.
 */
ISAACSIM_USD_OVSTAGE_API std::vector<std::string> getPrimTypeHierarchy(const std::string& typeName);

/**
 * @brief Not supported by OVStage; always throws.
 * @param[in] appliedSchemas Applied schema tokens, including instance suffixes.
 * @return Never returns.
 * @throws std::logic_error Always.
 */
ISAACSIM_USD_OVSTAGE_API std::vector<std::string> getSchemaHierarchy(const std::vector<std::string>& appliedSchemas);

/**
 * @brief Reads an attribute's value from multiple prims in a single call.
 * @param[in] stageId Stage to query.
 * @param[in] paths List of absolute SdfPath strings to read from.
 * @param[in] attributeName Name of the attribute to read.
 * @return Attribute values across all requested prims. Paths are not validated: if the native read fails, or any
 *         path has no value for @p attributeName (including a path with no prim), returns an empty
 *         @c std::vector<std::string>. An `extent` that population stores as six doubles, the type the rendering
 *         domain pins it in, reads as OpenUSD reads the `float3[]`: float32 of shape (prims, 2, 3), its minimum then
 *         maximum point. Values read as one row per prim, so every prim must store the same element type and shape,
 *         and every prim's numeric array the same length; text arrays, such as `string[]`, may differ in length.
 *         Roles of one layout, such as `point3f[]` and `float3[]`, read together. A string name that Isaac's schemas
 * declare reads as text, from its dictionary ids and its byte strings alike; other populated strings read as their
 * `uint64` dictionary ids.
 * @throws isaacsim::common::interfaces::Status With StatusCode::eInvalidArgument if a declared string name holds a
 *         nonzero id that names no string of the stage.
 * @throws std::invalid_argument If @p paths is empty or @p stageId is not an open stage.
 * @throws isaacsim::common::interfaces::StatusError With StatusCode::eInvalidArgument and an `attribute` detail if
 *         the prims store the attribute in different element types or shapes, such as `float3` beside `double3` or
 *         `float` beside `float[]`; also with the `interfaces::details::g_kIncompatibleRowsDetail` detail if the
 *         prims' arrays of one type differ in length, as a WorldState read of such rows fails. Read each prim on its
 *         own instead.
 * @warning On OVStage, a read that selects prims storing the attribute together with prims that show an unauthored
 *          schema fallback of another type can return the fallback's bytes read as the stored type, or read that prim
 *          as if it had no value. Read such prims separately.
 */
ISAACSIM_USD_OVSTAGE_API AttributeValues getPrimAttributeValues(int64_t stageId,
                                                                const std::vector<std::string>& paths,
                                                                const std::string& attributeName);

/**
 * @brief Writes an attribute's value to multiple prims in a single call.
 * @param[in] stageId Stage to operate on.
 * @param[in] paths List of absolute SdfPath strings to write to.
 * @param[in] attributeName Name of the attribute to write.
 * @param[in] values Values to write; must be compatible with the attribute's type.
 * @details All paths are written in one native upsert; paths are not validated against existing prims. String values
 *          create the attribute when no selected prim has it. Numeric values are converted to the existing column type.
 *          Numeric values of an array attribute hold one array per prim along their first axis, and the rest of
 *          their shape is that prim's array of whole elements, either flattened or with the axes after the second
 *          holding one element: for a `point3f[]`, (prims, 3K) or (prims, K, 3), and for a `matrix4d[]`, also
 *          (prims, K, 4, 4). A 0-D value is one prim's array of one element.
 *          An `extent` stored as six doubles takes numeric values of shape (prims, 2, 3), as it reads, or of its
 *          stored shape (prims, 6), and stores them as six doubles. Numeric `omni:xform` values are one matrix of 16
 *          values per prim; they are recorded as authored transforms, and a singular matrix, such as a zero scale, is
 *          stored as given.
 * @return One flag per path, all with the same value: false if the numeric native write could not be enqueued,
 *         otherwise true.
 * @throws std::invalid_argument If @p paths is empty or @p stageId is not an open stage; if the string or nested-text
 *         row count does not match @p paths; if nested text values target an attribute that is not a declared token[]
 *         or asset[] array; if @c usd-prim-type values are not one type name per path; if a fixed-size numeric
 *         value holds fewer bytes than @p paths needs; if values for an `extent` stored as six doubles are not
 *         numbers of one of the shapes it takes; or if an `omni:xform` matrix is not finite or not affine (last
 *         column (0, 0, 0, 1)). Nothing is written when it throws.
 * @throws isaacsim::common::interfaces::StatusError With StatusCode::eInvalidArgument and an `attribute` detail if
 *         numeric values of an array attribute do not hold one array per prim of whole elements; nothing is written.
 * @throws isaacsim::common::exceptions::AttributeNameError If @p values is numeric and no selected prim has
 *         @p attributeName.
 * @throws isaacsim::common::interfaces::Status If text values cannot be prepared or a text write fails.
 * @throws std::logic_error If a WorldState has exclusive use of the stage.
 * @throws std::runtime_error If the native write floor cannot be read.
 * @throws isaacsim::common::interfaces::StatusError If writing `usd-prim-type` and a prim's current type cannot be read
 *         natively; nothing is written.
 * @throws std::invalid_argument If a path is `/_IsaacSimStageInputs` or a prim under it, or @p attributeName is
 *         `_isaacsim:stageInputWatermarks`, which are reserved for the stage input record, or it starts
 *         with `isaacsim:input:`, which is reserved for simulation input.
 */
ISAACSIM_USD_OVSTAGE_API std::vector<bool> setPrimAttributeValues(int64_t stageId,
                                                                  const std::vector<std::string>& paths,
                                                                  const std::string& attributeName,
                                                                  const AttributeValues& values);

// Xform

/**
 * @brief Not supported by OVStage; always throws.
 *
 * The openusd backend normalizes the prim to the transform ops order [xformOp:translate, xformOp:orient,
 * xformOp:scale]. OVStage stores local transforms in the @c omni:xform matrix attribute and does not implement this
 * operation.
 *
 * @param[in] stageId Ignored.
 * @param[in] path Ignored.
 * @throws std::logic_error Always.
 */
ISAACSIM_USD_OVSTAGE_API void resetXformOpProperties(int64_t stageId, const std::string& path);

/**
 * @brief Returns the local scales of the given Xformable prims.
 * @param[in] stageId Stage to query.
 * @param[in] paths List of absolute SdfPath strings of Xformable prims.
 * @return Array of shape ``(N, 3)`` containing ``[sx, sy, sz]`` for each prim.
 * @throws std::invalid_argument If @p stageId is not an open stage, or any prim is not Xformable.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 */
ISAACSIM_USD_OVSTAGE_API array::Array getXformLocalScales(int64_t stageId, const std::vector<std::string>& paths);

/**
 * @brief Sets the local scales of the given Xformable prims.
 * @details Preserves the existing local translation and rotation.
 * @param[in] stageId Stage to operate on.
 * @param[in] paths List of absolute SdfPath strings of Xformable prims.
 * @param[in] scales Array of shape ``(N, 3)`` containing ``[sx, sy, sz]`` for each prim.
 * @throws std::invalid_argument If @p stageId is not an open stage, or any prim is not Xformable.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 * @throws std::invalid_argument If a provided array's row count does not match @p paths size, or any row has the wrong
 * length.
 * @throws std::logic_error If a WorldState has exclusive use of the stage.
 * @throws std::runtime_error If the native write floor cannot be read.
 * @throws std::invalid_argument If a path is `/_IsaacSimStageInputs` or a prim under it, which is reserved for the
 *         stage input record.
 */
ISAACSIM_USD_OVSTAGE_API void setXformLocalScales(int64_t stageId,
                                                  const std::vector<std::string>& paths,
                                                  const array::Array& scales);

/**
 * @brief Returns the local poses of the given Xformable prims.
 * @param[in] stageId Stage to query.
 * @param[in] paths List of absolute SdfPath strings of Xformable prims.
 * @return Tuple of two arrays:
 *         - translations of shape ``(N, 3)`` containing ``[x, y, z]`` for each prim;
 *         - orientations of shape ``(N, 4)`` containing xyzw-ordered quaternions for each prim.
 * @throws std::invalid_argument If @p stageId is not an open stage, or any prim is not Xformable.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 */
ISAACSIM_USD_OVSTAGE_API std::tuple<array::Array, array::Array> getXformLocalPoses(int64_t stageId,
                                                                                   const std::vector<std::string>& paths);

/**
 * @brief Sets the local poses of the given Xformable prims.
 * @details Only the specified components are updated; unspecified ones are read from the current transform.
 *          Preserves the existing local scale.
 * @param[in] stageId Stage to operate on.
 * @param[in] paths List of absolute SdfPath strings of Xformable prims.
 * @param[in] translations Optional array of shape ``(N, 3)`` with ``[x, y, z]`` local translations.
 * @param[in] orientations Optional array of shape ``(N, 4)`` with xyzw-ordered local orientations. When both arrays
 *                         are omitted, the function does nothing.
 * @throws std::invalid_argument If @p stageId is not an open stage, or any prim is not Xformable.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 * @throws std::invalid_argument If a provided array's row count does not match @p paths size, or any row has the wrong
 * length.
 * @throws std::logic_error If a WorldState has exclusive use of the stage.
 * @throws std::runtime_error If the native write floor cannot be read.
 * @throws std::invalid_argument If a path is `/_IsaacSimStageInputs` or a prim under it, which is reserved for the
 *         stage input record.
 */
ISAACSIM_USD_OVSTAGE_API void setXformLocalPoses(int64_t stageId,
                                                 const std::vector<std::string>& paths,
                                                 const std::optional<array::Array>& translations = std::nullopt,
                                                 const std::optional<array::Array>& orientations = std::nullopt);

/**
 * @brief Returns the world poses of the given Xformable prims.
 * @param[in] stageId Stage to query.
 * @param[in] paths List of absolute SdfPath strings of Xformable prims.
 * @return Tuple of two arrays:
 *         - positions of shape ``(N, 3)`` containing ``[x, y, z]`` for each prim;
 *         - orientations of shape ``(N, 4)`` containing xyzw-ordered quaternions for each prim.
 * @throws std::invalid_argument If @p stageId is not an open stage, or any prim is not Xformable.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 */
ISAACSIM_USD_OVSTAGE_API std::tuple<array::Array, array::Array> getXformWorldPoses(int64_t stageId,
                                                                                   const std::vector<std::string>& paths);

/**
 * @brief Sets the world poses of the given Xformable prims.
 * @details Only the specified components are updated; unspecified ones are read from the current world transform.
 *          Preserves the existing local scale.
 * @param[in] stageId Stage to operate on.
 * @param[in] paths List of absolute SdfPath strings of Xformable prims.
 * @param[in] positions Optional array of shape ``(N, 3)`` with ``[x, y, z]`` world positions.
 * @param[in] orientations Optional array of shape ``(N, 4)`` with xyzw-ordered world orientations. When both arrays
 *                         are omitted, the function does nothing.
 * @throws std::invalid_argument If @p stageId is not an open stage, or any prim is not Xformable.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 * @throws std::invalid_argument If a provided array's row count does not match @p paths size, or any row has the wrong
 * length.
 * @throws std::logic_error If a WorldState has exclusive use of the stage.
 * @throws std::runtime_error If the native write floor cannot be read.
 * @throws std::invalid_argument If a path is `/_IsaacSimStageInputs` or a prim under it, which is reserved for the
 *         stage input record.
 */
ISAACSIM_USD_OVSTAGE_API void setXformWorldPoses(int64_t stageId,
                                                 const std::vector<std::string>& paths,
                                                 const std::optional<array::Array>& positions = std::nullopt,
                                                 const std::optional<array::Array>& orientations = std::nullopt);

/**
 * @brief Returns the local transformation matrices of the given Xformable prims.
 * @details Each matrix is the prim's `omni:xform`, row-major in USD's row-vector convention (translation in the last
 *          row); a prim without one has the identity. It does not include the ancestors' transforms, also when the prim
 *          resets the transform stack.
 * @param[in] stageId Stage to query.
 * @param[in] paths List of absolute SdfPath strings of Xformable prims.
 * @return Array of dtype float64 and shape ``(N, 16)``, one matrix per prim.
 * @throws std::invalid_argument If @p stageId is not an open stage, or any prim is not Xformable.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 */
ISAACSIM_USD_OVSTAGE_API array::Array getXformLocalMatrices(int64_t stageId, const std::vector<std::string>& paths);

/**
 * @brief Sets the local transformation matrices of the given Xformable prims.
 * @details Writes each matrix as the prim's `omni:xform` and records it as an authored transform, as the Xform setters
 *          do. Unlike the OpenUSD backend, which factors it into translate, orient and scale ops, the matrix is stored
 *          as given, shear included, and the prim needs no particular transform op order.
 * @param[in] stageId Stage to operate on.
 * @param[in] paths List of absolute SdfPath strings of Xformable prims.
 * @param[in] matrices Array of shape ``(N, 16)`` with one row-major matrix per prim, as getXformLocalMatrices()
 *                     returns.
 * @throws std::invalid_argument If @p stageId is not an open stage, or any prim is not Xformable.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 * @throws std::invalid_argument If @p matrices does not have shape ``(N, 16)`` for the @p paths size, or a matrix is
 * not a finite affine transform (last column (0, 0, 0, 1)) or is singular.
 * @throws std::logic_error If a WorldState has exclusive use of the stage.
 * @throws std::runtime_error If the native write floor cannot be read.
 * @throws std::invalid_argument If a path is `/_IsaacSimStageInputs` or a prim under it, which is reserved for the
 *         stage input record.
 */
ISAACSIM_USD_OVSTAGE_API void setXformLocalMatrices(int64_t stageId,
                                                    const std::vector<std::string>& paths,
                                                    const array::Array& matrices);

/**
 * @brief Returns the local-to-world transformation matrices of the given prims.
 * @details Each matrix is the product of the prim's `omni:xform` and its ancestors', honoring transform stack resets;
 *          a prim without `omni:xform`, such as a Scope, contributes the identity, so it has the world matrix of its
 *          nearest ancestor that has one.
 * @param[in] stageId Stage to query.
 * @param[in] paths List of absolute SdfPath strings of prims.
 * @return Array of dtype float64 and shape ``(N, 16)``, one row-major matrix per prim in USD's row-vector convention.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 */
ISAACSIM_USD_OVSTAGE_API array::Array getXformWorldMatrices(int64_t stageId, const std::vector<std::string>& paths);

/**
 * @brief Returns whether the given prims reset the transform stack, ignoring their ancestors' transforms.
 * @param[in] stageId Stage to query.
 * @param[in] paths List of absolute SdfPath strings of prims.
 * @return One flag per prim, in path order, from its `omni:resetXformStack`. A prim without it does not reset.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 */
ISAACSIM_USD_OVSTAGE_API std::vector<bool> getXformResetXformStacks(int64_t stageId,
                                                                    const std::vector<std::string>& paths);

/**
 * @brief Sets whether the given prims reset the transform stack, by writing their `omni:resetXformStack`.
 * @details Every prim is checked before any is changed. A prim that is not Xformable, such as a Scope, can only be
 * set not to reset. Flags that already hold are not written.
 * @param[in] stageId Stage to modify.
 * @param[in] paths List of absolute SdfPath strings of prims.
 * @param[in] resets One flag per prim, in path order.
 * @throws std::invalid_argument If @p stageId is not an open stage, @p resets does not hold one flag per path, or a
 * prim that is not Xformable is set to reset.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid prim path string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 * @throws std::runtime_error If the stage refuses the write.
 * @throws std::invalid_argument If a path is `/_IsaacSimStageInputs` or a prim under it, which is reserved for the
 *         stage input record.
 */
ISAACSIM_USD_OVSTAGE_API void setXformResetXformStacks(int64_t stageId,
                                                       const std::vector<std::string>& paths,
                                                       const std::vector<bool>& resets);

} // namespace ovstage
} // namespace usd
} // namespace isaacsim
