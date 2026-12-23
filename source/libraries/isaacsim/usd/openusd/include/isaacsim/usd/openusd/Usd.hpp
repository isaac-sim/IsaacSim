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
#include <isaacsim/usd/openusd/Export.h>

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace openusd
{

namespace array = isaacsim::common::array;

/**
 * @brief Holds attribute values as strings, nested string arrays, or a typed numeric array.
 */
using AttributeValues = std::variant<std::vector<std::string>, std::vector<std::vector<std::string>>, array::Array>;

// Stage

/**
 * @brief Creates a new in-memory USD stage with no prims.
 * @details The stage is authored with metersPerUnit 1, kilogramsPerUnit 1, up axis "Z", start time code 0, end time
 * code 1000000, and 60 time codes per second.
 * @return Stage identifier registered in the stage cache, or -1 on failure.
 */
ISAACSIM_USD_OPENUSD_API int64_t createStage();

/**
 * @brief Opens a USD stage from a URL.
 * @param[in] usdPath Path of the USD file to open.
 * @return Stage identifier registered in the stage cache, or -1 on failure.
 */
ISAACSIM_USD_OPENUSD_API int64_t openStage(const std::string& usdPath);

/**
 * @brief Saves a stage's root layer to a USD file.
 * @details Copies the content of the root layer to @p usdPath, replacing an existing file. Sublayers, references, and
 * payloads are not flattened, and relative asset paths are written unchanged, so they resolve relative to
 * @p usdPath.
 * @param[in] stageId Stage identifier returned by createStage() or openStage().
 * @param[in] usdPath Path of the USD file to save.
 * @return True if the file was saved; false if the layer could not be created or saved.
 * @throws std::invalid_argument If @p stageId is not an open stage or @p usdPath does not have a supported USD file
 *         extension.
 */
ISAACSIM_USD_OPENUSD_API bool saveStage(int64_t stageId, const std::string& usdPath);

/**
 * @brief Closes and releases a previously created or opened stage.
 * @param[in] stageId Stage identifier returned by createStage() or openStage().
 * @return True if the stage was found and closed, false otherwise.
 */
ISAACSIM_USD_OPENUSD_API bool closeStage(int64_t stageId);

/**
 * @brief Serializes the stage to a USDA string.
 * @param[in] stageId Stage to serialize.
 * @param[in] layerStackOnly Whether to merge only the root layer stack into one layer, keeping references and payloads
 * as composition arcs, so a runtime that resolves assets OpenUSD cannot open, such as remote URLs, can compose them;
 * relative asset paths are made absolute. The layer carries the stage's own upAxis, metersPerUnit and
 * kilogramsPerUnit, as USD reads them from its root and session layers, not the metadata of its sublayers, and leaves
 * them unauthored where the stage does. Otherwise the composed stage is flattened.
 * @return USDA string representation of the stage, or empty string on failure.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 */
ISAACSIM_USD_OPENUSD_API std::string exportStageToString(int64_t stageId, bool layerStackOnly = false);

/**
 * @brief Creates a new in-memory stage populated from a USDA string.
 * @param[in] usdString USDA string to import.
 * @return Stage identifier registered in the stage cache, or -1 on failure.
 */
ISAACSIM_USD_OPENUSD_API int64_t importStageFromString(const std::string& usdString);

/**
 * @brief Checks whether a stage identifier refers to a live stage.
 * @param[in] stageId Stage identifier to validate.
 * @return True if the stage is open and valid.
 */
ISAACSIM_USD_OPENUSD_API bool isStageValid(int64_t stageId);

/**
 * @brief Returns an opaque pointer to the underlying UsdStage object.
 * @param[in] stageId Stage identifier to get the pointer for.
 * @return Opaque pointer to the UsdStage object, or nullptr if the stage is not valid.
 */
ISAACSIM_USD_OPENUSD_API void* getStagePtr(int64_t stageId);

/**
 * @brief Defines a prim at the given path, creating ancestor prims as needed.
 * @details Does nothing if a prim of type @p typeName already exists at @p path.
 * @param[in] stageId Stage to operate on.
 * @param[in] path Absolute SdfPath of the prim to define.
 * @param[in] typeName USD schema type name for the new prim.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid absolute SdfPath string.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws std::runtime_error If a prim of another type already exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API void definePrim(int64_t stageId, const std::string& path, const std::string& typeName = "Xform");

/**
 * @brief Moves a prim from one path to another within the same stage.
 * @details If a prim already exists at @p destinationPath, the prim is moved inside it as a child that keeps its
 * name. The move is authored on the root layer.
 * @param[in] stageId Stage to operate on.
 * @param[in] targetPath Absolute SdfPath of the prim to move.
 * @param[in] destinationPath Absolute SdfPath of the new location, or of an existing prim to move the prim into.
 * @return Tuple of (success, finalDestinationPath): (true, new path of the prim) if the move was applied, or
 *         (false, "") if the root layer rejected the edit.
 * @throws std::invalid_argument If @p stageId is not an open stage, or @p destinationPath does not exist and its
 *         parent prim does not exist either.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p targetPath or @p destinationPath is not a valid
 *         SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p targetPath.
 */
ISAACSIM_USD_OPENUSD_API std::tuple<bool, std::string> movePrim(int64_t stageId,
                                                                const std::string& targetPath,
                                                                const std::string& destinationPath);

/**
 * @brief Removes a prim and all of its descendants from the stage.
 * @param[in] stageId Stage to operate on.
 * @param[in] path Absolute SdfPath of the prim to remove.
 * @return True if the prim was removed.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API bool removePrim(int64_t stageId, const std::string& path);

/**
 * @brief Traverses the prim subtree rooted at @p path, invoking @p callback for each prim.
 * @param[in] stageId Stage to operate on.
 * @param[in] path Absolute SdfPath of the root prim to start traversal from.
 * @param[in] callback Invoked with the SdfPath string of each visited prim.
 *                     Return false to stop traversal early.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API void traversePrim(int64_t stageId,
                                           const std::string& path,
                                           std::function<bool(const std::string&)> callback);

/**
 * @brief Returns the stage's metersPerUnit and kilogramsPerUnit scale factors.
 * @param[in] stageId Stage to query.
 * @return Tuple of (metersPerUnit, kilogramsPerUnit).
 * @throws std::invalid_argument If @p stageId is not an open stage.
 */
ISAACSIM_USD_OPENUSD_API std::tuple<float, float> getStageUnits(int64_t stageId);

/**
 * @brief Sets the stage's physical unit scale factors.
 * @param[in] stageId Stage to modify.
 * @param[in] metersPerUnit Meters per scene unit. Unchanged if nullopt.
 * @param[in] kilogramsPerUnit Kilograms per mass unit. Unchanged if nullopt.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 */
ISAACSIM_USD_OPENUSD_API void setStageUnits(int64_t stageId,
                                            std::optional<float> metersPerUnit = std::nullopt,
                                            std::optional<float> kilogramsPerUnit = std::nullopt);

/**
 * @brief Returns the stage's up-axis token (e.g. "Y" or "Z").
 * @param[in] stageId Stage to query.
 * @return Up-axis string.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 */
ISAACSIM_USD_OPENUSD_API std::string getStageUpAxis(int64_t stageId);

/**
 * @brief Sets the stage's up-axis.
 * @param[in] stageId Stage to modify.
 * @param[in] upAxis Up-axis token, "Y" or "Z" (case-insensitive).
 * @throws std::invalid_argument If @p upAxis is not "Y" or "Z", or @p stageId is not an open stage.
 */
ISAACSIM_USD_OPENUSD_API void setStageUpAxis(int64_t stageId, const std::string& upAxis);

/**
 * @brief Returns the stage's start time code, end time code, and time codes per second.
 * @param[in] stageId Stage to query.
 * @return Tuple of (startTimeCode, endTimeCode, timeCodesPerSecond).
 * @throws std::invalid_argument If @p stageId is not an open stage.
 */
ISAACSIM_USD_OPENUSD_API std::tuple<float, float, float> getStageTimeCode(int64_t stageId);

/**
 * @brief Sets the stage's time code range and rate.
 * @param[in] stageId Stage to modify.
 * @param[in] startTimeCode Start of the animation range. Unchanged if nullopt.
 * @param[in] endTimeCode End of the animation range. Unchanged if nullopt.
 * @param[in] timeCodesPerSecond Playback rate in time codes per second. Unchanged if nullopt.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 */
ISAACSIM_USD_OPENUSD_API void setStageTimeCode(int64_t stageId,
                                               std::optional<float> startTimeCode = std::nullopt,
                                               std::optional<float> endTimeCode = std::nullopt,
                                               std::optional<float> timeCodesPerSecond = std::nullopt);

/**
 * @brief Adds a USD reference arc to a prim, defining it first if it does not exist.
 * @details A remote URL that OpenUSD cannot open, such as an https:// or omniverse:// asset, is referenced unresolved,
 * for a runtime that resolves it, such as OVStage; any other path, file:// URLs included, must open as a USD layer.
 * @param[in] stageId Stage to operate on.
 * @param[in] path Absolute SdfPath of the referencing prim.
 * @param[in] usdPath File path or asset URL of the referenced USD asset.
 * @param[in] typeName USD schema type name used when the prim is created.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws std::runtime_error If @p usdPath is not a remote URL and cannot be opened as a USD layer, or the reference
 *         cannot be added.
 */
ISAACSIM_USD_OPENUSD_API void addReferenceToStage(int64_t stageId,
                                                  const std::string& path,
                                                  const std::string& usdPath,
                                                  const std::string& typeName = "Xform");

/**
 * @brief Generates a human-readable representation of the stage hierarchy.
 * @param[in] stageId Stage to represent.
 * @param[in] mode Representation format. Supported values:
 *                 - "tree": indented hierarchy from the pseudo-root, one `<name> (<TypeName>)` line per prim.
 *                 - "list": flat list of the traversed prims, one `<path> (<TypeName>)` line per prim.
 * @return String containing the stage representation, with lines separated by newlines.
 * @throws std::invalid_argument If @p stageId is not an open stage or @p mode is not "tree" or "list".
 */
ISAACSIM_USD_OPENUSD_API std::string generateStageRepresentation(int64_t stageId, const std::string& mode = "tree");

/**
 * @brief Finds prim paths on the stage that match a path or a regular expression.
 * @details
 * - If @p path names an existing prim, returns that path, or with @p traverse that prim and all of its descendants.
 * - Otherwise, with @p traverse, @p path is a regular expression matched against the start of each prim path on the
 *   stage; the match does not need to reach the end of the path.
 * - Otherwise, @p path is split at "/" and each segment is a regular expression that must match a whole prim name at
 *   that depth below the pseudo-root, so the result holds prims at exactly that depth.
 *
 * Descendants and pattern matches include only prims accepted by USD's default predicate (active, loaded, defined
 * and non-abstract), and a pattern never matches the pseudo-root. An invalid regular expression gives an empty
 * result.
 * @param[in] stageId Stage to search.
 * @param[in] path Prim path, or regular expression as described above.
 * @param[in] traverse Whether to include descendants of a named prim and match full-path patterns.
 * @return List of matching absolute SdfPath strings.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 */
ISAACSIM_USD_OPENUSD_API std::vector<std::string> findMatchingPrimPaths(int64_t stageId,
                                                                        const std::string& path,
                                                                        bool traverse = false);

// SdfPath

/**
 * @brief Checks whether a string is a syntactically valid SdfPath.
 * @param[in] path String to validate.
 * @return True if the string can be parsed as an SdfPath.
 */
ISAACSIM_USD_OPENUSD_API bool isValidPathString(const std::string& path);

// Prim

/**
 * @brief Checks whether the prim at @p path exists and is valid on the stage.
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @return True if the prim exists and is valid.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 */
ISAACSIM_USD_OPENUSD_API bool isPrimValid(int64_t stageId, const std::string& path);

/**
 * @brief Returns the name component of a prim's path.
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @return Name string (last element of the path).
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API std::string getName(int64_t stageId, const std::string& path);

/**
 * @brief Returns the schema type name of a prim (e.g. "Xform", "Mesh").
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @return Type name string, or empty if the prim has no type.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API std::string getTypeName(int64_t stageId, const std::string& path);

/**
 * @brief Returns the absolute path of a prim's parent.
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @return Parent path string, or empty for the pseudo-root.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API std::string getParent(int64_t stageId, const std::string& path);

/**
 * @brief Returns the absolute paths of a prim's direct children.
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @return List of child path strings.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API std::vector<std::string> getChildren(int64_t stageId, const std::string& path);

/**
 * @brief Checks whether a prim is or derives from a given schema type.
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] schemaType USD schema type name to test against.
 * @return True if the prim's type is or derives from @p schemaType.
 * @throws std::invalid_argument If @p schemaType is not a known schema type.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API bool isA(int64_t stageId, const std::string& path, const std::string& schemaType);

/**
 * @brief Checks whether an applied API schema is applied to a prim.
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] schemaType Applied API schema type name (SingleApplyAPI or MultipleApplyAPI kind).
 * @param[in] instanceName Instance name for multiple-apply schemas; @c std::nullopt for single-apply. An empty string
 *                         is passed to USD as an instance name.
 * @return True if the API schema is applied.
 * @throws std::invalid_argument if @p schemaType is unknown or is not an applied API schema.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API bool hasApi(int64_t stageId,
                                     const std::string& path,
                                     const std::string& schemaType,
                                     const std::optional<std::string>& instanceName = std::nullopt);

/**
 * @brief Applies an API schema to a prim.
 * @param[in] stageId Stage to operate on.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] schemaType Applied API schema type name (SingleApplyAPI or MultipleApplyAPI kind).
 * @param[in] instanceName Instance name for multiple-apply schemas; @c std::nullopt for single-apply. An empty string
 *                         is passed to USD as an instance name.
 * @return True if the schema was successfully applied.
 * @throws std::invalid_argument if @p schemaType is unknown or is not an applied API schema.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API bool applyApi(int64_t stageId,
                                       const std::string& path,
                                       const std::string& schemaType,
                                       const std::optional<std::string>& instanceName = std::nullopt);

/**
 * @brief Removes an applied API schema from a prim.
 * @param[in] stageId Stage to operate on.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] schemaType Applied API schema type name (SingleApplyAPI or MultipleApplyAPI kind).
 * @param[in] instanceName Instance name for multiple-apply schemas; @c std::nullopt for single-apply. An empty string
 *                         is passed to USD as an instance name.
 * @return True if the schema was removed or was not applied in the current edit target; false if USD rejected the
 *         edit.
 * @throws std::invalid_argument if @p schemaType is unknown or is not an applied API schema.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API bool removeApi(int64_t stageId,
                                        const std::string& path,
                                        const std::string& schemaType,
                                        const std::optional<std::string>& instanceName = std::nullopt);

/**
 * @brief Returns the list of API schema names applied to a prim.
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @return List of applied API schema identifier strings.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API std::vector<std::string> getAppliedSchemas(int64_t stageId, const std::string& path);

/**
 * @brief Returns the variant sets and their available or selected variants for a prim.
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] selection If true, returns the selected variant per set; if false, returns all available variants.
 * @return Map from variant set name to a list of variant name(s).
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API std::unordered_map<std::string, std::vector<std::string>> getVariants(int64_t stageId,
                                                                                               const std::string& path,
                                                                                               bool selection = true);

/**
 * @brief Sets variant selections on a prim's variant sets.
 * @details Unknown variant sets and selections are rejected, except for variant sets of a prim that references a remote
 * URL OpenUSD cannot open: their selections are authored unchecked, with a warning, for the runtime that resolves the
 * reference. Sets are processed one at a time, so selections authored before an exception are kept.
 * @param[in] stageId Stage to operate on.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] variants Map from variant set name to a list whose first element is the variant to select. Further
 *                     elements are ignored. An empty list selects the empty variant name, which only an unchecked
 *                     variant set accepts.
 * @throws std::invalid_argument If a variant set does not exist on the prim (and the prim has no unresolved remote
 *         reference), or a selection is not a variant of its set.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API void setVariants(int64_t stageId,
                                          const std::string& path,
                                          const std::unordered_map<std::string, std::vector<std::string>>& variants);

// Prim Attribute

/**
 * @brief Creates a new attribute on a prim.
 * @param[in] stageId Stage to operate on.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] attributeName Name of the attribute to create.
 * @param[in] typeName SdfValueTypeName string for the attribute (e.g. "float", "double3[]").
 * @return True if the attribute was created or already exists with type @p typeName; false if USD could not create
 *         it.
 * @throws std::invalid_argument If @p typeName is not a known value type name, or the attribute already exists with
 *         another type.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API bool createPrimAttribute(int64_t stageId,
                                                  const std::string& path,
                                                  const std::string& attributeName,
                                                  const std::string& typeName);

/**
 * @brief Removes an attribute from a prim.
 * @param[in] stageId Stage to operate on.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] attributeName Name of the attribute to remove.
 * @return True if the attribute was removed, false if USD could not remove it.
 * @throws isaacsim::common::exceptions::AttributeNameError If the prim has no attribute named @p attributeName.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API bool removePrimAttribute(int64_t stageId,
                                                  const std::string& path,
                                                  const std::string& attributeName);

/**
 * @brief Returns the connection sources of an attribute.
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] attributeName Name of the attribute to inspect.
 * @return Source attribute paths (e.g. "/World/Material/Shader.outputs:surface"), or empty if the attribute does not
 * exist or has no connections.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API std::vector<std::string> getPrimAttributeConnections(int64_t stageId,
                                                                              const std::string& path,
                                                                              const std::string& attributeName);

/**
 * @brief Replaces the connection sources of an existing attribute.
 * @param[in] stageId Stage to operate on.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] attributeName Name of the attribute to connect.
 * @param[in] sources Source attribute paths (e.g. "/World/Material/Shader.outputs:surface"). An empty list removes
 * the connections.
 * @return True if the connections were authored.
 * @throws isaacsim::common::exceptions::AttributeNameError if the attribute does not exist.
 * @throws std::invalid_argument if a source is not an absolute attribute path.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API bool setPrimAttributeConnections(int64_t stageId,
                                                          const std::string& path,
                                                          const std::string& attributeName,
                                                          const std::vector<std::string>& sources);

/**
 * @brief Read direct relationship targets, in authored order, without forwarding.
 * @param[in] stageId Stage to query.
 * @param[in] path Existing prim path.
 * @param[in] relationshipName Relationship name.
 * @return Absolute target paths, or an empty list for an absent relationship.
 * @throws std::runtime_error If USD reports an error while reading the targets.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API std::vector<std::string> getPrimRelationshipTargets(int64_t stageId,
                                                                             const std::string& path,
                                                                             const std::string& relationshipName);

/**
 * @brief Replace relationship targets, creating a non-custom relationship if absent.
 * @param[in] stageId Stage to edit.
 * @param[in] path Existing prim path.
 * @param[in] relationshipName Relationship name.
 * @param[in] targets Absolute prim paths; targets need not exist. Empty clears the targets.
 * @return True if the targets were authored; false if USD rejected the edit.
 * @throws std::invalid_argument if the name is invalid, a target is not an absolute prim path, or a target is repeated.
 * @throws std::invalid_argument If the prim has an attribute named @p relationshipName.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API bool setPrimRelationshipTargets(int64_t stageId,
                                                         const std::string& path,
                                                         const std::string& relationshipName,
                                                         const std::vector<std::string>& targets);

/**
 * @brief Read one metadata field of a property on each prim.
 * @details Values are converted as attribute values of the field's USD value type: strings and tokens as strings,
 * string and token arrays as string lists, and numeric values as arrays with one row per prim. A field that is not
 * authored reads as the default value of its type (an empty string or list, or zeros); schema fallback values are not
 * reported.
 * @param[in] stageId Stage to query.
 * @param[in] paths Existing prim paths.
 * @param[in] propertyName Attribute or relationship name.
 * @param[in] key Metadata field name registered for the property's spec type, such as "interpolation".
 * @return The values, one per path.
 * @throws isaacsim::common::exceptions::AttributeNameError if the property does not exist.
 * @throws std::invalid_argument if the paths are empty, the field is not registered for the property, its value type
 *         is not supported, or an authored value has another type.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 * @throws isaacsim::common::interfaces::StatusError With StatusCode::eInvalidArgument and the
 *         `interfaces::details::g_kIncompatibleRowsDetail` detail if the prims hold numeric arrays of different
 *         lengths, as getPrimAttributeValues() does.
 */
ISAACSIM_USD_OPENUSD_API AttributeValues getPrimPropertyMetadata(int64_t stageId,
                                                                 const std::vector<std::string>& paths,
                                                                 const std::string& propertyName,
                                                                 const std::string& key);

/**
 * @brief Author one metadata field of a property on each prim.
 * @details Values are converted to the field's USD value type, as attribute values are. Every prim, property and value
 * is validated before any value is authored.
 * @param[in] stageId Stage to edit.
 * @param[in] paths Existing prim paths.
 * @param[in] propertyName Attribute or relationship name.
 * @param[in] key Metadata field name registered for the property's spec type, such as "interpolation".
 * @param[in] values Values to author, one per path.
 * @return Whether every write succeeded.
 * @throws isaacsim::common::exceptions::AttributeNameError if the property does not exist.
 * @throws std::invalid_argument if the value count does not match the path count, the field is not registered for the
 *         property, its value type is not supported, or a value does not match it.
 * @throws std::runtime_error If a numeric value has more dimensions than the field's type takes, or a scalar field
 *         gets a value that is not a single element.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 */
ISAACSIM_USD_OPENUSD_API bool setPrimPropertyMetadata(int64_t stageId,
                                                      const std::vector<std::string>& paths,
                                                      const std::string& propertyName,
                                                      const std::string& key,
                                                      const AttributeValues& values);

/**
 * @brief Returns the SdfValueTypeName string of an attribute (e.g. "float", "double3[]").
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] attributeName Name of the attribute to inspect.
 * @return Type name string.
 * @throws isaacsim::common::exceptions::AttributeNameError If the prim has no attribute named @p attributeName.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API std::string getPrimAttributeTypeName(int64_t stageId,
                                                              const std::string& path,
                                                              const std::string& attributeName);

/**
 * @brief Returns the type name of an attribute's stored layout, as writers lay values out by it.
 * @details OpenUSD stores every attribute in its declared type, so this is getPrimAttributeTypeName().
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @param[in] attributeName Name of the attribute to inspect.
 * @return Type name string.
 * @throws isaacsim::common::exceptions::AttributeNameError If the prim has no attribute named @p attributeName.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API std::string getStoredPrimAttributeTypeName(int64_t stageId,
                                                                    const std::string& path,
                                                                    const std::string& attributeName);

/**
 * @brief Returns the names of all attributes on a prim.
 * @param[in] stageId Stage to query.
 * @param[in] path Absolute SdfPath of the prim.
 * @return List of attribute name strings.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API std::vector<std::string> getPrimAttributeNames(int64_t stageId, const std::string& path);

/**
 * @brief Test whether an attribute has an authored or schema-default value, independent of truthiness.
 * @param[in] stageId Open stage identifier.
 * @param[in] path Prim path.
 * @param[in] attributeName Attribute name.
 * @return False for a missing or value-less attribute; true even for zero, false, or empty values.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API bool hasPrimAttributeValue(int64_t stageId,
                                                    const std::string& path,
                                                    const std::string& attributeName);

/**
 * @brief Get registered typed-schema ancestors, including the named schema itself.
 * @param[in] typeName USD prim type name.
 * @return Schema names in unspecified order; empty for an unknown or untyped schema.
 */
ISAACSIM_USD_OPENUSD_API std::vector<std::string> getPrimTypeHierarchy(const std::string& typeName);
/**
 * @brief Get registered applied-schema ancestors, preserving multiple-apply instance names.
 * @param[in] appliedSchemas Applied schema tokens, including instance suffixes.
 * @return Unique schema and instance names in unspecified order.
 */
ISAACSIM_USD_OPENUSD_API std::vector<std::string> getSchemaHierarchy(const std::vector<std::string>& appliedSchemas);

/**
 * @brief Reads an attribute's value from multiple prims in a single call.
 * @param[in] stageId Stage to query.
 * @param[in] paths List of absolute SdfPath strings to read from.
 * @param[in] attributeName Name of the attribute to read.
 * @return Attribute values across all requested prims. Arrays read as one row per prim, so every prim's array must
 *         have the same length.
 * @throws std::invalid_argument If @p paths is empty or @p stageId is not an open stage.
 * @throws std::invalid_argument If the attribute's value type is not supported.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 * @throws isaacsim::common::exceptions::AttributeNameError If any prim lacks @p attributeName.
 * @throws isaacsim::common::interfaces::StatusError With StatusCode::eInvalidArgument and the
 *         `interfaces::details::g_kIncompatibleRowsDetail` detail if the prims' values differ in shape, such as
 *         arrays of different lengths, or in kind, such as text beside numbers; read each prim on its own instead.
 *         Numeric values of one shape and different element types are converted to the first prim's type.
 */
ISAACSIM_USD_OPENUSD_API AttributeValues getPrimAttributeValues(int64_t stageId,
                                                                const std::vector<std::string>& paths,
                                                                const std::string& attributeName);

/**
 * @brief Writes an attribute's value to multiple prims in a single call.
 * @param[in] stageId Stage to operate on.
 * @param[in] paths List of absolute SdfPath strings to write to.
 * @param[in] attributeName Name of the attribute to write.
 * @param[in] values Values to write, one per path (list elements or rows along the first array axis); must be
 *                   compatible with the attribute's type. A 0-D numeric array counts as one value.
 * @return Per-prim success flags, one entry per path; false where USD did not author the value.
 * @throws std::invalid_argument If @p paths is empty, @p stageId is not an open stage, or the number of values in
 *         @p values differs from the number of paths.
 * @throws std::invalid_argument If the attribute's value type is not supported, or a value does not match it.
 * @throws std::runtime_error If a numeric value has more dimensions than the attribute's type takes, or a scalar
 *         attribute gets a value that is not a single element.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 * @throws isaacsim::common::exceptions::AttributeNameError If any prim lacks @p attributeName.
 * @note Every prim, attribute, and value is checked before any prim is written, so a call that throws leaves the
 *       stage unchanged. Writes are then authored one prim at a time and are not rolled back: when USD rejects a
 *       write, that prim's flag is false and the other prims keep their new values.
 */
ISAACSIM_USD_OPENUSD_API std::vector<bool> setPrimAttributeValues(int64_t stageId,
                                                                  const std::vector<std::string>& paths,
                                                                  const std::string& attributeName,
                                                                  const AttributeValues& values);

// Xform

/**
 * @brief Ensures a prim has the canonical transform ops order [xformOp:translate, xformOp:orient, xformOp:scale].
 *
 * Removes the unsuffixed @c xformOp:rotate* and @c xformOp:transform ops and stray @c :unitsResolve properties, and
 * bakes @c xformOp:scale:unitsResolve into @c xformOp:scale when @c xformOp:scale exists; otherwise the
 * @c xformOp:scale:unitsResolve property is left on the prim, unused. Existing translate, orient, and scale ops keep
 * their values. Missing ops are created with double precision; a new scale op is set to (1, 1, 1).
 *
 * @warning The pose is not preserved. Rotation and matrix values held by the removed ops are discarded, so a prim
 *          that used them loses that rotation or transform. Suffixed ops such as @c xformOp:translate:pivot stay on
 *          the prim but drop out of @c xformOpOrder, which also changes the pose.
 *
 * After this call, callers can set translations, orientations, and scales by writing directly
 * to @c xformOp:translate, @c xformOp:orient, and @c xformOp:scale.
 *
 * @param[in] stageId Stage to operate on.
 * @param[in] path Absolute SdfPath of the prim to normalize.
 * @throws std::invalid_argument If @p stageId is not an open stage or the prim is not Xformable.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at @p path.
 */
ISAACSIM_USD_OPENUSD_API void resetXformOpProperties(int64_t stageId, const std::string& path);

/**
 * @brief Returns the local scales of the given Xformable prims.
 * @param[in] stageId Stage to query.
 * @param[in] paths List of absolute SdfPath strings of Xformable prims.
 * @return Array of shape ``(N, 3)`` containing ``[sx, sy, sz]`` for each prim.
 * @throws std::invalid_argument If @p stageId is not an open stage, or any prim is not Xformable.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 */
ISAACSIM_USD_OPENUSD_API array::Array getXformLocalScales(int64_t stageId, const std::vector<std::string>& paths);

/**
 * @brief Sets the local scales of the given Xformable prims.
 * @details Preserves the existing local translation and rotation.
 * @param[in] stageId Stage to operate on.
 * @param[in] paths List of absolute SdfPath strings of Xformable prims.
 * @param[in] scales Array of shape ``(N, 3)`` containing ``[sx, sy, sz]`` for each prim.
 * @throws std::invalid_argument If @p stageId is not an open stage, or any prim is not Xformable.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 * @throws std::invalid_argument If any prim does not have the canonical transform ops order [xformOp:translate,
 * xformOp:orient, xformOp:scale].
 * @throws std::invalid_argument If a provided array's row count does not match @p paths size, or any row has the wrong
 * length.
 */
ISAACSIM_USD_OPENUSD_API void setXformLocalScales(int64_t stageId,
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
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 */
ISAACSIM_USD_OPENUSD_API std::tuple<array::Array, array::Array> getXformLocalPoses(int64_t stageId,
                                                                                   const std::vector<std::string>& paths);

/**
 * @brief Sets the local poses of the given Xformable prims.
 * @details Only the specified components are updated; unspecified ones are read from the current transform.
 *          Preserves the existing local scale.
 * @param[in] stageId Stage to operate on.
 * @param[in] paths List of absolute SdfPath strings of Xformable prims.
 * @param[in] translations Optional array of shape ``(N, 3)`` with ``[x, y, z]`` local translations.
 * @param[in] orientations Optional array of shape ``(N, 4)`` with xyzw-ordered local orientations.
 * @throws std::invalid_argument If both @p translations and @p orientations are omitted.
 * @throws std::invalid_argument If @p stageId is not an open stage, or any prim is not Xformable.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 * @throws std::invalid_argument If any prim does not have the canonical transform ops order [xformOp:translate,
 * xformOp:orient, xformOp:scale].
 * @throws std::invalid_argument If a provided array's row count does not match @p paths size, or any row has the wrong
 * length.
 */
ISAACSIM_USD_OPENUSD_API void setXformLocalPoses(int64_t stageId,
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
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 */
ISAACSIM_USD_OPENUSD_API std::tuple<array::Array, array::Array> getXformWorldPoses(int64_t stageId,
                                                                                   const std::vector<std::string>& paths);

/**
 * @brief Sets the world poses of the given Xformable prims.
 * @details Only the specified components are updated; unspecified ones are read from the current world transform.
 *          Preserves the existing local scale.
 * @param[in] stageId Stage to operate on.
 * @param[in] paths List of absolute SdfPath strings of Xformable prims.
 * @param[in] positions Optional array of shape ``(N, 3)`` with ``[x, y, z]`` world positions.
 * @param[in] orientations Optional array of shape ``(N, 4)`` with xyzw-ordered world orientations.
 * @throws std::invalid_argument If both @p positions and @p orientations are omitted.
 * @throws std::invalid_argument If @p stageId is not an open stage, or any prim is not Xformable.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 * @throws std::invalid_argument If any prim does not have the canonical transform ops order [xformOp:translate,
 * xformOp:orient, xformOp:scale].
 * @throws std::invalid_argument If a provided array's row count does not match @p paths size, or any row has the wrong
 * length.
 */
ISAACSIM_USD_OPENUSD_API void setXformWorldPoses(int64_t stageId,
                                                 const std::vector<std::string>& paths,
                                                 const std::optional<array::Array>& positions = std::nullopt,
                                                 const std::optional<array::Array>& orientations = std::nullopt);

/**
 * @brief Returns the local transformation matrices of the given Xformable prims.
 * @details Each matrix is the prim's default-time local transformation, row-major in USD's row-vector convention
 *          (translation in the last row). It does not include the ancestors' transforms, also when the prim resets
 *          the transform stack.
 * @param[in] stageId Stage to query.
 * @param[in] paths List of absolute SdfPath strings of Xformable prims.
 * @return Array of dtype float64 and shape ``(N, 16)``, one matrix per prim.
 * @throws std::invalid_argument If @p stageId is not an open stage, or any prim is not Xformable.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 */
ISAACSIM_USD_OPENUSD_API array::Array getXformLocalMatrices(int64_t stageId, const std::vector<std::string>& paths);

/**
 * @brief Sets the local transformation matrices of the given Xformable prims.
 * @details Factors each matrix into a translation, a rotation and a scale, and writes them to the prim's translate,
 *          orient and scale ops. Of the factorings that differ by the signs of the scale axes, the one with the signs
 *          of the current scale op is written when the matrix mirrors as that scale does, and otherwise the one whose
 *          rotation is closest to the current orient op. An op whose value is unchanged beyond rounding is not
 *          rewritten, so a matrix that only moves the prim leaves its orient and scale ops as authored. Shear and
 *          perspective are not representable by those ops and are dropped.
 * @param[in] stageId Stage to operate on.
 * @param[in] paths List of absolute SdfPath strings of Xformable prims.
 * @param[in] matrices Array of shape ``(N, 16)`` with one row-major matrix per prim, as getXformLocalMatrices()
 *                     returns.
 * @throws std::invalid_argument If @p stageId is not an open stage, or any prim is not Xformable.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 * @throws std::invalid_argument If any prim does not have the canonical transform ops order [xformOp:translate,
 * xformOp:orient, xformOp:scale].
 * @throws std::invalid_argument If @p matrices does not have shape ``(N, 16)`` for the @p paths size, or a matrix
 * is not a finite affine transform (last column (0, 0, 0, 1)) or cannot be factored (for example, a singular one).
 */
ISAACSIM_USD_OPENUSD_API void setXformLocalMatrices(int64_t stageId,
                                                    const std::vector<std::string>& paths,
                                                    const array::Array& matrices);

/**
 * @brief Returns the local-to-world transformation matrices of the given prims.
 * @details Each matrix is the default-time product of the prim's local transformation and its ancestors', honoring
 *          transform stack resets. A prim that is not Xformable, or the pseudo-root, has the world matrix of its
 *          nearest Xformable ancestor (identity for none).
 * @param[in] stageId Stage to query.
 * @param[in] paths List of absolute SdfPath strings of prims.
 * @return Array of dtype float64 and shape ``(N, 16)``, one row-major matrix per prim in USD's row-vector convention.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 */
ISAACSIM_USD_OPENUSD_API array::Array getXformWorldMatrices(int64_t stageId, const std::vector<std::string>& paths);

/**
 * @brief Returns whether the given prims reset the transform stack, ignoring their ancestors' transforms.
 * @param[in] stageId Stage to query.
 * @param[in] paths List of absolute SdfPath strings of prims.
 * @return One flag per prim, in path order. A prim that is not Xformable, such as a Scope, does not reset.
 * @throws std::invalid_argument If @p stageId is not an open stage.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 */
ISAACSIM_USD_OPENUSD_API std::vector<bool> getXformResetXformStacks(int64_t stageId,
                                                                    const std::vector<std::string>& paths);

/**
 * @brief Sets whether the given prims reset the transform stack, adding or removing `!resetXformStack!` at the start
 * of their `xformOpOrder`.
 * @details Every prim is checked before any is changed. A prim that is not Xformable, such as a Scope, can only be
 * set not to reset, which changes nothing.
 * @param[in] stageId Stage to modify.
 * @param[in] paths List of absolute SdfPath strings of prims.
 * @param[in] resets One flag per prim, in path order.
 * @throws std::invalid_argument If @p stageId is not an open stage, @p resets does not hold one flag per path, or a
 * prim that is not Xformable is set to reset.
 * @throws isaacsim::common::exceptions::PrimPathStringError If a path is not a valid SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If no prim exists at a path.
 * @throws std::runtime_error If USD refuses to author the operation order.
 */
ISAACSIM_USD_OPENUSD_API void setXformResetXformStacks(int64_t stageId,
                                                       const std::vector<std::string>& paths,
                                                       const std::vector<bool>& resets);

} // namespace openusd
} // namespace usd
} // namespace isaacsim
