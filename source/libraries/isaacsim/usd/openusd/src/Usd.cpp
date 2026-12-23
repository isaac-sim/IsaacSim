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

#include "details/SchemaRegistration.hpp"
#include "details/UsdHelpers.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/exceptions/Exceptions.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/usd/openusd/Usd.hpp>
#include <pxr/base/gf/matrix3d.h>
#include <pxr/base/gf/matrix4d.h>
#include <pxr/base/gf/quatd.h>
#include <pxr/base/gf/quatf.h>
#include <pxr/base/gf/quath.h>
#include <pxr/base/gf/rotation.h>
#include <pxr/base/gf/vec3d.h>
#include <pxr/base/gf/vec3f.h>
#include <pxr/base/gf/vec3h.h>
#include <pxr/base/tf/diagnostic.h>
#include <pxr/base/tf/error.h>
#include <pxr/base/tf/errorMark.h>
#include <pxr/base/tf/token.h>
#include <pxr/base/tf/type.h>
#include <pxr/base/vt/value.h>
#include <pxr/pxr.h>
#include <pxr/usd/ar/resolverScopedCache.h>
#include <pxr/usd/sdf/crateInfo.h>
#include <pxr/usd/sdf/declareHandles.h>
#include <pxr/usd/sdf/fileFormat.h>
#include <pxr/usd/sdf/layer.h>
#include <pxr/usd/sdf/listOp.h>
#include <pxr/usd/sdf/namespaceEdit.h>
#include <pxr/usd/sdf/path.h>
// Completes SdfPrimSpec for the member calls made through SdfPrimSpecHandle.
#include <pxr/usd/sdf/primSpec.h> // IWYU pragma: keep
#include <pxr/usd/sdf/reference.h>
#include <pxr/usd/sdf/schema.h>
#include <pxr/usd/sdf/types.h>
#include <pxr/usd/sdf/valueTypeName.h>
#include <pxr/usd/usd/attribute.h>
#include <pxr/usd/usd/common.h>
#include <pxr/usd/usd/interpolation.h>
#include <pxr/usd/usd/prim.h>
#include <pxr/usd/usd/primRange.h>
#include <pxr/usd/usd/property.h>
#include <pxr/usd/usd/references.h>
#include <pxr/usd/usd/relationship.h>
#include <pxr/usd/usd/schemaRegistry.h>
#include <pxr/usd/usd/stage.h>
#include <pxr/usd/usd/stageCache.h>
#include <pxr/usd/usd/timeCode.h>
#include <pxr/usd/usd/variantSets.h>
#include <pxr/usd/usdGeom/metrics.h>
#include <pxr/usd/usdGeom/tokens.h>
#include <pxr/usd/usdGeom/xformCache.h>
#include <pxr/usd/usdGeom/xformOp.h>
#include <pxr/usd/usdGeom/xformable.h>
#include <pxr/usd/usdPhysics/metrics.h>
#include <pxr/usd/usdPhysics/tokens.h>
#include <pxr/usd/usdUtils/flattenLayerStack.h>
#include <pxr/usd/usdUtils/stageCache.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <optional>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>


namespace isaacsim
{
namespace usd
{
namespace openusd
{

namespace
{

/**
 * @brief Checks whether a path is a remote URL, with a scheme such as https:// or omniverse://, but not file://.
 * @param[in] path Path or URL to check.
 * @return True if @p path starts with a URL scheme other than file:// (case-insensitive).
 */
bool isRemoteUrl(const std::string& path)
{
    static const std::regex s_kUrlScheme("^[A-Za-z][A-Za-z0-9+.-]*://");
    static const std::regex s_kFileScheme("^file://", std::regex::icase);
    return std::regex_search(path, s_kUrlScheme) && !std::regex_search(path, s_kFileScheme);
}

/**
 * @brief Checks whether a prim references a URL that OpenUSD cannot open, so its variant sets are unknown here.
 * @param[in] prim Prim whose authored references are checked.
 * @return True if a reference in the prim's spec stack is a remote URL that no USD layer can be opened from.
 */
bool hasUnresolvedUrlReference(const PXR_NS::UsdPrim& prim)
{
    for (const PXR_NS::SdfPrimSpecHandle& spec : prim.GetPrimStack())
    {
        if (!spec->HasInfo(PXR_NS::SdfFieldKeys->References))
        {
            continue;
        }
        const PXR_NS::VtValue references = spec->GetInfo(PXR_NS::SdfFieldKeys->References);
        if (!references.IsHolding<PXR_NS::SdfReferenceListOp>())
        {
            continue;
        }
        for (const PXR_NS::SdfReference& reference :
             references.UncheckedGet<PXR_NS::SdfReferenceListOp>().GetAppliedItems())
        {
            const std::string& assetPath = reference.GetAssetPath();
            if (isRemoteUrl(assetPath) && !PXR_NS::SdfLayer::FindOrOpen(assetPath))
            {
                return true;
            }
        }
    }
    return false;
}

/**
 * @brief Metadata field of an existing property, with the USD value type name of the field's values.
 */
struct MetadataField
{
    PXR_NS::UsdProperty property;
    std::string typeName;
};

/**
 * @class MetadataFieldResolver
 * @brief Resolves the properties of a batch of prims, and the value type of one metadata field on them.
 * @details The field's value type comes from its fallback value, which an authored value must keep. It depends only on
 * whether the property is an attribute or a relationship, so it is looked up once for each.
 */
class MetadataFieldResolver
{
public:
    explicit MetadataFieldResolver(PXR_NS::TfToken key) : m_key(std::move(key))
    {
    }

    /**
     * @brief Gets an existing property and the value type name of the field on it.
     * @param[in] stageId Stage to query.
     * @param[in] path Prim path.
     * @param[in] propertyName Attribute or relationship name.
     * @return The property and the USD value type name of the field.
     * @throws std::invalid_argument if @p stageId is not an open stage.
     * @throws isaacsim::common::exceptions::PrimPathStringError if @p path is not a valid SdfPath string.
     * @throws isaacsim::common::exceptions::PrimPathError if no prim exists at @p path.
     * @throws isaacsim::common::exceptions::AttributeNameError if the property does not exist.
     * @throws std::invalid_argument if the field is not registered for the property or has no supported value type.
     */
    MetadataField resolve(int64_t stageId, const std::string& path, const std::string& propertyName)
    {
        const PXR_NS::UsdPrim prim = details::getPrimAtPath(stageId, path, true);
        PXR_NS::UsdProperty property = prim.GetProperty(PXR_NS::TfToken(propertyName));
        if (!property)
        {
            throw isaacsim::common::exceptions::AttributeNameError(propertyName);
        }
        const bool attribute = property.Is<PXR_NS::UsdAttribute>();
        std::optional<std::string>& typeName = m_typeNames[attribute ? 0 : 1];
        if (!typeName)
        {
            typeName = _getTypeName(attribute);
        }
        return { std::move(property), *typeName };
    }

private:
    std::string _getTypeName(bool attribute) const
    {
        const PXR_NS::SdfSchema& schema = PXR_NS::SdfSchema::GetInstance();
        const auto* specDefinition =
            schema.GetSpecDefinition(attribute ? PXR_NS::SdfSpecTypeAttribute : PXR_NS::SdfSpecTypeRelationship);
        if (!specDefinition || !specDefinition->IsMetadataField(m_key))
        {
            throw std::invalid_argument("'" + m_key.GetString() + "' is not a metadata field of " +
                                        (attribute ? "attributes" : "relationships"));
        }
        const PXR_NS::SdfValueTypeName valueType = schema.FindType(schema.GetFallback(m_key));
        if (!valueType)
        {
            throw std::invalid_argument("Metadata field '" + m_key.GetString() + "' has no supported value type");
        }
        return valueType.GetAsToken().GetString();
    }

    PXR_NS::TfToken m_key;
    std::array<std::optional<std::string>, 2> m_typeNames;
};

/**
 * @brief Gets the number of prims a batch of values applies to.
 * @param[in] values Batch of values.
 * @return The list size, the array's first dimension, or 1 for a 0-D array.
 */
size_t getBatchSize(const AttributeValues& values)
{
    if (const auto* numeric = std::get_if<isaacsim::common::array::Array>(&values))
    {
        return numeric->ndim() ? static_cast<size_t>(numeric->shape()[0]) : 1;
    }
    return std::visit([](const auto& batch) -> size_t { return batch.size(); }, values);
}

/**
 * @brief Gets the value of one prim in a batch of values.
 * @param[in] values Batch of values.
 * @param[in] row Index of the prim in the batch.
 * @return The list element or array row at @p row; a 0-D array is returned whole.
 * @throws std::out_of_range if @p row is outside the batch.
 */
details::AttributeValue getBatchRow(const AttributeValues& values, size_t row)
{
    return std::visit(
        [row](const auto& batch) -> details::AttributeValue
        {
            if constexpr (std::is_same_v<std::decay_t<decltype(batch)>, isaacsim::common::array::Array>)
            {
                // A 0-D array is a single value shared by every row.
                return batch.ndim() ? batch.at(row) : batch;
            }
            else
            {
                return batch.at(row);
            }
        },
        values);
}

/**
 * @brief Stacks one value per prim into a batch: string lists, lists of string lists, or arrays with one row per prim.
 * @param[in] values Non-empty list of values, one per path.
 * @param[in] paths Prim paths of @p values.
 * @param[in] attributeName Attribute the values belong to, reported when the rows cannot be stacked.
 * @param[in] valueName Description of the values in that report, such as "'points'".
 * @return The batch of values.
 * @throws isaacsim::common::interfaces::StatusError With StatusCode::eInvalidArgument and the
 *         `interfaces::details::g_kIncompatibleRowsDetail` detail if the values differ in kind (text or numeric) or,
 *         for numeric values, in shape.
 */
AttributeValues stackAttributeValues(const std::vector<details::AttributeValue>& values,
                                     const std::vector<std::string>& paths,
                                     const std::string& attributeName,
                                     const std::string& valueName)
{
    // Rows that cannot form one array, such as point clouds of different sizes or a string beside a number, are refused
    // as OVStage refuses arrays of different lengths, so that callers read the prims one at a time.
    const auto* firstArray = std::get_if<isaacsim::common::array::Array>(&values.front());
    for (size_t i = 1; i < values.size(); ++i)
    {
        if (values[i].index() != values.front().index() ||
            (firstArray && std::get<isaacsim::common::array::Array>(values[i]).shape() != firstArray->shape()))
        {
            throw isaacsim::common::interfaces::StatusError(isaacsim::common::interfaces::Status{
                isaacsim::common::interfaces::StatusCode::eInvalidArgument,
                "The values of " + valueName + " at '" + paths.front() + "' and '" + paths[i] +
                    "' differ in kind or shape, so they cannot be read as one array",
                { { "attribute", attributeName },
                  { std::string(isaacsim::common::interfaces::details::g_kIncompatibleRowsDetail), true } } });
        }
    }
    return std::visit(
        [&values](const auto& first) -> AttributeValues
        {
            using T = std::decay_t<decltype(first)>;
            if constexpr (std::is_same_v<T, std::string> || std::is_same_v<T, std::vector<std::string>>)
            {
                std::vector<T> result;
                result.reserve(values.size());
                for (const auto& value : values)
                {
                    result.push_back(std::get<T>(value));
                }
                return result;
            }
            else
            {
                std::vector<int64_t> shape = first.shape().shape();
                if (shape.empty())
                {
                    shape = { 1 };
                }
                shape.insert(shape.begin(), static_cast<int64_t>(values.size()));

                // Every row is overwritten below.
                T result = isaacsim::common::array::empty(isaacsim::common::array::Shape(shape), first.dtype());
                for (size_t i = 0; i < values.size(); ++i)
                {
                    result.at(static_cast<int64_t>(i)).set(std::get<T>(values[i]));
                }
                return result;
            }
        },
        values.front());
}

/**
 * @brief Reads a transform op's default-time value as double precision.
 * @tparam Double The double-precision Gf type.
 * @tparam Float  The single-precision Gf type.
 * @tparam Half   The half-precision Gf type.
 * @return The value, or no value if the op has none.
 */
template <class Double, class Float, class Half>
std::optional<Double> getOpValue(const PXR_NS::UsdGeomXformOp& op)
{
    PXR_NS::VtValue value;
    if (!op.Get(&value, PXR_NS::UsdTimeCode::Default()))
    {
        return std::nullopt;
    }
    if (value.IsHolding<Double>())
    {
        return value.UncheckedGet<Double>();
    }
    if (value.IsHolding<Float>())
    {
        return Double(value.UncheckedGet<Float>());
    }
    if (value.IsHolding<Half>())
    {
        return Double(value.UncheckedGet<Half>());
    }
    return std::nullopt;
}

/**
 * @brief Writes a local matrix to the canonical translate, orient and scale ops of an Xformable.
 * @details A matrix factors into a rotation and a scale in several ways that differ by the signs of the scale axes.
 *          The factoring with the signs of the current scale op is chosen when the matrix mirrors as that scale does,
 *          and otherwise the one whose rotation is closest to the current orient op, so that a matrix that only moves
 *          the prim keeps the authored orient and scale signs. An op whose value
 *          does not change beyond rounding is not written, so that authored values do not gain float noise.
 * @param[in] xformable Xformable with the canonical transform ops order.
 * @param[in] matrix    Local matrix with a non-singular upper 3x3 block. Its shear is dropped.
 */
void writeLocalMatrix(const PXR_NS::UsdGeomXformable& xformable, const PXR_NS::GfMatrix4d& matrix)
{
    bool resetsXformStack = false;
    const std::vector<PXR_NS::UsdGeomXformOp> ops = xformable.GetOrderedXformOps(&resetsXformStack);
    const auto translation = getOpValue<PXR_NS::GfVec3d, PXR_NS::GfVec3f, PXR_NS::GfVec3h>(ops[0]);
    const auto orientation = getOpValue<PXR_NS::GfQuatd, PXR_NS::GfQuatf, PXR_NS::GfQuath>(ops[1]);
    const auto scale = getOpValue<PXR_NS::GfVec3d, PXR_NS::GfVec3f, PXR_NS::GfVec3h>(ops[2]);
    const PXR_NS::GfQuatd currentOrientation = orientation ? orientation->GetNormalized() : PXR_NS::GfQuatd(1.0);

    PXR_NS::GfVec3d axes[3];
    double lengths[3];
    for (int row = 0; row < 3; ++row)
    {
        axes[row] = PXR_NS::GfVec3d(matrix[row][0], matrix[row][1], matrix[row][2]);
        lengths[row] = axes[row].GetLength();
    }
    // Sign patterns with an even number of negative axes; a mirroring matrix negates all three.
    const double mirror = matrix.GetDeterminant3() < 0.0 ? -1.0 : 1.0;
    std::array<std::array<double, 3>, 4> patterns{ { { 1, 1, 1 }, { 1, -1, -1 }, { -1, 1, -1 }, { -1, -1, 1 } } };
    size_t patternCount = patterns.size();
    for (auto& pattern : patterns)
    {
        for (double& sign : pattern)
        {
            sign *= mirror;
        }
    }
    // Keep the signs of the authored scale when the matrix mirrors as it does; otherwise keep the rotation closest to
    // the authored one.
    if (scale && (*scale)[0] != 0.0 && (*scale)[1] != 0.0 && (*scale)[2] != 0.0)
    {
        const std::array<double, 3> authored{ (*scale)[0] < 0.0 ? -1.0 : 1.0, (*scale)[1] < 0.0 ? -1.0 : 1.0,
                                              (*scale)[2] < 0.0 ? -1.0 : 1.0 };
        if (authored[0] * authored[1] * authored[2] == mirror)
        {
            patterns[0] = authored;
            patternCount = 1;
        }
    }
    PXR_NS::GfQuatd bestOrientation(1.0);
    PXR_NS::GfVec3d bestScale(1.0);
    double bestAlignment = -1.0;
    for (size_t index = 0; index < patternCount; ++index)
    {
        const auto& pattern = patterns[index];
        PXR_NS::GfVec3d candidateScale;
        PXR_NS::GfMatrix3d rotation;
        for (int row = 0; row < 3; ++row)
        {
            candidateScale[row] = pattern[row] * lengths[row];
            const PXR_NS::GfVec3d axis = axes[row] / candidateScale[row];
            rotation.SetRow(row, axis);
        }
        rotation.Orthonormalize(/*issueWarning=*/false);
        const PXR_NS::GfQuatd candidate = rotation.ExtractRotation().GetQuat().GetNormalized();
        const double alignment = std::abs(PXR_NS::GfDot(candidate, currentOrientation));
        if (alignment > bestAlignment + 1e-12)
        {
            bestAlignment = alignment;
            bestOrientation = candidate;
            bestScale = candidateScale;
        }
    }

    const PXR_NS::GfVec3d newTranslation = matrix.ExtractTranslation();
    const auto close = [](const PXR_NS::GfVec3d& a, const PXR_NS::GfVec3d& b)
    { return (a - b).GetLength() <= 1e-12 * std::max(1.0, b.GetLength()); };
    if (!translation || !close(newTranslation, *translation))
    {
        ops[0].Set(newTranslation);
    }
    if (!orientation || bestAlignment < 1.0 - 1e-12)
    {
        ops[1].Set(bestOrientation);
    }
    if (!scale || !close(bestScale, *scale))
    {
        ops[2].Set(bestScale);
    }
}

} // namespace

int64_t createStage()
{
    details::ensureSchemasRegistered();
    // Create a new stage in-memory.
    static std::atomic<size_t> s_newStageCount = 0;
    PXR_NS::UsdStageRefPtr stage =
        PXR_NS::UsdStage::CreateInMemory("Stage_" + std::to_string(s_newStageCount.fetch_add(1)) + ".usd");
    if (!stage)
    {
        return -1;
    }

    // Insert the stage into the stage cache.
    PXR_NS::UsdStageCache::Id id = PXR_NS::UsdUtilsStageCache::Get().Insert(stage);
    int64_t stageId = static_cast<int64_t>(id.ToLongInt());

    // Author default stage attributes.
    setStageUnits(stageId, 1.0f, 1.0f);
    setStageUpAxis(stageId, "Z");
    setStageTimeCode(stageId, 0.0f, 1000000.0f, 60.0f);
    stage->GetRootLayer()->SetPermissionToEdit(true);
    stage->SetInterpolationType(PXR_NS::UsdInterpolationTypeLinear);

    return stageId;
}

int64_t openStage(const std::string& usdPath)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.openusd");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.openStage");

    details::ensureSchemasRegistered();
    // Check for version mismatch in crate files.
    if (PXR_NS::SdfFileFormat::GetFileExtension(usdPath) == "usdc" ||
        PXR_NS::SdfFileFormat::GetFileExtension(usdPath) == "usd")
    {
        // Only binary crate files can have a version mismatch; skip if the file is actually usda.
        if (!PXR_NS::SdfFileFormat::FindByExtension(".usda")->CanRead(usdPath))
        {
            PXR_NS::TfErrorMark mark;
            PXR_NS::SdfCrateInfo crateInfo = PXR_NS::SdfCrateInfo::Open(usdPath);
            if (!mark.IsClean())
            {
                for (const PXR_NS::TfError& err : mark)
                {
                    const std::string& comment = err.GetCommentary();
                    if (comment.find("crate file version mismatch") != std::string::npos)
                    {
                        std::regex versionRegex("crate file version mismatch -- file is (\\d+\\.\\d+\\.\\d+)");
                        std::smatch match;
                        if (std::regex_search(comment, match, versionRegex))
                        {
                            const std::string version = match[1].str();
                            const std::string supportedVersion = crateInfo.GetSoftwareVersion().GetText();
                            fprintf(stderr,
                                    "Unable to open file %s. The current OpenUSD runtime does not support crate file "
                                    "version %s; re-save the file to crate version lower than %s. "
                                    "To update, set USD_WRITE_NEW_USDC_FILES_AS_VERSION=%s (new files only).\n",
                                    usdPath.c_str(), version.c_str(), supportedVersion.c_str(), supportedVersion.c_str());
                            return -1;
                        }
                    }
                }
                mark.Clear();
            }
        }
    }

    PXR_NS::SdfLayerRefPtr rootLayer = PXR_NS::SdfLayer::FindOrOpen(usdPath);
    if (!rootLayer)
    {
        return -1;
    }

    // Use a scoped resolver cache to avoid re-resolving layers during reload
    // that were already resolved during UsdStage::Open (important for remote stages).
    PXR_NS::ArResolverScopedCache resolverCache;
    PXR_NS::UsdStageRefPtr stage = PXR_NS::UsdStage::Open(rootLayer, PXR_NS::UsdStage::LoadAll);
    if (!stage)
    {
        return -1;
    }

    // Reload to pick up any on-disk changes for layers that were already cached in memory.
    stage->Reload();

    stage->GetRootLayer()->SetPermissionToSave(true);
    stage->GetRootLayer()->SetPermissionToEdit(true);
    stage->SetInterpolationType(PXR_NS::UsdInterpolationTypeLinear);

    // Insert the stage into the stage cache.
    PXR_NS::UsdStageCache::Id id = PXR_NS::UsdUtilsStageCache::Get().Insert(stage);
    return static_cast<int64_t>(id.ToLongInt());
}

bool saveStage(int64_t stageId, const std::string& usdPath)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.openusd");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.saveStage");

    PXR_NS::UsdStageRefPtr stage = details::getStage(stageId, true);
    if (!PXR_NS::UsdStage::IsSupportedFile(usdPath))
    {
        throw std::invalid_argument("The file '" + usdPath + "' is not a supported USD file");
    }

    bool created = false;
    PXR_NS::SdfLayerRefPtr layer = PXR_NS::SdfLayer::Find(usdPath);
    if (!layer)
    {
        std::remove(usdPath.c_str()); // CreateNew refuses to overwrite an existing file
        layer = PXR_NS::SdfLayer::CreateNew(usdPath);
        if (!layer)
        {
            return false;
        }
        created = true;
    }

    PXR_NS::SdfLayerRefPtr rootLayer = stage->GetRootLayer();
    layer->TransferContent(rootLayer);
    // TODO: resolve asset paths from rootLayer->GetIdentifier() to layer->GetIdentifier()
    // so that relative references (sublayers, payloads, references) remain valid when the file is opened from usdPath.
    bool result = layer->Save();
    if (created)
    {
        layer.Reset(); // drop our strong ref; evicts from registry when no other holders remain
    }
    return result;
}

bool closeStage(int64_t stageId)
{
    PXR_NS::UsdStageCache& cache = PXR_NS::UsdUtilsStageCache::Get();
    PXR_NS::UsdStageCache::Id id = PXR_NS::UsdStageCache::Id::FromLongInt(stageId);
    return cache.Contains(id) ? cache.Erase(id) : false;
}

std::string exportStageToString(int64_t stageId, bool layerStackOnly)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.openusd");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.exportStageToString");

    PXR_NS::UsdStageRefPtr stage = details::getStage(stageId, true);
    std::string result;
    if (layerStackOnly)
    {
        PXR_NS::SdfLayerRefPtr layer = PXR_NS::UsdUtilsFlattenLayerStack(stage);
        if (!layer)
        {
            return "";
        }
        // Flattening also merges the layer metadata of sublayers, which USD does not apply to the stage: the stage
        // reads its up axis and units from its root and session layers only. Keep the stage's own, so a runtime that
        // loads the layer reads the axis and units USD reads for the stage.
        for (const auto& field : { PXR_NS::UsdGeomTokens->upAxis, PXR_NS::UsdGeomTokens->metersPerUnit,
                                   PXR_NS::UsdPhysicsTokens->kilogramsPerUnit })
        {
            PXR_NS::VtValue value;
            if (stage->HasAuthoredMetadata(field) && stage->GetMetadata(field, &value))
            {
                layer->GetPseudoRoot()->SetInfo(field, value);
            }
            else
            {
                layer->GetPseudoRoot()->ClearInfo(field);
            }
        }
        return layer->ExportToString(&result) ? result : "";
    }
    return stage->ExportToString(&result) ? result : "";
}

int64_t importStageFromString(const std::string& usdString)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.openusd");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.importStageFromString");

    details::ensureSchemasRegistered();
    static std::atomic<size_t> s_importCount = 0;
    PXR_NS::SdfLayerRefPtr layer =
        PXR_NS::SdfLayer::CreateAnonymous("ImportedStage_" + std::to_string(s_importCount.fetch_add(1)) + ".usda");
    if (!layer || !layer->ImportFromString(usdString))
    {
        return -1;
    }

    PXR_NS::UsdStageRefPtr stage = PXR_NS::UsdStage::Open(layer, PXR_NS::UsdStage::LoadAll);
    if (!stage)
    {
        return -1;
    }

    stage->GetRootLayer()->SetPermissionToEdit(true);
    stage->SetInterpolationType(PXR_NS::UsdInterpolationTypeLinear);

    PXR_NS::UsdStageCache::Id id = PXR_NS::UsdUtilsStageCache::Get().Insert(stage);
    return static_cast<int64_t>(id.ToLongInt());
}

bool isStageValid(int64_t stageId)
{
    return PXR_NS::UsdUtilsStageCache::Get().Contains(PXR_NS::UsdStageCache::Id::FromLongInt(stageId));
}

void* getStagePtr(int64_t stageId)
{
    PXR_NS::UsdStageRefPtr stage = details::getStage(stageId, false);
    return stage ? stage.operator->() : nullptr;
}

void definePrim(int64_t stageId, const std::string& path, const std::string& typeName)
{
    if (!PXR_NS::SdfPath::IsValidPathString(path) || !PXR_NS::SdfPath(path).IsAbsolutePath())
    {
        throw isaacsim::common::exceptions::PrimPathStringError(path);
    }
    PXR_NS::UsdStageRefPtr stage = details::getStage(stageId, true);
    PXR_NS::UsdPrim prim = details::getPrimAtPath(stage, path);
    if (prim.IsValid())
    {
        if (prim.GetTypeName() != PXR_NS::TfToken(typeName))
        {
            throw std::runtime_error("A prim already exists at the given path (" + path + ") with a different type (" +
                                     prim.GetTypeName().GetString() + ")");
        }
        return;
    }
    stage->DefinePrim(PXR_NS::SdfPath(path), PXR_NS::TfToken(typeName));
}

std::tuple<bool, std::string> movePrim(int64_t stageId, const std::string& targetPath, const std::string& destinationPath)
{
    if (!PXR_NS::SdfPath::IsValidPathString(destinationPath))
    {
        throw isaacsim::common::exceptions::PrimPathStringError(destinationPath);
    }
    PXR_NS::UsdStageRefPtr stage = details::getStage(stageId, true);
    PXR_NS::SdfPath target(targetPath);
    PXR_NS::UsdPrim targetPrim = details::getPrimAtPath(stage, targetPath, true);
    // Determine the final destination path
    PXR_NS::SdfPath destination(destinationPath);
    PXR_NS::SdfPath finalDestination;
    if (stage->GetPrimAtPath(destination).IsValid())
    {
        // Destination exists (or is the pseudo-root): move target into it as a child, keeping its name
        finalDestination = destination.AppendChild(target.GetNameToken());
    }
    else if (!stage->GetPrimAtPath(destination.GetParentPath()).IsValid())
    {
        throw std::invalid_argument("Destination path '" + destinationPath + "' has unexisting parent '" +
                                    destination.GetParentPath().GetString() + "'");
    }
    else
    {
        finalDestination = destination;
    }

    // Apply the move via a namespace edit on the root layer
    PXR_NS::SdfBatchNamespaceEdit batchEdit;
    batchEdit.Add(PXR_NS::SdfNamespaceEdit(target, finalDestination));
    bool result = stage->GetRootLayer()->Apply(batchEdit);
    return { result, result ? finalDestination.GetString() : "" };
}

bool removePrim(int64_t stageId, const std::string& path)
{
    PXR_NS::UsdStageRefPtr stage = details::getStage(stageId, true);
    details::getPrimAtPath(stage, path, true);
    return stage->RemovePrim(PXR_NS::SdfPath(path));
}

std::tuple<float, float> getStageUnits(int64_t stageId)
{
    PXR_NS::UsdStageRefPtr stage = details::getStage(stageId, true);
    return { static_cast<float>(PXR_NS::UsdGeomGetStageMetersPerUnit(stage)),
             static_cast<float>(PXR_NS::UsdPhysicsGetStageKilogramsPerUnit(stage)) };
}

void traversePrim(int64_t stageId, const std::string& path, std::function<bool(const std::string&)> callback)
{
    for (const auto& prim : PXR_NS::UsdPrimRange(details::getPrimAtPath(stageId, path, true)))
    {
        if (!callback(prim.GetPath().GetString()))
        {
            break;
        }
    }
}

void setStageUnits(int64_t stageId, std::optional<float> metersPerUnit, std::optional<float> kilogramsPerUnit)
{
    PXR_NS::UsdStageRefPtr stage = details::getStage(stageId, true);
    if (metersPerUnit.has_value())
    {
        PXR_NS::UsdGeomSetStageMetersPerUnit(stage, static_cast<double>(*metersPerUnit));
    }
    if (kilogramsPerUnit.has_value())
    {
        PXR_NS::UsdPhysicsSetStageKilogramsPerUnit(stage, static_cast<double>(*kilogramsPerUnit));
    }
}

std::string getStageUpAxis(int64_t stageId)
{
    PXR_NS::UsdStageRefPtr stage = details::getStage(stageId, true);
    return PXR_NS::UsdGeomGetStageUpAxis(stage).GetString();
}

void setStageUpAxis(int64_t stageId, const std::string& upAxis)
{
    std::string upAxisUpper = upAxis;
    std::transform(upAxisUpper.begin(), upAxisUpper.end(), upAxisUpper.begin(),
                   [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    if (upAxisUpper != "Y" && upAxisUpper != "Z")
    {
        throw std::invalid_argument("Invalid up axis: '" + upAxis + "'. Valid values are 'Y' and 'Z'");
    }
    PXR_NS::UsdStageRefPtr stage = details::getStage(stageId, true);
    PXR_NS::UsdGeomSetStageUpAxis(stage, PXR_NS::TfToken(upAxisUpper));
}

std::tuple<float, float, float> getStageTimeCode(int64_t stageId)
{
    PXR_NS::UsdStageRefPtr stage = details::getStage(stageId, true);
    return { static_cast<float>(stage->GetStartTimeCode()), static_cast<float>(stage->GetEndTimeCode()),
             static_cast<float>(stage->GetTimeCodesPerSecond()) };
}

void setStageTimeCode(int64_t stageId,
                      std::optional<float> startTimeCode,
                      std::optional<float> endTimeCode,
                      std::optional<float> timeCodesPerSecond)
{
    PXR_NS::UsdStageRefPtr stage = details::getStage(stageId, true);
    if (startTimeCode.has_value())
    {
        stage->SetStartTimeCode(static_cast<double>(*startTimeCode));
    }
    if (endTimeCode.has_value())
    {
        stage->SetEndTimeCode(static_cast<double>(*endTimeCode));
    }
    if (timeCodesPerSecond.has_value())
    {
        stage->SetTimeCodesPerSecond(static_cast<double>(*timeCodesPerSecond));
    }
}

void addReferenceToStage(int64_t stageId, const std::string& path, const std::string& usdPath, const std::string& typeName)
{
    if (!PXR_NS::SdfPath::IsValidPathString(path))
    {
        throw isaacsim::common::exceptions::PrimPathStringError(path);
    }
    PXR_NS::SdfLayerRefPtr sdfLayer = PXR_NS::SdfLayer::FindOrOpen(usdPath);
    // OpenUSD has no resolver for remote URLs; their references are authored for a runtime that resolves them.
    if (!sdfLayer && !isRemoteUrl(usdPath))
    {
        throw std::runtime_error("Unable to find/open the Sdf layer. The USD file (" + usdPath +
                                 ") might not exist or is not a valid USD file");
    }
    PXR_NS::UsdStageRefPtr stage = details::getStage(stageId, true);
    PXR_NS::UsdPrim prim = stage->GetPrimAtPath(PXR_NS::SdfPath(path));
    if (!prim.IsValid())
    {
        prim = stage->DefinePrim(PXR_NS::SdfPath(path), PXR_NS::TfToken(typeName));
    }
    if (!prim.GetReferences().AddReference(PXR_NS::SdfReference(usdPath)))
    {
        throw std::runtime_error("Unable to add reference to the USD file (" + usdPath + ")");
    }
}

std::string generateStageRepresentation(int64_t stageId, const std::string& mode)
{
    PXR_NS::UsdStageRefPtr stage = details::getStage(stageId, true);
    std::ostringstream oss;
    bool first = true;

    if (mode == "list")
    {
        for (const auto& prim : stage->Traverse())
        {
            if (!first)
            {
                oss << "\n";
            }
            oss << prim.GetPath().GetString() << " (" << prim.GetTypeName().GetString() << ")";
            first = false;
        }
    }
    else if (mode == "tree")
    {
        std::function<void(const PXR_NS::UsdPrim&, int)> generateTree;
        generateTree = [&](const PXR_NS::UsdPrim& prim, int indent)
        {
            std::string prefix;
            if (indent > 0)
            {
                for (int i = 0; i < indent - 1; ++i)
                {
                    prefix += "│  ";
                }
                prefix += "├─ ";
            }
            const std::string name = prim.GetPath().IsAbsoluteRootPath() ? "/" : prim.GetPath().GetName();
            if (!first)
            {
                oss << "\n";
            }
            oss << prefix << name << " (" << prim.GetTypeName().GetString() << ")";
            first = false;
            for (const auto& child : prim.GetChildren())
            {
                generateTree(child, indent + 1);
            }
        };
        generateTree(stage->GetPseudoRoot(), 0);
    }
    else
    {
        throw std::invalid_argument("Invalid mode: '" + mode + "'. Valid modes are: 'list', 'tree'");
    }

    return oss.str();
}

bool isValidPathString(const std::string& path)
{
    return PXR_NS::SdfPath::IsValidPathString(path);
}

bool isPrimValid(int64_t stageId, const std::string& path)
{
    auto stage = details::getStage(stageId, true);
    if (!PXR_NS::SdfPath::IsValidPathString(path))
    {
        throw isaacsim::common::exceptions::PrimPathStringError(path);
    }
    return details::getPrimAtPath(stage, path).IsValid();
}

std::string getName(int64_t stageId, const std::string& path)
{
    PXR_NS::UsdPrim prim = details::getPrimAtPath(stageId, path, true);
    return prim.GetName().GetString();
}

std::string getTypeName(int64_t stageId, const std::string& path)
{
    PXR_NS::UsdPrim prim = details::getPrimAtPath(stageId, path, true);
    return prim.GetTypeName().GetString();
}

std::string getParent(int64_t stageId, const std::string& path)
{
    PXR_NS::UsdPrim prim = details::getPrimAtPath(stageId, path, true);
    return prim.GetParent().GetPath().GetString();
}

std::vector<std::string> getChildren(int64_t stageId, const std::string& path)
{
    std::vector<std::string> result;
    PXR_NS::UsdPrim prim = details::getPrimAtPath(stageId, path, true);
    for (const auto& child : prim.GetChildren())
    {
        result.push_back(child.GetPath().GetString());
    }
    return result;
}

bool isA(int64_t stageId, const std::string& path, const std::string& schemaType)
{
    PXR_NS::UsdPrim prim = details::getPrimAtPath(stageId, path, true);
    PXR_NS::TfType type = PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken(schemaType));
    if (type.IsUnknown())
    {
        throw std::invalid_argument("Unknown schema type: '" + schemaType + "'");
    }
    return prim.IsA(type);
}

bool hasApi(int64_t stageId,
            const std::string& path,
            const std::string& schemaType,
            const std::optional<std::string>& instanceName)
{
    PXR_NS::UsdPrim prim = details::getPrimAtPath(stageId, path, true);
    PXR_NS::TfType type = PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken(schemaType));
    if (type.IsUnknown())
    {
        throw std::invalid_argument("Unknown schema type: '" + schemaType + "'");
    }
    if (!PXR_NS::UsdSchemaRegistry::IsAppliedAPISchema(type))
    {
        throw std::invalid_argument("Schema type '" + schemaType + "' is not an applied API schema");
    }
    return instanceName.has_value() ? prim.HasAPI(type, PXR_NS::TfToken(*instanceName)) : prim.HasAPI(type);
}

bool applyApi(int64_t stageId,
              const std::string& path,
              const std::string& schemaType,
              const std::optional<std::string>& instanceName)
{
    PXR_NS::UsdPrim prim = details::getPrimAtPath(stageId, path, true);
    PXR_NS::TfType type = PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken(schemaType));
    if (type.IsUnknown())
    {
        throw std::invalid_argument("Unknown schema type: '" + schemaType + "'");
    }
    if (!PXR_NS::UsdSchemaRegistry::IsAppliedAPISchema(type))
    {
        throw std::invalid_argument("Schema type '" + schemaType + "' is not an applied API schema");
    }
    return instanceName.has_value() ? prim.ApplyAPI(type, PXR_NS::TfToken(*instanceName)) : prim.ApplyAPI(type);
}

bool removeApi(int64_t stageId,
               const std::string& path,
               const std::string& schemaType,
               const std::optional<std::string>& instanceName)
{
    PXR_NS::UsdPrim prim = details::getPrimAtPath(stageId, path, true);
    PXR_NS::TfType type = PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken(schemaType));
    if (type.IsUnknown())
    {
        throw std::invalid_argument("Unknown schema type: '" + schemaType + "'");
    }
    if (!PXR_NS::UsdSchemaRegistry::IsAppliedAPISchema(type))
    {
        throw std::invalid_argument("Schema type '" + schemaType + "' is not an applied API schema");
    }
    return instanceName.has_value() ? prim.RemoveAPI(type, PXR_NS::TfToken(*instanceName)) : prim.RemoveAPI(type);
}

std::vector<std::string> getAppliedSchemas(int64_t stageId, const std::string& path)
{
    std::vector<std::string> result;
    PXR_NS::UsdPrim prim = details::getPrimAtPath(stageId, path, true);
    for (const auto& token : prim.GetAppliedSchemas())
    {
        result.push_back(token.GetString());
    }
    return result;
}

std::unordered_map<std::string, std::vector<std::string>> getVariants(int64_t stageId,
                                                                      const std::string& path,
                                                                      bool selection)
{
    std::unordered_map<std::string, std::vector<std::string>> result;
    PXR_NS::UsdPrim prim = details::getPrimAtPath(stageId, path, true);
    PXR_NS::UsdVariantSets variantSets = prim.GetVariantSets();
    for (const auto& setName : variantSets.GetNames())
    {
        PXR_NS::UsdVariantSet variantSet = variantSets.GetVariantSet(setName);
        if (selection)
        {
            result[setName] = { variantSet.GetVariantSelection() };
        }
        else
        {
            result[setName] = variantSet.GetVariantNames();
        }
    }
    return result;
}

void setVariants(int64_t stageId,
                 const std::string& path,
                 const std::unordered_map<std::string, std::vector<std::string>>& variants)
{
    PXR_NS::UsdPrim prim = details::getPrimAtPath(stageId, path, true);
    PXR_NS::UsdVariantSets variantSets = prim.GetVariantSets();
    const std::vector<std::string> availableSets = variantSets.GetNames();
    std::optional<bool> unresolvedReference;
    for (const auto& [setName, selections] : variants)
    {
        const std::string& selection = selections.empty() ? "" : selections[0];
        if (std::find(availableSets.begin(), availableSets.end(), setName) != availableSets.end())
        {
            const std::vector<std::string> availableSelections = variantSets.GetVariantSet(setName).GetVariantNames();
            if (std::find(availableSelections.begin(), availableSelections.end(), selection) == availableSelections.end())
            {
                throw std::invalid_argument("Invalid variant selection (variant set: '" + setName + "'): '" +
                                            selection + "'");
            }
        }
        else
        {
            // The variant sets of a remote reference that OpenUSD cannot open are unknown here; their selections are
            // authored unchecked, for the runtime that resolves the reference.
            if (!unresolvedReference)
            {
                unresolvedReference = hasUnresolvedUrlReference(prim);
            }
            if (!*unresolvedReference)
            {
                throw std::invalid_argument("Invalid variant set: '" + setName + "'");
            }
            {
                // TF_WARN expands to unqualified OpenUSD names.
                using namespace PXR_NS;
                TF_WARN(
                    "Authoring unchecked selection '%s' of variant set '%s' on '%s', whose remote reference OpenUSD "
                    "cannot open",
                    selection.c_str(), setName.c_str(), path.c_str());
            }
        }
        variantSets.GetVariantSet(setName).SetVariantSelection(selection);
    }
}

bool createPrimAttribute(int64_t stageId,
                         const std::string& path,
                         const std::string& attributeName,
                         const std::string& typeName)
{
    PXR_NS::UsdPrim prim = details::getPrimAtPath(stageId, path, true);
    PXR_NS::SdfValueTypeName valueTypeName = PXR_NS::SdfSchema::GetInstance().FindType(typeName);
    if (!valueTypeName)
    {
        throw std::invalid_argument("Unknown attribute type name: '" + typeName + "'");
    }
    if (PXR_NS::UsdAttribute attribute = prim.GetAttribute(PXR_NS::TfToken(attributeName)))
    {
        if (attribute.GetTypeName() != valueTypeName)
        {
            throw std::invalid_argument("Prim at path '" + path + "' already has attribute '" + attributeName +
                                        "' with type '" + attribute.GetTypeName().GetAsToken().GetString() + "'");
        }
        return true;
    }
    return prim.CreateAttribute(PXR_NS::TfToken(attributeName), valueTypeName).IsValid();
}

bool removePrimAttribute(int64_t stageId, const std::string& path, const std::string& attributeName)
{
    PXR_NS::UsdPrim prim = details::getPrimAtPath(stageId, path, true);
    if (!prim.GetAttribute(PXR_NS::TfToken(attributeName)))
    {
        throw isaacsim::common::exceptions::AttributeNameError(attributeName, getPrimAttributeNames(stageId, path));
    }
    return prim.RemoveProperty(PXR_NS::TfToken(attributeName));
}

std::vector<std::string> getPrimAttributeConnections(int64_t stageId,
                                                     const std::string& path,
                                                     const std::string& attributeName)
{
    PXR_NS::UsdPrim prim = details::getPrimAtPath(stageId, path, true);
    std::vector<std::string> result;
    if (PXR_NS::UsdAttribute attribute = prim.GetAttribute(PXR_NS::TfToken(attributeName)))
    {
        PXR_NS::SdfPathVector sources;
        attribute.GetConnections(&sources);
        result.reserve(sources.size());
        for (const auto& source : sources)
        {
            result.push_back(source.GetString());
        }
    }
    return result;
}

bool setPrimAttributeConnections(int64_t stageId,
                                 const std::string& path,
                                 const std::string& attributeName,
                                 const std::vector<std::string>& sources)
{
    PXR_NS::UsdPrim prim = details::getPrimAtPath(stageId, path, true);
    PXR_NS::UsdAttribute attribute = prim.GetAttribute(PXR_NS::TfToken(attributeName));
    if (!attribute)
    {
        throw isaacsim::common::exceptions::AttributeNameError(attributeName, getPrimAttributeNames(stageId, path));
    }
    PXR_NS::SdfPathVector sourcePaths;
    sourcePaths.reserve(sources.size());
    for (const auto& source : sources)
    {
        PXR_NS::SdfPath sourcePath =
            PXR_NS::SdfPath::IsValidPathString(source) ? PXR_NS::SdfPath(source) : PXR_NS::SdfPath();
        if (!sourcePath.IsAbsolutePath() || !sourcePath.IsPrimPropertyPath())
        {
            throw std::invalid_argument("Connection source '" + source + "' is not an absolute attribute path");
        }
        sourcePaths.push_back(std::move(sourcePath));
    }
    // An explicit (possibly empty) list also overrides the connections authored in weaker layers.
    return attribute.SetConnections(sourcePaths);
}

std::vector<std::string> getPrimRelationshipTargets(int64_t stageId,
                                                    const std::string& path,
                                                    const std::string& relationshipName)
{
    const auto prim = details::getPrimAtPath(stageId, path, true);
    const auto relationship = prim.GetRelationship(PXR_NS::TfToken(relationshipName));
    PXR_NS::SdfPathVector targets;
    PXR_NS::TfErrorMark errors;
    if (relationship)
    {
        relationship.GetTargets(&targets);
    }
    if (!errors.IsClean())
    {
        throw std::runtime_error("Failed to read relationship '" + relationshipName + "'");
    }
    std::vector<std::string> result;
    for (const auto& target : targets)
    {
        result.push_back(target.GetString());
    }
    return result;
}

bool setPrimRelationshipTargets(int64_t stageId,
                                const std::string& path,
                                const std::string& relationshipName,
                                const std::vector<std::string>& targets)
{
    const auto prim = details::getPrimAtPath(stageId, path, true);
    if (!PXR_NS::SdfPath::IsValidNamespacedIdentifier(relationshipName))
    {
        throw std::invalid_argument("Invalid relationship name: '" + relationshipName + "'");
    }
    PXR_NS::SdfPathVector targetPaths;
    targetPaths.reserve(targets.size());
    std::unordered_set<std::string> seen;
    seen.reserve(targets.size());
    for (const auto& target : targets)
    {
        const auto targetPath = PXR_NS::SdfPath::IsValidPathString(target) ? PXR_NS::SdfPath(target) : PXR_NS::SdfPath();
        if (!targetPath.IsAbsolutePath() || !targetPath.IsPrimPath())
        {
            throw std::invalid_argument("Relationship target is not an absolute prim path: '" + target + "'");
        }
        if (!seen.insert(target).second)
        {
            throw std::invalid_argument("Duplicate relationship target: '" + target + "'");
        }
        targetPaths.push_back(targetPath);
    }
    if (prim.GetAttribute(PXR_NS::TfToken(relationshipName)))
    {
        throw std::invalid_argument("Property is an attribute: '" + relationshipName + "'");
    }
    return prim.CreateRelationship(PXR_NS::TfToken(relationshipName), false).SetTargets(targetPaths);
}

AttributeValues getPrimPropertyMetadata(int64_t stageId,
                                        const std::vector<std::string>& paths,
                                        const std::string& propertyName,
                                        const std::string& key)
{
    if (paths.empty())
    {
        throw std::invalid_argument("The `paths` parameter must not be empty");
    }
    const PXR_NS::TfToken keyToken(key);
    MetadataFieldResolver resolver(keyToken);
    std::vector<details::AttributeValue> values;
    values.reserve(paths.size());
    for (const auto& path : paths)
    {
        const MetadataField field = resolver.resolve(stageId, path, propertyName);
        // A field that is not authored converts from an empty value, as the default value of its type.
        PXR_NS::VtValue value;
        if (field.property.HasAuthoredMetadata(keyToken) && field.property.GetMetadata(keyToken, &value) &&
            PXR_NS::SdfSchema::GetInstance().FindType(value).GetAsToken().GetString() != field.typeName)
        {
            throw std::invalid_argument("Metadata field '" + key + "' of '" + propertyName + "' on '" + path +
                                        "' does not hold a '" + field.typeName + "' value");
        }
        values.push_back(details::toAttributeValue(value, field.typeName));
    }
    return stackAttributeValues(values, paths, propertyName, "metadata '" + key + "' of '" + propertyName + "'");
}

bool setPrimPropertyMetadata(int64_t stageId,
                             const std::vector<std::string>& paths,
                             const std::string& propertyName,
                             const std::string& key,
                             const AttributeValues& values)
{
    if (getBatchSize(values) != paths.size())
    {
        throw std::invalid_argument("Metadata values count (" + std::to_string(getBatchSize(values)) +
                                    ") does not match paths count (" + std::to_string(paths.size()) + ")");
    }
    const PXR_NS::TfToken keyToken(key);
    MetadataFieldResolver resolver(keyToken);
    // Validate every prim, property and value before authoring, so that a rejected batch leaves the stage untouched.
    std::vector<std::pair<PXR_NS::UsdProperty, PXR_NS::VtValue>> fields;
    fields.reserve(paths.size());
    for (size_t i = 0; i < paths.size(); ++i)
    {
        MetadataField field = resolver.resolve(stageId, paths[i], propertyName);
        fields.emplace_back(std::move(field.property), details::toVtValue(getBatchRow(values, i), field.typeName));
    }
    bool written = true;
    for (const auto& [property, value] : fields)
    {
        written = property.SetMetadata(keyToken, value) && written;
    }
    return written;
}

std::string getPrimAttributeTypeName(int64_t stageId, const std::string& path, const std::string& attributeName)
{
    PXR_NS::UsdPrim prim = details::getPrimAtPath(stageId, path, true);
    if (PXR_NS::UsdAttribute attribute = prim.GetAttribute(PXR_NS::TfToken(attributeName)))
    {
        return attribute.GetTypeName().GetAsToken().GetString();
    }
    throw isaacsim::common::exceptions::AttributeNameError(attributeName, getPrimAttributeNames(stageId, path));
}

std::string getStoredPrimAttributeTypeName(int64_t stageId, const std::string& path, const std::string& attributeName)
{
    return getPrimAttributeTypeName(stageId, path, attributeName);
}

std::vector<std::string> getPrimAttributeNames(int64_t stageId, const std::string& path)
{
    std::vector<std::string> result;
    PXR_NS::UsdPrim prim = details::getPrimAtPath(stageId, path, true);
    for (const auto& attribute : prim.GetAttributes())
    {
        result.push_back(attribute.GetName().GetString());
    }
    return result;
}

bool hasPrimAttributeValue(int64_t stageId, const std::string& path, const std::string& attributeName)
{
    const auto prim = details::getPrimAtPath(stageId, path, true);
    const auto attribute = prim.GetAttribute(PXR_NS::TfToken(attributeName));
    return attribute && attribute.HasValue();
}

AttributeValues getPrimAttributeValues(int64_t stageId,
                                       const std::vector<std::string>& paths,
                                       const std::string& attributeName)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.openusd");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.getPrimAttributeValues");

    if (paths.empty())
    {
        throw std::invalid_argument("The `paths` parameter must not be empty");
    }
    // if attribute type is asset, string, or token the details::getAttributeValue return std::string
    // if attribute type is asset[], string[], or token[] the details::getAttributeValue return std::vector<std::string>
    // otherwise the details::getAttributeValue return Array
    std::vector<details::AttributeValue> values;
    values.reserve(paths.size());
    for (const auto& path : paths)
    {
        PXR_NS::UsdPrim prim = details::getPrimAtPath(stageId, path, true);
        if (PXR_NS::UsdAttribute attribute = prim.GetAttribute(PXR_NS::TfToken(attributeName)))
        {
            values.push_back(details::getAttributeValue(attribute));
        }
        else
        {
            throw isaacsim::common::exceptions::AttributeNameError(attributeName, getPrimAttributeNames(stageId, path));
        }
    }

    return stackAttributeValues(values, paths, attributeName, "'" + attributeName + "'");
}


std::vector<bool> setPrimAttributeValues(int64_t stageId,
                                         const std::vector<std::string>& paths,
                                         const std::string& attributeName,
                                         const AttributeValues& values)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.openusd");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.setPrimAttributeValues");

    if (paths.empty())
    {
        throw std::invalid_argument("The `paths` parameter must not be empty");
    }
    if (getBatchSize(values) != paths.size())
    {
        throw std::invalid_argument("Attribute values count (" + std::to_string(getBatchSize(values)) +
                                    ") does not match paths count (" + std::to_string(paths.size()) + ")");
    }
    // Resolve every prim and attribute and convert every value before authoring, so that a rejected batch leaves the
    // stage untouched.
    std::vector<std::pair<PXR_NS::UsdAttribute, PXR_NS::VtValue>> writes;
    writes.reserve(paths.size());
    for (size_t i = 0; i < paths.size(); ++i)
    {
        PXR_NS::UsdPrim prim = details::getPrimAtPath(stageId, paths[i], true);
        PXR_NS::UsdAttribute attribute = prim.GetAttribute(PXR_NS::TfToken(attributeName));
        if (!attribute)
        {
            throw isaacsim::common::exceptions::AttributeNameError(
                attributeName, getPrimAttributeNames(stageId, paths[i]));
        }
        PXR_NS::VtValue value =
            details::toVtValue(getBatchRow(values, i), attribute.GetTypeName().GetAsToken().GetString());
        writes.emplace_back(std::move(attribute), std::move(value));
    }
    std::vector<bool> result;
    result.reserve(writes.size());
    for (const auto& [attribute, value] : writes)
    {
        result.push_back(attribute.Set(value));
    }
    return result;
}

std::vector<std::string> findMatchingPrimPaths(int64_t stageId, const std::string& path, bool traverse)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.openusd");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.findMatchingPrimPaths");

    std::vector<std::string> result;
    PXR_NS::UsdStageRefPtr stage = details::getStage(stageId, true);
    if (!stage)
    {
        return result;
    }

    // Check for a valid prim path first to avoid unnecessary regex search.
    if (PXR_NS::SdfPath::IsValidPathString(path))
    {
        PXR_NS::UsdPrim prim = details::getPrimAtPath(stage, path);
        if (prim.IsValid())
        {
            if (traverse)
            {
                for (const auto& p : PXR_NS::UsdPrimRange(prim))
                {
                    result.push_back(p.GetPath().GetString());
                }
            }
            else
            {
                result.push_back(path);
            }
            return result;
        }
    }

    // Regex search.
    if (traverse)
    {
        std::regex pattern;
        try
        {
            pattern = std::regex(path);
        }
        catch (const std::regex_error&)
        {
            return result;
        }
        for (const auto& prim : stage->Traverse())
        {
            std::string primPath = prim.GetPath().GetString();
            if (std::regex_search(primPath, pattern, std::regex_constants::match_continuous))
            {
                result.push_back(primPath);
            }
        }
    }
    else
    {
        // Segment-wise search: split the path by "/" and match level by level
        auto start = path.find_first_not_of('/');
        auto end = path.find_last_not_of('/');
        std::string trimmed = (start == std::string::npos) ? "" : path.substr(start, end - start + 1);

        std::vector<std::regex> patterns;
        std::istringstream ss(trimmed);
        std::string token;
        try
        {
            while (std::getline(ss, token, '/'))
            {
                patterns.emplace_back("^" + token + "$");
            }
        }
        catch (const std::regex_error&)
        {
            return result;
        }

        std::vector<std::string> roots = { "/" };
        std::vector<std::string> matches;

        for (size_t i = 0; i < patterns.size(); ++i)
        {
            for (const auto& root : roots)
            {
                for (const auto& child : details::getPrimAtPath(stage, root).GetChildren())
                {
                    if (std::regex_match(child.GetName().GetString(), patterns[i]))
                    {
                        matches.push_back(child.GetPath().GetString());
                    }
                }
            }
            if (i < patterns.size() - 1)
            {
                roots = std::move(matches);
                matches.clear();
            }
        }
        result = std::move(matches);
    }

    return result;
}

void resetXformOpProperties(int64_t stageId, const std::string& path)
{
    PXR_NS::UsdGeomXformable xformable = details::getXformableAtPath(stageId, path, true, false);
    PXR_NS::UsdPrim prim = xformable.GetPrim();

    // TODO: Capture world pose before touching ops so we can restore it after reordering.

    // Remove non-standard rotation and transform ops.
    static const PXR_NS::TfToken s_kOpsToRemove[] = {
        PXR_NS::TfToken("xformOp:rotateX"),   PXR_NS::TfToken("xformOp:rotateXZY"),
        PXR_NS::TfToken("xformOp:rotateY"),   PXR_NS::TfToken("xformOp:rotateYXZ"),
        PXR_NS::TfToken("xformOp:rotateYZX"), PXR_NS::TfToken("xformOp:rotateZ"),
        PXR_NS::TfToken("xformOp:rotateZYX"), PXR_NS::TfToken("xformOp:rotateZXY"),
        PXR_NS::TfToken("xformOp:rotateXYZ"), PXR_NS::TfToken("xformOp:transform"),
    };
    for (const auto& token : s_kOpsToRemove)
    {
        if (prim.GetAttribute(token))
        {
            prim.RemoveProperty(token);
        }
    }

    // Collect stray `:unitsResolve` properties (skip :scale:unitsResolve - baked below).
    static constexpr std::string_view s_kUnitsResolveSuffix = ":unitsResolve";
    std::vector<PXR_NS::TfToken> unitsResolveToRemove;
    for (const auto& attribute : prim.GetAttributes())
    {
        const PXR_NS::TfToken token = attribute.GetName();
        const std::string_view name = token.GetString();
        if (name.find(s_kUnitsResolveSuffix) != std::string_view::npos && name.find(":scale:") == std::string_view::npos)
        {
            unitsResolveToRemove.push_back(token);
        }
    }
    for (const auto& token : unitsResolveToRemove)
    {
        prim.RemoveProperty(token);
    }

    // Ensure xformOp:translate (double precision).
    PXR_NS::UsdGeomXformOp xformOpTranslate;
    if (PXR_NS::UsdAttribute attribute = prim.GetAttribute(PXR_NS::TfToken("xformOp:translate")))
    {
        xformOpTranslate = PXR_NS::UsdGeomXformOp(attribute);
    }
    else
    {
        xformOpTranslate =
            xformable.AddXformOp(PXR_NS::UsdGeomXformOp::TypeTranslate, PXR_NS::UsdGeomXformOp::PrecisionDouble);
    }

    // Ensure xformOp:orient (double precision).
    PXR_NS::UsdGeomXformOp xformOpOrient;
    if (PXR_NS::UsdAttribute attribute = prim.GetAttribute(PXR_NS::TfToken("xformOp:orient")))
    {
        xformOpOrient = PXR_NS::UsdGeomXformOp(attribute);
    }
    else
    {
        xformOpOrient = xformable.AddXformOp(PXR_NS::UsdGeomXformOp::TypeOrient, PXR_NS::UsdGeomXformOp::PrecisionDouble);
    }

    // Ensure xformOp:scale (double precision), baking :unitsResolve into the scale value.
    PXR_NS::UsdGeomXformOp xformOpScale;
    if (PXR_NS::UsdAttribute scaleAttr = prim.GetAttribute(PXR_NS::TfToken("xformOp:scale")))
    {
        xformOpScale = PXR_NS::UsdGeomXformOp(scaleAttr);
        if (PXR_NS::UsdAttribute unitsResolveAttr = prim.GetAttribute(PXR_NS::TfToken("xformOp:scale:unitsResolve")))
        {
            PXR_NS::GfVec3d scale, unitsResolve;
            scaleAttr.Get(&scale);
            unitsResolveAttr.Get(&unitsResolve);
            scaleAttr.Set(
                PXR_NS::GfVec3d(scale[0] * unitsResolve[0], scale[1] * unitsResolve[1], scale[2] * unitsResolve[2]));
            prim.RemoveProperty(PXR_NS::TfToken("xformOp:scale:unitsResolve"));
        }
    }
    else
    {
        xformOpScale = xformable.AddXformOp(PXR_NS::UsdGeomXformOp::TypeScale, PXR_NS::UsdGeomXformOp::PrecisionDouble);
        xformOpScale.Set(PXR_NS::GfVec3d(1.0, 1.0, 1.0));
    }

    // Apply canonical op order.
    xformable.ClearXformOpOrder();
    xformable.SetXformOpOrder({ xformOpTranslate, xformOpOrient, xformOpScale });
}

array::Array getXformLocalScales(int64_t stageId, const std::vector<std::string>& paths)
{
    std::vector<std::vector<double>> scales;
    scales.reserve(paths.size());
    for (const auto& path : paths)
    {
        const PXR_NS::GfVec3d scale =
            details::getXformLocalScale(details::getXformableAtPath(stageId, path, true, false));
        scales.push_back({ scale[0], scale[1], scale[2] });
    }
    return array::Array(scales);
}

void setXformLocalScales(int64_t stageId, const std::vector<std::string>& paths, const array::Array& scales)
{
    const int64_t batchSize = static_cast<int64_t>(paths.size());
    if (scales.ndim() != 2 || scales.shape()[0] != batchSize || scales.shape()[1] != 3)
    {
        throw std::invalid_argument("The `scales` parameter must have shape (" + std::to_string(batchSize) + ", 3)");
    }
    for (size_t i = 0; i < paths.size(); ++i)
    {
        auto scale = const_cast<array::Array&>(scales).at(i).get<std::vector<double>>();
        details::setXformLocalScale(
            details::getXformableAtPath(stageId, paths[i], true, true), PXR_NS::GfVec3d(scale[0], scale[1], scale[2]));
    }
}

std::tuple<array::Array, array::Array> getXformLocalPoses(int64_t stageId, const std::vector<std::string>& paths)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.openusd");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.getXformLocalPoses");

    std::vector<std::vector<double>> translations, orientations;
    translations.reserve(paths.size());
    orientations.reserve(paths.size());
    for (const auto& path : paths)
    {
        const auto [translation, orientation] =
            details::getXformLocalPose(details::getXformableAtPath(stageId, path, true, false));
        const auto& imaginary = orientation.GetImaginary();
        translations.push_back({ translation[0], translation[1], translation[2] });
        orientations.push_back({ imaginary[0], imaginary[1], imaginary[2], orientation.GetReal() });
    }
    return { array::Array(translations), array::Array(orientations) };
}

void setXformLocalPoses(int64_t stageId,
                        const std::vector<std::string>& paths,
                        const std::optional<array::Array>& translations,
                        const std::optional<array::Array>& orientations)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.openusd");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.setXformLocalPoses");

    if (!translations.has_value() && !orientations.has_value())
    {
        throw std::invalid_argument("At least one of the `translations` or `orientations` parameters must be provided");
    }
    const int64_t batchSize = static_cast<int64_t>(paths.size());
    if (translations.has_value() &&
        (translations->ndim() != 2 || translations->shape()[0] != batchSize || translations->shape()[1] != 3))
    {
        throw std::invalid_argument("The `translations` parameter must have shape (" + std::to_string(batchSize) + ", 3)");
    }
    if (orientations.has_value() &&
        (orientations->ndim() != 2 || orientations->shape()[0] != batchSize || orientations->shape()[1] != 4))
    {
        throw std::invalid_argument("The `orientations` parameter must have shape (" + std::to_string(batchSize) + ", 4)");
    }

    std::optional<PXR_NS::GfVec3d> translation;
    std::optional<PXR_NS::GfQuatd> orientation;
    for (size_t i = 0; i < paths.size(); ++i)
    {
        translation = std::nullopt;
        orientation = std::nullopt;
        if (translations.has_value())
        {
            auto translationValue = const_cast<array::Array&>(*translations).at(i).get<std::vector<double>>();
            translation = PXR_NS::GfVec3d(translationValue[0], translationValue[1], translationValue[2]);
        }
        if (orientations.has_value())
        {
            auto orientationValue = const_cast<array::Array&>(*orientations).at(i).get<std::vector<double>>();
            orientation = PXR_NS::GfQuatd(
                orientationValue[3], PXR_NS::GfVec3d(orientationValue[0], orientationValue[1], orientationValue[2]));
        }
        details::setXformLocalPose(details::getXformableAtPath(stageId, paths[i], true, true), translation, orientation);
    }
}

std::tuple<array::Array, array::Array> getXformWorldPoses(int64_t stageId, const std::vector<std::string>& paths)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.openusd");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.getXformWorldPoses");

    std::vector<std::vector<double>> positions, orientations;
    positions.reserve(paths.size());
    orientations.reserve(paths.size());
    for (const auto& path : paths)
    {
        const auto [position, orientation] =
            details::getXformWorldPose(details::getXformableAtPath(stageId, path, true, false));
        const auto& imaginary = orientation.GetImaginary();
        positions.push_back({ position[0], position[1], position[2] });
        orientations.push_back({ imaginary[0], imaginary[1], imaginary[2], orientation.GetReal() });
    }
    return { array::Array(positions), array::Array(orientations) };
}

void setXformWorldPoses(int64_t stageId,
                        const std::vector<std::string>& paths,
                        const std::optional<array::Array>& positions,
                        const std::optional<array::Array>& orientations)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.openusd");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.setXformWorldPoses");

    if (!positions.has_value() && !orientations.has_value())
    {
        throw std::invalid_argument("At least one of the `positions` or `orientations` parameters must be provided");
    }
    const int64_t batchSize = static_cast<int64_t>(paths.size());
    if (positions.has_value() &&
        (positions->ndim() != 2 || positions->shape()[0] != batchSize || positions->shape()[1] != 3))
    {
        throw std::invalid_argument("The `positions` parameter must have shape (" + std::to_string(batchSize) + ", 3)");
    }
    if (orientations.has_value() &&
        (orientations->ndim() != 2 || orientations->shape()[0] != batchSize || orientations->shape()[1] != 4))
    {
        throw std::invalid_argument("The `orientations` parameter must have shape (" + std::to_string(batchSize) + ", 4)");
    }

    std::optional<PXR_NS::GfVec3d> position;
    std::optional<PXR_NS::GfQuatd> orientation;
    for (size_t i = 0; i < paths.size(); ++i)
    {
        position = std::nullopt;
        orientation = std::nullopt;
        if (positions.has_value())
        {
            auto positionValue = const_cast<array::Array&>(*positions).at(i).get<std::vector<double>>();
            position = PXR_NS::GfVec3d(positionValue[0], positionValue[1], positionValue[2]);
        }
        if (orientations.has_value())
        {
            auto orientationValue = const_cast<array::Array&>(*orientations).at(i).get<std::vector<double>>();
            orientation = PXR_NS::GfQuatd(
                orientationValue[3], PXR_NS::GfVec3d(orientationValue[0], orientationValue[1], orientationValue[2]));
        }
        details::setXformWorldPose(details::getXformableAtPath(stageId, paths[i], true, true), position, orientation);
    }
}

array::Array getXformLocalMatrices(int64_t stageId, const std::vector<std::string>& paths)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.openusd");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.getXformLocalMatrices");

    std::vector<double> matrices;
    matrices.reserve(paths.size() * 16);
    for (const auto& path : paths)
    {
        PXR_NS::GfMatrix4d matrix(1.0);
        bool resetsXformStack = false;
        details::getXformableAtPath(stageId, path, true, false)
            .GetLocalTransformation(&matrix, &resetsXformStack, PXR_NS::UsdTimeCode::Default());
        matrices.insert(matrices.end(), matrix.data(), matrix.data() + 16);
    }
    return array::Array(matrices).reshape(array::Shape({ static_cast<int64_t>(paths.size()), int64_t{ 16 } }));
}

void setXformLocalMatrices(int64_t stageId, const std::vector<std::string>& paths, const array::Array& matrices)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.openusd");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.setXformLocalMatrices");

    const int64_t batchSize = static_cast<int64_t>(paths.size());
    if (matrices.ndim() != 2 || matrices.shape()[0] != batchSize || matrices.shape()[1] != 16)
    {
        throw std::invalid_argument("The `matrices` parameter must have shape (" + std::to_string(batchSize) + ", 16)");
    }
    const auto values = matrices.flatten().get<std::vector<double>>();
    // Check every prim and matrix before writing any, so that a call that throws leaves the stage unchanged.
    std::vector<PXR_NS::UsdGeomXformable> xformables;
    std::vector<PXR_NS::GfMatrix4d> locals;
    xformables.reserve(paths.size());
    locals.reserve(paths.size());
    for (size_t i = 0; i < paths.size(); ++i)
    {
        xformables.push_back(details::getXformableAtPath(stageId, paths[i], true, true));
        PXR_NS::GfMatrix4d matrix;
        std::copy_n(values.data() + i * 16, 16, matrix.data());
        // An affine transform, as the transform ops can hold: finite, with a last column of (0, 0, 0, 1).
        constexpr double kAffineTolerance = 1e-9;
        const double* m = matrix.data();
        if (!std::all_of(m, m + 16, [](double value) { return std::isfinite(value); }) ||
            std::abs(m[3]) > kAffineTolerance || std::abs(m[7]) > kAffineTolerance ||
            std::abs(m[11]) > kAffineTolerance || std::abs(m[15] - 1.0) > kAffineTolerance)
        {
            throw std::invalid_argument("The matrix of prim '" + paths[i] + "' is not a finite affine transform");
        }
        if (std::abs(matrix.GetDeterminant3()) < 1e-30)
        {
            throw std::invalid_argument("The matrix of prim '" + paths[i] + "' is singular");
        }
        locals.push_back(matrix);
    }
    for (size_t i = 0; i < paths.size(); ++i)
    {
        writeLocalMatrix(xformables[i], locals[i]);
    }
}

array::Array getXformWorldMatrices(int64_t stageId, const std::vector<std::string>& paths)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.openusd");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.getXformWorldMatrices");

    // One cache shares the ancestors' transforms between the prims.
    PXR_NS::UsdGeomXformCache cache(PXR_NS::UsdTimeCode::Default());
    std::vector<double> matrices;
    matrices.reserve(paths.size() * 16);
    for (const auto& path : paths)
    {
        const PXR_NS::GfMatrix4d matrix = cache.GetLocalToWorldTransform(details::getPrimAtPath(stageId, path, true));
        matrices.insert(matrices.end(), matrix.data(), matrix.data() + 16);
    }
    return array::Array(matrices).reshape(array::Shape({ static_cast<int64_t>(paths.size()), int64_t{ 16 } }));
}

std::vector<bool> getXformResetXformStacks(int64_t stageId, const std::vector<std::string>& paths)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.openusd");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.getXformResetXformStacks");

    std::vector<bool> resets;
    resets.reserve(paths.size());
    for (const auto& path : paths)
    {
        // A prim that is not Xformable, such as a Scope, passes its parent's transform through: it never resets.
        const PXR_NS::UsdGeomXformable xformable(details::getPrimAtPath(stageId, path, true));
        resets.push_back(xformable && xformable.GetResetXformStack());
    }
    return resets;
}

void setXformResetXformStacks(int64_t stageId, const std::vector<std::string>& paths, const std::vector<bool>& resets)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.openusd");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.setXformResetXformStacks");

    if (resets.size() != paths.size())
    {
        throw std::invalid_argument("Expected " + std::to_string(paths.size()) + " reset flags, got " +
                                    std::to_string(resets.size()));
    }
    std::vector<PXR_NS::UsdGeomXformable> xformables;
    xformables.reserve(paths.size());
    for (size_t index = 0; index < paths.size(); ++index)
    {
        PXR_NS::UsdGeomXformable xformable(details::getPrimAtPath(stageId, paths[index], true));
        if (!xformable && resets[index])
        {
            throw std::invalid_argument("Prim '" + paths[index] + "' is not Xformable, so it cannot reset its stack");
        }
        xformables.push_back(std::move(xformable));
    }
    for (size_t index = 0; index < paths.size(); ++index)
    {
        if (xformables[index] && xformables[index].GetResetXformStack() != resets[index] &&
            !xformables[index].SetResetXformStack(resets[index]))
        {
            throw std::runtime_error("Failed to author the transform stack reset of '" + paths[index] + "'");
        }
    }
}

} // namespace openusd
} // namespace usd
} // namespace isaacsim
