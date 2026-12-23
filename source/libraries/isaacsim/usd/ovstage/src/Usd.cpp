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

#include "details/NameTable.hpp"
#include "details/Population.hpp"
#include "details/PopulationStatus.hpp"
#include "details/SchemaHierarchy.hpp"
#include "details/StageConventionWrite.hpp"
#include "details/UsdHelpers.hpp"
#include "details/ValueTypes.hpp"
#include "details/WorldStateNative.hpp"
#include "details/WorldStateRows.hpp"

#include <dlpack/dlpack.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/exceptions/Exceptions.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/common/ovstage/AppliedSchemas.hpp>
#include <isaacsim/common/ovstage/ReadColumn.hpp>
#include <isaacsim/common/ovstage/StageInputWatermarks.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/usd/ovstage/StageConvention.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>
#include <ovstage/ovstage.h>
#include <ovstage/ovstage_api/ovstage_api_types.h>
#include <ovstage/ovstage_api/ovstage_api_utils.h>
#include <ovstage/ovstage_population.h>
#include <ovx/path_dictionary/path_dictionary.h>
#include <ovx/path_dictionary/path_dictionary_utils.h>
#include <ovx/string_types.h>
#include <ovx/types.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <new>
#include <numeric>
#include <optional>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{

namespace
{

const common::logging::Logger g_kLogger("isaacsim.usd.ovstage");

/** @brief Whether an attribute is one of the two columns applied schemas are read from. */
bool isAppliedSchemaAttribute(std::string_view attribute)
{
    const auto& columns = isaacsim::common::ovstage::g_kAppliedSchemaAttributes;
    return std::find(std::begin(columns), std::end(columns), attribute) != std::end(columns);
}

// Ancestry is structural tag metadata: overwrite its token set to replace old tags.
void writeAncestorTypes(ovstage_instance_t* instance,
                        ovstage_query_handle_t query,
                        const std::vector<std::vector<std::string>>& ancestors,
                        ovstage_ordinal_t ordinal)
{
    std::vector<uint32_t> indices;
    for (size_t index = 0; index < ancestors.size(); ++index)
    {
        indices.push_back(static_cast<uint32_t>(index));
    }
    auto prepared =
        details::TextWriteRows::create(ovstage_get_path_dictionary(instance), common::interfaces::Values(ancestors),
                                       indices, OVSTAGE_SEMANTIC_TOKEN_ID, true);
    if (!prepared)
    {
        throw common::interfaces::StatusError(prepared.getError());
    }
    auto data = prepared.getValue()->data();
    data.semantic = OVSTAGE_SEMANTIC_NONE;
    const ovx_token_or_string_t attribute{
        OVX_INVALID_TOKEN, { details::g_kAncestorTypesAttribute.data(), details::g_kAncestorTypesAttribute.size() }
    };
    details::complete(instance,
                      ovstage_write_attribute(instance, query, attribute, ordinal, data, OVSTAGE_PRIM_MODE_UPSERT),
                      "Update prim type ancestry");
}

// Writes the full schema set for one prim at `ordinal` (no floor advance — caller seals).
void writeSchemasToPath(ovstage_instance_t* instance,
                        path_dictionary_instance_t* dictionary,
                        const std::string& path,
                        const std::vector<std::string>& schemas,
                        ovstage_ordinal_t ordinal)
{
    // Native helpers report failures as statuses; callers catch standard exceptions.
    try
    {
        const details::NativePathQuery query(instance, std::vector<std::string>{ path });
        auto schemaIdentifiers = details::internIdentifiers(dictionary, schemas, false);

        const int64_t shape[1] = { static_cast<int64_t>(schemaIdentifiers.size()) };
        const int64_t strides[1] = { 1 };
        DLTensor tensor{};
        tensor.data = schemaIdentifiers.empty() ? nullptr : schemaIdentifiers.data();
        tensor.device = { kDLCPU, 0 };
        tensor.ndim = 1;
        tensor.dtype = { kDLUInt, 64, 1 };
        tensor.shape = const_cast<int64_t*>(shape);
        tensor.strides = const_cast<int64_t*>(strides);

        ovstage_write_data_t writeDescription{};
        writeDescription.tensors = &tensor;
        writeDescription.tensor_count = 1;
        writeDescription.semantic = OVSTAGE_SEMANTIC_NONE;
        writeDescription.is_array = true;

        // Readers take the union of both schema columns, so an edit rewrites the whole set in both, in one write.
        // Writes are not transactional, so a failure is reported; the ordinal is not sealed here.
        std::array<ovstage_attribute_write_t, 2> writes{};
        for (size_t index = 0; index < writes.size(); ++index)
        {
            const auto attribute = isaacsim::common::ovstage::g_kAppliedSchemaAttributes[index];
            writes[index] = { { OVX_INVALID_TOKEN, { attribute.data(), attribute.size() } }, writeDescription };
        }
        details::complete(instance,
                          ovstage_write_attributes(instance, query.handle(), writes.data(), writes.size(), ordinal,
                                                   OVSTAGE_PRIM_MODE_UPSERT),
                          "Write applied schemas");
    }
    catch (const common::interfaces::Status& failure)
    {
        throw common::interfaces::StatusError(failure);
    }
}

// Returns the usd-prim-type string for the prim at `path`, or std::nullopt if the prim does not exist. Returns "" when
// the prim exists but was defined with an empty type. Throws StatusError if the native read fails, so that callers that
// write never mistake a failed read for a missing or untyped prim.
std::optional<std::string> readPrimType(ovstage_instance_t* instance,
                                        path_dictionary_instance_t* dictionary,
                                        const std::string& path)
{
    try
    {
        const details::NativePathQuery query(instance, std::vector<std::string>{ path });
        const auto attributeToken = details::internToken(instance, details::g_kPrimTypeAttribute);
        ovstage_ordinal_range_t range{};
        range.end_ordinal = OVSTAGE_ORDINAL_MAX;
        range.has_start_ordinal = false;
        isaacsim::common::ovstage::ReadLease read(instance);
        const auto enqueued =
            ovstage_read_attributes(instance, query.handle(), &attributeToken, 1, range, read.getHandleSlot());
        details::complete(instance, enqueued, "Read prim type", true);
        std::optional<std::string> result;
        isaacsim::common::ovstage::ReadGroupLease nativeGroup;
        for (;;)
        {
            const auto status = read.fetch(nativeGroup);
            if (status == OVSTAGE_ERROR_END_OF_ITERATION)
            {
                return result;
            }
            details::check(status, "Fetch prim type", true);
            // native column: a prim type is a token
            const auto column = isaacsim::common::ovstage::singleColumnView(nativeGroup.get());
            if (!column)
            {
                continue;
            }
            const auto& group = *column;
            if (!group.is_delete && group.data.tensor_count == 1 && group.data.tensors && group.data.tensors[0].data &&
                group.data.tensors[0].ndim == 1 && group.data.tensors[0].dtype.code == kDLUInt &&
                group.data.tensors[0].dtype.bits == 64 && group.data.tensors[0].dtype.lanes == 1 &&
                group.data.tensors[0].shape[0] >= 1)
            {
                const uint64_t typeId = *static_cast<const uint64_t*>(group.data.tensors[0].data);
                const std::string resolved = details::resolveToken(dictionary, ovx_token_t{ typeId });
                result.emplace(resolved == details::g_kUntypedSentinel ? "" : resolved);
            }
        }
    }
    catch (const common::interfaces::Status& failure)
    {
        throw common::interfaces::StatusError(failure);
    }
}

// Writes usd-prim-type for one path at `ordinal` (no floor advance — caller seals).
void writePrimTypeToPath(ovstage_instance_t* instance,
                         path_dictionary_instance_t* dictionary,
                         const std::string& path,
                         const std::string& typeName,
                         ovstage_ordinal_t ordinal)
{
    const ovx_string_t typeString{ typeName.c_str(), typeName.size() };
    ovx_token_t typeToken = OVX_INVALID_TOKEN;
    if (path_dictionary_create_tokens_from_strings(dictionary, &typeString, 1, &typeToken).status != OVX_API_SUCCESS)
    {
        return;
    }

    const details::NativePathQuery query(instance, std::vector<std::string>{ path }, std::nothrow);

    uint64_t typeId = typeToken.raw_id;
    const int64_t shape[1] = { 1 };
    const int64_t strides[1] = { 1 };
    DLTensor tensor{};
    tensor.data = &typeId;
    tensor.device = { kDLCPU, 0 };
    tensor.ndim = 1;
    tensor.dtype = { kDLUInt, 64, 1 };
    tensor.shape = const_cast<int64_t*>(shape);
    tensor.strides = const_cast<int64_t*>(strides);

    ovstage_write_data_t writeDescription{};
    writeDescription.tensors = &tensor;
    writeDescription.tensor_count = 1;
    writeDescription.semantic = OVSTAGE_SEMANTIC_NONE;
    writeDescription.is_array = false;

    const ovx_token_or_string_t attributeSpecification{
        OVX_INVALID_TOKEN, ovx_string_t{ details::g_kPrimTypeAttribute.data(), details::g_kPrimTypeAttribute.size() }
    };
    details::waitAndRelease(instance, ovstage_write_attribute(instance, query.handle(), attributeSpecification, ordinal,
                                                              writeDescription, OVSTAGE_PRIM_MODE_UPSERT));
}

struct AttributeTypeInformation
{
    DLDataType dtype{};
    ovstage_attribute_semantic_t semantic{ OVSTAGE_SEMANTIC_NONE };
    bool isArray{ false };
    bool found{ false };
    // The type that a type record declares, when no selected prim holds a value.
    std::optional<details::ValueType> declared;
};

// Reads the stored layout of the values of an attribute; type records are not consulted.
static AttributeTypeInformation readValueTypeInformation(ovstage_instance_t* instance,
                                                         ovstage_query_handle_t query,
                                                         const std::string& attributeName)
{
    AttributeTypeInformation information{};
    const auto token = details::internToken(instance, attributeName);
    ovstage_ordinal_range_t range{};
    range.end_ordinal = OVSTAGE_ORDINAL_MAX;
    details::RetainedRead read(instance);
    details::complete(instance, ovstage_read_attributes(instance, query, &token, 1, range, read.getHandleSlot()),
                      "Read attribute types", true);
    // native column: type information, which getPrimAttributeTypeName() presents by name
    while (const auto* group = read.next())
    {
        if (group->is_delete || group->prims.count == 0)
        {
            continue;
        }
        const auto dtype = details::getElementDataType(group->data.tensors[0]);
        if (information.found && (information.dtype.code != dtype.code || information.dtype.bits != dtype.bits ||
                                  information.dtype.lanes != dtype.lanes || information.isArray != group->is_array ||
                                  information.semantic != group->semantic))
        {
            throw std::invalid_argument("Attribute '" + attributeName + "' has incompatible types in the selected batch");
        }
        information = { dtype, group->semantic, group->is_array, true, std::nullopt };
    }
    return information;
}

// Reads the stored layout of an attribute, or, when no selected prim holds a value, the layout its type record
// declares, as a value of that type would be stored.
static AttributeTypeInformation readAttributeTypeInformation(ovstage_instance_t* instance,
                                                             ovstage_query_handle_t query,
                                                             const std::string& attributeName)
{
    auto information = readValueTypeInformation(instance, query, attributeName);
    if (information.found)
    {
        return information;
    }
    if (const auto declared = details::readDeclaredType(instance, query, attributeName))
    {
        // Native byte strings are byte arrays whether they hold a string or a string array.
        information = { declared->dtype, declared->semantic,
                        declared->array || declared->semantic == OVSTAGE_SEMANTIC_STRING, true, declared };
    }
    return information;
}

// A batch write stores every row in the layout of the values already stored, so a selected prim declared without a
// value must declare a type stored in that layout; otherwise the write would replace its declared type.
static void checkDeclarationsMatchStoredLayout(ovstage_instance_t* instance,
                                               ovstage_query_handle_t query,
                                               const std::string& attributeName,
                                               const AttributeTypeInformation& information)
{
    if (!information.found || information.declared)
    {
        return;
    }
    const auto declared = details::readDeclaredType(instance, query, attributeName);
    if (!declared)
    {
        return;
    }
    // A pinned extent is stored as six doubles whatever its declared type.
    if (details::isPinnedExtent(attributeName, { information.dtype, information.semantic, information.isArray }))
    {
        return;
    }
    // The semantic names the type too, such as a timecode or a color stored as doubles or floats. USD booleans can use
    // kDLBool or byte unsigned integers; native byte strings are byte arrays.
    const auto byteCode = [](DLDataType type)
    { return type.code == kDLBool ? static_cast<uint8_t>(kDLUInt) : type.code; };
    const bool declaredArray = declared->array || declared->semantic == OVSTAGE_SEMANTIC_STRING;
    if (byteCode(information.dtype) != byteCode(declared->dtype) || information.dtype.bits != declared->dtype.bits ||
        information.dtype.lanes != declared->dtype.lanes || information.isArray != declaredArray ||
        information.semantic != declared->semantic)
    {
        throw std::invalid_argument("Attribute '" + attributeName + "' has incompatible types in the selected batch");
    }
}

static AttributeTypeInformation readAttributeTypeInformation(ovstage_instance_t* instance,
                                                             const std::string& path,
                                                             const std::string& attributeName)
{
    details::NativePathQuery query(instance, std::vector<std::string>{ path });
    return readAttributeTypeInformation(instance, query.handle(), attributeName);
}

static array::Dtype dlTypeToDtype(DLDataType dt)
{
    switch (dt.code)
    {
    case kDLBool:
        if (dt.bits == 8)
        {
            return array::Dtype::Bool();
        }
        break;
    case kDLInt:
        switch (dt.bits)
        {
        case 8:
            return array::Dtype::Int8();
        case 16:
            return array::Dtype::Int16();
        case 32:
            return array::Dtype::Int32();
        case 64:
            return array::Dtype::Int64();
        }
        break;
    case kDLUInt:
        switch (dt.bits)
        {
        case 8:
            return array::Dtype::UInt8();
        case 16:
            return array::Dtype::UInt16();
        case 32:
            return array::Dtype::UInt32();
        case 64:
            return array::Dtype::UInt64();
        }
        break;
    case kDLFloat:
        switch (dt.bits)
        {
        case 16:
            return array::Dtype::Float16();
        case 32:
            return array::Dtype::Float32();
        case 64:
            return array::Dtype::Float64();
        }
        break;
    }
    throw std::runtime_error("Unsupported DLDataType");
}

// ---- Xform helpers ----

static const char g_kLocalMatrixAttr[] = "omni:xform";
static const char g_kResetXformStackAttr[] = "omni:resetXformStack";
static constexpr DLDataType g_kMatrix4dDType{ kDLFloat, 64, 16 };

static void identityMat(double m[16])
{
    for (int i = 0; i < 16; ++i)
    {
        m[i] = 0.0;
    }
    m[0] = m[5] = m[10] = m[15] = 1.0;
}

// Invert a TRS matrix (row-vector convention, translation in last row).
static bool invertTRS(const double m[16], double inv[16])
{
    double sx2 = m[0] * m[0] + m[1] * m[1] + m[2] * m[2];
    double sy2 = m[4] * m[4] + m[5] * m[5] + m[6] * m[6];
    double sz2 = m[8] * m[8] + m[9] * m[9] + m[10] * m[10];
    if (sx2 < 1e-30 || sy2 < 1e-30 || sz2 < 1e-30)
    {
        return false;
    }
    double isx2 = 1.0 / sx2, isy2 = 1.0 / sy2, isz2 = 1.0 / sz2;

    // (S*R)^-1 = R^T * S^-1; in row-vector: (R^T*S^-1)[i][j] = matrix[j][i]/sj^2
    double i00 = m[0] * isx2, i01 = m[4] * isy2, i02 = m[8] * isz2;
    double i10 = m[1] * isx2, i11 = m[5] * isy2, i12 = m[9] * isz2;
    double i20 = m[2] * isx2, i21 = m[6] * isy2, i22 = m[10] * isz2;
    double tx = m[12], ty = m[13], tz = m[14];

    inv[0] = i00;
    inv[1] = i01;
    inv[2] = i02;
    inv[3] = 0.0;
    inv[4] = i10;
    inv[5] = i11;
    inv[6] = i12;
    inv[7] = 0.0;
    inv[8] = i20;
    inv[9] = i21;
    inv[10] = i22;
    inv[11] = 0.0;
    inv[12] = -(tx * i00 + ty * i10 + tz * i20);
    inv[13] = -(tx * i01 + ty * i11 + tz * i21);
    inv[14] = -(tx * i02 + ty * i12 + tz * i22);
    inv[15] = 1.0;
    return true;
}

static void extractScale(const double m[16], double s[3])
{
    s[0] = std::sqrt(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
    s[1] = std::sqrt(m[4] * m[4] + m[5] * m[5] + m[6] * m[6]);
    s[2] = std::sqrt(m[8] * m[8] + m[9] * m[9] + m[10] * m[10]);
}

// Rotation matrix (row-vector convention) → quaternion xyzw.
// r{i}{j} = R_row[i][j] = R_col[j][i].
static void convertRotationToQuaternion(
    double r00, double r01, double r02, double r10, double r11, double r12, double r20, double r21, double r22, double q[4])
{
    double trace = r00 + r11 + r22;
    if (trace > 0.0)
    {
        double s = 0.5 / std::sqrt(trace + 1.0);
        q[0] = (r12 - r21) * s;
        q[1] = (r20 - r02) * s;
        q[2] = (r01 - r10) * s;
        q[3] = 0.25 / s;
    }
    else if (r00 > r11 && r00 > r22)
    {
        double s = 2.0 * std::sqrt(1.0 + r00 - r11 - r22);
        q[0] = 0.25 * s;
        q[1] = (r10 + r01) / s;
        q[2] = (r20 + r02) / s;
        q[3] = (r12 - r21) / s;
    }
    else if (r11 > r22)
    {
        double s = 2.0 * std::sqrt(1.0 + r11 - r00 - r22);
        q[0] = (r10 + r01) / s;
        q[1] = 0.25 * s;
        q[2] = (r21 + r12) / s;
        q[3] = (r20 - r02) / s;
    }
    else
    {
        double s = 2.0 * std::sqrt(1.0 + r22 - r00 - r11);
        q[0] = (r20 + r02) / s;
        q[1] = (r21 + r12) / s;
        q[2] = 0.25 * s;
        q[3] = (r01 - r10) / s;
    }
    double len = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (len > 1e-15)
    {
        q[0] /= len;
        q[1] /= len;
        q[2] /= len;
        q[3] /= len;
    }
}

static void extractPose(const double m[16], const double s[3], double t[3], double q[4])
{
    t[0] = m[12];
    t[1] = m[13];
    t[2] = m[14];
    double r00 = (s[0] > 1e-15) ? m[0] / s[0] : 1.0;
    double r01 = (s[0] > 1e-15) ? m[1] / s[0] : 0.0;
    double r02 = (s[0] > 1e-15) ? m[2] / s[0] : 0.0;
    double r10 = (s[1] > 1e-15) ? m[4] / s[1] : 0.0;
    double r11 = (s[1] > 1e-15) ? m[5] / s[1] : 1.0;
    double r12 = (s[1] > 1e-15) ? m[6] / s[1] : 0.0;
    double r20 = (s[2] > 1e-15) ? m[8] / s[2] : 0.0;
    double r21 = (s[2] > 1e-15) ? m[9] / s[2] : 0.0;
    double r22 = (s[2] > 1e-15) ? m[10] / s[2] : 1.0;
    convertRotationToQuaternion(r00, r01, r02, r10, r11, r12, r20, r21, r22, q);
}

// Build TRS matrix from translation, quaternion xyzw, and scale.
static void buildMatrix(const double t[3], const double q[4], const double s[3], double m[16])
{
    double x = q[0], y = q[1], z = q[2], w = q[3];
    // Row-vector convention: R_row = R_col^T
    double r00 = 1 - 2 * (y * y + z * z), r01 = 2 * (x * y + w * z), r02 = 2 * (x * z - w * y);
    double r10 = 2 * (x * y - w * z), r11 = 1 - 2 * (x * x + z * z), r12 = 2 * (y * z + w * x);
    double r20 = 2 * (x * z + w * y), r21 = 2 * (y * z - w * x), r22 = 1 - 2 * (x * x + y * y);
    m[0] = s[0] * r00;
    m[1] = s[0] * r01;
    m[2] = s[0] * r02;
    m[3] = 0.0;
    m[4] = s[1] * r10;
    m[5] = s[1] * r11;
    m[6] = s[1] * r12;
    m[7] = 0.0;
    m[8] = s[2] * r20;
    m[9] = s[2] * r21;
    m[10] = s[2] * r22;
    m[11] = 0.0;
    m[12] = t[0];
    m[13] = t[1];
    m[14] = t[2];
    m[15] = 1.0;
}

// Visit the latest row of `attribute` for each of `paths`. `visit` receives the row's tensor, the index of its path,
// and the index of its row in the tensor; paths without a value are not visited.
template <typename Visit>
static void visitLatestRows(ovstage_instance_t* instance,
                            path_dictionary_instance_t* dictionary,
                            const std::vector<std::string>& paths,
                            const char* attribute,
                            Visit&& visit)
{
    const size_t pathCount = paths.size();
    const details::NativePathQuery query(instance, paths, std::nothrow);
    if (!query.valid())
    {
        return;
    }
    const ovx_string_t attributeString{ attribute, std::strlen(attribute) };
    ovx_token_t token = OVX_INVALID_TOKEN;
    path_dictionary_create_tokens_from_strings(dictionary, &attributeString, 1, &token);
    if (token != OVX_INVALID_TOKEN)
    {
        ovstage_ordinal_range_t range{};
        range.has_start_ordinal = false;
        range.end_ordinal = OVSTAGE_ORDINAL_MAX;
        isaacsim::common::ovstage::ReadLease read(instance);
        ovstage_enqueue_result_t enqueueResult =
            ovstage_read_attributes(instance, query.handle(), &token, 1, range, read.getHandleSlot());
        if (enqueueResult.status == OVSTAGE_OK)
        {
            details::waitAndRelease(instance, enqueueResult);
            isaacsim::common::ovstage::ReadGroupLease nativeGroup;
            while (read.fetch(nativeGroup) == OVSTAGE_OK)
            {
                // native column: transforms, ancestry and paths
                const auto column = isaacsim::common::ovstage::singleColumnView(nativeGroup.get());
                if (!column)
                {
                    continue;
                }
                const auto& group = *column;
                if (!group.is_delete && !group.is_array && !group.data.mask && group.data.tensors &&
                    group.data.tensor_count >= 1 && group.data.tensors[0].data && group.data.tensors[0].shape &&
                    group.data.tensors[0].ndim >= 1)
                {
                    const DLTensor& t = group.data.tensors[0];
                    for (size_t k = 0; k < group.prims.count; ++k)
                    {
                        const size_t outputIndex = isaacsim::common::ovstage::primListIndex(group.prims, k);
                        size_t dataIndex = group.data.index_map ? static_cast<size_t>(group.data.index_map[k]) : k;
                        if (outputIndex < pathCount && static_cast<int64_t>(dataIndex) < t.shape[0])
                        {
                            visit(t, outputIndex, dataIndex);
                        }
                    }
                }
            }
        }
    }
}

// Read omni:xform for pathCount paths; returns pathCount matrices (identity for missing ones).
static std::vector<std::array<double, 16>> readLocalMatrices(ovstage_instance_t* instance,
                                                             path_dictionary_instance_t* dictionary,
                                                             const std::vector<std::string>& paths)
{
    std::vector<std::array<double, 16>> result(paths.size());
    for (auto& m : result)
    {
        identityMat(m.data());
    }
    visitLatestRows(instance, dictionary, paths, g_kLocalMatrixAttr,
                    [&](const DLTensor& t, size_t outputIndex, size_t dataIndex)
                    {
                        if (t.dtype.code == kDLFloat && t.dtype.bits == 64 && details::getElementDataType(t).lanes == 16)
                        {
                            std::memcpy(result[outputIndex].data(), static_cast<const double*>(t.data) + dataIndex * 16,
                                        16 * sizeof(double));
                        }
                    });
    return result;
}

// Read omni:resetXformStack for pathCount paths; a path without the flag inherits its parent's transform.
static std::vector<bool> readResetXformStacks(ovstage_instance_t* instance,
                                              path_dictionary_instance_t* dictionary,
                                              const std::vector<std::string>& paths)
{
    std::vector<bool> result(paths.size(), false);
    visitLatestRows(instance, dictionary, paths, g_kResetXformStackAttr,
                    [&](const DLTensor& t, size_t outputIndex, size_t dataIndex)
                    {
                        if ((t.dtype.code == kDLBool || t.dtype.code == kDLUInt) && t.dtype.bits == 8 &&
                            details::getElementDataType(t).lanes == 1)
                        {
                            result[outputIndex] = static_cast<const uint8_t*>(t.data)[dataIndex] != 0;
                        }
                    });
    return result;
}

// Write one non-array value per path of a fixed-size attribute at ordinal (does NOT advance write floor).
static void writeRows(ovstage_instance_t* instance,
                      ovstage_ordinal_t ordinal,
                      const std::vector<std::string>& paths,
                      std::string_view attribute,
                      DLDataType dtype,
                      ovstage_attribute_semantic_t semantic,
                      const void* data,
                      const char* label)
{
    const size_t pathCount = paths.size();
    const details::NativePathQuery query(instance, paths, std::nothrow);
    if (!query.valid())
    {
        throw std::runtime_error(std::string(label) + ": unable to query paths");
    }
    int64_t shape = static_cast<int64_t>(pathCount);
    DLTensor tensor{};
    tensor.data = const_cast<void*>(data);
    tensor.device = { kDLCPU, 0 };
    tensor.ndim = 1;
    tensor.dtype = dtype;
    tensor.shape = &shape;
    ovstage_write_data_t write{};
    write.tensors = &tensor;
    write.tensor_count = 1;
    write.semantic = semantic;
    write.is_array = false;
    const ovx_token_or_string_t attributeArgument{ OVX_INVALID_TOKEN, { attribute.data(), attribute.size() } };
    details::complete(
        instance,
        ovstage_write_attribute(instance, query.handle(), attributeArgument, ordinal, write, OVSTAGE_PRIM_MODE_UPSERT),
        label);
}

// Write omni:xform matrices for pathCount paths at ordinal (does NOT advance write floor).
static void writeLocalMatrices(ovstage_instance_t* instance,
                               ovstage_ordinal_t ordinal,
                               const std::vector<std::string>& paths,
                               const std::vector<std::array<double, 16>>& matrices)
{
    std::vector<double> flat(paths.size() * 16);
    for (size_t i = 0; i < paths.size(); ++i)
    {
        std::memcpy(flat.data() + i * 16, matrices[i].data(), 16 * sizeof(double));
    }
    writeRows(instance, ordinal, paths, g_kLocalMatrixAttr, g_kMatrix4dDType, OVSTAGE_SEMANTIC_MATRIX, flat.data(),
              "Write local transforms");
}

// Record only a successfully sealed transform-only publication. Native/untracked edits leave a gap.
static void recordAuthoredTransforms(ovstage_instance_t* instance,
                                     uint64_t ordinal,
                                     const std::vector<std::string>& paths,
                                     const std::vector<std::array<double, 16>>& matrices)
{
    const auto store = details::getArrayStore(instance);
    if (!store)
    {
        return;
    }
    std::lock_guard<std::mutex> guard(store->mutex);
    auto& changes = store->authoredTransforms[ordinal];
    for (size_t index = 0; index < paths.size(); ++index)
    {
        changes[paths[index]] = matrices[index];
    }
    while (store->authoredTransforms.size() > 64)
    {
        store->authoredTransforms.erase(store->authoredTransforms.begin());
    }
}

// Build ancestor chain [root_child, ..., parent, path], excluding "/".
static std::vector<std::string> ancestorChain(const std::string& path)
{
    std::vector<std::string> chain;
    std::string cur = path;
    while (!cur.empty() && cur != "/")
    {
        chain.push_back(cur);
        size_t pos = cur.rfind('/');
        if (pos == 0)
        {
            break;
        }
        cur = cur.substr(0, pos);
    }
    std::reverse(chain.begin(), chain.end());
    return chain;
}

// W = L_self * L_parent * ...  (row-vector convention; accumulate by prepending each level). A prim that resets the
// transform stack drops its ancestors' transforms.
static std::array<double, 16> computeWorldMatrix(ovstage_instance_t* instance,
                                                 path_dictionary_instance_t* dictionary,
                                                 const std::string& path)
{
    const auto chain = ancestorChain(path);
    const auto locals = readLocalMatrices(instance, dictionary, chain);
    const auto resets = readResetXformStacks(instance, dictionary, chain);
    std::array<double, 16> world;
    identityMat(world.data());
    for (size_t index = 0; index < chain.size(); ++index)
    {
        if (resets[index])
        {
            world = locals[index];
            continue;
        }
        std::array<double, 16> composed;
        details::multiplyMatrix4d(locals[index].data(), world.data(), composed.data());
        world = composed;
    }
    return world;
}

static std::string parentPath(const std::string& path)
{
    if (path.empty() || path == "/")
    {
        return "";
    }
    size_t pos = path.rfind('/');
    if (pos == 0)
    {
        return "/";
    }
    return path.substr(0, pos);
}

// Reuse the type read for validation and its diagnostic without a second native lookup.
bool isAWithKnownType(int64_t stageId, const std::string& path, const std::string& typeName, const std::string& schemaType)
{
    if (typeName == schemaType)
    {
        return true;
    }
    auto* instance = details::getInstance(stageId, true);
    details::NativePathQuery query(instance, std::vector<std::string>{ path });
    const auto attribute = details::internToken(instance, details::g_kAncestorTypesAttribute);
    const auto target = details::internToken(instance, schemaType);
    details::RetainedRead read(instance);
    ovstage_ordinal_range_t range{};
    range.end_ordinal = OVSTAGE_ORDINAL_MAX;
    details::complete(instance,
                      ovstage_read_attributes(instance, query.handle(), &attribute, 1, range, read.getHandleSlot()),
                      "Read prim type ancestry", true);
    std::optional<bool> matches;
    // native column: prim types
    while (const auto* group = read.next())
    {
        if (!group->prims.count || !details::rowPresent(*group, 0))
        {
            continue;
        }
        if (group->is_delete)
        {
            matches.reset();
            continue;
        }
        const auto row = details::valueRow(*group, 0);
        // Population stores token IDs with NONE semantics. Scan the borrowed CPU tensor before
        // releasing the read, without packing it into an Array or copying it into a vector.
        if (!group->is_array || row.device.device_type != kDLCPU || row.dtype.code != kDLUInt || row.dtype.bits != 64 ||
            row.dtype.lanes != 1 || row.ndim != 1 || !row.shape || row.shape[0] < 0 || (row.shape[0] && !row.data))
        {
            throw std::invalid_argument("usd-ancestor-types must be a token array");
        }
        matches = false;
        const auto stride = row.strides ? row.strides[0] : 1;
        for (int64_t index = 0; index < row.shape[0]; ++index)
        {
            uint64_t ancestor = 0;
            const auto* value = static_cast<const std::byte*>(row.data) + row.byte_offset +
                                index * stride * static_cast<int64_t>(sizeof(ancestor));
            std::memcpy(&ancestor, value, sizeof(ancestor));
            if (ancestor == target.raw_id)
            {
                matches = true;
                break;
            }
        }
    }
    // A present empty array is authoritative; only absent ancestry uses the fallback table.
    return matches ? *matches : details::isSchemaTypeOrDerived(typeName, schemaType);
}

static void validateXformable(int64_t stageId, const std::string& path)
{
    details::validatePrimAtPath(stageId, path, true);
    const std::string type = getTypeName(stageId, path);
    if (!isAWithKnownType(stageId, path, type, "Xformable"))
    {
        throw std::invalid_argument("Prim '" + path + "' (type '" + type + "') is not Xformable");
    }
}

/// Splits row-major ``(N, 16)`` values into one matrix per prim, refusing any that is not a finite affine transform
/// (last column (0, 0, 0, 1)), as the pose getters decompose, or, with @p refuseSingular, that has no inverse.
static std::vector<std::array<double, 16>> toLocalMatrices(const std::vector<std::string>& paths,
                                                           const std::vector<double>& values,
                                                           bool refuseSingular)
{
    constexpr double kAffineTolerance = 1e-9;
    std::vector<std::array<double, 16>> matrices(paths.size());
    for (size_t i = 0; i < paths.size(); ++i)
    {
        auto& m = matrices[i];
        std::copy_n(values.data() + i * 16, 16, m.begin());
        if (!std::all_of(m.begin(), m.end(), [](double value) { return std::isfinite(value); }) ||
            std::abs(m[3]) > kAffineTolerance || std::abs(m[7]) > kAffineTolerance ||
            std::abs(m[11]) > kAffineTolerance || std::abs(m[15] - 1.0) > kAffineTolerance)
        {
            throw std::invalid_argument("The matrix of prim '" + paths[i] + "' is not a finite affine transform");
        }
        if (!refuseSingular)
        {
            continue;
        }
        const double determinant = m[0] * (m[5] * m[10] - m[6] * m[9]) - m[1] * (m[4] * m[10] - m[6] * m[8]) +
                                   m[2] * (m[4] * m[9] - m[5] * m[8]);
        if (std::abs(determinant) < 1e-30)
        {
            throw std::invalid_argument("The matrix of prim '" + paths[i] + "' is singular");
        }
    }
    return matrices;
}

static void sealOrdinal(ovstage_instance_t* instance, ovstage_ordinal_t ordinal)
{
    ovstage_write_floor_desc_t floorDescription{};
    floorDescription.ordinal = ordinal;
    floorDescription.scope = OVSTAGE_SCOPE_ALL;
    details::complete(instance, ovstage_advance_write_floor(instance, &floorDescription), "Seal authored transforms");
}

/** @brief The detail of the last population failure on this thread. */
std::string getPopulationError()
{
    const auto error = ovstage_population_get_last_error();
    return std::string(error.ptr ? error.ptr : "", error.ptr ? error.length : 0);
}

/**
 * @brief Find an attribute of a populated stage whose name is reserved for simulation input.
 * @details One query over every prim lists the attribute names the stage holds.
 * @return The first reserved name, or none.
 * @throws isaacsim::common::interfaces::Status When the stage cannot be queried.
 */
static std::optional<std::string> findReservedInputAttribute(ovstage_instance_t* instance)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.findReservedInputAttribute");
    isaacsim::common::ovstage::QueryLease query(instance);
    const ovstage_filter_t everyPrim{ nullptr, 0 };
    details::complete(instance, ovstage_query(instance, &everyPrim, nullptr, 0, query.getHandleSlot()),
                      "List the attributes of the populated stage", /*read=*/true);
    ovstage_query_result_t result{};
    details::check(ovstage_fetch_query_result(instance, query.get(), OVSTAGE_TIMEOUT_INFINITE, &result),
                   "List the attributes of the populated stage", /*read=*/true);
    std::optional<std::string> found;
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(instance);
    for (size_t index = 0; index < result.attribute_count && !found; ++index)
    {
        ovx_string_t name{};
        if (path_dictionary_get_strings_from_tokens(dictionary, &result.attributes[index], 1, &name).status ==
                OVX_API_SUCCESS &&
            name.ptr &&
            common::interfaces::details::progression::isReservedInputName(std::string_view(name.ptr, name.length)))
        {
            found.emplace(name.ptr, name.length);
        }
    }
    ovstage_release_query_result(instance, &result);
    return found;
}

/**
 * @brief Give every populated prim that has no type, other than the root, the untyped prim type that definePrim()
 * writes.
 * @details Population gives such a prim no `usd-prim-type`, and World State reads list the prims that exist at an
 * ordinal from that recorded column, so without it a typeless prim would exist only for live reads.
 * @param[in] instance Native stage instance; nothing else accesses it yet.
 * @param[in] ordinal Unsealed ordinal of the population.
 * @throws isaacsim::common::interfaces::Status When the stage cannot be queried or written.
 */
static void writeUntypedPrimTypes(ovstage_instance_t* instance, ovstage_ordinal_t ordinal)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.writeUntypedPrimTypes");
    auto* dictionary = ovstage_get_path_dictionary(instance);
    details::NameTable names;
    // The root always exists and is never listed, so it needs no type.
    const auto root = names.paths(dictionary, { "/" }).front();
    std::vector<ovx_primpath_t> untyped;
    {
        ovstage_predicate_t predicate{};
        predicate.attribute = { OVX_INVALID_TOKEN,
                                { details::g_kPrimTypeAttribute.data(), details::g_kPrimTypeAttribute.size() } };
        predicate.op = OVSTAGE_FILTER_OP_NOT_HAS;
        const ovstage_filter_t filter{ &predicate, 1 };
        isaacsim::common::ovstage::QueryLease query(instance);
        details::complete(instance, ovstage_query(instance, &filter, nullptr, 0, query.getHandleSlot()),
                          "List the prims population gave no type", /*read=*/true);
        const auto token = names.token(dictionary, details::g_kPathAttribute);
        ovstage_ordinal_range_t range{};
        range.end_ordinal = OVSTAGE_ORDINAL_MAX;
        details::RetainedRead read(instance);
        details::complete(instance,
                          ovstage_read_attributes(instance, query.get(), &token, 1, range, read.getHandleSlot()),
                          "List the prims population gave no type", /*read=*/true);
        // native column: prim types
        while (const auto* group = read.next())
        {
            if (group->is_delete)
            {
                continue;
            }
            details::ReadGroupPaths paths(dictionary, names, group->prims, false);
            for (size_t row = 0; row < group->prims.count; ++row)
            {
                const auto prim = paths.id(row);
                if (prim.raw_id != root.raw_id)
                {
                    untyped.push_back(prim);
                }
            }
        }
    }
    if (untyped.empty())
    {
        return;
    }
    std::vector<uint64_t> types(untyped.size(), details::internToken(instance, details::g_kUntypedSentinel).raw_id);
    const details::NativePathQuery query(instance, std::move(untyped));
    const int64_t shape[1] = { static_cast<int64_t>(types.size()) };
    const int64_t strides[1] = { 1 };
    DLTensor tensor{};
    tensor.data = types.data();
    tensor.device = { kDLCPU, 0 };
    tensor.ndim = 1;
    tensor.dtype = { kDLUInt, 64, 1 };
    tensor.shape = const_cast<int64_t*>(shape);
    tensor.strides = const_cast<int64_t*>(strides);
    ovstage_write_data_t data{};
    data.tensors = &tensor;
    data.tensor_count = 1;
    data.semantic = OVSTAGE_SEMANTIC_NONE;
    const ovx_token_or_string_t attribute{
        OVX_INVALID_TOKEN, { details::g_kPrimTypeAttribute.data(), details::g_kPrimTypeAttribute.size() }
    };
    details::complete(
        instance, ovstage_write_attribute(instance, query.handle(), attribute, ordinal, data, OVSTAGE_PRIM_MODE_UPSERT),
        "Write the untyped prim type of prims population gave no type");
}

/**
 * @brief Create a stage populated from USD, with every registered population.
 * @return Stage identifier, or -1 if the instance cannot be created or population fails.
 */
int64_t populateNewStage(const std::string& source, bool fromFile)
{
    details::ensurePopulationSchemasRegistered();
    ovstage_instance_desc_t desc{};
    ovstage_instance_t* instance = nullptr;
    if (ovstage_create_instance(&desc, &instance) != OVSTAGE_OK)
    {
        return -1;
    }

    // An engine registered later is populated when a simulation starts it.
    const auto populations = details::getPopulations();
    const auto populationEnqueue = details::populateStage(instance, source, fromFile, populations);
    if (populationEnqueue.status != OVSTAGE_OK ||
        ovstage_population_wait_op(instance, populationEnqueue.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr) != OVSTAGE_OK)
    {
        // A registered description OVStage rejects fails every import, so name the cause.
        ISAACSIM_LOG_ERROR(g_kLogger, "Unable to populate a stage from USD ({} registered populations): {}",
                           populations.size(), getPopulationError());
        ovstage_destroy_instance(instance);
        return -1;
    }
    // Only a seal may write the stage input record, so a source that brings its prim is rejected rather than stripped:
    // a record it holds is no seal's. Repopulation reads the same source, so it cannot bring the prim later.
    // No value when the check fails, which rejects the source too, so no failure leaves the instance behind.
    std::optional<bool> reserved;
    try
    {
        reserved = details::primExists(instance, std::string(isaacsim::common::ovstage::g_kStageInputWatermarksPrimPath));
    }
    catch (const common::interfaces::Status& error)
    {
        ISAACSIM_LOG_ERROR(
            g_kLogger, "Unable to check a stage populated from USD for the stage input record: {}", error.message);
    }
    catch (...)
    {
        ISAACSIM_LOG_ERROR(g_kLogger, "Unable to check a stage populated from USD for the stage input record");
    }
    if (reserved.value_or(true))
    {
        if (reserved)
        {
            ISAACSIM_LOG_ERROR(g_kLogger,
                               "Unable to open a stage from USD that defines '{}', which is reserved for the stage "
                               "input record",
                               isaacsim::common::ovstage::g_kStageInputWatermarksPrimPath);
        }
        ovstage_destroy_instance(instance);
        return -1;
    }
    // Names under the simulation input prefix are reserved for input an engine takes as stored, so a source that
    // authors one is rejected too, rather than stripped.
    std::optional<std::string> reservedInput;
    try
    {
        reservedInput = findReservedInputAttribute(instance);
    }
    catch (...)
    {
        ISAACSIM_LOG_ERROR(g_kLogger, "Unable to check a stage populated from USD for reserved attribute names");
        ovstage_destroy_instance(instance);
        return -1;
    }
    if (reservedInput)
    {
        ISAACSIM_LOG_ERROR(g_kLogger,
                           "Unable to open a stage from USD that authors '{}': names that start with '{}' are reserved "
                           "for simulation input",
                           *reservedInput, common::interfaces::details::progression::g_kInputAttributePrefix);
        ovstage_destroy_instance(instance);
        return -1;
    }
    try
    {
        writeUntypedPrimTypes(instance, /*ordinal=*/1);
    }
    catch (const common::interfaces::Status& error)
    {
        ISAACSIM_LOG_ERROR(
            g_kLogger, "Unable to give the typeless prims of a stage populated from USD a type: {}", error.message);
        ovstage_destroy_instance(instance);
        return -1;
    }
    catch (...)
    {
        ISAACSIM_LOG_ERROR(g_kLogger, "Unable to give the typeless prims of a stage populated from USD a type");
        ovstage_destroy_instance(instance);
        return -1;
    }

    sealOrdinal(instance, /*ordinal=*/1);
    details::StagePopulation state;
    state.usdSource = true;
    for (const auto& population : populations)
    {
        state.applied.push_back(population->name);
    }
    return details::registerInstance(instance, /*nextOrdinal=*/2, std::move(state));
}

} // namespace

int64_t createStage()
{
    details::ensurePopulationSchemasRegistered();
    ovstage_instance_desc_t desc{};
    ovstage_instance_t* instance = nullptr;
    if (ovstage_create_instance(&desc, &instance) != OVSTAGE_OK)
    {
        return -1;
    }
    return details::registerInstance(instance);
}

int64_t createSimulationStage()
{
    details::ensurePopulationSchemasRegistered();
    ovstage_instance_desc_t desc{};
    ovstage_instance_t* instance = nullptr;
    if (ovstage_create_instance(&desc, &instance) != OVSTAGE_OK)
    {
        return -1;
    }
    // The stage starts as a stage populated from USD that authors only the convention, as OpenUSD's new stages do.
    try
    {
        details::writeStageConvention(instance, /*ordinal=*/1);
        sealOrdinal(instance, /*ordinal=*/1);
    }
    catch (const common::interfaces::Status& error)
    {
        ISAACSIM_LOG_ERROR(g_kLogger, "Unable to author the stage convention on a new stage: {}", error.message);
        ovstage_destroy_instance(instance);
        return -1;
    }
    catch (...)
    {
        ISAACSIM_LOG_ERROR(g_kLogger, "Unable to author the stage convention on a new stage");
        ovstage_destroy_instance(instance);
        return -1;
    }
    return details::registerInstance(instance, /*nextOrdinal=*/2);
}

int64_t openStage(const std::string& usdPath)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.openStage");

    return populateNewStage(usdPath, true);
}

bool saveStage(int64_t stageId, const std::string& usdPath)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.saveStage");

    (void)stageId;
    (void)usdPath;
    throw std::logic_error("The ovstage library does not support saving a stage to persistent storage");
}

bool closeStage(int64_t stageId)
{
    std::vector<common::interfaces::Values::ArrayList> released;
    return closeStageReleasingArrays(stageId, released);
}

bool closeStageReleasingArrays(int64_t stageId, std::vector<common::interfaces::Values::ArrayList>& released)
{
    // Unregister and detach publications before the last native owner can destroy the stage.
    return static_cast<bool>(details::unregisterInstance(stageId, released));
}

bool isStageValid(int64_t stageId)
{
    return details::getInstance(stageId, false) != nullptr;
}

std::string exportStageToString(int64_t stageId, bool layerStackOnly)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.exportStageToString");

    (void)stageId;
    (void)layerStackOnly;
    throw std::logic_error("The ovstage library does not support serializing a stage to a string");
}

int64_t importStageFromString(const std::string& usdString)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.importStageFromString");

    return populateNewStage(usdString, false);
}

void registerBundledSchemas()
{
    details::ensurePopulationSchemasRegistered();
}

void registerPopulation(const std::string& name,
                        const ovstage_population_desc_t* descriptions,
                        size_t count,
                        std::shared_ptr<const void> owner)
{
    if (name.empty() || !descriptions || !count)
    {
        throw std::invalid_argument("A population registration needs a name and at least one description");
    }
    details::registerPopulation(
        { details::getPopulationKey(name), { descriptions, descriptions + count }, std::move(owner) });
}

bool unregisterPopulation(const std::string& name)
{
    return details::unregisterPopulation(details::getPopulationKey(name));
}

// Applied-schema sets edited natively, by prim path.
using EditedSchemas = std::vector<std::pair<std::string, std::vector<std::string>>>;

/**
 * @brief Make again, at a population's unsealed ordinal, the native edits that the population rewrote from USD.
 * @details Restores applied-schema sets edited natively, and removes again prims and attributes removed natively.
 */
static void restoreNativeEdits(ovstage_instance_t* instance,
                               const details::StagePopulation& state,
                               const EditedSchemas& editedSchemas,
                               ovstage_ordinal_t ordinal)
{
    if (editedSchemas.empty() && state.removedPrims.empty() && state.removedAttributes.empty())
    {
        return;
    }
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(instance);
    if (!dictionary)
    {
        throw std::runtime_error("The stage has no path dictionary");
    }
    for (const auto& [path, schemas] : editedSchemas)
    {
        writeSchemasToPath(instance, dictionary, path, schemas, ordinal);
    }
    // Reads see sealed data only, so whether population brought these back cannot be checked before the seal; remove
    // every recorded one.
    std::vector<std::pair<std::string, std::string>> changed;
    for (const auto& [path, attribute] : state.removedAttributes)
    {
        if (state.removedPrims.count(path))
        {
            continue;
        }
        const details::NativePathQuery query(instance, std::vector<std::string>{ path });
        const ovx_token_or_string_t argument{ OVX_INVALID_TOKEN, { attribute.c_str(), attribute.size() } };
        details::complete(instance, ovstage_delete_attributes(instance, query.handle(), &argument, 1, ordinal),
                          "Remove again an attribute removed before population");
        changed.emplace_back(path, attribute);
    }
    const std::vector<std::string> prims(state.removedPrims.begin(), state.removedPrims.end());
    if (!prims.empty())
    {
        const details::NativePathQuery query(instance, prims);
        details::complete(instance, ovstage_delete_attributes(instance, query.handle(), nullptr, 0, ordinal),
                          "Remove again prims removed before population");
    }
    if (const auto store = details::getArrayStore(instance); store && (!changed.empty() || !prims.empty()))
    {
        // World states must not keep layouts of what population brought back.
        details::noteLayoutChanges(*store, changed, prims);
    }
}

/** @brief A prim's applied schemas, as its two native schema columns hold them. */
struct AppliedSchemaNames
{
    /** @brief False if the native read failed; the lists are then empty and must not be written back. */
    bool read = false;
    /** @brief Applied schemas: the union of both columns. */
    std::vector<std::string> applied;
    /** @brief Names the `usd-schemas` column records itself, which is all that native-only readers see. */
    std::vector<std::string> recorded;
};

/**
 * @brief Read a prim's applied schemas from both native schema columns.
 * @param[in] instance Native stage instance.
 * @param[in] path Prim path.
 * @return The schemas; AppliedSchemaNames::read is false if any part of the native read, including its execution,
 * failed.
 */
static AppliedSchemaNames readAppliedSchemaNames(ovstage_instance_t* instance, const std::string& path)
{
    AppliedSchemaNames result;
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(instance);
    if (!dictionary)
    {
        return result;
    }
    const details::NativePathQuery query(instance, std::vector<std::string>{ path }, std::nothrow);
    std::array<ovx_token_t, 2> attributes{};
    if (!query.valid() ||
        isaacsim::common::ovstage::internAppliedSchemaAttributes(dictionary, attributes).status != OVX_API_SUCCESS)
    {
        return result;
    }
    ovstage_ordinal_range_t range{};
    range.end_ordinal = OVSTAGE_ORDINAL_MAX;
    range.has_start_ordinal = false;
    isaacsim::common::ovstage::ReadLease read(instance);
    try
    {
        // Reports a refused read and one that fails while it runs.
        details::complete(instance,
                          ovstage_read_attributes(instance, query.handle(), attributes.data(), attributes.size(), range,
                                                  read.getHandleSlot()),
                          "Read applied schemas", true);
    }
    catch (const common::interfaces::Status&)
    {
        return result;
    }
    // The query selects one prim, so every row is that prim's. mergeAppliedSchemaRead() merges every column into one
    // set, and the `usd-schemas` column is also kept apart here, so the groups are visited directly.
    isaacsim::common::ovstage::AppliedSchemaSet applied;
    isaacsim::common::ovstage::AppliedSchemaSet recorded;
    const auto status = isaacsim::common::ovstage::forEachAppliedSchemaGroup(
        instance, read,
        [&](const ovstage_read_group_t& group, const std::vector<ovx_primpath_t>&)
        {
            for (size_t column = 0; column < group.column_count; ++column)
            {
                // native column: applied schemas
                const auto view = isaacsim::common::ovstage::readColumnView(group, group.columns[column]);
                for (size_t row = 0; row < group.prims.count; ++row)
                {
                    applied.merge(view, row);
                    if (view.attribute == attributes[0])
                    {
                        recorded.merge(view, row);
                    }
                }
            }
        });
    if (status != OVSTAGE_OK)
    {
        return result;
    }
    const auto names = [&](const isaacsim::common::ovstage::AppliedSchemaSet& set, std::vector<std::string>& out)
    {
        for (const auto token : set.getTokens())
        {
            ovx_string_t name{};
            if (path_dictionary_get_strings_from_tokens(dictionary, &token, 1, &name).status != OVX_API_SUCCESS ||
                !name.ptr)
            {
                return false;
            }
            out.emplace_back(name.ptr, name.length);
        }
        return true;
    };
    result.read = names(applied, result.applied) && names(recorded, result.recorded);
    if (!result.read)
    {
        result.applied.clear();
        result.recorded.clear();
    }
    return result;
}

/**
 * @brief Read the applied-schema sets edited natively since the import, which a population rewrites from USD.
 * @details A set an earlier restore failed to write is taken from the record, since the stage may hold the set from
 * USD. A prim removed natively has no schema set to restore.
 * @throws std::runtime_error If a prim's existence or set cannot be read; nothing has been written yet, and the record
 *         is kept for a later application.
 */
static EditedSchemas readSchemaEdits(ovstage_instance_t* instance, int64_t stage, const details::StagePopulation& state)
{
    EditedSchemas edited;
    const auto unreadable = [&](const std::string& path, const std::string& reason)
    {
        return std::runtime_error("Unable to read the applied schemas of '" + path + "' on stage " +
                                  std::to_string(stage) + ", edited natively since its import" + reason +
                                  "; nothing was written, and a later application retries");
    };
    for (const auto& path : state.schemaEdits)
    {
        if (const auto pending = state.pendingSchemas.find(path); pending != state.pendingSchemas.end())
        {
            edited.emplace_back(path, pending->second);
            continue;
        }
        // Read before anything is written: a prim or set that cannot be read fails the application rather than being
        // dropped as a missing prim or restored empty.
        bool exists = false;
        try
        {
            exists = details::primExists(instance, path);
        }
        catch (const common::interfaces::Status& failure)
        {
            throw unreadable(path, ": " + failure.message);
        }
        if (!exists)
        {
            continue;
        }
        auto names = readAppliedSchemaNames(instance, path);
        if (!names.read)
        {
            throw unreadable(path, "");
        }
        edited.emplace_back(path, std::move(names.applied));
    }
    return edited;
}

/**
 * @brief Make native edits again at an unsealed ordinal, and record the outcome for the next application.
 * @details OVStage admits a later write at the same unsealed ordinal under its default (NONDECREASING) admission
 * policy, which Isaac does not change; the later write wins. A failed restore keeps the sets it was to write, so the
 * next application restores them and not what population left.
 * @return Why the restore failed; empty if it succeeded.
 */
static std::string restoreAndRecord(ovstage_instance_t* instance,
                                    int64_t stageId,
                                    const details::StagePopulation& state,
                                    const EditedSchemas& editedSchemas,
                                    ovstage_ordinal_t ordinal)
{
    std::string failure;
    try
    {
        restoreNativeEdits(instance, state, editedSchemas, ordinal);
    }
    catch (const std::exception& error)
    {
        failure = error.what();
    }
    catch (const common::interfaces::Status& status)
    {
        // details::complete() and the throwing NativePathQuery throw a bare Status.
        failure = status.message;
    }
    std::map<std::string, std::vector<std::string>> pending;
    if (!failure.empty())
    {
        pending.insert(editedSchemas.begin(), editedSchemas.end());
    }
    details::noteRestore(stageId, !failure.empty(), std::move(pending));
    return failure;
}

/** @brief Reserve the next write ordinal of an open stage. */
static ovstage_ordinal_t consumePopulationOrdinal(int64_t stageId)
{
    // Population updates may write values that change-range reads do not return.
    const ovstage_ordinal_t ordinal = details::consumeOrdinal(stageId, true);
    if (ordinal == 0)
    {
        throw std::invalid_argument("Stage " + std::to_string(stageId) + " is not open");
    }
    return ordinal;
}

/** @brief Make native edits again, at an ordinal of their own, after an earlier restore failed. */
static void retryNativeEdits(ovstage_instance_t* instance, int64_t stageId, const details::StagePopulation& state)
{
    const details::AuthoringScope authoring(stageId);
    const auto editedSchemas = readSchemaEdits(instance, stageId, state);
    const ovstage_ordinal_t ordinal = consumePopulationOrdinal(stageId);
    const auto failure = restoreAndRecord(instance, stageId, state, editedSchemas, ordinal);
    sealOrdinal(instance, ordinal);
    if (!failure.empty())
    {
        throw std::runtime_error(
            "The edits made to stage " + std::to_string(stageId) +
            " natively since its import could still not be made again after its population: " + failure);
    }
}

bool applyPopulation(int64_t stageId, const std::string& name, bool allowRepopulation)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.applyPopulation");

    // Serializes applications, so concurrent starts on one stage populate it once and record it once.
    static std::mutex s_applyMutex;
    std::lock_guard<std::mutex> lock(s_applyMutex);
    const details::AuthoringScope authoring(stageId);
    const auto state = details::getPopulationState(stageId);
    // Held so a concurrent closeStage() cannot destroy the instance while it populates.
    const auto instance = details::retainInstance(stageId);
    if (!state || !instance)
    {
        throw std::invalid_argument("Stage " + std::to_string(stageId) + " is not open");
    }
    if (!state->usdSource)
    {
        return false;
    }
    const auto key = details::getPopulationKey(name);
    if (std::find(state->applied.begin(), state->applied.end(), key) != state->applied.end())
    {
        // A caller that only checks for the data must not write; a starting simulation retries instead.
        if (state->restorePending && allowRepopulation)
        {
            retryNativeEdits(instance.get(), stageId, *state);
        }
        return false;
    }
    const auto population = details::findPopulation(key);
    if (!population)
    {
        throw std::invalid_argument("No OVStage population is registered under '" + name +
                                    "'; the physics engine of that name must register the data it reads before it "
                                    "can run on a stage imported from USD");
    }
    if (!allowRepopulation)
    {
        throw std::runtime_error("Stage " + std::to_string(stageId) + " was imported before '" + name +
                                 "' registered its OVStage population, so it holds none of that engine's data; load or "
                                 "register the engine before opening or finalizing the stage");
    }
    if (!state->applied.empty())
    {
        ISAACSIM_LOG_WARN(g_kLogger,
                          "Populating stage {} for '{}' after it was populated for other engines; columns they also "
                          "derive now follow '{}'",
                          stageId, key, key);
    }
    // Repopulation rewrites applied schemas from USD, so the edited sets are read before it.
    const auto editedSchemas = readSchemaEdits(instance.get(), stageId, *state);
    const ovstage_ordinal_t ordinal = consumePopulationOrdinal(stageId);
    const auto enqueued = details::repopulateStage(instance.get(), ordinal, *population);
    const bool populated =
        enqueued.status == OVSTAGE_OK &&
        ovstage_population_wait_op(instance.get(), enqueued.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr) == OVSTAGE_OK;
    // Native edits population undid are made again at the population's own ordinal, before it is sealed, so no reader
    // at a sealed ordinal sees what population brought back.
    if (!populated)
    {
        // Read the population failure first; it is what the caller needs, not a later restore or seal failure.
        const auto error = getPopulationError();
        // A failed operation may still have written at the ordinal, so restore what it may have undone, best effort,
        // before sealing it. A rejected enqueue wrote nothing.
        std::string restoreFailure;
        if (enqueued.status == OVSTAGE_OK)
        {
            restoreFailure = restoreAndRecord(instance.get(), stageId, *state, editedSchemas, ordinal);
            if (!restoreFailure.empty())
            {
                ISAACSIM_LOG_WARN(g_kLogger,
                                  "Unable to make native edits again on stage {} after its population for '{}' "
                                  "failed; the next population restores them: {}",
                                  stageId, key, restoreFailure);
                restoreFailure =
                    "; making native edits again also failed, and the next population retries it: " + restoreFailure;
            }
        }
        // Seal the ordinal even when population fails, so later publications are not held back.
        try
        {
            sealOrdinal(instance.get(), ordinal);
        }
        catch (const std::exception&)
        {
        }
        catch (const common::interfaces::Status&)
        {
        }
        throw std::runtime_error("Unable to populate stage " + std::to_string(stageId) + " for '" + name +
                                 "', which may be partly populated: " + error + restoreFailure);
    }
    const auto restoreFailure = restoreAndRecord(instance.get(), stageId, *state, editedSchemas, ordinal);
    sealOrdinal(instance.get(), ordinal);
    // The engine's data has landed; a failure to restore native edits must not make the next start repopulate, only
    // restore again.
    details::addAppliedPopulation(stageId, key);
    if (!restoreFailure.empty())
    {
        throw std::runtime_error("Stage " + std::to_string(stageId) + " was populated for '" + name +
                                 "', but the edits made to it natively since its import could not be made again; "
                                 "applying it again retries: " +
                                 restoreFailure);
    }
    return true;
}

common::interfaces::Result<void> ensureStagePopulation(int64_t stageId, const std::string& name)
{
    return details::toPopulationStatus([&] { applyPopulation(stageId, name); });
}

std::vector<std::string> getAppliedPopulations(int64_t stageId)
{
    const auto state = details::getPopulationState(stageId);
    return state ? state->applied : std::vector<std::string>();
}

void* getStagePtr(int64_t stageId)
{
    return details::getInstance(stageId, false);
}

std::shared_ptr<void> retainStage(int64_t stageId)
{
    return details::retainInstance(stageId);
}

void definePrim(int64_t stageId, const std::string& path, const std::string& typeName)
{
    const details::AuthoringScope authoring(stageId);
    if (!isValidPathString(path) || path[0] != '/')
    {
        throw isaacsim::common::exceptions::PrimPathStringError(path);
    }
    details::refuseReservedStageInputs({ path });

    ovstage_instance_t* instance = details::getInstance(stageId, false);
    if (!instance)
    {
        return;
    }

    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(instance);
    if (!dictionary)
    {
        return;
    }

    // Throw if prim already exists with a different type
    const std::optional<std::string> existing = readPrimType(instance, dictionary, path);
    if (existing.has_value() && *existing != typeName)
    {
        throw std::runtime_error("Prim at path (" + path + ") already exists with type '" + *existing + "'");
    }

    // Find the missing ancestors before anything is written: a failed read throws, rather than overwriting an existing
    // ancestor as if it were missing.
    std::vector<std::string> missingAncestors;
    for (size_t pos = 1; (pos = path.find('/', pos)) != std::string::npos; ++pos)
    {
        std::string ancestor = path.substr(0, pos);
        if (!readPrimType(instance, dictionary, ancestor).has_value())
        {
            missingAncestors.push_back(std::move(ancestor));
        }
    }

    const ovstage_ordinal_t ordinal = details::consumeOrdinal(stageId);
    if (ordinal == 0)
    {
        return;
    }

    // All ancestors and the target share the same ordinal; one floor advance seals them all.
    ovstage_write_floor_desc_t floorDescription{};
    floorDescription.ordinal = ordinal;
    floorDescription.scope = OVSTAGE_SCOPE_ALL;
    try
    {
        // Create the ancestor prims that don't already exist (with untyped sentinel).
        for (const auto& ancestor : missingAncestors)
        {
            writePrimTypeToPath(instance, dictionary, ancestor, std::string(details::g_kUntypedSentinel), ordinal);
        }

        // Write the target prim.
        const std::string effectiveTypeName = typeName.empty() ? std::string(details::g_kUntypedSentinel) : typeName;
        writePrimTypeToPath(instance, dictionary, path, effectiveTypeName, ordinal);
        // A typed prim records the ancestry of its type, which type queries match.
        if (!typeName.empty())
        {
            details::NativePathQuery target(instance, std::vector<std::string>{ path });
            writeAncestorTypes(instance, target.handle(), { details::getSchemaAncestors(typeName) }, ordinal);
        }
    }
    catch (...)
    {
        // Seal the ordinal even when a write fails, so later publications are not held back.
        details::waitAndRelease(instance, ovstage_advance_write_floor(instance, &floorDescription));
        throw;
    }

    // Seal the ordinal so all new prims are immediately visible to readers.
    details::waitAndRelease(instance, ovstage_advance_write_floor(instance, &floorDescription));
    // The prim and its ancestors exist again, so a later population must not remove them.
    std::vector<std::string> written{ path };
    for (size_t pos = 1; (pos = path.find('/', pos)) != std::string::npos; ++pos)
    {
        written.push_back(path.substr(0, pos));
    }
    details::noteWritten(stageId, written, {});
}

std::tuple<bool, std::string> movePrim(int64_t stageId, const std::string& targetPath, const std::string& destinationPath)
{
    (void)stageId;
    (void)targetPath;
    (void)destinationPath;
    throw std::logic_error("The ovstage library does not support authoring (move) prims");
}

bool removePrim(int64_t stageId, const std::string& path)
{
    const details::AuthoringScope authoring(stageId);
    details::refuseReservedStageInputs({ path });
    details::validatePrimAtPath(stageId, path, true);

    ovstage_instance_t* instance = details::getInstance(stageId, false);
    const ovstage_ordinal_t ordinal = details::consumeOrdinal(stageId);

    const details::NativePathQuery query(instance, std::vector<std::string>{ path }, std::nothrow);

    // Passing nullptr + count 0 tombstones the entire prim (all its attributes).
    const ovstage_enqueue_result_t deleteEnqueueResult =
        ovstage_delete_attributes(instance, query.handle(), nullptr, 0, ordinal);
    const bool ok = deleteEnqueueResult.status == OVSTAGE_OK;
    details::waitAndRelease(instance, deleteEnqueueResult);


    if (!ok)
    {
        return false;
    }
    // A later population rewrites the prim from USD, then removes it again.
    details::notePrimsRemoved(stageId, { path });
    // World states of the stage must not keep the removed prim's cached layouts or type facts.
    if (const auto store = details::getArrayStore(instance))
    {
        details::noteLayoutChanges(*store, {}, { path });
    }

    ovstage_write_floor_desc_t floorDescription{};
    floorDescription.ordinal = ordinal;
    floorDescription.scope = OVSTAGE_SCOPE_ALL;
    details::waitAndRelease(instance, ovstage_advance_write_floor(instance, &floorDescription));
    return true;
}

void traversePrim(int64_t stageId, const std::string& path, std::function<bool(const std::string&)> callback)
{
    if (!callback(path))
    {
        return;
    }
    for (const std::string& child : getChildren(stageId, path))
    {
        traversePrim(stageId, child, callback);
    }
}

std::tuple<float, float> getStageUnits(int64_t stageId)
{
    (void)stageId;
    throw std::logic_error("The ovstage library does not support authoring (get) stage units");
}

void setStageUnits(int64_t stageId, std::optional<float> metersPerUnit, std::optional<float> kilogramsPerUnit)
{
    (void)stageId;
    (void)metersPerUnit;
    (void)kilogramsPerUnit;
    throw std::logic_error("The ovstage library does not support authoring (set) stage units");
}

std::string getStageUpAxis(int64_t stageId)
{
    (void)stageId;
    throw std::logic_error("The ovstage library does not support authoring (get) stage up-axis");
}

void setStageUpAxis(int64_t stageId, const std::string& upAxis)
{
    (void)stageId;
    (void)upAxis;
    throw std::logic_error("The ovstage library does not support authoring (set) stage up-axis");
}

std::tuple<float, float, float> getStageTimeCode(int64_t stageId)
{
    (void)stageId;
    throw std::logic_error("The ovstage library does not support authoring (get) stage time code");
}

void setStageTimeCode(int64_t stageId,
                      std::optional<float> startTimeCode,
                      std::optional<float> endTimeCode,
                      std::optional<float> timeCodesPerSecond)
{
    (void)stageId;
    (void)startTimeCode;
    (void)endTimeCode;
    (void)timeCodesPerSecond;
    throw std::logic_error("The ovstage library does not support authoring (set) stage time code");
}

void addReferenceToStage(int64_t stageId, const std::string& path, const std::string& usdPath, const std::string& typeName)
{
    (void)stageId;
    (void)path;
    (void)usdPath;
    (void)typeName;
    throw std::logic_error("The ovstage library does not support authoring (add) references to stage");
}

std::string generateStageRepresentation(int64_t stageId, const std::string& mode)
{
    std::ostringstream oss;
    bool first = true;

    if (mode == "list")
    {
        traversePrim(stageId, "/",
                     [&](const std::string& path) -> bool
                     {
                         if (path == "/")
                         {
                             return true;
                         }
                         if (!first)
                         {
                             oss << "\n";
                         }
                         oss << path << " (" << getTypeName(stageId, path) << ")";
                         first = false;
                         return true;
                     });
    }
    else if (mode == "tree")
    {
        std::function<void(const std::string&, int)> generateTree;
        generateTree = [&](const std::string& path, int indent)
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
            const std::string name = (path == "/") ? "/" : path.substr(path.rfind('/') + 1);
            if (!first)
            {
                oss << "\n";
            }
            oss << prefix << name << " (" << getTypeName(stageId, path) << ")";
            first = false;
            for (const std::string& child : getChildren(stageId, path))
            {
                generateTree(child, indent + 1);
            }
        };
        generateTree("/", 0);
    }
    else
    {
        throw std::invalid_argument("Invalid mode: '" + mode + "'. Valid modes are: 'list', 'tree'");
    }

    return oss.str();
}

bool isValidPathString(const std::string& path)
{
    return details::isValidPathString(path);
}

bool isPrimValid(int64_t stageId, const std::string& path)
{
    auto instance = details::getInstance(stageId, true);
    if (!details::isValidPathString(path))
    {
        throw isaacsim::common::exceptions::PrimPathStringError(path);
    }
    return details::validatePrimAtPath(instance, path);
}

std::string getName(int64_t stageId, const std::string& path)
{
    details::validatePrimAtPath(stageId, path, true);
    if (path == "/")
    {
        return "";
    }
    const size_t pos = path.rfind('/');
    return path.substr(pos + 1);
}

std::string getTypeName(int64_t stageId, const std::string& path)
{
    auto instance = details::getInstance(stageId, true);
    details::validatePrimAtPath(instance, path, true);
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(instance);
    if (!dictionary)
    {
        return {};
    }
    try
    {
        return readPrimType(instance, dictionary, path).value_or("");
    }
    catch (const common::interfaces::StatusError&)
    {
        // A type that cannot be read is reported as no type, as before; only writers must not act on it.
        return {};
    }
}

std::string getParent(int64_t stageId, const std::string& path)
{
    details::validatePrimAtPath(stageId, path, true);
    if (path == "/")
    {
        return "";
    }
    const size_t pos = path.rfind('/');
    return (pos == 0) ? "/" : path.substr(0, pos);
}

std::vector<std::string> getChildren(int64_t stageId, const std::string& path)
{
    ovstage_instance_t* instance = details::getInstance(stageId, true);
    details::validatePrimAtPath(instance, path, true);

    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(instance);
    if (!dictionary)
    {
        return {};
    }

    if (path == "/")
    {
        const ovx_string_t prefixValue{ "/", 1 };
        ovstage_predicate_t pred{};
        pred.attribute = { OVX_INVALID_TOKEN,
                           ovx_string_t{ details::g_kPathAttribute.data(), details::g_kPathAttribute.size() } };
        pred.op = OVSTAGE_FILTER_OP_PREFIX;
        pred.values = &prefixValue;
        pred.value_count = 1;
        ovstage_filter_t filter{};
        filter.predicates = &pred;
        filter.count = 1;

        const ovx_string_t primTypeString{ details::g_kPrimTypeAttribute.data(), details::g_kPrimTypeAttribute.size() };
        ovx_token_t primTypeToken = OVX_INVALID_TOKEN;
        path_dictionary_create_tokens_from_strings(dictionary, &primTypeString, 1, &primTypeToken);

        isaacsim::common::ovstage::QueryLease filterQuery(instance);
        ovstage_enqueue_result_t enqueueResult =
            ovstage_query(instance, &filter, nullptr, 0, filterQuery.getHandleSlot());
        details::waitAndRelease(instance, enqueueResult);
        if (enqueueResult.status != OVSTAGE_OK || primTypeToken == OVX_INVALID_TOKEN)
        {
            return {};
        }

        ovstage_ordinal_range_t range{};
        range.end_ordinal = OVSTAGE_ORDINAL_MAX;
        range.has_start_ordinal = false;
        isaacsim::common::ovstage::ReadLease read(instance);
        enqueueResult =
            ovstage_read_attributes(instance, filterQuery.get(), &primTypeToken, 1, range, read.getHandleSlot());
        if (enqueueResult.status != OVSTAGE_OK)
        {
            return {};
        }
        details::waitAndRelease(instance, enqueueResult);

        std::vector<std::string> children;
        isaacsim::common::ovstage::ReadGroupLease nativeGroup;
        while (read.fetch(nativeGroup) == OVSTAGE_OK)
        {
            // native column: prim paths
            const auto column = isaacsim::common::ovstage::singleColumnView(nativeGroup.get());
            if (!column)
            {
                continue;
            }
            const auto& group = *column;
            if (!group.is_delete && group.prims.index_map == nullptr)
            {
                std::vector<ovx_primpath_t> primPaths(group.prims.count);
                size_t retrievedCount = 0;
                if (path_dictionary_get_paths_from_path_list(dictionary, group.prims.list, group.prims.offset,
                                                             group.prims.count, primPaths.data(), &retrievedCount)
                        .status == OVX_API_SUCCESS)
                {
                    for (size_t i = 0; i < retrievedCount; ++i)
                    {
                        std::string pathString = details::primPathToString(dictionary, primPaths[i]);
                        // Keep only depth-1 paths (no "/" after position 0).
                        if (!pathString.empty() && pathString.find('/', 1) == std::string::npos)
                        {
                            children.push_back(std::move(pathString));
                        }
                    }
                }
            }
        }
        return children;
    }

    const ovx_string_t pathString{ path.c_str(), path.size() };
    isaacsim::common::ovstage::PathListLease pathList(dictionary);
    if (path_dictionary_create_path_list_from_strings(dictionary, &pathString, 1, pathList.getHandleSlot()).status !=
        OVX_API_SUCCESS)
    {
        *pathList.getHandleSlot() = OVX_INVALID_PRIMPATH_LIST;
        return {};
    }

    // Releases the hierarchy result and request, before the path list they borrow, also when copying throws.
    struct Hierarchy
    {
        ovstage_instance_t* instance;
        ovstage_hierarchy_handle_t handle = OVSTAGE_INVALID_HIERARCHY_HANDLE;
        ovstage_hierarchy_result_t result{};
        bool fetched = false;

        ~Hierarchy()
        {
            if (fetched)
            {
                ovstage_release_hierarchy_result(instance, &result);
            }
            if (handle != OVSTAGE_INVALID_HIERARCHY_HANDLE)
            {
                details::waitAndRelease(instance, ovstage_release_hierarchy(instance, handle));
            }
        }
    } hierarchy{ instance };
    const ovstage_enqueue_result_t enqueueResult = ovstage_get_hierarchy(
        instance, pathList.get(), OVSTAGE_ORDINAL_MAX, OVSTAGE_HIERARCHY_CHILDREN, &hierarchy.handle);
    details::waitAndRelease(instance, enqueueResult);
    if (enqueueResult.status != OVSTAGE_OK)
    {
        hierarchy.handle = OVSTAGE_INVALID_HIERARCHY_HANDLE;
        return {};
    }
    hierarchy.fetched = ovstage_fetch_hierarchy_result(instance, hierarchy.handle, &hierarchy.result) == OVSTAGE_OK;
    const auto& result = hierarchy.result;
    std::vector<std::string> children;
    if (hierarchy.fetched && result.input_count >= 1 && result.items && result.items[0].status == OVSTAGE_OK &&
        result.paths)
    {
        const size_t pathCount = result.items[0].path_count;
        children.reserve(pathCount);
        for (size_t i = 0; i < pathCount; ++i)
        {
            const ovx_string_t& p = result.paths[result.items[0].path_offset + i].string;
            children.emplace_back(p.ptr ? std::string(p.ptr, p.length) : std::string{});
        }
    }
    return children;
}

bool isA(int64_t stageId, const std::string& path, const std::string& schemaType)
{
    const auto typeName = getTypeName(stageId, path);
    return isAWithKnownType(stageId, path, typeName, schemaType);
}

bool hasApi(int64_t stageId,
            const std::string& path,
            const std::string& schemaType,
            const std::optional<std::string>& instanceName)
{
    details::validatePrimAtPath(stageId, path, true);
    const std::string schemaId = instanceName ? schemaType + ":" + *instanceName : schemaType;
    const std::vector<std::string> current = getAppliedSchemas(stageId, path);
    return std::find(current.begin(), current.end(), schemaId) != current.end();
}

// Write a prim's edited schema set at its reserved ordinal and seal the ordinal. A failed write is sealed too, so the
// write floor does not stall below the reserved ordinal, and is then rethrown.
static void commitSchemaEdit(int64_t stageId,
                             ovstage_instance_t* instance,
                             const std::string& path,
                             const std::vector<std::string>& schemas,
                             ovstage_ordinal_t ordinal)
{
    ovstage_write_floor_desc_t floorDescription{};
    floorDescription.ordinal = ordinal;
    floorDescription.scope = OVSTAGE_SCOPE_ALL;
    try
    {
        writeSchemasToPath(instance, ovstage_get_path_dictionary(instance), path, schemas, ordinal);
    }
    catch (...)
    {
        details::waitAndRelease(instance, ovstage_advance_write_floor(instance, &floorDescription));
        throw;
    }
    details::noteSchemaEdits(stageId, { path });
    details::waitAndRelease(instance, ovstage_advance_write_floor(instance, &floorDescription));
}

bool applyApi(int64_t stageId,
              const std::string& path,
              const std::string& schemaType,
              const std::optional<std::string>& instanceName)
{
    const details::AuthoringScope authoring(stageId);
    details::refuseReservedStageInputs({ path });
    ovstage_instance_t* instance = details::getInstance(stageId, true);
    details::validatePrimAtPath(instance, path, true);

    const std::string schemaId = instanceName ? schemaType + ":" + *instanceName : schemaType;
    auto names = readAppliedSchemaNames(instance, path);
    // An unread set is not rewritten, which would drop the prim's other schemas.
    if (!names.read)
    {
        return false;
    }
    // Readers outside this library, such as sensor providers, see only the `usd-schemas` column, so a name imported
    // into `usd-metadata:apiSchemas` alone is written there too.
    if (std::find(names.recorded.begin(), names.recorded.end(), schemaId) != names.recorded.end())
    {
        return true;
    }
    auto& current = names.applied;
    if (std::find(current.begin(), current.end(), schemaId) == current.end())
    {
        current.push_back(schemaId);
    }

    const ovstage_ordinal_t ordinal = details::consumeOrdinal(stageId);
    if (ordinal == 0)
    {
        return false;
    }

    commitSchemaEdit(stageId, instance, path, current, ordinal);
    return true;
}

bool removeApi(int64_t stageId,
               const std::string& path,
               const std::string& schemaType,
               const std::optional<std::string>& instanceName)
{
    const details::AuthoringScope authoring(stageId);
    details::refuseReservedStageInputs({ path });
    ovstage_instance_t* instance = details::getInstance(stageId, true);
    details::validatePrimAtPath(instance, path, true);

    const std::string schemaId = instanceName ? schemaType + ":" + *instanceName : schemaType;
    auto names = readAppliedSchemaNames(instance, path);
    auto& current = names.applied;
    // An unread set is empty, so it never holds the schema and is never rewritten.
    const auto it = std::find(current.begin(), current.end(), schemaId);
    if (it == current.end())
    {
        return false;
    }
    current.erase(it);

    const ovstage_ordinal_t ordinal = details::consumeOrdinal(stageId);
    if (ordinal == 0)
    {
        return false;
    }

    commitSchemaEdit(stageId, instance, path, current, ordinal);
    return true;
}

std::vector<std::string> getAppliedSchemas(int64_t stageId, const std::string& path)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.getAppliedSchemas");

    ovstage_instance_t* instance = details::getInstance(stageId, true);
    details::validatePrimAtPath(instance, path, true);

    return readAppliedSchemaNames(instance, path).applied;
}

std::unordered_map<std::string, std::vector<std::string>> getVariants(int64_t stageId,
                                                                      const std::string& path,
                                                                      bool selection)
{
    (void)stageId;
    (void)path;
    (void)selection;
    throw std::logic_error("The ovstage library does not support authoring (get) variants");
}

void setVariants(int64_t stageId,
                 const std::string& path,
                 const std::unordered_map<std::string, std::vector<std::string>>& variants)
{
    (void)stageId;
    (void)path;
    (void)variants;
    throw std::logic_error("The ovstage library does not support authoring (set) variants");
}

bool createPrimAttribute(int64_t stageId,
                         const std::string& path,
                         const std::string& attributeName,
                         const std::string& typeName)
{
    const details::AuthoringScope authoring(stageId);
    details::refuseReservedStageInputs({ path }, attributeName);
    details::validatePrimAtPath(stageId, path, true);
    const auto desc = details::findValueType(typeName);
    if (!desc)
    {
        throw std::invalid_argument("Unknown USD type name: '" + typeName + "'");
    }
    // Native byte strings are byte arrays whether they hold a string or a string array.
    const bool nativeArray = desc->array || desc->semantic == OVSTAGE_SEMANTIC_STRING;

    ovstage_instance_t* instance = details::getInstance(stageId, false);

    const AttributeTypeInformation existing = readAttributeTypeInformation(instance, path, attributeName);
    if (existing.found)
    {
        // USD booleans can use kDLBool or byte unsigned integers.
        const auto existingCode = existing.dtype.code == kDLBool ? static_cast<uint8_t>(kDLUInt) : existing.dtype.code;
        const auto expectedCode = desc->dtype.code == kDLBool ? static_cast<uint8_t>(kDLUInt) : desc->dtype.code;
        if (existingCode != expectedCode || existing.dtype.bits != desc->dtype.bits ||
            existing.dtype.lanes != desc->dtype.lanes || existing.isArray != nativeArray)
        {
            throw std::invalid_argument("Attribute '" + attributeName +
                                        "' already exists with a different type on prim '" + path + "'");
        }
        return true;
    }

    const ovstage_ordinal_t ordinal = details::consumeOrdinal(stageId);
    if (ordinal == 0)
    {
        return false;
    }

    if (details::hasTypeRecord(attributeName))
    {
        // Declare the type only: the attribute has no value until its first write.
        ovstage_write_floor_desc_t floorDescription{};
        floorDescription.ordinal = ordinal;
        floorDescription.scope = OVSTAGE_SCOPE_ALL;
        try
        {
            details::NativePathQuery query(instance, std::vector<std::string>{ path });
            details::writeTypeRecords(
                instance, query.handle(), 1, attributeName, *details::apiTypeName(typeName), ordinal);
        }
        catch (...)
        {
            // Seal the ordinal even when the write fails, so later publications are not held back.
            details::waitAndRelease(instance, ovstage_advance_write_floor(instance, &floorDescription));
            throw;
        }
        if (const auto store = details::getArrayStore(instance))
        {
            details::noteLayoutChanges(*store, { { path, attributeName } }, {});
        }
        details::complete(instance, ovstage_advance_write_floor(instance, &floorDescription), "Seal attribute type");
        return true;
    }

    // Attributes without a type record are created with a zero value of their type.
    const details::NativePathQuery query(instance, std::vector<std::string>{ path }, std::nothrow);
    if (!query.valid())
    {
        return false;
    }

    // Write a zero-initialized element to create the column with the correct dtype/semantic.
    const size_t elementByteCount = static_cast<size_t>(desc->dtype.bits / 8) * desc->dtype.lanes;
    std::vector<std::byte> zeroData(elementByteCount, std::byte{ 0 });
    int64_t oneShape = 1;
    int64_t zeroShape = 0;

    DLTensor tensor{};
    tensor.device = { kDLCPU, 0 };
    tensor.ndim = 1;
    tensor.dtype = desc->dtype;
    if (!nativeArray)
    {
        tensor.data = zeroData.data();
        tensor.shape = &oneShape;
    }
    else
    {
        tensor.data = nullptr;
        tensor.shape = &zeroShape;
    }

    ovstage_write_data_t write{};
    write.tensors = &tensor;
    write.tensor_count = 1;
    write.semantic = desc->semantic;
    write.is_array = nativeArray;

    const ovx_token_or_string_t attributeArgument{ OVX_INVALID_TOKEN, { attributeName.c_str(), attributeName.size() } };
    const ovstage_enqueue_result_t writeEnqueueResult =
        ovstage_write_attribute(instance, query.handle(), attributeArgument, ordinal, write, OVSTAGE_PRIM_MODE_UPSERT);
    const bool ok = writeEnqueueResult.status == OVSTAGE_OK;
    details::waitAndRelease(instance, writeEnqueueResult);
    if (ok)
    {
        details::noteWritten(stageId, { path }, attributeName);
        if (isAppliedSchemaAttribute(attributeName))
        {
            details::noteSchemaEdits(stageId, { path });
        }
    }


    ovstage_write_floor_desc_t floorDescription{};
    floorDescription.ordinal = ordinal;
    floorDescription.scope = OVSTAGE_SCOPE_ALL;
    details::waitAndRelease(instance, ovstage_advance_write_floor(instance, &floorDescription));
    return ok;
}

bool removePrimAttribute(int64_t stageId, const std::string& path, const std::string& attributeName)
{
    const details::AuthoringScope authoring(stageId);
    details::refuseReservedStageInputs({ path }, attributeName);
    details::validatePrimAtPath(stageId, path, true);

    ovstage_instance_t* instance = details::getInstance(stageId, false);

    // An attribute exists with a value, or with only a type record; both are removed.
    std::vector<std::string> removed;
    {
        details::NativePathQuery existing(instance, std::vector<std::string>{ path });
        if (readValueTypeInformation(instance, existing.handle(), attributeName).found)
        {
            removed.push_back(attributeName);
        }
        if (details::readDeclaredType(instance, existing.handle(), attributeName))
        {
            removed.push_back(details::typeRecordName(attributeName));
        }
        // Applied schemas are the union of both schema columns, so removing them removes the authored names too.
        const std::string authored(isaacsim::common::ovstage::g_kAppliedSchemaAttributes[1]);
        if (attributeName == details::g_kSchemasAttribute &&
            readValueTypeInformation(instance, existing.handle(), authored).found)
        {
            removed.push_back(authored);
        }
    }
    if (removed.empty())
    {
        throw isaacsim::common::exceptions::AttributeNameError(attributeName);
    }

    const ovstage_ordinal_t ordinal = details::consumeOrdinal(stageId);
    if (ordinal == 0)
    {
        return false;
    }

    const details::NativePathQuery query(instance, std::vector<std::string>{ path }, std::nothrow);
    if (!query.valid())
    {
        return false;
    }

    if (attributeName == details::g_kPrimTypeAttribute)
    {
        writeAncestorTypes(instance, query.handle(), { {} }, ordinal);
    }
    std::vector<ovx_token_or_string_t> attributeArguments;
    std::vector<std::pair<std::string, std::string>> changed;
    for (const auto& name : removed)
    {
        attributeArguments.push_back({ OVX_INVALID_TOKEN, { name.c_str(), name.size() } });
        changed.emplace_back(path, name);
    }
    // A declared type is a layout too, which world states may have cached under the attribute's name.
    changed.emplace_back(path, attributeName);
    const ovstage_enqueue_result_t deleteEnqueueResult = ovstage_delete_attributes(
        instance, query.handle(), attributeArguments.data(), static_cast<uint32_t>(attributeArguments.size()), ordinal);
    const bool ok = deleteEnqueueResult.status == OVSTAGE_OK;
    details::waitAndRelease(instance, deleteEnqueueResult);
    if (const auto store = ok ? details::getArrayStore(instance) : nullptr)
    {
        // World states of the stage must not keep the removed attribute's cached layout or type facts.
        details::noteLayoutChanges(*store, changed, {});
    }
    if (ok)
    {
        // A later population rewrites what it selects from USD; it restores applied schemas edited natively, and
        // removes other attributes again.
        if (isAppliedSchemaAttribute(attributeName))
        {
            details::noteSchemaEdits(stageId, { path });
        }
        else
        {
            details::noteAttributeRemoved(stageId, path, attributeName);
        }
    }


    ovstage_write_floor_desc_t floorDescription{};
    floorDescription.ordinal = ordinal;
    floorDescription.scope = OVSTAGE_SCOPE_ALL;
    details::waitAndRelease(instance, ovstage_advance_write_floor(instance, &floorDescription));
    return ok;
}

std::vector<std::string> getPrimAttributeConnections(int64_t stageId,
                                                     const std::string& path,
                                                     const std::string& attributeName)
{
    (void)stageId;
    (void)path;
    (void)attributeName;
    throw std::logic_error("The ovstage library does not support authoring (get) attribute connections");
}

bool setPrimAttributeConnections(int64_t stageId,
                                 const std::string& path,
                                 const std::string& attributeName,
                                 const std::vector<std::string>& sources)
{
    (void)stageId;
    (void)path;
    (void)attributeName;
    (void)sources;
    throw std::logic_error("The ovstage library does not support authoring (set) attribute connections");
}

std::vector<std::string> getPrimRelationshipTargets(int64_t stageId,
                                                    const std::string& path,
                                                    const std::string& relationshipName)
{
    details::validatePrimAtPath(stageId, path, true);
    auto* instance = details::getInstance(stageId, true);
    auto* dictionary = ovstage_get_path_dictionary(instance);
    const auto information = readAttributeTypeInformation(instance, path, relationshipName);
    if (!information.found || information.semantic != OVSTAGE_SEMANTIC_RELATIONSHIP_PATH_ID)
    {
        return {};
    }
    details::NativePathQuery query(instance, std::vector<std::string>{ path });
    const auto token = details::internToken(instance, relationshipName);
    details::RetainedRead read(instance);
    ovstage_ordinal_range_t range{};
    range.end_ordinal = OVSTAGE_ORDINAL_MAX;
    details::complete(instance, ovstage_read_attributes(instance, query.handle(), &token, 1, range, read.getHandleSlot()),
                      "Read relationship targets", true);
    // native column: relationship targets
    while (const auto* group = read.next())
    {
        if (!group->is_delete && group->prims.count > 0)
        {
            return std::get<std::vector<std::string>>(
                details::decodeTextRow(dictionary, details::valueRow(*group, 0), group->semantic, true, path));
        }
    }
    return {};
}

bool setPrimRelationshipTargets(int64_t stageId,
                                const std::string& path,
                                const std::string& relationshipName,
                                const std::vector<std::string>& targets)
{
    const details::AuthoringScope authoring(stageId);
    details::refuseReservedStageInputs({ path }, relationshipName);
    details::validatePrimAtPath(stageId, path, true);
    auto* instance = details::getInstance(stageId, true);
    auto* dictionary = ovstage_get_path_dictionary(instance);
    const auto information = readAttributeTypeInformation(instance, path, relationshipName);
    if (information.found && information.semantic != OVSTAGE_SEMANTIC_RELATIONSHIP_PATH_ID)
    {
        throw std::invalid_argument("Property is an attribute: '" + relationshipName + "'");
    }
    auto rows = details::TextWriteRows::create(
        dictionary, common::interfaces::Values(common::interfaces::Values::NestedStringList{ targets }), { 0 },
        OVSTAGE_SEMANTIC_RELATIONSHIP_PATH_ID, true);
    if (!rows)
    {
        throw std::move(rows.getError());
    }
    details::NativePathQuery query(instance, std::vector<std::string>{ path });
    const auto ordinal = details::consumeOrdinal(stageId);
    const ovx_token_or_string_t name{ OVX_INVALID_TOKEN, { relationshipName.c_str(), relationshipName.size() } };
    details::complete(instance,
                      ovstage_write_attribute(
                          instance, query.handle(), name, ordinal, rows.getValue()->data(), OVSTAGE_PRIM_MODE_UPSERT),
                      "Write relationship targets");
    details::noteWritten(stageId, { path }, relationshipName);
    ovstage_write_floor_desc_t floor{};
    floor.ordinal = ordinal;
    floor.scope = OVSTAGE_SCOPE_ALL;
    details::complete(instance, ovstage_advance_write_floor(instance, &floor), "Seal relationship targets");
    return true;
}

// Population stores each requested property metadata field under the property's "usd-metadata" namespace, and the
// rendering domain keeps primvar interpolation in a "<primvar>:interpolation" companion, which renderers read.
static std::vector<std::string> getMetadataAttributeNames(const std::string& propertyName, const std::string& key)
{
    std::vector<std::string> names;
    if (key == "interpolation")
    {
        names.push_back(propertyName + ":" + key);
    }
    names.push_back(propertyName + ":usd-metadata:" + key);
    return names;
}

static bool isStringSemantic(ovstage_attribute_semantic_t semantic)
{
    return semantic == OVSTAGE_SEMANTIC_STRING || semantic == OVSTAGE_SEMANTIC_TOKEN_ID;
}

// Byte strings are stored as arrays of characters, so only token arrays hold one list of strings per prim.
static bool isTextArray(const AttributeTypeInformation& information)
{
    return information.semantic == OVSTAGE_SEMANTIC_TOKEN_ID && information.isArray;
}

/**
 * @brief Storage of a numeric metadata field: its element type, whether it holds an array per prim, and its USD value
 * type name.
 */
struct NumericLayout
{
    array::Dtype dtype;
    bool isArray;
    std::string typeName;
};

// Numeric element types of metadata fields. Integers are stored as USD "int" or "uint", whatever their width in the
// given values, so that a field keeps one type across callers.
static const std::vector<std::tuple<array::Dtype, array::Dtype, std::string>>& getNumericTypes()
{
    static const std::vector<std::tuple<array::Dtype, array::Dtype, std::string>> s_kNumericTypes{
        { array::Dtype::Bool(), array::Dtype::Bool(), "bool" },
        { array::Dtype::UInt8(), array::Dtype::UInt8(), "uchar" },
        { array::Dtype::Int32(), array::Dtype::Int32(), "int" },
        { array::Dtype::Int64(), array::Dtype::Int32(), "int" },
        { array::Dtype::UInt32(), array::Dtype::UInt32(), "uint" },
        { array::Dtype::UInt64(), array::Dtype::UInt32(), "uint" },
        { array::Dtype::Float32(), array::Dtype::Float32(), "float" },
        { array::Dtype::Float64(), array::Dtype::Float64(), "double" },
    };
    return s_kNumericTypes;
}

// Whether numeric values hold an array per prim: rows of elements, or the (prims, K, 1) arrays metadata reads as.
static bool isNumericArrayRows(const array::Array& values)
{
    return values.ndim() == 2 || (values.ndim() == 3 && values.shape()[2] == 1);
}

// Layout of a new numeric field: one scalar per prim, or one array per prim, of the values' element type.
static NumericLayout getNewNumericLayout(const array::Array& values)
{
    const auto& types = getNumericTypes();
    const auto match = std::find_if(
        types.begin(), types.end(), [&values](const auto& entry) { return std::get<0>(entry) == values.dtype(); });
    if (match == types.end())
    {
        throw std::invalid_argument("Numeric metadata of this element type is not supported");
    }
    // A row per prim is an array, even of one element, as the caller gave it.
    const bool isArray = isNumericArrayRows(values);
    return { std::get<1>(*match), isArray, std::get<2>(*match) + (isArray ? "[]" : "") };
}

// Layout of a stored numeric field, whose element type and arrayness writes must keep, and the type with which prims
// that lack the field declare it.
static NumericLayout getStoredNumericLayout(const AttributeTypeInformation& information, const std::string& name)
{
    if (information.dtype.lanes != 1)
    {
        throw std::invalid_argument("Metadata attribute '" + name + "' holds vectors, which metadata does not support");
    }
    // Native storage may report bool elements with the DLPack bool code; they are stored as bytes.
    DLDataType dtype = information.dtype;
    if (dtype.code == kDLBool)
    {
        dtype.code = kDLUInt;
    }
    const auto type =
        information.declared.value_or(details::ValueType{ information.dtype, information.semantic, information.isArray });
    return { dlTypeToDtype(dtype), information.isArray, details::usdValueTypeName(type).value_or("") };
}

// Converts numeric values to a layout: one row per prim, of the layout's element type.
static array::Array toNumericRows(const array::Array& values, const NumericLayout& layout, size_t pathCount)
{
    const auto count = static_cast<int64_t>(pathCount);
    if (layout.isArray)
    {
        if (!isNumericArrayRows(values))
        {
            throw std::invalid_argument("Array metadata needs one array of values per prim");
        }
        return values.toDtype(layout.dtype).reshape(array::Shape{ count, static_cast<int64_t>(values.size()) / count });
    }
    if (values.size() != pathCount || values.ndim() > 2)
    {
        throw std::invalid_argument("Scalar metadata needs one value per prim");
    }
    return values.toDtype(layout.dtype).reshape(array::Shape(std::vector<int64_t>{ count }));
}

// Checks that every prim exists and has the property, before metadata is read or written. One read of the batch
// covers the common case; a shortfall, or repeated paths, falls back to one check per path to name the failure.
static void requireProperties(int64_t stageId,
                              ovstage_instance_t* instance,
                              const std::vector<std::string>& paths,
                              const std::string& propertyName)
{
    {
        details::NativePathQuery query(instance, paths);
        const auto token = details::internToken(instance, propertyName);
        ovstage_ordinal_range_t range{};
        range.end_ordinal = OVSTAGE_ORDINAL_MAX;
        details::RetainedRead read(instance);
        details::complete(instance,
                          ovstage_read_attributes(instance, query.handle(), &token, 1, range, read.getHandleSlot()),
                          "Read property", true);
        size_t found = 0;
        // native column: property presence for metadata
        while (const auto* group = read.next())
        {
            found += group->is_delete ? 0 : group->prims.count;
        }
        if (found == paths.size())
        {
            return;
        }
    }
    for (const auto& path : paths)
    {
        details::validatePrimAtPath(stageId, path, true);
        details::NativePathQuery query(instance, std::vector<std::string>{ path });
        if (!readAttributeTypeInformation(instance, query.handle(), propertyName).found)
        {
            throw isaacsim::common::exceptions::AttributeNameError(propertyName);
        }
    }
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
    auto* instance = details::getInstance(stageId, true);
    requireProperties(stageId, instance, paths, propertyName);
    details::NativePathQuery query(instance, paths);
    for (const auto& name : getMetadataAttributeNames(propertyName, key))
    {
        if (readAttributeTypeInformation(instance, query.handle(), name).found)
        {
            // If only some prims store the field, the read is empty, as for any attribute that a prim lacks.
            try
            {
                return getPrimAttributeValues(stageId, paths, name);
            }
            catch (const common::interfaces::StatusError& error)
            {
                if (!common::interfaces::details::isIncompatibleRows(error.getStatus()))
                {
                    throw;
                }
                // Name the field as the caller does, not the attribute that stores it.
                auto status = error.getStatus();
                status.message = "The values of metadata '" + key + "' of '" + propertyName +
                                 "' differ in length, so they cannot be read as one array";
                status.details["attribute"] = propertyName;
                throw common::interfaces::StatusError(std::move(status));
            }
        }
    }
    // Without a stored field there is no type to read; OVStage keeps no metadata schema.
    return std::vector<std::string>(paths.size());
}

bool setPrimPropertyMetadata(int64_t stageId,
                             const std::vector<std::string>& paths,
                             const std::string& propertyName,
                             const std::string& key,
                             const AttributeValues& values)
{
    const details::AuthoringScope authoring(stageId);
    details::refuseReservedStageInputs(paths, propertyName);
    const auto* numeric = std::get_if<array::Array>(&values);
    const auto* strings = std::get_if<std::vector<std::string>>(&values);
    const auto* stringLists = std::get_if<std::vector<std::vector<std::string>>>(&values);
    const size_t count = numeric ? (numeric->ndim() ? static_cast<size_t>(numeric->shape()[0]) : 1) :
                                   (strings ? strings->size() : stringLists->size());
    if (count != paths.size())
    {
        throw std::invalid_argument("Metadata values count (" + std::to_string(count) +
                                    ") does not match paths count (" + std::to_string(paths.size()) + ")");
    }
    if (numeric && key == "interpolation")
    {
        throw std::invalid_argument("Interpolation metadata must be a string");
    }
    if (paths.empty())
    {
        return true;
    }
    auto* instance = details::getInstance(stageId, true);
    auto* dictionary = ovstage_get_path_dictionary(instance);
    // Validate every prim, property, storage type and value before writing, so that a rejected batch leaves the stage
    // untouched.
    requireProperties(stageId, instance, paths, propertyName);
    details::NativePathQuery query(instance, paths);
    const auto names = getMetadataAttributeNames(propertyName, key);
    // A field that none of the prims stores takes its type from the other prims of the stage, so that it never holds
    // values of different types, such as scalars and arrays, on different prims; only a field new to the stage takes
    // the type of the values.
    std::vector<AttributeTypeInformation> stored;
    std::vector<bool> storedOnPrims;
    for (const auto& name : names)
    {
        auto information = readAttributeTypeInformation(instance, query.handle(), name);
        storedOnPrims.push_back(information.found);
        if (!information.found)
        {
            const details::NativePathQuery holders(instance, common::interfaces::Query().has(name));
            information = readAttributeTypeInformation(instance, holders.handle(), name);
        }
        const bool sameKind =
            numeric ? !isStringSemantic(information.semantic) :
                      (isStringSemantic(information.semantic) && isTextArray(information) == (stringLists != nullptr));
        if (information.found && !sameKind)
        {
            throw std::invalid_argument("Metadata attribute '" + name + "' cannot store the given values");
        }
        stored.push_back(information);
    }
    if (numeric)
    {
        // Numeric fields are never interpolation, so they have a single storage attribute.
        const std::string& name = names.front();
        const NumericLayout layout =
            stored.front().found ? getStoredNumericLayout(stored.front(), name) : getNewNumericLayout(*numeric);
        const array::Array rows = toNumericRows(*numeric, layout, paths.size());
        if (!storedOnPrims.front())
        {
            for (const auto& path : paths)
            {
                createPrimAttribute(stageId, path, name, layout.typeName);
            }
        }
        const auto written = setPrimAttributeValues(stageId, paths, name, rows);
        return std::find(written.begin(), written.end(), false) == written.end();
    }
    // New text fields are stored as tokens, or token arrays.
    const common::interfaces::Values text =
        strings ? common::interfaces::Values(*strings) : common::interfaces::Values(*stringLists);
    std::vector<uint32_t> indices(paths.size());
    std::iota(indices.begin(), indices.end(), 0U);
    std::vector<std::unique_ptr<details::TextWriteRows>> rows;
    for (const auto& information : stored)
    {
        auto prepared = details::TextWriteRows::create(
            dictionary, text, indices, information.found ? information.semantic : OVSTAGE_SEMANTIC_TOKEN_ID,
            stringLists != nullptr);
        if (!prepared)
        {
            throw std::move(prepared.getError());
        }
        rows.push_back(std::move(prepared.getValue()));
    }
    const auto ordinal = details::consumeOrdinal(stageId);
    if (ordinal == 0)
    {
        return false;
    }
    ovstage_write_floor_desc_t floor{};
    floor.ordinal = ordinal;
    floor.scope = OVSTAGE_SCOPE_ALL;
    try
    {
        for (size_t i = 0; i < names.size(); ++i)
        {
            const ovx_token_or_string_t attribute{ OVX_INVALID_TOKEN, { names[i].c_str(), names[i].size() } };
            details::complete(instance,
                              ovstage_write_attribute(instance, query.handle(), attribute, ordinal, rows[i]->data(),
                                                      OVSTAGE_PRIM_MODE_UPSERT),
                              "Write property metadata");
        }
        for (const auto& name : names)
        {
            details::noteWritten(stageId, paths, name);
        }
    }
    catch (...)
    {
        // Seal the ordinal even when a write fails, so later publications are not held back.
        details::waitAndRelease(instance, ovstage_advance_write_floor(instance, &floor));
        throw;
    }
    details::complete(instance, ovstage_advance_write_floor(instance, &floor), "Seal property metadata");
    return true;
}

/** @brief Name the type of an attribute; presented, a declared string's dictionary ids are named as the text they hold.
 */
static std::string attributeTypeName(int64_t stageId,
                                     const std::string& path,
                                     const std::string& attributeName,
                                     bool presented)
{
    details::validatePrimAtPath(stageId, path, true);
    const AttributeTypeInformation information =
        readAttributeTypeInformation(details::getInstance(stageId, true), path, attributeName);
    if (!information.found)
    {
        throw isaacsim::common::exceptions::AttributeNameError(attributeName);
    }
    if (information.declared)
    {
        // A declared type keeps its name, including a string array, which a stored byte string cannot tell.
        const auto& declared = *information.declared;
        const auto name = details::usdValueTypeName(declared).value_or("");
        return declared.array && declared.semantic == OVSTAGE_SEMANTIC_STRING ? name + "[]" : name;
    }
    // ovstage keeps no type names, so the name is inferred from the stored layout. A byte string reads as `string`
    // whether it holds a string or a string array, and population stores `string` values in the `uint64` layout;
    // layouts without a known type have no name. A pinned extent is named as the `float3[]` its values read as.
    const bool stringIds = presented && information.semantic == OVSTAGE_SEMANTIC_NONE &&
                           information.dtype.code == kDLUInt && information.dtype.bits == 64 &&
                           information.dtype.lanes == 1 && details::declaredString(attributeName) == information.isArray;
    const details::ValueType stored{ information.dtype, information.semantic, information.isArray, stringIds };
    return details::usdValueTypeName(details::isPinnedExtent(attributeName, stored) ? details::pinnedExtentType() : stored)
        .value_or("");
}

std::string getPrimAttributeTypeName(int64_t stageId, const std::string& path, const std::string& attributeName)
{
    return attributeTypeName(stageId, path, attributeName, true);
}

std::string getStoredPrimAttributeTypeName(int64_t stageId, const std::string& path, const std::string& attributeName)
{
    return attributeTypeName(stageId, path, attributeName, false);
}

// The namespace in which population and setPrimPropertyMetadata() store a property's metadata field `<key>`, as
// `<property>:usd-metadata:<key>`.
constexpr std::string_view g_kPropertyMetadataNamespace = ":usd-metadata:";

// Whether a listed value is OVStage's storage of something other than an attribute: a relationship; a property
// metadata field; the type record that createPrimAttribute() writes, a single token named `<attribute>-type`; or the
// `<property>:interpolation` companion of interpolation metadata, a single token beside a value of the property or
// beside its `<property>:usd-metadata:interpolation` field, which setPrimPropertyMetadata() writes with it.
static bool isAttributeStorage(const std::map<std::string, details::ListedColumn>& listed,
                               const std::string& name,
                               const details::ListedColumn& column)
{
    if (column.semantic == OVSTAGE_SEMANTIC_RELATIONSHIP_PATH_ID ||
        name.find(g_kPropertyMetadataNamespace) != std::string::npos)
    {
        return true;
    }
    const bool singleToken = column.semantic == OVSTAGE_SEMANTIC_TOKEN_ID && !column.isArray;
    if (singleToken && details::isTypeRecordName(name))
    {
        return true;
    }
    constexpr std::string_view interpolation = ":interpolation";
    if (!singleToken || name.size() <= interpolation.size() ||
        std::string_view(name).substr(name.size() - interpolation.size()) != interpolation)
    {
        return false;
    }
    const auto property = name.substr(0, name.size() - interpolation.size());
    return listed.count(property) != 0 ||
           listed.count(property + std::string(g_kPropertyMetadataNamespace) + "interpolation") != 0;
}

std::vector<std::string> getPrimAttributeNames(int64_t stageId, const std::string& path)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.getPrimAttributeNames");

    // Held so a concurrent closeStage() cannot destroy the instance while it is read.
    const auto instance = details::retainInstance(stageId);
    if (!instance)
    {
        throw std::invalid_argument("Stage " + std::to_string(stageId) + " is not open");
    }
    if (!details::isValidPathString(path))
    {
        throw isaacsim::common::exceptions::PrimPathStringError(path);
    }
    // A failed native lookup propagates its status instead of reading as a missing prim.
    if (path[0] != '/' || !details::primExists(instance.get(), path))
    {
        throw isaacsim::common::exceptions::PrimPathError(path);
    }
    details::NativePathQuery query(instance.get(), std::vector<std::string>{ path });
    const auto listed = details::listAttributeNames(instance.get(), query.handle(), "", OVSTAGE_ORDINAL_MAX);
    std::vector<std::string> names;
    for (const auto& [name, column] : listed)
    {
        if (!isAttributeStorage(listed, name, column))
        {
            names.push_back(name);
        }
    }
    return names;
}

bool hasPrimAttributeValue(int64_t stageId, const std::string& path, const std::string& attributeName)
{
    details::validatePrimAtPath(stageId, path, true);
    auto* instance = details::getInstance(stageId, true);
    details::NativePathQuery query(instance, std::vector<std::string>{ path });
    const auto information = readValueTypeInformation(instance, query.handle(), attributeName);
    return information.found && information.semantic != OVSTAGE_SEMANTIC_RELATIONSHIP_PATH_ID;
}

// Values of different types cannot form one array. Their refusal leaves out the incompatible rows detail: with it, a
// server would answer the rows as one array per prim, which can merge different types, such as a float beside a float3,
// into one column; without it, a server reads such prims one at a time, each in its own type.
static common::interfaces::StatusError differentTypes(const std::string& attributeName,
                                                      const std::string& firstPath,
                                                      const std::string& otherPath)
{
    return common::interfaces::StatusError(
        common::interfaces::Status{ common::interfaces::StatusCode::eInvalidArgument,
                                    "The values of '" + attributeName + "' at '" + firstPath + "' and '" + otherPath +
                                        "' differ in type, so they cannot be read as one array",
                                    { { "attribute", attributeName } } });
}

AttributeValues getPrimAttributeValues(int64_t stageId,
                                       const std::vector<std::string>& paths,
                                       const std::string& attributeName)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.getPrimAttributeValues");

    if (paths.empty())
    {
        throw std::invalid_argument("The `paths` parameter must not be empty");
    }

    const size_t pathCount = paths.size();
    ovstage_instance_t* instance = details::getInstance(stageId, true);
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(instance);

    const details::NativePathQuery query(instance, paths, std::nothrow);

    const ovx_string_t attributeString{ attributeName.c_str(), attributeName.size() };
    ovx_token_t attributeToken = OVX_INVALID_TOKEN;
    path_dictionary_create_tokens_from_strings(dictionary, &attributeString, 1, &attributeToken);

    ovstage_ordinal_range_t range{};
    range.has_start_ordinal = false;
    range.end_ordinal = OVSTAGE_ORDINAL_MAX;

    // Owners release the group, the read and the query in that order, including when a row fails to decode.
    isaacsim::common::ovstage::ReadLease read(instance);
    ovstage_enqueue_result_t readEnqueueResult =
        ovstage_read_attributes(instance, query.handle(), &attributeToken, 1, range, read.getHandleSlot());
    if (readEnqueueResult.status != OVSTAGE_OK)
    {
        return {};
    }
    details::waitAndRelease(instance, readEnqueueResult);

    std::vector<std::string> stringOutput(pathCount);
    std::vector<std::vector<std::string>> stringArrayOutput(pathCount);
    std::vector<std::byte> fixedBuffer;
    std::vector<std::vector<std::byte>> raggedBuffers(pathCount);
    DLDataType columnDataType{};
    bool columnIsArray = false;
    bool columnIsText = false;
    // Text groups join by the USD type name they read as, so byte strings and declared string ids are one `string`.
    std::optional<std::string> columnTextName;
    ovstage_attribute_semantic_t columnSemantic = OVSTAGE_SEMANTIC_NONE;
    bool columnTextArray = false;
    details::DeclaredNames declaredNames(dictionary);
    bool receivedMetadata = false;
    std::vector<bool> receivedRows(pathCount, false);
    std::optional<size_t> firstRow;
    std::optional<size_t> otherTypeRow;

    isaacsim::common::ovstage::ReadGroupLease nativeGroup;
    while (read.fetch(nativeGroup) == OVSTAGE_OK)
    {
        // presented column: the stage read loop
        const auto column = isaacsim::common::ovstage::singleColumnView(nativeGroup.get());
        if (!column)
        {
            continue;
        }
        const auto presentedGroup = details::presentedView(*column, declaredNames);
        const auto& group = presentedGroup.view;

        if (!group.is_delete && group.data.tensors && group.data.tensor_count > 0)
        {
            // A pinned extent reads as the `float3[]` points USD reads: two float points per prim.
            // The name check first spares other attributes' groups the element type probe.
            const bool pinned =
                attributeName == details::g_kExtentAttribute &&
                details::isPinnedExtent(attributeName, { details::getElementDataType(group.data.tensors[0]),
                                                         group.semantic, group.is_array });
            const auto presented = details::pinnedExtentType();
            const DLDataType groupDataType =
                pinned ? presented.dtype : details::getElementDataType(group.data.tensors[0]);
            const bool groupIsArray = pinned ? presented.array : group.is_array;
            // Numeric rows are copied by the first group's element type, so a group that differs cannot join them;
            // numeric roles, such as points beside plain vectors, share a layout. Text groups join when they read as
            // one USD type, and each group decodes its own rows.
            const bool groupIsText = details::isText(group.semantic, presentedGroup.stringIds);
            // Byte strings hold a scalar whatever their array kind.
            const bool groupTextArray = groupIsArray && group.semantic != OVSTAGE_SEMANTIC_STRING;
            const auto groupTextName =
                groupIsText ?
                    details::usdValueTypeName({ groupDataType, group.semantic, groupIsArray, presentedGroup.stringIds }) :
                    std::nullopt;
            const bool sameLayout = groupDataType.code == columnDataType.code &&
                                    groupDataType.bits == columnDataType.bits &&
                                    groupDataType.lanes == columnDataType.lanes && groupIsArray == columnIsArray;
            // Text without a USD type name, such as relationship targets, joins only in the same layout and semantic.
            const bool sameType = !receivedMetadata ||
                                  (groupIsText ? columnIsText && (groupTextName && columnTextName ?
                                                                      *groupTextName == *columnTextName :
                                                                      sameLayout && group.semantic == columnSemantic) :
                                                 !columnIsText && sameLayout);
            if (!receivedMetadata)
            {
                columnDataType = groupDataType;
                columnIsArray = groupIsArray;
                columnIsText = groupIsText;
                columnTextName = groupTextName;
                columnSemantic = group.semantic;
                columnTextArray = groupTextArray;
                if (!columnIsArray)
                {
                    const size_t elementByteCount = static_cast<size_t>(columnDataType.bits / 8) * columnDataType.lanes;
                    fixedBuffer.assign(pathCount * elementByteCount, std::byte{ 0 });
                }
                receivedMetadata = true;
            }

            const size_t elementByteCount = static_cast<size_t>(columnDataType.bits / 8) * columnDataType.lanes;

            // Convert a pinned extent group once: its rows of six doubles become rows of two float points.
            std::optional<array::Array> pinnedPoints;
            if (pinned && group.data.tensors[0].data)
            {
                const DLTensor& stored = group.data.tensors[0];
                const auto storedRows = stored.shape[0];
                std::vector<double> bounds(static_cast<size_t>(storedRows) * 6);
                std::memcpy(bounds.data(), static_cast<const std::byte*>(stored.data) + stored.byte_offset,
                            bounds.size() * sizeof(double));
                pinnedPoints =
                    details::presentPinnedExtent(array::Array(bounds).reshape(array::Shape{ storedRows, int64_t{ 6 } }));
            }

            for (size_t k = 0; k < group.prims.count; ++k)
            {
                const size_t outputIndex = isaacsim::common::ovstage::primListIndex(group.prims, k);
                const size_t dataIndex = group.data.index_map ? static_cast<size_t>(group.data.index_map[k]) : k;

                if (outputIndex >= pathCount)
                {
                    continue;
                }
                receivedRows[outputIndex] = true;
                if (!sameType)
                {
                    // The row is not copied; the read is refused once every row has been received.
                    otherTypeRow = otherTypeRow.value_or(outputIndex);
                    continue;
                }
                firstRow = firstRow.value_or(outputIndex);

                if (pinned)
                {
                    if (pinnedPoints)
                    {
                        constexpr size_t kRowBytes = 6 * sizeof(float);
                        raggedBuffers[outputIndex].resize(kRowBytes);
                        std::memcpy(raggedBuffers[outputIndex].data(),
                                    static_cast<const std::byte*>(pinnedPoints->data()) + dataIndex * kRowBytes,
                                    kRowBytes);
                    }
                    continue;
                }

                if (columnIsText)
                {
                    const auto value =
                        details::decodeTextRow(dictionary, details::valueRow(group, k), group.semantic, groupTextArray,
                                               paths[outputIndex], presentedGroup.stringIds);
                    if (const auto* scalar = std::get_if<std::string>(&value))
                    {
                        stringOutput[outputIndex] = *scalar;
                    }
                    else
                    {
                        stringArrayOutput[outputIndex] = std::get<std::vector<std::string>>(value);
                    }
                }
                else if (columnIsArray)
                {
                    const DLTensor& t = group.data.tensors[dataIndex];
                    if (t.data && t.shape && t.shape[0] > 0)
                    {
                        const size_t byteCount = static_cast<size_t>(t.shape[0]) * elementByteCount;
                        raggedBuffers[outputIndex].resize(byteCount);
                        std::memcpy(raggedBuffers[outputIndex].data(), t.data, byteCount);
                    }
                }
                else
                {
                    const DLTensor& t = group.data.tensors[0];
                    if (t.data)
                    {
                        std::memcpy(fixedBuffer.data() + outputIndex * elementByteCount,
                                    static_cast<const std::byte*>(t.data) + dataIndex * elementByteCount,
                                    elementByteCount);
                    }
                }
            }
        }
    }

    if (!receivedMetadata || std::find(receivedRows.begin(), receivedRows.end(), false) != receivedRows.end())
    {
        return {};
    }
    if (otherTypeRow)
    {
        throw differentTypes(attributeName, paths[firstRow.value_or(0)], paths[*otherTypeRow]);
    }

    if (columnIsText)
    {
        return columnTextArray ? AttributeValues{ stringArrayOutput } : AttributeValues{ stringOutput };
    }

    const array::Dtype dtype = dlTypeToDtype(columnDataType);
    const int64_t lanes = static_cast<int64_t>(columnDataType.lanes);

    if (!columnIsArray)
    {
        auto buffer = std::shared_ptr<std::byte[]>(new std::byte[fixedBuffer.size()]());
        std::memcpy(buffer.get(), fixedBuffer.data(), fixedBuffer.size());
        return array::Array::fromBuffer(
            buffer, fixedBuffer.size(), array::Shape{ static_cast<int64_t>(pathCount), lanes }, dtype);
    }

    // Arrays of one length pack into {pathCount, elementCount, lanes}. Arrays of different lengths cannot form one
    // array, so the read is refused as a WorldState read refuses them, and callers read the prims one at a time.
    const size_t rowBytes = raggedBuffers.front().size();
    for (size_t i = 1; i < pathCount; ++i)
    {
        if (raggedBuffers[i].size() != rowBytes)
        {
            throw common::interfaces::StatusError(common::interfaces::Status{
                common::interfaces::StatusCode::eInvalidArgument,
                "The values of '" + attributeName + "' at '" + paths.front() + "' and '" + paths[i] +
                    "' differ in length, so they cannot be read as one array",
                { { "attribute", attributeName },
                  { std::string(common::interfaces::details::g_kIncompatibleRowsDetail), true } } });
        }
    }
    const size_t elementByteCount = static_cast<size_t>(columnDataType.bits / 8) * columnDataType.lanes;
    const size_t totalBytes = pathCount * rowBytes;
    auto buffer = std::shared_ptr<std::byte[]>(new std::byte[totalBytes + 1]());
    for (size_t i = 0; i < pathCount && rowBytes > 0; ++i)
    {
        std::memcpy(buffer.get() + i * rowBytes, raggedBuffers[i].data(), rowBytes);
    }
    return array::Array::fromBuffer(
        buffer, totalBytes + 1,
        array::Shape{ static_cast<int64_t>(pathCount),
                      static_cast<int64_t>(elementByteCount ? rowBytes / elementByteCount : 0), lanes },
        dtype);
}

std::vector<bool> setPrimAttributeValues(int64_t stageId,
                                         const std::vector<std::string>& paths,
                                         const std::string& attributeName,
                                         const AttributeValues& values)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.setPrimAttributeValues");
    const details::AuthoringScope authoring(stageId);

    if (paths.empty())
    {
        throw std::invalid_argument("The `paths` parameter must not be empty");
    }
    details::refuseReservedStageInputs(paths, attributeName);

    const size_t pathCount = paths.size();
    ovstage_instance_t* instance = details::getInstance(stageId, true);
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(instance);

    std::vector<std::string> changedTypePaths;
    std::vector<std::vector<std::string>> changedTypeAncestors;
    if (attributeName == details::g_kPrimTypeAttribute)
    {
        const auto* types = std::get_if<std::vector<std::string>>(&values);
        if (!types || types->size() != pathCount)
        {
            throw std::invalid_argument("usd-prim-type requires one type name per prim");
        }
        for (size_t index = 0; index < pathCount; ++index)
        {
            if (readPrimType(instance, dictionary, paths[index]) != (*types)[index])
            {
                changedTypePaths.push_back(paths[index]);
                changedTypeAncestors.push_back(details::getSchemaAncestors((*types)[index]));
            }
        }
    }

    // Local matrices are checked before anything is written, as setXformLocalMatrices checks them; a singular one, such
    // as a zero scale, is a valid transform to store.
    const auto* numeric = std::get_if<array::Array>(&values);
    const bool localMatrices = attributeName == g_kLocalMatrixAttr && numeric && numeric->size() >= pathCount * 16;
    std::vector<std::array<double, 16>> matrices;
    if (localMatrices)
    {
        matrices = toLocalMatrices(paths, numeric->flatten().get<std::vector<double>>(),
                                   /*refuseSingular=*/false);
    }

    details::NativePathQuery query(instance, paths);
    std::vector<uint32_t> indices;
    for (size_t i = 0; i < pathCount; ++i)
    {
        indices.push_back(static_cast<uint32_t>(i));
    }

    const ovstage_ordinal_t ordinal = details::consumeOrdinal(stageId);
    const ovx_token_or_string_t attributeArgument{ OVX_INVALID_TOKEN, { attributeName.c_str(), attributeName.size() } };
    bool ok = false;

    if (std::holds_alternative<std::vector<std::string>>(values))
    {
        const auto& strings = std::get<std::vector<std::string>>(values);
        if (strings.size() != pathCount)
        {
            throw std::invalid_argument("String values count (" + std::to_string(strings.size()) +
                                        ") does not match paths count (" + std::to_string(pathCount) + ")");
        }

        const auto information = readAttributeTypeInformation(instance, query.handle(), attributeName);
        if (information.found && !details::isText(information.semantic) && attributeName != details::g_kPrimTypeAttribute)
        {
            throw std::invalid_argument("Attribute '" + attributeName + "' does not hold text");
        }
        checkDeclarationsMatchStoredLayout(instance, query.handle(), attributeName, information);
        const auto semantic = attributeName == details::g_kPrimTypeAttribute ? OVSTAGE_SEMANTIC_TOKEN_ID :
                              information.found                              ? information.semantic :
                                                                               OVSTAGE_SEMANTIC_STRING;
        auto prepared =
            details::TextWriteRows::create(dictionary, common::interfaces::Values(strings), indices, semantic, false);
        if (!prepared)
        {
            throw std::move(prepared.getError());
        }
        auto data = prepared.getValue()->data();
        if (attributeName == details::g_kPrimTypeAttribute)
        {
            data.semantic = OVSTAGE_SEMANTIC_NONE;
        }
        details::complete(instance,
                          ovstage_write_attribute(
                              instance, query.handle(), attributeArgument, ordinal, data, OVSTAGE_PRIM_MODE_UPSERT),
                          "Write text attribute");
        ok = true;
    }
    else if (const auto* rows = std::get_if<std::vector<std::vector<std::string>>>(&values))
    {
        if (rows->size() != pathCount)
        {
            throw std::invalid_argument("Text array row count does not match paths count");
        }
        const auto information = readAttributeTypeInformation(instance, query.handle(), attributeName);
        if (!information.found || !information.isArray ||
            (information.semantic != OVSTAGE_SEMANTIC_TOKEN_ID && information.semantic != OVSTAGE_SEMANTIC_ASSET_PATH_ID))
        {
            throw std::invalid_argument("Nested text values require a declared token[] or asset[] attribute");
        }
        checkDeclarationsMatchStoredLayout(instance, query.handle(), attributeName, information);
        auto prepared = details::TextWriteRows::create(
            dictionary, common::interfaces::Values(*rows), indices, information.semantic, true);
        if (!prepared)
        {
            throw std::move(prepared.getError());
        }
        details::complete(instance,
                          ovstage_write_attribute(instance, query.handle(), attributeArgument, ordinal,
                                                  prepared.getValue()->data(), OVSTAGE_PRIM_MODE_UPSERT),
                          "Write text array attribute");
        ok = true;
    }
    else if (std::holds_alternative<array::Array>(values))
    {
        const AttributeTypeInformation columnInformation =
            readAttributeTypeInformation(instance, query.handle(), attributeName);
        if (!columnInformation.found)
        {
            throw isaacsim::common::exceptions::AttributeNameError(attributeName);
        }
        checkDeclarationsMatchStoredLayout(instance, query.handle(), attributeName, columnInformation);

        const DLDataType columnDataType = columnInformation.dtype;
        const auto& input = std::get<array::Array>(values);
        // Convert to the column's scalar type before interpreting the allocation as native tensors.
        // Dense CPU storage also makes broadcast and strided inputs safe to address row by row. A pinned extent takes
        // the float points USD reads, or its stored six doubles, and stores six doubles.
        const array::Array arrayValue =
            details::isPinnedExtent(
                attributeName, { columnDataType, columnInformation.semantic, columnInformation.isArray }) ?
                details::storePinnedExtent(input, pathCount) :
                input.toDtype(dlTypeToDtype(columnDataType)).toDevice(array::Device::Cpu()).contiguous();
        const size_t elementByteCount = static_cast<size_t>(columnDataType.bits / 8) * columnDataType.lanes;

        if (!columnInformation.isArray)
        {
            // Fixed scalar: one element per prim, single tensor of shape {pathCount}
            // Staging above fixes the layout but not the extent: the tensor declares pathCount elements of
            // the column's type, so a shorter value would still be read past its allocation.
            const size_t availableBytes = arrayValue.size() * arrayValue.dtype().size();
            if (availableBytes < pathCount * elementByteCount)
            {
                throw std::invalid_argument("Attribute `" + attributeName + "` needs " +
                                            std::to_string(pathCount * elementByteCount) + " bytes for " +
                                            std::to_string(pathCount) + " prims, but the value holds " +
                                            std::to_string(availableBytes));
            }
            int64_t fixedShape = static_cast<int64_t>(pathCount);
            DLTensor tensor{};
            tensor.data = const_cast<void*>(arrayValue.data());
            tensor.device = { kDLCPU, 0 };
            tensor.ndim = 1;
            tensor.dtype = columnDataType;
            tensor.shape = &fixedShape;

            ovstage_write_data_t write{};
            write.tensors = &tensor;
            write.tensor_count = 1;
            write.is_array = false;
            write.semantic = columnInformation.semantic;
            const ovstage_enqueue_result_t enqueueResult = ovstage_write_attribute(
                instance, query.handle(), attributeArgument, ordinal, write, OVSTAGE_PRIM_MODE_UPSERT);
            ok = enqueueResult.status == OVSTAGE_OK;
            details::waitAndRelease(instance, enqueueResult);
        }
        else
        {
            // One tensor per prim: the first axis selects the prim, and the rest of the shape is that prim's array of
            // whole elements, flattened, such as (prims, 3K) for a point3f[], or with the axes after the second
            // holding one element, such as (prims, K, 3). A 0-D value is one prim's array of one element. Values of
            // any other shape are refused, as OpenUSD refuses them, rather than split across prims by their byte
            // count.
            const auto& shape = arrayValue.shape();
            const int64_t lanes = columnDataType.lanes;
            const int64_t rowCount = arrayValue.ndim() ? shape[0] : 1;
            const int64_t rowValueCount = rowCount ? static_cast<int64_t>(arrayValue.size()) / rowCount : 0;
            int64_t elementValueCount = lanes;
            if (arrayValue.ndim() > 2)
            {
                elementValueCount = 1;
                for (size_t axis = 2; axis < arrayValue.ndim(); ++axis)
                {
                    elementValueCount *= shape[static_cast<int64_t>(axis)];
                }
            }
            if (rowCount != static_cast<int64_t>(pathCount) || rowValueCount % lanes != 0 || elementValueCount != lanes)
            {
                const std::string prims = std::to_string(pathCount);
                const std::string expected = lanes > 1 ? "(" + prims + ", K, " + std::to_string(lanes) + ") or (" +
                                                             prims + ", " + std::to_string(lanes) + "K)" :
                                                         "(" + prims + ", K)";
                throw common::interfaces::StatusError(common::interfaces::Status{
                    common::interfaces::StatusCode::eInvalidArgument,
                    "Values of '" + attributeName + "' must have one array per prim, of shape " + expected +
                        ", but have shape " + shape.toString(),
                    { { "attribute", attributeName } } });
            }
            const size_t elementCount = static_cast<size_t>(rowValueCount / lanes);
            const auto* source = static_cast<const std::byte*>(arrayValue.data());

            std::vector<DLTensor> tensors(pathCount);
            std::vector<int64_t> shapes(pathCount, static_cast<int64_t>(elementCount));
            for (size_t i = 0; i < pathCount; ++i)
            {
                tensors[i].data = const_cast<std::byte*>(source + i * elementCount * elementByteCount);
                tensors[i].device = { kDLCPU, 0 };
                tensors[i].ndim = 1;
                tensors[i].dtype = columnDataType;
                tensors[i].shape = &shapes[i];
            }
            ovstage_write_data_t write{};
            write.tensors = tensors.data();
            write.tensor_count = static_cast<uint32_t>(pathCount);
            write.is_array = true;
            write.semantic = columnInformation.semantic;
            const ovstage_enqueue_result_t enqueueResult = ovstage_write_attribute(
                instance, query.handle(), attributeArgument, ordinal, write, OVSTAGE_PRIM_MODE_UPSERT);
            ok = enqueueResult.status == OVSTAGE_OK;
            details::waitAndRelease(instance, enqueueResult);
        }
    }

    if (ok)
    {
        // A later population keeps what this wrote: it restores applied schemas edited natively, and does not remove
        // an attribute written since its removal.
        details::noteWritten(stageId, paths, attributeName);
        if (isAppliedSchemaAttribute(attributeName))
        {
            details::noteSchemaEdits(stageId, paths);
        }
    }

    if (ok && !changedTypePaths.empty())
    {
        // Replace stale ancestry in the same publication as the type write.
        details::NativePathQuery changedTypes(instance, changedTypePaths);
        writeAncestorTypes(instance, changedTypes.handle(), changedTypeAncestors, ordinal);
    }

    // A write of local matrices alone is a transform-only publication, as the Xform setters make: once it is sealed,
    // record it so that readers of authored transforms do not fall back to reading the journal.
    if (ok && ordinal != 0 && localMatrices)
    {
        sealOrdinal(instance, ordinal);
        recordAuthoredTransforms(instance, ordinal, paths, matrices);
    }
    else
    {
        ovstage_write_floor_desc_t floorDescription{};
        floorDescription.ordinal = ordinal;
        floorDescription.scope = OVSTAGE_SCOPE_ALL;
        details::waitAndRelease(instance, ovstage_advance_write_floor(instance, &floorDescription));
    }

    return std::vector<bool>(pathCount, ok);
}

std::vector<std::string> findMatchingPrimPaths(int64_t stageId, const std::string& path, bool traverse)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.findMatchingPrimPaths");

    std::vector<std::string> result;

    // Fast path: exact prim match — isValidPathString + isPrimValid replaces SdfPath + getPrimAtPath
    if (isValidPathString(path) && path[0] == '/' && isPrimValid(stageId, path))
    {
        if (traverse)
        {
            traversePrim(stageId, path,
                         [&result](const std::string& p)
                         {
                             result.push_back(p);
                             return true;
                         });
        }
        else
        {
            result.push_back(path);
        }
        return result;
    }

    // Regex search over all prims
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

        traversePrim(stageId, "/",
                     [&result, &pattern](const std::string& p)
                     {
                         if (std::regex_search(p, pattern, std::regex_constants::match_continuous))
                         {
                             result.push_back(p);
                         }
                         return true;
                     });
    }
    else
    {
        // Segment-wise search: split by "/" and match level by level with getChildren
        const auto start = path.find_first_not_of('/');
        const auto end = path.find_last_not_of('/');
        const std::string trimmed = (start == std::string::npos) ? "" : path.substr(start, end - start + 1);

        std::vector<std::regex> patterns;
        std::istringstream ss(trimmed);
        std::string segment;
        try
        {
            while (std::getline(ss, segment, '/'))
            {
                patterns.emplace_back("^" + segment + "$");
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
            for (const std::string& root : roots)
            {
                for (const std::string& child : getChildren(stageId, root))
                {
                    const std::string name = child.substr(child.rfind('/') + 1);
                    if (std::regex_match(name, patterns[i]))
                    {
                        matches.push_back(child);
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
    (void)stageId;
    (void)path;
    throw std::logic_error("The ovstage library does not support authoring (reset) xform op properties");
}

array::Array getXformLocalScales(int64_t stageId, const std::vector<std::string>& paths)
{
    for (const auto& p : paths)
    {
        validateXformable(stageId, p);
    }
    auto* instance = details::getInstance(stageId, true);
    auto* dictionary = ovstage_get_path_dictionary(instance);
    auto matrices = readLocalMatrices(instance, dictionary, paths);

    std::vector<std::vector<double>> result(paths.size(), std::vector<double>(3));
    for (size_t i = 0; i < paths.size(); ++i)
    {
        double s[3];
        extractScale(matrices[i].data(), s);
        result[i] = { s[0], s[1], s[2] };
    }
    return array::Array(result);
}

void setXformLocalScales(int64_t stageId, const std::vector<std::string>& paths, const array::Array& scales)
{
    const details::AuthoringScope authoring(stageId);
    details::refuseReservedStageInputs(paths);
    const size_t pathCount = paths.size();
    for (const auto& p : paths)
    {
        validateXformable(stageId, p);
    }

    auto scaleRows = scales.get<std::vector<std::vector<double>>>();
    if (scaleRows.size() != pathCount)
    {
        throw std::invalid_argument("scales row count (" + std::to_string(scaleRows.size()) +
                                    ") does not match paths count (" + std::to_string(pathCount) + ")");
    }
    for (const auto& row : scaleRows)
    {
        if (row.size() != 3)
        {
            throw std::invalid_argument("each scale must have 3 components");
        }
    }

    auto* instance = details::getInstance(stageId, true);
    auto* dictionary = ovstage_get_path_dictionary(instance);
    auto matrices = readLocalMatrices(instance, dictionary, paths);

    for (size_t i = 0; i < pathCount; ++i)
    {
        double oldS[3];
        extractScale(matrices[i].data(), oldS);
        double t[3], q[4];
        extractPose(matrices[i].data(), oldS, t, q);
        const double newS[3] = { scaleRows[i][0], scaleRows[i][1], scaleRows[i][2] };
        buildMatrix(t, q, newS, matrices[i].data());
    }

    const ovstage_ordinal_t ordinal = details::consumeOrdinal(stageId);
    if (ordinal == 0)
    {
        return;
    }
    writeLocalMatrices(instance, ordinal, paths, matrices);
    details::noteWritten(stageId, paths, std::string(g_kLocalMatrixAttr));
    sealOrdinal(instance, ordinal);
    recordAuthoredTransforms(instance, ordinal, paths, matrices);
}

std::tuple<array::Array, array::Array> getXformLocalPoses(int64_t stageId, const std::vector<std::string>& paths)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.getXformLocalPoses");

    for (const auto& p : paths)
    {
        validateXformable(stageId, p);
    }
    auto* instance = details::getInstance(stageId, true);
    auto* dictionary = ovstage_get_path_dictionary(instance);
    auto matrices = readLocalMatrices(instance, dictionary, paths);

    std::vector<std::vector<double>> translations(paths.size(), std::vector<double>(3));
    std::vector<std::vector<double>> orientations(paths.size(), std::vector<double>(4));
    for (size_t i = 0; i < paths.size(); ++i)
    {
        double s[3];
        extractScale(matrices[i].data(), s);
        double t[3], q[4];
        extractPose(matrices[i].data(), s, t, q);
        translations[i] = { t[0], t[1], t[2] };
        orientations[i] = { q[0], q[1], q[2], q[3] };
    }
    return { array::Array(translations), array::Array(orientations) };
}

void setXformLocalPoses(int64_t stageId,
                        const std::vector<std::string>& paths,
                        const std::optional<array::Array>& translations,
                        const std::optional<array::Array>& orientations)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.setXformLocalPoses");
    const details::AuthoringScope authoring(stageId);
    details::refuseReservedStageInputs(paths);

    if (!translations && !orientations)
    {
        return;
    }
    const size_t pathCount = paths.size();
    for (const auto& p : paths)
    {
        validateXformable(stageId, p);
    }

    std::vector<std::vector<double>> translationRows, orientationRows;
    if (translations)
    {
        translationRows = translations->get<std::vector<std::vector<double>>>();
        if (translationRows.size() != pathCount)
        {
            throw std::invalid_argument("translations row count (" + std::to_string(translationRows.size()) +
                                        ") does not match paths count (" + std::to_string(pathCount) + ")");
        }
        for (const auto& r : translationRows)
        {
            if (r.size() != 3)
            {
                throw std::invalid_argument("each translation must have 3 components");
            }
        }
    }
    if (orientations)
    {
        orientationRows = orientations->get<std::vector<std::vector<double>>>();
        if (orientationRows.size() != pathCount)
        {
            throw std::invalid_argument("orientations row count (" + std::to_string(orientationRows.size()) +
                                        ") does not match paths count (" + std::to_string(pathCount) + ")");
        }
        for (const auto& r : orientationRows)
        {
            if (r.size() != 4)
            {
                throw std::invalid_argument("each orientation must have 4 components");
            }
        }
    }

    auto* instance = details::getInstance(stageId, true);
    auto* dictionary = ovstage_get_path_dictionary(instance);
    auto matrices = readLocalMatrices(instance, dictionary, paths);

    for (size_t i = 0; i < pathCount; ++i)
    {
        double s[3];
        extractScale(matrices[i].data(), s);
        double t[3], q[4];
        extractPose(matrices[i].data(), s, t, q);
        if (translations)
        {
            t[0] = translationRows[i][0];
            t[1] = translationRows[i][1];
            t[2] = translationRows[i][2];
        }
        if (orientations)
        {
            q[0] = orientationRows[i][0];
            q[1] = orientationRows[i][1];
            q[2] = orientationRows[i][2];
            q[3] = orientationRows[i][3];
        }
        buildMatrix(t, q, s, matrices[i].data());
    }

    const ovstage_ordinal_t ordinal = details::consumeOrdinal(stageId);
    if (ordinal == 0)
    {
        return;
    }
    writeLocalMatrices(instance, ordinal, paths, matrices);
    details::noteWritten(stageId, paths, std::string(g_kLocalMatrixAttr));
    sealOrdinal(instance, ordinal);
    recordAuthoredTransforms(instance, ordinal, paths, matrices);
}

std::tuple<array::Array, array::Array> getXformWorldPoses(int64_t stageId, const std::vector<std::string>& paths)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.getXformWorldPoses");

    for (const auto& p : paths)
    {
        validateXformable(stageId, p);
    }
    auto* instance = details::getInstance(stageId, true);
    auto* dictionary = ovstage_get_path_dictionary(instance);

    std::vector<std::vector<double>> positions(paths.size(), std::vector<double>(3));
    std::vector<std::vector<double>> orientations(paths.size(), std::vector<double>(4));
    for (size_t i = 0; i < paths.size(); ++i)
    {
        auto worldMatrix = computeWorldMatrix(instance, dictionary, paths[i]);
        double s[3];
        extractScale(worldMatrix.data(), s);
        double t[3], q[4];
        extractPose(worldMatrix.data(), s, t, q);
        positions[i] = { t[0], t[1], t[2] };
        orientations[i] = { q[0], q[1], q[2], q[3] };
    }
    return { array::Array(positions), array::Array(orientations) };
}

void setXformWorldPoses(int64_t stageId,
                        const std::vector<std::string>& paths,
                        const std::optional<array::Array>& positions,
                        const std::optional<array::Array>& orientations)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.setXformWorldPoses");
    const details::AuthoringScope authoring(stageId);
    details::refuseReservedStageInputs(paths);

    if (!positions && !orientations)
    {
        return;
    }
    const size_t pathCount = paths.size();
    for (const auto& p : paths)
    {
        validateXformable(stageId, p);
    }

    std::vector<std::vector<double>> positionRows, orientationRows;
    if (positions)
    {
        positionRows = positions->get<std::vector<std::vector<double>>>();
        if (positionRows.size() != pathCount)
        {
            throw std::invalid_argument("positions row count (" + std::to_string(positionRows.size()) +
                                        ") does not match paths count (" + std::to_string(pathCount) + ")");
        }
        for (const auto& r : positionRows)
        {
            if (r.size() != 3)
            {
                throw std::invalid_argument("each position must have 3 components");
            }
        }
    }
    if (orientations)
    {
        orientationRows = orientations->get<std::vector<std::vector<double>>>();
        if (orientationRows.size() != pathCount)
        {
            throw std::invalid_argument("orientations row count (" + std::to_string(orientationRows.size()) +
                                        ") does not match paths count (" + std::to_string(pathCount) + ")");
        }
        for (const auto& r : orientationRows)
        {
            if (r.size() != 4)
            {
                throw std::invalid_argument("each orientation must have 4 components");
            }
        }
    }

    auto* instance = details::getInstance(stageId, true);
    auto* dictionary = ovstage_get_path_dictionary(instance);
    // Resolve overlapping ancestor chains in one native read, rather than rereading each parent for every pose.
    std::vector<std::string> transformPaths;
    std::unordered_set<std::string> selected;
    for (const auto& path : paths)
    {
        for (const auto& ancestor : ancestorChain(path))
        {
            if (selected.insert(ancestor).second)
            {
                transformPaths.push_back(ancestor);
            }
        }
    }
    const auto locals = readLocalMatrices(instance, dictionary, transformPaths);
    const auto resets = readResetXformStacks(instance, dictionary, transformPaths);
    std::unordered_map<std::string, std::array<double, 16>> localByPath, worldByPath;
    std::unordered_set<std::string> resetPaths;
    for (size_t index = 0; index < transformPaths.size(); ++index)
    {
        const auto& path = transformPaths[index];
        localByPath.emplace(path, locals[index]);
        auto world = locals[index];
        const auto parent = worldByPath.find(parentPath(path));
        if (resets[index])
        {
            resetPaths.insert(path);
        }
        else if (parent != worldByPath.end())
        {
            details::multiplyMatrix4d(locals[index].data(), parent->second.data(), world.data());
        }
        worldByPath.emplace(path, world);
    }
    std::vector<std::array<double, 16>> matrices;
    matrices.reserve(paths.size());
    for (const auto& path : paths)
    {
        matrices.push_back(localByPath.at(path));
    }

    for (size_t i = 0; i < pathCount; ++i)
    {
        // Current world TRS
        const auto& worldMatrix = worldByPath.at(paths[i]);
        double ws[3];
        extractScale(worldMatrix.data(), ws);
        double wt[3], wq[4];
        extractPose(worldMatrix.data(), ws, wt, wq);

        // Apply requested overrides
        if (positions)
        {
            wt[0] = positionRows[i][0];
            wt[1] = positionRows[i][1];
            wt[2] = positionRows[i][2];
        }
        if (orientations)
        {
            wq[0] = orientationRows[i][0];
            wq[1] = orientationRows[i][1];
            wq[2] = orientationRows[i][2];
            wq[3] = orientationRows[i][3];
        }

        // Build desired world matrix (use world scale as-is)
        double wDesired[16];
        buildMatrix(wt, wq, ws, wDesired);

        // Parent world matrix; a prim that resets the transform stack holds its world pose as its local one
        const std::string parent = parentPath(paths[i]);
        std::array<double, 16> parentWorldMatrix;
        identityMat(parentWorldMatrix.data());
        if (!parent.empty() && parent != "/" && resetPaths.count(paths[i]) == 0)
        {
            parentWorldMatrix = worldByPath.at(parent);
        }

        // L_new = W_desired * inv(W_parent)
        double invParent[16];
        if (!invertTRS(parentWorldMatrix.data(), invParent))
        {
            identityMat(invParent);
        }
        double lNew[16];
        details::multiplyMatrix4d(wDesired, invParent, lNew);

        // Preserve the original local scale
        double ls[3];
        extractScale(matrices[i].data(), ls);
        double lt[3], lq[4];
        double lNewS[3];
        extractScale(lNew, lNewS);
        extractPose(lNew, lNewS, lt, lq);
        buildMatrix(lt, lq, ls, matrices[i].data());
    }

    const ovstage_ordinal_t ordinal = details::consumeOrdinal(stageId);
    if (ordinal == 0)
    {
        return;
    }
    writeLocalMatrices(instance, ordinal, paths, matrices);
    details::noteWritten(stageId, paths, std::string(g_kLocalMatrixAttr));
    sealOrdinal(instance, ordinal);
    recordAuthoredTransforms(instance, ordinal, paths, matrices);
}

/** @brief Returns @p matrices, one per row, as an array of shape ``(N, 16)``. */
static array::Array matrixRows(const std::vector<std::array<double, 16>>& matrices)
{
    std::vector<double> values;
    values.reserve(matrices.size() * 16);
    for (const auto& matrix : matrices)
    {
        values.insert(values.end(), matrix.begin(), matrix.end());
    }
    return array::Array(values).reshape(array::Shape({ static_cast<int64_t>(matrices.size()), int64_t{ 16 } }));
}

array::Array getXformLocalMatrices(int64_t stageId, const std::vector<std::string>& paths)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.getXformLocalMatrices");

    for (const auto& p : paths)
    {
        validateXformable(stageId, p);
    }
    auto* instance = details::getInstance(stageId, true);
    return matrixRows(readLocalMatrices(instance, ovstage_get_path_dictionary(instance), paths));
}

void setXformLocalMatrices(int64_t stageId, const std::vector<std::string>& paths, const array::Array& matrices)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.setXformLocalMatrices");
    const details::AuthoringScope authoring(stageId);
    details::refuseReservedStageInputs(paths);

    const auto batchSize = static_cast<int64_t>(paths.size());
    if (matrices.ndim() != 2 || matrices.shape()[0] != batchSize || matrices.shape()[1] != 16)
    {
        throw std::invalid_argument("The `matrices` parameter must have shape (" + std::to_string(batchSize) + ", 16)");
    }
    // Check every prim and matrix before writing any, so that a call that throws leaves the stage unchanged.
    for (const auto& p : paths)
    {
        validateXformable(stageId, p);
    }
    const auto locals = toLocalMatrices(paths, matrices.flatten().get<std::vector<double>>(), /*refuseSingular=*/true);
    auto* instance = details::getInstance(stageId, true);
    if (paths.empty())
    {
        return;
    }
    const ovstage_ordinal_t ordinal = details::consumeOrdinal(stageId);
    if (ordinal == 0)
    {
        return;
    }
    writeLocalMatrices(instance, ordinal, paths, locals);
    details::noteWritten(stageId, paths, std::string(g_kLocalMatrixAttr));
    sealOrdinal(instance, ordinal);
    recordAuthoredTransforms(instance, ordinal, paths, locals);
}

array::Array getXformWorldMatrices(int64_t stageId, const std::vector<std::string>& paths)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.getXformWorldMatrices");

    for (const auto& p : paths)
    {
        details::validatePrimAtPath(stageId, p, true);
    }
    auto* instance = details::getInstance(stageId, true);
    auto* dictionary = ovstage_get_path_dictionary(instance);
    std::vector<std::array<double, 16>> worlds;
    worlds.reserve(paths.size());
    for (const auto& path : paths)
    {
        worlds.push_back(computeWorldMatrix(instance, dictionary, path));
    }
    return matrixRows(worlds);
}

std::vector<bool> getXformResetXformStacks(int64_t stageId, const std::vector<std::string>& paths)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.getXformResetXformStacks");

    for (const auto& p : paths)
    {
        details::validatePrimAtPath(stageId, p, true);
    }
    auto* instance = details::getInstance(stageId, true);
    return readResetXformStacks(instance, ovstage_get_path_dictionary(instance), paths);
}

void setXformResetXformStacks(int64_t stageId, const std::vector<std::string>& paths, const std::vector<bool>& resets)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Usd.setXformResetXformStacks");
    const details::AuthoringScope authoring(stageId);
    details::refuseReservedStageInputs(paths);

    if (resets.size() != paths.size())
    {
        throw std::invalid_argument("Expected " + std::to_string(paths.size()) + " reset flags, got " +
                                    std::to_string(resets.size()));
    }
    // Check every prim before writing any, so that a call that throws leaves the stage unchanged.
    for (size_t index = 0; index < paths.size(); ++index)
    {
        if (resets[index])
        {
            validateXformable(stageId, paths[index]);
        }
        else
        {
            details::validatePrimAtPath(stageId, paths[index], true);
        }
    }
    auto* instance = details::getInstance(stageId, true);
    auto* dictionary = ovstage_get_path_dictionary(instance);
    // Flags that already hold are not written.
    std::vector<std::string> written;
    std::vector<uint8_t> flags;
    const auto current = readResetXformStacks(instance, dictionary, paths);
    for (size_t index = 0; index < paths.size(); ++index)
    {
        if (current[index] != resets[index])
        {
            written.push_back(paths[index]);
            flags.push_back(resets[index] ? 1 : 0);
        }
    }
    if (written.empty())
    {
        return;
    }
    const ovstage_ordinal_t ordinal = details::consumeOrdinal(stageId);
    if (ordinal == 0)
    {
        return;
    }
    writeRows(instance, ordinal, written, g_kResetXformStackAttr, DLDataType{ kDLBool, 8, 1 }, OVSTAGE_SEMANTIC_NONE,
              flags.data(), "Write transform stack resets");
    details::noteWritten(stageId, written, std::string(g_kResetXformStackAttr));
    sealOrdinal(instance, ordinal);
}

} // namespace ovstage
} // namespace usd
} // namespace isaacsim
