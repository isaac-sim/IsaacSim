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

// The private OVStage instance lite.gl's GL renderer reads. Source ids are re-interned into the private dictionary,
// each prim's world matrix is written as an absolute local transform ("omni:xform" with "omni:resetXformStack") and as
// "omni:fabric:worldMatrix", and native instances are expanded into their logical paths with prototype roots hidden.

#include "SceneMirror.hpp"

#include <ovstage/ovstage.h>
#include <ovx/path_dictionary/path_dictionary.h>
#include <provider/scene/transform_state.h>
#include <provider/source/column_value_view.h>
#include <provider/source/native_instances.h>
#include <provider/source/scene_attributes.h>
#include <provider/source/scene_read_context.h>
#include <provider/source/snapshot_records.h>
#include <provider/source/stage_api.h>
#include <provider/stage/scene_sync.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace rendering
{
namespace lite
{
namespace gl
{
namespace adapter
{

namespace
{

using Column = SceneMirror::Column;
using Matrix = SceneMirror::Matrix;
using View = SceneMirror::View;

constexpr char g_kPrimType[] = "usd-prim-type";
constexpr char g_kSchemas[] = "usd-schemas";
constexpr char g_kLocalMatrix[] = "omni:xform";
constexpr char g_kWorldMatrix[] = "omni:fabric:worldMatrix";
constexpr char g_kResetXformStack[] = "omni:resetXformStack";

/** @brief Whether ISAACSIM_LITE_GL_PROFILE asks for the scene diagnostics. */
bool profiling()
{
    static const bool s_kProfile = std::getenv("ISAACSIM_LITE_GL_PROFILE") != nullptr;
    return s_kProfile;
}

/**
 * @brief Whether the mirror leaves @p name out: transforms are written as worlds, and lite.gl reads neither simulation
 * state nor the viewport pick requests and results that RenderProducts carry.
 */
bool unmirrored(const std::string& name)
{
    return ovr::source::transformSceneAttribute(name) || ovr::source::nonRasterSceneAttribute(name) ||
           name.rfind("isaacsim:viewport:", 0) == 0;
}

/**
 * @brief Whether @p name, on a prim with @p columns, is parameter or metadata the core refreshes without a scene
 * rebuild, such as FabricStageInfo's lastGlobalTime or a camera's lens.
 * @details The core's own policy (is_parameter_metadata_refreshable_column). lite.gl reads none of these columns from
 * the stage, so the mirror leaves them out and their changes never cost a write or a rebuild.
 */
bool exemptMetadata(const ovr::source::SnapshotRecordColumns& columns,
                    path_dictionary_instance_t* dictionary,
                    const std::string& name)
{
    return ovr::provider::stage::is_parameter_metadata_refreshable_column(columns, dictionary, name);
}

/** @brief Whether @p name is one of the prim's identity rows, which OVStage keeps for as long as the prim lives. */
bool identityColumn(const std::string& name)
{
    return name == g_kPrimType || name == g_kSchemas;
}

/** @brief Whether a mirrored column and a source value share a layout. */
bool sameLayout(const Column& column, const ovr::source::ColumnValueView& value)
{
    return column.dtype.code == value.dtype.code && column.dtype.bits == value.dtype.bits &&
           column.dtype.lanes == value.dtype.lanes && column.semantic == value.semantic &&
           column.isArray == value.is_array;
}

/** @brief Whether a source value holds the same bytes as a mirrored column. */
bool equalBytes(const ovr::source::ColumnValueView& value, const Column& column)
{
    const auto bytes = value.bytes();
    return bytes.size() == column.bytes.size() &&
           (bytes.empty() || std::memcmp(bytes.data(), column.bytes.data(), bytes.size()) == 0);
}

/** @brief Whether two mirrored columns share a layout. */
bool sameLayout(const Column& left, const Column& right)
{
    return left.dtype.code == right.dtype.code && left.dtype.bits == right.dtype.bits &&
           left.dtype.lanes == right.dtype.lanes && left.semantic == right.semantic && left.isArray == right.isArray;
}

/** @brief Wait for an OVStage operation of @p stage and release it. */
void complete(ovstage_instance_t* stage, ovstage_enqueue_result_t enqueued, const std::string& operation)
{
    if (!ovr::source::inst_complete(stage, enqueued, operation))
    {
        throw std::runtime_error("lite.gl scene mirror: " + ovr::source::g_be_err);
    }
}

/**
 * @brief An OVStage query over an owned path list of the private stage.
 * @details The query borrows the list, so the list is released only after the query's release completes.
 */
class PathQuery
{
public:
    PathQuery(ovstage_instance_t* stage, const ovx_string_t* paths, size_t count, const std::string& operation)
        : m_stage(stage), m_dictionary(ovstage_get_path_dictionary(stage))
    {
        if (!m_dictionary || !paths || count == 0)
        {
            throw std::runtime_error("lite.gl scene mirror: " + operation + " has no paths or no path dictionary");
        }
        const ovx_api_result_t created =
            path_dictionary_create_path_list_from_strings(m_dictionary, paths, count, &m_paths);
        if (created.status != OVX_API_SUCCESS || m_paths == OVX_INVALID_PRIMPATH_LIST)
        {
            _release();
            throw std::runtime_error("lite.gl scene mirror: " + operation + " could not create its path list");
        }
        if (ovstage_query_from_path_list(m_stage, m_paths, &m_query) != OVSTAGE_OK ||
            m_query == OVSTAGE_INVALID_QUERY_HANDLE)
        {
            _release();
            throw std::runtime_error("lite.gl scene mirror: " + operation + " could not create its query");
        }
    }
    PathQuery(const PathQuery&) = delete;
    PathQuery& operator=(const PathQuery&) = delete;
    ~PathQuery()
    {
        _release();
    }

    /** @brief The query handle. */
    ovstage_query_handle_t get() const
    {
        return m_query;
    }

private:
    void _release() noexcept
    {
        bool released = true;
        if (m_query != OVSTAGE_INVALID_QUERY_HANDLE)
        {
            released =
                ovr::source::inst_complete(m_stage, ovstage_release_query(m_stage, m_query), "mirror query release");
            m_query = OVSTAGE_INVALID_QUERY_HANDLE;
        }
        // A query whose release did not complete may still read the list; leak the list rather than free it early.
        if (released && m_paths != OVX_INVALID_PRIMPATH_LIST)
        {
            static_cast<void>(path_dictionary_release_path_list_reference(m_dictionary, m_paths));
        }
        m_paths = OVX_INVALID_PRIMPATH_LIST;
    }

    ovstage_instance_t* m_stage;
    path_dictionary_instance_t* m_dictionary;
    ovx_primpath_list_t m_paths = OVX_INVALID_PRIMPATH_LIST;
    ovstage_query_handle_t m_query = OVSTAGE_INVALID_QUERY_HANDLE;
};

/** @brief Delete the prim at @p path from @p stage at @p ordinal. */
void deletePrim(ovstage_instance_t* stage, ovstage_ordinal_t ordinal, const std::string& path)
{
    const ovx_string_t name = ovr::source::to_ovx(path);
    PathQuery query(stage, &name, 1, "deleting " + path);
    complete(stage, ovstage_delete_attributes(stage, query.get(), nullptr, 0, ordinal), "mirror delete " + path);
}

/**
 * @brief Delete the columns @p attributes of the prim at @p path from @p stage at @p ordinal.
 * @details The mirror only adds rows, so a column the scene dropped must be deleted or lite.gl keeps reading it.
 */
void deleteColumns(ovstage_instance_t* stage,
                   ovstage_ordinal_t ordinal,
                   const std::string& path,
                   const std::vector<std::string>& attributes)
{
    if (attributes.empty())
    {
        return;
    }
    const ovx_string_t name = ovr::source::to_ovx(path);
    PathQuery query(stage, &name, 1, "deleting columns of " + path);
    std::vector<ovx_token_or_string_t> names(attributes.size());
    for (size_t index = 0; index < attributes.size(); ++index)
    {
        names[index].token = OVX_INVALID_TOKEN;
        names[index].string = ovr::source::to_ovx(attributes[index]);
    }
    complete(stage, ovstage_delete_attributes(stage, query.get(), names.data(), names.size(), ordinal),
             "mirror delete columns on " + path);
}

/** @brief How an id payload holds its ids. */
enum class IdKind
{
    eTokens,
    ePaths,
    ePathTokenPairs,
};

/** @brief Re-intern the ids of @p source from the source dictionary into the private dictionary. */
std::vector<uint8_t> reinternIds(path_dictionary_instance_t* sourceDictionary,
                                 path_dictionary_instance_t* mirrorDictionary,
                                 const std::vector<uint8_t>& source,
                                 IdKind kind)
{
    if (source.size() % sizeof(uint64_t) != 0)
    {
        throw std::runtime_error("lite.gl scene mirror: an id payload is not a multiple of 8 bytes");
    }
    const size_t count = source.size() / sizeof(uint64_t);
    if (kind == IdKind::ePathTokenPairs && count % 2 != 0)
    {
        throw std::runtime_error("lite.gl scene mirror: a connection payload is not made of path and token pairs");
    }
    std::vector<uint8_t> result(source.size());
    for (size_t index = 0; index < count; ++index)
    {
        const uint64_t id = ovr::source::load_u64_at(source.data() + index * sizeof(uint64_t));
        uint64_t mapped = 0;
        // An empty id stays empty, such as a connection without a property.
        if (id != 0)
        {
            const bool path = kind == IdKind::ePaths || (kind == IdKind::ePathTokenPairs && index % 2 == 0);
            std::string text;
            const bool resolved = path ? ovr::source::dict_path_string(sourceDictionary, ovx_primpath_t{ id }, &text) :
                                         ovr::source::dict_token_string(sourceDictionary, ovx_token_t{ id }, &text);
            if (!resolved)
            {
                throw std::runtime_error("lite.gl scene mirror: an id does not resolve in the source dictionary");
            }
            const ovx_string_t name = ovr::source::to_ovx(text);
            if (path)
            {
                ovx_primpath_t interned = OVX_INVALID_PRIMPATH;
                if (path_dictionary_create_paths_from_strings(mirrorDictionary, &name, 1, &interned).status !=
                        OVX_API_SUCCESS ||
                    interned == OVX_INVALID_PRIMPATH)
                {
                    throw std::runtime_error("lite.gl scene mirror: could not intern the path '" + text + "'");
                }
                mapped = interned.raw_id;
            }
            else
            {
                ovx_token_t interned = OVX_INVALID_TOKEN;
                if (path_dictionary_create_tokens_from_strings(mirrorDictionary, &name, 1, &interned).status !=
                        OVX_API_SUCCESS ||
                    interned == OVX_INVALID_TOKEN)
                {
                    throw std::runtime_error("lite.gl scene mirror: could not intern the token '" + text + "'");
                }
                mapped = interned.raw_id;
            }
        }
        std::memcpy(result.data() + index * sizeof(uint64_t), &mapped, sizeof(mapped));
    }
    return result;
}

/** @brief A column as the private stage stores it: ids re-interned and the element type made writable. */
Column prepareColumn(const std::string& attribute,
                     const Column& column,
                     path_dictionary_instance_t* sourceDictionary,
                     path_dictionary_instance_t* mirrorDictionary)
{
    Column prepared;
    prepared.semantic = column.semantic;
    prepared.isArray = column.isArray;
    if (identityColumn(attribute) || column.semantic == OVSTAGE_SEMANTIC_TOKEN_ID)
    {
        prepared.dtype = DLDataType{ kDLUInt, 64, 1 };
        prepared.bytes = reinternIds(sourceDictionary, mirrorDictionary, column.bytes, IdKind::eTokens);
        return prepared;
    }
    if (column.semantic == OVSTAGE_SEMANTIC_RELATIONSHIP_PATH_ID)
    {
        prepared.dtype = DLDataType{ kDLUInt, 64, 1 };
        prepared.bytes = reinternIds(sourceDictionary, mirrorDictionary, column.bytes, IdKind::ePaths);
        return prepared;
    }
    if (column.semantic == OVSTAGE_SEMANTIC_CONNECTION_PATH_ID)
    {
        prepared.dtype = DLDataType{ kDLUInt, 64, 2 };
        prepared.bytes = reinternIds(sourceDictionary, mirrorDictionary, column.bytes, IdKind::ePathTokenPairs);
        return prepared;
    }
    prepared.bytes = column.bytes;
    prepared.dtype = column.dtype;
    const size_t elementBytes = ovr::source::dl_elem_bytes(prepared.dtype);
    if (elementBytes == 0 || prepared.bytes.size() % elementBytes != 0)
    {
        prepared.dtype = DLDataType{ kDLUInt, 8, 1 };
    }
    return prepared;
}

/** @brief The rows one OVStage write can carry: one attribute with one layout. */
struct BatchKey
{
    std::string attribute;
    DLDataType dtype{};
    ovstage_attribute_semantic_t semantic = OVSTAGE_SEMANTIC_NONE;
    bool isArray = false;
    size_t fixedRowBytes = 0;

    bool operator<(const BatchKey& other) const
    {
        return std::tie(attribute, dtype.code, dtype.bits, dtype.lanes, semantic, isArray, fixedRowBytes) <
               std::tie(other.attribute, other.dtype.code, other.dtype.bits, other.dtype.lanes, other.semantic,
                        other.isArray, other.fixedRowBytes);
    }
};

/** @brief One prim's row of a batch. */
struct BatchRow
{
    std::string path;
    std::vector<uint8_t> bytes;
};

using BatchRows = std::vector<BatchRow>;
using Batches = std::map<BatchKey, BatchRows>;

/** @brief Add @p column of the prim at @p path to @p batches. */
void addBatch(Batches* batches, const std::string& path, const std::string& attribute, Column column)
{
    BatchKey key;
    key.attribute = attribute;
    key.dtype = column.dtype;
    key.semantic = column.semantic;
    key.isArray = column.isArray;
    key.fixedRowBytes = column.isArray ? 0 : column.bytes.size();
    (*batches)[std::move(key)].push_back(BatchRow{ path, std::move(column.bytes) });
}

/** @brief Add the world matrix of the prim at @p path to @p batches, as its local and its world transform. */
void addWorldBatch(Batches* batches, const std::string& path, const Matrix& world)
{
    for (const char* attribute : { g_kLocalMatrix, g_kWorldMatrix })
    {
        Column column;
        column.bytes.resize(sizeof(world));
        std::memcpy(column.bytes.data(), world.data(), sizeof(world));
        column.dtype = DLDataType{ kDLFloat, 64, 16 };
        column.semantic = OVSTAGE_SEMANTIC_MATRIX;
        addBatch(batches, path, attribute, std::move(column));
    }
}

/** @brief Write the rows of one batch into @p stage at @p ordinal. */
void writeBatch(ovstage_instance_t* stage, ovstage_ordinal_t ordinal, const BatchKey& key, const BatchRows& rows)
{
    if (rows.empty())
    {
        return;
    }
    const size_t elementBytes = ovr::source::dl_elem_bytes(key.dtype);
    if (rows.size() > std::numeric_limits<uint32_t>::max() || elementBytes == 0)
    {
        throw std::runtime_error("lite.gl scene mirror: invalid batch for " + key.attribute);
    }
    std::vector<ovx_string_t> names(rows.size());
    for (size_t index = 0; index < rows.size(); ++index)
    {
        names[index] = ovr::source::to_ovx(rows[index].path);
    }
    PathQuery query(stage, names.data(), names.size(), "writing " + key.attribute);

    std::vector<uint8_t> fixedBytes;
    std::vector<DLTensor> tensors;
    std::vector<std::array<int64_t, 2>> shapes;
    if (key.isArray)
    {
        // One tensor per prim; a single row is written as a [1, n] tensor.
        tensors.resize(rows.size());
        shapes.resize(rows.size());
        for (size_t index = 0; index < rows.size(); ++index)
        {
            const auto& bytes = rows[index].bytes;
            if (bytes.size() % elementBytes != 0 ||
                bytes.size() / elementBytes > static_cast<size_t>(std::numeric_limits<int64_t>::max()))
            {
                throw std::runtime_error("lite.gl scene mirror: an array row of " + key.attribute + " is malformed");
            }
            DLTensor& tensor = tensors[index];
            tensor.data = bytes.empty() ? nullptr : const_cast<uint8_t*>(bytes.data());
            tensor.device = DLDevice{ kDLCPU, 0 };
            tensor.dtype = key.dtype;
            const auto elements = static_cast<int64_t>(bytes.size() / elementBytes);
            if (rows.size() == 1)
            {
                tensor.ndim = 2;
                shapes[index] = { 1, elements };
            }
            else
            {
                tensor.ndim = 1;
                shapes[index] = { elements, 0 };
            }
            tensor.shape = shapes[index].data();
        }
    }
    else
    {
        if (key.fixedRowBytes == 0 || key.fixedRowBytes % elementBytes != 0 ||
            key.fixedRowBytes > std::numeric_limits<size_t>::max() / rows.size())
        {
            throw std::runtime_error("lite.gl scene mirror: a fixed row of " + key.attribute + " has an invalid extent");
        }
        fixedBytes.reserve(key.fixedRowBytes * rows.size());
        for (const BatchRow& row : rows)
        {
            if (row.bytes.size() != key.fixedRowBytes)
            {
                throw std::runtime_error("lite.gl scene mirror: a fixed row of " + key.attribute + " changed size");
            }
            fixedBytes.insert(fixedBytes.end(), row.bytes.begin(), row.bytes.end());
        }
        tensors.resize(1);
        shapes.resize(1);
        DLTensor& tensor = tensors[0];
        tensor.data = fixedBytes.data();
        tensor.device = DLDevice{ kDLCPU, 0 };
        tensor.dtype = key.dtype;
        const auto rowElements = static_cast<int64_t>(key.fixedRowBytes / elementBytes);
        if (rowElements == 1)
        {
            tensor.ndim = 1;
            shapes[0] = { static_cast<int64_t>(rows.size()), 0 };
        }
        else
        {
            tensor.ndim = 2;
            shapes[0] = { static_cast<int64_t>(rows.size()), rowElements };
        }
        tensor.shape = shapes[0].data();
    }

    ovstage_write_data_t write{};
    write.tensors = tensors.data();
    write.tensor_count = static_cast<uint32_t>(tensors.size());
    write.semantic = key.semantic;
    write.is_array = key.isArray;
    ovx_token_or_string_t attribute{};
    attribute.token = OVX_INVALID_TOKEN;
    attribute.string = ovr::source::to_ovx(key.attribute);
    complete(stage, ovstage_write_attribute(stage, query.get(), attribute, ordinal, write, OVSTAGE_PRIM_MODE_UPSERT),
             "mirror write of " + key.attribute);
}

/** @brief Write every batch of @p batches into @p stage at @p ordinal. */
void writeBatches(ovstage_instance_t* stage, ovstage_ordinal_t ordinal, const Batches& batches)
{
    for (const auto& [key, rows] : batches)
    {
        writeBatch(stage, ordinal, key, rows);
    }
}

/** @brief Copy a source value into a mirrored column. */
Column copyColumn(const ovr::source::ColumnValueView& value)
{
    Column column;
    const auto bytes = value.bytes();
    column.bytes.assign(bytes.begin(), bytes.end());
    column.dtype = value.dtype;
    column.semantic = value.semantic;
    column.isArray = value.is_array;
    return column;
}

/**
 * @brief The prim's own world matrix as the provider core's renderers read it, if it has one.
 * @details The context's resolved worlds come first, then the snapshot's "omni:fabric:worldMatrix", then its
 * "worldMatrix", as read_world_matrix in the provider's collection attributes takes them. The resolved worlds are the
 * core's transform graph, which also drives direct publication; journal and direct steps leave the snapshot's world
 * columns behind them.
 */
std::optional<Matrix> ownWorld(const ovr::source::SceneReadContext& context, const std::string& path)
{
    if (const auto* world = context.resolvedWorld(path))
    {
        return *world;
    }
    // As read_world_matrix: the first spelling present decides; a malformed one places the prim at the origin.
    for (const char* name : { g_kWorldMatrix, "worldMatrix" })
    {
        std::optional<ovr::source::ColumnValueView> value;
        try
        {
            value = context.snapshotValue(path, name);
        }
        catch (const std::exception&)
        {
            // The snapshot did not acquire this column for this prim; it is absent.
        }
        if (!value || value->deleted)
        {
            continue;
        }
        Matrix world = ovr::scene::identity();
        if (value->bytes().size() >= sizeof(Matrix))
        {
            std::memcpy(world.data(), value->bytes().data(), sizeof(world));
        }
        return world;
    }
    return std::nullopt;
}

/** @brief The prim's world matrix as the provider core's renderers read it; a prim without one is at the origin. */
Matrix worldOf(const ovr::source::SceneReadContext& context, const std::string& path)
{
    return ownWorld(context, path).value_or(ovr::scene::identity());
}

/**
 * @brief The world matrix of a mirrored prim, composing a logical instance path without a world of its own.
 * @details OVStage derives a world for each drawn instance proxy from the proxy's own transform inputs, so the proxy
 * follows its own pose and its instance's ancestors, as lite.vk places it, and not later edits of its prototype's
 * prims. A logical path without a world, such as a light below an instance, takes its backing prim's transform
 * relative to the prototype, applied in the instance's world, so it still follows its prototype's edits.
 */
Matrix worldOf(const ovr::source::SceneReadContext& context,
               const std::map<std::string, SceneMirror::Placement>& placements,
               const std::string& path)
{
    if (auto own = ownWorld(context, path))
    {
        return *own;
    }
    if (const auto placement = placements.find(path); placement != placements.end())
    {
        if (auto placed = placeInstance(worldOf(context, placement->second.backing),
                                        worldOf(context, placement->second.prototype),
                                        worldOf(context, placement->second.instance)))
        {
            return *placed;
        }
    }
    // A logical path below a singular prototype, or a prim without a world, is at the origin.
    return ovr::scene::identity();
}

/**
 * @brief Copy the complete snapshot of @p context, with native instances expanded into their logical paths.
 * @details Leaves out transforms, which the mirror writes as worlds, and columns lite.gl never reads.
 */
View buildView(const ovr::source::SceneReadContext& context,
               path_dictionary_instance_t* dictionary,
               std::map<std::string, SceneMirror::Placement>* logicalPaths)
{
    logicalPaths->clear();
    View view;
    ovr::source::visitSnapshotRecords(
        context,
        [&](const std::string& path, const auto& columns)
        {
            auto& target = view[path];
            for (const auto& entry : columns)
            {
                if (entry.second.deleted || unmirrored(entry.first) || exemptMetadata(columns, dictionary, entry.first))
                {
                    continue;
                }
                target.emplace(entry.first, copyColumn(entry.second));
            }
        });

    const auto* instances = context.nativeInstances();
    if (!instances)
    {
        return view;
    }
    std::vector<std::pair<std::string, std::string>> placements;
    if (!instances->membership_signature(&placements))
    {
        throw std::runtime_error("lite.gl scene mirror: invalid native instance identities");
    }
    for (const auto& [prototype, instance] : placements)
    {
        if (instance.empty())
        {
            continue;
        }
        // Copy the prototype's rows first: the expansion below inserts into the same view.
        std::vector<std::pair<std::string, std::map<std::string, Column>>> prototypeRows;
        for (auto row = view.lower_bound(prototype); row != view.end(); ++row)
        {
            if (row->first != prototype &&
                !(row->first.size() > prototype.size() && row->first.compare(0, prototype.size(), prototype) == 0 &&
                  row->first[prototype.size()] == '/'))
            {
                break;
            }
            prototypeRows.push_back(*row);
        }
        for (const auto& [backing, columns] : prototypeRows)
        {
            const std::string path = instance + backing.substr(prototype.size());
            if (path != instance)
            {
                (*logicalPaths)[path] = SceneMirror::Placement{ instance, backing, prototype };
            }
            auto& target = view[path];
            for (const auto& [attribute, value] : columns)
            {
                // The instance's own opinions win, except its type, which the prototype defines.
                if (attribute == "_protoPath" || attribute == "_isSceneGraphInstancingRoot" ||
                    (attribute != g_kPrimType && target.count(attribute)))
                {
                    continue;
                }
                Column copied = value;
                const bool relationship = copied.semantic == OVSTAGE_SEMANTIC_RELATIONSHIP_PATH_ID;
                const bool connection = copied.semantic == OVSTAGE_SEMANTIC_CONNECTION_PATH_ID;
                if (relationship || connection)
                {
                    // Targets inside the prototype move with the instance.
                    const size_t tupleBytes = sizeof(uint64_t) * (connection ? 2 : 1);
                    if (copied.bytes.size() % tupleBytes != 0)
                    {
                        throw std::runtime_error("lite.gl scene mirror: invalid instance relationship tuple");
                    }
                    for (size_t offset = 0; offset < copied.bytes.size(); offset += tupleBytes)
                    {
                        const auto identifier = ovr::source::load_u64_at(copied.bytes.data() + offset);
                        if (!identifier)
                        {
                            continue;
                        }
                        std::string targetPath;
                        if (!ovr::source::dict_path_string(dictionary, ovx_primpath_t{ identifier }, &targetPath))
                        {
                            throw std::runtime_error("lite.gl scene mirror: unresolvable instance relationship target");
                        }
                        targetPath = instances->remap_target(path, targetPath);
                        const ovx_string_t name{ targetPath.data(), targetPath.size() };
                        ovx_primpath_t remapped = OVX_INVALID_PRIMPATH;
                        if (path_dictionary_create_paths_from_strings(dictionary, &name, 1, &remapped).status !=
                            OVX_API_SUCCESS)
                        {
                            throw std::runtime_error("lite.gl scene mirror: unresolvable logical instance path");
                        }
                        std::memcpy(copied.bytes.data() + offset, &remapped, sizeof(remapped));
                    }
                }
                target[attribute] = std::move(copied);
            }
        }
    }
    // The private stage is not a populated USD stage: hide the physical prototype roots so lite.gl does not draw them
    // as unplaced geometry beside their instances.
    const std::string invisible = "invisible";
    const ovx_string_t invisibleName{ invisible.data(), invisible.size() };
    ovx_token_t invisibleToken = OVX_INVALID_TOKEN;
    if (!placements.empty() &&
        path_dictionary_create_tokens_from_strings(dictionary, &invisibleName, 1, &invisibleToken).status !=
            OVX_API_SUCCESS)
    {
        throw std::runtime_error("lite.gl scene mirror: could not intern prototype visibility");
    }
    for (const auto& [prototype, instance] : placements)
    {
        if (!instance.empty())
        {
            continue;
        }
        auto& hidden = view[prototype]["visibility"];
        hidden.bytes.resize(sizeof(invisibleToken));
        std::memcpy(hidden.bytes.data(), &invisibleToken, sizeof(invisibleToken));
        hidden.dtype = { kDLUInt, 64, 1 };
        hidden.semantic = OVSTAGE_SEMANTIC_TOKEN_ID;
        hidden.isArray = false;
    }
    return view;
}

/** @brief The source dictionary of @p context; throws when it has none. */
path_dictionary_instance_t* sourceDictionary(const ovr::source::SceneReadContext& context)
{
    auto* source = context.sourceStage();
    auto* dictionary = source ? ovstage_get_path_dictionary(source) : nullptr;
    if (!dictionary)
    {
        throw std::runtime_error("lite.gl scene mirror: the scene inputs have no source stage dictionary");
    }
    return dictionary;
}

} // namespace

SceneMirror::~SceneMirror()
{
    destroy();
}

void SceneMirror::create(const char* name)
{
    destroy();
    m_name = name ? name : "";
    ovstage_instance_desc_t description{};
    description.name = m_name.c_str();
    if (ovstage_create_instance(&description, &m_stage) != OVSTAGE_OK || !m_stage)
    {
        m_stage = nullptr;
        throw std::runtime_error("lite.gl scene mirror: could not create the private OVStage instance");
    }
}

ovstage_instance_t* SceneMirror::recreate()
{
    ovstage_instance_t* replacement = nullptr;
    ovstage_instance_desc_t description{};
    description.name = m_name.c_str();
    if (ovstage_create_instance(&description, &replacement) != OVSTAGE_OK || !replacement)
    {
        throw std::runtime_error("lite.gl scene mirror: could not create the private OVStage instance");
    }
    ovstage_instance_t* previous = std::exchange(m_stage, replacement);
    m_ordinal = 0;
    m_undescribed = false;
    m_columns.clear();
    reset();
    return previous;
}

void SceneMirror::destroyInstance(ovstage_instance_t* instance) noexcept
{
    if (instance)
    {
        static_cast<void>(ovstage_destroy_instance(instance));
    }
}

void SceneMirror::destroy() noexcept
{
    destroyInstance(std::exchange(m_stage, nullptr));
    m_ordinal = 0;
    m_undescribed = false;
    m_columns.clear();
    reset();
}

void SceneMirror::reset()
{
    m_valid = false;
    m_source = nullptr;
    m_view.clear();
    m_worlds.clear();
    m_kinds.clear();
    m_placements.clear();
    m_mirroredPrims = 0;
}

ovstage_ordinal_t SceneMirror::_nextOrdinal()
{
    if (m_ordinal == std::numeric_limits<ovstage_ordinal_t>::max())
    {
        throw std::runtime_error("lite.gl scene mirror: the private ordinal space is exhausted");
    }
    return ++m_ordinal;
}

void SceneMirror::_seal(ovstage_ordinal_t ordinal)
{
    ovstage_write_floor_desc_t floor{};
    floor.ordinal = ordinal;
    floor.scope = OVSTAGE_SCOPE_ALL;
    complete(m_stage, ovstage_advance_write_floor(m_stage, &floor), "mirror seal");
}

SceneMirror::PrimKind SceneMirror::_kindOf(const std::map<std::string, Column>& columns,
                                           path_dictionary_instance_t* dictionary) const
{
    const auto type = columns.find(g_kPrimType);
    std::string name;
    if (type == columns.end() || type->second.bytes.size() != sizeof(uint64_t) ||
        !ovr::source::dict_token_string(dictionary, ovr::source::load_u64_at(type->second.bytes.data()), &name))
    {
        return PrimKind::eOther;
    }
    if (name == "Shader" || name == "Material" || name == "NodeGraph")
    {
        return PrimKind::eMaterial;
    }
    if (name.size() >= 5 && name.compare(name.size() - 5, 5, "Light") == 0)
    {
        return PrimKind::eLight;
    }
    if (name == "PointInstancer")
    {
        return PrimKind::eInstancer;
    }
    if (name == "BasisCurves" || name == "NurbsCurves" || name == "HermiteCurves")
    {
        return PrimKind::eCurves;
    }
    if (name == "Camera" || name == "RenderProduct" || name == "RenderVar" || name == "RenderSettings")
    {
        return PrimKind::ePassive;
    }
    return PrimKind::eOther;
}

std::optional<SceneMirror::Matrix> placeInstance(const SceneMirror::Matrix& backing,
                                                 const SceneMirror::Matrix& prototype,
                                                 const SceneMirror::Matrix& instance)
{
    SceneMirror::Matrix inverse{};
    try
    {
        inverse = ovr::scene::inverse(prototype);
    }
    catch (const std::runtime_error&)
    {
        // ovr::scene::inverse refuses singular and non-finite matrices.
        return std::nullopt;
    }
    return ovr::scene::product(ovr::scene::product(backing, inverse), instance);
}

bool SceneMirror::supportsDirectTransforms() const
{
    // lite.gl's indexed transform update refuses curves and point instances. Meshes the mirror expands from native
    // instances are posed from their placements' nodes (DirectBindings).
    return m_valid && std::none_of(m_kinds.begin(), m_kinds.end(),
                                   [](const auto& entry)
                                   { return entry.second == PrimKind::eInstancer || entry.second == PrimKind::eCurves; });
}

std::vector<std::string> SceneMirror::getLightPaths() const
{
    std::vector<std::string> paths;
    for (const auto& [path, kind] : m_kinds)
    {
        if (kind == PrimKind::eLight)
        {
            paths.push_back(path);
        }
    }
    return paths;
}

const SceneMirror::Matrix* SceneMirror::findWorld(const std::string& path) const
{
    const auto found = m_worlds.find(path);
    return found == m_worlds.end() ? nullptr : &found->second;
}

void SceneMirror::_classifyChange(PrimKind kind, const std::string& path, const std::string& name, MirrorUpdate* update)
{
    const bool input = name.rfind("inputs:", 0) == 0;
    if (identityColumn(name))
    {
        // A prim that changes its type or schemas is a different prim to lite.gl.
        update->geometry = true;
        return;
    }
    if (kind == PrimKind::ePassive || (kind == PrimKind::eLight && input))
    {
        // lite.gl reads no camera from the stage, and its transform refresh re-reads every light and the dome.
        return;
    }
    if (kind == PrimKind::eMaterial && input)
    {
        update->materials = true;
        return;
    }
    if (kind == PrimKind::eOther && name == "primvars:displayColor")
    {
        // A mesh without a bound material takes its base color from displayColor, which a material refresh of that
        // mesh re-reads; a mesh with one ignores it.
        update->colorPaths.push_back(path);
        return;
    }
    update->geometry = true;
}

size_t SceneMirror::_countMirroredPrims(const View& view)
{
    return static_cast<size_t>(std::count_if(
        view.begin(), view.end(), [](const auto& entry) { return entry.first != "/" && !entry.second.empty(); }));
}

bool SceneMirror::_patchScene(const ovr::source::SceneReadContext& context,
                              path_dictionary_instance_t* dictionary,
                              path_dictionary_instance_t* mirrorDictionary,
                              MirrorUpdate* update)
{
    // Compare the snapshot with the retained values in place, copying only what changed. Any prim or column that
    // appears, disappears or changes its layout leaves the comparison to the restructuring path, before any write.
    View changed;
    std::vector<std::pair<std::string, Matrix>> worlds;
    size_t seen = 0;
    bool structural = false;
    ovr::source::visitSnapshotRecords(
        context,
        [&](const std::string& path, const auto& columns)
        {
            if (structural || path == "/")
            {
                return;
            }
            const auto retained = m_view.find(path);
            size_t matched = 0;
            for (const auto& entry : columns)
            {
                const std::string& name = entry.first;
                const auto& value = entry.second;
                if (value.deleted || unmirrored(name) || exemptMetadata(columns, dictionary, name))
                {
                    continue;
                }
                if (retained == m_view.end())
                {
                    structural = true;
                    return;
                }
                const auto old = retained->second.find(name);
                if (old == retained->second.end() || !sameLayout(old->second, value))
                {
                    structural = true;
                    return;
                }
                // A prim that changes its type or schemas changes kind; only the restructuring path reclassifies it.
                if (identityColumn(name) && !equalBytes(value, old->second))
                {
                    structural = true;
                    return;
                }
                ++matched;
                const auto bytes = value.bytes();
                if (bytes.size() == old->second.bytes.size() &&
                    (bytes.empty() || std::memcmp(bytes.data(), old->second.bytes.data(), bytes.size()) == 0))
                {
                    continue;
                }
                const auto kind = m_kinds.find(path);
                _classifyChange(kind == m_kinds.end() ? PrimKind::eOther : kind->second, path, name, update);
                changed[path][name] = copyColumn(value);
            }
            if (retained == m_view.end() || retained->second.empty())
            {
                // A prim with no mirrored columns stays out of the mirror; one that lost them all leaves it.
                structural = matched != 0;
                return;
            }
            if (matched != retained->second.size())
            {
                structural = true;
                return;
            }
            ++seen;
            const auto world = m_worlds.find(path);
            const Matrix current = worldOf(context, path);
            if (world == m_worlds.end() || world->second != current)
            {
                worlds.emplace_back(path, current);
            }
        });
    if (structural || seen != m_mirroredPrims)
    {
        *update = MirrorUpdate{};
        return false;
    }
    update->worlds = worlds.size();
    _commit(changed, worlds, dictionary, mirrorDictionary, update);
    if (profiling() && update->written)
    {
        std::fprintf(stderr, "LITEGLSCENE mirror=%s columns=%zu worlds=%zu deleted=0\n",
                     update->columns ? "columns" : "worlds", update->columns, update->worlds);
    }
    return true;
}

void SceneMirror::_commit(View& changed,
                          const std::vector<std::pair<std::string, Matrix>>& worlds,
                          path_dictionary_instance_t* dictionary,
                          path_dictionary_instance_t* mirrorDictionary,
                          MirrorUpdate* update)
{
    update->ordinal = m_ordinal;
    Batches data;
    for (const auto& [path, columns] : changed)
    {
        for (const auto& [name, column] : columns)
        {
            addBatch(&data, path, name, prepareColumn(name, column, dictionary, mirrorDictionary));
            ++update->columns;
        }
    }
    for (const auto& [path, world] : worlds)
    {
        addWorldBatch(&data, path, world);
    }
    if (data.empty())
    {
        return;
    }
    // A failed write leaves rows the retained values do not describe; the next mirrorScene() rewrites them all.
    m_valid = false;
    const ovstage_ordinal_t ordinal = _nextOrdinal();
    writeBatches(m_stage, ordinal, data);
    _seal(ordinal);
    for (auto& [path, columns] : changed)
    {
        auto& target = m_view[path];
        for (auto& [name, column] : columns)
        {
            target[name] = std::move(column);
        }
    }
    for (const auto& [path, world] : worlds)
    {
        m_worlds[path] = world;
    }
    m_valid = true;
    update->ordinal = ordinal;
    update->written = true;
}

MirrorUpdate SceneMirror::mirrorScene(const ovr::source::SceneReadContext& context)
{
    if (!m_stage)
    {
        throw std::runtime_error("lite.gl scene mirror: the private stage is not created");
    }
    if (!context.hasCompleteSnapshot())
    {
        throw std::runtime_error("lite.gl scene mirror: the scene inputs hold no complete snapshot");
    }
    auto* dictionary = sourceDictionary(context);
    auto* mirrorDictionary = ovstage_get_path_dictionary(m_stage);
    if (!mirrorDictionary)
    {
        throw std::runtime_error("lite.gl scene mirror: the private stage has no path dictionary");
    }
    // Compare against the retained values only when they describe the private stage and the same source.
    const bool compare = m_valid && m_source == context.sourceStage();
    const auto* instances = context.nativeInstances();
    if (compare && !(instances && instances->has_instances()))
    {
        MirrorUpdate patched;
        if (_patchScene(context, dictionary, mirrorDictionary, &patched))
        {
            return patched;
        }
    }
    m_valid = false;

    std::map<std::string, Placement> placements;
    View view = buildView(context, dictionary, &placements);
    MirrorUpdate update;
    Batches identity;
    Batches data;
    std::map<std::string, std::set<std::string>> live;
    std::map<std::string, Matrix> worlds;
    std::map<std::string, PrimKind> kinds;
    // Whether prims or columns appeared, disappeared or changed their layout.
    bool structural = !compare;
    for (const auto& [path, columns] : view)
    {
        if (path == "/" || columns.empty())
        {
            continue;
        }
        const auto retained = compare ? m_view.find(path) : m_view.end();
        const bool known = retained != m_view.end();
        structural |= !known;
        const auto previous = m_columns.find(path);
        const PrimKind kind = _kindOf(columns, dictionary);
        auto& names = live[path];
        // lite.gl reads no camera or render settings from the stage, so their rows never change its scene.
        const bool passive = kind == PrimKind::ePassive;
        update.geometry |= !known && !passive;
        for (const auto& [name, column] : columns)
        {
            names.insert(name);
            if (known)
            {
                const auto old = retained->second.find(name);
                const bool same = old != retained->second.end() && sameLayout(old->second, column) &&
                                  old->second.bytes == column.bytes;
                if (same)
                {
                    continue;
                }
                if (old == retained->second.end() || !sameLayout(old->second, column))
                {
                    structural = true;
                    update.geometry |= !passive;
                }
                else
                {
                    _classifyChange(kind, path, name, &update);
                }
            }
            addBatch(identityColumn(name) ? &identity : &data, path, name,
                     prepareColumn(name, column, dictionary, mirrorDictionary));
            ++update.columns;
        }
        const Matrix world = worldOf(context, placements, path);
        const auto oldWorld = known ? m_worlds.find(path) : m_worlds.end();
        if (oldWorld == m_worlds.end() || oldWorld->second != world)
        {
            addWorldBatch(&data, path, world);
            ++update.worlds;
        }
        if (previous == m_columns.end() || !previous->second.count(g_kResetXformStack))
        {
            Column reset;
            reset.bytes = { 1 };
            reset.dtype = { kDLBool, 8, 1 };
            addBatch(&data, path, g_kResetXformStack, std::move(reset));
        }
        names.insert(g_kLocalMatrix);
        names.insert(g_kWorldMatrix);
        names.insert(g_kResetXformStack);
        worlds.emplace(path, world);
        kinds.emplace(path, kind);
    }

    // Columns and prims the private stage holds that the scene no longer has.
    std::vector<std::pair<std::string, std::vector<std::string>>> deadColumns;
    std::vector<std::string> deadPrims;
    for (const auto& [path, previous] : m_columns)
    {
        const auto current = live.find(path);
        const auto kind = m_kinds.find(path);
        const bool passive = kind != m_kinds.end() && kind->second == PrimKind::ePassive;
        if (current == live.end())
        {
            deadPrims.push_back(path);
            update.geometry |= !passive;
            continue;
        }
        std::vector<std::string> dead;
        for (const auto& attribute : previous)
        {
            if (!identityColumn(attribute) && !current->second.count(attribute))
            {
                dead.push_back(attribute);
            }
        }
        if (!dead.empty())
        {
            deadColumns.emplace_back(path, std::move(dead));
            update.geometry |= !passive;
        }
    }
    structural |= !deadColumns.empty() || !deadPrims.empty();

    if (identity.empty() && data.empty() && deadColumns.empty() && deadPrims.empty())
    {
        update.ordinal = m_ordinal;
        m_view = std::move(view);
        m_mirroredPrims = _countMirroredPrims(m_view);
        m_worlds = std::move(worlds);
        m_kinds = std::move(kinds);
        m_placements = std::move(placements);
        m_source = context.sourceStage();
        m_valid = true;
        return update;
    }

    if (profiling())
    {
        // "full" rewrites or restructures the mirror; "columns" patches values of the rows it holds.
        const char* mode = structural ? "full" : update.columns ? "columns" : nullptr;
        if (mode)
        {
            std::fprintf(stderr, "LITEGLSCENE mirror=%s columns=%zu worlds=%zu deleted=%zu\n", mode, update.columns,
                         update.worlds, deadPrims.size());
        }
        else
        {
            std::fprintf(stderr, "LITEGLSCENE mirror=worlds worlds=%zu\n", update.worlds);
        }
    }
    // Until the update completes, the private stage may hold rows the mirror does not record.
    m_undescribed = true;
    const ovstage_ordinal_t ordinal = _nextOrdinal();
    // Identity rows first, so every value row writes into a typed prim.
    writeBatches(m_stage, ordinal, identity);
    writeBatches(m_stage, ordinal, data);
    for (const auto& [path, dead] : deadColumns)
    {
        deleteColumns(m_stage, ordinal, path, dead);
    }
    for (const auto& path : deadPrims)
    {
        deletePrim(m_stage, ordinal, path);
    }
    _seal(ordinal);

    m_undescribed = false;
    m_columns = std::move(live);
    m_view = std::move(view);
    m_mirroredPrims = _countMirroredPrims(m_view);
    m_worlds = std::move(worlds);
    m_kinds = std::move(kinds);
    m_placements = std::move(placements);
    m_source = context.sourceStage();
    m_valid = true;
    update.ordinal = ordinal;
    update.written = true;
    return update;
}

MirrorUpdate SceneMirror::refresh(const ovr::source::SceneReadContext& context,
                                  const char* const* paths,
                                  size_t count,
                                  RefreshScope scope)
{
    MirrorUpdate update;
    update.ordinal = m_ordinal;
    const auto rebuild = [&](std::string reason)
    {
        update.rebuild = true;
        update.reason = std::move(reason);
        return update;
    };
    if (!m_stage)
    {
        throw std::runtime_error("lite.gl scene mirror: the private stage is not created");
    }
    if (!m_valid || m_source != context.sourceStage())
    {
        return rebuild("the mirror does not hold this source's scene");
    }
    if (!context.hasCompleteSnapshot())
    {
        return rebuild("the scene inputs hold no complete snapshot");
    }
    auto* dictionary = sourceDictionary(context);
    auto* mirrorDictionary = ovstage_get_path_dictionary(m_stage);
    if (!mirrorDictionary)
    {
        throw std::runtime_error("lite.gl scene mirror: the private stage has no path dictionary");
    }

    std::vector<std::string> candidates;
    if (paths)
    {
        candidates.reserve(count);
        for (size_t index = 0; index < count; ++index)
        {
            if (paths[index])
            {
                candidates.emplace_back(paths[index]);
            }
        }
    }
    for (const auto& [path, kind] : m_kinds)
    {
        if ((scope == RefreshScope::eMaterials && kind == PrimKind::eMaterial) ||
            (scope == RefreshScope::eLightsAndInstancers && (kind == PrimKind::eLight || kind == PrimKind::eInstancer)))
        {
            candidates.push_back(path);
        }
    }
    std::sort(candidates.begin(), candidates.end());
    candidates.erase(std::unique(candidates.begin(), candidates.end()), candidates.end());

    // Instanced copies of a prototype's values cannot be refreshed one path at a time.
    const auto* instances = context.nativeInstances();
    const bool instanced = instances && instances->has_instances();
    View changed;
    ovr::source::SnapshotRecordReader reader(context, candidates.size());
    for (const auto& path : candidates)
    {
        if (path == "/")
        {
            continue;
        }
        const auto retained = m_view.find(path);
        const auto current = reader.find(path);
        if (!current)
        {
            // Logical instance paths have no records of their own; their values follow their prototype's.
            if (retained != m_view.end() && !(instanced && instances->backing_path(path) != path))
            {
                return rebuild("the prim " + path + " was removed");
            }
            continue;
        }
        size_t matched = 0;
        for (const auto& entry : *current)
        {
            const std::string& name = entry.first;
            const auto& value = entry.second;
            if (value.deleted || unmirrored(name) || exemptMetadata(*current, dictionary, name))
            {
                continue;
            }
            if (retained == m_view.end())
            {
                return rebuild("the prim " + path + " is new");
            }
            const auto old = retained->second.find(name);
            if (old == retained->second.end())
            {
                return rebuild("the column " + path + "." + name + " is new");
            }
            ++matched;
            if (!sameLayout(old->second, value))
            {
                return rebuild("the column " + path + "." + name + " changed its layout");
            }
            if (identityColumn(name) && !equalBytes(value, old->second))
            {
                return rebuild("the prim " + path + " changed its type or schemas");
            }
            const auto bytes = value.bytes();
            if (bytes.size() == old->second.bytes.size() &&
                (bytes.empty() || std::memcmp(bytes.data(), old->second.bytes.data(), bytes.size()) == 0))
            {
                continue;
            }
            if (instanced)
            {
                return rebuild("a value of the instanced scene changed");
            }
            const auto kind = m_kinds.find(path);
            _classifyChange(kind == m_kinds.end() ? PrimKind::eOther : kind->second, path, name, &update);
            changed[path][name] = copyColumn(value);
        }
        // Instance paths also hold the columns they inherit from their prototype.
        if (retained != m_view.end() && !instanced && matched != retained->second.size())
        {
            return rebuild("a column of " + path + " was removed");
        }
    }
    // A prim's world changes when any ancestor moves, so compare every mirrored world.
    std::vector<std::pair<std::string, Matrix>> worlds;
    for (const auto& [path, world] : m_worlds)
    {
        const Matrix current = worldOf(context, m_placements, path);
        if (current != world)
        {
            worlds.emplace_back(path, current);
        }
    }
    update.worlds = worlds.size();
    _commit(changed, worlds, dictionary, mirrorDictionary, &update);
    if (profiling() && update.written)
    {
        // In-place refreshes report as "refresh"; mirrorScene reports complete-snapshot updates as "mirror".
        std::fprintf(stderr, "LITEGLSCENE refresh columns=%zu worlds=%zu\n", update.columns, update.worlds);
    }
    return update;
}

} // namespace adapter
} // namespace gl
} // namespace lite
} // namespace rendering
} // namespace isaacsim
