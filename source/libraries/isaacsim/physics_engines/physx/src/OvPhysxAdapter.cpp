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

#include "OvPhysxAdapter.hpp"

#include "OvPhysxContactReports.hpp"
#include "OvPhysxOutputWrites.hpp"
#include "OvPhysxStageQueries.hpp"
#include "OvPhysxTasks.hpp"
#include "tensors/OvPhysxSession.hpp"

#include <dlpack/dlpack.h>
#include <foundation/PxConstructor.h>
#include <foundation/PxMat33.h>
#include <foundation/PxMat44.h>
#include <foundation/PxQuat.h>
#include <foundation/PxTransform.h>
#include <foundation/PxVec3.h>
#include <foundation/PxVec4.h>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/common/logging/details/LogMacros.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/common/ovstage/ReadColumn.hpp>
#include <isaacsim/common/ovstage/TransformJournalWriter.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/physics/registration/EngineExecution.hpp>
#include <isaacsim/physics/registration/Physics.hpp>
#include <isaacsim/physics/registration/Types.hpp>
#include <isaacsim/physics/registration/simulator/ContactEvent.hpp>
#include <isaacsim/physics/registration/simulator/SceneQuery.hpp>
#include <isaacsim/physics/registration/simulator/Simulation.hpp>
#include <isaacsim/physics/registration/simulator/Simulator.hpp>
#include <isaacsim/physics_engines/physx/Backend.hpp>
#include <ovphysx/ovphysx.h>
#include <ovphysx/ovphysx_attributes.h>
#include <ovphysx/ovphysx_config.h>
#include <ovphysx/ovphysx_export.h>
#include <ovphysx/ovphysx_legacy.h>
#include <ovphysx/ovphysx_legacy_types.h>
#include <ovphysx/ovphysx_types.h>
#include <ovstage/ovstage.h>
#include <ovstage/ovstage_api/ovstage_api_types.h>
#include <ovstage/ovstage_api/ovstage_api_utils.h>
#include <ovx/path_dictionary/path_dictionary_types.h>
#include <ovx/path_dictionary/path_dictionary_utils.h>
#include <ovx/string_types.h>
#include <ovx/types.h>

#include <PxActor.h>
#include <PxRigidActor.h>
#include <PxRigidBody.h>
#include <PxRigidDynamic.h>
#include <PxScene.h>
#include <PxSceneDesc.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <unordered_set>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace physics_engines
{
namespace physx
{

namespace
{

using KinematicActors = std::map<ovx_primpath_t, ::physx::PxRigidDynamic*>;

const isaacsim::common::logging::Logger g_kLogger("isaacsim.physics_engines.physx");

// Process-global lifecycle guard so ovphysx_initialize() / ovphysx_shutdown()
// are called exactly once per process even with multiple OvPhysxAdapter instances.
std::mutex g_lifecycleMutex;
int g_instanceCount{ 0 };
// ovphysx's lifecycle is a single latch (initialize() errors if already set), not a
// refcount. Track whether OUR initialize() set it so we never shut down a lifecycle
// another consumer in this process owns.
bool g_weInitialized{ false };

// OvPhysX retains explicit settings across lifecycles. Remember only values this backend actually set,
// including the empty value that requests a private cache. The live datastore can report a fallback path.
std::optional<std::string> g_cacheDirectorySetByBackend;

/**
 * Read the cooked-collider cache directory setting.
 *
 * @param[out] directory The setting, or no value while it is unset.
 * @return Whether OvPhysX reported the setting or that it is unset.
 */
bool readCacheDirectory(std::optional<std::string>& directory)
{
    // A string getter writes into caller storage and reports the capacity it needs when that is too small.
    std::string storage(256, '\0');
    for (int attempt = 0; attempt < 2; ++attempt)
    {
        ovphysx_config_value_t value{};
        value.type = OVPHYSX_CONFIG_VALUE_STRING;
        value.value.string_value = ovphysx_string_t{ storage.data(), storage.size() };
        const ovphysx_result_t result =
            ovphysx_get_global_config(OVPHYSX_GLOBAL_CONFIG_COOKED_COLLIDER_CACHE_DIRECTORY, &value);
        if (result.status == OVPHYSX_API_NOT_FOUND)
        {
            directory.reset();
            return true;
        }
        if (result.status == OVPHYSX_API_BUFFER_TOO_SMALL)
        {
            storage.assign(value.value.string_value.length, '\0');
            continue;
        }
        if (result.status != OVPHYSX_API_SUCCESS || value.type != OVPHYSX_CONFIG_VALUE_STRING)
        {
            return false;
        }
        directory = std::string(storage.data(), value.value.string_value.length);
        return true;
    }
    return false;
}

/**
 * Return the cooked-collider cache directory to give the OvPhysX runtime.
 *
 * ISAACSIM_PHYSX_CACHE_DIR selects it; an empty or relative value selects none. Otherwise it is ovphysx under the user
 * cache directory, next to other caches such as OVRTX's: $XDG_CACHE_HOME when it is absolute, else %LOCALAPPDATA% on
 * Windows and ~/.cache elsewhere. Variables are read in the platform's native encoding: UTF-16 on Windows, where the
 * narrow environment uses the ANSI code page rather than UTF-8.
 *
 * @return The absolute directory, or an empty path for none.
 */
std::filesystem::path selectedCacheDirectory()
{
#if defined(_WIN32)
    const wchar_t* selected = _wgetenv(L"ISAACSIM_PHYSX_CACHE_DIR");
    const wchar_t* xdgCache = _wgetenv(L"XDG_CACHE_HOME");
    const wchar_t* localAppData = _wgetenv(L"LOCALAPPDATA");
    const std::filesystem::path userCache =
        localAppData && *localAppData ? std::filesystem::path(localAppData) : std::filesystem::path{};
#else
    const char* selected = std::getenv("ISAACSIM_PHYSX_CACHE_DIR");
    const char* xdgCache = std::getenv("XDG_CACHE_HOME");
    const char* home = std::getenv("HOME");
    const std::filesystem::path userCache =
        home && *home ? std::filesystem::path(home) / ".cache" : std::filesystem::path{};
#endif
    if (selected)
    {
        const std::filesystem::path directory(selected);
        return directory.is_absolute() ? directory : std::filesystem::path{};
    }
    // The XDG base directory specification ignores a relative XDG_CACHE_HOME.
    const std::filesystem::path xdg = xdgCache && *xdgCache ? std::filesystem::path(xdgCache) : std::filesystem::path{};
    const std::filesystem::path root = xdg.is_absolute() ? xdg : userCache;
    return root.is_absolute() ? root / "ovphysx" : std::filesystem::path{};
}

/**
 * Give the OvPhysX runtime this backend starts its cooked-collider cache directory.
 *
 * OvPhysX reads the directory when the first instance starts its runtime. Without one it cooks into a private directory
 * that it deletes at shutdown on Linux. A setting the application made is kept across restarts. Otherwise
 * selectedCacheDirectory() decides at each start, and a setting this backend left is cleared when it selects none.
 */
void applyCacheDirectory()
{
    std::optional<std::string> current;
    if (!readCacheDirectory(current))
    {
        return;
    }
    if (current && current != g_cacheDirectorySetByBackend)
    {
        g_cacheDirectorySetByBackend.reset();
        return;
    }
    const std::filesystem::path selected = selectedCacheDirectory();
    if (selected.empty() && !current)
    {
        g_cacheDirectorySetByBackend.reset();
        return;
    }
    // An empty value clears a directory left from an earlier runtime.
    std::string text = selected.u8string();
    const ovphysx_result_t result =
        ovphysx_set_global_config(OVPHYSX_GLOBAL_CONFIG_COOKED_COLLIDER_CACHE_DIRECTORY,
                                  ovphysx_config_value_string(ovphysx_string_t{ text.data(), text.size() }));
    if (result.status == OVPHYSX_API_SUCCESS)
    {
        g_cacheDirectorySetByBackend = std::move(text);
    }
    else
    {
        ISAACSIM_LOG_WARN(g_kLogger, "OvPhysX did not accept the cache directory '{}' (status {}).", text,
                          static_cast<int>(result.status));
    }
}

void initializeGlobalState()
{
    std::lock_guard<std::mutex> lock(g_lifecycleMutex);
    if (g_instanceCount == 0)
    {
#if defined(_WIN32)
        const ovstage_api_status_t status = ovstage_initialize(nullptr);
        if (status != OVSTAGE_OK)
        {
            throw std::runtime_error("ovstage_initialize failed with status " + std::to_string(static_cast<int>(status)));
        }
#endif
        // A non-success status means the latch was already set -- the only failure
        // ovphysx_initialize() documents -- i.e. another consumer owns the lifecycle.
        g_weInitialized = (ovphysx_initialize().status == OVPHYSX_API_SUCCESS);
        // The runtime reads the directory when the adapter creates its first instance, next. A runtime that another
        // consumer started keeps that consumer's setting.
        if (g_weInitialized)
        {
            applyCacheDirectory();
        }
    }
    ++g_instanceCount;
}

void releaseGlobalState()
{
    std::lock_guard<std::mutex> lock(g_lifecycleMutex);
    --g_instanceCount;
    if (g_instanceCount == 0)
    {
        // Only release the latch if we set it; otherwise the consumer that
        // initialized ovphysx still owns it.
        if (g_weInitialized)
        {
            ovphysx_shutdown();
        }
        g_weInitialized = false;
#if defined(_WIN32)
        const ovstage_api_status_t status = ovstage_shutdown();
        if (status != OVSTAGE_OK)
        {
            ISAACSIM_LOG_ERROR(g_kLogger, "ovstage_shutdown failed with status {}", static_cast<int>(status));
        }
#endif
    }
}

void checkResult(const details::TaskResult& result, const char* context)
{
    if (result.status != OVPHYSX_API_SUCCESS)
    {
        throw std::runtime_error(std::string(context) + ": ovphysx error: " + result.error);
    }
}

void checkResult(ovphysx_result_t result, const char* context)
{
    checkResult(details::TaskResult{ result.status, result.status != OVPHYSX_API_SUCCESS ? details::lastError() : "" },
                context);
}

constexpr char g_kWorldMatrixAttribute[] = "omni:fabric:worldMatrix";
// Bodies publish their world pose as a local transform that resets the inherited stack. OVStage derives
// omni:fabric:worldMatrix for the bodies and their descendants from these inputs when the floor advances.
constexpr char g_kLocalMatrixAttribute[] = "omni:xform";
constexpr char g_kResetXformStackAttribute[] = "omni:resetXformStack";

using TransformJournalBatch = isaacsim::common::ovstage::TransformJournalBatch;
using HierarchyComputationModel = isaacsim::physics::registration::HierarchyComputationModel;

ovx_token_or_string_t createAttributeName(const char* name)
{
    ovx_token_or_string_t result{};
    result.token = OVX_INVALID_TOKEN;
    result.string = { name, std::strlen(name) };
    return result;
}

bool completeOvstageOperation(ovstage_instance_t* stage, ovstage_enqueue_result_t enqueue, const char* context)
{
    if (enqueue.status != OVSTAGE_OK)
    {
        ISAACSIM_LOG_ERROR(g_kLogger, "{}: {}", context, ovstage_get_error_string(stage, enqueue.status));
        return false;
    }
    if (enqueue.op_index == OVSTAGE_INVALID_OP_ID)
    {
        return true;
    }

    ovstage_op_wait_result_t waitResult{};
    const ovstage_api_status_t status = ovstage_wait_op(stage, enqueue.op_index, OVSTAGE_TIMEOUT_INFINITE, &waitResult);
    if (status != OVSTAGE_OK)
    {
        ISAACSIM_LOG_ERROR(g_kLogger, "{}: {}", context, ovstage_get_error_string(stage, status));
    }
    for (size_t index = 0; index < waitResult.error_op_id_count; ++index)
    {
        const ovx_string_t error = ovstage_get_last_op_error(stage, waitResult.error_op_ids[index]);
        ISAACSIM_LOG_ERROR(
            g_kLogger, "{}: {}", context, std::string_view(error.ptr ? error.ptr : "", error.ptr ? error.length : 0));
    }
    const ovstage_api_status_t releaseStatus = ovstage_release_op(stage, enqueue.op_index);
    if (releaseStatus != OVSTAGE_OK)
    {
        ISAACSIM_LOG_ERROR(g_kLogger, "Release {}: {}", context, ovstage_get_error_string(stage, releaseStatus));
    }
    return status == OVSTAGE_OK && waitResult.error_op_id_count == 0 && releaseStatus == OVSTAGE_OK;
}

bool getNextOrdinal(ovstage_instance_t* stage, ovstage_ordinal_t& ordinal)
{
    ovstage_ordinal_query_handle_t query = OVSTAGE_INVALID_ORDINAL_QUERY_HANDLE;
    const ovstage_enqueue_result_t enqueue = ovstage_get_attribute_write_floor(stage, {}, &query);
    if (enqueue.status != OVSTAGE_OK || query == OVSTAGE_INVALID_ORDINAL_QUERY_HANDLE)
    {
        ISAACSIM_LOG_ERROR(g_kLogger, "Unable to query the attached OVStage write floor");
        return false;
    }

    ovstage_ordinal_t floor = 0;
    const ovstage_api_status_t fetchStatus = ovstage_fetch_ordinal(stage, query, OVSTAGE_TIMEOUT_INFINITE, &floor);
    const bool queryCompleted = completeOvstageOperation(stage, enqueue, "Query OVStage write floor");
    const bool queryReleased = completeOvstageOperation(
        stage, ovstage_release_ordinal_query(stage, query), "Release OVStage write-floor query");
    if (fetchStatus != OVSTAGE_OK || !queryCompleted || !queryReleased ||
        floor == std::numeric_limits<ovstage_ordinal_t>::max())
    {
        ISAACSIM_LOG_ERROR(g_kLogger, "Unable to fetch a usable attached OVStage write floor");
        return false;
    }
    ordinal = floor + 1;
    return true;
}

bool sealOrdinal(ovstage_instance_t* stage, ovstage_ordinal_t ordinal)
{
    ovstage_write_floor_desc_t description{};
    description.ordinal = ordinal;
    description.scope = OVSTAGE_SCOPE_ALL;
    return completeOvstageOperation(
        stage, ovstage_advance_write_floor(stage, &description), "Advance OVStage write floor");
}

bool isCpuFloatVector(const DLTensor& tensor, uint8_t lanes)
{
    return tensor.data != nullptr && tensor.device.device_type == kDLCPU && tensor.ndim == 1 && tensor.shape != nullptr &&
           tensor.dtype.code == kDLFloat && tensor.dtype.bits == 32 && tensor.dtype.lanes == lanes;
}

const float* getFloatVector(const DLTensor& tensor, size_t index)
{
    const size_t elementBytes = sizeof(float) * tensor.dtype.lanes;
    const int64_t stride = tensor.strides ? tensor.strides[0] : 1;
    const auto* bytes = static_cast<const unsigned char*>(tensor.data) + tensor.byte_offset;
    return reinterpret_cast<const float*>(bytes + index * static_cast<size_t>(stride) * elementBytes);
}

void buildWorldMatrix(const float* position, const float* orientation, const double* scale, double* matrix)
{
    const double x = orientation[0];
    const double y = orientation[1];
    const double z = orientation[2];
    const double w = orientation[3];
    const double length = std::sqrt(x * x + y * y + z * z + w * w);
    const double inverseLength = length > std::numeric_limits<double>::epsilon() ? 1.0 / length : 1.0;
    const double qx = x * inverseLength;
    const double qy = y * inverseLength;
    const double qz = z * inverseLength;
    const double qw = length > std::numeric_limits<double>::epsilon() ? w * inverseLength : 1.0;

    // OVStage/USD matrices use row vectors, so this is the transpose of the usual
    // column-vector quaternion matrix. Preserve the authored world scale because
    // scale is not a simulated OVPhysX output.
    matrix[0] = scale[0] * (1.0 - 2.0 * (qy * qy + qz * qz));
    matrix[1] = scale[0] * (2.0 * (qx * qy + qw * qz));
    matrix[2] = scale[0] * (2.0 * (qx * qz - qw * qy));
    matrix[3] = 0.0;
    matrix[4] = scale[1] * (2.0 * (qx * qy - qw * qz));
    matrix[5] = scale[1] * (1.0 - 2.0 * (qx * qx + qz * qz));
    matrix[6] = scale[1] * (2.0 * (qy * qz + qw * qx));
    matrix[7] = 0.0;
    matrix[8] = scale[2] * (2.0 * (qx * qz + qw * qy));
    matrix[9] = scale[2] * (2.0 * (qy * qz - qw * qx));
    matrix[10] = scale[2] * (1.0 - 2.0 * (qx * qx + qy * qy));
    matrix[11] = 0.0;
    matrix[12] = position[0];
    matrix[13] = position[1];
    matrix[14] = position[2];
    matrix[15] = 1.0;
}

// Read the bodies' world scales into scales (three per prim, 1 where no matrix is read). Before the first publication
// they come from the authored world matrices; afterwards each body's local transform holds its world pose, which reads
// without waiting for derived world matrices.
void readWorldScales(ovstage_instance_t* stage,
                     details::StageQueryCache& cache,
                     ovstage_query_handle_t query,
                     size_t primCount,
                     ovstage_ordinal_t ordinal,
                     bool posesPublished,
                     std::vector<double>& scales)
{
    scales.assign(primCount * 3, 1.0);
    const details::StageAttributeTokens* tokens = cache.tokens(stage);
    if (!tokens)
    {
        return;
    }
    const ovx_token_t worldAttributes[] = { tokens->world, tokens->worldAlias };
    const ovx_token_t* attributes = posesPublished ? &tokens->local : worldAttributes;
    const size_t attributeCount = posesPublished ? 1 : 2;

    ovstage_ordinal_range_t range{};
    range.end_ordinal = ordinal;
    isaacsim::common::ovstage::ReadLease read(stage);
    const ovstage_enqueue_result_t enqueue =
        ovstage_read_attributes(stage, query, attributes, attributeCount, range, read.getHandleSlot());
    if (enqueue.status != OVSTAGE_OK || read.get() == OVSTAGE_INVALID_READ_HANDLE ||
        !completeOvstageOperation(stage, enqueue, "Read authored world scales"))
    {
        return;
    }

    isaacsim::common::ovstage::ReadGroupLease nativeGroup;
    for (;;)
    {
        const ovstage_api_status_t status = read.fetch(nativeGroup);
        if (status == OVSTAGE_ERROR_END_OF_ITERATION)
        {
            break;
        }
        if (status != OVSTAGE_OK)
        {
            ISAACSIM_LOG_WARN(g_kLogger, "Unable to read an authored world-matrix group: {}",
                              ovstage_get_error_string(stage, status));
            break;
        }

        for (size_t columnIndex = 0; columnIndex < nativeGroup->column_count; ++columnIndex)
        {
            const auto group =
                isaacsim::common::ovstage::readColumnView(nativeGroup.get(), nativeGroup->columns[columnIndex]);
            if (!group.is_delete && !group.is_array && !group.data.mask && group.data.tensors &&
                group.data.tensor_count == 1)
            {
                const DLTensor& tensor = group.data.tensors[0];
                const bool packed = tensor.ndim == 1 && tensor.dtype.lanes == 16;
                const bool scalar = tensor.ndim == 3 && tensor.dtype.lanes == 1 && tensor.shape &&
                                    tensor.shape[1] == 4 && tensor.shape[2] == 4;
                if (tensor.data && tensor.device.device_type == kDLCPU && tensor.shape && (packed || scalar) &&
                    tensor.dtype.code == kDLFloat && tensor.dtype.bits == 64)
                {
                    const auto* bytes = static_cast<const unsigned char*>(tensor.data) + tensor.byte_offset;
                    const size_t elementBytes = sizeof(double) * tensor.dtype.lanes;
                    const int64_t stride = tensor.strides ? tensor.strides[0] : (packed ? 1 : 16);
                    for (size_t index = 0; index < group.prims.count; ++index)
                    {
                        const size_t outputIndex = isaacsim::common::ovstage::primListIndex(group.prims, index);
                        const size_t dataIndex = group.data.index_map ? group.data.index_map[index] : index;
                        if (outputIndex >= primCount || dataIndex >= static_cast<size_t>(tensor.shape[0]))
                        {
                            continue;
                        }
                        const auto* matrix = reinterpret_cast<const double*>(
                            bytes + dataIndex * static_cast<size_t>(stride) * elementBytes);
                        for (size_t axis = 0; axis < 3; ++axis)
                        {
                            const size_t row = axis * 4;
                            scales[outputIndex * 3 + axis] =
                                std::sqrt(matrix[row] * matrix[row] + matrix[row + 1] * matrix[row + 1] +
                                          matrix[row + 2] * matrix[row + 2]);
                        }
                    }
                }
            }
        }
    }
}

// Read each row's world scale into scratch.scales. A body whose stack has been reset holds its world pose in its local
// transform; only the rows in scratch.unresetRows (kinematic bodies, which keep parent inheritance, and bodies before
// their first publication) read the authored world matrices, through a query over their paths alone. With allWorld
// every row reads its world matrix, and the row list is not consulted.
void readRowScales(ovstage_instance_t* stage,
                   details::PublicationCache& cache,
                   ovstage_query_handle_t query,
                   size_t count,
                   bool allWorld,
                   ovstage_ordinal_t ordinal)
{
    auto& scratch = cache.scratch;
    const auto& worldRows = scratch.unresetRows;
    if (allWorld || worldRows.empty())
    {
        readWorldScales(stage, cache.queries, query, count, ordinal, !allWorld, scratch.scales);
        return;
    }

    scratch.worldPaths.clear();
    for (const size_t row : worldRows)
    {
        scratch.worldPaths.push_back(scratch.paths[row]);
    }
    const auto worldQuery = cache.queries.get(stage, scratch.worldPaths.data(), scratch.worldPaths.size());
    if (worldQuery.query == OVSTAGE_INVALID_QUERY_HANDLE)
    {
        // Without a query over those rows alone, read every row's world matrix.
        readWorldScales(stage, cache.queries, query, count, ordinal, false, scratch.scales);
        return;
    }
    readWorldScales(stage, cache.queries, query, count, ordinal, true, scratch.scales);
    readWorldScales(stage, cache.queries, worldQuery.query, worldRows.size(), ordinal, false, scratch.worldScales);
    for (size_t index = 0; index < worldRows.size(); ++index)
    {
        std::copy_n(scratch.worldScales.data() + index * 3, 3, scratch.scales.data() + worldRows[index] * 3);
    }
}

// Discovers kinematic actors, including disabled ones, after collecting each SDK task. The scheduler owns this
// instance while its Physics participant runs; that participant keeps the borrowed actors until OVPhysX reports
// an object change, and sets targets before the next SDK task is submitted.
std::map<ovx_primpath_t, ::physx::PxRigidDynamic*> readKinematicActors(ovphysx_instance_handle_t handle,
                                                                       ovstage_instance_t* stage)
{
    std::map<ovx_primpath_t, ::physx::PxRigidDynamic*> actors;
    ovphysx_query_handle_t query = 0;
    ovphysx_read_handle_t read = 0;
    try
    {
        checkResult(details::completeTask(handle, ovphysx_query(handle, OVPHYSX_QUERY_TARGET_RIGID_ACTOR,
                                                                OVPHYSX_SCOPE_ALL, &query, nullptr)),
                    "Query kinematic actors");
        const auto attribute = createAttributeName(OVPHYSX_ATTR_PHYSX_POINTER);
        checkResult(details::completeTask(handle, ovphysx_read(handle, query, &attribute, 1, {}, &read, nullptr)),
                    "Read kinematic actors");
        for (;;)
        {
            const ovstage_read_group_t* group = nullptr;
            checkResult(
                details::completeTask(handle, ovphysx_fetch_read_next(handle, read, &group)), "Fetch kinematic actors");
            if (!group)
            {
                break;
            }
            for (size_t columnIndex = 0; columnIndex < group->column_count; ++columnIndex)
            {
                const auto column = isaacsim::common::ovstage::readColumnView(*group, group->columns[columnIndex]);
                if (column.is_array || column.is_delete || column.prims.count == 0)
                {
                    continue;
                }
                if (column.data.tensor_count != 1 || !column.data.tensors || column.data.mask ||
                    column.data.index_map || column.prims.index_map)
                {
                    throw std::runtime_error("Unsupported kinematic actor read layout");
                }
                const auto& tensor = column.data.tensors[0];
                if (!tensor.data || tensor.device.device_type != kDLCPU || tensor.dtype.code != kDLUInt ||
                    tensor.dtype.bits != 64 || tensor.dtype.lanes != 1 || tensor.ndim != 1 || !tensor.shape ||
                    static_cast<size_t>(tensor.shape[0]) < column.prims.count)
                {
                    throw std::runtime_error("Invalid kinematic actor pointer storage");
                }
                std::vector<ovx_primpath_t> paths(column.prims.count);
                size_t count = 0;
                if (path_dictionary_get_paths_from_path_list(ovstage_get_path_dictionary(stage), column.prims.list,
                                                             column.prims.offset, paths.size(), paths.data(), &count)
                            .status != OVX_API_SUCCESS ||
                    count != paths.size())
                {
                    throw std::runtime_error("Cannot resolve kinematic actor paths");
                }
                const auto* pointers =
                    reinterpret_cast<const uint64_t*>(static_cast<const uint8_t*>(tensor.data) + tensor.byte_offset);
                const auto stride = tensor.strides ? tensor.strides[0] : 1;
                for (size_t row = 0; row < paths.size(); ++row)
                {
                    auto* actor = reinterpret_cast<::physx::PxRigidActor*>(pointers[row * stride]);
                    auto* body = actor ? actor->is<::physx::PxRigidDynamic>() : nullptr;
                    // Disabled kinematics remain discoverable so cached actors can be re-enabled without recreation.
                    if (body && body->getRigidBodyFlags().isSet(::physx::PxRigidBodyFlag::eKINEMATIC))
                    {
                        actors.emplace(paths[row], body);
                    }
                }
            }
        }
    }
    catch (...)
    {
        // Best-effort cleanup must not replace the original failure.
        try
        {
            if (read)
            {
                details::completeTask(handle, ovphysx_release_read(handle, read));
            }
            if (query)
            {
                details::completeTask(handle, ovphysx_release_query(handle, query));
            }
        }
        catch (...)
        {
        }
        throw;
    }
    const auto readReleased = details::completeTask(handle, ovphysx_release_read(handle, read));
    const auto queryReleased = details::completeTask(handle, ovphysx_release_query(handle, query));
    checkResult(readReleased, "Release kinematic actor read");
    checkResult(queryReleased, "Release kinematic actor query");
    return actors;
}

// Marks a kinematic actor cache stale whenever OVPhysX creates or destroys objects. OVPhysX does not notify the
// initial population of an attach, ovphysx_update_from_ovstage() or ovphysx_clone(), so a caller of those must mark
// the cache stale itself. Callbacks run on worker threads and only store the flag.
// Returns OVPHYSX_INVALID_SUBSCRIPTION_ID when OVPhysX cannot deliver the notifications.
ovphysx_subscription_id_t subscribeKinematicActorChanges(ovphysx_instance_handle_t handle, std::atomic<bool>& stale)
{
    ovphysx_object_change_callbacks_t callbacks{};
    callbacks.on_object_created = [](ovphysx_string_t, ovphysx_physx_type_t, void* flag)
    { static_cast<std::atomic<bool>*>(flag)->store(true); };
    callbacks.on_object_destroyed = callbacks.on_object_created;
    callbacks.on_all_objects_destroyed = [](void* flag) { static_cast<std::atomic<bool>*>(flag)->store(true); };
    callbacks.user_data = &stale;
    ovphysx_subscription_id_t subscription = OVPHYSX_INVALID_SUBSCRIPTION_ID;
    if (ovphysx_subscribe_object_changes(handle, &callbacks, &subscription).status != OVPHYSX_API_SUCCESS)
    {
        return OVPHYSX_INVALID_SUBSCRIPTION_ID;
    }
    return subscription;
}

void syncKinematicTargets(ovstage_instance_t* stage,
                          details::StageQueryCache& cache,
                          const std::map<ovx_primpath_t, ::physx::PxRigidDynamic*>& actors,
                          ovstage_ordinal_range_t range,
                          std::map<ovx_primpath_t, std::array<double, 16>>& previousInputs,
                          bool initialize = false)
{
    if (actors.empty() || (range.has_start_ordinal && range.start_ordinal > range.end_ordinal))
    {
        return;
    }
    std::vector<ovx_primpath_t> paths;
    std::vector<::physx::PxRigidDynamic*> bodies;
    for (const auto& actor : actors)
    {
        paths.push_back(actor.first);
        bodies.push_back(actor.second);
    }
    // The query stays cached across steps while the kinematic bodies stay the same.
    const auto query = cache.get(stage, paths.data(), paths.size()).query;
    if (query == OVSTAGE_INVALID_QUERY_HANDLE)
    {
        throw std::runtime_error("Cannot query kinematic targets");
    }
    const details::StageAttributeTokens* tokens = cache.tokens(stage);
    const ovx_token_t attribute = tokens ? tokens->world : OVX_INVALID_TOKEN;
    bool success = tokens != nullptr;
    // The activation range excludes our own publication. Comparing values also rejects hierarchy restamps
    // from population or unrelated scene edits, which must not overwrite program-controlled physics poses.
    isaacsim::common::ovstage::ReadLease read(stage);
    success = success &&
              completeOvstageOperation(stage,
                                       ovstage_read_attributes(stage, query, &attribute, 1, range, read.getHandleSlot()),
                                       "Read kinematic targets") &&
              read.get() != OVSTAGE_INVALID_READ_HANDLE;
    size_t observed = 0;
    const char* reason = nullptr;
    isaacsim::common::ovstage::ReadGroupLease nativeGroup;
    while (success)
    {
        const auto status = read.fetch(nativeGroup);
        if (status == OVSTAGE_ERROR_END_OF_ITERATION)
        {
            break;
        }
        if (status != OVSTAGE_OK)
        {
            success = false;
            break;
        }
        for (size_t columnIndex = 0; success && columnIndex < nativeGroup->column_count; ++columnIndex)
        {
            const auto group =
                isaacsim::common::ovstage::readColumnView(nativeGroup.get(), nativeGroup->columns[columnIndex]);
            success = !group.is_delete && !group.is_array && !group.data.mask && group.data.tensor_count == 1 &&
                      group.data.tensors;
            if (!success)
            {
                break;
            }
            const auto& tensor = group.data.tensors[0];
            const bool packed = tensor.ndim == 1 && tensor.dtype.lanes == 16;
            const bool scalar = tensor.ndim == 3 && tensor.dtype.lanes == 1 && tensor.shape && tensor.shape[1] == 4 &&
                                tensor.shape[2] == 4 &&
                                (!tensor.strides || (tensor.strides[1] == 4 && tensor.strides[2] == 1));
            success = tensor.data && tensor.device.device_type == kDLCPU && tensor.dtype.code == kDLFloat &&
                      tensor.dtype.bits == 64 && (packed || scalar) && tensor.shape;
            const auto* matrices =
                tensor.data ?
                    reinterpret_cast<const double*>(static_cast<const uint8_t*>(tensor.data) + tensor.byte_offset) :
                    nullptr;
            const auto stride = tensor.strides ? tensor.strides[0] : (packed ? 1 : 16);
            for (size_t row = 0; success && row < group.prims.count; ++row)
            {
                const auto target = isaacsim::common::ovstage::primListIndex(group.prims, row);
                const auto source = group.data.index_map ? group.data.index_map[row] : row;
                if (target >= bodies.size() || source >= static_cast<size_t>(tensor.shape[0]))
                {
                    success = false;
                    break;
                }
                ++observed;
                auto* body = bodies[target];
                // Enabling/disabling simulation does not create or destroy the actor. Do not consume scene inputs
                // while disabled: a held animation endpoint still needs to be applied after re-enabling it.
                if (body->getActorFlags().isSet(::physx::PxActorFlag::eDISABLE_SIMULATION))
                {
                    continue;
                }
                const auto* matrix = matrices + source * stride * tensor.dtype.lanes;
                std::array<double, 16> input;
                std::copy_n(matrix, input.size(), input.begin());
                const auto previous = previousInputs.find(paths[target]);
                const bool changed = previous == previousInputs.end() || previous->second != input;
                previousInputs[paths[target]] = input;
                if (initialize || !changed)
                {
                    continue;
                }
                ::physx::PxVec3 axes[3];
                for (size_t axis = 0; axis < 3; ++axis)
                {
                    axes[axis] =
                        ::physx::PxVec3(static_cast<float>(matrix[axis * 4]), static_cast<float>(matrix[axis * 4 + 1]),
                                        static_cast<float>(matrix[axis * 4 + 2]));
                    success = success && axes[axis].isFinite() && axes[axis].normalize() > 0.0f;
                }
                if (!success)
                {
                    reason = "a kinematic world matrix is not finite or has a zero scale axis";
                    break;
                }
                // A mirrored frame has no rotation equivalent and would yield a valid-looking but wrong quaternion.
                if (axes[0].cross(axes[1]).dot(axes[2]) <= 0.0f)
                {
                    success = false;
                    reason = "a kinematic world transform is mirrored";
                    break;
                }
                // Non-uniform ancestor scale under rotation shears the frame. Orthonormalize it, keeping the X axis.
                const ::physx::PxVec3 z = axes[0].cross(axes[1]).getNormalized();
                const ::physx::PxQuat rotation(::physx::PxMat33(axes[0], z.cross(axes[0]), z));
                const ::physx::PxTransform pose(
                    ::physx::PxVec3(
                        static_cast<float>(matrix[12]), static_cast<float>(matrix[13]), static_cast<float>(matrix[14])),
                    rotation.getNormalized());
                if (!pose.isValid())
                {
                    success = false;
                    reason = "a kinematic world pose is invalid";
                    break;
                }
                // CPU pose access is unsupported after Direct GPU initialization, even for an unmoved body.
                if (!body->getScene() || body->getScene()->getFlags().isSet(::physx::PxSceneFlag::eENABLE_DIRECT_GPU_API))
                {
                    success = false;
                    reason = "kinematic scene pose updates are not supported in direct-GPU PhysX scenes";
                    break;
                }
                const auto current = body->getGlobalPose();
                const bool moved =
                    (pose.p - current.p).magnitudeSquared() > 1e-12f || std::abs(pose.q.dot(current.q)) < 1.0f - 1e-6f;
                if (moved)
                {
                    body->setKinematicTarget(pose);
                }
            }
        }
    }
    // Groups are released before their read; the cache keeps the query.
    success = nativeGroup.release() == OVSTAGE_OK && success;
    success = completeOvstageOperation(stage, read.release(), "Release kinematic targets") && success;
    if (!success || (initialize && observed != bodies.size()))
    {
        if (!reason)
        {
            reason = success ? "a kinematic body has no initial world matrix" :
                               "kinematic world matrix updates could not be read as dense CPU float64 4x4 rows";
        }
        throw std::runtime_error(std::string("Cannot apply kinematic targets: ") + reason);
    }
}

struct PoseOutputGroups
{
    const isaacsim::common::ovstage::ReadColumnView* positions{ nullptr };
    const isaacsim::common::ovstage::ReadColumnView* orientations{ nullptr };
};

bool writeWorldMatrices(ovstage_instance_t* stage,
                        details::PublicationCache& cache,
                        const isaacsim::common::ovstage::ReadColumnView& positions,
                        const isaacsim::common::ovstage::ReadColumnView& orientations,
                        ovstage_ordinal_t readOrdinal,
                        ovstage_ordinal_t writeOrdinal,
                        std::unordered_set<ovx_primpath_t>& resetBodies,
                        TransformJournalBatch& journal,
                        const std::set<ovx_primpath_t>& kinematicPaths,
                        const KinematicActors* kinematicActors);

bool validatePoseOutputGroups(const isaacsim::common::ovstage::ReadColumnView& positions,
                              const isaacsim::common::ovstage::ReadColumnView& orientations)
{
    if (positions.prims.offset != 0 || orientations.prims.offset != 0 || positions.prims.index_map ||
        orientations.prims.index_map || positions.data.index_map || orientations.data.index_map ||
        positions.data.mask || orientations.data.mask || positions.prims.count != orientations.prims.count ||
        positions.data.tensor_count != 1 || orientations.data.tensor_count != 1)
    {
        ISAACSIM_LOG_ERROR(g_kLogger, "OVPhysX returned incompatible position/orientation output groups");
        return false;
    }

    const DLTensor& positionTensor = positions.data.tensors[0];
    const DLTensor& orientationTensor = orientations.data.tensors[0];
    const size_t count = positions.prims.count;
    if (!isCpuFloatVector(positionTensor, 3) || !isCpuFloatVector(orientationTensor, 4) ||
        positionTensor.shape[0] != static_cast<int64_t>(count) ||
        orientationTensor.shape[0] != static_cast<int64_t>(count))
    {
        ISAACSIM_LOG_ERROR(
            g_kLogger, "OVPhysX transform publication currently requires dense CPU float position/orientation output");
        return false;
    }

    return true;
}

class PoseOutputSession
{
public:
    explicit PoseOutputSession(ovphysx_instance_handle_t handle) : m_handle(handle)
    {
    }

    ~PoseOutputSession()
    {
        release();
    }

    PoseOutputSession(const PoseOutputSession&) = delete;
    PoseOutputSession& operator=(const PoseOutputSession&) = delete;

    bool open(ovphysx_query_target_t objectType, ovphysx_query_handle_t& query)
    {
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "PoseOutputSession.open");

        // The query is a selector, not a membership snapshot. A read resolves the current
        // ALL set, including bodies that settled on an earlier step, so the query stays
        // open across steps. Detach releases it.
        if (query == 0)
        {
            const auto queryResult =
                details::completeTask(m_handle, ovphysx_query(m_handle, objectType, OVPHYSX_SCOPE_ALL, &query, nullptr));
            if (queryResult.status != OVPHYSX_API_SUCCESS || query == 0)
            {
                ISAACSIM_LOG_ERROR(g_kLogger, "Unable to query OVPhysX transform output");
                return false;
            }
        }
        const ovx_token_or_string_t attributes[] = { createAttributeName(OVPHYSX_ATTR_POSITION),
                                                     createAttributeName(OVPHYSX_ATTR_ORIENTATION) };
        const auto readResult =
            details::completeTask(m_handle, ovphysx_read(m_handle, query, attributes, 2, {}, &m_read, nullptr));
        if (readResult.status != OVPHYSX_API_SUCCESS || m_read == 0)
        {
            ISAACSIM_LOG_ERROR(g_kLogger, "Unable to read OVPhysX transform output");
            return false;
        }
        for (;;)
        {
            const ovstage_read_group_t* group = nullptr;
            const auto fetchResult = details::completeTask(m_handle, ovphysx_fetch_read_next(m_handle, m_read, &group));
            if (fetchResult.status == OVPHYSX_API_SUCCESS && group == nullptr)
            {
                break;
            }
            if (fetchResult.status != OVPHYSX_API_SUCCESS || group == nullptr)
            {
                ISAACSIM_LOG_ERROR(g_kLogger, "Unable to fetch OVPhysX transform output");
                return false;
            }
            for (size_t columnIndex = 0; columnIndex < group->column_count; ++columnIndex)
            {
                const auto column = isaacsim::common::ovstage::readColumnView(*group, group->columns[columnIndex]);
                if (column.is_delete || column.data.tensor_count == 0 || column.data.tensors == nullptr ||
                    column.prims.count == 0 || column.prims.list == OVX_INVALID_PRIMPATH_LIST || column.is_array)
                {
                    continue;
                }
                const uint16_t lanes = column.data.tensors[0].dtype.lanes;
                if (lanes == 3)
                {
                    m_position = column;
                    m_outputs.positions = &m_position;
                }
                else if (lanes == 4)
                {
                    m_orientation = column;
                    m_outputs.orientations = &m_orientation;
                }
                else
                {
                    ISAACSIM_LOG_ERROR(g_kLogger, "OVPhysX returned an unexpected transform output width ({})", lanes);
                    return false;
                }
            }
        }
        if ((m_outputs.positions == nullptr) != (m_outputs.orientations == nullptr))
        {
            ISAACSIM_LOG_ERROR(g_kLogger, "OVPhysX returned an incomplete position/orientation output pair");
            return false;
        }
        if (m_outputs.positions == nullptr)
        {
            // Empty reads borrow no pose buffers; release them before opening the next object type.
            return release();
        }
        return true;
    }

    const PoseOutputGroups& getOutputs() const
    {
        return m_outputs;
    }

    bool release()
    {
        bool success = true;
        if (m_read != 0)
        {
            const auto task = ovphysx_release_read(m_handle, m_read);
            if (task.status == OVPHYSX_API_SUCCESS)
            {
                m_read = 0;
            }
            success = details::completeTask(m_handle, task).status == OVPHYSX_API_SUCCESS;
        }
        if (m_read != 0)
        {
            // A rejected read release still owns its query; destruction can retry the read.
            return false;
        }
        // The query belongs to the adapter and stays open across steps.
        return success;
    }

private:
    ovphysx_instance_handle_t m_handle;
    ovphysx_read_handle_t m_read{ 0 };
    isaacsim::common::ovstage::ReadColumnView m_position{};
    isaacsim::common::ovstage::ReadColumnView m_orientation{};
    PoseOutputGroups m_outputs;
};

bool writeCombinedPoseOutputs(ovstage_instance_t* stage,
                              details::PublicationCache& cache,
                              const std::array<PoseOutputSession, 2>& sessions,
                              ovstage_ordinal_t readOrdinal,
                              ovstage_ordinal_t writeOrdinal,
                              std::unordered_set<ovx_primpath_t>& resetBodies,
                              bool& wroteOutput,
                              TransformJournalBatch& journal,
                              const std::set<ovx_primpath_t>& kinematicPaths,
                              const KinematicActors* kinematicActors)
{
    const PoseOutputGroups* selected = nullptr;
    size_t nonemptyCount = 0;
    size_t count = 0;
    for (const auto& session : sessions)
    {
        if (session.getOutputs().positions)
        {
            selected = &session.getOutputs();
            ++nonemptyCount;
            count += session.getOutputs().positions->prims.count;
        }
    }
    if (nonemptyCount == 0)
    {
        return true;
    }
    wroteOutput = true;
    if (nonemptyCount == 1)
    {
        // Most robot benchmarks contain articulation links only; preserve their copy-free path.
        return writeWorldMatrices(stage, cache, *selected->positions, *selected->orientations, readOrdinal,
                                  writeOrdinal, resetBodies, journal, kinematicPaths, kinematicActors);
    }

    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "physx.writeCombinedPoseOutputs");

    auto* dictionary = ovstage_get_path_dictionary(stage);
    auto& paths = cache.scratch.combinedPaths;
    paths.resize(count);
    size_t offset = 0;
    bool pathsKnown = dictionary != nullptr;
    for (const auto& session : sessions)
    {
        const auto& output = session.getOutputs();
        if (!validatePoseOutputGroups(*output.positions, *output.orientations))
        {
            return false;
        }
        const size_t groupCount = output.positions->prims.count;
        size_t returned = 0;
        if (!dictionary ||
            path_dictionary_get_paths_from_path_list(
                dictionary, output.positions->prims.list, 0, groupCount, paths.data() + offset, &returned)
                    .status != OVX_API_SUCCESS ||
            returned != groupCount)
        {
            pathsKnown = false;
        }
        offset += groupCount;
    }
    const size_t resetCount =
        pathsKnown ? static_cast<size_t>(std::count_if(
                         paths.begin(), paths.end(),
                         [&](ovx_primpath_t path) { return kinematicPaths.count(path) || resetBodies.count(path); })) :
                     0;
    const auto writeSeparately = [&]()
    {
        for (const auto& session : sessions)
        {
            if (!writeWorldMatrices(stage, cache, *session.getOutputs().positions, *session.getOutputs().orientations,
                                    readOrdinal, writeOrdinal, resetBodies, journal, kinematicPaths, kinematicActors))
            {
                return false;
            }
        }
        return true;
    };
    if (!pathsKnown || (resetCount != 0 && resetCount != count))
    {
        // Keep the groups separate rather than restamping existing resets.
        return writeSeparately();
    }

    auto& positions = cache.scratch.combinedPositions;
    auto& orientations = cache.scratch.combinedOrientations;
    positions.resize(count * 3);
    orientations.resize(count * 4);
    offset = 0;
    for (const auto& session : sessions)
    {
        const auto& output = session.getOutputs();
        for (size_t index = 0; index < output.positions->prims.count; ++index)
        {
            std::memcpy(positions.data() + (offset + index) * 3,
                        getFloatVector(output.positions->data.tensors[0], index), 3 * sizeof(float));
            std::memcpy(orientations.data() + (offset + index) * 4,
                        getFloatVector(output.orientations->data.tensors[0], index), 4 * sizeof(float));
        }
        offset += output.positions->prims.count;
    }
    // The cached query's path list names the combined rows; the batch write finds the same query for them.
    const auto combined = cache.queries.get(stage, paths.data(), paths.size());
    if (combined.list == OVX_INVALID_PRIMPATH_LIST)
    {
        ISAACSIM_LOG_WARN(g_kLogger, "Unable to combine OVPhysX transform paths; publishing groups separately");
        return writeSeparately();
    }
    int64_t shape = static_cast<int64_t>(count);
    DLTensor positionTensor{};
    positionTensor.data = positions.data();
    positionTensor.device = { kDLCPU, 0 };
    positionTensor.ndim = 1;
    positionTensor.dtype = { kDLFloat, 32, 3 };
    positionTensor.shape = &shape;
    DLTensor orientationTensor = positionTensor;
    orientationTensor.data = orientations.data();
    orientationTensor.dtype.lanes = 4;
    isaacsim::common::ovstage::ReadColumnView positionGroup{};
    positionGroup.prims.list = combined.list;
    positionGroup.prims.count = count;
    positionGroup.data.tensors = &positionTensor;
    positionGroup.data.tensor_count = 1;
    isaacsim::common::ovstage::ReadColumnView orientationGroup = positionGroup;
    orientationGroup.data.tensors = &orientationTensor;
    return writeWorldMatrices(stage, cache, positionGroup, orientationGroup, readOrdinal, writeOrdinal, resetBodies,
                              journal, kinematicPaths, kinematicActors);
}

// Releases the pose queries that publication keeps open. A query whose release fails is dropped too: detach and
// instance destruction retire it, and the next publication opens a new one.
void releasePoseOutputQueries(ovphysx_instance_handle_t handle, std::array<ovphysx_query_handle_t, 2>& queries)
{
    for (ovphysx_query_handle_t& query : queries)
    {
        if (query == 0)
        {
            continue;
        }
        if (details::completeTask(handle, ovphysx_release_query(handle, query)).status != OVPHYSX_API_SUCCESS)
        {
            ISAACSIM_LOG_WARN(g_kLogger, "Unable to release an OVPhysX transform output query");
        }
        query = 0;
    }
}

bool publishCombinedObjectTransforms(ovphysx_instance_handle_t handle,
                                     std::array<ovphysx_query_handle_t, 2>& queries,
                                     ovstage_instance_t* stage,
                                     details::PublicationCache& cache,
                                     ovstage_ordinal_t readOrdinal,
                                     ovstage_ordinal_t writeOrdinal,
                                     std::unordered_set<ovx_primpath_t>& resetBodies,
                                     bool& wroteOutput,
                                     TransformJournalBatch& journal,
                                     const std::set<ovx_primpath_t>& kinematicPaths,
                                     const KinematicActors* kinematicActors)
{
    // Both sessions remain alive until all borrowed output tensors have been consumed.
    // Their queries stay open for the next publish.
    std::array<PoseOutputSession, 2> sessions{ PoseOutputSession(handle), PoseOutputSession(handle) };
    constexpr ovphysx_query_target_t objectTypes[] = { OVPHYSX_QUERY_TARGET_RIGID_BODY,
                                                       OVPHYSX_QUERY_TARGET_ARTICULATION_LINK };
    bool opened = true;
    for (size_t index = 0; index < 2; ++index)
    {
        if (!sessions[index].open(objectTypes[index], queries[index]))
        {
            opened = false;
            break;
        }
    }
    bool success = opened && writeCombinedPoseOutputs(stage, cache, sessions, readOrdinal, writeOrdinal, resetBodies,
                                                      wroteOutput, journal, kinematicPaths, kinematicActors);
    bool released = true;
    for (auto& session : sessions)
    {
        released = session.release() && released;
    }
    if (!opened && released)
    {
        // A query that failed to read may be stale. The next publish opens fresh ones.
        releasePoseOutputQueries(handle, queries);
    }
    return success && released;
}

// Convert kinematic engine poses to local transforms without resetting their stacks. Derived world matrices and
// journals are process-local; local transforms also let the host recompute descendants after remote publication.
// Replaces the selected rows of matrices with their local transforms, and keeps their world matrices in worlds.
bool computeKinematicLocals(ovstage_instance_t* stage,
                            details::StageQueryCache& cache,
                            const std::vector<ovx_primpath_t>& selected,
                            const std::vector<size_t>& rows,
                            ovstage_ordinal_t ordinal,
                            std::vector<double>& matrices,
                            std::vector<double>& engineWorlds)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "physx.computeKinematicLocals");

    using Matrix = ::physx::PxMat44T<double>;
    using Axes = ::physx::PxMat33T<double>;
    const auto query = cache.get(stage, selected.data(), selected.size()).query;
    const details::StageAttributeTokens* tokens = cache.tokens(stage);
    if (query == OVSTAGE_INVALID_QUERY_HANDLE || !tokens)
    {
        return false;
    }
    const ovx_token_t attributes[] = { tokens->local, tokens->world };
    std::vector<Matrix> locals(selected.size(), Matrix(::physx::PxIdentity));
    std::vector<Matrix> worlds(selected.size(), Matrix(::physx::PxIdentity));
    std::vector<bool> found(selected.size(), false);
    isaacsim::common::ovstage::ReadLease read(stage);
    bool success = completeOvstageOperation(
        stage, ovstage_read_attributes(stage, query, attributes, 2, { 0, ordinal, false }, read.getHandleSlot()),
        "Read kinematic transform frames");
    isaacsim::common::ovstage::ReadGroupLease nativeGroup;
    while (success)
    {
        const auto status = read.fetch(nativeGroup);
        if (status == OVSTAGE_ERROR_END_OF_ITERATION)
        {
            break;
        }
        if (status != OVSTAGE_OK)
        {
            success = false;
            break;
        }
        for (size_t column = 0; success && column < nativeGroup->column_count; ++column)
        {
            const auto group = isaacsim::common::ovstage::readColumnView(nativeGroup.get(), nativeGroup->columns[column]);
            success = !group.is_delete && !group.is_array && !group.data.mask && group.data.tensors &&
                      group.data.tensor_count == 1;
            if (!success)
            {
                break;
            }
            const auto& tensor = group.data.tensors[0];
            const bool packed = tensor.ndim == 1 && tensor.dtype.lanes == 16;
            const bool scalar = tensor.ndim == 3 && tensor.dtype.lanes == 1 && tensor.shape && tensor.shape[1] == 4 &&
                                tensor.shape[2] == 4 &&
                                (!tensor.strides || (tensor.strides[1] == 4 && tensor.strides[2] == 1));
            success = tensor.data && tensor.device.device_type == kDLCPU && tensor.dtype.code == kDLFloat &&
                      tensor.dtype.bits == 64 && tensor.shape && (packed || scalar);
            if (!success)
            {
                break;
            }
            const auto stride = tensor.strides ? tensor.strides[0] * tensor.dtype.lanes : 16;
            const auto* data =
                reinterpret_cast<const double*>(static_cast<const uint8_t*>(tensor.data) + tensor.byte_offset);
            for (size_t row = 0; success && row < group.prims.count; ++row)
            {
                const auto target = isaacsim::common::ovstage::primListIndex(group.prims, row);
                const auto source = group.data.index_map ? group.data.index_map[row] : row;
                success = target < selected.size() && source < static_cast<size_t>(tensor.shape[0]);
                if (!success)
                {
                    break;
                }
                const auto* values = data + source * stride;
                const Matrix matrix(::physx::PxVec4T<double>(values), ::physx::PxVec4T<double>(values + 4),
                                    ::physx::PxVec4T<double>(values + 8), ::physx::PxVec4T<double>(values + 12));
                if (group.attribute == attributes[0])
                {
                    locals[target] = matrix;
                }
                else
                {
                    worlds[target] = matrix;
                    found[target] = true;
                }
            }
        }
    }
    success = nativeGroup.release() == OVSTAGE_OK && success;
    success = completeOvstageOperation(stage, read.release(), "Release kinematic transform frames") && success;
    if (!success || std::find(found.begin(), found.end(), false) != found.end())
    {
        return false;
    }
    engineWorlds.resize(selected.size() * 16);
    for (size_t index = 0; index < selected.size(); ++index)
    {
        const auto& world = worlds[index];
        const Axes axes(world.getBasis(0), world.getBasis(1), world.getBasis(2));
        if (!std::isfinite(axes.getDeterminant()) || axes.getDeterminant() == 0)
        {
            return false;
        }
        const auto inverseAxes = axes.getInverse();
        const Matrix inverseWorld(inverseAxes, -(inverseAxes * world.getPosition()));
        // PxMat44 views USD's row-major matrix as its transpose, reversing the multiplication order.
        double* row = matrices.data() + rows[index] * 16;
        std::copy_n(row, 16, engineWorlds.data() + index * 16);
        const Matrix local = locals[index] * inverseWorld * Matrix(row);
        std::copy_n(local.front(), 16, row);
    }
    return true;
}

bool writeWorldMatrices(ovstage_instance_t* stage,
                        details::PublicationCache& cache,
                        const isaacsim::common::ovstage::ReadColumnView& positions,
                        const isaacsim::common::ovstage::ReadColumnView& orientations,
                        ovstage_ordinal_t readOrdinal,
                        ovstage_ordinal_t writeOrdinal,
                        std::unordered_set<ovx_primpath_t>& resetBodies,
                        TransformJournalBatch& journal,
                        const std::set<ovx_primpath_t>& kinematicPaths,
                        const KinematicActors* kinematicActors)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "physx.writeWorldMatrices");

    if (!validatePoseOutputGroups(positions, orientations))
    {
        return false;
    }
    const DLTensor& positionTensor = positions.data.tensors[0];
    const DLTensor& orientationTensor = orientations.data.tensors[0];
    const size_t count = positions.prims.count;

    auto& scratch = cache.scratch;
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(stage);
    auto& paths = scratch.paths;
    paths.resize(count);
    size_t pathCount = 0;
    const bool pathsKnown =
        dictionary &&
        path_dictionary_get_paths_from_path_list(dictionary, positions.prims.list, 0, count, paths.data(), &pathCount).status ==
            OVX_API_SUCCESS &&
        pathCount == count;
    if (!pathsKnown && !kinematicPaths.empty())
    {
        // Kinematic bodies must not reset their transform stacks, so their rows have to be identified.
        ISAACSIM_LOG_ERROR(g_kLogger, "Unable to resolve OVPhysX transform paths");
        return false;
    }
    // Without row paths the query cannot be cached, so it lives for this call only.
    isaacsim::common::ovstage::QueryLease uncachedQuery(stage);
    ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
    bool resetsPublished = false;
    {
        // Selects the rows that need stack resets and world scales, opens the pose query and reads the scales.
        ISAACSIM_PROFILE_REGION(
            s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "physx.writeWorldMatrices.prepare");
        // Rows that have not been reset yet: kinematic bodies, which never reset, and bodies before their first
        // publication. Before any reset, every row is one, and the rows are not listed.
        auto& unresetRows = scratch.unresetRows;
        unresetRows.clear();
        const bool noneReset = !pathsKnown || resetBodies.empty();
        if (!noneReset)
        {
            for (size_t row = 0; row < count; ++row)
            {
                if (!resetBodies.count(paths[row]))
                {
                    unresetRows.push_back(row);
                }
            }
        }
        // When every row has already been reset, no further stack resets need to be published.
        const bool allResetBodies = pathsKnown && (noneReset ? count == 0 : unresetRows.empty());
        // A row that has not been reset may be kinematic and must retain parent inheritance. In a scene without
        // kinematic bodies, the reset check above is sufficient even on the first publication.
        const auto isKinematic = [&](size_t row) { return kinematicPaths.count(paths[row]) != 0; };
        resetsPublished = allResetBodies;
        if (!resetsPublished && pathsKnown && !kinematicPaths.empty())
        {
            resetsPublished = noneReset ?
                                  std::all_of(paths.begin(), paths.end(),
                                              [&](ovx_primpath_t path) { return kinematicPaths.count(path) != 0; }) :
                                  std::all_of(unresetRows.begin(), unresetRows.end(), isKinematic);
        }

        if (pathsKnown)
        {
            query = cache.queries.get(stage, paths.data(), count).query;
        }
        else if (ovstage_query_from_path_list(stage, positions.prims.list, uncachedQuery.getHandleSlot()) == OVSTAGE_OK)
        {
            query = uncachedQuery.get();
        }
        if (query == OVSTAGE_INVALID_QUERY_HANDLE)
        {
            ISAACSIM_LOG_ERROR(g_kLogger, "Unable to target OVPhysX poses in OVStage");
            return false;
        }
        readRowScales(stage, cache, query, count, noneReset || unresetRows.size() == count, readOrdinal);
    }
    const auto& scales = scratch.scales;
    auto& matrices = scratch.matrices;
    matrices.resize(count * 16);
    for (size_t index = 0; index < count; ++index)
    {
        buildWorldMatrix(getFloatVector(positionTensor, index), getFloatVector(orientationTensor, index),
                         scales.data() + index * 3, matrices.data() + index * 16);
    }

    // Kinematic bodies retain parent inheritance for the next animation sample. Only dynamic rows receive resets;
    // the legacy path also leaves kinematic locals unchanged because it does not consume scene animation targets.
    auto& dynamicMask = scratch.dynamicMask;
    auto& kinematicMask = scratch.kinematicMask;
    auto& drivenPaths = scratch.drivenPaths;
    auto& drivenRows = scratch.drivenRows;
    auto& localMask = scratch.localMask;
    drivenPaths.clear();
    drivenRows.clear();
    size_t kinematicCount = 0;
    if (!kinematicPaths.empty())
    {
        dynamicMask.assign((count + 63) / 64, 0);
        kinematicMask.assign((count + 63) / 64, 0);
        localMask.assign((count + 63) / 64, 0);
        for (size_t row = 0; row < count; ++row)
        {
            const bool kinematic = kinematicPaths.count(paths[row]) != 0;
            kinematicCount += kinematic ? 1 : 0;
            (kinematic ? kinematicMask : dynamicMask)[row / 64] |= uint64_t{ 1 } << (row % 64);
            // Legacy publication may rediscover kinematic paths after the participant cached its actors; a body
            // without a cached actor keeps its authored local transform until the participant refreshes.
            bool driven = false;
            if (kinematic && kinematicActors)
            {
                const auto actor = kinematicActors->find(paths[row]);
                driven = actor != kinematicActors->end() &&
                         !actor->second->getActorFlags().isSet(::physx::PxActorFlag::eDISABLE_SIMULATION);
            }
            if (!kinematic || driven)
            {
                localMask[row / 64] |= uint64_t{ 1 } << (row % 64);
            }
            if (driven)
            {
                drivenPaths.push_back(paths[row]);
                drivenRows.push_back(row);
            }
        }
    }

    // Driven kinematic rows hold their local transforms while the batch is written; their world matrices are
    // restored for the journal afterwards.
    if (!drivenPaths.empty())
    {
        if (!computeKinematicLocals(
                stage, cache.queries, drivenPaths, drivenRows, readOrdinal, matrices, scratch.drivenWorlds))
        {
            ISAACSIM_LOG_ERROR(g_kLogger, "Unable to convert kinematic world poses to local transforms");
            return false;
        }
    }

    int64_t shape = static_cast<int64_t>(count);
    DLTensor tensor{};
    tensor.data = matrices.data();
    tensor.device = { kDLCPU, 0 };
    tensor.ndim = 1;
    tensor.dtype = { kDLFloat, 64, 16 };
    tensor.shape = &shape;
    ovstage_write_data_t write{};
    write.tensors = &tensor;
    write.tensor_count = 1;
    write.semantic = OVSTAGE_SEMANTIC_MATRIX;
    write.is_array = false;
    if (kinematicCount != 0)
    {
        write.count = static_cast<uint32_t>(count);
        write.mask = kinematicActors ? localMask.data() : dynamicMask.data();
    }
    // Physics supplies world-space poses. Feed them into the hierarchy so descendants are recomputed at the
    // same ordinal; writing only the derived worldMatrix leaves their previous transforms in place.
    std::array<ovstage_attribute_write_t, 2> writes{};
    writes[0] = { createAttributeName(g_kLocalMatrixAttribute), write };
    size_t writeCount = 1;
    auto& resets = scratch.resets;
    DLTensor resetTensor{};
    if (!resetsPublished)
    {
        // A reset is initialized together with the pose and omitted from subsequent publications.
        resets.assign(count, 1);
        resetTensor.data = resets.data();
        resetTensor.device = { kDLCPU, 0 };
        resetTensor.ndim = 1;
        resetTensor.dtype = { kDLBool, 8, 1 };
        resetTensor.shape = &shape;
        ovstage_write_data_t resetWrite{};
        resetWrite.tensors = &resetTensor;
        resetWrite.tensor_count = 1;
        if (kinematicCount != 0)
        {
            resetWrite.count = static_cast<uint32_t>(count);
            resetWrite.mask = dynamicMask.data();
        }
        writes[writeCount++] = { createAttributeName(g_kResetXformStackAttribute), resetWrite };
    }
    bool written = false;
    {
        ISAACSIM_PROFILE_REGION(
            s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "physx.writeWorldMatrices.write");
        written = completeOvstageOperation(
            stage,
            ovstage_write_attributes(stage, query, writes.data(), writeCount, writeOrdinal, OVSTAGE_PRIM_MODE_UPSERT),
            "Publish OVPhysX body pose batch");
        if (written && !resetsPublished && pathsKnown)
        {
            for (const auto path : paths)
            {
                if (!kinematicPaths.count(path))
                {
                    resetBodies.insert(path);
                }
            }
        }
        if (written && !kinematicActors && kinematicCount != 0)
        {
            write.mask = kinematicMask.data();
            written = completeOvstageOperation(
                stage,
                ovstage_write_attribute(stage, query, createAttributeName(g_kWorldMatrixAttribute), writeOrdinal, write,
                                        OVSTAGE_PRIM_MODE_UPSERT),
                "Publish kinematic world poses");
        }
    }
    for (size_t index = 0; index < drivenRows.size(); ++index)
    {
        std::copy_n(scratch.drivenWorlds.data() + index * 16, 16, matrices.data() + drivenRows[index] * 16);
    }
    const bool released = uncachedQuery.get() == OVSTAGE_INVALID_QUERY_HANDLE ||
                          completeOvstageOperation(stage, uncachedQuery.release(), "Release OVStage pose query");
    if (!written || !released)
    {
        return false;
    }

    if (!pathsKnown)
    {
        ISAACSIM_LOG_WARN(g_kLogger, "Unable to capture OVPhysX transform paths for the optional change journal");
        journal.invalidate();
        return true;
    }
    if (kinematicActors && drivenPaths.size() != kinematicCount)
    {
        // Disabled actors retain authored transforms, so their stale engine poses must not enter the journal.
        for (size_t row = 0; row < count; ++row)
        {
            if ((localMask[row / 64] & (uint64_t{ 1 } << (row % 64))) != 0)
            {
                journal.add(paths.data() + row, matrices.data() + row * 16, 1);
            }
        }
    }
    else
    {
        journal.add(paths.data(), matrices.data(), count);
    }
    return true;
}

// Automatic hierarchy selection opts into GPU incremental evaluation only when the runtime offers it.
bool offersGpuHierarchyModel(ovstage_instance_t* stage)
{
    const ovstage_hierarchy_computation_model_desc_t* models = nullptr;
    size_t count = 0;
    if (ovstage_get_hierarchy_computation_models(stage, &models, &count) != OVSTAGE_OK || !models)
    {
        return false;
    }
    return std::any_of(models, models + count,
                       [](const auto& model)
                       { return model.model_id == OVSTAGE_HIERARCHY_COMPUTATION_MODEL_GPU_INCREMENTAL; });
}

// Scene-query identities are OVPhysX object handles. Resolve them while the stage is attached and
// encode the returned paths using the same dictionary as physics events.
OVPHYSX_DEPRECATED_CALL_BEGIN
template <class HitType>
bool convertSceneQueryHits(ovphysx_instance_handle_t handle,
                           ovstage_instance_t* stage,
                           const ovphysx_scene_query_hit_t* sourceHits,
                           uint32_t count,
                           HitType* outputHits)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "physx.convertSceneQueryHits");
    if (!sourceHits)
    {
        return false;
    }
    // Without a path dictionary every identity reads as 0, as when resolution fails.
    auto* dictionary = stage ? ovstage_get_path_dictionary(stage) : nullptr;

    constexpr bool hasLocation = std::is_base_of_v<isaacsim::physics::registration::SceneQueryHitLocation, HitType>;
    constexpr uint32_t identityCount = hasLocation ? 3 : 2;
    if (count > std::numeric_limits<uint32_t>::max() / identityCount)
    {
        ISAACSIM_LOG_ERROR(g_kLogger, "Too many OVPhysX scene-query identities");
        return false;
    }
    const uint32_t slotCount = count * identityCount;
    std::vector<uint64_t> identifiers(slotCount);
    std::vector<ovphysx_string_t> paths(slotCount);
    std::vector<ovx_string_t> names(slotCount);
    std::vector<ovx_primpath_t> tokens(slotCount);
    for (uint32_t index = 0; index < count; ++index)
    {
        const auto& source = sourceHits[index];
        identifiers[index * identityCount] = source.collision;
        identifiers[index * identityCount + 1] = source.rigid_body;
        if constexpr (hasLocation)
        {
            identifiers[index * identityCount + 2] = source.material;
        }
    }

    uint32_t resolvedCount = 0;
    bool resolved = dictionary != nullptr;
    if (resolved)
    {
        const auto result = ovphysx_scene_query_get_paths_from_ids(
            handle, identifiers.data(), slotCount, paths.data(), slotCount, &resolvedCount);
        resolved = result.status == OVPHYSX_API_SUCCESS && resolvedCount == slotCount;
    }
    if (resolved)
    {
        size_t namedCount = 0;
        for (uint32_t slot = 0; slot < slotCount; ++slot)
        {
            if (paths[slot].length != 0)
            {
                names[namedCount++] = { paths[slot].ptr, paths[slot].length };
            }
        }
        if (namedCount != 0)
        {
            const auto interned =
                path_dictionary_create_paths_from_strings(dictionary, names.data(), namedCount, tokens.data());
            resolved = interned.status == OVX_API_SUCCESS;
            if (!resolved)
            {
                path_dictionary_release_error(dictionary, interned.error);
            }
        }
    }
    if (!resolved)
    {
        ISAACSIM_LOG_WARN_ONCE(
            g_kLogger, "Could not resolve the stage paths of OVPhysX scene-query hits; their paths read as 0");
    }
    size_t tokenIndex = 0;
    const auto readToken = [&](uint32_t slot)
    {
        return isaacsim::physics::registration::PathToken{ resolved && paths[slot].length != 0 ?
                                                               tokens[tokenIndex++].raw_id :
                                                               0 };
    };
    for (uint32_t index = 0; index < count; ++index)
    {
        const auto& source = sourceHits[index];
        auto& output = outputHits[index];
        output.collision = readToken(index * identityCount);
        output.rigidBody = readToken(index * identityCount + 1);
        output.prototypeIndex = source.proto_index;
        if constexpr (hasLocation)
        {
            output.normal = { source.normal[0], source.normal[1], source.normal[2] };
            output.position = { source.position[0], source.position[1], source.position[2] };
            output.distance = source.distance;
            output.faceIndex = source.face_index;
            output.material = readToken(index * identityCount + 2);
        }
    }
    return true;
}
OVPHYSX_DEPRECATED_CALL_END

template <class HitType, class Report>
bool reportSceneQueryHits(ovphysx_instance_handle_t handle,
                          ovstage_instance_t* stage,
                          const ovphysx_scene_query_hit_t* hits,
                          uint32_t count,
                          const Report& report,
                          std::unique_lock<std::mutex>& lock)
{
    if (count == 0)
    {
        return true;
    }

    // A callback may issue another query and invalidate the SDK's hit buffer.
    std::vector<HitType> converted(count);
    if (!convertSceneQueryHits(handle, stage, hits, count, converted.data()))
    {
        return false;
    }
    // User callbacks can issue a query or close the attachment.
    lock.unlock();
    for (const auto& hit : converted)
    {
        if (!report(hit))
        {
            break;
        }
    }
    return true;
}

ovphysx_scene_query_geometry_desc_t makeSphereGeometry(float radius,
                                                       const isaacsim::physics::registration::Float3& position)
{
    ovphysx_scene_query_geometry_desc_t geometry{};
    geometry.type = OVPHYSX_SCENE_QUERY_GEOMETRY_SPHERE;
    geometry.sphere.radius = radius;
    geometry.sphere.position[0] = position.x;
    geometry.sphere.position[1] = position.y;
    geometry.sphere.position[2] = position.z;
    return geometry;
}

ovphysx_scene_query_geometry_desc_t makeBoxGeometry(const isaacsim::physics::registration::Float3& halfExtent,
                                                    const isaacsim::physics::registration::Float3& position,
                                                    const isaacsim::physics::registration::Float4& rotation)
{
    ovphysx_scene_query_geometry_desc_t geometry{};
    geometry.type = OVPHYSX_SCENE_QUERY_GEOMETRY_BOX;
    geometry.box.half_extent[0] = halfExtent.x;
    geometry.box.half_extent[1] = halfExtent.y;
    geometry.box.half_extent[2] = halfExtent.z;
    geometry.box.position[0] = position.x;
    geometry.box.position[1] = position.y;
    geometry.box.position[2] = position.z;
    geometry.box.rotation[0] = rotation.x;
    geometry.box.rotation[1] = rotation.y;
    geometry.box.rotation[2] = rotation.z;
    geometry.box.rotation[3] = rotation.w;
    return geometry;
}

/**
 * @brief Makes each call of a registered table entry hold the adapter it calls.
 * @details The registry's copies of the tables outlive the registration, so a call can start after the adapter is
 * destroyed, or be in progress when the engine shuts down. A call after then returns @p unloaded without reaching the
 * adapter; a call in progress keeps it alive until it returns.
 * @param[in,out] function Entry whose callback refers to the adapter.
 * @param[in] adapter The adapter the callback refers to.
 * @param[in] unloaded Result of a call after the adapter is destroyed.
 */
template <typename Result, typename... Args>
void holdAdapterDuringCalls(std::function<Result(Args...)>& function,
                            const std::weak_ptr<OvPhysxAdapter>& adapter,
                            typename std::function<Result(Args...)>::result_type unloaded)
{
    function = [adapter, call = std::move(function), unloaded](Args... args) -> Result
    {
        const std::shared_ptr<OvPhysxAdapter> held = adapter.lock();
        if (!held)
        {
            return unloaded;
        }
        return call(std::forward<Args>(args)...);
    };
}

/**
 * @brief Makes each call of a registered table entry without a result hold the adapter it calls.
 * @details A call after the adapter is destroyed does nothing.
 * @param[in,out] function Entry whose callback refers to the adapter.
 * @param[in] adapter The adapter the callback refers to.
 */
template <typename... Args>
void holdAdapterDuringCalls(std::function<void(Args...)>& function, const std::weak_ptr<OvPhysxAdapter>& adapter)
{
    function = [adapter, call = std::move(function)](Args... args)
    {
        if (const std::shared_ptr<OvPhysxAdapter> held = adapter.lock())
        {
            call(std::forward<Args>(args)...);
        }
    };
}

} // namespace

// ----------------------------------------------------------------------------
// Construction / destruction
// ----------------------------------------------------------------------------

std::shared_ptr<OvPhysxAdapter> OvPhysxAdapter::create()
{
    return std::shared_ptr<OvPhysxAdapter>(new OvPhysxAdapter());
}

OvPhysxAdapter::GlobalLifecycleGuard::GlobalLifecycleGuard()
{
    initializeGlobalState();
}

OvPhysxAdapter::GlobalLifecycleGuard::~GlobalLifecycleGuard()
{
    releaseGlobalState();
}

OvPhysxAdapter::OvPhysxAdapter()
{
    checkResult(ovphysx_create_instance(&m_handle), "OvPhysxAdapter::create");
}

OvPhysxAdapter::~OvPhysxAdapter()
{
    unregisterFromManager();
    // Defensive: detach any borrowed Stage still attached if _doClose wasn't called.
    // The Stage is caller-owned, so it is only detached here, never destroyed.
    const bool detached = _detachOvstage();
    if (m_handle != OVPHYSX_INVALID_HANDLE)
    {
        // A failed detach keeps the registration; the instance is destroyed regardless, so drop it.
        if (!detached)
        {
            details::unregisterAttachedStage(m_handle);
            releasePoseOutputQueries(m_handle, m_poseOutputQueries);
            m_publicationCache.queries.clear();
        }
        ovphysx_destroy_instance(m_handle);
        m_handle = OVPHYSX_INVALID_HANDLE;
    }
}

// ----------------------------------------------------------------------------
// Registration
// ----------------------------------------------------------------------------

size_t OvPhysxAdapter::registerWithManager(const std::string& name)
{
    isaacsim::physics::registration::SimulationBackend simulation;
    _buildSimulationBackend(simulation);

    const isaacsim::physics::registration::SimulationId simulationId =
        isaacsim::physics::registration::registerSimulation(simulation, name);
    if (simulationId == isaacsim::physics::registration::g_kInvalidSimulationId)
    {
        throw std::runtime_error("OvPhysxAdapter: registerSimulation returned g_kInvalidSimulationId");
    }

    m_simulationId = simulationId.id;
    return m_simulationId;
}

void OvPhysxAdapter::unregisterFromManager()
{
    if (m_simulationId == isaacsim::physics::registration::g_kInvalidSimulationId.id)
    {
        return;
    }
    isaacsim::physics::registration::unregisterSimulation(isaacsim::physics::registration::SimulationId(m_simulationId));
    m_simulationId = isaacsim::physics::registration::g_kInvalidSimulationId.id;
}

// ----------------------------------------------------------------------------
// SimulationBackend construction
// ----------------------------------------------------------------------------

/** @brief Engine execution of one Physics participant: solves and, unless disabled, publishes body transforms. */
class OvPhysxAdapter::Execution final : public isaacsim::physics::registration::EngineExecution
{
public:
    explicit Execution(std::shared_ptr<OvPhysxAdapter> adapter) : m_adapter(std::move(adapter))
    {
    }
    ~Execution() override
    {
        static_cast<void>(_unsubscribeObjectChanges());
    }
    Execution(const Execution&) = delete;
    Execution& operator=(const Execution&) = delete;

    bool supportsOutputRate() const noexcept override
    {
        return true;
    }

    bool producesPhysicsOutputs() const noexcept override
    {
        return true;
    }

    std::optional<std::vector<std::string>> getOutputs() const override
    {
        if (!m_publishTransforms)
        {
            return std::vector<std::string>{};
        }
        // Local poses survive transport; only dynamic bodies reset their stacks. World matrices and journals stay here.
        return std::vector<std::string>{ g_kLocalMatrixAttribute, g_kResetXformStackAttribute };
    }

    isaacsim::common::interfaces::Result<void> setPublishTransforms(bool enabled) override
    {
        if (m_closeRequired)
        {
            return _failure(isaacsim::common::interfaces::StatusCode::ePreconditionFailed,
                            "Transform publication must be configured before physics initialization");
        }
        m_publishTransforms = enabled;
        return {};
    }

    isaacsim::common::ovstage::NativeOutputWrites lastOutputWrites() const noexcept override
    {
        // Each publication writes only the journal, the poses of the bodies it lists and the worlds derived from them,
        // and stack resets of the dynamic bodies it publishes for the first time.
        return m_lastOutputWrites.load(std::memory_order_relaxed);
    }

    isaacsim::common::interfaces::Result<void> setHierarchyComputationModel(HierarchyComputationModel model) override
    {
        switch (model)
        {
        case HierarchyComputationModel::eAuto:
        case HierarchyComputationModel::eCpu:
        case HierarchyComputationModel::eGpu:
            break;
        default:
            return _failure(
                isaacsim::common::interfaces::StatusCode::eInvalidArgument, "Unknown hierarchy computation model");
        }
        if (m_closeRequired)
        {
            return _failure(isaacsim::common::interfaces::StatusCode::ePreconditionFailed,
                            "Hierarchy computation must be configured before physics initialization");
        }
        m_hierarchyComputationModel = model;
        return {};
    }

    isaacsim::common::interfaces::Result<void> initialize(
        const isaacsim::common::ovstage::NativeInitialization& initialization) override
    {
        // A legacy session, even one without a stage, or another participant already uses the engine.
        if (m_adapter->m_initialized || m_adapter->_doHasAttachedStage() || m_adapter->m_participantOwned.exchange(true))
        {
            return _failure(isaacsim::common::interfaces::StatusCode::ePreconditionFailed,
                            "The selected physics engine is already attached or used by another Physics participant");
        }
        // A failed attach may still hold the stage, so close() is owed from here on.
        m_closeRequired = true;
        if (!m_adapter->_doInitialize(initialization.stage.stage, std::to_string(initialization.stage.stageId).c_str(),
                                      initialization.inputOrdinal))
        {
            return _failure(isaacsim::common::interfaces::StatusCode::eInternalError, "OVPhysX initialization failed");
        }
        if (!m_adapter->_doWarmUp())
        {
            return _failure(isaacsim::common::interfaces::StatusCode::eInternalError, "OVPhysX warmup failed");
        }
        // Discovery reads every rigid actor, so cache it until OVPhysX reports an object change.
        m_objectChanges = subscribeKinematicActorChanges(m_adapter->m_handle, m_adapter->m_kinematicActorsStale);
        if (m_objectChanges == OVPHYSX_INVALID_SUBSCRIPTION_ID)
        {
            ISAACSIM_LOG_WARN(
                g_kLogger, "Cannot observe OVPhysX object changes; kinematic bodies are rediscovered each step");
        }
        m_adapter->m_kinematicActorsStale = false;
        _refreshKinematicActors();
        size_t directGpuKinematics = 0;
        const auto& actors = m_kinematicActors;
        for (const auto& actor : actors)
        {
            const auto* scene = actor.second->getScene();
            directGpuKinematics += scene && scene->getFlags().isSet(::physx::PxSceneFlag::eENABLE_DIRECT_GPU_API) ? 1 : 0;
        }
        if (directGpuKinematics)
        {
            // Scene-driven pose updates are rejected before accessing CPU poses in Direct GPU mode.
            ISAACSIM_LOG_WARN(g_kLogger,
                              "{} kinematic bodies are in direct-GPU PhysX scenes; they cannot follow scene poses",
                              directGpuKinematics);
        }
        syncKinematicTargets(m_adapter->m_ovstage, m_adapter->m_publicationCache.queries, actors,
                             { 0, static_cast<ovstage_ordinal_t>(initialization.inputOrdinal), false }, m_kinematicInputs,
                             /*initialize=*/true);
        // Publish the warmed-up initial transforms at the reserved initialization ordinal, before time zero.
        auto outputWrites = isaacsim::common::ovstage::NativeOutputWrites::eNone;
        const bool failed = m_publishTransforms &&
                            m_adapter->_doPublishTransformsAt(initialization.inputOrdinal, initialization.outputOrdinal,
                                                              /*requireJournal=*/true, m_hierarchyComputationModel,
                                                              &m_kinematicActors, &outputWrites) ==
                                isaacsim::physics::registration::PublicationResult::eFailed;
        m_lastOutputWrites.store(outputWrites, std::memory_order_relaxed);
        if (failed)
        {
            return _failure(
                isaacsim::common::interfaces::StatusCode::eInternalError, "OVPhysX initial state publication failed");
        }
        return {};
    }

    isaacsim::common::interfaces::Result<bool> execute(const isaacsim::common::ovstage::NativeActivation& activation) override
    {
        // Until this activation publishes, it reports that it wrote nothing.
        m_lastOutputWrites.store(isaacsim::common::ovstage::NativeOutputWrites::eNone, std::memory_order_relaxed);
        if (!m_adapter->m_ovstage)
        {
            return _failure(isaacsim::common::interfaces::StatusCode::ePreconditionFailed,
                            "OVPhysX is no longer attached to the simulation's stage");
        }
        // Time zero does not integrate. Forces that participants applied through entity views since the previous step
        // act in this one. Legacy step subscribers must not run here: the host has exclusive use of the stage.
        // Publication dereferences the cached actors, so refresh them even when this activation does not integrate.
        if (m_objectChanges == OVPHYSX_INVALID_SUBSCRIPTION_ID || m_adapter->m_kinematicActorsStale.exchange(false))
        {
            _refreshKinematicActors();
        }
        if (activation.elapsed.count())
        {
            syncKinematicTargets(m_adapter->m_ovstage, m_adapter->m_publicationCache.queries, m_kinematicActors,
                                 { static_cast<ovstage_ordinal_t>(activation.inputStartOrdinal),
                                   static_cast<ovstage_ordinal_t>(activation.inputOrdinal), true },
                                 m_kinematicInputs);
            m_adapter->_doSimulate(
                static_cast<float>(static_cast<double>(activation.elapsed.count()) * 1e-9), 0.0f, /*notify=*/false);
        }
        if (!m_publishTransforms || !activation.publishesOutput)
        {
            return false;
        }
        auto outputWrites = isaacsim::common::ovstage::NativeOutputWrites::eNone;
        const auto output = m_adapter->_doPublishTransformsAt(activation.inputOrdinal, activation.outputOrdinal,
                                                              /*requireJournal=*/true, m_hierarchyComputationModel,
                                                              &m_kinematicActors, &outputWrites);
        m_lastOutputWrites.store(outputWrites, std::memory_order_relaxed);
        if (output == isaacsim::physics::registration::PublicationResult::eFailed)
        {
            return _failure(
                isaacsim::common::interfaces::StatusCode::eInternalError, "OVPhysX output publication failed");
        }
        return output == isaacsim::physics::registration::PublicationResult::eOutput;
    }

    isaacsim::common::interfaces::Result<void> close() override
    {
        if (!m_closeRequired)
        {
            return {};
        }
        if (!_unsubscribeObjectChanges())
        {
            return _failure(isaacsim::common::interfaces::StatusCode::eInternalError,
                            "OVPhysX did not confirm that it stopped object-change callbacks");
        }
        if (!m_adapter->_doClose())
        {
            return _failure(isaacsim::common::interfaces::StatusCode::eInternalError,
                            "OVPhysX did not confirm that it released the stage");
        }
        m_closeRequired = false;
        m_adapter->m_participantOwned = false;
        return {};
    }

private:
    static isaacsim::common::interfaces::Unexpected _failure(isaacsim::common::interfaces::StatusCode code,
                                                             std::string message)
    {
        return isaacsim::common::interfaces::Unexpected(
            isaacsim::common::interfaces::Status{ code, std::move(message), { { "subsystem", std::string("physx") } } });
    }

    /** @brief Rediscovers kinematic actors and the paths that transform publication treats as kinematic. */
    void _refreshKinematicActors()
    {
        m_kinematicActors = readKinematicActors(m_adapter->m_handle, m_adapter->m_ovstage);
        m_adapter->m_kinematicPaths.clear();
        for (const auto& actor : m_kinematicActors)
        {
            m_adapter->m_kinematicPaths.insert(actor.first);
        }
    }

    /**
     * @brief Stops object-change callbacks, retaining the subscription on failure so close can be retried.
     * @return True if the subscription was released or was already absent.
     */
    bool _unsubscribeObjectChanges() noexcept
    {
        if (m_objectChanges == OVPHYSX_INVALID_SUBSCRIPTION_ID)
        {
            return true;
        }
        if (ovphysx_unsubscribe_object_changes(m_adapter->m_handle, m_objectChanges).status != OVPHYSX_API_SUCCESS)
        {
            ISAACSIM_LOG_WARN(g_kLogger, "Cannot stop observing OVPhysX object changes");
            return false;
        }
        m_objectChanges = OVPHYSX_INVALID_SUBSCRIPTION_ID;
        m_kinematicActors.clear();
        return true;
    }

    std::shared_ptr<OvPhysxAdapter> m_adapter;
    HierarchyComputationModel m_hierarchyComputationModel{ HierarchyComputationModel::eAuto };
    bool m_publishTransforms = true;
    // Borrowed SDK actors. The engine does not apply stage edits after attachment, so they stay valid until an
    // object-change callback marks them stale; OVPhysX runs that callback before it destroys any actor.
    std::map<ovx_primpath_t, ::physx::PxRigidDynamic*> m_kinematicActors;
    ovphysx_subscription_id_t m_objectChanges = OVPHYSX_INVALID_SUBSCRIPTION_ID;
    std::map<ovx_primpath_t, std::array<double, 16>> m_kinematicInputs;
    bool m_closeRequired = false;
    // What this execution's latest publication wrote: written on the participant's worker during an activation and
    // read by its host after it, whose own synchronization orders the two, so relaxed ordering suffices.
    std::atomic<isaacsim::common::ovstage::NativeOutputWrites> m_lastOutputWrites{
        isaacsim::common::ovstage::NativeOutputWrites::eNone
    };
};

void OvPhysxAdapter::_buildSimulationBackend(isaacsim::physics::registration::SimulationBackend& simulation)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "OvPhysxAdapter._buildSimulationBackend");

    // The registry must not keep the adapter alive in a cycle. A constructed
    // execution object retains it while native resources remain in use.
    std::weak_ptr<OvPhysxAdapter> weak = shared_from_this();
    simulation.executionFactory =
        [weak]() -> isaacsim::common::interfaces::Result<std::shared_ptr<isaacsim::physics::registration::EngineExecution>>
    {
        using isaacsim::common::interfaces::Status;
        using isaacsim::common::interfaces::StatusCode;
        using isaacsim::common::interfaces::Unexpected;
        auto adapter = weak.lock();
        if (!adapter)
        {
            return Unexpected(Status{ StatusCode::ePreconditionFailed, "The OVPhysX engine is no longer loaded", {} });
        }
        return std::shared_ptr<isaacsim::physics::registration::EngineExecution>(
            std::make_shared<Execution>(std::move(adapter)));
    };
    auto& simulationFunctions = simulation.simulationFunctions;

    // While a Physics participant owns the engine, the legacy manager must not attach, detach, step, or publish it.
    const auto ownedByParticipant = [this](const char* operation)
    {
        if (!m_participantOwned)
        {
            return false;
        }
        ISAACSIM_LOG_ERROR(g_kLogger, "OvPhysxAdapter: {} refused: a Physics participant owns the engine", operation);
        return true;
    };
    simulationFunctions.initialize = [this, ownedByParticipant](void* ovstage, const char* usdIdentifier)
    { return !ownedByParticipant("initialize") && _doInitialize(ovstage, usdIdentifier); };
    simulationFunctions.close = [this, ownedByParticipant]() { return !ownedByParticipant("close") && _doClose(); };
    simulationFunctions.getAttachedStage = [this]() { return _doGetAttachedStage(); };
    simulationFunctions.hasAttachedStage = [this]() { return _doHasAttachedStage(); };
    simulationFunctions.simulateAsynchronously = [this, ownedByParticipant](float elapsed, float current)
    {
        if (!ownedByParticipant("simulateAsynchronously"))
        {
            _doSimulateAsynchronously(elapsed, current);
        }
    };
    simulationFunctions.simulate = [this, ownedByParticipant](float elapsed, float current)
    {
        if (!ownedByParticipant("simulate"))
        {
            _doSimulate(elapsed, current);
        }
    };
    simulationFunctions.fetchResults = [this, ownedByParticipant]()
    {
        if (!ownedByParticipant("fetchResults"))
        {
            _doFetchResults();
        }
    };
    simulationFunctions.checkResults = [this, ownedByParticipant]()
    { return ownedByParticipant("checkResults") || _doCheckResults(); };
    simulationFunctions.publishTransformsToStage = [this, ownedByParticipant]()
    { return !ownedByParticipant("publishTransformsToStage") && _doPublishTransformsToStage(); };
    simulationFunctions.flushChanges = [this, ownedByParticipant]()
    {
        if (!ownedByParticipant("flushChanges"))
        {
            _doFlushChanges();
        }
    };
    simulationFunctions.pauseChangeTracking = [this](bool pause) { _doPauseChangeTracking(pause); };
    simulationFunctions.isChangeTrackingPaused = [this]() { return _doIsChangeTrackingPaused(); };
    simulationFunctions.subscribePhysicsContactReportEvents =
        [this](isaacsim::physics::registration::OnContactReportEventFunction callback)
    { return _doSubscribeContactReport(std::move(callback)); };
    simulationFunctions.unsubscribePhysicsContactReportEvents =
        [this](isaacsim::physics::registration::SubscriptionId subscriptionId)
    { _doUnsubscribeContactReport(subscriptionId); };
    simulationFunctions.getSimulationTimeStepsPerSecond =
        [this](int64_t stageId, isaacsim::physics::registration::PathToken scenePath)
    { return _doGetTimeStepsPerSecond(stageId, scenePath); };
    simulationFunctions.getSimulationTimestamp = [this]() { return _doGetTimestamp(); };
    simulationFunctions.getSimulationStepCount = [this]() { return _doGetStepCount(); };
    simulationFunctions.subscribePhysicsOnStepEvents =
        [this](bool preStep, int order, isaacsim::physics::registration::OnPhysicsStepEventFunction callback)
    { return _doSubscribeStepEvents(preStep, order, std::move(callback)); };
    simulationFunctions.unsubscribePhysicsOnStepEvents =
        [this](isaacsim::physics::registration::SubscriptionId subscriptionId)
    { _doUnsubscribeStepEvents(subscriptionId); };
    simulationFunctions.isCapableOfSimulating = [this](const char** schemaNames, size_t count, bool* isCapable)
    { return _doIsCapableOfSimulating(schemaNames, count, isCapable); };

    _fillSceneQueryFunctions(simulation.sceneQueryFunctions);

    // The callbacks above refer to this adapter; each call holds it, so a call through a copy of the tables never
    // reaches a destroyed one. Unloaded, nothing is attached, pending or subscribed.
    holdAdapterDuringCalls(simulationFunctions.initialize, weak, false);
    holdAdapterDuringCalls(simulationFunctions.close, weak, true);
    holdAdapterDuringCalls(simulationFunctions.getAttachedStage, weak, 0);
    holdAdapterDuringCalls(simulationFunctions.hasAttachedStage, weak, false);
    holdAdapterDuringCalls(simulationFunctions.simulateAsynchronously, weak);
    holdAdapterDuringCalls(simulationFunctions.simulate, weak);
    holdAdapterDuringCalls(simulationFunctions.fetchResults, weak);
    holdAdapterDuringCalls(simulationFunctions.checkResults, weak, true);
    holdAdapterDuringCalls(simulationFunctions.publishTransformsToStage, weak, false);
    holdAdapterDuringCalls(simulationFunctions.flushChanges, weak);
    holdAdapterDuringCalls(simulationFunctions.pauseChangeTracking, weak);
    holdAdapterDuringCalls(simulationFunctions.isChangeTrackingPaused, weak, false);
    holdAdapterDuringCalls(simulationFunctions.subscribePhysicsContactReportEvents, weak,
                           isaacsim::physics::registration::g_kInvalidSubscriptionId);
    holdAdapterDuringCalls(simulationFunctions.unsubscribePhysicsContactReportEvents, weak);
    holdAdapterDuringCalls(simulationFunctions.getSimulationTimeStepsPerSecond, weak, 0);
    holdAdapterDuringCalls(simulationFunctions.getSimulationTimestamp, weak, 0);
    holdAdapterDuringCalls(simulationFunctions.getSimulationStepCount, weak, 0);
    holdAdapterDuringCalls(simulationFunctions.subscribePhysicsOnStepEvents, weak,
                           isaacsim::physics::registration::g_kInvalidSubscriptionId);
    holdAdapterDuringCalls(simulationFunctions.unsubscribePhysicsOnStepEvents, weak);
    holdAdapterDuringCalls(simulationFunctions.isCapableOfSimulating, weak, false);
    auto& sceneQueryFunctions = simulation.sceneQueryFunctions;
    holdAdapterDuringCalls(sceneQueryFunctions.raycastClosest, weak, false);
    holdAdapterDuringCalls(sceneQueryFunctions.raycastAny, weak, false);
    holdAdapterDuringCalls(sceneQueryFunctions.raycastAll, weak);
    holdAdapterDuringCalls(sceneQueryFunctions.sweepSphereClosest, weak, false);
    holdAdapterDuringCalls(sceneQueryFunctions.sweepSphereAny, weak, false);
    holdAdapterDuringCalls(sceneQueryFunctions.sweepSphereAll, weak);
    holdAdapterDuringCalls(sceneQueryFunctions.sweepBoxClosest, weak, false);
    holdAdapterDuringCalls(sceneQueryFunctions.sweepBoxAny, weak, false);
    holdAdapterDuringCalls(sceneQueryFunctions.sweepBoxAll, weak);
    holdAdapterDuringCalls(sceneQueryFunctions.overlapSphere, weak, 0);
    holdAdapterDuringCalls(sceneQueryFunctions.overlapSphereAny, weak, false);
    holdAdapterDuringCalls(sceneQueryFunctions.overlapBox, weak, 0);
    holdAdapterDuringCalls(sceneQueryFunctions.overlapBoxAny, weak, false);
}

// ----------------------------------------------------------------------------
// ovstage attach/detach (the Stage is caller-owned; the adapter borrows it)
// ----------------------------------------------------------------------------

bool OvPhysxAdapter::_detachOvstage()
{
    std::lock_guard<std::mutex> lock(m_sceneQueryMutex);
    if (m_ovstage == nullptr)
    {
        return true;
    }
    // Stop callbacks before clearing their state. A failed unsubscribe retains the attachment for retry.
    if (m_legacyObjectChanges != OVPHYSX_INVALID_SUBSCRIPTION_ID)
    {
        if (ovphysx_unsubscribe_object_changes(m_handle, m_legacyObjectChanges).status != OVPHYSX_API_SUCCESS)
        {
            ISAACSIM_LOG_WARN(g_kLogger, "Cannot stop observing legacy OVPhysX object changes");
            return false;
        }
        m_legacyObjectChanges = OVPHYSX_INVALID_SUBSCRIPTION_ID;
    }
    m_legacyObservationAttempted = false;
    m_legacyKinematicPathsStale = true;
    // Detach invalidates queries. Release the publish selectors and the cached stage queries while the stage is
    // still attached.
    releasePoseOutputQueries(m_handle, m_poseOutputQueries);
    m_publicationCache.queries.clear();
    // The Stage is caller-owned, so only detach it -- never destroy it. On a failed
    // detach ovphysx still references the Stage, so keep m_ovstage set and report the
    // failure so the caller retries rather than proceeds with inconsistent state.
    const details::TaskResult result = details::completeTask(m_handle, ovphysx_detach_ovstage(m_handle));
    if (result.status != OVPHYSX_API_SUCCESS)
    {
        ISAACSIM_LOG_ERROR(g_kLogger, "OvPhysxAdapter::_detachOvstage: ovphysx_detach_ovstage failed: {}", result.error);
        return false;
    }
    details::unregisterAttachedStage(m_handle);
    m_ovstage = nullptr;
    m_kinematicPaths.clear();
    return true;
}

// ----------------------------------------------------------------------------
// SimulationFunctions implementations
// ----------------------------------------------------------------------------

bool OvPhysxAdapter::_doInitialize(void* callerOvstage, const char* usdIdentifier, ovstage_ordinal_t inputOrdinal)
{
    // The adapter is process-global and may be re-initialized for a new stage (each
    // test/scene calls initialize on the same instance). Detach any borrowed Stage
    // from a previous initialize first; if detach fails the old Stage is still
    // attached, so abort rather than attach a new one over it. m_attachedStageId is
    // left untouched on that abort, so getAttachedStage() keeps reporting the Stage
    // that is still attached.
    if (!_detachOvstage())
    {
        return false;
    }

    // The detach succeeded (or nothing was attached): nothing is attached now, so
    // getAttachedStage() must read 0 until a new attach succeeds below. The id is
    // committed only on a success path, so a failed attach cannot leave a stale id
    // (getAttachedStage() == 0 after a failed initialize).
    m_attachedStageId = 0;
    m_initialized = false;
    m_stepCount = 0;
    m_warmedUp = false;
    m_timestamp = 0;
    // Drop any step dispatched against the previous stage: its op index does not carry over,
    // and its post-step event must not fire against the new one.
    m_hasPendingStep = false;
    m_postStepPending = false;
    m_transformJournal.restart();
    m_journalPaths.reset();
    m_writtenPaths.reset();
    m_resetBodies.clear();
    m_gpuHierarchy = false;

    // ovphysx parses physics from the caller-owned ovstage. The USD identifier (a
    // StageCache id as a string, or "0") is only republished via getAttachedStage();
    // the tensor views no longer read USD metadata through it.
    const int64_t stageId = usdIdentifier ? std::strtoll(usdIdentifier, nullptr, 10) : 0;

    // Dual-input contract: ovphysx consumes the caller-owned ovstage directly. A
    // null Stage is an explicit empty scene; a non-null Stage is attached and
    // borrowed (never owned/destroyed here).
    ovstage_instance_t* stage = static_cast<ovstage_instance_t*>(callerOvstage);
    if (stage == nullptr)
    {
        m_ovstage = nullptr;
        m_attachedStageId = stageId;
        m_initialized = true;
        return true;
    }

    // Temporary native-stage dependency: the SDK attachment calls
    // ovstage_get_usd_stage_id outside the C vtable and requires the concrete
    // OVStage instance. A forwarding decorator cannot be passed here. Future
    // integration should remove this dependency when SDK attachment supports
    // decorating instances and the engine can use timestamp-aware stage access.
    std::lock_guard<std::mutex> lock(m_sceneQueryMutex);
    const details::TaskResult attached =
        details::completeTask(m_handle, ovphysx_attach_ovstage(m_handle, stage, inputOrdinal));
    if (attached.status != OVPHYSX_API_SUCCESS)
    {
        ISAACSIM_LOG_ERROR(g_kLogger, "OvPhysxAdapter::_doInitialize: ovphysx_attach_ovstage failed: {}", attached.error);
        return false;
    }
    m_ovstage = stage;
    // The test runner enables DirectGPU through suppress-readback before attach.
    details::registerAttachedStage(m_handle, stage, isSuppressReadbackEnabled());
    m_gpuHierarchy = offersGpuHierarchyModel(stage);
    m_attachedStageId = stageId;
    m_initialized = true;
    return true;
}

bool OvPhysxAdapter::_doClose()
{
    if (!m_initialized)
    {
        return true;
    }
    // Keep the instance's state intact if detach fails so the Stage is not lost
    // while ovphysx still owns it; a later _doClose/destructor can retry. Report
    // the failure so the caller keeps the Stage alive rather than freeing it.
    if (!_detachOvstage())
    {
        return false;
    }
    m_initialized = false;
    m_attachedStageId = 0;
    return true;
}

int64_t OvPhysxAdapter::_doGetAttachedStage()
{
    return m_attachedStageId;
}

void OvPhysxAdapter::_doSimulateAsynchronously(float elapsed, float /*current*/)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(
        s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "OvPhysxAdapter._doSimulateAsynchronously");

    if (!m_initialized)
    {
        return;
    }

    m_lastStepElapsed = elapsed;
    _fireStepSubscribers(/*preStep=*/true, elapsed);

    // Deliver the post-step notification only after successful task completion.
    // A rejected step or a fetch with nothing dispatched stays silent.
    m_postStepPending = true;

    if (m_handle != OVPHYSX_INVALID_HANDLE)
    {
        ovphysx_enqueue_result_t result = ovphysx_step(m_handle, elapsed);
        if (result.status != OVPHYSX_API_SUCCESS)
        {
            m_postStepPending = false;
            checkResult(ovphysx_result_t{ result.status }, "OvPhysxAdapter::_doSimulateAsynchronously");
        }
        // Reads queue behind the step on this instance, so any read from here on
        // sees post-step state and must not reuse a snapshot taken before it.
        details::advanceSceneEpoch();
        m_pendingStepTask = result;
        m_hasPendingStep = true;
    }

    ++m_stepCount;
    ++m_timestamp;
    // Post-step subscribers fire in _doFetchResults after the step task completes,
    // so they observe settled physics state rather than the pre-wait snapshot.
}

void OvPhysxAdapter::_doSimulate(float elapsed, float current, bool notify)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "OvPhysxAdapter._doSimulate");

    static_cast<void>(current);
    if (!m_initialized)
    {
        return;
    }

    if (notify)
    {
        _fireStepSubscribers(/*preStep=*/true, elapsed);
    }

    if (m_handle != OVPHYSX_INVALID_HANDLE)
    {
        const ovphysx_result_t result = ovphysx_step_sync(m_handle, elapsed);
        // The step changed every body state, so reads after it must not reuse a
        // velocity snapshot taken with an earlier pose read.
        details::advanceSceneEpoch();
        checkResult(result, "OvPhysxAdapter::_doSimulate");
    }

    ++m_stepCount;
    ++m_timestamp;

    if (notify)
    {
        _fireStepSubscribers(/*preStep=*/false, elapsed);
        _fireContactReportSubscribers();
    }
}

void OvPhysxAdapter::_doFetchResults()
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "OvPhysxAdapter._doFetchResults");

    if (!m_initialized)
    {
        return;
    }

    if (m_hasPendingStep && m_handle != OVPHYSX_INVALID_HANDLE)
    {
        const details::TaskResult result = details::completeTask(m_handle, m_pendingStepTask);
        m_hasPendingStep = false;
        if (result.status != OVPHYSX_API_SUCCESS)
        {
            m_postStepPending = false;
            checkResult(result, "OvPhysxAdapter::_doFetchResults");
        }
    }

    // Post-step subscribers fire here -- once the step is complete -- so they observe settled
    // physics state. Gated on the owed notification, not on m_hasPendingStep: a _doCheckResults
    // poll may already have consumed the op index. fetchResults() is public and may also run
    // with nothing dispatched, or after a synchronous simulate() that fired its post-step
    // inline, and neither owes an event here.
    if (m_postStepPending)
    {
        m_postStepPending = false;
        _fireStepSubscribers(/*preStep=*/false, m_lastStepElapsed);
        _fireContactReportSubscribers();
    }
}

bool OvPhysxAdapter::_doCheckResults()
{
    // Non-blocking readiness poll. The synchronous path completes inside _doSimulate, so
    // only an in-flight asynchronous step can report not-ready.
    if (!m_hasPendingStep || m_handle == OVPHYSX_INVALID_HANDLE)
    {
        return true;
    }

    // A zero timeout makes this a poll rather than a wait.
    const details::TaskResult result = details::completeTask(m_handle, m_pendingStepTask, 0);

    if (result.status == OVPHYSX_API_TIMEOUT)
    {
        return false;
    }
    m_hasPendingStep = false;
    if (result.status != OVPHYSX_API_SUCCESS)
    {
        m_postStepPending = false;
        checkResult(result, "OvPhysxAdapter::_doCheckResults");
    }
    // This poll collected the task; fetch still owes its one post-step notification.
    return true;
}

void OvPhysxAdapter::_refreshLegacyKinematicPaths()
{
    // Subscribe before the first discovery; the query completes initial physics population. Legacy publication
    // needs only paths, so it does not retain borrowed SDK pointers. Stage edits are not drained into physics;
    // changing an attached body's dynamic/kinematic mode requires reopening the scene.
    if (!m_legacyObservationAttempted)
    {
        m_legacyObservationAttempted = true;
        m_legacyObjectChanges = subscribeKinematicActorChanges(m_handle, m_legacyKinematicPathsStale);
        if (m_legacyObjectChanges == OVPHYSX_INVALID_SUBSCRIPTION_ID)
        {
            ISAACSIM_LOG_WARN(
                g_kLogger,
                "Cannot observe legacy OVPhysX object changes; kinematic paths are rediscovered each publication");
        }
    }

    // A successful empty discovery is cached too. Clear the dirty flag before discovery so any callback during
    // the read leaves it set for the next publication. Without notifications, retain the uncached behavior.
    const bool stale = m_legacyKinematicPathsStale.exchange(false);
    if (m_legacyObjectChanges != OVPHYSX_INVALID_SUBSCRIPTION_ID && !stale)
    {
        return;
    }
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD,
                            "OvPhysxAdapter._refreshLegacyKinematicPaths.discover");
    try
    {
        std::set<ovx_primpath_t> paths;
        for (const auto& actor : readKinematicActors(m_handle, m_ovstage))
        {
            paths.insert(actor.first);
        }
        m_kinematicPaths.swap(paths);
    }
    catch (...)
    {
        m_legacyKinematicPathsStale = true;
        throw;
    }
}

bool OvPhysxAdapter::_doPublishTransformsToStage()
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "OvPhysxAdapter._doPublishTransformsToStage");

    // Transitional entry point for existing Next consumers. Remove this ordinal
    // selection and sealing when those consumers use the simulation owner. New
    // runtime endpoints call _doPublishTransformsAt with orchestration coordinates.
    if (!m_initialized || m_ovstage == nullptr || m_handle == OVPHYSX_INVALID_HANDLE)
    {
        return false;
    }
    // Settle an asynchronous step, whose post-step subscribers may write the stage, before choosing the ordinal.
    _doFetchResults();
    // This entry point reports failure as false; the manager does not catch exceptions.
    try
    {
        _refreshLegacyKinematicPaths();
    }
    catch (const std::exception& error)
    {
        ISAACSIM_LOG_ERROR(g_kLogger, "Unable to discover OVPhysX kinematic bodies: {}", error.what());
        return false;
    }
    ovstage_ordinal_t writeOrdinal = 0;
    if (!getNextOrdinal(m_ovstage, writeOrdinal))
    {
        return false;
    }
    // The legacy publication treats the transform journal as optional.
    if (_doPublishTransformsAt(writeOrdinal - 1, writeOrdinal, /*requireJournal=*/false) ==
        isaacsim::physics::registration::PublicationResult::eFailed)
    {
        return false;
    }
    return m_transformJournal.getLastOrdinal() != writeOrdinal || sealOrdinal(m_ovstage, writeOrdinal);
}

bool OvPhysxAdapter::_doWarmUp()
{
    // OVPhysX warmup is a real minimal solver step (about 1 ns), idempotent per stage; its result precedes time zero.
    // It does not advance the public clock or the step counter. OVPhysX can retain an empty articulation
    // selection if queried before its first solver step, so outputs are discovered only after it.
    if (m_warmedUp || m_stepCount != 0)
    {
        return true;
    }
    if (details::warmupSession(m_handle).status != OVPHYSX_API_SUCCESS)
    {
        const ovphysx_string_t error = ovphysx_get_last_error();
        ISAACSIM_LOG_ERROR(g_kLogger, "OvPhysxAdapter: initial physics warmup failed: {}",
                           std::string_view(error.ptr ? error.ptr : "", error.ptr ? error.length : 0));
        return false;
    }
    m_warmedUp = true;
    return true;
}

isaacsim::physics::registration::PublicationResult OvPhysxAdapter::_doPublishTransformsAt(
    ovstage_ordinal_t readOrdinal,
    ovstage_ordinal_t writeOrdinal,
    bool requireJournal,
    HierarchyComputationModel hierarchyModel,
    const KinematicActors* kinematicActors,
    isaacsim::common::ovstage::NativeOutputWrites* outputWrites)
{
    using PublicationResult = isaacsim::physics::registration::PublicationResult;
    if (!m_initialized || m_ovstage == nullptr || m_handle == OVPHYSX_INVALID_HANDLE || writeOrdinal <= readOrdinal)
    {
        return PublicationResult::eFailed;
    }

    // Settle the engine output before native publication. Read readiness and
    // retained-input protection belong to the endpoint; this path never chooses
    // an output ordinal or advances the stage's global write floor.
    _doFetchResults();

    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(
        s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "OvPhysxAdapter._doPublishTransformsAt.publish");

    if (hierarchyModel == HierarchyComputationModel::eGpu && !m_gpuHierarchy)
    {
        ISAACSIM_LOG_ERROR(g_kLogger, "GPU incremental hierarchy evaluation is unavailable for this attachment");
        return PublicationResult::eFailed;
    }

    bool wroteOutput = false;
    TransformJournalBatch journal;
    // Publish local transforms so hierarchy evaluation and joined hosts also update descendants. Dynamic
    // bodies reset their stacks; native kinematic outputs retain their parent frame for the next animation sample.
    // Bodies enter m_resetBodies when their first publication writes omni:resetXformStack.
    const size_t resetBodies = m_resetBodies.size();
    if (!publishCombinedObjectTransforms(m_handle, m_poseOutputQueries, m_ovstage, m_publicationCache, readOrdinal,
                                         writeOrdinal, m_resetBodies, wroteOutput, journal, m_kinematicPaths,
                                         kinematicActors))
    {
        return PublicationResult::eFailed;
    }

    // Confirm optional journal output without sealing. The endpoint reports
    // completion only after this method returns; orchestration advances the floor.
    // An unavailable journal can be omitted before mutation. Once a native
    // journal write is attempted, failure is uncertain output and must reach the
    // endpoint so it can fail the simulation instead of declaring completion.
    std::string journalFailure;
    bool journalPublished = false;
    if (wroteOutput && journal.valid && !journal.entries.empty())
    {
        journalPublished = m_transformJournal.publish(m_ovstage, journal, readOrdinal, writeOrdinal, &journalFailure);
        if (!journalPublished)
        {
            ISAACSIM_LOG_ERROR(g_kLogger, "Publish OVPhysX transform journal: {}", journalFailure);
            if (requireJournal)
            {
                return PublicationResult::eFailed;
            }
            ISAACSIM_LOG_WARN(
                g_kLogger, "Unable to publish the optional OVPhysX transform journal; consumers will query");
        }
    }
    const bool useGpuHierarchy = hierarchyModel != HierarchyComputationModel::eCpu && m_gpuHierarchy;
    // Explicit CPU evaluation prevents a GPU stage default from choosing the device at the floor advance.
    // Automatic selection retains the stage-default fallback if GPU evaluation is unavailable or fails.
    if (wroteOutput && (useGpuHierarchy || hierarchyModel == HierarchyComputationModel::eCpu))
    {
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD,
                                useGpuHierarchy ? "OvPhysxAdapter._doPublishTransformsAt.hierarchy.gpu" :
                                                  "OvPhysxAdapter._doPublishTransformsAt.hierarchy.cpu");

        const auto model = useGpuHierarchy ? OVSTAGE_HIERARCHY_COMPUTATION_MODEL_GPU_INCREMENTAL :
                                             OVSTAGE_HIERARCHY_COMPUTATION_MODEL_CPU_INCREMENTAL;
        if (!completeOvstageOperation(m_ovstage, ovstage_compute_hierarchy(m_ovstage, model, readOrdinal, writeOrdinal),
                                      "Derive OVPhysX body world matrices"))
        {
            if (useGpuHierarchy)
            {
                // Stop retrying a failed GPU model until the adapter attaches to another stage.
                m_gpuHierarchy = false;
            }
            if (hierarchyModel != HierarchyComputationModel::eAuto)
            {
                return PublicationResult::eFailed;
            }
            ISAACSIM_LOG_WARN(g_kLogger, "OVPhysX body world matrices are left to the write floor advance");
        }
    }
    auto writes = isaacsim::common::ovstage::NativeOutputWrites::eNone;
    if (wroteOutput)
    {
        m_transformJournal.advance(readOrdinal, writeOrdinal);
        // A valid journal batch lists exactly the bodies whose rows the publication wrote; an invalid one could not
        // name them.
        std::optional<std::vector<uint64_t>> written;
        if (journal.valid)
        {
            written.emplace();
            written->reserve(journal.entries.size());
            for (const auto& entry : journal.entries)
            {
                written->push_back(entry.primPath);
            }
        }
        // Which bodies a publication writes can change without a stage edit, as when an entity view disables a
        // kinematic body's simulation, so compare each journal with the one before it. A publication that also wrote
        // stack resets wrote more than its journal's poses.
        std::optional<std::vector<uint64_t>> paths = journalPublished ? written : std::nullopt;
        const bool resetsGrew = m_resetBodies.size() != resetBodies;
        const bool continued = paths && m_journalPaths && *paths == *m_journalPaths && !resetsGrew;
        m_journalPaths = std::move(paths);
        writes = details::classifyPublication(written, m_writtenPaths, continued, resetsGrew);
        // A publication whose rows were all masked, as for a disabled kinematic body, wrote nothing, so later
        // publications are compared with the last one that wrote.
        if (writes != isaacsim::common::ovstage::NativeOutputWrites::eNone)
        {
            m_writtenPaths = std::move(written);
        }
    }
    if (outputWrites)
    {
        *outputWrites = writes;
    }
    return wroteOutput ? PublicationResult::eOutput : PublicationResult::eNoOutput;
}

void OvPhysxAdapter::_doFlushChanges()
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "OvPhysxAdapter._doFlushChanges");

    // No-op: later world-state edits are not drained into physics yet.
    // Future integration must use ovphysx_update_from_ovstage; stepping alone
    // does not consume those edits. Tensor API writes follow their own path.
    // OVPhysX does not report objects that ovphysx_update_from_ovstage creates, so that integration must also set
    // m_kinematicActorsStale and m_legacyKinematicPathsStale, or the cached kinematic bodies miss them.
}

void OvPhysxAdapter::_doPauseChangeTracking(bool pause)
{
    m_changeTrackingPaused = pause;
}

bool OvPhysxAdapter::_doIsChangeTrackingPaused()
{
    return m_changeTrackingPaused;
}

isaacsim::physics::registration::SubscriptionId OvPhysxAdapter::_doSubscribeContactReport(
    isaacsim::physics::registration::OnContactReportEventFunction callback)
{
    auto subscriber =
        std::make_shared<const isaacsim::physics::registration::OnContactReportEventFunction>(std::move(callback));
    std::lock_guard<std::mutex> lock(m_subscriberMutex);
    size_t subscriptionId = m_nextSubscriptionId++;
    m_contactSubscribers.emplace(subscriptionId, std::move(subscriber));
    return isaacsim::physics::registration::SubscriptionId(subscriptionId);
}

void OvPhysxAdapter::_doUnsubscribeContactReport(isaacsim::physics::registration::SubscriptionId subscriptionId)
{
    // Destroyed after unlocking, as a subscriber's destruction may wait for a lock held by a caller of this mutex.
    decltype(m_contactSubscribers)::node_type removed;
    {
        std::lock_guard<std::mutex> lock(m_subscriberMutex);
        removed = m_contactSubscribers.extract(subscriptionId.id);
    }
}

uint32_t OvPhysxAdapter::_doGetTimeStepsPerSecond(int64_t /*stageId*/,
                                                  isaacsim::physics::registration::PathToken /*scenePath*/)
{
    return 60u;
}

uint64_t OvPhysxAdapter::_doGetTimestamp()
{
    return m_timestamp.load();
}

uint64_t OvPhysxAdapter::_doGetStepCount()
{
    return m_stepCount.load();
}

isaacsim::physics::registration::SubscriptionId OvPhysxAdapter::_doSubscribeStepEvents(
    bool preStep, int order, isaacsim::physics::registration::OnPhysicsStepEventFunction callback)
{
    StepSubscriber subscriber{ preStep, order,
                               std::make_shared<const isaacsim::physics::registration::OnPhysicsStepEventFunction>(
                                   std::move(callback)) };
    std::lock_guard<std::mutex> lock(m_subscriberMutex);
    size_t subscriptionId = m_nextSubscriptionId++;
    m_stepSubscribers.emplace(subscriptionId, std::move(subscriber));
    return isaacsim::physics::registration::SubscriptionId(subscriptionId);
}

void OvPhysxAdapter::_doUnsubscribeStepEvents(isaacsim::physics::registration::SubscriptionId subscriptionId)
{
    // Destroyed after unlocking, as a subscriber's destruction may wait for a lock held by a caller of this mutex.
    decltype(m_stepSubscribers)::node_type removed;
    {
        std::lock_guard<std::mutex> lock(m_subscriberMutex);
        removed = m_stepSubscribers.extract(subscriptionId.id);
    }
}

bool OvPhysxAdapter::_doIsCapableOfSimulating(const char** schemaNames, size_t count, bool* isCapable)
{
    static const char* s_kSupportedSchemas[] = {
        "PhysicsRigidBodyAPI",  "PhysicsCollisionAPI",   "PhysicsArticulationRootAPI",
        "PhysicsRevoluteJoint", "PhysicsPrismaticJoint", "PhysicsSphericalJoint",
        "PhysicsFixedJoint",    "PhysicsDistanceJoint",  "PhysicsD6Joint",
    };
    for (size_t i = 0; i < count; ++i)
    {
        isCapable[i] = false;
        for (auto* supportedSchema : s_kSupportedSchemas)
        {
            if (schemaNames[i] && std::string(schemaNames[i]) == supportedSchema)
            {
                isCapable[i] = true;
                break;
            }
        }
    }
    return true;
}

// ----------------------------------------------------------------------------
// Step subscriber dispatch
// ----------------------------------------------------------------------------

void OvPhysxAdapter::_fireStepSubscribers(bool preStep, float elapsed)
{
    // Collect matching subscribers under the lock, then fire and release them outside it.
    std::vector<std::pair<int, std::shared_ptr<const isaacsim::physics::registration::OnPhysicsStepEventFunction>>> subscribers;
    {
        std::lock_guard<std::mutex> lock(m_subscriberMutex);
        for (auto& subscriberEntry : m_stepSubscribers)
        {
            if (subscriberEntry.second.preStep == preStep)
            {
                subscribers.emplace_back(subscriberEntry.second.order, subscriberEntry.second.callback);
            }
        }
    }
    // m_stepSubscribers iterates in subscription order (increasing id); keep it for equal orders.
    std::stable_sort(subscribers.begin(), subscribers.end(),
                     [](const auto& left, const auto& right) { return left.first < right.first; });

    isaacsim::physics::registration::PhysicsStepContext context{};
    context.simulationId = isaacsim::physics::registration::SimulationId(m_simulationId);
    context.scenePath = 0;

    for (auto& subscriber : subscribers)
    {
        try
        {
            (*subscriber.second)(elapsed, context);
        }
        catch (...)
        {
        }
    }
}

void OvPhysxAdapter::_fireContactReportSubscribers()
{
    // Collect matching subscribers under the lock, then fire and release them outside it (mirrors
    // _fireStepSubscribers). Skip the engine query entirely when nobody is listening.
    std::vector<std::shared_ptr<const isaacsim::physics::registration::OnContactReportEventFunction>> subscribers;
    {
        std::lock_guard<std::mutex> lock(m_subscriberMutex);
        subscribers.reserve(m_contactSubscribers.size());
        for (auto& subscriberEntry : m_contactSubscribers)
        {
            subscribers.push_back(subscriberEntry.second);
        }
    }
    if (subscribers.empty() || m_handle == OVPHYSX_INVALID_HANDLE)
    {
        return;
    }

    details::ContactReport report;
    try
    {
        report = details::readContactReport(m_handle, m_ovstage, m_attachedStageId);
    }
    catch (const std::exception& error)
    {
        ISAACSIM_LOG_ERROR(g_kLogger, "Unable to read OVPhysX contact events: {}", error.what());
        return;
    }

    for (auto& callback : subscribers)
    {
        try
        {
            (*callback)(report.headers, report.points, report.anchors);
        }
        catch (...)
        {
            ISAACSIM_LOG_ERROR(g_kLogger, "OvPhysxAdapter: a contact-report subscriber threw; continuing");
        }
    }
}

// ----------------------------------------------------------------------------
// SceneQueryFunctions
// ----------------------------------------------------------------------------

// The SDK has no replacement for these scene-query entry points. Keep the existing
// manager API forwarding to them while isolating their deprecation diagnostics.
// TODO: Migrate these callbacks and remove the suppression when the SDK provides replacement scene-query APIs.
OVPHYSX_DEPRECATED_CALL_BEGIN
void OvPhysxAdapter::_fillSceneQueryFunctions(isaacsim::physics::registration::SceneQueryFunctions& sceneQueryFunctions)
{
    sceneQueryFunctions.raycastClosest = [this](const isaacsim::physics::registration::Float3& origin,
                                                const isaacsim::physics::registration::Float3& direction, float distance,
                                                isaacsim::physics::registration::RaycastHit& hit, bool both) -> bool
    {
        std::lock_guard<std::mutex> lock(m_sceneQueryMutex);
        const float originCoordinates[3]{ origin.x, origin.y, origin.z };
        const float directionCoordinates[3]{ direction.x, direction.y, direction.z };
        const ovphysx_scene_query_hit_t* hits = nullptr;
        uint32_t count = 0;
        const auto result = ovphysx_raycast(m_handle, originCoordinates, directionCoordinates, distance, both,
                                            OVPHYSX_SCENE_QUERY_MODE_CLOSEST, &hits, &count);
        if (result.status != OVPHYSX_API_SUCCESS || count == 0)
        {
            return false;
        }
        return convertSceneQueryHits(m_handle, m_ovstage, hits, 1, &hit);
    };

    sceneQueryFunctions.raycastAny = [this](const isaacsim::physics::registration::Float3& origin,
                                            const isaacsim::physics::registration::Float3& direction, float distance,
                                            bool both) -> bool
    {
        std::lock_guard<std::mutex> lock(m_sceneQueryMutex);
        const float originCoordinates[3]{ origin.x, origin.y, origin.z };
        const float directionCoordinates[3]{ direction.x, direction.y, direction.z };
        const ovphysx_scene_query_hit_t* hits = nullptr;
        uint32_t count = 0;
        const auto result = ovphysx_raycast(m_handle, originCoordinates, directionCoordinates, distance, both,
                                            OVPHYSX_SCENE_QUERY_MODE_ANY, &hits, &count);
        return result.status == OVPHYSX_API_SUCCESS && count > 0;
    };

    sceneQueryFunctions.raycastAll = [this](const isaacsim::physics::registration::Float3& origin,
                                            const isaacsim::physics::registration::Float3& direction, float distance,
                                            isaacsim::physics::registration::RaycastHitReportFunction callback, bool both)
    {
        std::unique_lock<std::mutex> lock(m_sceneQueryMutex);
        const float originCoordinates[3]{ origin.x, origin.y, origin.z };
        const float directionCoordinates[3]{ direction.x, direction.y, direction.z };
        const ovphysx_scene_query_hit_t* hits = nullptr;
        uint32_t count = 0;
        const auto result = ovphysx_raycast(m_handle, originCoordinates, directionCoordinates, distance, both,
                                            OVPHYSX_SCENE_QUERY_MODE_ALL, &hits, &count);
        if (result.status == OVPHYSX_API_SUCCESS)
        {
            reportSceneQueryHits<isaacsim::physics::registration::RaycastHit>(
                m_handle, m_ovstage, hits, count, callback, lock);
        }
    };

    sceneQueryFunctions.sweepSphereClosest = [this](float radius, const isaacsim::physics::registration::Float3& origin,
                                                    const isaacsim::physics::registration::Float3& direction,
                                                    float distance, isaacsim::physics::registration::SweepHit& hit,
                                                    bool both) -> bool
    {
        std::lock_guard<std::mutex> lock(m_sceneQueryMutex);
        auto geometry = makeSphereGeometry(radius, origin);
        const float directionCoordinates[3]{ direction.x, direction.y, direction.z };
        const ovphysx_scene_query_hit_t* hits = nullptr;
        uint32_t count = 0;
        const auto result = ovphysx_sweep(
            m_handle, &geometry, directionCoordinates, distance, both, OVPHYSX_SCENE_QUERY_MODE_CLOSEST, &hits, &count);
        if (result.status != OVPHYSX_API_SUCCESS || count == 0)
        {
            return false;
        }
        return convertSceneQueryHits(m_handle, m_ovstage, hits, 1, &hit);
    };

    sceneQueryFunctions.sweepSphereAny = [this](float radius, const isaacsim::physics::registration::Float3& origin,
                                                const isaacsim::physics::registration::Float3& direction,
                                                float distance, bool both) -> bool
    {
        std::lock_guard<std::mutex> lock(m_sceneQueryMutex);
        auto geometry = makeSphereGeometry(radius, origin);
        const float directionCoordinates[3]{ direction.x, direction.y, direction.z };
        const ovphysx_scene_query_hit_t* hits = nullptr;
        uint32_t count = 0;
        const auto result = ovphysx_sweep(
            m_handle, &geometry, directionCoordinates, distance, both, OVPHYSX_SCENE_QUERY_MODE_ANY, &hits, &count);
        return result.status == OVPHYSX_API_SUCCESS && count > 0;
    };

    sceneQueryFunctions.sweepSphereAll = [this](float radius, const isaacsim::physics::registration::Float3& origin,
                                                const isaacsim::physics::registration::Float3& direction, float distance,
                                                isaacsim::physics::registration::SweepHitReportFunction callback,
                                                bool both)
    {
        std::unique_lock<std::mutex> lock(m_sceneQueryMutex);
        auto geometry = makeSphereGeometry(radius, origin);
        const float directionCoordinates[3]{ direction.x, direction.y, direction.z };
        const ovphysx_scene_query_hit_t* hits = nullptr;
        uint32_t count = 0;
        const auto result = ovphysx_sweep(
            m_handle, &geometry, directionCoordinates, distance, both, OVPHYSX_SCENE_QUERY_MODE_ALL, &hits, &count);
        if (result.status == OVPHYSX_API_SUCCESS)
        {
            reportSceneQueryHits<isaacsim::physics::registration::SweepHit>(
                m_handle, m_ovstage, hits, count, callback, lock);
        }
    };

    sceneQueryFunctions.sweepBoxClosest = [this](const isaacsim::physics::registration::Float3& halfExtent,
                                                 const isaacsim::physics::registration::Float3& position,
                                                 const isaacsim::physics::registration::Float4& rotation,
                                                 const isaacsim::physics::registration::Float3& direction, float distance,
                                                 isaacsim::physics::registration::SweepHit& hit, bool both) -> bool
    {
        std::lock_guard<std::mutex> lock(m_sceneQueryMutex);
        auto geometry = makeBoxGeometry(halfExtent, position, rotation);
        const float directionCoordinates[3]{ direction.x, direction.y, direction.z };
        const ovphysx_scene_query_hit_t* hits = nullptr;
        uint32_t count = 0;
        const auto result = ovphysx_sweep(
            m_handle, &geometry, directionCoordinates, distance, both, OVPHYSX_SCENE_QUERY_MODE_CLOSEST, &hits, &count);
        if (result.status != OVPHYSX_API_SUCCESS || count == 0)
        {
            return false;
        }
        return convertSceneQueryHits(m_handle, m_ovstage, hits, 1, &hit);
    };

    sceneQueryFunctions.sweepBoxAny = [this](const isaacsim::physics::registration::Float3& halfExtent,
                                             const isaacsim::physics::registration::Float3& position,
                                             const isaacsim::physics::registration::Float4& rotation,
                                             const isaacsim::physics::registration::Float3& direction, float distance,
                                             bool both) -> bool
    {
        std::lock_guard<std::mutex> lock(m_sceneQueryMutex);
        auto geometry = makeBoxGeometry(halfExtent, position, rotation);
        const float directionCoordinates[3]{ direction.x, direction.y, direction.z };
        const ovphysx_scene_query_hit_t* hits = nullptr;
        uint32_t count = 0;
        const auto result = ovphysx_sweep(
            m_handle, &geometry, directionCoordinates, distance, both, OVPHYSX_SCENE_QUERY_MODE_ANY, &hits, &count);
        return result.status == OVPHYSX_API_SUCCESS && count > 0;
    };

    sceneQueryFunctions.sweepBoxAll = [this](const isaacsim::physics::registration::Float3& halfExtent,
                                             const isaacsim::physics::registration::Float3& position,
                                             const isaacsim::physics::registration::Float4& rotation,
                                             const isaacsim::physics::registration::Float3& direction, float distance,
                                             isaacsim::physics::registration::SweepHitReportFunction callback, bool both)
    {
        std::unique_lock<std::mutex> lock(m_sceneQueryMutex);
        auto geometry = makeBoxGeometry(halfExtent, position, rotation);
        const float directionCoordinates[3]{ direction.x, direction.y, direction.z };
        const ovphysx_scene_query_hit_t* hits = nullptr;
        uint32_t count = 0;
        const auto result = ovphysx_sweep(
            m_handle, &geometry, directionCoordinates, distance, both, OVPHYSX_SCENE_QUERY_MODE_ALL, &hits, &count);
        if (result.status == OVPHYSX_API_SUCCESS)
        {
            reportSceneQueryHits<isaacsim::physics::registration::SweepHit>(
                m_handle, m_ovstage, hits, count, callback, lock);
        }
    };

    sceneQueryFunctions.overlapSphere = [this](float radius, const isaacsim::physics::registration::Float3& position,
                                               isaacsim::physics::registration::OverlapHitReportFunction callback) -> uint32_t
    {
        std::unique_lock<std::mutex> lock(m_sceneQueryMutex);
        auto geometry = makeSphereGeometry(radius, position);
        const ovphysx_scene_query_hit_t* hits = nullptr;
        uint32_t count = 0;
        const auto result = ovphysx_overlap(m_handle, &geometry, OVPHYSX_SCENE_QUERY_MODE_ALL, &hits, &count);
        if (result.status != OVPHYSX_API_SUCCESS || !reportSceneQueryHits<isaacsim::physics::registration::OverlapHit>(
                                                        m_handle, m_ovstage, hits, count, callback, lock))
        {
            return 0;
        }
        return count;
    };

    sceneQueryFunctions.overlapSphereAny = [this](float radius,
                                                  const isaacsim::physics::registration::Float3& position) -> bool
    {
        std::lock_guard<std::mutex> lock(m_sceneQueryMutex);
        auto geometry = makeSphereGeometry(radius, position);
        const ovphysx_scene_query_hit_t* hits = nullptr;
        uint32_t count = 0;
        const auto result = ovphysx_overlap(m_handle, &geometry, OVPHYSX_SCENE_QUERY_MODE_ANY, &hits, &count);
        return result.status == OVPHYSX_API_SUCCESS && count > 0;
    };

    sceneQueryFunctions.overlapBox = [this](const isaacsim::physics::registration::Float3& halfExtent,
                                            const isaacsim::physics::registration::Float3& position,
                                            const isaacsim::physics::registration::Float4& rotation,
                                            isaacsim::physics::registration::OverlapHitReportFunction callback) -> uint32_t
    {
        std::unique_lock<std::mutex> lock(m_sceneQueryMutex);
        auto geometry = makeBoxGeometry(halfExtent, position, rotation);
        const ovphysx_scene_query_hit_t* hits = nullptr;
        uint32_t count = 0;
        const auto result = ovphysx_overlap(m_handle, &geometry, OVPHYSX_SCENE_QUERY_MODE_ALL, &hits, &count);
        if (result.status != OVPHYSX_API_SUCCESS || !reportSceneQueryHits<isaacsim::physics::registration::OverlapHit>(
                                                        m_handle, m_ovstage, hits, count, callback, lock))
        {
            return 0;
        }
        return count;
    };

    sceneQueryFunctions.overlapBoxAny = [this](const isaacsim::physics::registration::Float3& halfExtent,
                                               const isaacsim::physics::registration::Float3& position,
                                               const isaacsim::physics::registration::Float4& rotation) -> bool
    {
        std::lock_guard<std::mutex> lock(m_sceneQueryMutex);
        auto geometry = makeBoxGeometry(halfExtent, position, rotation);
        const ovphysx_scene_query_hit_t* hits = nullptr;
        uint32_t count = 0;
        const auto result = ovphysx_overlap(m_handle, &geometry, OVPHYSX_SCENE_QUERY_MODE_ANY, &hits, &count);
        return result.status == OVPHYSX_API_SUCCESS && count > 0;
    };
}
OVPHYSX_DEPRECATED_CALL_END

} // namespace physx
} // namespace physics_engines
} // namespace isaacsim
