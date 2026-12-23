// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "OvPhysxContactReports.hpp"

#include "OvPhysxTasks.hpp"
#include "tensors/OvPhysxResultHelpers.hpp"

#include <dlpack/dlpack.h>
#include <isaacsim/common/ovstage/ReadColumn.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/physics/registration/Types.hpp>
#include <isaacsim/physics/registration/simulator/ContactEvent.hpp>
#include <ovphysx/ovphysx.h>
#include <ovphysx/ovphysx_attributes.h>
#include <ovphysx/ovphysx_types.h>
#include <ovstage/ovstage_api/ovstage_api_types.h>
#include <ovstage/ovstage_api/ovstage_api_utils.h>
#include <ovx/path_dictionary/path_dictionary_types.h>
#include <ovx/path_dictionary/path_dictionary_utils.h>
#include <ovx/string_types.h>
#include <ovx/types.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <map>
#include <set>
#include <stdexcept>
#include <tuple>
#include <type_traits>

namespace isaacsim
{
namespace physics_engines
{
namespace physx
{
namespace details
{
namespace
{

class ReadSession
{
public:
    ReadSession(ovphysx_instance_handle_t handle,
                ovphysx_query_target_t target,
                const ovx_token_or_string_t* attributes,
                size_t count)
        : m_handle(handle)
    {
        try
        {
            checkOvphysxResult(completeTask(handle, ovphysx_query(handle, target, OVPHYSX_SCOPE_ALL, &m_query, nullptr)),
                               "Query contact-report data");
            checkOvphysxResult(
                completeTask(handle, ovphysx_read(handle, m_query, attributes, count, {}, &m_read, nullptr)),
                "Read contact-report data");
        }
        catch (...)
        {
            _release();
            throw;
        }
    }

    ~ReadSession()
    {
        _release();
    }

    ReadSession(const ReadSession&) = delete;
    ReadSession& operator=(const ReadSession&) = delete;

    const ovstage_read_group_t* fetch()
    {
        const ovstage_read_group_t* group = nullptr;
        checkOvphysxResult(
            completeTask(m_handle, ovphysx_fetch_read_next(m_handle, m_read, &group)), "Fetch contact-report data");
        return group;
    }

private:
    void _release()
    {
        if (m_read)
        {
            completeTask(m_handle, ovphysx_release_read(m_handle, m_read));
        }
        if (m_query)
        {
            completeTask(m_handle, ovphysx_release_query(m_handle, m_query));
        }
    }

    ovphysx_instance_handle_t m_handle;
    ovphysx_query_handle_t m_query{};
    ovphysx_read_handle_t m_read{};
};

ovx_primpath_t getPrim(path_dictionary_instance_t* dictionary, const ovstage_prim_group_t& group, size_t row)
{
    ovx_primpath_t path{};
    size_t count = 0;
    const size_t index = isaacsim::common::ovstage::primListIndex(group, row);
    if (path_dictionary_get_paths_from_path_list(dictionary, group.list, index, 1, &path, &count).status !=
            OVX_API_SUCCESS ||
        count != 1)
    {
        throw std::runtime_error("Unable to resolve a contact sensor identity");
    }
    return path;
}

template <typename T>
T readValue(const DLTensor* tensor, size_t row, size_t component = 0, size_t width = 1)
{
    const uint8_t code = std::is_floating_point<T>::value ? kDLFloat : (std::is_signed<T>::value ? kDLInt : kDLUInt);
    if (!tensor || !tensor->data || tensor->device.device_type != kDLCPU || !tensor->shape || tensor->ndim != 1 ||
        tensor->dtype.code != code || tensor->dtype.bits != sizeof(T) * 8 || tensor->dtype.lanes != width ||
        row >= static_cast<size_t>(tensor->shape[0]))
    {
        throw std::runtime_error("Invalid contact-report tensor layout");
    }
    const size_t stride = tensor->strides ? static_cast<size_t>(tensor->strides[0]) : 1;
    T value;
    const auto* data = static_cast<const unsigned char*>(tensor->data) + tensor->byte_offset;
    std::memcpy(&value, data + (row * stride * width + component) * sizeof(T), sizeof(T));
    return value;
}

isaacsim::physics::registration::Float3 readVector(const DLTensor* tensor, size_t row)
{
    return { readValue<float>(tensor, row, 0, 3), readValue<float>(tensor, row, 1, 3),
             readValue<float>(tensor, row, 2, 3) };
}

} // namespace

ContactReport readContactReport(ovphysx_instance_handle_t handle, ovstage_instance_t* stage, int64_t stageId)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "physx.readContactReport");

    namespace physics = isaacsim::physics::registration;
    ContactReport report;
    if (!stage)
    {
        return report;
    }
    auto* dictionary = ovstage_get_path_dictionary(stage);
    if (!dictionary)
    {
        throw std::runtime_error("Missing dictionary for contact reports");
    }

    // Body and child-collider sensors can both describe the same pair. Preserve
    // the manager's actor identities by consuming only rigid-actor sensor rows.
    std::set<ovx_primpath_t> actors;
    const ovx_token_or_string_t pointerAttribute{ OVX_INVALID_TOKEN,
                                                  { OVPHYSX_ATTR_PHYSX_POINTER, sizeof(OVPHYSX_ATTR_PHYSX_POINTER) - 1 } };
    {
        ReadSession actorRead(handle, OVPHYSX_QUERY_TARGET_RIGID_ACTOR, &pointerAttribute, 1);
        while (const auto* group = actorRead.fetch())
        {
            for (size_t row = 0; row < group->prims.count; ++row)
            {
                actors.insert(getPrim(dictionary, group->prims, row));
            }
        }
    }

    const std::array<const char*, 19> names = { OVPHYSX_ATTR_CONTACT_EVENT_TYPE,
                                                OVPHYSX_ATTR_CONTACT_EVENT_SENSOR_SIDE,
                                                OVPHYSX_ATTR_CONTACT_EVENT_COLLIDER,
                                                OVPHYSX_ATTR_CONTACT_EVENT_OTHER_BODY,
                                                OVPHYSX_ATTR_CONTACT_EVENT_OTHER_COLLIDER,
                                                OVPHYSX_ATTR_CONTACT_EVENT_PROTO_INDEX,
                                                OVPHYSX_ATTR_CONTACT_EVENT_OTHER_PROTO_INDEX,
                                                OVPHYSX_ATTR_CONTACT_EVENT_POINT_COUNT,
                                                OVPHYSX_ATTR_CONTACT_EVENT_ANCHOR_COUNT,
                                                OVPHYSX_ATTR_CONTACT_EVENT_POINT_POSITION,
                                                OVPHYSX_ATTR_CONTACT_EVENT_POINT_NORMAL,
                                                OVPHYSX_ATTR_CONTACT_EVENT_POINT_IMPULSE,
                                                OVPHYSX_ATTR_CONTACT_EVENT_POINT_SEPARATION,
                                                OVPHYSX_ATTR_CONTACT_EVENT_POINT_FACE_INDEX,
                                                OVPHYSX_ATTR_CONTACT_EVENT_POINT_OTHER_FACE_INDEX,
                                                OVPHYSX_ATTR_CONTACT_EVENT_POINT_MATERIAL,
                                                OVPHYSX_ATTR_CONTACT_EVENT_POINT_OTHER_MATERIAL,
                                                OVPHYSX_ATTR_CONTACT_EVENT_ANCHOR_POSITION,
                                                OVPHYSX_ATTR_CONTACT_EVENT_ANCHOR_IMPULSE };
    constexpr size_t columnCount = 19;
    std::array<ovx_string_t, columnCount> strings{};
    std::array<ovx_token_t, columnCount> tokens{};
    std::array<ovx_token_or_string_t, columnCount> attributes{};
    for (size_t i = 0; i < columnCount; ++i)
    {
        strings[i] = { names[i], std::strlen(names[i]) };
    }
    if (path_dictionary_create_tokens_from_strings(dictionary, strings.data(), strings.size(), tokens.data()).status !=
        OVX_API_SUCCESS)
    {
        throw std::runtime_error("Unable to intern contact-report attributes");
    }
    for (size_t i = 0; i < columnCount; ++i)
    {
        attributes[i] = { tokens[i], {} };
    }

    ReadSession read(handle, OVPHYSX_QUERY_TARGET_CONTACT_SENSOR, attributes.data(), attributes.size());
    std::map<ovx_primpath_t, std::array<const DLTensor*, columnCount>> sensors;
    while (const auto* group = read.fetch())
    {
        for (size_t columnIndex = 0; columnIndex < group->column_count; ++columnIndex)
        {
            const auto columnView = isaacsim::common::ovstage::readColumnView(*group, group->columns[columnIndex]);
            if (columnView.is_delete)
            {
                continue;
            }
            const auto token = std::find(tokens.begin(), tokens.end(), columnView.attribute);
            if (token == tokens.end() || !columnView.is_array || !columnView.data.tensors || columnView.data.mask)
            {
                throw std::runtime_error("Invalid contact-report array group");
            }
            const size_t column = static_cast<size_t>(token - tokens.begin());
            for (size_t row = 0; row < columnView.prims.count; ++row)
            {
                const auto actor = getPrim(dictionary, columnView.prims, row);
                if (!actors.count(actor))
                {
                    continue;
                }
                const size_t index = columnView.data.index_map ? columnView.data.index_map[row] : row;
                if (index >= columnView.data.tensor_count)
                {
                    throw std::runtime_error("Invalid contact-report tensor index");
                }
                sensors[actor][column] = &columnView.data.tensors[index];
            }
        }
    }

    using Pair = std::tuple<uint64_t, uint64_t, uint32_t, uint32_t, int32_t>;
    std::set<Pair> delivered;
    for (const auto& sensor : sensors)
    {
        const auto& columns = sensor.second;
        if (!columns[0])
        {
            continue;
        }
        size_t pointOffset = 0, anchorOffset = 0;
        for (size_t event = 0; event < static_cast<size_t>(columns[0]->shape[0]); ++event)
        {
            const int32_t type = readValue<int32_t>(columns[0], event);
            const int32_t side = readValue<int32_t>(columns[1], event);
            const int32_t pointCount = readValue<int32_t>(columns[7], event);
            const int32_t anchorCount = readValue<int32_t>(columns[8], event);
            if (type < 0 || type > 2 || side < 0 || side > 1 || pointCount < 0 || anchorCount < 0)
            {
                throw std::runtime_error("Invalid contact event metadata");
            }
            physics::ContactEventHeader header{};
            header.type = static_cast<physics::ContactEventType>(type);
            header.stageId = stageId;
            header.actor0 = sensor.first.raw_id;
            header.actor1 = readValue<uint64_t>(columns[3], event);
            header.collider0 = readValue<uint64_t>(columns[2], event);
            header.collider1 = readValue<uint64_t>(columns[4], event);
            header.prototypeIndex0 = readValue<uint32_t>(columns[5], event);
            header.prototypeIndex1 = readValue<uint32_t>(columns[6], event);
            if (side == 1)
            {
                std::swap(header.actor0, header.actor1);
                std::swap(header.collider0, header.collider1);
                std::swap(header.prototypeIndex0, header.prototypeIndex1);
            }
            const Pair pair{ header.collider0.path, header.collider1.path, header.prototypeIndex0,
                             header.prototypeIndex1, type };
            if (delivered.insert(pair).second)
            {
                header.contactDataOffset = static_cast<uint32_t>(report.points.size());
                header.contactDataCount = static_cast<uint32_t>(pointCount);
                header.frictionAnchorsDataOffset = static_cast<uint32_t>(report.anchors.size());
                header.frictionAnchorDataCount = static_cast<uint32_t>(anchorCount);
                for (int32_t i = 0; i < pointCount; ++i)
                {
                    const size_t row = pointOffset + i;
                    physics::ContactData point{};
                    point.position = readVector(columns[9], row);
                    point.normal = readVector(columns[10], row);
                    point.impulse = readVector(columns[11], row);
                    point.separation = readValue<float>(columns[12], row);
                    point.faceIndex0 = readValue<uint32_t>(columns[13], row);
                    point.faceIndex1 = readValue<uint32_t>(columns[14], row);
                    point.material0 = readValue<uint64_t>(columns[15], row);
                    point.material1 = readValue<uint64_t>(columns[16], row);
                    if (side == 1)
                    {
                        std::swap(point.faceIndex0, point.faceIndex1);
                        std::swap(point.material0, point.material1);
                    }
                    report.points.push_back(point);
                }
                for (int32_t i = 0; i < anchorCount; ++i)
                {
                    report.anchors.push_back(
                        { readVector(columns[17], anchorOffset + i), readVector(columns[18], anchorOffset + i) });
                }
                report.headers.push_back(header);
            }
            pointOffset += pointCount;
            anchorOffset += anchorCount;
        }
    }
    return report;
}

} // namespace details
} // namespace physx
} // namespace physics_engines
} // namespace isaacsim
