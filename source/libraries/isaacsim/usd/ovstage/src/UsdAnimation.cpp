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

#include <dlpack/dlpack.h>
#include <isaacsim/common/interfaces/Cadence.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/common/ovstage/ReadColumn.hpp>
#include <isaacsim/usd/ovstage/UsdAnimation.hpp>
#include <ovstage/ovstage.h>
#include <ovstage/ovstage_population.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <exception>
#include <memory>
#include <optional>
#include <string>
#include <utility>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{
namespace
{

namespace interfaces = common::interfaces;
namespace native = common::ovstage;

/** @brief Root-prim attribute of the authored `startTimeCode` of a stage imported from USD. */
constexpr const char* g_kStartTimeCodeAttribute = "usd-metadata:startTimeCode";
/** @brief Root-prim attribute of the authored `timeCodesPerSecond` of a stage imported from USD. */
constexpr const char* g_kTimeCodesPerSecondAttribute = "usd-metadata:timeCodesPerSecond";

interfaces::Unexpected error(interfaces::StatusCode code, std::string message)
{
    return interfaces::Unexpected(interfaces::Status{ code, std::move(message), {} });
}

/** @brief Wait for an enqueued native operation and free it; return whether it was enqueued and succeeded. */
bool complete(ovstage_instance_t* stage, ovstage_enqueue_result_t operation)
{
    if (operation.status != OVSTAGE_OK)
    {
        return false;
    }
    if (operation.op_index == OVSTAGE_INVALID_OP_ID)
    {
        return true;
    }
    ovstage_op_wait_result_t waited{};
    const auto status = ovstage_wait_op(stage, operation.op_index, OVSTAGE_TIMEOUT_INFINITE, &waited);
    const auto released = ovstage_release_op(stage, operation.op_index);
    return status == OVSTAGE_OK && waited.error_op_id_count == 0 && released == OVSTAGE_OK;
}

/** @brief Read the first value of a scalar floating-point column, if it holds one. */
std::optional<double> readScalar(const native::ReadColumnView& column)
{
    if (column.is_delete || column.is_array || column.prims.count == 0 || column.data.tensor_count != 1 ||
        !column.data.tensors || !native::rowPresent(column, 0))
    {
        return std::nullopt;
    }
    const DLTensor& tensor = column.data.tensors[0];
    if (!tensor.data || tensor.device.device_type != kDLCPU || tensor.dtype.code != kDLFloat ||
        tensor.dtype.lanes != 1 || (tensor.dtype.bits != 32 && tensor.dtype.bits != 64))
    {
        return std::nullopt;
    }
    const auto source = column.data.index_map ? column.data.index_map[0] : 0;
    const auto stride = tensor.strides ? tensor.strides[0] : 1;
    const auto* bytes = static_cast<const uint8_t*>(tensor.data) + tensor.byte_offset;
    if (tensor.dtype.bits == 64)
    {
        return reinterpret_cast<const double*>(bytes)[source * stride];
    }
    return static_cast<double>(reinterpret_cast<const float*>(bytes)[source * stride]);
}

/**
 * @brief Read the authored start of a stage imported from USD, in seconds.
 * @details Population holds the stage's `startTimeCode` and `timeCodesPerSecond` on the root prim. A missing
 * value takes OpenUSD's fallback, 0 and 24; a start that cannot be computed is zero.
 */
interfaces::Result<double> readStartTimeSeconds(ovstage_instance_t* stage, uint64_t ordinal)
{
    auto* dictionary = ovstage_get_path_dictionary(stage);
    if (!dictionary)
    {
        return error(interfaces::StatusCode::eInternalError, "USD animation cannot access the stage's paths");
    }
    const ovx_string_t root{ "/", 1 };
    const ovx_string_t names[]{ { g_kStartTimeCodeAttribute, std::strlen(g_kStartTimeCodeAttribute) },
                                { g_kTimeCodesPerSecondAttribute, std::strlen(g_kTimeCodesPerSecondAttribute) } };
    ovx_token_t attributes[2]{ OVX_INVALID_TOKEN, OVX_INVALID_TOKEN };
    native::PathListLease list(dictionary);
    const auto listed = path_dictionary_create_path_list_from_strings(dictionary, &root, 1, list.getHandleSlot());
    if (listed.status != OVX_API_SUCCESS)
    {
        path_dictionary_release_error(dictionary, listed.error);
        *list.getHandleSlot() = OVX_INVALID_PRIMPATH_LIST;
        return error(interfaces::StatusCode::eInternalError, "USD animation cannot select the root prim");
    }
    const auto tokens = path_dictionary_create_tokens_from_strings(dictionary, names, 2, attributes);
    if (tokens.status != OVX_API_SUCCESS)
    {
        path_dictionary_release_error(dictionary, tokens.error);
        return error(interfaces::StatusCode::eInternalError, "USD animation cannot name the timing metadata");
    }
    native::QueryLease query(stage);
    if (ovstage_query_from_path_list(stage, list.get(), query.getHandleSlot()) != OVSTAGE_OK)
    {
        *query.getHandleSlot() = OVSTAGE_INVALID_QUERY_HANDLE;
        return error(interfaces::StatusCode::eInternalError, "USD animation cannot query the root prim");
    }

    ovstage_ordinal_range_t range{};
    range.end_ordinal = static_cast<ovstage_ordinal_t>(ordinal);
    range.has_start_ordinal = false;
    native::ReadLease read(stage);
    if (!complete(stage, ovstage_read_attributes(stage, query.get(), attributes, 2, range, read.getHandleSlot())))
    {
        return error(interfaces::StatusCode::eInternalError, "USD animation cannot read the timing metadata");
    }
    double startTimeCode = 0.0;
    double timeCodesPerSecond = 24.0;
    native::ReadGroupLease group;
    for (auto status = read.fetch(group); status != OVSTAGE_ERROR_END_OF_ITERATION; status = read.fetch(group))
    {
        if (status != OVSTAGE_OK)
        {
            return error(interfaces::StatusCode::eInternalError, "USD animation cannot read the timing metadata");
        }
        for (size_t index = 0; index < group->column_count; ++index)
        {
            // native column: animation time
            const auto column = native::readColumnView(group.get(), group->columns[index]);
            const auto value = readScalar(column);
            if (!value)
            {
                continue;
            }
            (column.attribute == attributes[0] ? startTimeCode : timeCodesPerSecond) = *value;
        }
    }
    if (!std::isfinite(startTimeCode) || !std::isfinite(timeCodesPerSecond) || timeCodesPerSecond <= 0.0)
    {
        return 0.0;
    }
    return startTimeCode / timeCodesPerSecond;
}

} // namespace

/** @brief Cadence, start time, and lifecycle of one animation participant. */
class UsdAnimation::Impl
{
public:
    Impl(interfaces::Cadence initialCadence, std::optional<double> configuredStart)
        : cadence(std::move(initialCadence)), startTimeSeconds(configuredStart)
    {
    }

    interfaces::Result<void> sample(uint64_t outputOrdinal, double seconds)
    {
        try
        {
            const auto operation = ovstage_population_apply_usd_time(stage, outputOrdinal, seconds);
            if (operation.status != OVSTAGE_OK ||
                ovstage_population_wait_op(stage, operation.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr) != OVSTAGE_OK)
            {
                const auto detail = ovstage_population_get_last_error();
                return error(interfaces::StatusCode::eInternalError,
                             "USD time population failed: " +
                                 (detail.ptr ? std::string(detail.ptr, detail.length) : std::string()));
            }
            return {};
        }
        catch (const std::exception& exception)
        {
            return error(interfaces::StatusCode::eInternalError, exception.what());
        }
    }

    interfaces::Cadence cadence;
    std::optional<double> startTimeSeconds;
    bool attempted = false;
    ovstage_instance_t* stage = nullptr;
};

UsdAnimation::UsdAnimation(std::unique_ptr<Impl> implementation) : m_impl(std::move(implementation))
{
}

UsdAnimation::~UsdAnimation() = default;

interfaces::Result<interfaces::Timestamp> UsdAnimation::getNextActivationTime() const
{
    return m_impl->cadence.getNextTime();
}

interfaces::Result<void> UsdAnimation::close()
{
    m_impl->attempted = true;
    m_impl->stage = nullptr;
    return {};
}

interfaces::Result<void> UsdAnimation::initializeNative(const native::NativeInitialization& initialization)
{
    if (m_impl->attempted)
    {
        return error(interfaces::StatusCode::ePreconditionFailed, "USD animation was already initialized or closed");
    }
    m_impl->attempted = true;
    auto* stage = static_cast<ovstage_instance_t*>(initialization.stage.stage);
    if (!stage)
    {
        return error(interfaces::StatusCode::eInvalidArgument, "USD animation requires a native stage");
    }
    if (!m_impl->startTimeSeconds)
    {
        auto start = readStartTimeSeconds(stage, initialization.inputOrdinal);
        if (!start)
        {
            return interfaces::Unexpected(start.getError());
        }
        m_impl->startTimeSeconds = start.getValue();
    }
    m_impl->stage = stage;
    return m_impl->sample(initialization.outputOrdinal, *m_impl->startTimeSeconds);
}

interfaces::Result<bool> UsdAnimation::executeNative(const native::NativeActivation& activation)
{
    if (!m_impl->stage)
    {
        return error(interfaces::StatusCode::ePreconditionFailed, "USD animation is not initialized or is closed");
    }
    if (auto accepted = m_impl->cadence.accept(activation.time); !accepted)
    {
        return interfaces::Unexpected(accepted.getError());
    }
    auto sampled =
        m_impl->sample(activation.outputOrdinal, *m_impl->startTimeSeconds + static_cast<double>(activation.time) / 1e9);
    if (!sampled)
    {
        return interfaces::Unexpected(sampled.getError());
    }
    return true;
}

interfaces::Result<std::shared_ptr<UsdAnimation>> makeUsdAnimation(const UsdAnimationConfig& config)
{
    if (config.startTimeSeconds && !std::isfinite(*config.startTimeSeconds))
    {
        return error(interfaces::StatusCode::eInvalidArgument, "USD animation start time must be finite");
    }
    auto cadence = interfaces::Cadence::create(config.rate);
    if (!cadence)
    {
        return interfaces::Unexpected(cadence.getError());
    }
    return std::shared_ptr<UsdAnimation>(
        new UsdAnimation(std::make_unique<UsdAnimation::Impl>(std::move(cadence.getValue()), config.startTimeSeconds)));
}

} // namespace ovstage
} // namespace usd
} // namespace isaacsim
