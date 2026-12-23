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

#include "TensorTypes.hpp"

#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>

#include <cstdint>
#include <optional>
#include <vector>

namespace isaacsim
{
namespace physics
{
namespace registration
{

namespace array = isaacsim::common::array;

/**
 * @brief Describes the expected layout and capabilities of a tensor operation.
 *
 * A shape dimension of @c -1 indicates that the engine determines that dimension when the operation executes.
 */
struct TensorSpecification
{
    /** @brief The operation's tensor element data type. */
    array::Dtype dtype{ array::Dtype::Float32() };

    /** @brief The expected tensor shape, with @c -1 for dimensions resolved at execution. */
    std::vector<int64_t> shapeHint;

    /**
     * @brief The preferred tensor memory location, or @c std::nullopt to let the physics engine choose.
     */
    std::optional<array::Device> device;

    /** @brief Whether the registered operation is supported by the current engine configuration. */
    bool supports{ true };

    /**
     * @brief Whether read operations accept a nonempty operation-defined selector or query descriptor.
     */
    bool supportsIndexedRead{ false };

    /**
     * @brief Whether write operations accept a nonempty operation-defined selector descriptor.
     */
    bool supportsIndexedWrite{ false };

    /**
     * @brief Whether the provider advertises support for Boolean-mask write selectors.
     *
     * This member is provider metadata. @c EntityView does not enforce it independently: every nonempty write selector,
     * including a Boolean mask, is gated by @ref supportsIndexedWrite. The provider is responsible for interpreting and
     * validating an accepted mask.
     */
    bool supportsMaskedWrite{ false };

    /**
     * @brief Whether the operation requires host-accessible input and output buffers.
     *
     * When this member is @c true, the frontend must stage tensor data, operation-specific selector or query inputs,
     * and any supplied output buffers in host memory before invoking the operation.
     */
    bool requiresHostData{ false };

    /** @brief Whether each row of this getter has the same shape and contents as reading that entity alone.
     * @details Set this only when the operation returns the original row without padding, truncation or aggregation.
     * A dense tensor shape alone gives no guarantee about the original entity shapes.
     */
    bool hasUniformRows{ false };
};

} // namespace registration
} // namespace physics
} // namespace isaacsim
