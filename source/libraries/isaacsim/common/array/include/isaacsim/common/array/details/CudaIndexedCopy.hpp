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

#include "isaacsim/common/array/Array.hpp"
#include "isaacsim/common/array/Export.h"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace array
{
namespace details
{

/**
 * @brief A reusable scaled copy between distinct, compact float32 arrays on one CUDA device.
 * @details Owns the uploaded mapping, not either operand. Each lane reads one source element and
 *          multiplies it by its scale before writing one distinct destination element.
 */
class ISAACSIM_COMMON_ARRAY_API CudaIndexedCopy
{
public:
    /**
     * @brief Validate and upload a mapping.
     * @param[in] sourceIndices Flat indices into the source array.
     * @param[in] destinationIndices Flat indices into the destination array. Must be unique.
     * @param[in] scales Multiplier for each lane.
     * @param[in] sourceSize Required number of source elements.
     * @param[in] destinationSize Required number of destination elements.
     * @param[in] device CUDA device for the arrays and mapping.
     * @throws std::invalid_argument If the vector lengths disagree, destination indices repeat,
     *         or the device is not CUDA.
     * @throws std::out_of_range If an index is outside its array.
     * @throws std::runtime_error If the specified CUDA device is unavailable.
     * @throws isaacsim::common::exceptions::CudaRuntimeError If the mapping cannot be uploaded.
     */
    CudaIndexedCopy(const std::vector<int64_t>& sourceIndices,
                    const std::vector<int64_t>& destinationIndices,
                    const std::vector<float>& scales,
                    size_t sourceSize,
                    size_t destinationSize,
                    const Device& device);

    /**
     * @brief Queue a copy, leaving all unselected destination elements unchanged.
     * @details The copy is ordered on the array operations' CUDA stream. Returning does not mean
     *          the copy has completed; use managed access to synchronize before consuming raw pointers.
     * @param[in] source Compact float32 array of the size and on the device specified at construction.
     * @param[in,out] destination Writeable compact float32 array of the specified size and device.
     * @throws std::invalid_argument If an operand does not match the plan, the destination is read-only,
     *         or the operands of a plan with lanes share storage or overlap.
     * @throws std::runtime_error If an operand or mapping cannot be acquired for access.
     * @throws isaacsim::common::exceptions::CudaRuntimeError If the CUDA operation fails.
     */
    void copy(const Array& source, Array& destination) const;

private:
    size_t m_sourceSize;
    size_t m_destinationSize;
    Device m_device;
    struct Mapping
    {
        Array sourceIndices;
        Array destinationIndices;
        Array scales;
    };
    std::optional<Mapping> m_mapping;
};

} // namespace details
} // namespace array
} // namespace common
} // namespace isaacsim
