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

#include "isaacsim/common/array/details/CudaIndexedCopy.hpp"

#include "details/ArrayUtils.hpp"
#include "details/CudaKernel.hpp"

#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/ManagedAccess.hpp>

#include <cstddef>
#include <cstdint>
#include <cuda.h>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace array
{
namespace details
{

CudaIndexedCopy::CudaIndexedCopy(const std::vector<int64_t>& sourceIndices,
                                 const std::vector<int64_t>& destinationIndices,
                                 const std::vector<float>& scales,
                                 size_t sourceSize,
                                 size_t destinationSize,
                                 const Device& device)
    : m_sourceSize(sourceSize), m_destinationSize(destinationSize), m_device(device)
{
    if (!device.isCuda())
    {
        throw std::invalid_argument("CUDA indexed copy requires a CUDA device");
    }
    if (sourceIndices.size() != destinationIndices.size() || sourceIndices.size() != scales.size())
    {
        throw std::invalid_argument("CUDA indexed copy requires one source index, destination index, and scale per lane");
    }
    std::unordered_set<int64_t> destinations;
    destinations.reserve(destinationIndices.size());
    for (size_t i = 0; i < sourceIndices.size(); ++i)
    {
        if (sourceIndices[i] < 0 || static_cast<uint64_t>(sourceIndices[i]) >= sourceSize)
        {
            throw std::out_of_range("CUDA indexed copy source index is outside its array");
        }
        if (destinationIndices[i] < 0 || static_cast<uint64_t>(destinationIndices[i]) >= destinationSize)
        {
            throw std::out_of_range("CUDA indexed copy destination index is outside its array");
        }
        if (!destinations.insert(destinationIndices[i]).second)
        {
            throw std::invalid_argument("CUDA indexed copy destination indices must be unique");
        }
    }
    m_mapping = Mapping{ Array(sourceIndices, Dtype::Int64(), device),
                         Array(destinationIndices, Dtype::Int64(), device), Array(scales, Dtype::Float32(), device) };
}

void CudaIndexedCopy::copy(const Array& source, Array& destination) const
{
    const auto validate = [&](const Array& array, size_t size, const char* role)
    {
        if (array.dtype() != Dtype::Float32() || !array.isContiguous())
        {
            throw std::invalid_argument(std::string("CUDA indexed copy ") + role + " must be compact float32");
        }
        if (array.device() != m_device)
        {
            throw std::invalid_argument(std::string("CUDA indexed copy ") + role + " must be on the planned CUDA device");
        }
        if (array.size() != size)
        {
            throw std::invalid_argument(std::string("CUDA indexed copy ") + role + " must have the planned element count");
        }
    };
    validate(source, m_sourceSize, "source");
    validate(destination, m_destinationSize, "destination");
    if (!destination.isWriteable())
    {
        throw std::invalid_argument("CUDA indexed copy destination must be writeable");
    }
    // A plan without lanes touches neither operand, so empty operands, which may have no storage
    // at all, need no overlap check.
    if (m_mapping->scales.size() == 0)
    {
        return;
    }
    if (haveSharedStorage(source, destination) || haveOverlappingBytes(source, destination))
    {
        throw std::invalid_argument("CUDA indexed copy operands must not share storage");
    }

    const DeviceGuard guard(m_device);
    const std::uintptr_t stream = operationStream(m_device);
    ArrayReadAccess read = acquireRead(source, stream);
    ArrayWriteAccess write = acquireWrite(destination, stream);
    ArrayReadAccess sourceIndices = acquireRead(m_mapping->sourceIndices, stream);
    ArrayReadAccess destinationIndices = acquireRead(m_mapping->destinationIndices, stream);
    ArrayReadAccess scales = acquireRead(m_mapping->scales, stream);
    CudaKernel::getInstance().indexedCopy(
        static_cast<const float*>(read.data()), static_cast<float*>(write.data()),
        static_cast<const int64_t*>(sourceIndices.data()), static_cast<const int64_t*>(destinationIndices.data()),
        static_cast<const float*>(scales.data()), m_mapping->scales.size(), reinterpret_cast<CUstream>(stream));
}

} // namespace details
} // namespace array
} // namespace common
} // namespace isaacsim
