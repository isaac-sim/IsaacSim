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

#include "isaacsim/common/array/Device.hpp"

#include <isaacsim/common/cuda/CudaRuntime.hpp>

#include <algorithm>
#include <charconv>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <type_traits>
#include <variant>

namespace isaacsim
{
namespace common
{
namespace array
{

namespace
{

/** @brief The single ordinal that every CPU device is stored as. */
constexpr int32_t g_kCpuOrdinal = -1;

} // namespace

Device::Device(details::SupportedDeviceSpecification input)
    : m_ordinal(std::visit(
          [](auto&& arg) -> int32_t
          {
              using T = std::decay_t<decltype(arg)>;
              if constexpr (std::is_same_v<T, std::string>)
              {
                  return fromString(arg).m_ordinal;
              }
              else
              {
                  // Store every CPU device as the same ordinal, so equality and toString() agree.
                  if constexpr (std::is_signed_v<T>)
                  {
                      if (arg < 0)
                      {
                          return g_kCpuOrdinal;
                      }
                  }
                  // A CUDA ordinal beyond int32_t would otherwise wrap into another device or the CPU.
                  constexpr auto kMaxOrdinal = static_cast<uint64_t>(std::numeric_limits<int32_t>::max());
                  if constexpr (static_cast<uint64_t>(std::numeric_limits<T>::max()) > kMaxOrdinal)
                  {
                      if (static_cast<uint64_t>(arg) > kMaxOrdinal)
                      {
                          throw std::invalid_argument("CUDA device ordinal " + std::to_string(arg) + " is out of range");
                      }
                  }
                  return static_cast<int32_t>(arg);
              }
          },
          input))
{
}

bool Device::operator==(const Device& other) const
{
    return m_ordinal == other.m_ordinal;
}

bool Device::operator!=(const Device& other) const
{
    return !(*this == other);
}

int32_t Device::ordinal() const
{
    return m_ordinal;
}

bool Device::isCpu() const
{
    return m_ordinal < 0;
}

bool Device::isCuda() const
{
    return m_ordinal >= 0;
}

bool Device::isAvailable() const
{
    if (isCpu())
    {
        return true;
    }
    return static_cast<int32_t>(cuda::CudaRuntime::getInstance(/*throwIfInvalid=*/false).getDeviceCount()) > m_ordinal;
}

std::string Device::toString() const
{
    return isCpu() ? "cpu" : "cuda:" + std::to_string(m_ordinal);
}

Device Device::fromString(const std::string& name)
{
    constexpr std::string_view kCudaPrefix = "cuda:";
    if (name.compare(0, kCudaPrefix.size(), kCudaPrefix) == 0)
    {
        // Require the whole remainder to be decimal digits: no whitespace, sign, or trailing characters.
        const char* first = name.data() + kCudaPrefix.size();
        const char* last = name.data() + name.size();
        int32_t ordinal = 0;
        const bool allDigits = first != last && std::all_of(first, last, [](char c) { return c >= '0' && c <= '9'; });
        if (allDigits && std::from_chars(first, last, ordinal).ec == std::errc())
        {
            return Device(ordinal);
        }
    }
    else if (name == "cuda")
    {
        return Device(0);
    }
    else if (name == "cpu")
    {
        return Device(g_kCpuOrdinal);
    }
    throw std::invalid_argument("Invalid device specification: '" + name + "'");
}

Device Device::Cpu()
{
    return Device(g_kCpuOrdinal);
}

Device Device::Cuda(int32_t ordinal)
{
    if (ordinal < 0)
    {
        throw std::invalid_argument("CUDA device ordinal must be non-negative");
    }
    return Device(ordinal);
}

DeviceGuard::DeviceGuard(const Device& device)
{
    if (device.isCuda())
    {
        auto& cudaRuntime = cuda::CudaRuntime::getInstance();
        cudaRuntime.getDevice(&m_previousOrdinal);
        if (m_previousOrdinal == device.ordinal())
        {
            return;
        }
        cudaRuntime.setDevice(device.ordinal());
        m_restore = true;
    }
}

DeviceGuard::DeviceGuard(int32_t ordinal) : DeviceGuard(Device(ordinal))
{
}

DeviceGuard::~DeviceGuard() noexcept
{
    if (m_restore)
    {
        cuda::CudaRuntime::getInstance(false).setDevice(m_previousOrdinal, false);
    }
}

} // namespace array
} // namespace common
} // namespace isaacsim
