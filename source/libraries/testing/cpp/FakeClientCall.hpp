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

#include <isaacsim/protocol/ovsim/Call.hpp>

#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace testing
{

/**
 * @class FakeClientCall
 * @brief A finished client call without a backend, for checking how OV Sim client code reads a call's answer.
 * @details It answers the trailers the test adds.
 */
class FakeClientCall final : public protocol::ovsim::IClientCall
{
public:
    /**
     * @brief Add a trailer the call answers; a key may repeat.
     * @param[in] key Metadata key.
     * @param[in] value Metadata value.
     */
    void addTrailer(std::string key, std::string value)
    {
        m_trailers.emplace_back(std::move(key), std::move(value));
    }

    /**
     * @brief Do nothing: the call has finished.
     */
    void cancel() noexcept override
    {
    }

    /**
     * @brief Get the first trailer added under a key.
     * @param[in] key Metadata key.
     * @return The value, or no value; it stays valid while this call lives and no trailer is added.
     */
    std::optional<std::string_view> getTrailer(std::string_view key) const override
    {
        for (const auto& [name, value] : m_trailers)
        {
            if (name == key)
            {
                return std::string_view(value);
            }
        }
        return std::nullopt;
    }

private:
    std::vector<std::pair<std::string, std::string>> m_trailers;
};

} // namespace testing
} // namespace isaacsim
