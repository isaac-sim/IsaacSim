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

#include <atomic>
#include <chrono>
#include <cstddef>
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
 * @class FakeServerCall
 * @brief A server call without a backend, for driving an OV Sim handler or route directly in tests.
 * @details It answers the request metadata, deadline and cancellation the test sets, and records the trailers the
 * code under test adds.
 */
class FakeServerCall final : public protocol::ovsim::IServerCall
{
public:
    /**
     * @brief Add a request metadata value; a key may repeat.
     * @param[in] key Metadata key.
     * @param[in] value Metadata value.
     */
    void addRequestMetadata(std::string key, std::string value)
    {
        m_requestMetadata.emplace_back(std::move(key), std::move(value));
    }

    /**
     * @brief Set the caller's deadline.
     * @param[in] deadline The deadline; `time_point::max()` for none, the default.
     */
    void setDeadline(std::chrono::system_clock::time_point deadline)
    {
        m_deadline = deadline;
    }

    /**
     * @brief Cancel the call, as a caller would.
     */
    void cancel() noexcept
    {
        m_cancelled = true;
    }

    /**
     * @brief Get the trailers added so far, in order.
     * @return Key and value pairs.
     */
    const std::vector<std::pair<std::string, std::string>>& getTrailers() const noexcept
    {
        return m_trailers;
    }

    /**
     * @brief Get the first trailer added under a key.
     * @param[in] key Metadata key.
     * @return The value, or no value.
     */
    std::optional<std::string> getTrailer(std::string_view key) const
    {
        for (const auto& [name, value] : m_trailers)
        {
            if (name == key)
            {
                return value;
            }
        }
        return std::nullopt;
    }

    /**
     * @brief Get the request metadata under a key.
     * @param[in] key Metadata key.
     * @return The first value and the number of values.
     */
    protocol::ovsim::RequestMetadata getRequestMetadata(std::string_view key) const override
    {
        protocol::ovsim::RequestMetadata found;
        for (const auto& [name, value] : m_requestMetadata)
        {
            if (name == key && found.count++ == 0)
            {
                found.first = value;
            }
        }
        return found;
    }

    /**
     * @brief Get the caller's deadline.
     * @return The deadline set with setDeadline(), or `time_point::max()`.
     */
    std::chrono::system_clock::time_point getDeadline() const noexcept override
    {
        return m_deadline;
    }

    /**
     * @brief Whether cancel() was called.
     * @return True once cancelled.
     */
    bool isCancelled() const noexcept override
    {
        return m_cancelled;
    }

    /**
     * @brief Record a trailer.
     * @param[in] key Metadata key.
     * @param[in] value Metadata value.
     */
    void addTrailer(std::string_view key, std::string_view value) override
    {
        m_trailers.emplace_back(std::string(key), std::string(value));
    }

private:
    std::vector<std::pair<std::string, std::string>> m_requestMetadata;
    std::chrono::system_clock::time_point m_deadline = std::chrono::system_clock::time_point::max();
    std::atomic<bool> m_cancelled{ false };
    std::vector<std::pair<std::string, std::string>> m_trailers;
};

} // namespace testing
} // namespace isaacsim
