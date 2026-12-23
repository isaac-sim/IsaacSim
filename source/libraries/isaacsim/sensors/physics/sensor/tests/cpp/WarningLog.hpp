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

/**
 * @file
 * @brief Captures the warnings that the sensor models log, for the tests of this module.
 */

#pragma once

#include <doctest/doctest.h>
#include <isaacsim/common/logging/Logging.hpp>

#include <chrono>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <system_error>

#ifdef _WIN32
#    include <process.h>
#else
#    include <unistd.h>
#endif

namespace isaacsim
{
namespace sensors
{
namespace physics
{
namespace sensor
{
namespace testing
{

inline long currentProcessId()
{
#ifdef _WIN32
    return static_cast<long>(_getpid());
#else
    return static_cast<long>(getpid());
#endif
}

/** Captures the warnings that are logged while it lives. */
class WarningLog
{
public:
    WarningLog()
        : m_path(std::filesystem::temp_directory_path() /
                 ("isaacsim-sensors-physics-sensor-" + std::to_string(currentProcessId()) + "-" +
                  std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".log"))
    {
        namespace logging = isaacsim::common::logging;
        logging::GlobalLoggingConfiguration configuration;
        configuration.filePath = m_path.string();
        configuration.fileAppend = false;
        configuration.fileLevel = logging::LogLevel::eWarning;
        REQUIRE(logging::configureGlobalLogging(configuration) == logging::ConfigureResult::eSuccess);
    }

    WarningLog(const WarningLog&) = delete;
    WarningLog& operator=(const WarningLog&) = delete;

    ~WarningLog()
    {
        namespace logging = isaacsim::common::logging;
        logging::flush();
        logging::GlobalLoggingConfiguration configuration;
        configuration.filePath = "";
        logging::configureGlobalLogging(configuration);
        std::error_code ignored;
        std::filesystem::remove(m_path, ignored);
    }

    /** The number of times @p message occurs in the warnings logged so far. */
    std::size_t count(const std::string& message) const
    {
        isaacsim::common::logging::flush();
        std::ifstream file(m_path);
        const std::string contents((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
        std::size_t matches = 0;
        for (std::size_t position = contents.find(message); position != std::string::npos;
             position = contents.find(message, position + message.size()))
        {
            ++matches;
        }
        return matches;
    }

private:
    std::filesystem::path m_path;
};

} // namespace testing
} // namespace sensor
} // namespace physics
} // namespace sensors
} // namespace isaacsim
