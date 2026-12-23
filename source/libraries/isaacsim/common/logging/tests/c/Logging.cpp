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

#include "isaacsim/common/logging/Logging.h"

#include "isaacsim/common/logging/LoggingHost.h"

#include <doctest/doctest.h>

#include <cstddef>
// Provides UINT64_C.
#include <cstdint> // IWYU pragma: keep

TEST_SUITE("C API")
{
    TEST_CASE("Global configuration accepts the legacy structure size")
    {
        IsaacSimCommonLoggingGlobalConfig configuration = ISAACSIM_COMMON_LOGGING_GLOBAL_CONFIG_INIT;
        configuration.fields = ISAACSIM_COMMON_LOGGING_CONFIG_ELAPSED_TIME;
        configuration.elapsedTime = ISAACSIM_COMMON_LOGGING_ELAPSED_TIME_MILLISECONDS;

        CHECK(isaacsimCommonLoggingConfigureGlobal(&configuration) == ISAACSIM_COMMON_LOGGING_CONFIGURE_SUCCESS);

        configuration.structSize = offsetof(IsaacSimCommonLoggingGlobalConfig, channelConfigs);
        CHECK(isaacsimCommonLoggingConfigureGlobal(&configuration) == ISAACSIM_COMMON_LOGGING_CONFIGURE_SUCCESS);
    }

    TEST_CASE("Channel enablement can be overridden and restored")
    {
        constexpr const char* channelName = "isaacsim.test.c";
        IsaacSimCommonLoggingChannelConfig channel = ISAACSIM_COMMON_LOGGING_CHANNEL_CONFIG_INIT;
        channel.channel = channelName;
        channel.enabledBehavior = ISAACSIM_COMMON_LOGGING_CHANNEL_SETTING_OVERRIDE;
        channel.enabled = 0;

        IsaacSimCommonLoggingGlobalConfig configuration = ISAACSIM_COMMON_LOGGING_GLOBAL_CONFIG_INIT;
        configuration.fields = ISAACSIM_COMMON_LOGGING_CONFIG_CHANNELS;
        configuration.channelConfigs = &channel;
        configuration.channelConfigCount = 1;

        REQUIRE(isaacsimCommonLoggingConfigureGlobal(&configuration) == ISAACSIM_COMMON_LOGGING_CONFIGURE_SUCCESS);
        ISAACSIM_COMMON_LOGGING_ERROR(channelName, "disabled channel record");

        channel.enabledBehavior = ISAACSIM_COMMON_LOGGING_CHANNEL_SETTING_INHERIT;
        CHECK(isaacsimCommonLoggingConfigureGlobal(&configuration) == ISAACSIM_COMMON_LOGGING_CONFIGURE_SUCCESS);
    }

    TEST_CASE("Logging macros submit C API records")
    {
        constexpr const char* channelName = "isaacsim.test.c";
        ISAACSIM_COMMON_LOGGING_VERBOSE(channelName, "verbose record");
        ISAACSIM_COMMON_LOGGING_INFO(channelName, "info record");
        ISAACSIM_COMMON_LOGGING_WARNING(channelName, "isaacsim-c-api-backend-probe");
        ISAACSIM_COMMON_LOGGING_ERROR(channelName, "error record");
    }

    TEST_CASE("Report writes to standard output and submits to Carbonite")
    {
        ISAACSIM_COMMON_LOGGING_REPORT("isaacsim.test.c", "isaacsim-c-report-probe");
    }

    TEST_CASE("Invalid supplemental logging input is ignored")
    {
        constexpr const char* channelName = "isaacsim.test.c";
        isaacsimCommonLoggingWrite(ISAACSIM_COMMON_LOGGING_LOG_INFO, nullptr, "message", nullptr, nullptr, 0);
        isaacsimCommonLoggingWrite(ISAACSIM_COMMON_LOGGING_LOG_INFO, channelName, nullptr, nullptr, nullptr, 0);
        isaacsimCommonLoggingWrite(
            static_cast<IsaacSimCommonLoggingLogLevel>(99), channelName, "message", nullptr, nullptr, 0);
        isaacsimCommonLoggingReport(nullptr, "message", nullptr, nullptr, 0);
        isaacsimCommonLoggingReport(channelName, nullptr, nullptr, nullptr, 0);
    }

    TEST_CASE("Invalid global configuration is rejected")
    {
        CHECK(isaacsimCommonLoggingConfigureGlobal(nullptr) == ISAACSIM_COMMON_LOGGING_CONFIGURE_INVALID_ARGUMENT);

        IsaacSimCommonLoggingChannelConfig channel = ISAACSIM_COMMON_LOGGING_CHANNEL_CONFIG_INIT;
        channel.channel = "isaacsim.test.c";
        IsaacSimCommonLoggingGlobalConfig configuration = ISAACSIM_COMMON_LOGGING_GLOBAL_CONFIG_INIT;

        configuration.fields = UINT64_C(1) << 63;
        CHECK(isaacsimCommonLoggingConfigureGlobal(&configuration) == ISAACSIM_COMMON_LOGGING_CONFIGURE_INVALID_ARGUMENT);

        configuration.fields = ISAACSIM_COMMON_LOGGING_CONFIG_CHANNELS;
        configuration.channelConfigs = &channel;
        configuration.channelConfigCount = 1;
        channel.enabledBehavior = 99;
        CHECK(isaacsimCommonLoggingConfigureGlobal(&configuration) == ISAACSIM_COMMON_LOGGING_CONFIGURE_INVALID_ARGUMENT);

        channel.enabledBehavior = ISAACSIM_COMMON_LOGGING_CHANNEL_SETTING_INHERIT;
        configuration.channelConfigs = nullptr;
        CHECK(isaacsimCommonLoggingConfigureGlobal(&configuration) == ISAACSIM_COMMON_LOGGING_CONFIGURE_INVALID_ARGUMENT);

        configuration.channelConfigs = &channel;
        channel.structSize = 0;
        CHECK(isaacsimCommonLoggingConfigureGlobal(&configuration) == ISAACSIM_COMMON_LOGGING_CONFIGURE_INVALID_ARGUMENT);
    }

    TEST_CASE("Selected invalid levels and boolean settings are rejected")
    {
        IsaacSimCommonLoggingGlobalConfig configuration = ISAACSIM_COMMON_LOGGING_GLOBAL_CONFIG_INIT;
        const struct
        {
            uint64_t field;
            uint32_t* value;
        } booleans[] = {
            { ISAACSIM_COMMON_LOGGING_CONFIG_ENABLED, &configuration.enabled },
            { ISAACSIM_COMMON_LOGGING_CONFIG_ASYNCHRONOUS, &configuration.asynchronous },
            { ISAACSIM_COMMON_LOGGING_CONFIG_STANDARD_STREAM_ENABLED, &configuration.standardStreamEnabled },
            { ISAACSIM_COMMON_LOGGING_CONFIG_STANDARD_STREAM_FLUSH, &configuration.standardStreamFlush },
            { ISAACSIM_COMMON_LOGGING_CONFIG_DEBUG_CONSOLE_ENABLED, &configuration.debugConsoleEnabled },
            { ISAACSIM_COMMON_LOGGING_CONFIG_FILE_APPEND, &configuration.fileAppend },
            { ISAACSIM_COMMON_LOGGING_CONFIG_FILENAME_INCLUDED, &configuration.filenameIncluded },
            { ISAACSIM_COMMON_LOGGING_CONFIG_LINE_NUMBER_INCLUDED, &configuration.lineNumberIncluded },
            { ISAACSIM_COMMON_LOGGING_CONFIG_FUNCTION_NAME_INCLUDED, &configuration.functionNameIncluded },
            { ISAACSIM_COMMON_LOGGING_CONFIG_TIMESTAMP_INCLUDED, &configuration.timestampIncluded },
            { ISAACSIM_COMMON_LOGGING_CONFIG_UTC_TIMESTAMPS, &configuration.utcTimestamps },
            { ISAACSIM_COMMON_LOGGING_CONFIG_MICROSECOND_TIMESTAMPS, &configuration.microsecondTimestamps },
            { ISAACSIM_COMMON_LOGGING_CONFIG_THREAD_ID_INCLUDED, &configuration.threadIdIncluded },
            { ISAACSIM_COMMON_LOGGING_CONFIG_SOURCE_INCLUDED, &configuration.sourceIncluded },
            { ISAACSIM_COMMON_LOGGING_CONFIG_PROCESS_ID_INCLUDED, &configuration.processIdIncluded },
            { ISAACSIM_COMMON_LOGGING_CONFIG_TRACE_ID_INCLUDED, &configuration.traceIdIncluded },
            { ISAACSIM_COMMON_LOGGING_CONFIG_COLOR_INCLUDED, &configuration.colorIncluded },
            { ISAACSIM_COMMON_LOGGING_CONFIG_FORCE_ANSI_COLOR, &configuration.forceAnsiColor },
        };
        for (const auto& boolean : booleans)
        {
            configuration.fields = boolean.field;
            *boolean.value = 2;
            CHECK(isaacsimCommonLoggingConfigureGlobal(&configuration) ==
                  ISAACSIM_COMMON_LOGGING_CONFIGURE_INVALID_ARGUMENT);
        }
        const struct
        {
            uint64_t field;
            int32_t* value;
        } enumerations[] = {
            { ISAACSIM_COMMON_LOGGING_CONFIG_MINIMUM_LEVEL, &configuration.minimumLevel },
            { ISAACSIM_COMMON_LOGGING_CONFIG_STANDARD_STREAM_LEVEL, &configuration.standardStreamLevel },
            { ISAACSIM_COMMON_LOGGING_CONFIG_DEBUG_CONSOLE_LEVEL, &configuration.debugConsoleLevel },
            { ISAACSIM_COMMON_LOGGING_CONFIG_FILE_LEVEL, &configuration.fileLevel },
            { ISAACSIM_COMMON_LOGGING_CONFIG_FILE_FLUSH_LEVEL, &configuration.fileFlushLevel },
            { ISAACSIM_COMMON_LOGGING_CONFIG_OUTPUT_STREAM, &configuration.outputStream },
            { ISAACSIM_COMMON_LOGGING_CONFIG_ELAPSED_TIME, &configuration.elapsedTime },
        };
        for (const auto& enumeration : enumerations)
        {
            configuration.fields = enumeration.field;
            *enumeration.value = 99;
            CHECK(isaacsimCommonLoggingConfigureGlobal(&configuration) ==
                  ISAACSIM_COMMON_LOGGING_CONFIGURE_INVALID_ARGUMENT);
        }
        // Every field above now holds an invalid value; unselected fields are not validated.
        configuration.fields = 0;
        CHECK(isaacsimCommonLoggingConfigureGlobal(&configuration) == ISAACSIM_COMMON_LOGGING_CONFIGURE_SUCCESS);
    }

    TEST_CASE("Flush drains the process backend")
    {
        isaacsimCommonLoggingFlush();
    }

    TEST_CASE("Host integration rejects invalid ownership input")
    {
        IsaacSimCommonLoggingHostToken token = 0;
        CHECK(isaacsimCommonLoggingAttachCarboniteHost(nullptr, &token) == ISAACSIM_COMMON_LOGGING_HOST_INVALID_ARGUMENT);
        CHECK(isaacsimCommonLoggingAttachCarboniteHost(reinterpret_cast<void*>(1), nullptr) ==
              ISAACSIM_COMMON_LOGGING_HOST_INVALID_ARGUMENT);
        CHECK(isaacsimCommonLoggingDetachCarboniteHost(0) == ISAACSIM_COMMON_LOGGING_HOST_INVALID_ARGUMENT);
    }
}
