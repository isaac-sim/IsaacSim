..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

   Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

   http://www.apache.org/licenses/LICENSE-2.0

   Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.

.. _isaacsim-common-logging-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Include ``isaacsim/common/logging/Logging.hpp``. Link ``isaacsim::common-logging``. Store one
``Logger`` for each feature-library channel:

.. code-block:: cpp

    #include <isaacsim/common/logging/Logging.hpp>

    using isaacsim::common::logging::LogLevel;
    using isaacsim::common::logging::Logger;

    Logger logger("isaacsim.simulation");
    logger.log(LogLevel::eInfo, "Simulation initialized");

During construction, ``Logger`` copies its non-empty channel but does not select a backend. As a
result, a native host can attach after you create feature loggers. Records have four delivered
severities: ``eVerbose``, ``eInfo``, ``eWarning``, and ``eError``. Carbonite owns filtering and
output policy. The facade has no callback registry, per-logger policy, or last-error state.

The C++ macros use the pinned header-only ``{fmt}`` dependency, submit without a second message
copy, and preserve source location metadata:

.. code-block:: cpp

    ISAACSIM_LOG_INFO(logger, "Loaded {} objects", objectCount);
    ISAACSIM_LOG_WARN(logger, "Falling back to backend {}", backendName);
    ISAACSIM_LOG_WARN_ONCE(logger, "The fallback backend is active");
    ISAACSIM_LOG_DEPRECATION_ONCE(logger, "old_api() is deprecated; use new_api() instead");

``ISAACSIM_LOG_WARNING_ONCE`` and its ``ISAACSIM_LOG_WARN_ONCE`` alias submit at most one admitted
record for each macro call site. This limit also applies when multiple threads reach that site
concurrently. A filtered call does not consume the call site's record.
``ISAACSIM_LOG_DEPRECATION_ONCE`` has the same behavior at ``WARNING`` severity and leaves the
deprecation message unchanged.

All formatting macros check admission before they evaluate their formatting arguments. If
expensive work must occur before the macro call, use ``Logger::isEnabled``. Also use this method
before you build a message for a direct ``Logger::log`` call.

For code that already owns source metadata, pass ``SourceLocation`` to ``Logger::log`` or
``Logger::report`` directly:

.. code-block:: cpp

    using isaacsim::common::logging::SourceLocation;

    logger.log(LogLevel::eInfo, message, SourceLocation{ sourceFile, sourceFunction, sourceLine });

The logger borrows the three pointers only for the call. A default-constructed ``SourceLocation``
omits the metadata.

Use ``report`` for result-style output that must stay visible at any configured Carbonite log
level. The formatted macro also preserves source metadata:

.. code-block:: cpp

    logger.report("Calculation complete");
    ISAACSIM_REPORT(logger, "Calculation result: {:.2f}", result);

Both forms synchronously write and flush ``[channel] message`` to standard output. Then they submit
the unprefixed message to Carbonite at ``INFO``. Carbonite still controls admission and routing of
the log record, so console routing of ``INFO`` can display the message a second time.

The facade ignores formatting failures because logging is supplemental. For compile-time
format-string checking with the pinned fmt 7 dependency, callers can wrap a literal with
``FMT_STRING``.

.. _isaacsim-common-logging-cpp-configuration:

Application-level configuration
================================

``GlobalLoggingConfiguration`` is an application-level patch over Carbonite's process-wide default
logger and named channels. Empty optionals leave current scalar settings unchanged, so
applications can update one destination without resetting the others. ``fileLevel`` only filters
records that Carbonite admits, so also lower ``minimumLevel`` to write ``eInfo`` records to the file:

.. code-block:: cpp

    using isaacsim::common::logging::ConfigureResult;
    using isaacsim::common::logging::GlobalLoggingConfiguration;
    using isaacsim::common::logging::LogLevel;
    using isaacsim::common::logging::configureGlobalLogging;

    GlobalLoggingConfiguration configuration;
    configuration.filePath = "logs/isaac-sim-${pid}.log";
    configuration.fileAppend = true;
    configuration.minimumLevel = LogLevel::eInfo;
    configuration.fileLevel = LogLevel::eInfo;
    if (configureGlobalLogging(configuration) != ConfigureResult::eSuccess)
    {
        // Invalid configuration or unavailable backend.
    }

An empty ``filePath`` string disables file logging. Before you configure the destination, create
parent directories. At configuration time, Carbonite resolves relative paths from the working
directory. Its configuration interface does not report file-open failures. Configure this
process-wide policy only from the application entry point.

Applications can also patch Carbonite's per-channel enablement and threshold. ``eOverride`` applies
the supplied value, ``eInherit`` clears the corresponding channel override, and ``eUnchanged``
leaves it untouched:

.. code-block:: cpp

    using isaacsim::common::logging::ChannelLoggingConfiguration;
    using isaacsim::common::logging::ChannelSettingBehavior;

    ChannelLoggingConfiguration channel;
    channel.channel = "isaacsim.sensors.camera";
    channel.enabledBehavior = ChannelSettingBehavior::eOverride;
    channel.enabled = false;

    GlobalLoggingConfiguration channelConfiguration;
    channelConfiguration.channels.push_back(channel);
    configureGlobalLogging(channelConfiguration);

Enablement and minimum-level behaviors are independent. Carbonite filters records. The
``Logger`` does not keep a local policy copy.

Logging calls are ``noexcept`` and return ``void``. Use ``isaacsim::common::logging::flush()`` only
when the application must explicitly drain Carbonite's process-wide logging backend. Logger
destruction does not flush global state.

The declarations and Doxygen comments in ``Logging.hpp`` are the authoritative C++ reference.
