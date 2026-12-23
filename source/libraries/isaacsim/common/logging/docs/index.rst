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

.. _isaacsim-common-logging:
.. _isaacsim-common-logging-overview:

=======================
isaacsim.common.logging
=======================

Use ``isaacsim.common.logging`` to log messages from C, C++, or Python. Each library has a
logger with a fixed channel. The module links Carbonite statically and keeps it private.
Carbonite filters messages by severity, formats them, and delivers them to the configured
destinations. It also handles asynchronous delivery.

Logger construction only caches its channel and does not select a backend. As a result, a native
host can attach its Carbonite interface after you construct feature loggers. The first record
submission, admission query, or global configuration operation selects the standalone backend when
no host has attached. If the application owns Carbonite, host attachment must occur before these
operations.

The standalone backend disables absolute timestamps and enables a millisecond elapsed-time index on
Carbonite's default logger. The elapsed index starts when that logger emits its first message. The
application can then change process-wide Carbonite settings through ``configure_global``. The
``report()`` method always writes a standard-output line with the logger channel and caller's raw
message. Only the Carbonite copy receives the remaining backend formatting.

By design, the facade has no second callback registry or filtering engine. It translates four
delivered severity levels, preserves supplied source locations, and forwards already formatted
messages to Carbonite. C++ macros supply source locations automatically. Python callers select this
option per submission with ``capture_source=True``.

Its global configuration object patches Carbonite's process-wide and per-channel settings without a
second configuration store.

If the backend is unavailable, log submission is a no-op and admission queries return false.
Feature-library error reporting does not change.

.. _isaacsim-common-logging-configuration-ownership:

Global configuration ownership
------------------------------

Configure global logging only from the application or service entry point. Create one ``Logger`` in
each feature library. Keep the process policy unchanged. Every optional C++ and Python configuration
member means "leave the current Carbonite setting unchanged." Every unselected C field-mask bit has
the same meaning. This lets you change the file destination without resetting console formatting or
a host's existing severity policy.

The configuration includes these settings:

- Process admission and asynchronous delivery.
- Standard-stream and debug-console destinations.
- File path and append policy.
- Destination thresholds and flush policy.
- Absolute or elapsed timestamps.
- Source location fields and thread/process/trace identifiers.
- Color output and multi-process serialization.

File paths can be absolute or relative to the working directory at configuration time. They can
contain Carbonite's ``${pid}`` placeholder. Before you configure a file destination, create parent
directories.

Applications can patch channel enablement and minimum severity with explicit ``override`` or
``inherit`` behavior. Inheritance clears the Carbonite per-channel setting and restores the
process-wide policy. Feature loggers remain immutable channel handles and do not own filtering
state.

The facade serializes configuration calls with one another but does not stop concurrent logging.
Carbonite applies individual settings synchronously. There is no atomic multi-setting transaction.
Carbonite's file configuration setters do not report file-open failures. As a result, a
successful configuration result indicates that the backend accepted the settings. It does not
indicate that the backend opened the file.

Before shutdown or before you read a log file, call ``flush()``.

Callback dispatch follows Carbonite's contract because the facade does not add a callback layer.
With asynchronous delivery, Carbonite queues records from a callback after the current callback.
Carbonite can deliver these records to that callback later. Callback implementations that submit
records must prevent unbounded record generation.

.. _isaacsim-common-logging-python-usage:

Python usage
------------

Create a logger at feature-library initialization time. Keep it for that library's lifetime:

.. literalinclude:: snippets/usage.py
   :language: python
   :start-after: # [start-usage]
   :end-before: # [end-usage]

It is not necessary to shut down the logger explicitly. ``flush()`` is process-wide because
Carbonite, not an individual facade instance, owns pending records.

Use ``report()`` for result-style output that must stay visible at any configured Carbonite log
level. It synchronously writes and flushes ``[channel] message`` to standard output. Then it submits
the unprefixed message to Carbonite at ``INFO``. The Carbonite submission remains subject to
Carbonite's output policy. If Carbonite also routes the ``INFO`` record to the console, the message
can appear there a second time.

C++ formatting macros accept an explicit logger, use ``{fmt}`` syntax, and preserve source file,
function, and line metadata. The warning-once and deprecation-once macros are thread-safe and submit
at most one admitted record per call site. Logging is supplemental. If you disable logging,
feature-library results and last-error behavior do not change.

See :doc:`api_c`, :doc:`api_cpp`, and :doc:`api_python` for language-specific references.

.. toctree::
    :maxdepth: 2

    api_c
    api_cpp
    api_python
