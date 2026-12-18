# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Verify the compatibility surface that isaacsim.common keeps for downstream code."""

from __future__ import annotations

import contextlib
import fnmatch
import importlib
import io
import sys
import uuid
from collections.abc import Iterator

import carb
import carb.logging
import numpy
import omni.kit.test
from isaacsim.common.exceptions import IsaacSimException
from isaacsim.common.impl import deprecation as _deprecation
from isaacsim.common.logging import (
    ChannelLoggingConfig,
    ChannelSettingBehavior,
    ConfigureResult,
    ElapsedTimeUnit,
    GlobalLoggingConfig,
    Logger,
    LogLevel,
    OutputStream,
    configure_global,
)
from isaacsim.common.profiling import ovpc

LogRecord = tuple[str, int, str, int, str]

# The release notes quote this pattern so downstream suites can exclude the warning.
_DEPRECATION_PATTERN = "*isaacsim.common* is deprecated and will be removed in a future release*"
# The test configuration excludes error records from channels with this prefix from the failure patterns.
_EXPECTED_ERROR_CHANNEL = "isaacsim.common.tests.expected_error"


@contextlib.contextmanager
def _carb_records() -> Iterator[list[LogRecord]]:
    """Collect every Carbonite record submitted while the context is active.

    Yields:
        List that receives ``(source, level, filename, line, message)`` tuples.
    """
    records: list[LogRecord] = []
    kit_logging = carb.logging.acquire_logging()

    def capture(source: str, level: int, filename: str, line_number: int, message: str) -> None:
        records.append((source, level, filename, line_number, message))

    handle = kit_logging.add_logger(capture)
    try:
        yield records
    finally:
        kit_logging.remove_logger(handle)


@contextlib.contextmanager
def _level_threshold(level: int) -> Iterator[None]:
    """Set Kit's global logging threshold for the duration of the context.

    Args:
        level: Carbonite level to apply.

    Yields:
        Nothing.
    """
    kit_logging = carb.logging.acquire_logging()
    previous = kit_logging.get_level_threshold()
    kit_logging.set_level_threshold(level)
    try:
        yield
    finally:
        kit_logging.set_level_threshold(previous)


class TestLoggerCompatibility(omni.kit.test.AsyncTestCase):
    """Check the logger behavior that the released bindings documented."""

    async def test_keyword_call_uses_released_parameter_names(self) -> None:
        """Submit a record with ``severity=`` and ``message=`` keywords."""
        channel = f"{_EXPECTED_ERROR_CHANNEL}.keywords.{uuid.uuid4()}"
        marker = f"keyword-{uuid.uuid4()}"
        with _carb_records() as records:
            Logger(channel=channel).log(severity=LogLevel.ERROR, message=marker)
        matching = [record for record in records if record[4] == marker]
        self.assertEqual(len(matching), 1)
        self.assertEqual(matching[0][0], channel)
        self.assertEqual(matching[0][1], carb.logging.LEVEL_ERROR)

    async def test_each_severity_maps_to_its_kit_level(self) -> None:
        """Map every method and severity to the matching Carbonite level."""
        channel = f"{_EXPECTED_ERROR_CHANNEL}.levels.{uuid.uuid4()}"
        logger = Logger(channel)
        expected = {
            "verbose": carb.logging.LEVEL_VERBOSE,
            "info": carb.logging.LEVEL_INFO,
            "warning": carb.logging.LEVEL_WARN,
            "warn": carb.logging.LEVEL_WARN,
            "error": carb.logging.LEVEL_ERROR,
        }
        with _level_threshold(carb.logging.LEVEL_VERBOSE), _carb_records() as records:
            for method in expected:
                getattr(logger, method)(f"{method}-{channel}")
            logger.log(LogLevel.INFO, f"log-{channel}")
        observed = {record[4]: record[1] for record in records if record[0] == channel}
        expected_records = {f"{method}-{channel}": level for method, level in expected.items()}
        expected_records[f"log-{channel}"] = carb.logging.LEVEL_INFO
        self.assertEqual(observed, expected_records)

    async def test_report_prints_and_submits_an_info_record(self) -> None:
        """Print ``[channel] message`` before returning and submit the message at info level."""
        channel = f"isaacsim.common.tests.report.{uuid.uuid4()}"
        marker = f"report-{uuid.uuid4()}"
        stdout = io.StringIO()
        with _level_threshold(carb.logging.LEVEL_INFO), _carb_records() as records:
            with contextlib.redirect_stdout(stdout):
                Logger(channel).report(marker)
        self.assertIn(f"[{channel}] {marker}\n", stdout.getvalue())
        matching = [record for record in records if record[4] == marker]
        self.assertEqual(len(matching), 1)
        self.assertEqual(matching[0][0], channel)
        self.assertEqual(matching[0][1], carb.logging.LEVEL_INFO)

    async def test_report_prints_when_info_is_filtered(self) -> None:
        """Print the report line even when the global threshold drops its record."""
        channel = f"isaacsim.common.tests.report.filtered.{uuid.uuid4()}"
        marker = f"report-filtered-{uuid.uuid4()}"
        stdout = io.StringIO()
        with _level_threshold(carb.logging.LEVEL_ERROR), _carb_records() as records:
            with contextlib.redirect_stdout(stdout):
                Logger(channel).report(marker)
        self.assertIn(f"[{channel}] {marker}\n", stdout.getvalue())
        self.assertEqual([record for record in records if record[4] == marker], [])

    async def test_is_enabled_follows_the_global_threshold(self) -> None:
        """Admit exactly the severities at or above Kit's global threshold, and submit only those."""
        channel = f"isaacsim.common.tests.enabled.{uuid.uuid4()}"
        logger = Logger(channel)
        with _level_threshold(carb.logging.LEVEL_WARN), _carb_records() as records:
            self.assertFalse(logger.is_enabled(LogLevel.VERBOSE))
            self.assertFalse(logger.is_enabled(LogLevel.INFO))
            self.assertTrue(logger.is_enabled(LogLevel.WARNING))
            self.assertTrue(logger.is_enabled(LogLevel.ERROR))
            logger.info(f"dropped-{channel}")
            logger.warning(f"kept-{channel}")
        self.assertEqual([record[4] for record in records if record[0] == channel], [f"kept-{channel}"])
        with _level_threshold(carb.logging.LEVEL_VERBOSE):
            self.assertTrue(logger.is_enabled(LogLevel.VERBOSE))

    async def test_integer_severities_are_accepted(self) -> None:
        """Accept an integer equal to a ``LogLevel`` value, as the released bindings did."""
        channel = f"isaacsim.common.tests.integer.{uuid.uuid4()}"
        logger = Logger(channel)
        with _level_threshold(carb.logging.LEVEL_WARN), _carb_records() as records:
            self.assertTrue(logger.is_enabled(LogLevel.WARNING.value))
            self.assertFalse(logger.is_enabled(LogLevel.INFO.value))
            self.assertTrue(logger.is_enabled(numpy.int64(LogLevel.ERROR.value)))
            logger.log(LogLevel.WARNING.value, f"integer-{channel}")
            logger.log(numpy.int64(LogLevel.WARNING.value), f"numpy-{channel}")
            logger.log(LogLevel.INFO.value, f"dropped-{channel}")
        observed = [(record[1], record[4]) for record in records if record[0] == channel]
        self.assertEqual(
            observed,
            [(carb.logging.LEVEL_WARN, f"integer-{channel}"), (carb.logging.LEVEL_WARN, f"numpy-{channel}")],
        )

    async def test_invalid_arguments_are_rejected(self) -> None:
        """Reject an empty channel with ``ValueError`` and wrong argument types with ``TypeError``."""
        with self.assertRaises(ValueError):
            Logger("")
        logger = Logger("isaacsim.common.tests.invalid")
        for severity in (4, -1, 2.0, numpy.float64(2.0), "2", "WARNING", None):
            with self.subTest(severity=severity):
                with self.assertRaises(TypeError):
                    logger.log(severity, "invalid severity")
                with self.assertRaises(TypeError):
                    logger.is_enabled(severity)
        with self.assertRaises(TypeError):
            logger.warning(42)
        with self.assertRaises(TypeError):
            logger.warning("positional capture_source", True)
        with self.assertRaises(AttributeError):
            logger.channel = "other"

    async def test_configuration_names_raise_only_when_used(self) -> None:
        """Keep the removed configuration names importable and refuse every use."""
        for configuration_type in (GlobalLoggingConfig, ChannelLoggingConfig):
            with self.subTest(name=configuration_type.__name__):
                with self.assertRaisesRegex(NotImplementedError, "/log/"):
                    configuration_type()
        for enumeration, member in (
            (ChannelSettingBehavior, "OVERRIDE"),
            (ConfigureResult, "SUCCESS"),
            (ElapsedTimeUnit, "MILLISECONDS"),
            (OutputStream, "STDERR"),
        ):
            with self.subTest(name=enumeration.__name__):
                with self.assertRaises(NotImplementedError):
                    getattr(enumeration, member)
                with self.assertRaises(NotImplementedError):
                    enumeration(0)
        with self.assertRaisesRegex(NotImplementedError, "/log/"):
            configure_global(None)

    async def test_log_level_keeps_its_members(self) -> None:
        """Keep the released ``LogLevel`` member names and values."""
        self.assertEqual(
            {member.name: member.value for member in LogLevel},
            {"VERBOSE": 0, "INFO": 1, "WARNING": 2, "ERROR": 3},
        )


class TestProfilingAndExceptionsCompatibility(omni.kit.test.AsyncTestCase):
    """Check the profiling facade and the exception base."""

    async def test_profile_returns_the_function_unchanged(self) -> None:
        """Return the original function with and without released decorator arguments."""

        def workload(value: int) -> int:
            return value + 1

        self.assertIs(ovpc.profile(workload), workload)
        self.assertIs(ovpc.profile(name="zone")(workload), workload)
        self.assertIs(
            ovpc.profile(name="zone", category="isaacsim", modes=ovpc.InstrumentationMode.NVTX)(workload), workload
        )
        self.assertIs(
            ovpc.profile(workload, name="zone", category="isaacsim", modes=ovpc.InstrumentationMode.ALL), workload
        )
        self.assertEqual(workload(1), 2)
        self.assertEqual(
            {member.name: int(member) for member in ovpc.InstrumentationMode},
            {"TIMING": 1, "RECORD": 2, "NVTX": 4},
        )
        self.assertEqual(int(ovpc.InstrumentationMode.ALL), 7)

    async def test_isaacsim_exception_is_a_plain_exception(self) -> None:
        """Raise and catch ``IsaacSimException`` as an ``Exception`` subclass."""
        self.assertTrue(issubclass(IsaacSimException, Exception))
        with self.assertRaises(IsaacSimException):
            raise IsaacSimException("compatibility")


class TestDeprecationWarning(omni.kit.test.AsyncTestCase):
    """Check the one-time deprecation warning of each compatibility package."""

    async def test_each_package_warns_once_with_its_replacement(self) -> None:
        """Warn once per package at warning level, name the replacement, and stay silent on re-import."""
        packages = {
            "isaacsim.common.logging": "carb.log_warn",
            "isaacsim.common.profiling.ovpc": "carb.profiler.profile(zone_name=...)",
            "isaacsim.common.exceptions": "the built-in exception classes",
        }
        for package, replacement in packages.items():
            with self.subTest(package=package):
                parent_name, _, child_name = package.rpartition(".")
                parent = sys.modules[parent_name]
                original = sys.modules[package]
                self.assertIn(package, _deprecation._warned_packages)
                _deprecation._warned_packages.discard(package)
                try:
                    with _carb_records() as records:
                        del sys.modules[package]
                        importlib.import_module(package)
                        del sys.modules[package]
                        importlib.import_module(package)
                finally:
                    sys.modules[package] = original
                    setattr(parent, child_name, original)
                    _deprecation._warned_packages.add(package)
                warnings = [record for record in records if "is deprecated" in record[4]]
                self.assertEqual(len(warnings), 1, warnings)
                source, level, _, _, message = warnings[0]
                self.assertEqual(source, package)
                self.assertEqual(level, carb.logging.LEVEL_WARN)
                self.assertTrue(message.startswith(f"{package} is deprecated"), message)
                self.assertIn(replacement, message)
                self.assertTrue(fnmatch.fnmatchcase(message, _DEPRECATION_PATTERN), message)
