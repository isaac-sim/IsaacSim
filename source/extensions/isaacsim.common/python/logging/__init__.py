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

"""Deprecated channel logger that submits records to Kit's Carbonite logging.

New code uses ``carb.log_verbose``, ``carb.log_info``, ``carb.log_warn`` and ``carb.log_error``.
The backend-configuration names remain importable but raise :class:`NotImplementedError` when used;
configure logging with Kit's ``/log/*`` settings instead.
"""

from __future__ import annotations

import enum
import operator
import sys
from types import FrameType
from typing import Any, NoReturn

import carb

from ..impl.deprecation import warn_once

__all__ = [
    "ChannelLoggingConfig",
    "ChannelSettingBehavior",
    "ConfigureResult",
    "ElapsedTimeUnit",
    "GlobalLoggingConfig",
    "LogLevel",
    "Logger",
    "OutputStream",
    "configure_global",
    "flush",
]

warn_once(__name__, "carb.log_verbose, carb.log_info, carb.log_warn or carb.log_error")

_UNSUPPORTED_CONFIGURATION = (
    "{name} is not supported by the isaacsim.common compatibility extension; configure logging with Kit's /log/* "
    "settings instead"
)


class LogLevel(enum.Enum):
    """Severity of a submitted log record.

    Example:

    .. code-block:: python

        >>> from isaacsim.common.logging import LogLevel

        >>> LogLevel.WARNING.name
        'WARNING'
    """

    VERBOSE = 0
    """Detailed diagnostic information."""
    INFO = 1
    """Informational messages."""
    WARNING = 2
    """Potential problems that allow continued operation."""
    ERROR = 3
    """Failures that prevented an operation from completing."""


_CARB_LEVELS = {
    LogLevel.VERBOSE: carb.logging.LEVEL_VERBOSE,
    LogLevel.INFO: carb.logging.LEVEL_INFO,
    LogLevel.WARNING: carb.logging.LEVEL_WARN,
    LogLevel.ERROR: carb.logging.LEVEL_ERROR,
}


def _carb_level(severity: LogLevel | int) -> int:
    """Return the Carbonite level for a severity.

    As with the released bindings, an integer (any object with ``__index__``, such as ``numpy.int64``) equal to a
    :class:`LogLevel` value is accepted.

    Args:
        severity: Severity to convert.

    Returns:
        Matching Carbonite log level.

    Raises:
        TypeError: If ``severity`` is neither a :class:`LogLevel` nor an integer equal to one of its values.
    """
    if not isinstance(severity, LogLevel):
        try:
            value = operator.index(severity)
        except TypeError:
            raise TypeError(f"severity must be a LogLevel, not {type(severity).__name__}") from None
        try:
            severity = LogLevel(value)
        except ValueError:
            raise TypeError(f"severity {severity} is not a LogLevel value") from None
    return _CARB_LEVELS[severity]


def _check_message(message: str) -> None:
    """Reject a message that is not a string.

    Args:
        message: Message to check.

    Raises:
        TypeError: If ``message`` is not a string.
    """
    if not isinstance(message, str):
        raise TypeError(f"message must be a str, not {type(message).__name__}")


class Logger:
    """Deprecated logger with one immutable channel.

    Records go to Kit's Carbonite logging with the channel as their source. Use ``carb.log_*`` in new code.

    Args:
        channel: Non-empty channel attached to every submitted record.

    Raises:
        TypeError: If ``channel`` is not a string.
        ValueError: If ``channel`` is empty.

    Example:

    .. code-block:: python

        >>> from isaacsim.common.logging import Logger

        >>> logger = Logger("isaacsim.simulation")
    """

    __slots__ = ("_channel",)

    def __init__(self, channel: str) -> None:
        if not isinstance(channel, str):
            raise TypeError(f"channel must be a str, not {type(channel).__name__}")
        if not channel:
            raise ValueError("The logging channel must not be empty")
        self._channel = channel

    @property
    def channel(self) -> str:
        """The logger's immutable channel.

        Example:

        .. code-block:: python

            >>> logger.channel
            'isaacsim.simulation'
        """
        return self._channel

    def is_enabled(self, severity: LogLevel | int) -> bool:
        """Return whether Kit's global logging threshold currently admits a severity.

        Per-channel ``/log/channels/*`` overrides are not considered.

        Args:
            severity: Severity to query.

        Returns:
            Whether a record at the severity is currently admitted.

        Raises:
            TypeError: If ``severity`` is neither a :class:`LogLevel` nor an integer equal to one of its values.

        Example:

        .. code-block:: python

            >>> logger.is_enabled(LogLevel.ERROR)
            True
        """
        return self._admits(_carb_level(severity))

    @staticmethod
    def _admits(level: int) -> bool:
        """Return whether Kit's global logging threshold admits a Carbonite level.

        Args:
            level: Carbonite level to query.

        Returns:
            Whether a record at the level is currently admitted.
        """
        logging_interface = carb.logging.acquire_logging()
        return logging_interface.is_log_enabled() and level >= logging_interface.get_level_threshold()

    def _submit(self, severity: LogLevel | int, message: str, capture_source: bool, caller: FrameType | None) -> None:
        """Submit a record if its severity is admitted.

        Args:
            severity: Severity assigned to the record.
            message: Message to submit.
            capture_source: Whether to attach the caller's filename, function, and line.
            caller: Frame of the public method's immediate caller.

        Raises:
            TypeError: If ``severity`` or ``message`` has the wrong type.
        """
        _check_message(message)
        level = _carb_level(severity)
        if not self._admits(level):
            return
        filename, function, line = "", "", 0
        if capture_source and caller is not None:
            filename, function, line = caller.f_code.co_filename, caller.f_code.co_name, caller.f_lineno
        carb.log(self._channel, level, filename, function, line, message)

    def log(self, severity: LogLevel | int, message: str, *, capture_source: bool = False) -> None:
        """Submit an already formatted message.

        Args:
            severity: Severity assigned to the record, as a :class:`LogLevel` or its integer value.
            message: Message to submit.
            capture_source: Whether to attach the immediate Python caller's filename, function, and line.

        Raises:
            TypeError: If ``severity`` or ``message`` has the wrong type.

        Example:

        .. code-block:: python

            >>> logger.log(LogLevel.INFO, "Simulation initialized")
        """
        self._submit(severity, message, capture_source, sys._getframe(1) if capture_source else None)

    def verbose(self, message: str, *, capture_source: bool = False) -> None:
        """Submit a VERBOSE record.

        Args:
            message: Message to submit.
            capture_source: Whether to attach the immediate Python caller's filename, function, and line.

        Example:

        .. code-block:: python

            >>> logger.verbose("Loaded detailed simulation state")
        """
        self._submit(LogLevel.VERBOSE, message, capture_source, sys._getframe(1) if capture_source else None)

    def info(self, message: str, *, capture_source: bool = False) -> None:
        """Submit an INFO record.

        Args:
            message: Message to submit.
            capture_source: Whether to attach the immediate Python caller's filename, function, and line.

        Example:

        .. code-block:: python

            >>> logger.info("Simulation initialized")
        """
        self._submit(LogLevel.INFO, message, capture_source, sys._getframe(1) if capture_source else None)

    def warning(self, message: str, *, capture_source: bool = False) -> None:
        """Submit a WARNING record.

        Args:
            message: Message to submit.
            capture_source: Whether to attach the immediate Python caller's filename, function, and line.

        Example:

        .. code-block:: python

            >>> logger.warning("Using the fallback backend")
        """
        self._submit(LogLevel.WARNING, message, capture_source, sys._getframe(1) if capture_source else None)

    def warn(self, message: str, *, capture_source: bool = False) -> None:
        """Submit a WARNING record.

        Alias for :meth:`warning`.

        Args:
            message: Message to submit.
            capture_source: Whether to attach the immediate Python caller's filename, function, and line.

        Example:

        .. code-block:: python

            >>> logger.warn("Using the fallback backend")
        """
        self._submit(LogLevel.WARNING, message, capture_source, sys._getframe(1) if capture_source else None)

    def error(self, message: str, *, capture_source: bool = False) -> None:
        """Submit an ERROR record.

        Args:
            message: Message to submit.
            capture_source: Whether to attach the immediate Python caller's filename, function, and line.

        Example:

        .. code-block:: python

            >>> logger.error("Simulation initialization failed")
        """
        self._submit(LogLevel.ERROR, message, capture_source, sys._getframe(1) if capture_source else None)

    def report(self, message: str, *, capture_source: bool = False) -> None:
        """Print ``[channel] message`` to standard output and submit an INFO record.

        The line is printed and flushed before this method returns, whatever the logging threshold.

        Args:
            message: Message to print after the channel prefix and submit.
            capture_source: Whether to attach the immediate Python caller's filename, function, and line.

        Example:

        .. code-block:: python

            >>> logger.report("Calculation result: 42")
            [isaacsim.simulation] Calculation result: 42
        """
        _check_message(message)
        print(f"[{self._channel}] {message}", flush=True)
        self._submit(LogLevel.INFO, message, capture_source, sys._getframe(1) if capture_source else None)


def flush() -> None:
    """Return without draining, because Kit's logging delivers records synchronously by default.

    With ``/log/async=true`` this function does not guarantee that pending records were delivered.

    Example:

    .. code-block:: python

        >>> from isaacsim.common.logging import flush

        >>> flush()
    """


class _UnsupportedConfigurationType(type):
    """Metaclass that keeps a removed configuration name importable but unusable."""

    def __call__(cls, *args: Any, **kwargs: Any) -> NoReturn:
        """Refuse construction.

        Args:
            *args: Ignored positional arguments.
            **kwargs: Ignored keyword arguments.

        Raises:
            NotImplementedError: Always.
        """
        raise NotImplementedError(_UNSUPPORTED_CONFIGURATION.format(name=cls.__name__))

    def __getattr__(cls, name: str) -> NoReturn:
        """Refuse access to a removed member.

        Args:
            name: Requested attribute name.

        Raises:
            AttributeError: For special names, so introspection keeps working.
            NotImplementedError: For any other name, such as an enumeration member.
        """
        if name.startswith("__") and name.endswith("__"):
            raise AttributeError(name)
        raise NotImplementedError(_UNSUPPORTED_CONFIGURATION.format(name=f"{cls.__name__}.{name}"))


class ChannelLoggingConfig(metaclass=_UnsupportedConfigurationType):
    """Removed per-channel configuration patch. Constructing it raises :class:`NotImplementedError`."""


class GlobalLoggingConfig(metaclass=_UnsupportedConfigurationType):
    """Removed process-wide configuration patch. Constructing it raises :class:`NotImplementedError`."""


class ChannelSettingBehavior(metaclass=_UnsupportedConfigurationType):
    """Removed configuration enumeration. Using it raises :class:`NotImplementedError`."""


class ConfigureResult(metaclass=_UnsupportedConfigurationType):
    """Removed configuration enumeration. Using it raises :class:`NotImplementedError`."""


class ElapsedTimeUnit(metaclass=_UnsupportedConfigurationType):
    """Removed configuration enumeration. Using it raises :class:`NotImplementedError`."""


class OutputStream(metaclass=_UnsupportedConfigurationType):
    """Removed configuration enumeration. Using it raises :class:`NotImplementedError`."""


def configure_global(config: Any) -> NoReturn:
    """Refuse process-wide logging configuration; use Kit's ``/log/*`` settings instead.

    Args:
        config: Ignored configuration patch.

    Raises:
        NotImplementedError: Always.

    Example:

    .. code-block:: python

        >>> configure_global(None)
        Traceback (most recent call last):
        ...
        NotImplementedError: configure_global is not supported by the isaacsim.common compatibility extension; ...
    """
    raise NotImplementedError(_UNSUPPORTED_CONFIGURATION.format(name="configure_global"))
