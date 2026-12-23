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

"""Provide custom exceptions raised by Isaac Sim."""

from __future__ import annotations

from isaacsim.common.exceptions.bindings._bindings import (
    AttributeNameError,
    IsaacSimException,
    PrimPathError,
    PrimPathStringError,
    StatusCode,
    ValueTypeError,
    _register_status_error,
)


class StatusError(IsaacSimException):
    """Raised when an operation that reports failure through a status result fails.

    Python code, such as an orchestration participant, can also raise it to report a
    specific status code.

    Args:
        message: Human-readable description of the failure.
        code: Status category the caller can act on.
        details: Typed diagnostics, such as the failing participant or an original traceback.

    Example:

    .. code-block:: python

        from isaacsim.common.exceptions import StatusCode, StatusError

        try:
            raise StatusError("Participant timed out", StatusCode.TIMEOUT, {"participant": "physics"})
        except StatusError as error:
            assert error.code == StatusCode.TIMEOUT
    """

    #: Status category the caller can act on.
    code: StatusCode
    #: Typed diagnostics, such as the failing participant or an original traceback.
    details: dict[str, bool | int | float | str]

    def __init__(
        self, message: str, code: StatusCode, details: dict[str, bool | int | float | str] | None = None
    ) -> None:
        details = dict(details or {})
        # Keep every argument in args so pickling and copying reconstruct the error.
        super().__init__(message, code, details)
        self.code = code
        self.details = details

    def __str__(self) -> str:
        """Return the failure message."""
        return str(self.args[0])


_register_status_error(StatusError)

__all__ = [
    "AttributeNameError",
    "IsaacSimException",
    "PrimPathError",
    "PrimPathStringError",
    "StatusCode",
    "StatusError",
    "ValueTypeError",
]
