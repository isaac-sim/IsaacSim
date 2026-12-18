# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Compatibility entry points for the retired cross-backend parameter copy.

Single-axis parameters now use shared NewtonJointAPI attributes. D6 parameters
are axis-specific and cannot be copied onto one joint-level Newton value.
Old callers may still invoke these functions or the registered command; they
must not turn legacy load-dependent friction coefficients into effort values.
"""

from __future__ import annotations

import inspect
from dataclasses import dataclass, field
from typing import Any

from omni.kit.commands import Command, execute, register_all_commands_in_module
from pxr import Usd

COPYABLE_PARAM_KEYS: tuple[str, ...] = ()


@dataclass(frozen=True)
class JointParamCopyTarget:
    """Former copy target, retained for callers holding an old selection."""

    joint_path: str
    display_name: str
    resolutions: tuple


@dataclass
class JointParamCopyResult:
    """Result of a compatibility no-op; no USD attributes are written."""

    joints_written: int = 0
    params_written: int = 0
    target_backend: str = ""
    unwritable_attrs: list = field(default_factory=list)

    @property
    def wrote_nothing(self) -> bool:
        """Return whether no joints were changed."""
        return self.joints_written == 0


def copyable_joint_params(joint: object, backend: str, solver: str = "") -> list:
    """Return no parameters: shared and axis-specific values need no backend copy."""
    return []


def joint_param_copy_targets(entries: object, backend: str, solver: str = "") -> list[JointParamCopyTarget]:
    """Return no targets for the retired independent-backend copy action."""
    return []


class CopyJointParamsToOtherBackendCommand(Command):
    """Keep old command invocations harmless after the schema migration."""

    @classmethod
    def execute(cls, *args: Any, **kwargs: Any) -> Any:
        """Dispatch the compatibility command with its original signature."""
        bound = inspect.signature(cls.__init__).bind(0, *args, **kwargs)
        bound.arguments.pop("self")
        return execute(cls.__name__, **bound.kwargs)

    def __init__(
        self, stage: Usd.Stage, joint_path: str, backend: str, solver: str = "", param_keys: list | None = None
    ) -> None:
        """Accept the former arguments without retaining or editing the stage."""
        pass

    def do(self) -> JointParamCopyResult:
        """Leave shared settings, legacy data and all D6 axes unchanged."""
        return JointParamCopyResult()

    def undo(self) -> None:
        """No values were changed, so undo also leaves the stage unchanged."""
        pass


def copy_joint_params_to_other_backend(
    stage: Usd.Stage, targets: list, backend: str, solver: str = "", param_keys: list | None = None
) -> JointParamCopyResult:
    """Leave the stage unchanged even when passed stale targets from an old UI."""
    return JointParamCopyResult()


def copy_summary_text(result: JointParamCopyResult) -> str:
    """Explain why the former copy operation does not write anything."""
    return (
        "Single-axis joint settings are shared between PhysX and Newton; D6 settings are per axis. Nothing was copied."
    )


def copy_target_schema_label(backend: str) -> str:
    """Return no destination for the retired copy action."""
    return ""


register_all_commands_in_module(__name__)
