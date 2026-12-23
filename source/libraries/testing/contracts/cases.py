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

"""The context cases and the names of their checks, shared by the contract tests and :mod:`known_issues`."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field


@dataclass
class ContextCase:
    """One context under test.

    Attributes:
        name: Identifier of the case in test ids and in :mod:`known_issues`.
        context: The context, as an application passes it to the prim classes.
        settle: Make the writes the context took readable through it.
    """

    name: str
    context: object
    settle: Callable[[], None] = field(default=lambda: None)


# The case names, in the order the tests run them.
CASE_NAMES = (
    "usd_openusd",
    "local_context_authoring",
    "local_context_simulating",
    "joined_authoring",
    "joined_simulating",
)

# The case every other case is compared with: a local OpenUSD stage.
REFERENCE = "usd_openusd"

# The cases whose contexts have prim structure, in case order: every case.
PRIM_CASES = CASE_NAMES

# The attributes whose reads are compared with the reference's.
READ_ATTRIBUTES = ("size", "extent")

# The data contract's checks, under the names :mod:`known_issues` lists them by.
WRITE_CHECK = "write reads back"
MISSING_PRIM_CHECK = "read missing prim"
MISSING_ATTRIBUTE_CHECK = "read missing attribute"


def read_shape_check(source: str) -> str:
    """Return the name of the check that a read has the reference's shape.

    Args:
        source: The attribute read, or the prim class getter as ``Class.get_x``.

    Returns:
        The check's name.
    """
    return f"read {source} shape"


def read_type_check(source: str) -> str:
    """Return the name of the check that a read has the reference's element type.

    Args:
        source: The attribute read, or the prim class getter as ``Class.get_x``.

    Returns:
        The check's name.
    """
    return f"read {source} type"


def getter_of(setter: str) -> str:
    """Return the name of a prim class setter's getter.

    Args:
        setter: The setter's name, as ``set_x``.

    Returns:
        The getter's name, as ``get_x``.
    """
    return "get_" + setter.removeprefix("set_")
