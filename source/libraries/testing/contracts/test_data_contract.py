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

"""Every context reads and writes data as the IData contract says, and as the reference context does."""

from __future__ import annotations

import known_issues
import numpy as np
import pytest
import scene
from cases import (
    MISSING_ATTRIBUTE_CHECK,
    MISSING_PRIM_CHECK,
    READ_ATTRIBUTES,
    REFERENCE,
    WRITE_CHECK,
    ContextCase,
    read_shape_check,
    read_type_check,
)
from isaacsim.client.prims.shapes import Cube
from isaacsim.common.exceptions import StatusCode, StatusError

CUBE = scene.prim_path(Cube)


def test_a_write_reads_back(case: ContextCase) -> None:
    """Verify a value written through the context reads back through it, once the context made it readable.

    Args:
        case: The context case.
    """
    # A check that fails between a write and its settle, such as a setter whose second write is refused, leaves the
    # first pending; seal it, as a second untimed write of the same attribute before the next step is refused.
    case.settle()
    with known_issues.expect(case.name, WRITE_CHECK):
        current = float(np.ravel(case.context.read(CUBE, "size").numpy())[0])
        case.context.write(CUBE, "size", [current + 1.0])
        case.settle()
        assert float(np.ravel(case.context.read(CUBE, "size").numpy())[0]) == current + 1.0


@pytest.mark.parametrize(
    "path, attribute, check",
    [
        pytest.param("/World/Missing", "size", MISSING_PRIM_CHECK, id="prim"),
        pytest.param(CUBE, "missing", MISSING_ATTRIBUTE_CHECK, id="attribute"),
    ],
)
def test_a_missing_value_is_absent(case: ContextCase, path: str, attribute: str, check: str) -> None:
    """Verify a read of a missing prim or attribute fails as absent: INVALID_ARGUMENT with the absence detail.

    Args:
        case: The context case.
        path: The prim to read.
        attribute: The attribute to read.
        check: The check's name in :mod:`known_issues`.
    """
    with known_issues.expect(case.name, check):
        with pytest.raises(StatusError) as raised:
            case.context.read(path, attribute)
        assert raised.value.code == StatusCode.INVALID_ARGUMENT and "absent" in raised.value.details, str(raised.value)


@pytest.mark.parametrize("attribute", READ_ATTRIBUTES)
def test_a_read_has_the_reference_shape(
    case: ContextCase, attribute: str, context_cases: dict[str, ContextCase]
) -> None:
    """Verify a read returns the shape the reference context returns.

    Args:
        case: The context case.
        attribute: The attribute to read.
        context_cases: Every case.
    """
    expected = context_cases[REFERENCE].context.read(CUBE, attribute).numpy().shape
    with known_issues.expect(case.name, read_shape_check(attribute)):
        assert case.context.read(CUBE, attribute).numpy().shape == expected


@pytest.mark.parametrize("attribute", READ_ATTRIBUTES)
def test_a_read_has_the_reference_type(
    case: ContextCase, attribute: str, context_cases: dict[str, ContextCase]
) -> None:
    """Verify a read returns the element type the reference context returns.

    Args:
        case: The context case.
        attribute: The attribute to read.
        context_cases: Every case.
    """
    expected = context_cases[REFERENCE].context.read(CUBE, attribute).numpy().dtype
    with known_issues.expect(case.name, read_type_check(attribute)):
        assert case.context.read(CUBE, attribute).numpy().dtype == expected


def test_prim_classes_wrap_every_context(case: ContextCase) -> None:
    """Verify the prim classes wrap each context, all of which have prim structure.

    Args:
        case: The context case.
    """
    assert Cube(case.context, CUBE).paths == [CUBE]
