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

"""Provide shared test fixtures."""

import contextlib
from collections.abc import Iterator
from typing import Any, TypeVar

import pytest
from isaacsim.common.exceptions import StatusError
from isaacsim.context.usd import Backend, UsdContext, make_usd_context

T = TypeVar("T")


@pytest.fixture(scope="function")
def context(request: pytest.FixtureRequest) -> Iterator[UsdContext]:
    """Create and destroy a simulation context for a test.

    Args:
        request: Pytest fixture request.

    Yields:
        The test simulation context.
    """
    context = make_usd_context(Backend.OPENUSD)
    if hasattr(request, "param") and "usd_path" in request.param:
        context.create(request.param["usd_path"])
    else:
        context.create()
    yield context
    context.close()


def get_test_prims(context: UsdContext, wrapper_class: type[T], type_name: str, populate: bool, count: int = 5) -> T:
    """Get a wrapper over the test prims ``/World/Prim0`` to ``/World/Prim{count - 1}``.

    When populating, the prims are defined on the stage beforehand and wrapped through the class
    constructor, using a regular expression. Otherwise, they are defined through the class ``define``
    method, after removing the prims defined by a previous example, since hypothesis reuses the
    function-scoped ``context`` fixture across the examples of a test.

    Args:
        context: Simulation context used by the test.
        wrapper_class: Wrapper class whose constructor or ``define`` method is exercised.
        type_name: USD type name of the prims to populate the stage with.
        populate: Whether to populate the test stage.
        count: Number of prims to wrap.

    Returns:
        The wrapper over the test prims.
    """
    paths = [f"/World/Prim{index}" for index in range(count)]
    if populate:
        for path in paths:
            context.define_prim(path, type_name)
        return wrapper_class(context, "/World/Prim.*")
    for path in paths:
        with contextlib.suppress(StatusError):
            context.remove_prim(path)
    return wrapper_class.define(context, paths)


def get_test_materials(context: UsdContext, wrapper_class: Any, wrap: bool, count: int = 5) -> Any:
    """Get a wrapper over the test materials ``/World/Material0`` to ``/World/Material{count - 1}``.

    The materials are defined through the class ``define`` method, after removing the materials defined by a previous
    example, since hypothesis reuses the function-scoped ``context`` fixture across the examples of a test. When
    wrapping, the defined materials are wrapped again through the class constructor, using a regular expression.

    Args:
        context: Simulation context used by the test.
        wrapper_class: Wrapper class whose ``define`` method (and constructor) is exercised.
        wrap: Whether to wrap the defined materials through the class constructor.
        count: Number of materials to wrap.

    Returns:
        The wrapper over the test materials.
    """
    paths = [f"/World/Material{index}" for index in range(count)]
    for path in paths:
        with contextlib.suppress(StatusError):
            context.remove_prim(path)
    materials = wrapper_class.define(context, paths)
    return wrapper_class(context, "/World/Material.*") if wrap else materials
