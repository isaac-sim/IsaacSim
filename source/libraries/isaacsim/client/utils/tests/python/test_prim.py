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

"""Test the Python bindings of the prim utilities.

The native tests (tests/cpp/Prim.cpp) cover the matching and traversal semantics; these tests cover the binding:
argument conversion, keyword-only arguments, Python predicates, ``None`` results and error translation.
"""

from typing import Any

import isaacsim.client.utils.prim as prim_utils
import pytest
from isaacsim.common.exceptions import StatusCode, StatusError

from .fixtures import context  # noqa: F401 - imported so pytest can discover the fixture


def test_context(capsys: Any, context: Any) -> None:
    """Test that a simulation data context is required.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    context.define_prim("/World/A", "Xform")
    assert prim_utils.find_matching_prim_paths(context, "/World/A") == ["/World/A"]
    with pytest.raises(TypeError):
        prim_utils.find_matching_prim_paths(None, "/World/A")
    with pytest.raises(TypeError):
        prim_utils.find_matching_prim_paths(object(), "/World/A")
    with pytest.raises(TypeError):
        prim_utils.get_first_matching_child_prim("/World", predicate=lambda path: True)


def test_keyword_only_arguments(capsys: Any, context: Any) -> None:
    """Test that the options after the path are keyword-only.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    context.define_prim("/World/A", "Xform")
    assert prim_utils.find_matching_prim_paths(context, "/World", traverse=True) == ["/World", "/World/A"]
    with pytest.raises(TypeError):
        prim_utils.find_matching_prim_paths(context, "/World", True)
    with pytest.raises(TypeError):
        prim_utils.get_all_matching_child_prims(context, "/World", lambda path: True)
    with pytest.raises(TypeError):
        prim_utils.get_first_matching_child_prim(context, "/World", lambda path: True)
    with pytest.raises(TypeError):
        prim_utils.get_first_matching_parent_prim(context, "/World/A", lambda path: True)


def test_python_predicates(capsys: Any, context: Any) -> None:
    """Test that Python predicates select prims, and that a missing match returns None.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    context.define_prim("/World/A", "Cube")
    context.define_prim("/World/A/B", "Sphere")
    is_sphere = lambda path: context.read(path, "usd-prim-type")[0] == "Sphere"

    assert prim_utils.get_all_matching_child_prims(context, "/World", predicate=is_sphere) == ["/World/A/B"]
    assert prim_utils.get_all_matching_child_prims(context, "/World", predicate=is_sphere, max_depth=1) == []
    assert prim_utils.get_first_matching_child_prim(context, "/World", predicate=is_sphere) == "/World/A/B"
    assert prim_utils.get_first_matching_child_prim(context, "/World", predicate=lambda path: False) is None
    parent = prim_utils.get_first_matching_parent_prim(context, "/World/A/B", predicate=is_sphere, include_self=True)
    assert parent == "/World/A/B"
    assert prim_utils.get_first_matching_parent_prim(context, "/World/A/B", predicate=is_sphere) is None


def test_predicate_errors_propagate(capsys: Any, context: Any) -> None:
    """Test that an exception raised by a Python predicate reaches the caller unchanged.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    context.define_prim("/World/A", "Xform")

    def fail(path: str) -> bool:
        raise ValueError(f"Rejected {path}")

    with pytest.raises(ValueError, match="Rejected /World/A"):
        prim_utils.get_all_matching_child_prims(context, "/World", predicate=fail)
    with pytest.raises(ValueError, match="Rejected /World/A"):
        prim_utils.get_first_matching_child_prim(context, "/World", predicate=fail)
    with pytest.raises(ValueError, match="Rejected /World/A"):
        prim_utils.get_first_matching_parent_prim(context, "/World/A", predicate=fail, include_self=True)


def test_argument_conversion_errors(capsys: Any, context: Any) -> None:
    """Test that arguments that do not convert to the native types raise TypeError.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    context.define_prim("/World/A", "Xform")
    with pytest.raises(TypeError):  # max_depth is an unsigned size in C++
        prim_utils.get_all_matching_child_prims(context, "/World", predicate=lambda path: True, max_depth=-1)
    with pytest.raises(TypeError):
        prim_utils.get_first_matching_child_prim(context, "/World", predicate=lambda path: True, max_depth=-1)
    with pytest.raises(TypeError):
        prim_utils.get_all_matching_child_prims(context, "/World", predicate="not callable")


def test_status_errors(capsys: Any, context: Any) -> None:
    """Test that failed context reads raise StatusError with their code.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    with pytest.raises(StatusError) as error:
        prim_utils.get_first_matching_parent_prim(context, "/World/Missing", predicate=lambda path: True)
    assert error.value.code == StatusCode.INVALID_ARGUMENT
    with pytest.raises(StatusError):
        prim_utils.get_all_matching_child_prims(context, "/World/Missing", predicate=lambda path: True)
