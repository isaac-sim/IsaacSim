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

"""Test the Python bindings of the semantic-label utilities.

The native tests (tests/cpp/Semantics.cpp) cover the labeling semantics; these tests cover the binding: argument
conversion, keyword-only arguments, the returned dictionary and error translation.
"""

from typing import Any

import isaacsim.client.utils.semantics as semantics_utils
import pytest
from isaacsim.common.exceptions import StatusError

from .fixtures import context  # noqa: F401 - imported so pytest can discover the fixture


def test_context(capsys: Any, context: Any) -> None:
    """Test that a simulation data context is required.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    context.define_prim("/World/A", "Cube")
    assert semantics_utils.get_labels(context, "/World/A") == {}
    with pytest.raises(TypeError):
        semantics_utils.get_labels(None, "/World/A")
    with pytest.raises(TypeError):
        semantics_utils.get_labels(object(), "/World/A")
    with pytest.raises(TypeError):
        semantics_utils.get_labels("/World/A")


def test_label_arguments(capsys: Any, context: Any) -> None:
    """Test that labels accept a string or a list of strings, and taxonomies a string or None.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    context.define_prim("/World/A", "Cube")
    semantics_utils.add_labels(context, "/World/A", labels="label_0")
    semantics_utils.add_labels(context, "/World/A", labels=["label_1", "label_2"], taxonomy="test")
    labels = semantics_utils.get_labels(context, "/World", include_descendants=True)
    assert labels == {"class": ["label_0"], "test": ["label_1", "label_2"]}

    semantics_utils.remove_labels(context, "/World/A", labels=["label_1"], taxonomy="test")
    semantics_utils.remove_labels(context, "/World/A", labels="label_0", taxonomy=None)
    assert semantics_utils.get_labels(context, "/World/A") == {"class": [], "test": ["label_2"]}

    semantics_utils.remove_all_labels(context, "/World", remove_taxonomies=True, include_descendants=True)
    assert semantics_utils.get_labels(context, "/World/A") == {}

    with pytest.raises(TypeError):
        semantics_utils.add_labels(context, "/World/A", labels=0)
    with pytest.raises(TypeError):
        semantics_utils.add_labels(context, "/World/A", labels=["label", 0])


def test_keyword_only_arguments(capsys: Any, context: Any) -> None:
    """Test that the options after the path are keyword-only.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    context.define_prim("/World/A", "Cube")
    with pytest.raises(TypeError):
        semantics_utils.add_labels(context, "/World/A", "label")
    with pytest.raises(TypeError):
        semantics_utils.get_labels(context, "/World/A", True)
    with pytest.raises(TypeError):
        semantics_utils.remove_labels(context, "/World/A", "label")
    with pytest.raises(TypeError):
        semantics_utils.remove_all_labels(context, "/World/A", True)


def test_status_errors(capsys: Any, context: Any) -> None:
    """Test that failed context operations raise StatusError.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    with pytest.raises(StatusError):
        semantics_utils.add_labels(context, "/World/Missing", labels="label")
    with pytest.raises(StatusError):
        semantics_utils.get_labels(context, "/World/Missing")
