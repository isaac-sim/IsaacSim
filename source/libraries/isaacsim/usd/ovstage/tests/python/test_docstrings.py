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

"""Run the docstring examples of isaacsim.usd.ovstage."""

import pytest

# The package's lazy exports, which the docstring groups include, come from the bindings, which a build without
# nanobind bindings does not have.
pytest.importorskip("isaacsim.usd.ovstage.bindings._bindings")

import isaacsim.usd.ovstage  # noqa: E402
import isaacsim_doctest  # noqa: E402

test_docstring_examples, test_every_docstring_example_is_collected, test_tables_name_docstring_groups = (
    isaacsim_doctest.library_tests(isaacsim.usd.ovstage)
)
