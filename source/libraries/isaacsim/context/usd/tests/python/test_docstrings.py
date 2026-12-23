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

"""Run the docstring examples of isaacsim.context.usd and of the context bindings it shares, on each backend."""

from collections.abc import Iterator

import isaacsim.context.usd
import isaacsim_doctest
import pytest
from isaacsim.context.usd import Backend, make_usd_context


@pytest.fixture
def context(backend: Backend) -> Iterator[object]:
    """Open a context of the test's backend, the ``context`` that method examples assume."""
    context = make_usd_context(backend)
    context.create()
    yield context
    context.close()


# The context operations that every context class binds through isaacsim.common.interfaces run here, on the reference
# contexts, so their nanobind helpers are a source of this suite.
test_docstring_examples, test_every_docstring_example_is_collected, test_tables_name_docstring_groups = (
    isaacsim_doctest.library_tests(
        isaacsim.context.usd,
        fixtures=("context",),
        directories=("isaacsim/common/interfaces/include/isaacsim/common/interfaces/nanobind",),
        backends=(Backend.OPENUSD, Backend.OVSTAGE),
        is_openusd=lambda backend: backend == Backend.OPENUSD,
    )
)
