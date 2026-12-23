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

"""Run the docstring examples of isaacsim.context.local and of the context bindings it shares, on each backend."""

from collections.abc import Iterator

import isaacsim.context.local
import isaacsim_doctest
import pytest
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context


@pytest.fixture
def context(backend: Backend) -> Iterator[object]:
    """Open a local context over a stage of the test's backend, the ``context`` that method examples assume."""
    owner = make_usd_context(backend)
    owner.create()
    context = make_local_context(owner.stage_id, backend)
    yield context
    context.close()
    owner.close()


# The local context binds the context operations of isaacsim.common.interfaces, so their nanobind helpers are a source
# of this suite.
test_docstring_examples, test_every_docstring_example_is_collected, test_tables_name_docstring_groups = (
    isaacsim_doctest.library_tests(
        isaacsim.context.local,
        fixtures=("context",),
        directories=("isaacsim/common/interfaces/include/isaacsim/common/interfaces/nanobind",),
        backends=(Backend.OPENUSD, Backend.OVSTAGE),
        is_openusd=lambda backend: backend == Backend.OPENUSD,
    )
)
