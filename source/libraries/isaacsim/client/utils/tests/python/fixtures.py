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

from collections.abc import Iterator

import pytest
from isaacsim.context.usd import Backend, UsdContext, make_usd_context


@pytest.fixture(scope="function")
def context() -> Iterator[UsdContext]:
    """Create and destroy a simulation context for a test.

    Yields:
        The test simulation context.
    """
    context = make_usd_context(Backend.OPENUSD)
    context.create()
    yield context
    context.close()
