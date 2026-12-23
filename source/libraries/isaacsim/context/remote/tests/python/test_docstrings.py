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

"""Run the docstring examples of isaacsim.context.remote."""

import isaacsim.context.remote
import isaacsim_doctest

# The prim operation examples that every context binds come from the nanobind helpers of isaacsim.common.interfaces
# and run in the isaacsim.context.usd suite.
_SHARED = "The prim operation example that every context binds defines prims, which a joined context refuses once the host's run starts, as it has in the class example."

test_docstring_examples, test_every_docstring_example_is_collected, test_tables_name_docstring_groups = (
    isaacsim_doctest.library_tests(
        isaacsim.context.remote,
        directories=("isaacsim/common/interfaces/include/isaacsim/common/interfaces/nanobind",),
        excluded={
            f"isaacsim.context.remote.RemoteContext.{name}": _SHARED
            for name in ("get_prim_relationship_targets", "set_prim_relationship_targets", "get_prim_property_metadata")
        },
    )
)
