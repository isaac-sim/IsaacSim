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

"""Keep backend-native tensor signatures out of the manager entity-view API."""

from __future__ import annotations

import isaacsim.physics.manager as t
import isaacsim.physics.registration as registration
import pytest
from common.tensor_registry_tests import assert_current_getter_surface


@pytest.mark.usefixtures("physx_backend")
def test_physx_getters_use_registered_operations(initialized_physics_stage: None) -> None:
    """Actual OvPhysX views expose registered reads without the removed getter aliases.

    Args:
        initialized_physics_stage: Fixture keeping the populated physics stage alive.

    """
    view = t.create_entity("physx", "rigid-body", ["/World/*"])
    assert view is not None
    assert view.count > 0
    assert view.has_implementation("masses", registration.ImplementationKind.Get)
    assert_current_getter_surface(view)
