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

"""Exercise shared tensor-view mixins against the OvPhysX backend."""

from __future__ import annotations

import pytest
from common.tensor_registry_tests import TensorRegistryBasicsMixin
from isaacsim.physics.manager import PhysicsManager


@pytest.mark.usefixtures("physx_backend")
class TestOvPhysxTensorRegistryBasics(TensorRegistryBasicsMixin):
    """Run the shared tensor-registry contract against OvPhysX and Warp."""

    backend = "physx"
    frontend = "warp"
    unsupported_entity_types = ()

    def test_shutdown_unregisters_entity_type_resolver(self) -> None:
        """Verify that the engine removes its entity-type resolver on shutdown and restores it on activation."""
        import isaacsim.physics_engines.physx as physx

        physx.shutdown()
        try:
            with pytest.raises(IndexError):
                PhysicsManager.get_instance().resolve_entity_types(simulation_name=self.backend, paths=["/World/X"])
        finally:
            physx.activate()
        assert (
            PhysicsManager.get_instance().resolve_entity_types(simulation_name=self.backend, paths=["/World/X"]) == []
        )
