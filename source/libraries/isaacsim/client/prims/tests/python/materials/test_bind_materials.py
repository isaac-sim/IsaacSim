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

"""Test binding material wrappers to prims."""

from typing import Any

from isaacsim.client.prims import Xform
from isaacsim.client.prims.materials.non_visual_materials import NonVisualMaterial
from isaacsim.client.prims.materials.physics_materials import RigidBodyMaterial
from isaacsim.client.prims.materials.visual_materials import OmniPbrMaterial

from ..fixtures import context  # noqa: F401 - imported so pytest can discover the fixture


def test_bind_materials(capsys: Any, context: Any) -> None:
    """Test that visual, non-visual and physics material wrappers bind to prims by purpose.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    prims = Xform.define(context, ["/World/A", "/World/B"])
    visual = OmniPbrMaterial.define(context, "/World/Looks/Visual")
    non_visual = NonVisualMaterial.define(context, ["/World/Looks/NonVisualA", "/World/Looks/NonVisualB"])
    physics = RigidBodyMaterial.define(context, "/World/Looks/Physics")
    # visual and non-visual materials share the all-purpose binding
    prims.bind_materials(visual)
    assert prims.get_bound_materials() == ["/World/Looks/Visual"] * 2
    prims.bind_materials(non_visual)
    assert prims.get_bound_materials() == non_visual.paths
    # physics materials are bound independently
    prims.bind_materials(physics, purpose="physics")
    assert prims.get_bound_materials(purpose="physics") == ["/World/Looks/Physics"] * 2
    assert prims.get_bound_materials() == non_visual.paths
