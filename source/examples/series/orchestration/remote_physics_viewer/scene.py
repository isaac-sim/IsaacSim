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

"""What both processes share: the simulation's identifier, its rate, and the scene each one authors."""

from __future__ import annotations

from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.lights import DistantLight
from isaacsim.client.prims.physics import ColliderBody, RigidBody
from isaacsim.client.prims.physics_scenes import PhysxScene
from isaacsim.client.prims.shapes import Cube
from isaacsim.client.stage import Stage
from isaacsim.common.interfaces import IStage
from isaacsim.simulation import RationalRate

SIMULATION_ID = "falling-cube"
RATE = RationalRate(60)


def author_scene(context: IStage) -> None:
    """Author the simulated scene, the same in both processes so prim paths and initial values agree.

    Args:
        context: Simulation context in its authoring phase.
    """
    Stage(context).define_prim("/World")
    GroundPlane.define(context, "/World/Ground", sizes=10.0)
    Cube.define(context, "/World/Cube", sizes=1.0).set_local_poses(translations=[0.0, 0.0, 2.0])
    scene = PhysxScene.define(context, "/World/PhysicsScene")
    scene.set_enabled_gpu_dynamics(False)
    scene.set_broadphase_types("MBP")
    ColliderBody.apply(context, "/World/Cube")
    RigidBody.apply(context, "/World/Cube")
    light = DistantLight.define(context, "/World/KeyLight")
    light.set_intensities([[3000.0]])
    light.set_colors([[1.0, 0.92, 0.78]])
