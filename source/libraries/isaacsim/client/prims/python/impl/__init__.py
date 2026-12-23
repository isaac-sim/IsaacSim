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

# Register the Stage type returned by Prim.get_stage before the bindings load. The bindings import the context base
# type and the StatusError translator themselves.
import isaacsim.client.stage  # noqa: F401

from ..bindings._bindings import Camera, Prim, Xform

# isort: split
# Importing the sub-packages binds them as attributes of the root package, so that `prims.<sub_package>` resolves
# without an explicit sub-package import.
from .. import composites, lights, materials, meshes, physics, physics_scenes, render, sensors, shapes

__all__ = [
    "Camera",
    "Prim",
    "Xform",
    "composites",
    "lights",
    "materials",
    "meshes",
    "physics",
    "physics_scenes",
    "render",
    "sensors",
    "shapes",
]
