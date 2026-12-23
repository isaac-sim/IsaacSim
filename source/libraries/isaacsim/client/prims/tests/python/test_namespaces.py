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

"""Test that the Python package layout mirrors the C++ namespaces."""

import importlib
import subprocess
import sys
import types

import isaacsim.client.prims as prims_module
import pytest

"""
Test cases.
"""

NAMESPACES = {
    "isaacsim.client.prims": ["Camera", "Prim", "Xform"],
    "isaacsim.client.prims.composites": ["GroundPlane"],
    "isaacsim.client.prims.lights": [
        "CylinderLight",
        "DiskLight",
        "DistantLight",
        "DomeLight",
        "Light",
        "RectLight",
        "SphereLight",
    ],
    "isaacsim.client.prims.materials.non_visual_materials": ["NonVisualMaterial"],
    "isaacsim.client.prims.materials.physics_materials": [
        "DeformableMaterial",
        "PhysicsMaterial",
        "RigidBodyMaterial",
        "SurfaceDeformableMaterial",
        "VolumeDeformableMaterial",
    ],
    "isaacsim.client.prims.materials.visual_materials": [
        "OmniGlassMaterial",
        "OmniPbrMaterial",
        "PreviewSurfaceMaterial",
        "VisualMaterial",
    ],
    "isaacsim.client.prims.meshes": ["Mesh", "PointBased", "Points", "TetMesh"],
    "isaacsim.client.prims.physics": [
        "Articulation",
        "ColliderBody",
        "DeformableBody",
        "RawContactData",
        "RigidBody",
        "RigidContact",
        "SurfaceDeformableBody",
        "VolumeDeformableBody",
    ],
    "isaacsim.client.prims.physics_scenes": ["NewtonMjcScene", "PhysicsScene", "PhysxGpuConfiguration", "PhysxScene"],
    "isaacsim.client.prims.render": ["RenderProduct", "RenderVar"],
    "isaacsim.client.prims.sensors": ["Sensor"],
    "isaacsim.client.prims.sensors.physics": [
        "ContactSensor",
        "ImuSensor",
        "JointStateSensor",
        "PhysicsSensor",
        "RaycastSensor",
    ],
    "isaacsim.client.prims.sensors.rendered": [
        "AcousticSensor",
        "CameraSensor",
        "DepthCameraSensor",
        "LidarSensor",
        "RadarSensor",
        "RenderedSensor",
        "StructuredLightSensor",
    ],
    "isaacsim.client.prims.shapes": ["Capsule", "Cone", "Cube", "Cylinder", "Plane", "Shape", "Sphere"],
}

SUB_PACKAGES = {
    "isaacsim.client.prims": [
        "composites",
        "lights",
        "materials",
        "meshes",
        "physics",
        "physics_scenes",
        "render",
        "sensors",
        "shapes",
    ],
    "isaacsim.client.prims.materials": ["non_visual_materials", "physics_materials", "visual_materials"],
    "isaacsim.client.prims.sensors": ["physics", "rendered"],
}


@pytest.mark.parametrize("module_name", sorted(NAMESPACES))
def test_namespace_exports(module_name: str) -> None:
    """Test that each package exports exactly the classes of its C++ namespace and its sub-packages.

    Args:
        module_name: Python package that mirrors a C++ namespace.
    """
    module = importlib.import_module(module_name)
    sub_packages = SUB_PACKAGES.get(module_name, [])
    assert sorted(module.__all__) == sorted(NAMESPACES[module_name] + sub_packages)
    for name in NAMESPACES[module_name]:
        assert isinstance(getattr(module, name), type)


@pytest.mark.parametrize("module_name", sorted(SUB_PACKAGES))
def test_sub_packages_are_attributes_of_parent(module_name: str) -> None:
    """Test that each package exposes its sub-packages as attributes without an explicit sub-package import.

    Args:
        module_name: Python package whose sub-packages are checked.
    """
    module = importlib.import_module(module_name)
    for name in SUB_PACKAGES[module_name]:
        assert name in module.__all__
        sub_package = getattr(module, name)
        assert isinstance(sub_package, types.ModuleType)
        assert sub_package.__name__ == f"{module_name}.{name}"
        assert hasattr(sub_package, "__path__")


def test_attribute_access_reaches_nested_classes() -> None:
    """Test that nested classes resolve through attribute access after importing only the root or a sub-package.

    Each import style runs in a fresh interpreter so that sub-packages imported by other tests cannot mask a missing
    eager import.
    """
    scripts = (
        "import isaacsim.client.prims as prims\n"
        "assert prims.sensors.rendered.CameraSensor.__name__ == 'CameraSensor'\n"
        "assert prims.sensors.physics.ContactSensor.__name__ == 'ContactSensor'\n"
        "assert prims.materials.visual_materials.OmniPbrMaterial.__name__ == 'OmniPbrMaterial'\n",
        "from isaacsim.client.prims import *\n"
        "assert sensors.rendered.CameraSensor.__name__ == 'CameraSensor'\n"
        "assert physics.RigidBody.__name__ == 'RigidBody'\n",
        "from isaacsim.client.prims import sensors\n"
        "assert sensors.rendered.CameraSensor.__name__ == 'CameraSensor'\n"
        "assert sensors.physics.ContactSensor.__name__ == 'ContactSensor'\n",
    )
    for script in scripts:
        subprocess.run([sys.executable, "-c", script], check=True, timeout=60)


def test_sub_namespace_classes_are_not_exported_from_parent() -> None:
    """Test that sub-namespace classes are only reachable through their sub-package."""
    materials = importlib.import_module("isaacsim.client.prims.materials")
    for module_name, names in NAMESPACES.items():
        if module_name == "isaacsim.client.prims":
            continue
        for name in names:
            assert not hasattr(prims_module, name)
            assert not hasattr(materials, name)
