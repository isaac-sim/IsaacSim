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

isaacsim_add_module(
    NAME isaacsim.client.prims
    EXPORT_HEADER isaacsim/client/prims/Export.h
    EXPORT_MACRO ISAACSIM_CLIENT_PRIMS_API
    PUBLIC_DEPENDENCIES
        isaacsim::client-stage
        isaacsim::common-array
        isaacsim::common-interfaces
    PRIVATE_DEPENDENCIES
        isaacsim::client-utils
        isaacsim::common-ovstage
        isaacsim::common-logging
        isaacsim::common-string
    PUBLIC_CPP_HEADERS
        isaacsim/client/prims/sensors/physics/PhysicsSensor.hpp
        isaacsim/client/prims/sensors/physics/Sensors.hpp
        isaacsim/client/prims/sensors/Sensor.hpp
        isaacsim/client/prims/sensors/rendered/RenderedSensor.hpp
        isaacsim/client/prims/sensors/rendered/Sensors.hpp
        isaacsim/client/prims/sensors/rendered/StructuredLightSensor.hpp
        isaacsim/client/prims/Camera.hpp
        isaacsim/client/prims/Prim.hpp
        isaacsim/client/prims/render/RenderProduct.hpp
        isaacsim/client/prims/render/RenderVar.hpp
        isaacsim/client/prims/Xform.hpp
        isaacsim/client/prims/composites/GroundPlane.hpp
        isaacsim/client/prims/lights/CylinderLight.hpp
        isaacsim/client/prims/lights/DiskLight.hpp
        isaacsim/client/prims/lights/DistantLight.hpp
        isaacsim/client/prims/lights/DomeLight.hpp
        isaacsim/client/prims/lights/Light.hpp
        isaacsim/client/prims/lights/RectLight.hpp
        isaacsim/client/prims/lights/SphereLight.hpp
        isaacsim/client/prims/materials/non_visual_materials/NonVisualMaterial.hpp
        isaacsim/client/prims/materials/physics_materials/DeformableMaterial.hpp
        isaacsim/client/prims/materials/physics_materials/PhysicsMaterial.hpp
        isaacsim/client/prims/materials/physics_materials/RigidBodyMaterial.hpp
        isaacsim/client/prims/materials/physics_materials/SurfaceDeformableMaterial.hpp
        isaacsim/client/prims/materials/physics_materials/VolumeDeformableMaterial.hpp
        isaacsim/client/prims/materials/visual_materials/OmniGlassMaterial.hpp
        isaacsim/client/prims/materials/visual_materials/OmniPbrMaterial.hpp
        isaacsim/client/prims/materials/visual_materials/PreviewSurfaceMaterial.hpp
        isaacsim/client/prims/materials/visual_materials/VisualMaterial.hpp
        isaacsim/client/prims/meshes/Mesh.hpp
        isaacsim/client/prims/meshes/PointBased.hpp
        isaacsim/client/prims/meshes/Points.hpp
        isaacsim/client/prims/meshes/TetMesh.hpp
        isaacsim/client/prims/physics/Articulation.hpp
        isaacsim/client/prims/physics/ColliderBody.hpp
        isaacsim/client/prims/physics/DeformableBody.hpp
        isaacsim/client/prims/physics/RigidBody.hpp
        isaacsim/client/prims/physics/RigidContact.hpp
        isaacsim/client/prims/physics/SurfaceDeformableBody.hpp
        isaacsim/client/prims/physics/VolumeDeformableBody.hpp
        isaacsim/client/prims/physics_scenes/NewtonMjcScene.hpp
        isaacsim/client/prims/physics_scenes/PhysicsScene.hpp
        isaacsim/client/prims/physics_scenes/PhysxScene.hpp
        isaacsim/client/prims/shapes/Capsule.hpp
        isaacsim/client/prims/shapes/Cone.hpp
        isaacsim/client/prims/shapes/Cube.hpp
        isaacsim/client/prims/shapes/Cylinder.hpp
        isaacsim/client/prims/shapes/Plane.hpp
        isaacsim/client/prims/shapes/Shape.hpp
        isaacsim/client/prims/shapes/Sphere.hpp
    SOURCES
        src/sensors/SensorAuthoring.hpp
        src/sensors/SensorAuthoring.cpp
        src/sensors/SensorOutputs.hpp
        src/sensors/SensorOutputs.cpp
        src/sensors/physics/PhysicsSensor.cpp
        src/sensors/physics/Sensors.cpp
        src/sensors/Sensor.cpp
        src/sensors/rendered/RenderedSensor.cpp
        src/sensors/rendered/Sensors.cpp
        src/sensors/rendered/StructuredLightSensor.cpp
        src/Camera.cpp
        src/Prim.cpp
        src/render/RenderProduct.cpp
        src/render/RenderVar.cpp
        src/details/Arguments.hpp
        src/Xform.cpp
        src/composites/GroundPlane.cpp
        src/lights/CylinderLight.cpp
        src/lights/DiskLight.cpp
        src/lights/DistantLight.cpp
        src/lights/DomeLight.cpp
        src/lights/Light.cpp
        src/lights/RectLight.cpp
        src/lights/SphereLight.cpp
        src/materials/MaterialUtils.hpp
        src/materials/non_visual_materials/NonVisualMaterial.cpp
        src/materials/physics_materials/DeformableMaterial.cpp
        src/materials/physics_materials/PhysicsMaterial.cpp
        src/materials/physics_materials/RigidBodyMaterial.cpp
        src/materials/physics_materials/SurfaceDeformableMaterial.cpp
        src/materials/physics_materials/VolumeDeformableMaterial.cpp
        src/materials/visual_materials/OmniGlassMaterial.cpp
        src/materials/visual_materials/OmniPbrMaterial.cpp
        src/materials/visual_materials/PreviewSurfaceMaterial.cpp
        src/materials/visual_materials/VisualMaterial.cpp
        src/meshes/Mesh.cpp
        src/meshes/MeshUtils.hpp
        src/meshes/PointBased.cpp
        src/meshes/Points.cpp
        src/meshes/TetMesh.cpp
        src/physics/details/EngineData.hpp
        src/physics/details/EngineData.cpp
        src/physics/Articulation.cpp
        src/physics/ColliderBody.cpp
        src/physics/DeformableBody.cpp
        src/physics/RigidBody.cpp
        src/physics/RigidContact.cpp
        src/physics/SurfaceDeformableBody.cpp
        src/physics/VolumeDeformableBody.cpp
        src/physics_scenes/details/SceneAttributes.hpp
        src/physics_scenes/NewtonMjcScene.cpp
        src/physics_scenes/PhysicsScene.cpp
        src/physics_scenes/PhysxScene.cpp
        src/shapes/Capsule.cpp
        src/shapes/Cone.cpp
        src/shapes/Cube.cpp
        src/shapes/Cylinder.cpp
        src/shapes/Plane.cpp
        src/shapes/Shape.cpp
        src/shapes/ShapeExtents.hpp
        src/shapes/Sphere.cpp
)

isaacsim_add_instrumentation(MODULE isaacsim.client.prims RUNTIME_OWNER isaacsim_common)

isaacsim_add_cpp_tests(
    MODULE isaacsim.client.prims
    REQUIRES_NO_BINDINGS
    RESOURCE_DIR resources/tests/isaacsim.client.prims
    SOURCES
        tests/cpp/Sensors.cpp
        tests/cpp/DeformableBody.cpp
        tests/cpp/Materials.cpp
        tests/cpp/PhysicsEngine.cpp
        tests/cpp/PhysicsSensors.cpp
        tests/cpp/Prim.cpp
        tests/cpp/Render.cpp
        tests/cpp/RigidBody.cpp
        tests/cpp/RigidContact.cpp
        tests/cpp/Xform.cpp
    DEPENDENCIES
        isaacsim::client-utils
        isaacsim::common-ovstage
        isaacsim::context-physics
        isaacsim::context-usd
        isaacsim::physics-manager
        isaacsim::physics-registration
)

isaacsim_add_nanobind(
    MODULE isaacsim.client.prims
    SOURCES
        bindings/python/BindingUtils.hpp
        bindings/python/Bindings.cpp
        bindings/python/Composites.cpp
        bindings/python/Lights.cpp
        bindings/python/Materials.cpp
        bindings/python/Meshes.cpp
        bindings/python/Physics.cpp
        bindings/python/PhysicsScenes.cpp
        bindings/python/PhysicsSensors.cpp
        bindings/python/Render.cpp
        bindings/python/Sensors.cpp
        bindings/python/Shapes.cpp
    STUB_PRELOADS
        isaacsim.common.exceptions
        isaacsim.common.interfaces
        isaacsim.client.stage
)

isaacsim_add_python_tests(
    MODULE isaacsim.client.prims
    REQUIRES_BINDINGS
    TEST_DEPENDENCIES
        generate-isaacsim-client-prims-python-stub
        stage-isaacsim-context-local-python
        stage-isaacsim-context-physics-python
        stage-isaacsim-context-usd-python
        stage-isaacsim-physics_engines-physx-python
        # The RenderProduct.set_publication docstring example imports these.
        stage-isaacsim-rendering-lite-gl-python
        stage-isaacsim-rendering-manager-python
    RESOURCE_DIR resources/tests/isaacsim.client.prims
)
