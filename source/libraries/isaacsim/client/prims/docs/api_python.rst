..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

   Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

   http://www.apache.org/licenses/LICENSE-2.0

   Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.

.. _isaacsim-client-prims-api-python:

==============================
Python guide and API reference
==============================

.. currentmodule:: isaacsim.client.prims

.. _isaacsim-client-prims-python-summary:

Summary
=======

.. rubric:: prim
.. autosummary::
    :nosignatures:

    Prim

.. rubric:: xform
.. autosummary::
    :nosignatures:

    Xform

.. rubric:: camera
.. autosummary::
    :nosignatures:

    Camera

.. rubric:: render
.. autosummary::
    :nosignatures:

    render.RenderProduct
    render.RenderVar

.. rubric:: meshes
.. autosummary::
    :nosignatures:

    meshes.Mesh
    meshes.PointBased
    meshes.Points
    meshes.TetMesh

.. rubric:: shapes
.. autosummary::
    :nosignatures:

    shapes.Capsule
    shapes.Cone
    shapes.Cube
    shapes.Cylinder
    shapes.Plane
    shapes.Shape
    shapes.Sphere

.. rubric:: lights
.. autosummary::
    :nosignatures:

    lights.CylinderLight
    lights.DiskLight
    lights.DistantLight
    lights.DomeLight
    lights.Light
    lights.RectLight
    lights.SphereLight

.. rubric:: composites
.. autosummary::
    :nosignatures:

    composites.GroundPlane

.. rubric:: physics scenes
.. autosummary::
    :nosignatures:

    physics_scenes.NewtonMjcScene
    physics_scenes.PhysicsScene
    physics_scenes.PhysxGpuConfiguration
    physics_scenes.PhysxScene

.. rubric:: physics
.. autosummary::
    :nosignatures:

    physics.Articulation
    physics.ColliderBody
    physics.DeformableBody
    physics.RawContactData
    physics.RigidBody
    physics.RigidContact
    physics.SurfaceDeformableBody
    physics.VolumeDeformableBody

.. rubric:: materials
.. autosummary::
    :nosignatures:

    materials.physics_materials.PhysicsMaterial
    materials.physics_materials.RigidBodyMaterial
    materials.physics_materials.DeformableMaterial
    materials.physics_materials.SurfaceDeformableMaterial
    materials.physics_materials.VolumeDeformableMaterial
    materials.visual_materials.VisualMaterial
    materials.visual_materials.PreviewSurfaceMaterial
    materials.visual_materials.OmniPbrMaterial
    materials.visual_materials.OmniGlassMaterial
    materials.non_visual_materials.NonVisualMaterial

Render authoring
================

See :ref:`isaacsim-client-prims-render-authoring`.

.. _isaacsim-client-prims-python-backend:

Implementations
===============

Prim
^^^^

.. autoclass:: isaacsim.client.prims.Prim
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

Xform
^^^^^^^^^

.. autoclass:: isaacsim.client.prims.Xform
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

Camera
^^^^^^

.. autoclass:: isaacsim.client.prims.Camera
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

Render products and variables
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

.. autoclass:: isaacsim.client.prims.render.RenderProduct
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.render.RenderVar
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

Meshes
^^^^^^

.. autoclass:: isaacsim.client.prims.meshes.PointBased
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.meshes.Mesh
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.meshes.Points
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.meshes.TetMesh
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

Shapes
^^^^^^

.. autoclass:: isaacsim.client.prims.shapes.Capsule
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.shapes.Cone
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.shapes.Cube
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.shapes.Cylinder
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.shapes.Plane
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.shapes.Shape
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.shapes.Sphere
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

Lights
^^^^^^

.. autoclass:: isaacsim.client.prims.lights.CylinderLight
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.lights.DiskLight
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.lights.DistantLight
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.lights.DomeLight
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.lights.Light
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.lights.RectLight
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.lights.SphereLight
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

Composites
^^^^^^^^^^

.. autoclass:: isaacsim.client.prims.composites.GroundPlane
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

Physics scenes
^^^^^^^^^^^^^^

.. autoclass:: isaacsim.client.prims.physics_scenes.PhysicsScene
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.physics_scenes.PhysxScene
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.physics_scenes.PhysxGpuConfiguration
    :members:
    :undoc-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.physics_scenes.NewtonMjcScene
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

Physics prims
=============

.. autoclass:: isaacsim.client.prims.physics.Articulation
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.physics.ColliderBody
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.physics.RigidBody
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.physics.RigidContact
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.physics.RawContactData
    :members: is_saturated
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.physics.DeformableBody
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.physics.SurfaceDeformableBody
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.physics.VolumeDeformableBody
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

Materials
=========

.. autoclass:: isaacsim.client.prims.materials.physics_materials.PhysicsMaterial
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.materials.physics_materials.RigidBodyMaterial
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.materials.physics_materials.DeformableMaterial
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.materials.physics_materials.SurfaceDeformableMaterial
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.materials.physics_materials.VolumeDeformableMaterial
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.materials.visual_materials.VisualMaterial
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.materials.visual_materials.PreviewSurfaceMaterial
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.materials.visual_materials.OmniPbrMaterial
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.materials.visual_materials.OmniGlassMaterial
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

.. autoclass:: isaacsim.client.prims.materials.non_visual_materials.NonVisualMaterial
    :members:
    :undoc-members:
    :inherited-members:
    :show-inheritance:

Sensor prims
============

.. autoclass:: isaacsim.client.prims.sensors.Sensor
   :members:
   :show-inheritance:

.. automodule:: isaacsim.client.prims.sensors.rendered
   :members:
   :undoc-members:

.. automodule:: isaacsim.client.prims.sensors.physics
   :members:
   :undoc-members:
   :exclude-members: define

.. automethod:: isaacsim.client.prims.sensors.physics.ContactSensor.define

.. automethod:: isaacsim.client.prims.sensors.physics.ImuSensor.define

.. automethod:: isaacsim.client.prims.sensors.physics.JointStateSensor.define

.. automethod:: isaacsim.client.prims.sensors.physics.RaycastSensor.define
