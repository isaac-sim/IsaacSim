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

.. _isaacsim-client-prims-materials:

=========
Materials
=========

``isaacsim.client.prims.materials`` supplies batched wrappers over USD Material prims. These
wrappers extend the :py:class:`~isaacsim.client.prims.Prim` base class. Like the other
``isaacsim.client.prims`` wrappers, they resolve prims from a simulation data context. A
``UsdContext`` stage from :ref:`isaacsim.context.usd <isaacsim-context-usd>` is an example. The
wrappers access the context only through the ``isaacsim.common.interfaces`` types. They reject
``None``. If a context operation fails, they raise ``StatusError``.

The constructors of the material classes only wrap existing prims, without modifying them. To create
materials, call the static ``define`` method instead. It defines the material prims (and their
shaders, for visual materials) and returns a wrapper.

.. _isaacsim-client-prims-materials-physics:

Physics materials
=================

:py:class:`~isaacsim.client.prims.materials.physics_materials.RigidBodyMaterial` exposes the rigid-body material
properties: friction, restitution and density (``PhysicsMaterialAPI``), and combine modes and
compliant contacts (``PhysxMaterialAPI``). Each method applies the API schema that holds its
properties, so you can wrap and configure a plain USD Material.

:py:class:`~isaacsim.client.prims.materials.physics_materials.SurfaceDeformableMaterial` and
:py:class:`~isaacsim.client.prims.materials.physics_materials.VolumeDeformableMaterial` expose the deformable-body
material properties: friction, Young's modulus, Poisson's ratio and density, plus the surface
thickness and stiffnesses for surface deformable materials. Their ``define`` method initializes the
properties that are not given to the physics defaults.

.. literalinclude:: snippets/materials.py
   :language: python
   :start-after: # [start-physics]
   :end-before: # [end-physics]

.. _isaacsim-client-prims-materials-visual:

Visual materials
================

:py:class:`~isaacsim.client.prims.materials.visual_materials.PreviewSurfaceMaterial`,
:py:class:`~isaacsim.client.prims.materials.visual_materials.OmniPbrMaterial` and
:py:class:`~isaacsim.client.prims.materials.visual_materials.OmniGlassMaterial` wrap USD Materials driven by a USD
Preview Surface, OmniPBR or OmniGlass surface shader. The class documentation lists the shader
inputs for each material type. You can set and read these inputs by name:

.. literalinclude:: snippets/materials.py
   :language: python
   :start-after: # [start-visual]
   :end-before: # [end-visual]

When you define visual materials, the shader outputs connect to the material outputs. This
requires a context that supports attribute connections.

.. _isaacsim-client-prims-materials-non-visual:

Non-visual materials
====================

:py:class:`~isaacsim.client.prims.materials.non_visual_materials.NonVisualMaterial` authors the SimReady non-visual
(sensor) material semantics: a base material, a coating and a set of attributes. You can author the
semantics on a new material or an existing visual material. ``are_of_type`` identifies the USD
Materials with an authored base, which the specification requires. You can encode the semantics
into (or decode them from) 16-bit material IDs:

.. literalinclude:: snippets/materials.py
   :language: python
   :start-after: # [start-non-visual]
   :end-before: # [end-non-visual]
