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

.. _isaacsim-client-prims:
.. _isaacsim-client-prims-overview:

=======================
isaacsim.client.prims
=======================

Use ``isaacsim.client.prims`` to work with USD prims as Python or C++ objects.

.. _isaacsim-client-prims-stage-and-prims:

Stage and prims
---------------

Every wrapper takes a simulation context (``isaacsim.common.interfaces.IContext``) as
its first argument. One example is a ``UsdContext`` stage from :ref:`isaacsim.context.usd
<isaacsim-context-usd>`. The wrappers reject ``None``.

The wrappers expose the ``isaacsim.common.interfaces`` types. They read and write attributes
through the context. They cast the context to ``IPrim`` for prim and schema edits.
For stage metadata, references, and saving, they cast it to ``IStage``. Contexts without
the necessary capability raise ``StatusError`` with code ``NOT_SUPPORTED``.

A participant's view is such a context, but it carries stage input and output only and serves no
engine data, apart from some body fields. A wrapper that needs engine metadata, such as
``Articulation``, fails on it, and an engine attribute it writes, other than those body fields, is
stored as a stage value and never reaches the engine. Build the wrapper
over the process's own context instead, such as a ``LocalContext`` or a ``RemoteContext``; see
:ref:`isaacsim-simulation-view-data`.

For scene-level operations (define, move, and remove prims, add references, stage metadata, and
saving), use :py:class:`~isaacsim.client.stage.Stage` from :ref:`isaacsim.client.stage
<isaacsim-client-stage>`. ``Prim.get_stage()`` returns one over the wrapper's context.

:py:class:`~isaacsim.client.prims.Prim` wraps one or more USD prim paths in the context.

The constructors of the other wrappers only wrap existing prims. If a path does not exist or a prim
has an incorrect type, the constructor raises an exception.

To create prims, call the static ``define`` method instead. If any path already exists, the method
raises an exception. Otherwise, it defines the prims and applies the optional initialization
arguments. Then it returns a wrapper over the prims. Because most classes apply the arguments after
they define the prims, an invalid argument leaves the prims on the stage. ``Mesh.define`` and
``GroundPlane.define`` check their primitive names and axes before they define any prim, but a color they
reject still leaves the prims on the stage.
Sensor factories remove their new rigs if creation or validation fails. See :doc:`sensors`.

The wrappers' setters over a ``PhysicsContext`` or a ``LocalContext`` act on the running engine. A
stage edit of a physics attribute after attach waits for the next attach, and angles in engine
attributes, such as ``Articulation.set_dof_position_targets``, are in radians where the stage drive
attribute is in degrees; see :ref:`stage edits after attach <isaacsim-context-usd-writes-during-a-run>`.

Methods that take ``indices`` process only the selected prims. An empty selection (``indices=[]``) reads
empty values and writes nothing.

A method over a running simulation can wait for a publication in progress, or for a physics step
that waits for the calls already in progress, and it releases the Python interpreter lock while it
waits. It uses its array arguments in place, so do not change an array that you passed to a prim
method from another thread until the method returns.

.. literalinclude:: snippets/define_and_wrap.py
   :language: python
   :start-after: # [start-define]
   :end-before: # [end-define]

.. _isaacsim-client-prims-xform:

Xform
-----

:py:class:`~isaacsim.client.prims.Xform` extends it with transform read/write helpers. They compute poses and
scales from the transform matrices that every context serves (``omni:xform`` and
``omni:fabric:worldMatrix``), so they also work through a simulation's data.

.. _isaacsim-client-prims-camera:

Camera
------

:py:class:`~isaacsim.client.prims.Camera` wraps a ``UsdGeom.Camera`` prim and supplies helpers for
reading and writing intrinsic parameters.

.. _isaacsim-client-prims-render:

Render products and variables
-----------------------------

:py:class:`~isaacsim.client.prims.render.RenderProduct` and :py:class:`~isaacsim.client.prims.render.RenderVar`
create or wrap USD render products and output variables. They expose batched render settings, source
specifications, camera targets, and ordered variable targets. They author scene description. The
rendering APIs control renderer execution and output capture. See :ref:`isaacsim-client-prims-render-authoring`.

.. _isaacsim-client-prims-mesh:

Mesh
----

:py:class:`~isaacsim.client.prims.meshes.Mesh` wraps a ``UsdGeom.Mesh`` prim and exposes its points,
normals, and face, crease, corner and subdivision specifications. It can also generate the geometry
of a set of built-in primitives (cone, cube, cylinder, disk, plane, sphere and torus) when it
defines new prims.

:py:class:`~isaacsim.client.prims.meshes.Points` wraps a ``UsdGeom.Points`` point cloud and exposes
per-point widths and ids. :py:class:`~isaacsim.client.prims.meshes.TetMesh` wraps a
``UsdGeom.TetMesh`` volume mesh and derives its triangle surface faces from its tetrahedra. All
three classes share points, normals, display colors and extents through
:py:class:`~isaacsim.client.prims.meshes.PointBased`.

.. _isaacsim-client-prims-shapes:

Shapes
------

Concrete geometry classes (:py:class:`~isaacsim.client.prims.shapes.Capsule`,
:py:class:`~isaacsim.client.prims.shapes.Cone`, :py:class:`~isaacsim.client.prims.shapes.Cube`,
:py:class:`~isaacsim.client.prims.shapes.Cylinder`, :py:class:`~isaacsim.client.prims.shapes.Plane`, and
:py:class:`~isaacsim.client.prims.shapes.Sphere`) inherit from the abstract
:py:class:`~isaacsim.client.prims.shapes.Shape` base. They author the schema attributes of each
``UsdGeom`` shape (such as radius, size and axis), and their geometry setters write the extents
(see below).

.. _isaacsim-client-prims-geometry-setters:

The geometry setters of shapes and point-based prims derive the extent (the surface faces for a
``TetMesh``'s tetrahedra) from the requested values, and use the other dimensions as read: during a
run, a dimension written earlier in the same step is not seen yet. They submit the edit and its
derived value together in one batch. Where the context cannot take them together, they write the
edit, then the derived value.

During a run, a second dependent setter on one prim before a step is refused whole with
``WRITE_CONFLICT``. Exception: called from inside the caller's own participant activation, or
through a ``UsdContext`` attached to a running stage, its edit can be stored while its bounds are
refused. The ``WRITE_CONFLICT`` refusal holds only when both setters land in the same step: while
another thread steps the simulation, a step can complete between them, and the second setter's
bounds then use the other dimensions from before the first setter. Pause, or, to change several
dimensions of a prim in one step, write them together with the extent or faces through a view's
write. During a run, host code takes one value per selected prim; a single value for several prims
is refused.

A remote client sends the edit and its bounds as one request, within the host's request-size limit;
split larger selections. The bounds follow the requested values; a stronger layer opinion on, or a
non-schema stored type of, the edited attribute is not supported.

.. _isaacsim-client-prims-lights:

Lights
------

Light classes (:py:class:`~isaacsim.client.prims.lights.CylinderLight`,
:py:class:`~isaacsim.client.prims.lights.DiskLight`, :py:class:`~isaacsim.client.prims.lights.DistantLight`,
:py:class:`~isaacsim.client.prims.lights.DomeLight`, :py:class:`~isaacsim.client.prims.lights.RectLight`, and
:py:class:`~isaacsim.client.prims.lights.SphereLight`) inherit from
:py:class:`~isaacsim.client.prims.lights.Light` and wrap the corresponding UsdLux light prims. Their
``define`` methods also take the ``intensities`` and ``colors`` that every light has, and colors are given
as RGB values or color tokens, as display colors are.

.. _isaacsim-client-prims-composites:

Composites
----------

:py:class:`~isaacsim.client.prims.composites.GroundPlane` wraps a composite prim with a ``Plane`` (collision)
and a ``Mesh`` (rendering). It exposes collision offsets, torsional patch radii, and enable/disable
controls.

.. _isaacsim-client-prims-physics-overview:

Physics prims
-------------

The ``isaacsim.client.prims.physics`` sub-package wraps physics-aware prims:
:py:class:`~isaacsim.client.prims.physics.Articulation`,
:py:class:`~isaacsim.client.prims.physics.ColliderBody`, and
:py:class:`~isaacsim.client.prims.physics.RigidBody`. Over a physics simulation data context, they
read and write the simulated state. See :doc:`physics`.

.. _isaacsim-client-prims-materials-overview:

Materials
---------

The ``isaacsim.client.prims.materials`` sub-package wraps USD Material prims: physics materials
(:py:class:`~isaacsim.client.prims.materials.physics_materials.RigidBodyMaterial`,
:py:class:`~isaacsim.client.prims.materials.physics_materials.SurfaceDeformableMaterial`, and
:py:class:`~isaacsim.client.prims.materials.physics_materials.VolumeDeformableMaterial`), visual materials
(:py:class:`~isaacsim.client.prims.materials.visual_materials.PreviewSurfaceMaterial`,
:py:class:`~isaacsim.client.prims.materials.visual_materials.OmniPbrMaterial`, and
:py:class:`~isaacsim.client.prims.materials.visual_materials.OmniGlassMaterial`), and SimReady non-visual materials
(:py:class:`~isaacsim.client.prims.materials.non_visual_materials.NonVisualMaterial`). See :doc:`materials`.

.. toctree::
    :maxdepth: 2

    physics
    materials
    sensors
    api_cpp
    api_python
