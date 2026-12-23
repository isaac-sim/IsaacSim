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

.. _isaacsim-context-usd-api-python:

==============================
Python guide and API reference
==============================

The Python API exposes the ``UsdContext`` class, its ``Backend`` selector and the
``make_usd_context`` factory. It re-exports ``StatusError`` and ``StatusCode``: every failed
operation raises ``StatusError``, whose ``code`` classifies the failure. ``UsdContext`` derives from
``isaacsim.common.interfaces.IStage``, so you pass a created stage as the ``context``
argument of the ``isaacsim.client`` wrappers and functions.

.. _isaacsim-context-usd-python-summary:

Summary
=======

* ``make_usd_context``
* ``make_scene_root_layer``
* ``UsdContext``
* ``Backend``
* ``StatusError``
* ``StatusCode``

.. _isaacsim-context-usd-python-usage:

Usage
=====

Prim selections accept one path string or a list of path strings. Numeric attribute reads return
``warp.array`` values whose first dimension indexes the prims. Numeric attributes accept array-like
values, or a scalar for a single prim. String attributes use a string or a list of strings.
String-array attributes use a list of string lists.

Run the following example in a scratch directory with a writable copy of a USD file named
``scene.usda``. It opens and saves that file. For a minimal scene, create ``scene.usda`` with
the following contents:

.. code-block:: text

   #usda 1.0

   def Xform "World"
   {
   }

.. literalinclude:: snippets/usd_context.py
   :language: python
   :start-after: # [start-author]
   :end-before: # [end-author]

Use ``create_from_string()`` to create the stage from USD text. Use ``export_to_string()`` to
serialize it. Call ``close()`` to close the stage. The stage also closes when you release the
object. After it closes, you can create the stage again.

The ``attach()`` method uses a stage that is already open in the backend and does not take
ownership.

The ``stage_id`` and ``stage_pointer`` properties return the backend stage identifier and native
stage address for direct backend calls and native integrations. The object keeps ownership.

Numeric writes to a non-array scalar or vector attribute broadcast one value to every path. The
broadcast uses the attribute's declared type. Writes also broadcast a single string or a one-element
string list to every path. Writes do not broadcast array attributes. A read of a missing prim or
value raises ``INVALID_ARGUMENT`` whose ``details`` hold ``absent`` and the first such ``path``.
A read of an array attribute whose arrays differ in length across the paths, such as the ``points``
of meshes with different vertex counts, raises ``INVALID_ARGUMENT`` whose ``details`` hold
``incompatible_rows`` and the ``attribute`` on either backend; read such paths one at a time. On
OVStage, a read over paths that store the attribute in different element types or shapes, such as
``float3`` beside ``double3``, raises ``INVALID_ARGUMENT`` whose ``details`` hold the ``attribute``
too; roles of one layout, such as ``point3f[]`` beside ``float3[]``, read together. On OVStage, a
read that selects prims storing the attribute together with prims that show an unauthored schema
fallback of another type can return the fallback's bytes read as the stored type, or read that prim
as if it had no value. Read such prims separately.
``is_a()`` and ``has_api()`` return one flag per path for a schema type or an applied API schema.

The context computes generated attributes from the stage. ``usd-prim-type``, ``usd-parent``,
``usd-children`` and ``usd-schemas`` are read-only and also readable on the pseudo-root ``/``.
``xform:local:translation``, ``xform:local:orientation``, ``xform:local:scale``,
``xform:world:position`` and ``xform:world:orientation`` read and write transforms of Xformable
prims, with quaternions in xyzw order. A write of any value to ``xform:op-order:reset`` resets the
transform operation order; it does not preserve the pose, because values of removed rotation and matrix
operations are discarded. The reset requires the OpenUSD backend; on OVStage the write fails. On the
OpenUSD backend, ``omni:xform`` (read and write), ``omni:fabric:worldMatrix`` and
``omni:resetXformStack`` (read-only) are generated from the transform operations as the matrices and
flags that OVStage stores, so clients read and write transforms the same way on either backend. See the
:doc:`C++ guide <cpp_api/index>` for the
complete table. The next code block continues the example and uses ``isaacsim-client`` for
``Xform``. Install the matching wheel before running it.

.. literalinclude:: snippets/usd_context.py
   :language: python
   :start-after: # [start-generated]
   :end-before: # [end-generated]

The OVStage backend stores numeric values as given and does not convert them to the attribute
type. Pass arrays whose dtype and shape match the attribute.

.. _isaacsim-context-usd-python-scene-root:

Scenes as sublayers
===================

USD reads stage metadata, such as the up axis, the units, the default prim, and the timeline, from
the root layer of a stage only. It does not compose the metadata of sublayers. A root layer that
sublayers a scene, to add prims over it, therefore reads as Y-up in centimeters, whatever the scene
authors. ``make_scene_root_layer(scene)`` returns a new anonymous ``Sdf.Layer`` that sublayers the
scene and copies the scene's own root-layer metadata onto itself. Add prims to the layer, then
export it or create a context from it:

.. literalinclude:: snippets/scene_root_layer.py
   :language: python
   :start-after: # [start-scene-root]
   :end-before: # [end-scene-root]

The layer copies the metadata as the scene authors it, so a scene that is not Z-up in meters and
kilograms gives a stage that the :ref:`simulation stage convention <isaacsim-libraries-conventions-stages>`
refuses. A local scene, as a path or a ``file://`` URL, is read with OpenUSD: every root-layer field
except its sublayers is copied, and a field that it does not author stays unauthored. A scene at
another URL, such as ``https://`` or ``omniverse://``, is read through OVStage's native resolver, on
a private OVStage stage that holds only its metadata. That read does not check the convention,
because it does not make a simulation stage. It copies only the default prim, the up axis, the
units, and the timeline fields, and only the values that differ from USD's fallback, so that the
stage composes the same values as for the scene on disk. OVStage does not report whether a field is
authored, so one case differs: a scene that authors ``timeCodesPerSecond = 24`` beside another
``framesPerSecond``, such as 30, reads as one that does not author ``timeCodesPerSecond``. The stage
then takes ``timeCodesPerSecond`` 30 from ``framesPerSecond``, and USD retimes the scene's samples
to it: samples at 24 and 48 compose at 30 and 60. Only a context whose backend resolves the URL,
such as an OVStage context, composes the scene from such a sublayer. OpenUSD skips a sublayer that
its resolver cannot open. A one-letter scheme, as in ``C:/scene.usda``, is a Windows drive letter,
not a URL.

Reading a URL scene populates an OVStage stage, and after the first population of a process OVStage
takes no new USD schema. Register custom schemas, such as with
``ovstage.population.register_usd_schemas()``, before the first URL scene is read, as before the
first OVStage stage is created. The schemas that ``isaacsim.usd.ovstage`` bundles are registered
before the read.

.. _isaacsim-context-usd-python-reference:

Reference
=========

.. autofunction:: isaacsim.context.usd.make_usd_context

.. autofunction:: isaacsim.context.usd.make_scene_root_layer

.. autoclass:: isaacsim.context.usd.UsdContext
    :members:
    :inherited-members:

.. autoclass:: isaacsim.context.usd.Backend
    :members:

The module re-exports ``StatusError`` and ``StatusCode`` from ``isaacsim.common.exceptions``.
