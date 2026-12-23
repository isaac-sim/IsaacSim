.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-sensors-outputs:

========================
isaacsim.sensors.outputs
========================

Use ``isaacsim-sensors-outputs`` to read current sensor frames without installing a sensor runtime
or OVStage. The package defines the names and encoding of the output attributes on each RenderVar.
The :ref:`sensor participant <isaacsim-sensors-participant>` writes these attributes, and
``readOutputFrames`` reads them.

In C++, include ``isaacsim/sensors/outputs/OutputFrames.hpp`` and link
``isaacsim::sensors-outputs``;
:ref:`isaacsim-libraries-isaacsim-sensors-outputs-api-cpp` shows a read. In Python, import
``read_output_frames`` and its types from ``isaacsim.sensors.outputs``.

Attributes
==========

Each RenderVar carries one current frame in these attributes. Read it with ``read_output_frames``.

.. list-table::
   :header-rows: 1

   * - Attribute
     - Type
     - Meaning
   * - ``sensor:frame:schemaVersion``
     - uint32
     - Version of the output attribute contract, 1.
   * - ``sensor:frame:valid``
     - bool
     - Whether the current frame is a complete, valid measurement. Read it first, and reject the
       frame when it is false. Then only ``valid`` and ``frameId`` are meaningful.
   * - ``sensor:frame:frameId``
     - uint64
     - Identity of the publication. It increases by one for each publication, including
       invalidations, and continues from the stage value when a participant starts.
   * - ``sensor:frame:frameStartTime``, ``sensor:frame:frameEndTime``
     - int64
     - Capture interval in simulation nanoseconds.
   * - ``sensor:output:<sourceName>:<field>:value``
     - Native type of the field
     - Values of one field of the AOV.
   * - ``sensor:output:<sourceName>:<field>:shape``
     - int64 array
     - Logical dimensions of a tensor field. ``[-1]`` marks a field that has no data.

The ``sourceName`` of a RenderVar selects its AOV:

* A ``sourceName`` that names an output of one tensor, such as an IMU's ``SpecificForce`` or a
  camera's ``LdrColor``, is a simple output. Its attributes omit the field component, for example
  ``sensor:output:SpecificForce:value``.
* A ``sourceName`` that names an output of several tensors and parameters, such as a lidar's
  ``PointCloud``, is a composite output. Each tensor and parameter of the output is one field, for
  example ``sensor:output:PointCloud:Coordinates:value``.

The participant reads each ``sourceName`` when it creates the sensor of the RenderVar's product.
Do not change the ``sourceName`` of a RenderVar while a participant publishes to it: the participant
keeps writing the AOV it read, and attributes of the other AOV do not appear. Change the
``sourceName`` between runs, or while the product is not served, such as while its
``isaac:sensor:enabled`` is false; the next sensor of the product marks the arrays of the earlier AOV
missing.

A tensor field stores its values as a one-dimensional array in row-major order, with its
dimensions in ``shape``. Vector lanes become a trailing dimension. A valid empty tensor has a zero
dimension, such as ``[0, 3]``. A parameter with one element is a native scalar and has no ``shape``.
A field name that is not an identifier is encoded as ``_e_`` followed by the hexadecimal digits of
its UTF-8 bytes.

The participant stores the native types bool, uint8, int32, uint32, int64, uint64, float16,
float32 and float64. It widens uint16 to uint32 without changing the values.

Every output is published as its provider delivers it: each named tensor or parameter is a field,
in its own element type and shape. The stream trims, reorders and type-checks nothing; the provider
marks whether a frame is valid, and a valid frame that lacks a field publishes without it. So a
reader slices by the counts the output carries:

* A point cloud (``PointCloud`` of lidars and radars) is published at its capacity. Its first
  ``Counts[0]`` points are the delivered ones; the rest are undefined. Slice each per-point
  channel by ``Counts[0]`` along its point dimension: the last for a component-first channel,
  such as a Core lidar's or a radar's ``Coordinates`` (``[3, capacity]``), the first for a
  point-first one, such as ``ObjectId`` (``[capacity, 4]``) or ``HitNormal``. Parameters, such as
  ``frameId`` or ``TilePointCounts``, describe the frame and are not per point.
* A Wpm lidar's ``Coordinates`` are point-first, ``[capacity, 3]``, as OVRTX delivers them, while
  a Core lidar's are component-first, ``[3, capacity]``.
* A semantic bounding-box table (``SemanticBoundingBox2DTight``, ``SemanticBoundingBox2DLoose``,
  ``SemanticBoundingBox3D``) is published at its capacity of rows. Its first ``valid_count[0]``
  rows are the filled ones.

Which renderer produces which output, as of this release; each renderer decides, and a RenderVar it
does not produce publishes invalid frames:

.. The OpenGL and Vulkan columns are checked by RASTERIZER_SUPPORT in the tests of
   isaacsim.sensors.rendered and match the renderer comparison in the isaacsim.rendering docs; keep the
   three in step.

.. list-table::
   :header-rows: 1

   * - Outputs
     - OVRTX
     - OpenGL
     - Vulkan
   * - ``LdrColor``, ``DistanceToImagePlaneSD``
     - yes
     - yes
     - yes
   * - ``LdrColorSD``
     - yes
     - yes
     - yes
   * - Every other camera image, in each render mode (``omni:rtx:rendermode``)
     - yes
     - no
     - no
   * - Camera core and depth sensor model outputs
     - yes
     - no
     - no
   * - Annotators: bounding boxes, occlusion, ID and instance maps, ``CameraParams``
     - yes
     - no
     - no
   * - ``PointCloud`` of Core and Wpm lidars and of radars, ``SignalWays``
     - yes
     - no
     - no

A simple output whose field has a type that native storage cannot hold is invalid. A field of such
a type in a composite output is left out, and the participant logs it once. A frame with two fields of
the same name is invalid.

A field keeps the native type the stage stores it with. Sensor providers keep the type of each output
for the life of a sensor, so a frame in which a field changes its type or form is invalid, and so is
every later frame while it differs. A parameter stored as an array stays an array when a frame holds
one element.

A frame that omits a tensor field it published before marks the field missing. A scalar parameter
cannot be marked missing, so a frame that omits a parameter it published before is invalid. A
failed sensor, a sensor with no valid sample, a frame that fails validation, and a reset followed by
a step with no new sample invalidate the frame: ``valid`` becomes false, ``frameId`` advances, and
every tensor field is marked missing. Parameters keep their attributes, so a query for the presence
of an attribute still selects the RenderVar.

When a participant starts on a stage where an earlier participant published the same RenderVars, it
continues their ``frameId`` and reads how the ``sensor:output:`` attributes they hold are stored.
The first frame of each such RenderVar stores its fields over the attributes that have the same type
and form. It marks each other array of the earlier run missing, so no value of the earlier run, or
of an AOV that an earlier ``sourceName`` requested, reads as current, and keeps each other scalar
parameter, which it logs once. A field that the earlier run stored with another type makes every
frame invalid until the stage is reset. A sensor that holds at its first step invalidates the
earlier frame, so a reader does not take it for a frame of this run. Until that first step, the
stage still shows the earlier run's frame.

Reading frames
==============

``readOutputFrames`` (Python ``read_output_frames``) reads the current frame of RenderVars from any
data that implements ``IData::readAttributes()`` and ``IData::read()``, such as a context over the
simulated stage, a ``SimulationView`` or a ``RemoteContext``. It reads each array as World State
lists it or as a context lays it out, a column of one component per element.

Every attribute of every frame comes from one state in one read, so a frame's ``valid``,
``frameId``, capture interval and values always belong to the same publication, and the frames of
all RenderVars describe the same state, even while the simulation steps. A provider that composes a
table from live reads, as a context does while no run is in progress, is only as consistent as it
documents. Reading the attributes one at a time does not have that guarantee. The ``time`` of the
frames read is the simulation time of the state read or, for a table that a context composes from
live reads, the latest published time observed before the reads. Each frame's own time is its
capture interval, which can end before ``time``.

The ``sourceName`` of each RenderVar selects the AOV whose fields the read takes. A read with fields
first reads the RenderVars' ``sourceName``, as currently authored, also for a read at an earlier
``time``: in one read, one more for each RenderVar that holds none, and one for each RenderVar when
that read fails otherwise, as when their ``sourceName`` values have different types. A read without
fields reads no ``sourceName``. A read with fields of a selection by filters takes one more read
first, which resolves the RenderVars it selects.

* Give the RenderVars and the fields to read: ``[SIMPLE_FIELD]``, the default, for simple outputs,
  such as the ``SpecificForce`` and ``AngularVelocity`` of one IMU, or the tensor and parameter names
  of a composite output, such as ``["Coordinates", "Counts"]`` for ``PointCloud``.
* To read RenderVars with different fields together, such as a simple and a composite output, pass
  one ``OutputSelection`` per RenderVar.
* Each frame and field reports its status, the reader's view of the publication state machines.
  Only a valid frame's capture interval and fields are read.

  .. list-table::
     :header-rows: 1

     * - The stage holds
       - Frame status
     * - Neither ``frameId`` nor ``valid``
       - ``UNPUBLISHED``, with no ``frame_id``
     * - A ``schemaVersion`` other than 1, or none
       - ``UNSUPPORTED_SCHEMA``
     * - ``valid`` false, or a ``frameId`` without ``valid``
       - ``INVALID``
     * - ``valid`` true
       - ``VALID``, with no ``frame_id`` if the stage holds none, and a capture interval of 0 if it
         holds none
     * - A tensor whose ``shape`` does not match its values, a frame attribute with more than one
         value, or a valid frame whose capture interval is not int64, or that is read with fields
         and whose RenderVar's ``sourceName`` is missing, empty or not text
       - ``MALFORMED``, with the reason in ``error``

  .. list-table::
     :header-rows: 1

     * - The stage holds, for a valid frame
       - Field status
     * - A value, with a ``shape`` other than ``[-1]`` or none (a parameter)
       - ``PRESENT``, with the values in their logical shape; a valid empty tensor keeps its zero
         dimension
     * - A ``shape`` of ``[-1]``
       - ``MISSING``
     * - No value attribute, for example a field name the AOV does not have, also when the
         ``shape`` is there, or a frame published for the AOV of another ``sourceName`` than the
         current one
       - ``NOT_HELD``

  Every field of a frame that is not valid is ``FRAME_NOT_VALID``.

  The participant stores all of a frame's attributes in one activation, so a reader never sees its
  frames partly written. A RenderVar that another writer left partly written, or a table that a
  context composes from live reads, reads by these rules, one attribute at a time: a valid frame
  without a ``frameId`` or a capture interval reads as valid, and a value without its ``shape`` reads
  as a parameter, flat.
* A malformed RenderVar affects only its own frame; the other RenderVars read normally.
* In Python, field values are ``warp.array`` objects. Warp holds 1 to 4 dimensions, so a field of 0
  or more than 4 dimensions reads as a ``numpy.ndarray`` on the host, in its true shape.

.. literalinclude:: snippets/read.py
   :language: python
   :start-after: # [start-read]
   :end-before: # [end-read]
   :dedent: 4

.. toctree::
   :maxdepth: 1

   api_cpp
