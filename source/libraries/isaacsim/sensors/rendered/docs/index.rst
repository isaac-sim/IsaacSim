.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-sensors-rendered-library:

.. _isaacsim-sensors-rendered:

=========================
isaacsim.sensors.rendered
=========================

Use ``isaacsim-sensors-rendered`` to render camera, lidar, and radar outputs through the
:ref:`sensor participant <isaacsim-sensors-participant>`. The participant writes the results to
the same :ref:`output attributes <isaacsim-sensors-outputs>` on the stage as physics sensors.

The OVSensors OVRTX provider can use any library that implements the OVRTX C ABI. Choose
``isaacsim.rendering.full.rtx`` for lidar, radar, or all camera outputs. For camera color and
depth, you can also use ``isaacsim.rendering.lite.gl`` (OpenGL) or ``isaacsim.rendering.lite.vk``
(Vulkan).

The distribution builds when a complete OVSensors package and the OVRTX SDK are available.

Render sensors
==============

Call ``make_render_provider(library_or_config)`` with the absolute path to a renderer library or a
configuration such as ``RtxConfig()``, ``GlConfig()``, or ``VkConfig()``. The ``renderer_library``
function resolves a configuration to a path.

Pass the provider in the ``providers`` argument to ``make_participant``. The participant finds the
RenderProducts on the stage. Each RenderVar publishes the output specified by its ``sourceName``,
such as ``LdrColor``.

For this OpenGL example, install ``isaacsim-sensors-rendered``, ``isaacsim-sensors-participant``,
``isaacsim-client``, ``isaacsim-context``, ``isaacsim-simulation`` and ``isaacsim-rendering-lite-gl``
at the same version.

.. literalinclude:: snippets/cameras.py
   :language: python
   :start-after: # [start-cameras]
   :end-before: # [end-cameras]

The renderer library stays loaded for the rest of the process, as a renderer participant's does. On
Linux, a library that implements the OVRTX C ABI at another major or minor version than the provider
requires is released instead: OVSensors refuses it before it creates a renderer. If OVSensors cannot
create the provider, the error names the OVSensors status. For ``INTERNAL``, it adds what the
library reports: that it does not implement the OVRTX C ABI, or the OVRTX version it implements and
its renderer's last error, if any. It names that error as the creation's cause only when the
creation changed it.

.. _isaacsim-sensors-rendered-several-renderers:

Several renderers
=================

A product's ``isaac:sensor:provider`` token selects the renderer that renders it: the key of its
provider in ``providers``. Key each render provider by its renderer's ``RENDERER_ID``, such as
``"full.rtx"`` of ``isaacsim.rendering.full.rtx`` or ``"lite.gl"`` of
``isaacsim.rendering.lite.gl``. The rendered sensors of
:ref:`isaacsim-client-prims-sensors` author ``"full.rtx"`` by default; their ``provider=`` selects
another renderer (see :ref:`isaacsim-sensors-participant-api-python`). To render one camera with
two renderers, give each renderer its own RenderProduct of the camera: a RenderVar holds the frame
of one product.

What each renderer produces
===========================

OVRTX produces every rendered output, and outputs whose names a scene defines, such as light path
expressions. OpenGL and Vulkan produce ``LdrColor``, ``LdrColorSD`` and
``DistanceToImagePlaneSD``, whatever their ``sourceType``. Lidars and radars render only with OVRTX,
the full tier. :ref:`isaacsim-rendering-compare` compares the renderers.

Each renderer decides which RenderVars it produces. A RenderVar it does not produce, such as
``NormalSD`` on OpenGL, publishes invalid frames, and the participant logs once per sensor that the
output is missing, with the provider and the outputs the frame has.

Read rendered outputs
=====================

Each RenderVar publishes the output its renderer delivers, as delivered: an image, such as
``LdrColor``, is a simple output in rows, columns and components. A composite output, such as a
lidar's or radar's ``PointCloud``, publishes each channel as a field at the output's capacity, such
as ``HitNormal`` (``[capacity, 3]``), and a bounding-box table is published at its capacity of rows.
:ref:`isaacsim-sensors-outputs` describes how to slice them by ``Counts[0]`` or ``valid_count[0]``,
and lists the outputs and each renderer's support.

Frames and timing
=================

Each activation steps the renderer over the activation's whole interval. The renderer renders the
frames its sensors' rates make due in that interval, and the participant publishes the newest one of
each sensor. In a process joined to a host, the participant reads where the host's physics put the
bodies, so a camera renders them there.

A cold renderer compiles its shaders, which can take minutes. OVRTX compiles them when the
participant initializes (see :ref:`isaacsim-sensors-participant-failures`), and a sensor of a kind
it has not rendered yet can compile more when it is created, within an activation; allow for it in
the simulation's activation timeout.
