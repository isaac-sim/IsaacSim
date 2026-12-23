..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

.. _isaacsim-viewports-manager:

isaacsim.viewports.manager
==========================

Use ``isaacsim.viewports.manager`` to share one rendering output between many viewports. A
``ViewportManager`` connects a source when its first viewport opens and releases the connection
when its last viewport closes. Each viewport belongs to one owner, such as a client session.

.. _isaacsim-viewports-manager-share-a-source:

Share a source between viewports
--------------------------------

Register a ``ViewportSource`` with an identifier, a label, a provider name, and a ``connect``
factory. The factory returns a connection that implements ``describe``, ``set_demand``, and
``close`` (the ``ViewportConnection`` protocol). An image connection also implements
``read_frame`` (``ImageConnection``):

.. literalinclude:: snippets/share_source.py
   :language: python
   :start-after: # [start-share]
   :end-before: # [end-share]

``open``, ``state``, ``states``, and ``update`` return state dictionaries. The ``phase`` field is
``starting`` until ``connect``, which runs on a background thread, returns and the connection
receives its first demand, then ``ready`` or ``failed``. Later demand changes keep a ready
viewport ``ready``. A failed connection reports its message in ``error``. ``presentation``
contains the connection's ``describe()`` result. Its ``type`` tells the client how to show the
viewport.

To show frames from a RenderProduct or from an application callback, use the ``Viewport`` class from
:ref:`isaacsim.viewports.adapters <isaacsim-viewports-adapters>`. You do not need to write a
connection.

.. _isaacsim-viewports-manager-subscription-lifetime:

Subscription lifetime
---------------------

- All viewports of a source share one connection. The manager calls ``close`` on it when the last
  viewport closes.
- The source receives the combined demand of its viewports: visible when any viewport is visible,
  with the size of the largest visible viewport.
- Calls with a different owner raise ``ViewportPermissionError``, a ``PermissionError``. Owner
  identifiers isolate sessions. They are not authentication credentials.
- An unknown viewport or source raises ``ResourceNotFound``, a ``KeyError``. Reading or picking a
  viewport that closes during the call raises it too.
- Each call on a viewport, such as ``state``, ``update``, or ``read_frame``, renews the owner's
  lease. ``states`` renews all viewports of the owner. The manager closes viewports that their
  owner does not renew for 60 seconds.
- A manager holds at most 1024 viewports, and an owner holds at most 128. Viewport identifiers have
  at most 128 characters, and viewport sizes are from 1 to 8192 pixels.
- ``register``, ``update``, ``expire``, ``wait_stopped``, and ``pick`` raise ``TypeError`` for an
  argument of the wrong type, such as a non-callable ``connect``, a non-integer size, a ``bool``
  timeout, or a request that is not JSON-compatible.
  Values of the right type outside their range raise ``ValueError``.
- ``stop()`` closes every viewport and releases sources in the background. Call
  ``wait_stopped()`` before you destroy resources that connection factories use, and destroy them
  only when it returns ``True``. After a timeout, call ``wait_stopped()`` again later.

.. _isaacsim-viewports-manager-frames:

Frames and capture metadata
---------------------------

``read_frame`` returns a retained ``ViewportFrame``. The manager sets the frame's ``source`` and
``generation``. The generation changes when the connection or its producer changes, so use the
source, generation, and ``capture_id`` together to identify a capture. The frame keeps its
producer ``frame_id`` separately from the orchestration ``input_ordinal`` and ``output_ordinal``.
``time_ns`` is a time on the named ``timeline``, which is not always the simulation clock.

- ``pixels`` keeps the producer's storage and memory domain: a CPU or CUDA array that exports
  DLPack (``DLPackStorage``), such as a NumPy array, or None. ``read_pixels()`` returns CPU pixels
  and copies device storage only when necessary. The module function
  ``to_rgba8(frame.read_pixels())`` converts a color image to 8-bit RGBA for encoding.
- ``camera`` is an immutable ``CameraSnapshot`` of the calibration for this image. Without it,
  world-space overlays are not available. Do not combine an image with a camera pose from a
  different capture.
- ``depth`` is an optional ``DepthAttachment`` with camera-forward distance in meters. It must have
  the same source, generation, and capture as the frame.
- ``metadata()`` serializes the frame for transport without copying pixels. It writes 64-bit
  identifiers and times as decimal strings. ``ViewportFrame.from_metadata`` restores a frame and
  raises ``ValueError`` for any malformed metadata.

Constructing a ``ViewportFrame``, ``DepthAttachment``, or ``CameraSnapshot`` raises ``TypeError``
for a field of the wrong type, such as a ``bool``, ``float``, or ``str`` identity or size.
Constructing a ``ViewportFrame`` or ``CameraSnapshot`` raises ``ValueError`` for a value outside
its range. A ``DepthAttachment`` checks only types; its identities are range-checked when a
``ViewportFrame`` is constructed with it.

GPU producers complete their writes before they publish a frame, or supply synchronization through
the frame's ``owner``. Keep the frame until your last device use of its storage completes.

.. literalinclude:: snippets/frames.py
   :language: python
   :start-after: # [start-frames]
   :end-before: # [end-frames]

.. _isaacsim-viewports-manager-picking:

Pick objects
------------

A source can support picking independently of its image presentation. Before you offer a point or
region tool, query ``manager.picking_capabilities(viewport_id, owner=session)``. Then call:

.. literalinclude:: snippets/pick.py
   :language: python
   :start-after: # [start-pick]
   :end-before: # [end-pick]

Coordinates are normalized from 0 to 1, with the origin at the top left. Region requests use
``left``, ``top``, ``right``, and ``bottom`` instead. ``maximum_hits`` is from 1 to 4096. Each hit
contains a stable, source-local string ``object_id``. The ``prim_path``, ``world_position``, and
``distance`` fields are optional, so a visualizer object does not need a USD prim. An empty
``hits`` list is a miss. An operation that the source does not support raises ``ValueError``.

To support picking, implement ``picking_capabilities()`` and ``pick(request)`` (the
``PickingConnection`` protocol) on a Python connection, or the corresponding virtual methods on a
native ``ViewportConnection``. Connections without picking can omit them. The manager authorizes
the owner and serializes picking with demand updates and teardown.

Capabilities are the boolean flags ``point``, ``region``, ``multiple_hits``, ``exact_capture``,
and ``native_events``. A request can include a ``capture`` identity only when the source supports
``exact_capture``. The manager rejects a capture of the source from an earlier generation. The
provider must reject stale captures and must not substitute the newest scene. Requests without a
capture use the current rendered scene.

Picking identifies objects. Selection, which stores the chosen identifiers, and highlighting are
separate capabilities of the application.

.. toctree::
   :maxdepth: 1

   api_cpp
   api_python
