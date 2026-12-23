..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

.. _isaacsim-viewports-presentation:

Choose how to present a viewport
================================

Use ``isaacsim.viewports.presentation`` to send a ``ViewportFrame`` to a client. In the same
process, use the frame directly. Between processes on the same machine, use shared memory or
texture descriptors. For browsers, send encoded images or :ref:`stream video
<isaacsim-viewports-stream-video>` with ``isaacsim.viewports.video``.

You can choose the codec and transport independently of the renderer and viewport managers.

.. toctree::
   :maxdepth: 1

   api_python
   api_cpp

.. _isaacsim-viewports-presentation-negotiate:

Select a route
--------------

A *route* is a ``PresentationOffer``: a transport, a codec, a memory domain, and whether it keeps
exact values and alpha. Register one factory for each route that your application can create. Then
open a session with the routes that the consumer supports. Keep the registry local to a
function so it releases the Python factories before interpreter shutdown.

.. literalinclude:: snippets/negotiate.py
   :language: python
   :start-after: # [start-negotiate]
   :end-before: # [end-negotiate]

Only the selected factory runs. It receives the ``options`` dictionary passed to ``open`` as
keyword arguments and must return an object with a callable ``close()``; ``open`` returns that
object. Otherwise, ``open`` raises ``TypeError``. When the factory raises, ``open`` raises
``RuntimeError`` with the factory's message. ``offers`` lists the registered routes in registration
order, and registering an identical route twice raises ``ValueError``.

``negotiate`` applies the same selection to two sequences of offers without a registry, and returns
the selected offer:

.. literalinclude:: snippets/negotiate.py
   :language: python
   :start-after: # [start-negotiate-offers]
   :end-before: # [end-negotiate-offers]

Negotiation keeps only offers that the consumer also supports and that meet every explicit
requirement in ``PresentationRequest``. A request for ``lossless`` or ``alpha`` never falls back to
a lossy route; if no route qualifies, ``ValueError`` is raised. An offer or request of another
type raises ``TypeError``, and an unknown deployment raises ``ValueError``. The deployment limits
the transports:

.. list-table::
   :header-rows: 1
   :widths: 25 75

   * - Deployment
     - Allowed transports, in order of preference
   * - ``IN_PROCESS``
     - ``direct_gpu``, ``direct``, ``shared_gpu``, ``shared_cpu``, ``webrtc``, ``http``
   * - ``LOCAL``
     - ``shared_gpu``, ``shared_cpu``, ``webrtc``, ``http``
   * - ``REMOTE``
     - ``webrtc``, ``http``

Among the same transport, codecs are preferred in the order ``none``, ``h264``, ``av1``, ``jpeg``,
``png``, followed by any other codec. When two offers rank the same, the first one wins. This
library includes no AV1 encoder.

The application must authenticate the consumer and find its deployment before negotiation. A
client claim that it runs on the same machine is not sufficient. GPU pointers and frame-pool
identifiers are process-local and are never transferred as handles.

.. _isaacsim-viewports-presentation-in-process:

Use frames in the same process
------------------------------

Keep the ``ViewportFrame`` while you use it. If your consumer supports the memory domain of
``pixels``, use that storage directly. Otherwise, call ``read_pixels()``. See
:ref:`isaacsim-viewports-manager-frames`.

.. _isaacsim-viewports-presentation-shared-buffer:

Share frames with local Python processes
----------------------------------------

``SharedFrameBuffer`` shares RGBA8 captures, and optional float32 depth, through anonymous shared
memory. Pass the buffer as an argument when you start a child process. Pickling transfers its
operating-system handles to the child:

.. literalinclude:: snippets/shared_buffer.py
   :language: python
   :start-after: # [start-shared]
   :end-before: # [end-shared]

The capacity is the number of bytes in one slot, from 1 byte to 512 MiB, and a buffer has 2 to 16
slots. A value out of range raises ``ValueError``, and a value that is not an integer raises
``TypeError``. A frame with depth needs twice the color size, because color and depth each use half
of the slot.

``publish`` copies the pixels once, and reads device pixels to the CPU first. It raises
``ValueError`` for metadata larger than 4096 bytes, pixels that are not ``(height, width, 4)``
uint8, depth that is not float32 CPU memory of the same size, or an image larger than the slot.
``read_frame`` returns the newest capture without a copy, or ``None`` before the first
publication. Its arrays are read-only and stay valid while you keep
them, because a retained frame leases its slot. When all slots other than the newest are leased,
``publish`` drops the new frame and returns ``False``. Release frames promptly. A consumer that
stops while it holds a lease can keep that slot leased. If you terminate such a consumer, create a
new buffer.

.. _isaacsim-viewports-presentation-local-textures:

Share GPU textures on Linux
---------------------------

``LocalTextureServer`` sends DMA-BUF file descriptors to native consumers through a private Unix
socket with ``SCM_RIGHTS``. The receiver gets its own descriptors. Do not send descriptor numbers
over HTTP, because they have no meaning in another process.

Construct the server with a callable; any other value raises ``TypeError``. For each request, the
callable receives the request dictionary on the server's thread and returns a
``(metadata, descriptors, owner)`` tuple. The callable must authenticate the request. The server
keeps ``owner`` alive until it sends the descriptors, so ``owner`` must keep the exported image
storage unchanged until then. ``path`` gives the socket path for the consumer:

.. literalinclude:: snippets/local_textures.py
   :language: python
   :start-after: # [start-local-textures]
   :end-before: # [end-local-textures]

The server accepts only peers that run as the same operating-system user. It limits requests to
4096 bytes, and responses to 8192 bytes of metadata and four descriptors. It closes the connection
without a reply for a larger request. It replies with an ``{"error": ...}`` object when the request
is not a JSON object, the callable raises, or its result is not such a tuple within those limits.
The server keeps serving later requests in each case. The application owns
session limits and expiry. Before a consumer stops its image or video fallback, it must confirm that
it can import the texture.

The server creates its socket below ``$XDG_RUNTIME_DIR/.isaacsim-gpu``, or below
``$HOME/.isaacsim-gpu`` when ``XDG_RUNTIME_DIR`` is not set or is empty. These conditions apply:

- The current user must own the base directory, and other users and the group must not have write
  permission. The base directory must not be a symbolic link.
- The current user must own the ``.isaacsim-gpu`` directory, with no group or other permissions.
- Each server creates its own temporary directory there and removes it when it closes.

If these conditions are not met, or the platform is not Linux, the constructor raises
``RuntimeError``. Negotiate an image or video route instead. When the socket path is longer than
the platform allows, the constructor raises ``ValueError``.

.. _isaacsim-viewports-presentation-images:

Encode images for a browser
---------------------------

``FrameEncoder`` encodes CPU RGBA8 pixels with the included libjpeg-turbo and libpng codecs:

.. literalinclude:: snippets/encode_images.py
   :language: python
   :start-after: # [start-cpu]
   :end-before: # [end-cpu]

- ``"png"`` keeps exact RGBA pixels.
- ``"jpeg"`` discards alpha. Use it for interactive previews.
- ``"auto"`` uses JPEG. If JPEG encoding fails, it records the reason in ``jpeg_error`` and uses
  PNG for this and all later frames. ``encoding`` gives the active codec.

An unknown codec, or a quality outside 1 to 100, raises ``ValueError``. A quality that is not an
integer, such as a string, float, or bool, raises ``TypeError``.

``encode`` accepts only CPU pixels. Call ``ViewportFrame.read_pixels()`` for device frames. Lossy
images do not replace depth, segmentation, or other exact sensor data. Embedded web visualizers use
their own frontend and do not need an image encoder.

To encode JPEG on the GPU, load the optional nvJPEG encoder and give it to
``FrameEncoder.from_provider``. The provider receives a read-only RGBA8 array and returns JPEG
bytes. When it raises, the encoder records the error in ``jpeg_error`` and uses PNG, unless you pass
``strict=True``; then ``encode`` raises ``RuntimeError`` and keeps JPEG. The ``close`` callback runs
once, on the first ``close()``:

.. literalinclude:: snippets/encode_images.py
   :language: python
   :start-after: # [start-nvjpeg]
   :end-before: # [end-nvjpeg]

nvJPEG and the CUDA runtime are not included. ``load_nvjpeg_encoder`` looks for them in the
installed CUDA toolkit wheels and in the platform library paths. Set ``ISAACSIM_NVJPEG_LIBRARY``
or ``ISAACSIM_CUDART_LIBRARY`` to select a specific library. When nvJPEG is not available, the
function returns ``None`` and the reason, and the encoder above uses PNG. Pass ``nvjpeg`` or
``cudart`` to try specific library names or paths instead, in a list, tuple, or other iterable of
strings; a single string, or an item that is not a string, raises ``TypeError``. ``quality`` sets
the JPEG quality, from 1 to 100, and ``device`` the CUDA device that encodes; an out-of-range value
raises ``ValueError`` and a value that is not an integer raises ``TypeError`` instead of returning
a reason. A device that does not exist is reported as a reason. The nvJPEG encoder keeps 4:4:4
chroma and discards alpha.
