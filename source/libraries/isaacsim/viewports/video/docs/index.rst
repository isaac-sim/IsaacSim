..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

.. _isaacsim-viewports-video:

isaacsim.viewports.video
========================

``isaacsim.viewports.video`` streams retained ``ViewportFrame`` captures to browsers as H.264 or
VP8 video over WebRTC. It encodes with NVENC when the GPU and driver support it, and with libvpx
otherwise. The module calls NVENC and libvpx directly, and libdatachannel manages WebRTC.

.. toctree::
   :maxdepth: 1

   api_python
   api_cpp

.. _isaacsim-viewports-stream-video:

Stream video with WebRTC
------------------------

``isaacsim.viewports.video.WebRtcSession`` streams the newest capture to one browser. The
application owns signaling, authentication, ICE credentials, connection limits, and network
exposure.

.. literalinclude:: snippets/webrtc.py
   :language: python
   :start-after: # [start-webrtc]
   :end-before: # [end-webrtc]

The frame reader runs on a media thread and must return quickly. Return ``None`` when no frame is
available. Send the SDP answer to the browser, and keep the session while the browser watches:
releasing the session ends the stream. When the consumer leaves, call ``close()``. Call it with
``asyncio.to_thread`` in asyncio code, because it waits for the media thread.

A session accepts one offer. ``answer`` reads the first capture on the calling thread and waits up
to ``timeout`` seconds, 15 by default and at most 86400, for local ICE gathering; the timeout does
not bound the reader. An offer over 1 MiB, an invalid ``timeout``, or a second offer raises without
changing the session. Any later failure in ``answer`` closes the session. When the reader raises
during ``answer``, ``answer`` raises ``RuntimeError``. When it raises on the media thread,
``statistics()`` reports ``state`` ``"failed"`` and the message in ``error``; ``state`` stays
``"failed"`` when the connection closes afterward, until you call ``close()``. ``close()`` releases
the reader, so a reader that refers to its session does not keep the session alive. The reader is
released after ``close()`` gives up its locks, so a reader whose finalizer calls ``close()`` again
does not deadlock.

The session uses no ICE servers unless you supply them as mappings with a ``url`` and optional
``username`` and ``credential``. A ``url`` that is empty, malformed, such as ``"stun:"``, or uses a
scheme other than ``stun``, ``stuns``, ``turn`` and ``turns`` raises ``ValueError`` when you create
the session. Statistics never include credentials. When the frame does not
change, the session sends it again at most once per second so that receivers can recover. For the
C++ API, see :ref:`isaacsim-viewports-video-api-cpp-webrtc`.

``answer`` probes NVENC with the dimensions and CUDA device of the first capture, when one is
available. The session selects H.264 when hardware encoding is available and the receiver offers
Baseline-profile H.264 with ``packetization-mode=1``. Otherwise, it selects VP8 if the receiver
offers it. Set ``encoder="cpu"`` to skip the NVENC probe and use VP8; the receiver must then offer
VP8. The codec stays the same for the session. After an encoder failure, start a new session.
``statistics()`` reports the selected ``codec``, the ``encoder`` implementation (``"nvenc"``,
``"nvenc-cuda"`` or ``"vp8"``), and the reason for a fallback in ``encoder_fallback``. The target
``bitrate`` starts at 3 Mb/s and follows the receiver's bandwidth estimate (REMB), from 100 kb/s to
100 Mb/s. The estimate is the value as libdatachannel 0.23.2 decodes it, which is wrong for most
exponents: it multiplies the mantissa by the square of the exponent instead of by two to the power
of the exponent, so only estimates sent with exponent 2 or 4 arrive unchanged.

A ``captures`` data channel sends the producer metadata of each frame with its RTP timestamp.
Receivers match it to the displayed video frame and omit overlays when metadata is missing. Video
does not carry depth. For matched, lossless color and depth in a local consumer, use a
:ref:`SharedFrameBuffer <isaacsim-viewports-presentation-shared-buffer>` from
``isaacsim.viewports.presentation``.

.. _isaacsim-viewports-video-encode:

Encode frames without WebRTC
----------------------------

``isaacsim.viewports.video.VideoEncoder`` encodes captures for your own transport. It returns
Annex B H.264 or raw VP8 frames:

.. literalinclude:: snippets/encode_video.py
   :language: python
   :start-after: # [start-encode]
   :end-before: # [end-encode]

``select_codec`` locks the codec before you negotiate a stream. If you do not call it, the first
``encode`` selects the codec for that frame. Timestamps use a 90 kHz clock and must increase.
Odd dimensions are rounded up to even encoded dimensions. VP8 encodes at most 16383 pixels on a
side. Invalid captures, timestamps, and bitrates raise ``ValueError`` and leave the encoder usable.

Numeric arguments of both classes, such as ``max_fps``, ``width``, ``device``, ``bitrate`` and
``timeout``, accept Python and NumPy numbers of the right kind. A bool, ``numpy.bool_``, string or a
float where an integer is expected raises ``TypeError``. A value outside the documented range,
including an integer too large for the native parameter, raises ``ValueError`` naming the value.
For the C++ API, see :ref:`isaacsim-viewports-video-api-cpp-encoder`.
