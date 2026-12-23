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

.. _isaacsim-viewports-video-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

All declarations are in the ``isaacsim::viewports::video`` namespace. Native hosts use the same
encoder and WebRTC sender as Python, without a Python interpreter. Frames are
``manager::ViewportFrame`` values, and statistics are ``manager::Metadata`` JSON objects.

.. code-block:: cpp

    #include <isaacsim/viewports/video/VideoEncoder.hpp>
    #include <isaacsim/viewports/video/WebRtcSession.hpp>

    namespace vm = isaacsim::viewports::manager;
    namespace vv = isaacsim::viewports::video;

.. _isaacsim-viewports-video-api-cpp-encoder:

Encoders
========

A ``VideoEncoder`` encodes retained CPU or CUDA RGB8 and RGBA8 captures. ``"auto"`` prefers NVENC
H.264 and falls back to libvpx VP8; ``"cpu"`` uses only VP8. ``selectCodec`` probes and locks the
codec before you negotiate a stream. Otherwise, the first ``encode`` selects it for that frame:

.. code-block:: cpp

    vv::VideoEncoder encoder(30, "auto");
    const std::string codec = encoder.selectCodec(true, true, 1280, 720, 0); // "h264" or "vp8"
    const std::vector<uint8_t> first = encoder.encode(frame, 0);             // Annex B H.264 or raw VP8
    const std::vector<uint8_t> next = encoder.encode(nextFrame, 3000, false, 2000000);
    const vm::Metadata statistics = encoder.statistics(); // codec, encoder, encoder_fallback, gpu_staging

Timestamps use a 90 kHz clock and must increase. The constructor throws ``std::invalid_argument``
for a frame rate outside (0, 240] or an unknown encoder name. ``selectCodec`` and ``encode`` throw
``std::invalid_argument`` for invalid dimensions, pixels, timestamps, or bitrates, and
``std::runtime_error`` when no encoder matches or encoding fails. The encoder stays usable after an
invalid argument.

.. _isaacsim-viewports-video-api-cpp-webrtc:

WebRTC sessions
===============

A ``WebRtcSession`` answers one SDP offer and then sends the newest capture from its reader on a
media worker. ICE servers are ``IceServer`` structures; Python passes the same fields as mappings.
``answer`` takes the ICE gathering timeout as a ``std::chrono::milliseconds`` value:

.. code-block:: cpp

    vv::WebRtcSession session(
        [&]() -> std::optional<vm::ViewportFrame> { return latestFrame(); }, // std::nullopt when none is ready
        60, {}, "auto"); // Direct connection. Supply ICE servers for peers that need them.
    const std::string answer = session.answer(offer, std::chrono::seconds(10));
    // Send the answer to the browser through the application's signaling channel.
    const vm::Metadata sessionStatistics = session.statistics(); // state, bitrate, frames_submitted, error, ...
    session.close(); // Blocks until the media worker exits.

The reader runs on the caller's thread during ``answer`` and on the media worker afterward, so it
must be thread-safe and return quickly. ``answer`` throws ``std::invalid_argument`` for an offer
over 1 MiB, a timeout outside (0, 24 h], an offer without a receiving VP8 or Baseline H.264 track,
or an invalid initial capture. It throws ``std::runtime_error`` after an earlier offer, after
``close``, or when no encoder matches, and exceptions from the reader propagate unchanged. An offer
over 1 MiB, a timeout outside (0, 24 h], and a call after an earlier offer or after ``close`` leave
the session unchanged; any later failure closes it. A reader exception on the media worker sets
``state`` to ``"failed"``, which stays until ``close``, and ``error`` to its message, or to a
default message when the exception has none. ``close`` destroys the reader after the media worker
exits and after it releases its locks, so a reader whose destructor calls ``close`` again does not
deadlock. The destructor calls ``close``. The constructor throws ``std::invalid_argument`` for an
empty reader, an invalid frame rate or encoder name, or an ICE server ``url`` that libdatachannel
rejects: empty, malformed, or with a scheme other than ``stun``, ``stuns``, ``turn`` and ``turns``.
