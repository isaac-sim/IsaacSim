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

.. _isaacsim-libraries-concepts-viewers:

========================
Viewers and the app host
========================

A viewport shows rendered frames and moves a camera. A viewer puts viewports and stage panels in a
window. There are two ways to look at a simulation:

* An **embedded viewer** in your own program, which runs the simulation.
* The **app host**, which runs the simulation and serves it to a browser or desktop window.

Each reads the same data as other code, through a context or the host's simulation server.

.. _isaacsim-libraries-concepts-viewers-embedded:

The embedded viewer
===================

``isaacsim.viewer`` opens a viewer window from your program. Each viewport takes a frame source:

* ``RenderProductSource`` shows the frames of a render product that your program renders.
* ``SensorOutputSource`` shows the color output that a camera sensor publishes. Refer to
  :ref:`Show a camera sensor's output <isaacsim-viewports-adapters-sensor-output>`.
* ``CallbackSource`` shows images that your program returns from a callback.

Your program's loop calls ``control()``, which applies camera input from the window, and renders
when ``should_render()`` returns True. The stage and property panels read through the viewport's
context and are read-only.

.. _isaacsim-libraries-concepts-viewers-app-host:

The app host
============

The app host of ``isaacsim.application`` owns a world: a ``Simulation`` for the run, and a
``LocalContext`` over its stage. It serves the world over HTTP to a browser or a desktop window.

.. figure:: ../images/isim_7.0_base_concepts_app_host.svg
   :alt: The browser or desktop window has stage and property panels and viewport panes. The panels
         send HTTP JSON to the host's routes. A read goes to the simulation server in the host
         process, which reads the world's context. A write goes to an edit participant, which applies
         it in its activation and publishes it into the world. A renderer participant renders the
         published state, and frame streams send its frames to the viewport panes.
   :align: center
   :width: 100%

   How the app host serves reads, edits, and frames.

* **Reads.** The host hands each read to a ``SimulationServer`` in its own process, which reads the
  world's ``LocalContext``. A browser gets the same answers as a gRPC client of the same server.
* **Edits.** The host queues each edit to an edit participant. The participant applies the edit in
  its activation, and the host answers once the change is published.
* **Frames.** Renderer participants render the published state. The host streams their frames to
  the viewport panes as JPEG or PNG images, or as WebRTC video.

.. _isaacsim-libraries-concepts-viewers-related:

Related pages
=============

* :doc:`Attach a viewer </tutorials/lite-gl-stage-viewer>` to a simulation you control.
* :ref:`Open a scene in the viewer application <isaacsim-app-sim-viewer-open-scene>` to
  inspect an existing scene.
* :ref:`isaacsim.viewer <isaacsim-viewer>` documents the embedded viewer.
* :ref:`isaacsim.viewports.adapters <isaacsim-viewports-adapters>` documents the frame sources.
* :ref:`isaacsim.application <isaacsim-application>` documents the app host and its client.
