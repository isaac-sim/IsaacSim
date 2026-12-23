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

.. _isaacsim-libraries-known-issues:

============
Known issues
============

If you cannot run an example, :ref:`troubleshoot CLI setup <isaacsim-libraries-install-troubleshooting>`.
If Python or CMake cannot find a library, :ref:`check the installed packages
<isaacsim-libraries-library-troubleshooting>`.

.. _isaacsim-libraries-known-issues-severity-3:

Functionality
=============

* **Isaac Sim Viewer tests can fail even when the viewer runs.** If
  ``isaacsim-cli test applications.sim_viewer`` fails, check the error message.

  * On the first run, RTX can take several minutes to compile shaders. If the test
    times out while it waits for the first frame, run the test again.
  * If Python cannot import ``vk``, install ``isaacsim-rendering-lite-vk`` in the test
    environment. Use the same version as your other Isaac Sim packages. You can
    use RTX or OpenGL without this Python package.
  * On DGX Spark, tests that use native GPU textures can report
    ``Native texture export remained unavailable``. You can still use the viewer
    with HTTP image streaming.

* **The RTX viewport can stop updating on DGX Spark.** After you select **Play**,
  the viewport can show ``stalled``. To keep using RTX, start the viewer with HTTP
  image streaming. Open the URL that the command prints in a browser.

  .. code-block:: bash

     isaacsim-cli run applications.sim_viewer -- --ui-backend web --presentation http

  You can also switch the viewport renderer to ``OpenGL (lite.gl)`` or, if available,
  ``Lit (lite.vk)``.
