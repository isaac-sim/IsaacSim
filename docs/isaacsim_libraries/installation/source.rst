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

.. _isaacsim-libraries-source-guide:

Run from a source checkout
==========================

Use the scripts in the Isaac Sim repository to build, run and test a Python example.

Prerequisites
-------------

Install Git and Git Large File Storage (Git LFS). You need access to the build dependencies
for this release. The scripts set up Python 3.12 and the build tools.

* **Linux:** Install standard shell and archive tools, ``flock``, ``sha256sum``, CA certificates
  and either ``curl`` or ``wget``.
* **Windows:** Install Visual Studio 2022 with C++ tools and the Windows SDK.

.. _isaacsim-libraries-clone:

Clone the repository
--------------------

.. include:: _checkout.txt

.. _isaacsim-libraries-build-libraries:
.. _isaacsim-libraries-cli-source:
.. _isaacsim-libraries-cli-development:

Build the libraries
-------------------

This step is optional. The example build command below also builds the libraries.
To build only the libraries, run:

.. tab-set::
   :sync-group: example-platform

   .. tab-item:: Linux
      :sync: linux

      .. code-block:: bash

         ./build.sh libraries -r

   .. tab-item:: Windows
      :sync: windows

      .. code-block:: powershell

         .\build.bat libraries -r

Run an example
--------------

Prepare the example dependencies. Then run the example:

.. tab-set::
   :sync-group: example-platform

   .. tab-item:: Linux
      :sync: linux

      .. code-block:: bash

         ./isaacsim-cli.sh build hello_world.python
         ./isaacsim-cli.sh run hello_world.python

   .. tab-item:: Windows
      :sync: windows

      .. code-block:: powershell

         .\isaacsim-cli.bat build hello_world.python
         .\isaacsim-cli.bat run hello_world.python

Look for ``Hello World from Python.`` The standard Release build creates a
``developer-environment`` under ``_build/isaacsim-libraries-release``. The launcher selects
its installed libraries and Python packages. After a library change, repeat both commands.

Edit and test the example
-------------------------

#. Open ``source/examples/libraries/isaacsim_common/logging/hello_world/python/main.py``.
#. Change the message in ``logger.report`` to ``Hello from my checkout.`` and save the file.
#. Repeat the ``run`` command from the repository root. Look for your new message.
#. Restore only the original message, ``Hello World from Python.`` The test checks that exact text.
#. Run ``./isaacsim-cli.sh test hello_world.python`` on Linux or
   ``.\isaacsim-cli.bat test hello_world.python`` on Windows.

Look for ``Test hello_world.python:default: passed``.

Next steps
----------

- Browse the :ref:`example catalog <isaacsim-libraries-examples>` for example IDs and prerequisites.
- Use the :ref:`source runner reference
  <isaacsim-libraries-development-examples-advanced-example-runner>` to list examples, pass
  arguments, select named commands, or build and test a collection.
- Follow :ref:`Build and configure libraries <isaacsim-libraries-development-build>` to select
  build profiles and run library tests.
