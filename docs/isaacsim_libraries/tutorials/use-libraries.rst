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

.. _isaacsim-libraries-tutorial-use-libraries:

Use Isaac Sim libraries from C, C++, and Python
===============================================

Log a message in C, C++, or Python. Choose the language you use, or compare all three
APIs. If you already ran ``hello_world.python`` during setup, you can
:ref:`test the Python example <isaacsim-libraries-tutorial-use-libraries-verify>`
or :doc:`simulate a falling cube <falling-cube-workflow>`.

.. _isaacsim-libraries-tutorial-use-libraries-objectives:

Learning objectives
-------------------

After you complete this tutorial, you can:

* Select the public C, C++, or Python API for an application.
* Use stable logging channels consistently across languages.
* Build, run, and test native and Python library consumers with the example
  runner.

.. _isaacsim-libraries-tutorial-use-libraries-prerequisites:

Prerequisites
-------------

Choose one way to run the examples.

* **Isaac Sim CLI.** :ref:`Install the CLI <isaacsim-libraries-cli>` and run all commands
  from the same workspace directory. For C or C++, also install a compiler and CMake as
  described in :ref:`native requirements <isaacsim-libraries-native-requirements>`.
* **Source checkout.** :ref:`Build the libraries <isaacsim-libraries-source-guide>` and
  run all commands from the repository root.

.. _isaacsim-libraries-tutorial-use-libraries-examples:

Examples used
-------------

.. include:: _examples/use-libraries.txt

.. _isaacsim-libraries-tutorial-use-libraries-compare:

Compare the public language APIs
--------------------------------

All three APIs accept a dot-separated channel and a message. Keep channel names stable. Use the
names to identify the component that produces the message. Consumers can then filter output without
parsing message text.

The C example includes ``isaacsim/common/logging/Logging.h`` and reports the message through a
macro:

.. literalinclude:: ../../../../../source/examples/libraries/isaacsim_common/logging/hello_world/c/Main.c
   :language: c
   :start-after: SPDX-License-Identifier: Apache-2.0

The C++ example includes ``isaacsim/common/logging/Logging.hpp``. Construct a ``Logger`` once for a
component. Use it again when that component reports multiple messages:

.. literalinclude:: ../../../../../source/examples/libraries/isaacsim_common/logging/hello_world/cpp/Main.cpp
   :language: cpp
   :start-at: #include <isaacsim/common/logging/Logging.hpp>

The Python package exposes the same object-oriented operation. A separate native build step is not
necessary for Python:

.. literalinclude:: ../../../../../source/examples/libraries/isaacsim_common/logging/hello_world/python/main.py
   :language: python
   :start-after: SPDX-License-Identifier: Apache-2.0

Select the API that the rest of your application uses. A direct library call adds fewer dependencies
than a language binding for an operation that already has a native API.

.. _isaacsim-libraries-tutorial-use-libraries-run:

Build and run the examples
--------------------------

Choose your setup, then run the commands for your language. The installed CLI builds
native examples automatically. In a source checkout, run ``build`` before ``run``.

For native workspace examples, the CLI uses ``--sdk-prefix`` first, then ``CMAKE_PREFIX_PATH``.
If both are unset, it downloads the SDKs from the catalog. Check for inherited paths if
CMake cannot find the logging library.

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      **Python**

      .. code-block:: console

         isaacsim-cli run hello_world.python

      **C**

      .. code-block:: console

         isaacsim-cli run hello_world.c

      **C++**

      .. code-block:: console

         isaacsim-cli run hello_world.cpp

   .. tab-item:: Source checkout
      :sync: source

      .. tab-set::
         :sync-group: example-platform

         .. tab-item:: Linux
            :sync: linux

            **Python**

            .. code-block:: bash

               ./isaacsim-cli.sh build hello_world.python
               ./isaacsim-cli.sh run hello_world.python

            **C**

            .. code-block:: bash

               ./isaacsim-cli.sh build hello_world.c
               ./isaacsim-cli.sh run hello_world.c

            **C++**

            .. code-block:: bash

               ./isaacsim-cli.sh build hello_world.cpp
               ./isaacsim-cli.sh run hello_world.cpp

         .. tab-item:: Windows
            :sync: windows

            **Python**

            .. code-block:: powershell

               .\isaacsim-cli.bat build hello_world.python
               .\isaacsim-cli.bat run hello_world.python

            **C**

            .. code-block:: powershell

               .\isaacsim-cli.bat build hello_world.c
               .\isaacsim-cli.bat run hello_world.c

            **C++**

            .. code-block:: powershell

               .\isaacsim-cli.bat build hello_world.cpp
               .\isaacsim-cli.bat run hello_world.cpp

Find the message for your language:

.. code-block:: text

   [isaacsim.examples.hello_world.c] Hello World from C.
   [isaacsim.examples.hello_world.cpp] Hello World from C++.
   [isaacsim.examples.hello_world.python] Hello World from Python.

To use the same calls in your own program, follow :ref:`isaacsim-libraries-application-guide`.

.. _isaacsim-libraries-tutorial-use-libraries-verify:

Verify the language APIs
------------------------

Run the test for each example you tried.

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      **Python**

      .. code-block:: console

         isaacsim-cli test hello_world.python

      **C**

      .. code-block:: console

         isaacsim-cli test hello_world.c

      **C++**

      .. code-block:: console

         isaacsim-cli test hello_world.cpp

   .. tab-item:: Source checkout
      :sync: source

      .. tab-set::
         :sync-group: example-platform

         .. tab-item:: Linux
            :sync: linux

            **Python**

            .. code-block:: bash

               ./isaacsim-cli.sh test hello_world.python

            **C**

            .. code-block:: bash

               ./isaacsim-cli.sh test hello_world.c

            **C++**

            .. code-block:: bash

               ./isaacsim-cli.sh test hello_world.cpp

         .. tab-item:: Windows
            :sync: windows

            **Python**

            .. code-block:: powershell

               .\isaacsim-cli.bat test hello_world.python

            **C**

            .. code-block:: powershell

               .\isaacsim-cli.bat test hello_world.c

            **C++**

            .. code-block:: powershell

               .\isaacsim-cli.bat test hello_world.cpp

The tests verify the complete channel and message emitted by each program.

.. _isaacsim-libraries-tutorial-use-libraries-tradeoffs:

Tradeoffs
---------

For a procedural native interface, use C. If an owned logger object helps your component, use C++.
For Python-first applications, use Python.

.. _isaacsim-libraries-tutorial-use-libraries-next:

Next steps
----------

* :doc:`Simulate a falling cube <falling-cube-workflow>` to build a scene and watch it move.
* :doc:`Drive a mobile robot <mobile-robot-drive>` or :doc:`move a robot arm <manipulator-motion>`.
* :doc:`Read physics sensors <physics-sensor-readings>` to measure motion and joint effort.
* :doc:`Call C++ from Python <cpp-python-integration>` to use your own native code.
