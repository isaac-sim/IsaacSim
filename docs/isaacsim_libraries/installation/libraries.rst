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

.. _isaacsim-libraries-application-guide:

Use libraries in your application
=================================

Write a program that prints a greeting with the Isaac Sim logging library.
Follow the steps for :ref:`Python <isaacsim-libraries-install-python>` or
:ref:`C and C++ <isaacsim-libraries-install-native>`.

.. _isaacsim-libraries-install-python:

Python
------

Use Isaac Sim libraries like other Python packages: install the package with pip, then import
what you need in your code. This example installs ``isaacsim-common`` and imports ``Logger``
from ``isaacsim.common.logging`` to print a greeting.

1. Install the Python package
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Activate your application's Python 3.12 environment and run:

.. code-block:: console

   python -m pip install --extra-index-url https://pypi.nvidia.com "isaacsim-common==${isaacsim_libraries_release}"

If you manage dependencies in ``pyproject.toml``, add the same version of ``isaacsim-common``
to your existing ``[project]`` dependencies.

.. code-block:: toml

   [project]
   dependencies = ["isaacsim-common==${isaacsim_libraries_release}"]

Then run this command from the folder that contains ``pyproject.toml``.

.. code-block:: console

   python -m pip install --extra-index-url https://pypi.nvidia.com .

2. Write your program
~~~~~~~~~~~~~~~~~~~~~

Save this code as ``main.py``:

.. literalinclude:: ../../../../../source/examples/libraries/isaacsim_common/logging/hello_world/python/main.py
   :language: python
   :start-after: SPDX-License-Identifier: Apache-2.0

3. Run your program
~~~~~~~~~~~~~~~~~~~

In the same environment, run this command from the folder that contains ``main.py``:

.. code-block:: console

   python main.py

Look for this message:

.. code-block:: text

   [isaacsim.examples.hello_world.python] Hello World from Python.

.. _isaacsim-libraries-native-requirements:
.. _isaacsim-libraries-install-native:
.. _isaacsim-libraries-cli-native:

C and C++
---------

You need CMake 3.26 or newer and a C11 or C++17 compiler. On Windows, use a Visual Studio
Developer PowerShell with C++ tools installed.

1. Install the SDK
~~~~~~~~~~~~~~~~~~

Download the ``isaacsim_common`` software development kit (SDK) for your platform from NVIDIA Downloads.
Each archive includes the headers and libraries you need to compile the program.

* `Linux x86-64
  <https://downloads.isaacsim.nvidia.com/sdk/${isaacsim_libraries_release}/linux_x86_64/isaacsim_common-${isaacsim_libraries_release}-linux_x86_64-sdk.tar.xz>`__
* `Linux ARM64
  <https://downloads.isaacsim.nvidia.com/sdk/${isaacsim_libraries_release}/linux_aarch64/isaacsim_common-${isaacsim_libraries_release}-linux_aarch64-sdk.tar.xz>`__
* `Windows x86-64
  <https://downloads.isaacsim.nvidia.com/sdk/${isaacsim_libraries_release}/win_amd64/isaacsim_common-${isaacsim_libraries_release}-win_amd64-sdk.tar.xz>`__

Open a new folder for your application. Replace ``SDK_FILE`` with the full path to the
``-sdk.tar.xz`` archive and extract it:

.. code-block:: console

   mkdir isaacsim-sdk
   tar -xf "SDK_FILE" -C isaacsim-sdk

If you :ref:`installed the SDK from source <isaacsim-libraries-build-install-native-sdk>`,
skip extraction and use the full path to ``_build/libraries/sdk`` in the next step.

.. _isaacsim-libraries-install-cmake:

2. Set the library paths
~~~~~~~~~~~~~~~~~~~~~~~~

Run these commands from your application folder. Keep this terminal open for the remaining steps.

.. tab-set::
   :sync-group: example-platform

   .. tab-item:: Linux
      :sync: linux

      .. code-block:: bash

         export CMAKE_PREFIX_PATH="$PWD/isaacsim-sdk"
         export LD_LIBRARY_PATH="$CMAKE_PREFIX_PATH/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

   .. tab-item:: Windows
      :sync: windows

      .. code-block:: powershell

         $env:CMAKE_PREFIX_PATH = (Resolve-Path .\isaacsim-sdk).Path
         $env:PATH = "$env:CMAKE_PREFIX_PATH\bin;$env:PATH"

3. Write your program
~~~~~~~~~~~~~~~~~~~~~

Choose your language and save both files in your application folder, next to ``isaacsim-sdk``.
The ``CMakeLists.txt`` file tells CMake how to build your program and link the logging library.

.. tab-set::

   .. tab-item:: C++

      **CMakeLists.txt**

      .. code-block:: cmake

         cmake_minimum_required(VERSION 3.26)
         project(LogMessage LANGUAGES CXX)
         find_package(isaacsim_common CONFIG REQUIRED)
         add_executable(hello Main.cpp)
         target_compile_features(hello PRIVATE cxx_std_17)
         target_link_libraries(hello PRIVATE isaacsim::common-logging)
         set_target_properties(hello PROPERTIES RUNTIME_OUTPUT_DIRECTORY_RELEASE "${CMAKE_BINARY_DIR}/bin")

      **Main.cpp**

      .. literalinclude:: ../../../../../source/examples/libraries/isaacsim_common/logging/hello_world/cpp/Main.cpp
         :language: cpp
         :start-at: #include

   .. tab-item:: C

      **CMakeLists.txt**

      .. code-block:: cmake

         cmake_minimum_required(VERSION 3.26)
         project(LogMessage LANGUAGES C)
         find_package(isaacsim_common CONFIG REQUIRED)
         add_executable(hello Main.c)
         target_compile_features(hello PRIVATE c_std_11)
         target_link_libraries(hello PRIVATE isaacsim::common-logging)
         set_target_properties(hello PROPERTIES RUNTIME_OUTPUT_DIRECTORY_RELEASE "${CMAKE_BINARY_DIR}/bin")

      **Main.c**

      .. literalinclude:: ../../../../../source/examples/libraries/isaacsim_common/logging/hello_world/c/Main.c
         :language: c
         :start-at: #include

4. Build and run your program
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. code-block:: console

   cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
   cmake --build build --config Release

Run ``./build/bin/hello`` on Linux or ``.\build\bin\hello.exe`` on Windows.
Look for the message for your language:

* **C++:** ``[isaacsim.examples.hello_world.cpp] Hello World from C++.``
* **C:** ``[isaacsim.examples.hello_world.c] Hello World from C.``

.. _isaacsim-libraries-manual-python:

Run a catalog example
---------------------

Install the packages listed on the example's catalog page. Use the same release and platform
for all Isaac Sim packages. Run the example commands from the root of a complete Isaac Sim
source checkout.

* **Python:** Install the required packages in the environment you use to run the example.
* **C or C++:** Extract the required SDKs into the same folder and set the paths as shown above.
  Install any additional C++ dependencies before running the example's CMake commands.

.. _isaacsim-libraries-library-troubleshooting:

Troubleshooting
---------------

* **Python cannot import the library:** Run ``pip show isaacsim-common`` in the
  same terminal as ``python main.py``. Check that the package version matches your release.
* **CMake cannot find the library:** Check that ``CMAKE_PREFIX_PATH`` points to the folder
  containing ``include`` and ``lib/cmake``. A runtime archive alone lacks the development files.

If you get a version error, check the requirements for your language:

.. include:: ../_system_requirements.txt
