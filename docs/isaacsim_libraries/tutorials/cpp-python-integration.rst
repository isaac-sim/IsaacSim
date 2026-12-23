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

.. _isaacsim-libraries-tutorial-cpp-python-integration:

Expose native Isaac Sim code to Python
======================================

Build a CPython extension for this example. Use it to call an Isaac Sim C++ API from Python,
then pass structured data between the two languages. Keep the Python API small. Manage object
lifetimes and handle exceptions in C++.

.. _isaacsim-libraries-tutorial-cpp-python-integration-objectives:

Learning objectives
-------------------

After you complete this tutorial, you can:

* Publish a focused C++ operation through a CPython extension module.
* Translate native exceptions at the Python boundary.
* Exchange structured data without sharing language-specific object
  implementations.

.. _isaacsim-libraries-tutorial-cpp-python-integration-prerequisites:

Prerequisites
-------------

* Complete :ref:`Install and run <isaacsim-libraries-installation>`. Continue in the same
  workspace with the CLI environment active, or use the source commands from the checkout root.
* For the JSON example, check access to the Pixi download and ``conda-forge`` for the C++
  package ``nlohmann_json``. The Python code also uses ``jsonpointer``.
* For CLI commands, install a C++ compiler, CMake, and Python 3.12 development
  files. On Windows, install Visual Studio 2022 with C++ tools and the Windows SDK.

.. _isaacsim-libraries-tutorial-cpp-python-integration-examples:

Examples used
-------------

.. include:: _examples/cpp-python-integration.txt

.. _isaacsim-libraries-tutorial-cpp-python-integration-build:

Build the extension modules
---------------------------

The first example connects three files in
``source/examples/libraries/isaacsim_common/logging/hello_world/cpp_python``:

.. code-block:: text

   cpp_python/
   ├── Bindings.cpp    C++ operation and Python method table
   ├── CMakeLists.txt  Extension target and output directory
   └── main.py         Python caller

CMake locates the Python 3.12 interpreter and matching ``Development.Module`` files.
It builds the extension and links the logging library:

.. literalinclude:: ../../../../../source/examples/libraries/isaacsim_common/logging/hello_world/cpp_python/CMakeLists.txt
   :language: cmake
   :start-at: find_package(Python
   :end-at: target_link_libraries

The runner adds the build tree's ``python`` directory to ``PYTHONPATH``. On Windows, the
build also copies runtime DLLs there. When Python imports ``_hello_world_cpp``, it calls
``PyInit__hello_world_cpp`` in ``Bindings.cpp`` to create the module.

Run the logging example first. Then run the JSON example to pass structured data to Python:

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      .. code-block:: console

         isaacsim-cli run hello_world.cpp_python
         isaacsim-cli run json_pipeline.cpp_python

   .. tab-item:: Source checkout
      :sync: source

      .. tab-set::
         :sync-group: example-platform

         .. tab-item:: Linux
            :sync: linux

            .. code-block:: bash

               ./isaacsim-cli.sh build hello_world.cpp_python
               ./isaacsim-cli.sh run hello_world.cpp_python
               ./isaacsim-cli.sh build json_pipeline.cpp_python
               ./isaacsim-cli.sh run json_pipeline.cpp_python

         .. tab-item:: Windows
            :sync: windows

            .. code-block:: powershell

               .\isaacsim-cli.bat build hello_world.cpp_python
               .\isaacsim-cli.bat run hello_world.cpp_python
               .\isaacsim-cli.bat build json_pipeline.cpp_python
               .\isaacsim-cli.bat run json_pipeline.cpp_python

Look for ``Hello World from C++ with Python.`` in the first run and
``Robot CARTER has 7 joints.`` in the second.

The extension modules remain local to their examples. They are implementation details rather than
public ``isaacsim`` packages.

.. _isaacsim-libraries-tutorial-cpp-python-integration-operation:

Expose one native operation
---------------------------

The first extension constructs the C++ ``Logger`` inside the wrapper function. It raises a Python
``RuntimeError`` for C++ exceptions so no exception crosses the CPython C boundary:

.. literalinclude:: ../../../../../source/examples/libraries/isaacsim_common/logging/hello_world/cpp_python/Bindings.cpp
   :language: cpp
   :start-at: PyObject* sayHello
   :end-before: PyMethodDef g_methods

The module method table publishes that function as ``say_hello``. The Python entry point only
imports the built module and invokes the exposed operation:

.. literalinclude:: ../../../../../source/examples/libraries/isaacsim_common/logging/hello_world/cpp_python/main.py
   :language: python
   :start-after: SPDX-License-Identifier: Apache-2.0

Keep wrapper functions focused on conversion, lifetime management, and error translation. Put the
library operation in C++. Put the application workflow in Python.

.. _isaacsim-libraries-tutorial-cpp-python-integration-data:

Exchange structured data
------------------------

The JSON pipeline builds a document in C++. It uses ``isaacsim::common::string::toUpper`` to
transform a value. It returns a new Python string that contains the serialized document:

.. literalinclude:: ../../../../../source/examples/libraries/isaacsim_common/string/json_pipeline/cpp_python/Bindings.cpp
   :language: cpp
   :start-at: PyObject* buildDocument
   :end-before: PyMethodDef g_methods

Python owns decoding and selection. The two languages share text instead of exposing either
language's JSON object implementation across the boundary:

.. literalinclude:: ../../../../../source/examples/libraries/isaacsim_common/string/json_pipeline/cpp_python/main.py
   :language: python
   :start-at: import json

.. _isaacsim-libraries-tutorial-cpp-python-integration-verify:

Verify both boundaries
----------------------

Run the example tests:

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      .. code-block:: console

         isaacsim-cli test hello_world.cpp_python
         isaacsim-cli test json_pipeline.cpp_python

   .. tab-item:: Source checkout
      :sync: source

      .. tab-set::
         :sync-group: example-platform

         .. tab-item:: Linux
            :sync: linux

            .. code-block:: bash

               ./isaacsim-cli.sh test hello_world.cpp_python
               ./isaacsim-cli.sh test json_pipeline.cpp_python

         .. tab-item:: Windows
            :sync: windows

            .. code-block:: powershell

               .\isaacsim-cli.bat test hello_world.cpp_python
               .\isaacsim-cli.bat test json_pipeline.cpp_python

The first test verifies the native logging call. The second verifies that C++ produces a document
that Python can decode and query.

.. _isaacsim-libraries-tutorial-cpp-python-integration-tradeoffs:

Tradeoffs
---------

Serialized data is easy to inspect and keeps ownership clear. However, it adds parsing cost, and
it validates the document shape at runtime. For frequent scalar operations, prefer a narrow typed
function. When the payload is structured or must remain implementation-neutral, prefer a
serialized document.

Keep example-local extensions private to the application. If an interface must become part of a
public package, first define its stability, ownership, and error contracts. Then expose it to
downstream users.

.. _isaacsim-libraries-tutorial-cpp-python-integration-next:

Next steps
----------

Continue with :doc:`Author, simulate, and visualize a falling cube <falling-cube-workflow>` to apply
the Python API to a complete simulation workflow.
