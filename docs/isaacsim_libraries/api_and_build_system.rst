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

.. _isaacsim-libraries-api-and-build-system:

====================
Use the library APIs
====================

Isaac Sim ${isaacsim_version} libraries expose public C, C++, and Python APIs.

To compare the interfaces, :doc:`run the same example in each language
<tutorials/use-libraries>`. To browse by module, open the :doc:`Python API index </api/python>`
or the :doc:`C and C++ API index </native-api/isaacsim-libraries_api>`. Use the site search
to find a class or function by name.

.. _isaacsim-libraries-api-types:

Supported API languages
=======================

Not every module exposes every language. Each module page lists the languages available for that
module and links to its generated API reference.

.. list-table::
   :header-rows: 1
   :widths: 16 34 50

   * - Language
     - API form
     - How it is used
   * - C
     - Public C11 headers and exported functions from a shared library. Modules
       that promise a stable C ABI maintain an explicit exported-symbol
       baseline.
     - Include the installed ``.h`` headers. Link the imported CMake target for the module from the
       distribution SDK.
   * - C++
     - Public C++17 headers backed by a compiled or header-only module.
     - Use ``find_package(<distribution> CONFIG REQUIRED)``. Include the installed ``.hpp`` headers.
       Link an ``isaacsim::`` imported target.
   * - Python
     - A typed pure-Python implementation, a nanobind binding over a native
       module, or a facade that combines both.
     - Install the Python package with pip. Import its public module from the shared ``isaacsim``
       namespace.

For example, a C++ consumer can find a distribution and link one of its modules without a dependency
on its source tree:

.. code-block:: cmake

   find_package(isaacsim_common CONFIG REQUIRED)
   target_link_libraries(application PRIVATE isaacsim::common-logging)

A Python consumer imports the public module directly:

.. code-block:: python

   from isaacsim.client.prims.shapes import Cube
   from isaacsim.client.stage import Stage

The library inventory links to the consolidated :doc:`C and C++ API
<native-api/isaacsim-libraries_api>` and :doc:`Python API <api/python>` indexes.

.. _isaacsim-libraries-python-bindings:

Use Python bindings
====================

Some Python APIs call native C or C++ implementations through `nanobind`_ bindings. Import the
public ``isaacsim.<distribution>.<module>`` path shown in the module's reference. The private
``bindings._bindings`` extension is an implementation detail. Installed packages include type
information for editors and type checkers.

To add or change a binding, follow :ref:`Python binding development
<isaacsim-libraries-development-libraries-python-binding>`.

.. _isaacsim-libraries-api-next-steps:

Use the libraries in an application
===================================

To install Python packages or native SDKs and configure your application, follow the
:ref:`library installation guide <isaacsim-libraries-application-guide>`.

To change a library, start with the :ref:`Development guide <isaacsim-libraries-development>`.
It explains :ref:`how the build works <isaacsim-libraries-build-system>` and
:ref:`how it selects dependencies <isaacsim-libraries-dependencies>`.

.. _nanobind: https://nanobind.readthedocs.io/
