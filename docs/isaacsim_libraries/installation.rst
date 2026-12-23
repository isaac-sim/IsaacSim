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

.. _isaacsim-libraries-installation:

Installation
============

:bdg-primary:`Python 3.12` :bdg-secondary:`Ubuntu 24.04 / 26.04` :bdg-secondary:`Windows 11`

You can install Isaac Sim 7 in several ways. For a first run, install the command-line
interface (CLI). If you want to use Isaac Sim in your own application, choose the Python
libraries or the C/C++ software development kit (SDK).

Choose an installation path
---------------------------

.. only:: not builder_fern

   .. grid:: 1 1 2 2
      :gutter: 2

      .. grid-item-card:: Install the CLI (recommended)
         :link: isaacsim-libraries-cli-install
         :link-type: ref

         Run and edit examples with prebuilt libraries. The CLI handles downloads and setup.

      .. grid-item-card:: Build from source
         :link: isaacsim-libraries-install-source-example
         :link-type: ref

         Modify Isaac Sim libraries and run examples against your local build.

      .. grid-item-card:: Install Python libraries
         :link: isaacsim-libraries-install-python
         :link-type: ref

         Install Isaac Sim libraries in your project's Python environment and import them in your code.

      .. grid-item-card:: Install the C/C++ SDK
         :link: isaacsim-libraries-install-native
         :link-type: ref

         Get the headers, libraries and CMake files you need to build your C or C++ application.

.. only:: builder_fern

   * :ref:`Install the CLI (recommended) <isaacsim-libraries-cli-install>`
   * :ref:`Build from source <isaacsim-libraries-install-source-example>`
   * :ref:`Install Python libraries <isaacsim-libraries-install-python>`
   * :ref:`Install the C/C++ SDK <isaacsim-libraries-install-native>`

.. _isaacsim-libraries-install-prerequisites:

System requirements
-------------------

You need an NVIDIA graphics processing unit (GPU) and one of these systems:

* Ubuntu 24.04 or 26.04 on x86-64 or aarch64 with the GNU C library (glibc) 2.39 or newer.
* Windows 11 on x86-64.

.. _isaacsim-libraries-run-examples:
.. _isaacsim-libraries-cli:
.. _isaacsim-libraries-cli-install:
.. _isaacsim-libraries-python-environment:
.. _install-the-optional-cli:

Install the CLI
---------------

The CLI downloads examples and installs their dependencies on demand, so you only need
to run ``pip install`` once per Python environment.

**Requirements:** Python 3.12, pip and Git.

On Windows, install the latest
`Microsoft Visual C++ v14 Redistributable for x64 <https://learn.microsoft.com/en-us/cpp/windows/latest-supported-vc-redist>`_.
The runtime that Python loads must be at least as recent as the version used to build Isaac Sim.
If the CLI reports an older version, :ref:`check the DLLs that Python loads <isaacsim-libraries-windows-runtime>`.

.. admonition:: Optional: Create a virtual environment
   :class: tip

   A virtual environment keeps the CLI and its dependencies separate from your other Python projects.

   .. tab-set::
      :sync-group: example-platform

      .. tab-item:: Linux
         :sync: linux

         .. code-block:: bash

            python3.12 -m venv .venv
            source .venv/bin/activate

      .. tab-item:: Windows (PowerShell)
         :sync: windows

         .. code-block:: powershell

            python -m venv .venv
            .\.venv\Scripts\Activate.ps1

**Install the CLI from NVIDIA PyPI**

.. code-block:: console

   python -m pip install --extra-index-url https://pypi.nvidia.com "isaacsim-cli==${isaacsim_libraries_release}"

**Run your first example**

Create a folder for your examples and run the Python greeting example:

.. code-block:: console

   mkdir my-examples
   cd my-examples
   isaacsim-cli run hello_world.python

When prompted, confirm that the CLI can use ``my-examples``. The CLI uses Git to download
the code into ``my-examples/source/examples``. It installs packages in a separate Python
environment inside ``my-examples``. After editing the code, repeat ``run`` to test your changes.

**Expected output**

The greeting confirms that Python can load and use the logging library:

.. code-block:: text

   [isaacsim.examples.hello_world.python] Hello World from Python.

:ref:`Edit and test the example <isaacsim-libraries-cli-edit-greeting>` or
:ref:`troubleshoot installation <isaacsim-libraries-install-troubleshooting>`.

.. _isaacsim-libraries-dependency-access:
.. _isaacsim-libraries-install-source-example:

Build from source
-----------------

Build from source to test changes to Isaac Sim libraries. The source code includes
CLI scripts, so you can skip the PyPI installation.
The scripts set up Python 3.12 and the build tools, including the compiler on Linux.

**Requirements:** Git, Git Large File Storage (Git LFS) and access to the source code
and build dependencies for this release. You also need the following tools:

* **Linux:** You need shell and archive tools, ``flock`` for file locks,
  ``sha256sum`` for checking files, certificate authority (CA) certificates for
  secure downloads and either ``curl`` or ``wget``.
* **Windows:** Install Visual Studio 2022 with C++ tools and the Windows Software
  Development Kit (SDK).

**Get the source code**

.. include:: installation/_checkout.txt

**Build and run the example**

``build`` compiles missing or outdated libraries and prepares the example's dependencies.
``run`` uses those local libraries, so you can test your changes without installing a package.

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

**Expected output**

.. code-block:: text

   [isaacsim.examples.hello_world.python] Hello World from Python.

If the greeting does not appear, check your setup from the repository root:

* **Linux:** ``./isaacsim-cli.sh doctor --source-root . hello_world.python``
* **Windows:** ``.\isaacsim-cli.bat doctor --source-root . hello_world.python``

After editing the Python example, repeat ``run``. After changing a library, repeat ``build`` first.

Next steps
----------

* :ref:`Explore CLI commands <isaacsim-libraries-cli-guide>`.
* :ref:`Edit and test an example from source <isaacsim-libraries-source-guide>`.
* :doc:`Simulate a falling cube <tutorials/falling-cube-workflow>`.
* Browse the :ref:`example catalog <isaacsim-libraries-examples>`.
* :ref:`isaacsim-libraries-application-guide`.

.. _isaacsim-libraries-tui-setup:

Optional terminal interface
---------------------------

The terminal user interface (TUI) lets you select examples from a menu.
To install the CLI with the TUI, run the following command.

.. code-block:: console

   python -m pip install --extra-index-url https://pypi.nvidia.com "isaacsim-cli[tui]==${isaacsim_libraries_release}"

Then :ref:`open the TUI <isaacsim-libraries-cli-tui>` to select and run an example.

Find third-party notices
------------------------

In the paths and commands below, replace ``<distribution>`` with the package name.

* **SDK archive:** Look for ``THIRD-PARTY-<distribution>.txt`` at the top level.
* **Installed SDK or Python library:** Look for ``share/licenses/<distribution>/THIRD-PARTY.txt``.
* **Isaac Sim CLI:** Look for ``isaacsim_cli-<version>.dist-info/licenses/THIRD-PARTY.txt``,
  where ``<version>`` is the installed CLI version.

For Python packages, run ``python -m pip show --files <distribution>`` in the environment
where you installed the package. For the CLI, use ``python -m pip show --files isaacsim-cli``.

The notice file lists the locations of any additional notices.

.. toctree::
   :maxdepth: 1
   :hidden:

   installation/cli
   installation/source
   installation/libraries
