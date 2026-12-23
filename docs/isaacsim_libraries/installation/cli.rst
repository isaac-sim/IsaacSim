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

.. _isaacsim-libraries-cli-guide:
.. _using-the-cli:
.. _run-examples-from-the-command-line:
.. _isaac-sim-command-line-interface-cli:

Run using ``isaacsim-cli``
==========================

Use the Isaac Sim command-line interface (CLI) to find, run and test examples.
You need Python 3.12, pip and Git. On Windows, install the
:ref:`Visual C++ runtime <isaacsim-libraries-cli-install>` before running examples.
If you want a separate Python environment, :ref:`create one <isaacsim-libraries-cli-install>` first.

Install the CLI once per Python environment:

.. code-block:: console

   python -m pip install --extra-index-url https://pypi.nvidia.com "isaacsim-cli==${isaacsim_libraries_release}"

.. note::

   Run ``isaacsim-cli --help`` to see all commands or ``isaacsim-cli run --help`` for run options.

.. _choose-the-files-to-run:

Find examples
-------------

Run these commands in an empty folder or your existing examples folder.
If the CLI asks to use the folder, confirm your choice.

List the examples to find their IDs, such as ``hello_world.python``:

.. code-block:: console

   isaacsim-cli list

The list includes examples you haven't downloaded and any local projects.

.. _isaacsim-libraries-cli-tui:
.. _use-the-terminal-ui:

.. note::

   If you :ref:`installed the terminal interface <isaacsim-libraries-tui-setup>`, run
   ``isaacsim-cli tui`` to browse examples. Select an example and press **r** to run it
   or **t** to test it. Press **Esc** to exit when the interface is idle.

.. _isaacsim-libraries-download-examples:

Download an example (optional)
------------------------------

To read or edit the code without installing its dependencies, download the example:

.. code-block:: console

   isaacsim-cli download hello_world.python

To download all examples, run ``isaacsim-cli download --all``.
You can skip this step because ``run`` downloads missing code automatically.

.. _isaacsim-libraries-cli-workspaces:

Run an example
--------------

Run the Python greeting example. The CLI installs the packages the example needs.

.. code-block:: console

   isaacsim-cli run hello_world.python

Look for ``Hello World from Python.`` in the terminal.
If it doesn't appear, :ref:`check your setup <isaacsim-libraries-cli-doctor>`.

To prepare the dependencies without running the example, use ``isaacsim-cli build hello_world.python``.

**Pass arguments to an example**

Put CLI options before the example ID and arguments for the example after ``--``:

.. code-block:: text

   isaacsim-cli run [CLI_OPTIONS] <EXAMPLE_ID> -- <EXAMPLE_ARGS>

For example, pass ``--output-dir`` to choose where to save a robot description.
Replace the path below with the full path to a new folder. Reusing a folder can overwrite files.

.. code-block:: console

   isaacsim-cli run robot_import.export_urdf -- --output-dir "/absolute/path/to/robot_output"

Look for ``Exported the USD robot to`` followed by the path to the exported file.

.. _edit-and-test-the-greeting:
.. _isaacsim-libraries-cli-edit-greeting:
.. _test-examples:

Edit and test an example
------------------------

The CLI saves the code under ``./source/examples/`` in your examples folder.
To change the Python greeting, open this file:

.. code-block:: text

   ./source/examples/libraries/isaacsim_common/logging/hello_world/python/main.py

Change the message in ``logger.report``, save the file and run the example again:

.. code-block:: console

   isaacsim-cli run hello_world.python

Check that the terminal shows your new message. Restore ``Hello World from Python.``
and save the file before running the test. The test checks that exact message.

.. code-block:: console

   isaacsim-cli test hello_world.python

Look for ``Test hello_world.python:default: passed``.

.. _isaacsim-libraries-cli-doctor:
.. _isaacsim-libraries-install-troubleshooting:

Troubleshooting
---------------

From your examples folder, check your system and then the greeting example:

.. code-block:: console

   isaacsim-cli doctor
   isaacsim-cli doctor --workspace . hello_world.python

Follow the instructions beside each result. **Not prepared** is normal before the first run.

* **Ubuntu reports that** ``ensurepip`` **is missing:** Install ``python3.12-venv`` and create the virtual environment again.
* **Windows uses the wrong Python version:** Use the full path to Python 3.12 when you create the virtual environment.
* **Git cannot download an example:** Check that you can access the repository and that the server supports partial downloads.
* **An example stops working:** Examples in the same folder share packages. Running another example can change package versions.
  Try running the example in a new, empty folder.

.. _isaacsim-libraries-windows-runtime:

Check the Visual C++ runtime on Windows
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

If Isaac Sim reports that the Visual C++ runtime is older than the build version,
compare all four numbers in the message. For example, a build that requires
``14.44.35221.0`` cannot use ``14.42.34438.0``.

Install the :ref:`latest x64 runtime <isaacsim-libraries-cli-install>`, restart Python
and retry the example. If the error persists, Python may load an older DLL from
its own folder. The system installer does not update that copy.

#. In the environment where you installed the CLI, run this command. Leave Python open
   and note the process ID it prints.

   .. code-block:: powershell

      python -i -c "import os; print(os.getpid())"

#. In a second PowerShell window, replace ``1234`` with that ID. Check the paths and
   file versions of the runtime DLLs that Python loaded.

   .. code-block:: powershell

      (Get-Process -Id 1234).Modules |
          Where-Object ModuleName -Like 'vcruntime140*.dll' |
          ForEach-Object { $_.FileVersionInfo }

#. If Python loads an older copy, use a Python 3.12 environment with a compatible
   runtime. A new virtual environment based on the same interpreter can still load
   the old DLL. If you use Conda, exit Python and create a separate environment with
   the `conda-forge runtime <https://anaconda.org/conda-forge/vc14_runtime>`_.
   The following version meets the example build requirement above.

   .. code-block:: powershell

      conda create -n isaacsim312 --override-channels -c conda-forge python=3.12 pip "vc14_runtime>=14.51.36247"
      conda activate isaacsim312

#. Repeat the DLL check with the new interpreter. When the loaded version meets your
   build requirement, exit Python, install the CLI and retry in a new examples folder.

   .. code-block:: powershell

      python -m pip install --extra-index-url https://pypi.nvidia.com "isaacsim-cli==${isaacsim_libraries_release}"
      New-Item -ItemType Directory -Path my-examples-312
      Set-Location my-examples-312
      isaacsim-cli run hello_world.python
      isaacsim-cli test hello_world.python
